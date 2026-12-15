#!/usr/bin/env python3
"""Stage 4 five-scenario closed-loop stress test suite (zero truth leak).

All goals are issued purely from /lio/odom. Simulator ground truth is consumed
ONLY inside this evaluator for sensor-only /sim/test_obstacle injection and
offline conservative SAT collision evaluation; never sent to planning/control.
"""
import argparse
import collections
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import threading
import time

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from stage3_closed_loop_check import (
    ARM_NAMES,
    BASE_HEIGHT,
    fields,
    graph_audit,
    pose_dict,
    source_identity,
)


def percentiles(values):
    if not values:
        return {"count": 0, "p50": None, "p95": None, "p99": None, "max": None}
    s = sorted(values)
    def pct(p):
        idx = min(len(s) - 1, max(0, int(round((p / 100.0) * (len(s) - 1)))))
        return s[idx]
    return {"count": len(s), "p50": pct(50), "p95": pct(95), "p99": pct(99), "max": s[-1]}


def sample_resources():
    """Sample RSS (MB) of core planner/control/bridge processes and GPU VRAM (MiB)."""
    rss_mb = {}
    try:
        out = subprocess.check_output(["ps", "-eo", "pid,rss,args"], text=True, timeout=5)
        targets = {
            "whole_body_planner": "unverified_candidate_node",
            "safety_shield": "safety_shield_node",
            "dynamic_tracker": "go_planner_dynamic_tracker_node",
            "fastlio_mapping": "fastlio_mapping",
            "fastlio_bridge": "fastlio_world_bridge.py",
        }
        for line in out.splitlines():
            parts = line.strip().split(None, 2)
            if len(parts) < 3:
                continue
            _, rss_kb, cmd = parts
            for key, pattern in targets.items():
                if pattern in cmd and "roslaunch" not in cmd:
                    rss_mb[key] = round(int(rss_kb) / 1024.0, 2)
    except Exception:
        pass
    vram_mib = None
    try:
        out = subprocess.check_output(
            ["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
            text=True, timeout=5,
        ).strip().splitlines()
        if out:
            vram_mib = float(out[0].strip())
    except Exception:
        pass
    return {"rss_mb": rss_mb, "gpu_vram_mib": vram_mib}


def offline_sat_eval(truth_samples, obstacle_timeline, difficulty="easy", seed=0):
    """Conservative offline SAT clearance across URDF + long_rod_1500 vs scene & injected boxes."""
    import numpy as np
    from scipy.spatial.transform import Rotation
    from go_local_core.geometry import box, moved, pose, rot, sat_gap
    from go_local_core.payloads import payload_load
    from go_local_core.robot import Robot
    from go_local_sim.scenes import build_scene

    robot = Robot()
    scene = build_scene("15", difficulty, seed)
    payload = payload_load(scene.payload)
    local_boxes = [(s.owner, s.bounding_box()) for s in robot.shapes]

    tested, skipped = 0, 0
    minimum, nearest_pair = float("inf"), None
    overlaps = []
    idx = 0
    active_extra = {}

    for sample in truth_samples:
        values = sample["joints"]
        if any(j.kind != "fixed" and j.name not in values for j in robot.joints.values()):
            skipped += 1
            continue
        if sample["joints_stamp"] is None or abs(sample["stamp"] - sample["joints_stamp"]) > 0.12:
            skipped += 1
            continue
        while idx < len(obstacle_timeline) and obstacle_timeline[idx]["t"] <= sample["t"]:
            ev = obstacle_timeline[idx]
            if ev["action"] == 3:  # DELETEALL
                active_extra.clear()
            elif ev["action"] == 2:  # DELETE
                active_extra.pop(ev["id"], None)
            else:
                active_extra[ev["id"]] = box(ev["name"], ev["center"], ev["size"])
            idx += 1

        rpy = Rotation.from_quat(sample["quaternion"]).as_euler("xyz")
        body = pose(sample["xyz"], rpy)
        frames = {robot.root_link: body @ np.linalg.inv(robot.root_to_body)}
        stack = [robot.root_link]
        while stack:
            parent = stack.pop()
            for joint in robot.children.get(parent, []):
                frames[joint.child] = frames[parent] @ joint.T
                if joint.kind != "fixed":
                    frames[joint.child] = frames[joint.child] @ rot(joint.axis, values[joint.name])
                stack.append(joint.child)

        geometries = [moved(shape, frames[owner]) for owner, shape in local_boxes]
        geometries += [moved(shape, frames["piper_link6"] @ payload.mount) for shape in payload.parts]

        obstacles = list(scene.obstacles) + list(active_extra.values())
        sample_min, pair = float("inf"), None
        for g in geometries:
            for obs in obstacles:
                bound = float(np.linalg.norm(g.center - obs.center) -
                              np.linalg.norm(g.half) - np.linalg.norm(obs.half))
                gap = bound if bound > 0.5 else sat_gap(g, obs)
                if gap < sample_min:
                    sample_min, pair = gap, [g.name, obs.name]
        tested += 1
        if sample_min < minimum:
            minimum, nearest_pair = sample_min, {"t": sample["t"], "pair": pair}
        if sample_min <= 0.0:
            overlaps.append({"t": sample["t"], "separation_lower_bound_m": sample_min, "pair": pair})

    return {
        "samples": tested,
        "skipped_samples": skipped,
        "min_clearance_lower_bound_m": minimum if math.isfinite(minimum) else None,
        "nearest_pair": nearest_pair,
        "overlap_count": len(overlaps),
        "sampled_zero_overlap": bool(tested > 0 and len(overlaps) == 0),
        "first_overlap": overlaps[0] if overlaps else None,
    }


class Stage4Harness:
    def __init__(self, args):
        import rospy
        from geometry_msgs.msg import PoseStamped, Twist
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        from visualization_msgs.msg import Marker
        from go_planner_msgs.msg import DynamicObstacleArray, PlannerState, WholeBodyTraj

        self.args = args
        self.rospy = rospy
        self.PoseStamped = PoseStamped
        self.Marker = Marker
        self.t0 = time.monotonic()
        self.lock = threading.Lock()
        self.latest = {}
        self.truth_samples = []
        self.odom_samples = []
        self.planner_states = []
        self.shield_states = []
        self.dynamic_tracks = []
        self.commands = []
        self.obstacle_timeline = []
        self.resource_samples = []
        self.last_truth_rec = -1e6
        self.last_odom_rec = -1e6

        self.goal_pub = rospy.Publisher("/planning/goal_3d", PoseStamped, queue_size=2, latch=True)
        self.obs_pub = rospy.Publisher("/sim/test_obstacle", Marker, queue_size=20)
        self.subs = [
            rospy.Subscriber("/lio/odom", Odometry, self._odom_cb, queue_size=20),
            rospy.Subscriber("/sim/ground_truth/odom", Odometry, self._truth_cb, queue_size=20),
            rospy.Subscriber("/joint_states", JointState, self._joints_cb, queue_size=20),
            rospy.Subscriber("/planning/state", PlannerState, self._planner_cb, queue_size=50),
            rospy.Subscriber("/planning/control/shield_state", String, self._shield_cb, queue_size=100),
            rospy.Subscriber("/planning/dynamic_obstacles", DynamicObstacleArray, self._dyn_cb, queue_size=20),
            rospy.Subscriber("/cmd_vel", Twist, self._cmd_cb, queue_size=50),
        ]

    def elapsed(self):
        return time.monotonic() - self.t0

    def _odom_cb(self, msg):
        t = self.elapsed()
        d = pose_dict(msg)
        with self.lock:
            self.latest["odom"] = d
            self.latest["odom_t"] = t
            if t - self.last_odom_rec >= 0.10:
                self.last_odom_rec = t
                self.odom_samples.append({"t": t, **d})

    def _truth_cb(self, msg):
        t = self.elapsed()
        d = pose_dict(msg)
        with self.lock:
            self.latest["truth"] = d
            if t - self.last_truth_rec >= 0.10:
                self.last_truth_rec = t
                self.truth_samples.append({
                    "t": t, **d,
                    "joints": dict(self.latest.get("joints", {})),
                    "joints_stamp": self.latest.get("joints_stamp"),
                })

    def _joints_cb(self, msg):
        with self.lock:
            self.latest["joints"] = dict(zip(msg.name, msg.position))
            self.latest["joints_stamp"] = msg.header.stamp.to_sec()

    def _planner_cb(self, msg):
        t = self.elapsed()
        with self.lock:
            self.planner_states.append({
                "t": t,
                "terrain_mode": int(msg.terrain_mode),
                "escape_state": int(msg.escape_state),
                "health_state": int(msg.health_state),
                "reason": msg.reason,
                "fields": fields(msg.reason),
            })

    def _shield_cb(self, msg):
        t = self.elapsed()
        with self.lock:
            self.shield_states.append({"t": t, "text": msg.data, "fields": fields(msg.data)})

    def _dyn_cb(self, msg):
        t = self.elapsed()
        with self.lock:
            self.dynamic_tracks.append({
                "t": t,
                "count": len(msg.obstacles),
                "ids": [int(o.track_id) for o in msg.obstacles],
            })

    def _cmd_cb(self, msg):
        t = self.elapsed()
        with self.lock:
            self.commands.append({
                "t": t, "vx": msg.linear.x, "vy": msg.linear.y, "wz": msg.angular.z,
            })

    def wait_ready(self, timeout=20.0):
        end = time.monotonic() + timeout
        while not self.rospy.is_shutdown() and time.monotonic() < end:
            with self.lock:
                ok = ("odom" in self.latest and "truth" in self.latest and "joints" in self.latest)
            if ok and self.goal_pub.get_num_connections() > 0:
                time.sleep(2.0)
                return True
            time.sleep(0.05)
        return False

    def publish_goal_rel(self, origin_lio, dx, dy=0.0, yaw=0.0):
        msg = self.PoseStamped()
        msg.header.frame_id = "world"
        msg.header.stamp = self.rospy.Time.now()
        msg.pose.position.x = origin_lio["xyz"][0] + dx
        msg.pose.position.y = origin_lio["xyz"][1] + dy
        msg.pose.position.z = origin_lio["xyz"][2] - BASE_HEIGHT
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        self.goal_pub.publish(msg)
        return (msg.pose.position.x, msg.pose.position.y)

    def publish_box(self, obs_id, name, center, size):
        m = self.Marker()
        m.header.frame_id = "sim_world"
        m.header.stamp = self.rospy.Time.now()
        m.ns = name
        m.id = int(obs_id)
        m.type = self.Marker.CUBE
        m.action = self.Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = center
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = size
        self.obs_pub.publish(m)
        with self.lock:
            self.obstacle_timeline.append({
                "t": self.elapsed(), "id": int(obs_id), "name": name,
                "action": 0, "center": list(center), "size": list(size),
            })

    def clear_boxes(self):
        m = self.Marker()
        m.header.frame_id = "sim_world"
        m.header.stamp = self.rospy.Time.now()
        m.action = self.Marker.DELETEALL
        self.obs_pub.publish(m)
        with self.lock:
            self.obstacle_timeline.append({"t": self.elapsed(), "id": 0, "name": "", "action": 3})

    def current_lio_xy(self):
        with self.lock:
            p = self.latest["odom"]["xyz"]
            return p[0], p[1], p[2]

    def current_truth_xyz(self):
        with self.lock:
            p = self.latest["truth"]["xyz"]
            return p[0], p[1], p[2]

    def run_multi_dynamic(self):
        origin_lio = dict(self.latest["odom"])
        origin_truth = dict(self.latest["truth"])
        gx, gy = self.publish_goal_rel(origin_lio, 1.1, 0.0, 0.0)
        start_t = self.elapsed()
        duration = self.args.duration
        arrived = False
        within_since = None
        injected = False
        while not self.rospy.is_shutdown() and (self.elapsed() - start_t) < duration:
            dt = self.elapsed() - start_t
            if dt >= 1.2 and dt <= 10.0:
                injected = True
                # Two simultaneous crossing boxes (north-to-south & south-to-north)
                s = dt - 1.2
                # Box 1 at x = origin + 1.15: sweeps y from +0.85 to -0.45 at 0.25 m/s then back
                phase1 = s * 0.25
                y1 = origin_truth["xyz"][1] + (0.85 - phase1 if phase1 <= 1.30 else -0.45 + (phase1 - 1.30))
                y1 = max(origin_truth["xyz"][1] - 0.55, min(origin_truth["xyz"][1] + 0.85, y1))
                self.publish_box(1, "dyn_box_1", [origin_truth["xyz"][0] + 1.15, y1, 0.6], [0.35, 0.35, 1.2])
                # Box 2 at x = origin + 1.85: sweeps y from -0.85 to +0.55 at 0.22 m/s
                phase2 = s * 0.22
                y2 = origin_truth["xyz"][1] + (-0.85 + phase2 if phase2 <= 1.40 else 0.55 - (phase2 - 1.40))
                y2 = max(origin_truth["xyz"][1] - 0.85, min(origin_truth["xyz"][1] + 0.65, y2))
                self.publish_box(2, "dyn_box_2", [origin_truth["xyz"][0] + 1.85, y2, 0.6], [0.35, 0.35, 1.2])
            elif injected and dt > 10.0:
                self.clear_boxes()
                injected = False
            x, y, _ = self.current_lio_xy()
            err = math.hypot(x - gx, y - gy)
            if err <= 0.10:
                within_since = self.elapsed() if within_since is None else within_since
                if self.elapsed() - within_since >= 1.0 and dt > 10.5:
                    arrived = True
                    break
            else:
                within_since = None
            time.sleep(0.05)
        self.clear_boxes()
        x, y, _ = self.current_lio_xy()
        return {"arrived": arrived, "final_xy_error_m": math.hypot(x - gx, y - gy), "target_dx": 1.1}

    def run_stairs(self):
        origin_lio = dict(self.latest["odom"])
        origin_truth = dict(self.latest["truth"])
        waypoints = [float(v) for v in self.args.stairs_waypoints.split(",") if v.strip()]
        wp_idx = 0
        gx, gy = self.publish_goal_rel(origin_lio, waypoints[wp_idx], 0.0, 0.0)
        start_t = self.elapsed()
        reached_waypoints = 0
        max_z = origin_truth["xyz"][2]
        min_z = origin_truth["xyz"][2]
        while not self.rospy.is_shutdown() and (self.elapsed() - start_t) < self.args.duration:
            x, y, _ = self.current_lio_xy()
            tx, ty, tz = self.current_truth_xyz()
            max_z = max(max_z, tz)
            min_z = min(min_z, tz)
            if math.hypot(x - gx, y - gy) <= 0.20:
                reached_waypoints = wp_idx + 1
                if wp_idx + 1 < len(waypoints):
                    wp_idx += 1
                    gx, gy = self.publish_goal_rel(origin_lio, waypoints[wp_idx], 0.0, 0.0)
                else:
                    break
            time.sleep(0.05)
        tx, ty, tz = self.current_truth_xyz()
        x, y, _ = self.current_lio_xy()
        return {
            "arrived": reached_waypoints == len(waypoints),
            "reached_waypoints": reached_waypoints,
            "total_waypoints": len(waypoints),
            "final_xy_error_m": math.hypot(x - gx, y - gy),
            "truth_dx_m": tx - origin_truth["xyz"][0],
            "truth_dz_m": tz - origin_truth["xyz"][2],
            "truth_z_span_m": [min_z, max_z],
        }

    def run_narrow_passage(self):
        origin_lio = dict(self.latest["odom"])
        origin_truth = dict(self.latest["truth"])
        # Gate at x=-7.4 (dx=1.6, width=1.05m < 1.5m rod) and beam at x=-5.3 (dx=3.7, h=1.24m)
        waypoints = [(1.0, 0.0), (2.2, 0.0), (3.4, 0.0), (4.4, 0.0)]
        wp_idx = 0
        gx, gy = self.publish_goal_rel(origin_lio, waypoints[wp_idx][0], waypoints[wp_idx][1], 0.0)
        start_t = self.elapsed()
        reached = 0
        while not self.rospy.is_shutdown() and (self.elapsed() - start_t) < self.args.duration:
            x, y, _ = self.current_lio_xy()
            if math.hypot(x - gx, y - gy) <= 0.20:
                reached = wp_idx + 1
                if wp_idx + 1 < len(waypoints):
                    wp_idx += 1
                    gx, gy = self.publish_goal_rel(origin_lio, waypoints[wp_idx][0], waypoints[wp_idx][1], 0.0)
                else:
                    break
            time.sleep(0.05)
        tx, ty, tz = self.current_truth_xyz()
        x, y, _ = self.current_lio_xy()
        return {
            "arrived": reached == len(waypoints),
            "reached_waypoints": reached,
            "total_waypoints": len(waypoints),
            "passed_narrow_gate": (tx - origin_truth["xyz"][0]) >= 2.0,
            "passed_low_beam": (tx - origin_truth["xyz"][0]) >= 4.0,
            "truth_dx_m": tx - origin_truth["xyz"][0],
            "final_xy_error_m": math.hypot(x - gx, y - gy),
        }

    def run_deadend_escape(self):
        origin_lio = dict(self.latest["odom"])
        origin_truth = dict(self.latest["truth"])
        ox, oy = origin_truth["xyz"][0], origin_truth["xyz"][1]
        # Construct 1.10 m wide U-shaped dead-end starting 1.20 m ahead of robot
        # (leaving initial transverse rod at ox+0.583 completely clear at t=0):
        # North wall y=oy+0.65 (thickness 0.20 -> inner face y=oy+0.55)
        # South wall y=oy-0.65 (thickness 0.20 -> inner face y=oy-0.55) -> clear width 1.10 m!
        # Length 1.40 m spanning x in [ox+1.20, ox+2.60]; back cap at x=ox+2.65 (inner face ox+2.55).
        self.publish_box(10, "u_wall_north", [ox + 1.90, oy + 0.65, 0.8], [1.40, 0.20, 1.6])
        self.publish_box(11, "u_wall_south", [ox + 1.90, oy - 0.65, 0.8], [1.40, 0.20, 1.6])
        self.publish_box(12, "u_wall_back",  [ox + 2.65, oy,        0.8], [0.20, 1.50, 1.6])
        time.sleep(0.5)
        # Phase 1: drive into the 1.10 m wide U-shaped dead-end (robot tucks rod & enters).
        self.publish_goal_rel(origin_lio, 1.65, 0.0, 0.0)
        start_t = self.elapsed()
        blocked_goal_t = None
        escape_triggered_t = None
        escape_trigger_latency_s = None
        escape_states_seen = set()
        max_backtrack_reverse_m = 0.0
        peak_x = ox
        new_goal_issued = False
        exited = False
        while not self.rospy.is_shutdown() and (self.elapsed() - start_t) < self.args.duration:
            now_dt = self.elapsed() - start_t
            tx, ty, _ = self.current_truth_xyz()
            peak_x = max(peak_x, tx)
            # Phase 2: once inside U-deadend (or after 12 s), command blocked goal behind back wall.
            if blocked_goal_t is None and (tx >= ox + 0.85 or now_dt >= 12.0):
                self.publish_goal_rel(origin_lio, 3.20, 0.0, 0.0)
                blocked_goal_t = now_dt
            with self.lock:
                es = self.planner_states[-1]["escape_state"] if self.planner_states else 0
            if es != 0:
                escape_states_seen.add(es)
                if escape_triggered_t is None:
                    escape_triggered_t = now_dt
                    if blocked_goal_t is not None:
                        escape_trigger_latency_s = max(0.0, now_dt - blocked_goal_t)
            if escape_triggered_t is not None:
                max_backtrack_reverse_m = max(max_backtrack_reverse_m, peak_x - tx)
                # Once FSM completes BACKTRACK -> COMPACT_TURN -> IDLE (es == 0 after seeing state 2)
                # or after backing out clearly, issue new open-space exit goal.
                if not new_goal_issued and ((2 in escape_states_seen and es == 0) or
                                            (now_dt - escape_triggered_t >= 20.0)):
                    self.publish_goal_rel(origin_lio, -0.35, 0.0, math.pi)
                    new_goal_issued = True
                if new_goal_issued and tx <= ox + 0.15:
                    exited = True
                    break
            time.sleep(0.05)
        self.clear_boxes()
        return {
            "escape_triggered": escape_triggered_t is not None,
            "blocked_goal_issued_t_s": blocked_goal_t,
            "escape_trigger_elapsed_s": escape_triggered_t,
            "escape_trigger_latency_after_blocked_s": escape_trigger_latency_s,
            "escape_states_seen": sorted(escape_states_seen),
            "peak_penetration_m": peak_x - ox,
            "max_backtrack_reverse_m": max_backtrack_reverse_m,
            "exited_deadend": exited,
        }

    def run_endurance(self):
        origin_lio = dict(self.latest["odom"])
        waypoints = [(1.0, 0.0, 0.0), (0.0, 0.0, 0.0)]
        wp_idx = 0
        gx, gy = self.publish_goal_rel(origin_lio, *waypoints[wp_idx])
        start_t = self.elapsed()
        leg_start = start_t
        goals_reached = 0
        last_res = -1e6
        while not self.rospy.is_shutdown() and (self.elapsed() - start_t) < self.args.duration:
            now = self.elapsed()
            if now - last_res >= 5.0:
                last_res = now
                self.resource_samples.append({"t": round(now - start_t, 1), **sample_resources()})
            x, y, _ = self.current_lio_xy()
            if math.hypot(x - gx, y - gy) <= 0.10 or (now - leg_start) >= 25.0:
                if math.hypot(x - gx, y - gy) <= 0.10:
                    goals_reached += 1
                wp_idx = (wp_idx + 1) % len(waypoints)
                gx, gy = self.publish_goal_rel(origin_lio, *waypoints[wp_idx])
                leg_start = now
            time.sleep(0.05)
        self.resource_samples.append({"t": round(self.elapsed() - start_t, 1), **sample_resources()})
        return {
            "duration_s": round(self.elapsed() - start_t, 2),
            "goals_reached": goals_reached,
            "resource_samples": self.resource_samples,
        }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--scenario", required=True,
                        choices=["multi_dynamic", "stairs", "narrow_passage", "deadend_escape", "endurance"])
    parser.add_argument("--duration", type=float, default=35.0)
    parser.add_argument("--stairs-waypoints", default="1.0,2.2,3.4,4.4")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    import rospy
    rospy.init_node("stage4_stress_evaluator", anonymous=True)
    before = source_identity()
    h = Stage4Harness(args)
    if not h.wait_ready(25.0):
        raise SystemExit("Timeout waiting for simulation/planner readiness")

    if args.scenario == "multi_dynamic":
        scenario_res = h.run_multi_dynamic()
    elif args.scenario == "stairs":
        scenario_res = h.run_stairs()
    elif args.scenario == "narrow_passage":
        scenario_res = h.run_narrow_passage()
    elif args.scenario == "deadend_escape":
        scenario_res = h.run_deadend_escape()
    else:
        scenario_res = h.run_endurance()

    for sub in h.subs:
        sub.unregister()

    audit = graph_audit()
    after = source_identity()

    with h.lock:
        truth_copy = list(h.truth_samples)
        obs_copy = list(h.obstacle_timeline)
        ps_copy = list(h.planner_states)
        ss_copy = list(h.shield_states)
        cmd_copy = list(h.commands)
        dyn_copy = list(h.dynamic_tracks)

    # For endurance (5 min), evaluate SAT every 5th sample (~2 Hz) to keep offline eval fast.
    sat_samples = truth_copy[::5] if args.scenario == "endurance" else truth_copy
    collision = offline_sat_eval(sat_samples, obs_copy)

    mppi_ms = [p["fields"]["compute_ms"] for p in ps_copy if isinstance(p["fields"].get("compute_ms"), (int, float))]
    shield_ms = [s["fields"]["compute_ms"] for s in ss_copy if isinstance(s["fields"].get("compute_ms"), (int, float))]
    cycle_ms = [s["fields"]["cycle_ms"] for s in ss_copy if isinstance(s["fields"].get("cycle_ms"), (int, float))]
    terrain_modes = dict(collections.Counter(p["terrain_mode"] for p in ps_copy))
    escape_states = dict(collections.Counter(p["escape_state"] for p in ps_copy))
    shield_reasons = dict(collections.Counter(str(s["fields"].get("reason", "")) for s in ss_copy))

    # Arm swing diagnostic
    j1_vals = [s["joints"].get("piper_joint1", 0.0) for s in truth_copy if "piper_joint1" in s["joints"]]
    arm_j1_span_rad = (max(j1_vals) - min(j1_vals)) if j1_vals else 0.0

    # Velocity smoothness (RMS step-to-step delta)
    if len(cmd_copy) >= 2:
        dv = [math.hypot(b["vx"] - a["vx"], b["vy"] - a["vy"]) for a, b in zip(cmd_copy, cmd_copy[1:])]
        rms_dv = math.sqrt(sum(v * v for v in dv) / len(dv))
    else:
        rms_dv = 0.0

    report = {
        "scenario": args.scenario,
        "ros_master_uri": os.environ.get("ROS_MASTER_URI"),
        "scenario_result": scenario_res,
        "collision_evaluation": collision,
        "mppi_compute_ms": percentiles(mppi_ms),
        "shield_compute_ms": percentiles(shield_ms),
        "shield_cycle_ms": percentiles(cycle_ms),
        "terrain_mode_counts": terrain_modes,
        "escape_state_counts": escape_states,
        "shield_reason_counts": shield_reasons,
        "arm_j1_span_rad": round(arm_j1_span_rad, 4),
        "command_rms_dv_m_s": round(rms_dv, 5),
        "dynamic_nonempty_messages": sum(1 for d in dyn_copy if d["count"] > 0),
        "zero_truth_audit": audit,
        "original_status_and_diff_unchanged": (before == after),
        "original_repository_after": after,
    }
    out_path = Path(args.output).expanduser().resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    summary_print = {k: v for k, v in report.items() if k not in ("zero_truth_audit",)}
    summary_print["zero_truth_passed"] = audit["passed"]
    print(json.dumps(summary_print, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
