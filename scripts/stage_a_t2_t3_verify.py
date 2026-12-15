#!/usr/bin/env python3
"""Automated Stage A T2 & T3 verification harness on isolated ROS port 11419.

Strictly isolated to ROS_MASTER_URI=http://127.0.0.1:11419 (never touches 11314).
Audits zero ground-truth subscriptions on planning/tracking/shield nodes.
"""
import json
import math
import os
import re
import signal
import subprocess
import threading
import time

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from go_planner_msgs.msg import PlannerState, WholeBodyTraj
from nav_msgs.msg import Odometry
from sensor_msgs import point_cloud2
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import String

from go_local_sim.lidar_sim import mid360_directions, render_ray_scan, scene_ray_geometry
from go_local_sim.scenes import build_scene


def audit_zero_truth(env):
    nodes = [
        "/whole_body_planner_node",
        "/go_planner_safety_shield",
        "/go_planner_dynamic_tracker",
    ]
    report = {}
    all_ok = True
    for node in nodes:
        out = subprocess.check_output(
            ["rosnode", "info", node], env=env, stderr=subprocess.STDOUT, text=True, timeout=10
        )
        subs = []
        in_subs = False
        for line in out.splitlines():
            s = line.strip()
            if s.startswith("Subscriptions:"):
                in_subs = True
                continue
            if s.startswith("Services:") or s.startswith("Publications:"):
                in_subs = False
                continue
            if in_subs and s.startswith("*"):
                topic = s.lstrip("* ").split()[0]
                subs.append(topic)
        sim_subs = [t for t in subs if t.startswith("/sim/") or "ground_truth" in t]
        ok = (len(sim_subs) == 0)
        all_ok = all_ok and ok
        report[node] = {"subscriptions": subs, "sim_violations": sim_subs, "passed": ok}
    return {"passed": all_ok, "nodes": report}


def check_task1_ray_landmarks():
    """Verify mid360_sim ray-casting against task1 YAML sees red door, hanging TV, and stairwell handrail."""
    scene = build_scene("task1_two_story_uturn", "normal", 0)
    terrain = scene_ray_geometry(scene)
    dirs = mid360_directions(420, 24)
    cp, sp = math.cos(math.pi / 4.0), math.sin(math.pi / 4.0)
    mount = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])

    # 1. Near hanging TV (x=4.2) looking under/around TV
    lp_tv = np.array([4.2 + 0.3114, 0.0, 0.439 + 0.0599])
    loc_tv, _ = render_ray_scan(scene.obstacles, terrain, lp_tv, mount, directions=dirs, noise_std=0.0005, seed=0)
    w_tv = loc_tv @ mount.T + lp_tv
    tv_hits = int(np.sum(
        (w_tv[:, 0] >= 4.08) & (w_tv[:, 0] <= 4.32)
        & (np.abs(w_tv[:, 1]) <= 0.80)
        & (w_tv[:, 2] >= 1.15) & (w_tv[:, 2] <= 1.95)
    ))

    # 2. Near Flight 1 entrance (x=15.4, y=2.30) looking into stairwell
    lp_st = np.array([15.4, 2.30, 0.50])
    loc_st, _ = render_ray_scan(scene.obstacles, terrain, lp_st, mount, directions=dirs, noise_std=0.0005, seed=0)
    w_st = loc_st @ mount.T + lp_st
    rail_hits = int(np.sum(
        (w_st[:, 0] >= 16.0) & (w_st[:, 0] <= 19.1)
        & (w_st[:, 1] >= 2.95) & (w_st[:, 1] <= 3.22)
        & (w_st[:, 2] >= 0.15) & (w_st[:, 2] <= 2.30)
    ))
    tread_hits = int(np.sum(
        (w_st[:, 0] >= 16.0) & (w_st[:, 0] <= 19.0)
        & (w_st[:, 1] >= 1.55) & (w_st[:, 1] <= 3.00)
        & (w_st[:, 2] >= 0.08) & (w_st[:, 2] <= 1.25)
    ))
    return {
        "hanging_tv_ray_hits_at_x4p2": tv_hits,
        "stair_handrail_ray_hits": rail_hits,
        "stair_tread_ray_hits": tread_hits,
    }


def parse_kv_string(text: str) -> dict:
    out = {}
    for tok in text.strip().split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


def main():
    env = os.environ.copy()
    env["ROS_MASTER_URI"] = "http://127.0.0.1:11419"
    env["ROS_HOSTNAME"] = "127.0.0.1"
    os.environ["ROS_MASTER_URI"] = "http://127.0.0.1:11419"
    os.environ["ROS_HOSTNAME"] = "127.0.0.1"

    log_file = open("/tmp/stage_a_t2_t3_launch.log", "w")
    launch_cmd = [
        "roslaunch", "-p", "11419",
        "go_planner_bringup", "task1_mujoco_rviz.launch",
        "rviz:=false", "viewer:=false",
    ]
    proc = subprocess.Popen(
        launch_cmd, env=env, stdout=log_file, stderr=subprocess.STDOUT, preexec_fn=os.setsid
    )

    try:
        deadline = time.monotonic() + 25.0
        while time.monotonic() < deadline:
            try:
                out = subprocess.check_output(["rostopic", "list"], env=env, stderr=subprocess.DEVNULL, text=True, timeout=3)
                if "/lio/odom" in out and "/planning/state" in out:
                    break
            except Exception:
                pass
            time.sleep(0.5)

        rospy.init_node("stage_a_t2_t3_verifier", anonymous=True)

        lock = threading.Lock()
        state = {
            "lio_stamps": [],
            "lio_poses": [],
            "js_stamps": [],
            "js_names": [],
            "cloud_stamps": [],
            "last_cloud_pts": None,
            "live_tv_cloud_hits_max": 0,
            "truth_poses": [],
            "mujoco_metrics": [],
            "plan_stamps": [],
            "plan_ok_stamps": [],
            "cand_stamps": [],
            "plan_compute_ms": [],
            "shield_reasons": {},
            "shield_min_raw_clr": 999.0,
            "shield_hard_stop_3cm": 0,
            "hold_cloud_stale": 0,
        }

        def lio_cb(msg):
            now = time.monotonic()
            p = msg.pose.pose.position
            with lock:
                state["lio_stamps"].append(now)
                state["lio_poses"].append((now, p.x, p.y, p.z))

        def js_cb(msg):
            now = time.monotonic()
            with lock:
                state["js_stamps"].append(now)
                if not state["js_names"]:
                    state["js_names"] = list(msg.name)

        def cloud_cb(msg):
            now = time.monotonic()
            pts = np.asarray(
                list(point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)),
                dtype=np.float32,
            )
            with lock:
                state["cloud_stamps"].append(now)
                if len(pts) > 0:
                    state["last_cloud_pts"] = pts
                    # Check live hanging TV hits in LIO world frame (sim x=4.2 -> lio x~3.2, z_sim 1.18..1.90 -> z_lio 0.74..1.46)
                    tv_h = int(np.sum(
                        (pts[:, 0] >= 3.00) & (pts[:, 0] <= 3.40)
                        & (np.abs(pts[:, 1]) <= 0.85)
                        & (pts[:, 2] >= 0.70) & (pts[:, 2] <= 1.55)
                    ))
                    if tv_h > state["live_tv_cloud_hits_max"]:
                        state["live_tv_cloud_hits_max"] = tv_h

        def truth_cb(msg):
            now = time.monotonic()
            p = msg.pose.pose.position
            with lock:
                state["truth_poses"].append((now, p.x, p.y, p.z))

        def mj_cb(msg):
            try:
                d = json.loads(msg.data)
                with lock:
                    state["mujoco_metrics"].append(d)
            except Exception:
                pass

        def plan_cb(msg: PlannerState):
            now = time.monotonic()
            with lock:
                state["plan_stamps"].append(now)
                if msg.health_state == PlannerState.HEALTH_OK:
                    state["plan_ok_stamps"].append(now)
                m = re.search(r"([0-9]+(?:\.[0-9]+)?)\s*ms", msg.reason)
                if m:
                    state["plan_compute_ms"].append(float(m.group(1)))

        def cand_cb(_msg: WholeBodyTraj):
            now = time.monotonic()
            with lock:
                state["cand_stamps"].append(now)

        def shield_cb(msg: String):
            kv = parse_kv_string(msg.data)
            reason = kv.get("reason", "unknown")
            with lock:
                state["shield_reasons"][reason] = state["shield_reasons"].get(reason, 0) + 1
                if reason == "hold_cloud_stale":
                    state["hold_cloud_stale"] += 1
                clr_s = kv.get("raw_preview_clearance", "NOT_EVALUATED")
                if clr_s != "NOT_EVALUATED":
                    try:
                        c = float(clr_s)
                        if math.isfinite(c):
                            state["shield_min_raw_clr"] = min(state["shield_min_raw_clr"], c)
                            if c < 0.03:
                                state["shield_hard_stop_3cm"] += 1
                    except Exception:
                        pass

        rospy.Subscriber("/lio/odom", Odometry, lio_cb, queue_size=50)
        rospy.Subscriber("/joint_states", JointState, js_cb, queue_size=50)
        rospy.Subscriber("/cloud_registered", PointCloud2, cloud_cb, queue_size=5)
        rospy.Subscriber("/sim/ground_truth/odom", Odometry, truth_cb, queue_size=50)
        rospy.Subscriber("/sim/mujoco_metrics", String, mj_cb, queue_size=20)
        rospy.Subscriber("/planning/state", PlannerState, plan_cb, queue_size=50)
        rospy.Subscriber("/planning/candidates/clearance_checked", WholeBodyTraj, cand_cb, queue_size=50)
        rospy.Subscriber("/planning/control/shield_state", String, shield_cb, queue_size=50)

        # Wait until settled & FAST-LIO2 publishing
        t_wait = time.monotonic() + 20.0
        while time.monotonic() < t_wait:
            with lock:
                ready = (
                    len(state["lio_stamps"]) >= 20
                    and len(state["cloud_stamps"]) >= 5
                    and len(state["mujoco_metrics"]) >= 5
                    and state["mujoco_metrics"][-1].get("settled", False)
                )
            if ready:
                break
            time.sleep(0.2)

        # Clean 5.0 s T2 stationary measurement
        with lock:
            state["lio_stamps"].clear()
            state["lio_poses"].clear()
            state["js_stamps"].clear()
            state["cloud_stamps"].clear()
        time.sleep(5.0)

        with lock:
            lio_ts = list(state["lio_stamps"])
            lio_ps = list(state["lio_poses"])
            js_ts = list(state["js_stamps"])
            js_names = list(state["js_names"])
            cld_ts = list(state["cloud_stamps"])
            pts = state["last_cloud_pts"].copy() if state["last_cloud_pts"] is not None else np.zeros((0, 3))

        lio_hz = (len(lio_ts) - 1) / max(1e-6, lio_ts[-1] - lio_ts[0]) if len(lio_ts) > 1 else 0.0
        cld_hz = (len(cld_ts) - 1) / max(1e-6, cld_ts[-1] - cld_ts[0]) if len(cld_ts) > 1 else 0.0
        js_dt = np.diff(js_ts) if len(js_ts) > 1 else np.array([999.0])
        js_hz = (len(js_ts) - 1) / max(1e-6, js_ts[-1] - js_ts[0]) if len(js_ts) > 1 else 0.0
        lio_zs = [p[3] for p in lio_ps]
        lio_z_drift = (max(lio_zs) - min(lio_zs)) if lio_zs else 999.0

        door_hits = int(np.sum((pts[:, 0] >= 1.35) & (pts[:, 0] <= 2.10) & (np.abs(pts[:, 1]) <= 1.20) & (pts[:, 2] >= -0.35))) if len(pts) else 0
        landmarks = check_task1_ray_landmarks()
        zero_truth = audit_zero_truth(env)

        expected_urdf_subset = {"FL_foot_joint", "FR_foot_joint", "RL_foot_joint", "RR_foot_joint", "piper_joint1", "piper_joint6"}
        joint_naming_ok = expected_urdf_subset.issubset(set(js_names)) and len(js_names) == 22

        t2_res = {
            "cloud_registered_hz": round(cld_hz, 2),
            "cloud_points_last_frame": int(len(pts)),
            "red_door_live_cloud_hits": door_hits,
            "landmark_ray_checks": landmarks,
            "joint_states_hz": round(js_hz, 2),
            "joint_states_max_dt_s": round(float(np.max(js_dt)), 4),
            "joint_states_count": len(js_names),
            "joint_naming_ok": joint_naming_ok,
            "lio_odom_hz": round(lio_hz, 2),
            "lio_z_drift_m": round(float(lio_z_drift), 5),
            "zero_truth_audit": zero_truth,
        }
        t2_res["passed"] = (
            cld_hz >= 9.0
            and door_hits > 50
            and landmarks["hanging_tv_ray_hits_at_x4p2"] > 100
            and landmarks["stair_handrail_ray_hits"] > 100
            and float(np.max(js_dt)) < 0.03
            and joint_naming_ok
            and lio_hz >= 85.0
            and lio_z_drift < 0.05
            and zero_truth["passed"]
        )
        print("[T2]", json.dumps(t2_res, indent=2), flush=True)

        # =====================================================================
        # T3: 1F Full-Chain Physical Closed-Loop Navigation (door x=2.5 + TV x=4.2 -> x >= 5.0)
        # =====================================================================
        with lock:
            lio0 = state["lio_poses"][-1]
            tr0 = state["truth_poses"][-1]
            state["plan_stamps"].clear()
            state["plan_ok_stamps"].clear()
            state["cand_stamps"].clear()
            state["plan_compute_ms"].clear()
            state["shield_reasons"].clear()
            state["shield_min_raw_clr"] = 999.0
            state["shield_hard_stop_3cm"] = 0
            state["hold_cloud_stale"] = 0
            state["mujoco_metrics"].clear()
            state["live_tv_cloud_hits_max"] = 0

        dx_goal = 5.20 - tr0[1]
        dy_goal = 0.00 - tr0[2]
        goal_lio_x = lio0[1] + dx_goal
        goal_lio_y = lio0[2] + dy_goal
        goal_lio_z = lio0[3]

        goal_pub = rospy.Publisher("/planning/goal_3d", PoseStamped, queue_size=2, latch=True)
        time.sleep(0.3)
        gmsg = PoseStamped()
        gmsg.header.stamp = rospy.Time.now()
        gmsg.header.frame_id = "world"
        gmsg.pose.position.x = goal_lio_x
        gmsg.pose.position.y = goal_lio_y
        gmsg.pose.position.z = goal_lio_z
        gmsg.pose.orientation.w = 1.0
        goal_pub.publish(gmsg)
        print(f"[T3] Published goal_3d LIO=({goal_lio_x:.3f}, {goal_lio_y:.3f}, {goal_lio_z:.3f}) -> sim=(5.20, 0.00)", flush=True)

        t3_start = time.monotonic()
        t3_timeout = 115.0
        arrived = False
        arrived_time = None
        last_print = t3_start
        while time.monotonic() - t3_start < t3_timeout:
            time.sleep(0.2)
            with lock:
                lx, ly, lz = state["lio_poses"][-1][1:4]
                tx, ty, tz = state["truth_poses"][-1][1:4]
                mj = state["mujoco_metrics"][-1] if state["mujoco_metrics"] else {}
                nc = len(state["cand_stamps"])
            err_lio = math.hypot(lx - goal_lio_x, ly - goal_lio_y)
            now = time.monotonic()
            if now - last_print >= 5.0:
                p_neg = mj.get("rod_end_neg", [0, 0, 0])
                p_pos = mj.get("rod_end_pos", [0, 0, 0])
                print(
                    f"[T3 t={now-t3_start:4.1f}s] sim=({tx:.2f},{ty:.2f},{tz:.3f}) "
                    f"lio=({lx:.2f},{ly:.2f},{lz:.3f}) err_lio={err_lio:.3f}m "
                    f"rod_z=[{min(p_neg[2],p_pos[2]):.2f},{max(p_neg[2],p_pos[2]):.2f}] "
                    f"cands={nc} rtf={mj.get('rtf')} rod_c={mj.get('rod_contacts_total')} geoms={mj.get('rod_contact_geoms', [])}",
                    flush=True,
                )
                last_print = now
            if err_lio < 0.22 and tx >= 5.0:
                arrived = True
                arrived_time = now - t3_start
                break

        t3_elapsed = time.monotonic() - t3_start
        with lock:
            lx, ly, lz = state["lio_poses"][-1][1:4]
            tx, ty, tz = state["truth_poses"][-1][1:4]
            p_stamps = list(state["plan_stamps"])
            c_stamps = list(state["cand_stamps"])
            p_ms = list(state["plan_compute_ms"])
            s_reasons = dict(state["shield_reasons"])
            s_min_clr = float(state["shield_min_raw_clr"])
            s_hard_3cm = int(state["shield_hard_stop_3cm"])
            hold_stale = int(state["hold_cloud_stale"])
            mj_list = list(state["mujoco_metrics"])
            tv_live_max = int(state["live_tv_cloud_hits_max"])

        plan_state_hz = (len(p_stamps) - 1) / max(1e-6, p_stamps[-1] - p_stamps[0]) if len(p_stamps) > 1 else 0.0
        cand_hz = len(c_stamps) / max(1e-6, t3_elapsed)
        rtfs = [m["rtf"] for m in mj_list if "rtf" in m]
        rolls = [abs(m["roll_rad"]) for m in mj_list if "roll_rad" in m]
        pitches = [abs(m["pitch_rad"]) for m in mj_list if "pitch_rad" in m]
        rod_contacts_total = mj_list[-1]["rod_contacts_total"] if mj_list else -1
        tip_zs = [m["rod_end_pos"][2] for m in mj_list if "rod_end_pos" in m]
        tip_dz_max = float(np.max(np.abs(np.diff(tip_zs)))) if len(tip_zs) > 1 else 0.0
        base_zs = [m["base_xyz"][2] for m in mj_list if "base_xyz" in m]

        err_lio = math.hypot(lx - goal_lio_x, ly - goal_lio_y)
        err_sim = math.hypot(tx - 5.20, ty - 0.00)
        t3_res = {
            "arrived": arrived,
            "elapsed_s": round(arrived_time if arrived else t3_elapsed, 2),
            "final_sim_xyz": [round(tx, 3), round(ty, 3), round(tz, 3)],
            "final_lio_xyz": [round(lx, 3), round(ly, 3), round(lz, 3)],
            "goal_error_lio_m": round(err_lio, 4),
            "goal_error_sim_m": round(err_sim, 4),
            "reached_x_ge_5m": bool(tx >= 5.0),
            "live_hanging_tv_cloud_hits_max": tv_live_max,
            "rod_contacts_total": int(rod_contacts_total),
            "min_base_z_m": round(min(base_zs), 4) if base_zs else 0.0,
            "max_abs_roll_rad": round(max(rolls), 4) if rolls else 0.0,
            "max_abs_pitch_rad": round(max(pitches), 4) if pitches else 0.0,
            "rod_tip_step_sway_m": round(tip_dz_max, 4),
            "mujoco_rtf_mean": round(float(np.mean(rtfs)), 3) if rtfs else 0.0,
            "planner_state_hz": round(plan_state_hz, 2),
            "planner_effective_cand_hz": round(cand_hz, 2),
            "planner_compute_p50_ms": round(float(np.percentile(p_ms, 50)), 2) if p_ms else 0.0,
            "planner_compute_p95_ms": round(float(np.percentile(p_ms, 95)), 2) if p_ms else 0.0,
            "hold_cloud_stale_count": hold_stale,
            "shield_3cm_trigger_count": s_hard_3cm,
            "shield_min_raw_clearance_m": round(s_min_clr, 4) if s_min_clr < 100 else None,
            "shield_reasons": s_reasons,
        }
        t3_res["passed"] = (
            arrived
            and err_lio < 0.25
            and tx >= 5.0
            and rod_contacts_total == 0
            and (min(base_zs) if base_zs else 0.0) > 0.30
            and cand_hz >= 25.0
            and hold_stale == 0
            and (float(np.mean(rtfs)) if rtfs else 0.0) >= 0.95
        )
        print("[T3]", json.dumps(t3_res, indent=2), flush=True)

        with open("/tmp/stage_a_t2_t3.json", "w") as f:
            json.dump({"T2": t2_res, "T3": t3_res}, f, indent=2)
    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=8)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        log_file.close()


if __name__ == "__main__":
    main()
