#!/usr/bin/env python3
"""Attach-only Stage 3 experiment observer; never publishes actuator commands.

The goal comes exclusively from /lio/odom. Simulator truth is subscribed by
THIS EVALUATOR ONLY, for sensor-environment injection and offline collision
evaluation. No truth pose, geometry or route is sent to a planning topic.
Run after sourcing this workspace, with its isolated ROS_MASTER_URI exported.
"""
import argparse
import bisect
import collections
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import threading
import time


BASE_HEIGHT = 0.3921332061704855
ARM_NAMES = ["piper_joint%d" % i for i in range(1, 7)]


def fields(text):
    """Extract stable key=value diagnostics, preserving the original text too."""
    result = {}
    for key, value in re.findall(r"([A-Za-z_]+)=([^\s]+)", text):
        try:
            number = float(value)
            result[key] = number if math.isfinite(number) else value
        except ValueError:
            result[key] = value
    return result


def command(args, timeout=8):
    try:
        process = subprocess.run(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                 text=True, timeout=timeout, check=False)
        return {"returncode": process.returncode, "output": process.stdout}
    except Exception as exc:
        return {"returncode": None, "output": str(exc)}


def source_identity():
    """Read-only evidence; the owning run also keeps its full source manifest."""
    result = {}
    for label, args in (("status", ["git", "-C", "/home/roy/go_local_ws", "status", "--porcelain=v1", "--untracked-files=all"]),
                        ("diff", ["git", "-C", "/home/roy/go_local_ws", "diff", "--binary", "HEAD"])):
        value = command(args, 15)
        result[label + "_sha256"] = hashlib.sha256(value["output"].encode()).hexdigest()
        result[label + "_returncode"] = value["returncode"]
        if label == "status":
            result["status_entries"] = len(value["output"].splitlines())
    return result


def graph_audit():
    nodes = command(["rosnode", "list"])
    result = {"node_list": nodes, "nodes": {}, "forbidden_subscriptions": []}
    protected = re.compile(r"whole_body_planner|safety_shield|dynamic_tracker|fastlio_world_bridge")
    for node in nodes["output"].splitlines():
        if not node.startswith("/") or not protected.search(node):
            continue
        info = command(["rosnode", "info", node])
        subscriptions = []
        in_subscriptions = False
        for line in info["output"].splitlines():
            if line.startswith("Subscriptions:"):
                in_subscriptions = True
                continue
            if in_subscriptions and line and not line.startswith(" "):
                in_subscriptions = False
            if in_subscriptions and line.strip().startswith("*"):
                topic = line.strip()[1:].strip().split()[0]
                subscriptions.append(topic)
                if re.search(r"(^/sim/|truth|^/gazebo/)", topic):
                    result["forbidden_subscriptions"].append({"node": node, "topic": topic})
        result["nodes"][node] = {"rosnode_info": info, "subscriptions": subscriptions}
    result["passed"] = (len(result["nodes"]) >= 4 and
                        not result["forbidden_subscriptions"] and
                        all(v["rosnode_info"]["returncode"] == 0 for v in result["nodes"].values()))
    return result


def pose_dict(msg):
    p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
    return {"stamp": msg.header.stamp.to_sec(), "frame": msg.header.frame_id,
            "child_frame": msg.child_frame_id, "xyz": [p.x, p.y, p.z],
            "quaternion": [q.x, q.y, q.z, q.w],
            "linear_velocity": [v.linear.x, v.linear.y, v.linear.z],
            "angular_velocity": [v.angular.x, v.angular.y, v.angular.z]}


class InjectionGeometryGuard:
    """Test-construction geometry only; never publishes scene information."""
    def __init__(self, args):
        from go_local_core.robot import Robot
        from go_local_core.payloads import payload_load
        from go_local_sim.scenes import build_scene
        self.robot = Robot();self.scene = build_scene("15", args.difficulty, args.seed)
        self.payload = payload_load(self.scene.payload)
        self.local_boxes = [(shape.owner, shape.bounding_box()) for shape in self.robot.shapes]

    def check(self, truth, joints, joints_stamp, center, size, lateral_start,
              required_robot_separation=.07):
        import numpy as np
        from scipy.spatial.transform import Rotation
        from go_local_core.geometry import box, moved, pose, rot, sat_gap
        robot = self.robot
        if truth is None or joints_stamp is None or abs(truth["stamp"]-joints_stamp)>.10:
            return {"passed": False, "reason": "evaluation_pose_joint_sync_missing"}
        if any(j.kind!="fixed" and j.name not in joints for j in robot.joints.values()):
            return {"passed": False, "reason": "evaluation_joint_geometry_missing"}
        body = pose(truth["xyz"], Rotation.from_quat(truth["quaternion"]).as_euler("xyz"))
        frames = {robot.root_link: body @ np.linalg.inv(robot.root_to_body)};stack = [robot.root_link]
        while stack:
            parent = stack.pop()
            for joint in robot.children.get(parent, []):
                frames[joint.child] = frames[parent] @ joint.T
                if joint.kind!="fixed":
                    frames[joint.child] = frames[joint.child] @ rot(joint.axis,joints[joint.name])
                stack.append(joint.child)
        shapes = [moved(shape,frames[owner]) for owner,shape in self.local_boxes]
        shapes += [moved(shape,frames["piper_link6"] @ self.payload.mount) for shape in self.payload.parts]
        obstacle = box("sensor_test_obstacle",center,size)
        robot_gap, robot_part = min((sat_gap(shape,obstacle),shape.name) for shape in shapes)
        environment_gap, environment_part = float("inf"), None
        # Validate the complete prescribed inbound/return path against walls;
        # future robot motion is not oracle-predicted or supplied to planning.
        for fraction in np.linspace(0.,1.,17):
            point = list(center);point[1] -= lateral_start*fraction
            moving_box = box("sensor_test_obstacle",point,size)
            for existing in self.scene.obstacles:
                gap = sat_gap(moving_box,existing)
                if gap<environment_gap:environment_gap,environment_part = gap,existing.name
        return {"passed": robot_gap>=required_robot_separation and environment_gap>=.03,
            "initial_robot_separation_lower_bound_m": float(robot_gap), "nearest_robot_part": robot_part,
            "environment_path_separation_lower_bound_m": float(environment_gap), "nearest_environment": environment_part,
            "required_initial_robot_separation_m": required_robot_separation,"required_environment_separation_m": .03,
            "policy": "Evaluation-only construction guard; no truth enters planner; does not guarantee future robot-obstacle separation."}


class Observer:
    def __init__(self, args):
        import rospy
        from geometry_msgs.msg import PoseStamped, Twist
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import JointState, PointCloud2
        from std_msgs.msg import Bool, String
        from trajectory_msgs.msg import JointTrajectory
        from visualization_msgs.msg import Marker
        from go_planner_msgs.msg import WholeBodyTraj, PlannerState, DynamicObstacleArray
        self.rospy, self.PoseStamped, self.Marker, self.args = rospy, PoseStamped, Marker, args
        self.lock = threading.RLock()
        self.created = time.monotonic()
        self.latest = {}
        self.counts = collections.Counter()
        self.events, self.odom, self.truth, self.commands, self.candidates = [], [], [], [], []
        self.planner_states, self.shield_states, self.dynamic_tracks, self.injections = [], [], [], []
        self.last_record = {}
        self.goal, self.goal_time, self.injection_origin = None, None, None
        self.injection_started_dt = None;self.injection_moving_s = 0.;self.injection_previous_dt = None
        self.injection_rejected = False;self.injection_guard = None
        self.injection_profile = ({"mode":"shield_challenge","offset":.8,"lateral":.9,
            "size":[.2,.2,1.2],"speed":.2,"anchor":"actual_pose_at_trigger","robot_separation":.03}
            if args.shield_challenge else {"mode":"dynamic_tracking_and_avoidance","offset":args.dynamic_offset,
                "lateral":args.dynamic_lateral_start,"size":[.4,args.dynamic_size_y,1.2],"speed":.35,
                "anchor":"initial_actual_pose","robot_separation":.07})
        self.arrived = False
        self.subscribers = [
            rospy.Subscriber("/lio/odom", Odometry, self.odom_cb, queue_size=100),
            rospy.Subscriber("/joint_states", JointState, self.joint_cb, queue_size=20),
            rospy.Subscriber("/cloud_registered", PointCloud2, self.cloud_cb, queue_size=2),
            rospy.Subscriber("/sim/ground_truth/odom", Odometry, self.truth_cb, queue_size=20),
            rospy.Subscriber("/planning/candidates/clearance_checked", WholeBodyTraj, self.candidate_cb, queue_size=20),
            rospy.Subscriber("/planning/state", PlannerState, self.state_cb, queue_size=100),
            rospy.Subscriber("/planning/control/shield_state", String, self.shield_cb, queue_size=100),
            rospy.Subscriber("/planning/FORCE_REPLAN", Bool, self.replan_cb, queue_size=100),
            rospy.Subscriber("/cmd_vel", Twist, self.cmd_cb, queue_size=100),
            rospy.Subscriber("/piper_trajectory_controller/command", JointTrajectory, self.arm_command_cb, queue_size=100),
            rospy.Subscriber("/planning/dynamic_obstacles", DynamicObstacleArray, self.dynamic_cb, queue_size=20)]
        self.goal_pub = rospy.Publisher("/planning/goal_3d", PoseStamped, queue_size=1, latch=True)
        self.obstacle_pub = rospy.Publisher("/sim/test_obstacle", Marker, queue_size=1, latch=True)
        if args.dynamic:
            try:self.injection_guard = InjectionGeometryGuard(args)
            except Exception as exc:
                self.injection_rejected = True
                self.event("sensor_only_injection_precheck_unavailable", reason=repr(exc))

    def elapsed(self):
        return time.monotonic() - self.created

    def event(self, kind, **data):
        self.events.append(dict(t=self.elapsed(), kind=kind, **data))

    def record_now(self, name, period=.045):
        now = self.elapsed()
        if now - self.last_record.get(name, -1e6) < period:
            return False
        self.last_record[name] = now
        return True

    def odom_cb(self, msg):
        with self.lock:
            self.counts["odom"] += 1
            self.latest["odom"] = pose_dict(msg)
            self.latest["odom_received"] = self.elapsed()
            if self.record_now("odom"):
                self.odom.append(dict(t=self.elapsed(), **self.latest["odom"]))

    def truth_cb(self, msg):
        with self.lock:
            self.counts["truth_eval_only"] += 1
            self.latest["truth"] = pose_dict(msg)
            if self.record_now("truth", .095):
                self.truth.append(dict(t=self.elapsed(), joints=dict(self.latest.get("joints", {})),
                                       joints_stamp=self.latest.get("joints_stamp"), **self.latest["truth"]))

    def joint_cb(self, msg):
        with self.lock:
            self.counts["joints"] += 1
            self.latest["joints"] = dict(zip(msg.name, msg.position))
            self.latest["joints_stamp"] = msg.header.stamp.to_sec()
            self.latest["joints_received"] = self.elapsed()

    def cloud_cb(self, msg):
        with self.lock:
            self.counts["cloud"] += 1
            self.latest["cloud"] = {"stamp": msg.header.stamp.to_sec(), "frame": msg.header.frame_id,
                                    "points": msg.width * msg.height, "received": self.elapsed()}

    def candidate_cb(self, msg):
        with self.lock:
            self.counts["candidate"] += 1
            self.candidates.append({"t": self.elapsed(), "stamp": msg.header.stamp.to_sec(),
                "trajectory_id": msg.trajectory_id, "snapshot_version": msg.snapshot_version,
                "goal_generation": msg.goal_generation, "dt": msg.dt.to_sec(),
                "points": [{"x": p.x, "y": p.y, "yaw": p.yaw, "hz": p.hz,
                            "q": list(p.q), "vx": p.vx, "vy": p.vy, "wz": p.wz,
                            "dq": list(p.dq)} for p in msg.points]})

    def state_cb(self, msg):
        with self.lock:
            self.counts["planner_state"] += 1
            self.planner_states.append({"t": self.elapsed(), "reason": msg.reason,
                "health": msg.health_state, "snapshot_version": msg.snapshot_version,
                "fields": fields(msg.reason)})

    def shield_cb(self, msg):
        with self.lock:
            self.counts["shield_state"] += 1
            values = fields(msg.data)
            self.shield_states.append({"t": self.elapsed(), "text": msg.data, "fields": values})
            reason = values.get("reason", msg.data)
            if self.latest.get("shield_reason") != reason:
                self.event("shield_transition", reason=reason, details=values)
                self.latest["shield_reason"] = reason

    def replan_cb(self, msg):
        with self.lock:
            self.counts["force_replan_messages"] += 1
            if msg.data:
                self.counts["force_replan_true"] += 1
            if self.latest.get("force_replan") != msg.data:
                self.event("force_replan_transition", value=msg.data,
                           shield_reason=self.latest.get("shield_reason"))
                self.latest["force_replan"] = msg.data

    def cmd_cb(self, msg):
        with self.lock:
            self.counts["cmd_vel"] += 1
            self.commands.append({"t": self.elapsed(), "vx": msg.linear.x, "vy": msg.linear.y,
                                  "wz": msg.angular.z})

    def arm_command_cb(self, msg):
        with self.lock:
            self.counts["arm_command"] += 1
            if self.record_now("arm_command", .5):
                self.event("arm_command", names=list(msg.joint_names),
                    positions=list(msg.points[-1].positions) if msg.points else [],
                    time_from_start=msg.points[-1].time_from_start.to_sec() if msg.points else None)

    def dynamic_cb(self, msg):
        with self.lock:
            self.counts["dynamic_messages"] += 1
            if msg.obstacles:
                self.counts["dynamic_nonempty"] += 1
            self.dynamic_tracks.append({"t": self.elapsed(), "stamp": msg.header.stamp.to_sec(),
                "frame": msg.header.frame_id, "tracks": [{"id": p.track_id,
                    "center": [p.center.x, p.center.y, p.center.z],
                    "velocity": [p.velocity.x, p.velocity.y, p.velocity.z],
                    "radii": [p.radii.x, p.radii.y, p.radii.z],
                    "confidence": p.confidence} for p in msg.obstacles]})

    def inputs_ready(self):
        with self.lock:
            now = self.elapsed()
            return ("odom" in self.latest and "cloud" in self.latest and
                all(n in self.latest.get("joints", {}) for n in ARM_NAMES) and
                now-self.latest.get("odom_received", -1e6) < .5 and
                now-self.latest.get("joints_received", -1e6) < .5 and
                now-self.latest["cloud"]["received"] < .5 and
                self.latest["odom"]["frame"] == "world" and
                self.latest["cloud"]["frame"] == "world")

    def publish_goal(self):
        with self.lock:
            origin = self.latest["odom"]
            self.goal = [origin["xyz"][0]+self.args.distance, origin["xyz"][1],
                         origin["xyz"][2]-BASE_HEIGHT]
            msg = self.PoseStamped();msg.header.frame_id = "world"
            msg.header.stamp = self.rospy.Time.now()
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = self.goal
            # Preserve current heading while asking for a world +X translation.
            q = origin["quaternion"]
            yaw = math.atan2(2*(q[3]*q[2]+q[0]*q[1]), 1-2*(q[1]**2+q[2]**2))
            msg.pose.orientation.z = math.sin(yaw/2);msg.pose.orientation.w = math.cos(yaw/2)
            self.goal_pub.publish(msg);self.goal_time = self.elapsed()
            self.event("goal_published_from_lio_only", goal=self.goal, lio_origin=origin)
            self.injection_origin = self.latest.get("truth")

    def inject(self, dt):
        if not self.args.dynamic or self.injection_origin is None or self.injection_rejected:
            return
        # Trigger after measured simulation motion, not merely after a wall
        # timer while the robot is already parked. This truth is used only by
        # the environment test injector and never becomes planner state.
        if self.injection_started_dt is None:
            with self.lock:
                current = self.latest.get("truth")
                moving = current is not None and math.hypot(*current["linear_velocity"][:2])>.02
                previous = dt if self.injection_previous_dt is None else self.injection_previous_dt
                self.injection_previous_dt = dt
                if moving:self.injection_moving_s += max(0.,min(.10,dt-previous))
            if dt<self.args.dynamic_delay or not moving or self.injection_moving_s<self.args.dynamic_after_moving_s:
                return
            self.injection_started_dt = dt
            if self.args.shield_challenge:
                # Independent shield test: placement is relative to the actual
                # moving robot at this instant, environment-side only.
                self.injection_origin = dict(current)
        elapsed = dt-self.injection_started_dt
        profile = self.injection_profile
        approach_s = profile["lateral"]/profile["speed"]
        total_s = 2*approach_s+3.
        if elapsed<0 or elapsed>total_s+.5:
            return
        marker = self.Marker();marker.header.frame_id = "sim_world"
        marker.header.stamp = self.rospy.Time.now();marker.ns = "stage3_sensor_only"
        marker.id = 0;marker.type = self.Marker.CUBE;marker.action = self.Marker.ADD
        marker.pose.orientation.w = 1.
        # Place the obstacle in the environment frame, without sending its
        # ground-truth location to any planner or tracker topic.
        position = self.injection_origin["xyz"]
        lateral = max(0.,profile["lateral"]-profile["speed"]*elapsed)
        if elapsed>approach_s+3.:
            lateral = min(profile["lateral"],profile["speed"]*(elapsed-approach_s-3.))
        if elapsed>total_s:
            marker.action = self.Marker.DELETE
        marker.pose.position.x = position[0]+profile["offset"]
        marker.pose.position.y = position[1]+lateral
        marker.pose.position.z = position[2]-BASE_HEIGHT+.6
        marker.scale.x, marker.scale.y, marker.scale.z = profile["size"]
        marker.color.r, marker.color.a = 1., .7
        if not self.injections:
            with self.lock:
                measured_pose = self.latest.get("truth");measured_joints = dict(self.latest.get("joints",{}))
                measured_joints_stamp = self.latest.get("joints_stamp")
            check = self.injection_guard.check(measured_pose,measured_joints,measured_joints_stamp,
                [marker.pose.position.x,marker.pose.position.y,marker.pose.position.z],
                [marker.scale.x,marker.scale.y,marker.scale.z],profile["lateral"],profile["robot_separation"])
            with self.lock:
                self.event("sensor_only_injection_geometry_precheck", **check)
                if not check["passed"]:
                    self.injection_rejected = True;return
                self.event("sensor_only_injection_triggered_after_motion", moving_duration_s=self.injection_moving_s,
                           goal_elapsed_s=dt, profile=profile)
            marker.header.stamp = self.rospy.Time.now()
        self.obstacle_pub.publish(marker)
        with self.lock:
            record = {"t": self.elapsed(), "action": marker.action,
                      "ros_stamp": marker.header.stamp.to_sec(),
                      "center": [marker.pose.position.x, marker.pose.position.y, marker.pose.position.z],
                      "size": [marker.scale.x, marker.scale.y, marker.scale.z]}
            self.injections.append(record)
            if len(self.injections) == 1:
                self.event("sensor_only_obstacle_inserted", obstacle=record)

    def run(self):
        wait_end = time.monotonic()+self.args.startup_timeout
        while not self.rospy.is_shutdown() and time.monotonic() < wait_end:
            if self.inputs_ready() and self.goal_pub.get_num_connections():
                break
            time.sleep(.05)
        if not self.inputs_ready():
            self.event("startup_timeout", available=list(self.latest))
            return
        # Receive a short settled baseline before using the LIO pose as origin.
        time.sleep(self.args.settle)
        self.publish_goal()
        within_since = None
        while not self.rospy.is_shutdown() and self.elapsed()-self.goal_time < self.args.duration:
            dt = self.elapsed()-self.goal_time
            self.inject(dt)
            with self.lock:
                current = self.latest.get("odom", {}).get("xyz")
                error = math.hypot(current[0]-self.goal[0], current[1]-self.goal[1]) if current else float("inf")
                fresh = self.elapsed()-self.latest.get("odom_received", -1e6) < .2
                if fresh and error <= self.args.tolerance:
                    within_since = self.elapsed() if within_since is None else within_since
                    if self.elapsed()-within_since >= 1.:
                        if not self.arrived:
                            self.event("goal_arrived_held_one_second", error_m=error)
                        self.arrived = True
                        completed_injection = (self.injection_started_dt is not None and
                            dt>self.injection_started_dt+2*self.injection_profile["lateral"]/self.injection_profile["speed"]+3.5)
                        if not self.args.dynamic or completed_injection:
                            break
                else:
                    within_since = None
            time.sleep(.05)
        # Never issue manual cmd_vel or a replacement truth-derived goal.
        # The parent test runner owns launch teardown; goal holds in controller.
        if self.args.dynamic:
            marker = self.Marker();marker.header.frame_id = "sim_world";marker.header.stamp = self.rospy.Time.now();marker.action = self.Marker.DELETE
            self.obstacle_pub.publish(marker)
            with self.lock:
                self.injections.append({"t": self.elapsed(), "action": self.Marker.DELETE,
                                        "ros_stamp": marker.header.stamp.to_sec()})
        self.event("observation_complete", arrived=self.arrived)

    def snapshot(self):
        with self.lock:
            # JSON round trip is a safe immutable copy before expensive offline evaluation.
            cutoff = self.elapsed()
            return json.loads(json.dumps({"goal": self.goal, "goal_time": self.goal_time,
                "capture_window": {"start_monotonic_relative_s": 0., "end_monotonic_relative_s": cutoff,
                    "goal_to_capture_end_s": cutoff-self.goal_time if self.goal_time is not None else None,
                    "post_capture_motion_evaluated": False,
                    "lifecycle": "Atomic immutable snapshot; parent owns simulator teardown. No claim covers motion after this cutoff."},
                "arrived": self.arrived, "counts": dict(self.counts), "events": self.events,
                "odom": self.odom, "truth_evaluation_only": self.truth, "commands": self.commands,
                "candidates": self.candidates, "planner_states": self.planner_states,
                "shield_states": self.shield_states, "dynamic_tracks": self.dynamic_tracks,
                "sensor_only_injections": self.injections}, allow_nan=False))

    def publish_post_capture_hold(self):
        """Request a new measured-position goal, outside the tested time window.

        This is not an actuator command, uses no simulator truth, and does not
        overwrite the original test goal or captured evidence. The controller
        still owns freshness, safety filtering and the resulting stop.
        """
        with self.lock:
            origin = self.latest.get("odom")
            if origin is None or self.elapsed()-self.latest.get("odom_received", -1e6) > .3:
                return {"issued": False, "reason": "fresh_lio_pose_unavailable", "t": self.elapsed()}
            msg = self.PoseStamped();msg.header.frame_id = "world";msg.header.stamp = self.rospy.Time.now()
            msg.pose.position.x, msg.pose.position.y = origin["xyz"][:2]
            msg.pose.position.z = origin["xyz"][2]-BASE_HEIGHT
            q = origin["quaternion"]
            yaw = math.atan2(2*(q[3]*q[2]+q[0]*q[1]), 1-2*(q[1]**2+q[2]**2))
            msg.pose.orientation.z = math.sin(yaw/2);msg.pose.orientation.w = math.cos(yaw/2)
            self.goal_pub.publish(msg)
            return {"issued": True, "t": self.elapsed(), "source": "lio_pose_only",
                "source_stamp": origin["stamp"], "goal": [msg.pose.position.x,msg.pose.position.y,msg.pose.position.z],
                "note": "Post-test hold request, not a guaranteed stop; excluded from the original run's arrival/braking results."}


def collision_evaluation(data, args):
    """Offline conservative boxes, not a physics-engine collision certificate."""
    result = {"status": "MISSING", "scope": "sampled URDF bounding boxes and payload vs scene/injected boxes; excludes intentional ground contacts",
              "continuous_collision_proof": False, "physics_contact_sensor": "MISSING"}
    try:
        import numpy as np
        from scipy.spatial.transform import Rotation
        from go_local_core.robot import Robot
        from go_local_core.geometry import box, moved, pose, rot, sat_gap
        from go_local_core.payloads import payload_load
        from go_local_sim.scenes import build_scene
        robot = Robot();scene = build_scene("15", args.difficulty, args.seed)
        payload = payload_load(scene.payload)
        local_boxes = [(s.owner, s.bounding_box()) for s in robot.shapes]
        minimum, minimum_pair = float("inf"), None
        tested, skipped, overlaps = 0, 0, []
        injections, ii, active = data["sensor_only_injections"], 0, None
        for sample in data["truth_evaluation_only"]:
            values = sample["joints"]
            if any(j.kind != "fixed" and j.name not in values for j in robot.joints.values()):
                skipped += 1;continue
            if sample["joints_stamp"] is None or abs(sample["stamp"]-sample["joints_stamp"]) > .10:
                skipped += 1;continue
            q = sample["quaternion"]
            rpy = Rotation.from_quat(q).as_euler("xyz")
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
            # payload.mount transforms payload-local coordinates into the tool.
            # The online FK returns links[6] as the tool frame. The canonical
            # six-joint URDF terminates at piper_link6 (there is no gripper_base).
            tool = "piper_link6"
            if tool not in frames:
                raise ValueError("MISSING canonical end effector frame")
            geometries += [moved(shape, frames[tool] @ payload.mount) for shape in payload.parts]
            while ii < len(injections) and injections[ii]["t"] <= sample["t"]:
                active = injections[ii] if injections[ii]["action"] == 0 else None;ii += 1
            obstacles = list(scene.obstacles)
            if active:
                obstacles.append(box("sensor_test_obstacle", active["center"], active["size"]))
            sample_min, pair = float("inf"), None
            for geometry in geometries:
                for obstacle in obstacles:
                    # Circumsphere separation is already a conservative lower
                    # bound. Only close/overlapping spheres need the tighter SAT.
                    bound = float(np.linalg.norm(geometry.center-obstacle.center)-
                                  np.linalg.norm(geometry.half)-np.linalg.norm(obstacle.half))
                    gap = bound if bound > .5 else sat_gap(geometry, obstacle)
                    if gap < sample_min:
                        sample_min, pair = gap, [geometry.name, obstacle.name]
            tested += 1
            if sample_min < minimum:
                minimum, minimum_pair = sample_min, {"t": sample["t"], "pair": pair}
            if sample_min <= 0:
                overlaps.append({"t": sample["t"], "separation_lower_bound_m": sample_min, "pair": pair})
        result.update(status="sampled_conservative_boxes" if tested else "MISSING", samples=tested,
            skipped_samples=skipped, min_clearance_lower_bound_m=minimum if math.isfinite(minimum) else None,
            nearest_pair=minimum_pair, conservative_overlap_samples=overlaps,
            sampled_zero_overlap=bool(tested and not overlaps),
            evaluated_sample_fraction=tested/max(1, tested+skipped),
            note="Bounding-box overlap is conservative, not proof of real mesh penetration; no-overlap applies only at recorded samples.")
    except Exception as exc:
        result["reason"] = str(exc)
    return result


def classify_first_stop_cause(shield_states, response_t, low_start, confirmed_t):
    """Attribute the measured first sustained stop, not an earlier soft warning.

    A raw-cloud slowdown followed by candidate expiration is a candidate-age
    stop. It must not count as a demonstrated raw-cloud-triggered brake.
    """
    result = {"first_sustained_stop_reason": None, "first_sustained_stop_reason_since_t": None,
        "first_sustained_stop_t": low_start, "first_sustained_stop_confirmed_t": confirmed_t,
        "raw_triggered_sustained_stop_verified": False,
        "stop_cause_policy": "Raw-cloud cause and near-zero command must persist throughout the measured low-speed confirmation; non-raw holds receive no raw-brake credit."}
    if low_start is None or confirmed_t is None:
        result["raw_brake_attribution_failure"] = "no_measured_sustained_stop"
        return result
    states = sorted(shield_states, key=lambda item: item["t"])
    times = [item["t"] for item in states]
    index = bisect.bisect_right(times, low_start)-1
    if index < 0 or low_start-times[index] > .08:
        result["raw_brake_attribution_failure"] = "missing_fresh_shield_state_at_stop"
        return result
    reason = str(states[index]["fields"].get("reason", "MISSING"))
    beginning = index
    while beginning > 0 and states[beginning-1]["fields"].get("reason") == reason:
        beginning -= 1
    result["first_sustained_stop_reason"] = reason
    result["first_sustained_stop_reason_since_t"] = states[beginning]["t"]
    window = [states[index]]+[item for item in states[index+1:] if item["t"] <= confirmed_t]
    result["stop_confirmation_reason_counts"] = dict(collections.Counter(
        str(item["fields"].get("reason", "MISSING")) for item in window))
    result["stop_confirmation_shield_max_gap_s"] = max(
        [low_start-window[0]["t"], confirmed_t-window[-1]["t"]]+
        [b["t"]-a["t"] for a,b in zip(window,window[1:])])
    raw_causes = all(str(item["fields"].get("reason", "")).startswith("raw_cloud_") and
                     "force_replan" in str(item["fields"].get("reason", "")) for item in window)
    zero_commands = all(isinstance(item["fields"].get("speed"), (int,float)) and
                        abs(item["fields"]["speed"]) <= .01 for item in window)
    result["raw_triggered_sustained_stop_verified"] = bool(
        raw_causes and zero_commands and result["stop_confirmation_shield_max_gap_s"] <= .08)
    result["raw_brake_attribution_failure"] = (None if result["raw_triggered_sustained_stop_verified"] else
        "non_raw_control_reason_caused_or_interrupted_stop" if not raw_causes else
        "nonzero_command_during_stop_confirmation" if not zero_commands else "shield_state_gap")
    result["first_raw_response_to_stop_reason_change_s"] = states[beginning]["t"]-response_t
    return result


def summarize(data, args):
    goal, gt = data["goal"], data["goal_time"]
    samples = [p for p in data["odom"] if gt is not None and p["t"] >= gt]
    errors = [math.hypot(p["xyz"][0]-goal[0], p["xyz"][1]-goal[1]) for p in samples] if goal else []
    values = [p["fields"] for p in data["planner_states"]]
    clearance = [p["clearance_m"] for p in values if isinstance(p.get("clearance_m"), (int, float))]
    astar = [p["astar_guide_cells"] for p in values if isinstance(p.get("astar_guide_cells"), (int, float))]
    commands = [p for p in data["commands"] if gt is not None and p["t"] >= gt]
    shield_reasons = collections.Counter(p["fields"].get("reason", p["text"]) for p in data["shield_states"])
    planner_reasons = collections.Counter(p["reason"].split()[0] if p["reason"] else "empty" for p in data["planner_states"])
    result = {"arrived_within_tolerance_for_one_second": data["arrived"], "tolerance_m": args.tolerance,
        "test_kind": ("independent_raw_cloud_shield_challenge" if getattr(args,"shield_challenge",False) else
                      "dynamic_tracking_and_avoidance" if args.dynamic else "goal_arrival_baseline"),
        "final_xy_error_m": errors[-1] if errors else None, "minimum_xy_error_m": min(errors) if errors else None,
        "actual_lio_displacement_m": math.hypot(samples[-1]["xyz"][0]-samples[0]["xyz"][0],
            samples[-1]["xyz"][1]-samples[0]["xyz"][1]) if len(samples)>1 else 0.,
        "candidate_count": len(data["candidates"]), "minimum_predicted_discrete_clearance_m": min(clearance) if clearance else None,
        "astar_guide_cells_max": max(astar) if astar else None,
        "nonzero_command_count": sum(math.hypot(p["vx"], p["vy"])>1e-3 or abs(p["wz"])>1e-3 for p in commands),
        "planner_reason_counts": dict(planner_reasons), "shield_reason_counts": dict(shield_reasons),
        "dynamic_injection_requested": args.dynamic, "dynamic_nonempty_messages": data["counts"].get("dynamic_nonempty", 0)}
    truth = [p for p in data["truth_evaluation_only"] if gt is not None and p["t"] >= gt]
    result["actual_truth_displacement_m_evaluation_only"] = (math.hypot(truth[-1]["xyz"][0]-truth[0]["xyz"][0],
        truth[-1]["xyz"][1]-truth[0]["xyz"][1]) if len(truth)>1 else None)
    first_injection = data["sensor_only_injections"][0]["t"] if data["sensor_only_injections"] else None
    obstacle_brakes = [p for p in data["shield_states"] if "raw_cloud" in str(p["fields"].get("reason", "")) and
        "force_replan" in str(p["fields"].get("reason", "")) and
        (not args.dynamic or (first_injection is not None and p["t"] >= first_injection))]
    result["raw_cloud_obstacle_force_replan_seen"] = bool(obstacle_brakes)
    result["first_obstacle_force_replan_t"] = obstacle_brakes[0]["t"] if obstacle_brakes else None
    result["first_raw_cloud_response_reason"] = obstacle_brakes[0]["fields"].get("reason") if obstacle_brakes else None
    result["first_raw_cloud_response_kind"] = ("soft_slowdown" if obstacle_brakes and
        "slowdown" in str(obstacle_brakes[0]["fields"].get("reason", "")) else
        "raw_stop_request" if obstacle_brakes else None)
    result["raw_triggered_sustained_stop_verified"] = False
    if obstacle_brakes:
        brake = obstacle_brakes[0]["t"]
        # /lio/odom's twist may remain zero even when its pose moves. Never use
        # that field as proof of stopping. Prefer evaluator-only truth positions
        # and estimate speed over >=0.10 s from actual displacement.
        motion_source = truth if len(truth)>2 else samples
        speeds, left = [], 0
        for right, point in enumerate(motion_source):
            while left+1<right and motion_source[left+1]["t"] <= point["t"]-.15:
                left += 1
            interval = point["t"]-motion_source[left]["t"]
            if .10 <= interval <= .35:
                distance = math.hypot(point["xyz"][0]-motion_source[left]["xyz"][0],
                                      point["xyz"][1]-motion_source[left]["xyz"][1])
                speeds.append({"t": point["t"], "speed": distance/interval, "point": point})
        prior = [p for p in speeds if brake-.5 <= p["t"] < brake]
        result["moving_before_obstacle_brake"] = any(p["speed"]>.02 for p in prior)
        result["braking_measurement_source"] = ("simulator_truth_pose_finite_difference_EVALUATION_ONLY"
            if motion_source is truth else "lio_pose_finite_difference")
        result["braking_speed_estimation_window_s"] = "0.10 to 0.35 (nominal 0.15)"
        stopped, low_start = None, None
        for point in speeds:
            if point["t"] < brake:
                continue
            if point["speed"] <= .01:
                low_start = point["t"] if low_start is None else low_start
                if point["t"]-low_start >= .3:
                    stopped = point;break
            else:
                low_start = None
        following = [p for p in motion_source if brake <= p["t"] <= (stopped["t"] if stopped else brake)]
        result["first_brake_to_low_speed_s"] = low_start-brake if stopped else None
        result["low_speed_confirmed_dwell_s"] = stopped["t"]-low_start if stopped else None
        result["actual_path_distance_after_first_brake_m"] = (sum(math.hypot(b["xyz"][0]-a["xyz"][0],
            b["xyz"][1]-a["xyz"][1]) for a,b in zip(following,following[1:])) if stopped and following else None)
        result["brake_distance_sampling_note"] = "Distance starts at first recorded pose after shield event; capture period bounds the omitted initial interval."
        result["legacy_brake_field_scope"] = "Legacy first_brake fields measure first raw response to any subsequent stop; they do not by themselves establish raw-brake causation."
        result.update(classify_first_stop_cause(data["shield_states"], brake,
            low_start if stopped else None, stopped["t"] if stopped else None))
    result["map_detection_to_brake_latency_ms"] = "MISSING: no shared map-obstacle detection identity; do not substitute injection or tracker time"
    def percentiles(values):
        values = sorted(v for v in values if isinstance(v, (int, float)) and math.isfinite(v) and v > 0.)
        if not values:
            return "MISSING"
        def value(p):
            position = (len(values)-1)*p
            lo, hi = int(math.floor(position)), int(math.ceil(position))
            return values[lo]+(values[hi]-values[lo])*(position-lo)
        return {"count": len(values), "p50": value(.5), "p95": value(.95), "p99": value(.99), "max": values[-1]}
    result["shield_cycle_ms"] = percentiles([p["fields"].get("cycle_ms") for p in data["shield_states"]])
    result["shield_compute_ms"] = percentiles([p["fields"].get("compute_ms") for p in data["shield_states"]])
    result["planner_compute_ms"] = percentiles([p.get("compute_ms") for p in values])
    candidate_times = [p["t"] for p in data["candidates"]]
    result["checked_candidate_active_span_hz"] = ((len(candidate_times)-1)/(candidate_times[-1]-candidate_times[0])
        if len(candidate_times)>1 and candidate_times[-1]>candidate_times[0] else 0.)
    capture_s = data.get("capture_window", {}).get("goal_to_capture_end_s")
    if not capture_s:
        capture_s = args.duration
    # A burst of candidates followed by 25 s of starvation is NOT a sustained
    # planning frequency. The primary metric includes the complete goal run.
    result["effective_checked_candidate_hz"] = len(candidate_times)/capture_s if capture_s>0 else 0.
    result["checked_candidate_rate_denominator_s"] = capture_s
    result["dynamic_injection_tracking_match"] = match_injected_obstacle(data, args)
    if getattr(args,"shield_challenge",False):
        result["scope_note"] = "Independent shield challenge, not a successful dynamic-avoidance or Stage4 claim."
    return result


def match_injected_obstacle(data, args):
    """Evaluator-only association; never supplies oracle states to the planner.

    A nonempty tracker array is not evidence that the injected object was
    tracked. Require time-aligned centre, direction, speed and size agreement.
    """
    frames = data.get("dynamic_tracks", [])
    positives = [f for f in frames if f.get("tracks")]
    result = {"status": "not_requested" if not args.dynamic else "MISSING",
        "nonempty_messages": len(positives), "matched_moving_messages": 0,
        "passed": False, "matched_track_ids": [],
        "policy": "Offline evaluation only; injected truth is never sent to a planner/tracker input.",
        "thresholds": {"center_3d_error_m": .5, "velocity_direction_cosine_min": .5,
            "velocity_speed_range_m_s": [.10, 1.05], "minimum_matched_messages": 3,
            "minimum_track_match_span_s": .15, "radii_range": "0.06 through obstacle_half_extent+0.35"}}
    if not args.dynamic:
        result["static_baseline_false_positive_candidate_messages"] = len(positives)
        result["static_baseline_track_ids"] = sorted({int(t["id"]) for f in positives for t in f["tracks"]})
        result["note"] = "No test obstacle was injected; nonempty output is not credited as dynamic-tracking success. Check any independently activated scene events separately."
        return result
    injections = data.get("sensor_only_injections", [])
    goal_event = next((e for e in data.get("events", []) if e.get("kind") == "goal_published_from_lio_only"), None)
    truth = data.get("truth_evaluation_only", [])
    if not injections or goal_event is None or not truth:
        result["reason"] = "injection, paired initial LIO/truth or tracking evidence missing"
        return result
    lio = goal_event["lio_origin"]
    anchor = min(truth, key=lambda p: abs(p["stamp"]-lio["stamp"]))
    pair_dt = abs(anchor["stamp"]-lio["stamp"])
    result["initial_pose_pair_dt_s"] = pair_dt
    if pair_dt > .15:
        result["reason"] = "initial LIO/truth alignment timestamps exceed0.15s"
        return result
    def yaw(p):
        x,y,z,w = p["quaternion"]
        return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    angle = yaw(lio)-yaw(anchor);c,s = math.cos(angle),math.sin(angle)
    def world_point(point):
        dx,dy = point[0]-anchor["xyz"][0],point[1]-anchor["xyz"][1]
        return [lio["xyz"][0]+c*dx-s*dy,lio["xyz"][1]+s*dx+c*dy,
                lio["xyz"][2]+point[2]-anchor["xyz"][2]]
    # Old artifacts lack injection ROS stamps; only reconstruct the clock
    # offset when the recorded pose stream demonstrates stable clocks.
    offsets = sorted(p["stamp"]-p["t"] for p in truth)
    offset = offsets[len(offsets)//2]
    spread = offsets[-1]-offsets[0]
    if any("ros_stamp" not in p for p in injections) and spread > .15:
        result["reason"] = "cannot align old injection timestamps across unstable clocks"
        return result
    schedule = sorted((dict(p, stamp=p.get("ros_stamp",p["t"]+offset)) for p in injections), key=lambda p:p["stamp"])
    stamps = [p["stamp"] for p in schedule]
    result["pre_injection_nonempty_messages"] = sum(f["stamp"]<stamps[0] for f in positives)
    records, matches_by_id = [], collections.defaultdict(list)
    unmatched, moving_frames = 0, 0
    for frame in frames:
        index = bisect.bisect_right(stamps, frame["stamp"])-1
        if index<0 or schedule[index]["action"] != 0:
            continue
        current = schedule[index]
        if frame["stamp"]-current["stamp"] > .25:
            continue
        previous = index
        while previous>0 and current["stamp"]-schedule[previous]["stamp"]<.12 and schedule[previous-1]["action"]==0:
            previous -= 1
        delta = current["stamp"]-schedule[previous]["stamp"]
        if delta < .08:
            continue
        expected = world_point(current["center"]);old = world_point(schedule[previous]["center"])
        velocity = [(a-b)/delta for a,b in zip(expected,old)]
        expected_speed = math.hypot(*velocity[:2])
        if expected_speed < .10:
            continue
        moving_frames += 1
        matched = False
        for track in frame["tracks"]:
            err = math.sqrt(sum((a-b)**2 for a,b in zip(expected,track["center"])))
            speed = math.hypot(*track["velocity"][:2])
            cosine = sum(a*b for a,b in zip(velocity[:2],track["velocity"][:2]))/max(expected_speed*speed,1e-9)
            size_ok = all(.06<=r<=size*.5+.35 for r,size in zip(track["radii"],current["size"]))
            good = err<=.5 and cosine>=.5 and .10<=speed<=1.05 and size_ok and abs(track["velocity"][2])<=.5
            records.append({"t": frame["t"], "stamp": frame["stamp"], "track_id": track["id"],
                "center_error_m": err, "direction_cosine": cosine, "estimated_speed_m_s": speed,
                "expected_speed_m_s": expected_speed, "size_plausible": size_ok, "matched": good})
            if good:
                matches_by_id[int(track["id"])].append(frame["stamp"]);matched = True
        if matched:
            result["matched_moving_messages"] += 1
        elif frame["tracks"]:
            unmatched += 1
    persistent = {key: values for key,values in matches_by_id.items()
                  if len(values)>=3 and max(values)-min(values)>=.15}
    result.update(status="evaluated", matched_track_ids=sorted(matches_by_id),
        persistent_matched_track_ids=sorted(persistent), moving_injection_observed_frames=moving_frames,
        unmatched_nonempty_messages_during_motion=unmatched, comparisons=records,
        passed=bool(persistent), clock_offset_spread_s=spread,
        initial_alignment="paired initial truth-to-LIO SE2 and Z translation, evaluator only")
    return result


def run_passed(data, args):
    collision, summary = data["collision_evaluation"], data["summary"]
    return bool(data["arrived"] and data["zero_truth_audit"]["passed"] and
        data["original_status_and_diff_unchanged"] and collision.get("sampled_zero_overlap") and
        collision.get("samples", 0) >= 5 and collision.get("evaluated_sample_fraction", 0) >= .95 and
        (not args.dynamic or (summary["dynamic_injection_tracking_match"]["passed"] and
                              summary["raw_cloud_obstacle_force_replan_seen"] and
                              summary.get("moving_before_obstacle_brake") and
                              summary.get("first_brake_to_low_speed_s") is not None and
                              summary.get("raw_triggered_sustained_stop_verified", False))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--distance", type=float, default=1.)
    parser.add_argument("--duration", type=float, default=35.)
    parser.add_argument("--startup-timeout", type=float, default=20.)
    parser.add_argument("--settle", type=float, default=2.)
    parser.add_argument("--tolerance", type=float, default=.08)
    parser.add_argument("--dynamic", action="store_true")
    parser.add_argument("--shield-challenge", action="store_true",
        help="Independent near-robot raw-cloud shield challenge; implies --dynamic, not an avoidance-success test")
    parser.add_argument("--dynamic-delay", type=float, default=1., help="Earliest injection time after goal")
    parser.add_argument("--dynamic-offset", type=float, default=1.1, help="Test box X offset from initial simulator position")
    parser.add_argument("--dynamic-lateral-start", type=float, default=.8)
    parser.add_argument("--dynamic-size-y", type=float, default=.4)
    parser.add_argument("--dynamic-after-moving-s", type=float, default=1., help="Require this much actual motion before injection")
    parser.add_argument("--difficulty", default="easy")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--replay-json", help="Re-evaluate existing evidence offline; never connect to ROS")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    if args.shield_challenge:args.dynamic = True
    if args.distance <= 0 or args.duration <= 0 or args.tolerance <= 0:
        parser.error("distance, duration and tolerance must be positive")
    if args.dynamic_lateral_start<=0 or args.dynamic_size_y<=0 or args.dynamic_after_moving_s<0 or args.dynamic_delay<0:
        parser.error("dynamic lateral start/size must be positive; motion duration and delay must be nonnegative")
    if args.replay_json:
        source = Path(args.replay_json).expanduser().resolve()
        output = Path(args.output).expanduser().resolve()
        if source == output:
            parser.error("offline reevaluation must write a new file, not overwrite source evidence")
        original = source.read_bytes();data = json.loads(original)
        run_args = argparse.Namespace(**data["arguments"])
        data["reevaluation"] = {"source": str(source), "source_sha256": hashlib.sha256(original).hexdigest(),
            "previous_collision_evaluation": data.get("collision_evaluation"),
            "source_run_audit_preserved": True,
            "scope": "Only recorded sample timestamps are reevaluated; no new ROS inputs or motion."}
        if "capture_window" not in data:
            record_times = [p["t"] for key in ("events", "odom", "truth_evaluation_only", "commands",
                "candidates", "planner_states", "shield_states", "dynamic_tracks", "sensor_only_injections")
                for p in data.get(key, [])]
            data["capture_window"] = {"start_monotonic_relative_s": 0.,
                "end_monotonic_relative_s": max(record_times) if record_times else 0.,
                "inferred_from_existing_record_timestamps": True, "post_capture_motion_evaluated": False}
        data["summary"] = summarize(data, run_args)
        data["collision_evaluation"] = collision_evaluation(data, run_args)
        data["stage3_run_passed"] = run_passed(data, run_args)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(data, indent=2, allow_nan=False)+"\n")
        print(json.dumps({"artifact": str(output), "summary": data["summary"],
            "collision_evaluation": data["collision_evaluation"], "stage3_run_passed": data["stage3_run_passed"]}, indent=2))
        return 0 if data["stage3_run_passed"] else 2
    import rospy
    rospy.init_node("stage3_closed_loop_evaluator", anonymous=True)
    before = source_identity()
    observer = Observer(args)
    exception = None
    try:
        observer.run()
    except Exception as exc:
        exception = repr(exc)
    data = observer.snapshot()
    try:
        data["post_capture_hold"] = observer.publish_post_capture_hold()
    except Exception as exc:
        data["post_capture_hold"] = {"issued": False, "reason": repr(exc), "t": observer.elapsed()}
    # Stop observation before potentially slow audits/model evaluation. The
    # captured lists are immutable copies; planner motion outside this explicit
    # time window is neither included nor silently claimed as tested.
    for subscriber in observer.subscribers:
        subscriber.unregister()
    data["capture_window"]["subscribers_unregistered_after_snapshot"] = True
    audit = graph_audit()
    after = source_identity()
    data.update(schema="stage3_closed_loop_observer_v1", arguments=vars(args),
        ros_master_uri=os.environ.get("ROS_MASTER_URI"), exception=exception,
        zero_truth_audit=audit, original_repository_before=before, original_repository_after=after,
        original_status_and_diff_unchanged=before == after,
        truth_policy="Only this evaluator and simulator sensor source consume truth; evaluator never publishes truth to planning/control topics.")
    data["summary"] = summarize(data, args)
    # Save evidence before optional model imports/evaluation so evaluation
    # failures cannot destroy a run's primary timeline.
    output = Path(args.output).expanduser().resolve();output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(data, indent=2, allow_nan=False)+"\n")
    data["collision_evaluation"] = collision_evaluation(data, args)
    data["stage3_run_passed"] = run_passed(data, args)
    data["stage3_scope_note"] = "Per-run sampled simulation evidence only; not continuous certification, Stage4, real-hardware safety or the 40ms/0.20m performance acceptance."
    output.write_text(json.dumps(data, indent=2, allow_nan=False)+"\n")
    print(json.dumps({"artifact": str(output), "summary": data["summary"],
        "collision_evaluation": data["collision_evaluation"], "stage3_run_passed": data["stage3_run_passed"]}, indent=2))
    return 0 if data["stage3_run_passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
