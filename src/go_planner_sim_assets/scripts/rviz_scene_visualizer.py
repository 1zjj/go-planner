#!/usr/bin/env python3
"""Visualization-only RViz payload and scene geometry publisher.

Publishes ONLY RViz display topics:
  - /vis/payload_marker      (visualization_msgs/Marker, frame_id: piper_link6)
  - /sim/vis_scene_markers   (visualization_msgs/MarkerArray, frame_id: world)
  - /vis/executed_path       (nav_msgs/Path, frame_id: world, from /lio/odom)

No planner, tracker, or safety-shield node subscribes to any of these topics.
All planning/control remains 100% driven by FAST-LIO2 (/lio/odom & /cloud_registered).
"""
import math
import threading
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from tf.transformations import euler_from_quaternion, quaternion_from_euler, quaternion_from_matrix
from visualization_msgs.msg import Marker, MarkerArray

from go_local_core.payloads import payload_load
from go_local_sim.scenes import build_scene


def yaw_from_quat(q):
    return euler_from_quaternion([q.x, q.y, q.z, q.w])[2]


def make_cube(ns, mid, frame_id, stamp, xyz, quat, size, rgba):
    m = Marker()
    m.header.frame_id = frame_id
    m.header.stamp = stamp
    m.ns = ns
    m.id = int(mid)
    m.type = Marker.CUBE
    m.action = Marker.ADD
    m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, xyz)
    m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = map(float, quat)
    m.scale.x, m.scale.y, m.scale.z = map(float, size)
    m.color.r, m.color.g, m.color.b, m.color.a = map(float, rgba)
    m.lifetime = rospy.Duration(0.0)
    return m


class RvizSceneVisualizer:
    def __init__(self):
        self.task = str(rospy.get_param("~task", "15"))
        self.difficulty = str(rospy.get_param("~difficulty", "easy"))
        self.seed = int(rospy.get_param("~seed", 0))
        self.scene = build_scene(self.task, self.difficulty, self.seed)
        self.payload = payload_load(self.scene.payload)

        self.lock = threading.Lock()
        self.latest_lio = None
        self.latest_truth = None
        self.T_world_sim = None
        self.anchor_dyaw = 0.0
        self.test_obstacles = {}
        self.path_msg = Path()
        self.path_msg.header.frame_id = "world"
        self.last_path_xy = None

        self.payload_pub = rospy.Publisher("/vis/payload_marker", Marker, queue_size=2, latch=True)
        self.scene_pub = rospy.Publisher("/sim/vis_scene_markers", MarkerArray, queue_size=2, latch=True)
        self.path_pub = rospy.Publisher("/vis/executed_path", Path, queue_size=2)

        rospy.Subscriber("/lio/odom", Odometry, self._lio_cb, queue_size=20)
        rospy.Subscriber("/sim/ground_truth/odom", Odometry, self._truth_cb, queue_size=20)
        rospy.Subscriber("/sim/test_obstacle", Marker, self._test_obs_cb, queue_size=20)

        self.timer = rospy.Timer(rospy.Duration(0.5), self._publish_visuals)
        rospy.loginfo("RViz visualizer ready (task=%s, payload=%s): /vis/payload_marker & /sim/vis_scene_markers.",
                      self.task, self.payload.name)

    def _try_anchor(self):
        if self.T_world_sim is not None or self.latest_lio is None or self.latest_truth is None:
            return
        lp = self.latest_lio.pose.pose
        tp = self.latest_truth.pose.pose
        dyaw = yaw_from_quat(lp.orientation) - yaw_from_quat(tp.orientation)
        c, s = math.cos(dyaw), math.sin(dyaw)
        R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=float)
        p_lio = np.array([lp.position.x, lp.position.y, lp.position.z], dtype=float)
        p_sim = np.array([tp.position.x, tp.position.y, tp.position.z], dtype=float)
        T = np.eye(4, dtype=float)
        T[:3, :3] = R
        T[:3, 3] = p_lio - R @ p_sim
        self.T_world_sim = T
        self.anchor_dyaw = dyaw
        rospy.loginfo("RViz visual scene aligned to FAST-LIO2 world anchor (t=[%.3f, %.3f, %.3f], dyaw=%.3f rad).",
                      T[0, 3], T[1, 3], T[2, 3], dyaw)

    def _lio_cb(self, msg):
        with self.lock:
            self.latest_lio = msg
            self._try_anchor()
            p = msg.pose.pose.position
            if self.last_path_xy is None or math.hypot(p.x - self.last_path_xy[0], p.y - self.last_path_xy[1]) >= 0.04:
                self.last_path_xy = (p.x, p.y)
                ps = PoseStamped()
                ps.header = msg.header
                ps.pose = msg.pose.pose
                self.path_msg.header.stamp = msg.header.stamp
                self.path_msg.poses.append(ps)
                if len(self.path_msg.poses) > 1500:
                    self.path_msg.poses = self.path_msg.poses[-1500:]
                self.path_pub.publish(self.path_msg)

    def _truth_cb(self, msg):
        with self.lock:
            self.latest_truth = msg
            self._try_anchor()

    def _test_obs_cb(self, msg):
        with self.lock:
            if msg.action == Marker.DELETEALL:
                self.test_obstacles.clear()
            elif msg.action == Marker.DELETE:
                self.test_obstacles.pop(int(msg.id), None)
            else:
                self.test_obstacles[int(msg.id)] = (
                    [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z],
                    [msg.scale.x, msg.scale.y, msg.scale.z],
                )

    def _sim_box_to_world(self, center_sim, rot_sim=None):
        p = self.T_world_sim @ np.array([center_sim[0], center_sim[1], center_sim[2], 1.0], dtype=float)
        if rot_sim is not None:
            T_rot = np.eye(4, dtype=float)
            T_rot[:3, :3] = self.T_world_sim[:3, :3] @ np.asarray(rot_sim, dtype=float)
            q = quaternion_from_matrix(T_rot)
        else:
            q = quaternion_from_euler(0.0, 0.0, self.anchor_dyaw)
        return p[:3], q

    def _color_for_obstacle(self, name):
        n = name.lower()
        if "boundary" in n:
            return (0.48, 0.46, 0.44, 0.14)
        if "arch_stone" in n or "mid_stone_canopy" in n:
            return (0.70, 0.44, 0.24, 0.88)
        if "strut_diag" in n or "branch_cant" in n:
            return (0.62, 0.42, 0.26, 0.90)
        if "stump_short" in n:
            return (0.76, 0.56, 0.34, 0.90)
        if "pillar_tall" in n:
            return (0.56, 0.55, 0.52, 0.84)
        if "wall_forest" in n:
            return (0.64, 0.63, 0.60, 0.35)
        if "workbench_top" in n:
            return (0.76, 0.56, 0.32, 0.90)
        if "workbench" in n:
            return (0.32, 0.35, 0.38, 0.88)
        if "ceil_beam" in n or "ceil_tie" in n:
            return (0.46, 0.62, 0.78, 0.35)
        if "lintel" in n:
            return (0.82, 0.28, 0.20, 0.78)
        if "pedestal" in n:
            return (0.72, 0.38, 0.24, 0.85)
        if "gate" in n:
            return (0.68, 0.50, 0.34, 0.72)
        if "beam" in n or "hanging" in n:
            return (0.72, 0.42, 0.28, 0.75)
        if "rail" in n:
            return (0.65, 0.58, 0.44, 0.78)
        if "column" in n:
            return (0.58, 0.48, 0.40, 0.80)
        return (0.52, 0.52, 0.50, 0.48)

    def _publish_visuals(self, _event):
        stamp = rospy.Time.now()
        # 1. Payload long_rod_1500 attached to piper_link6 at xyz=(0, 0, 0.10), size 0.045 x 1.5 x 0.045 m.
        mount_t = self.payload.mount[:3, 3]
        mount_q = quaternion_from_euler(0.0, 0.0, 0.0)
        part = self.payload.parts[0]
        c_rod = mount_t + self.payload.mount[:3, :3] @ np.asarray(part.center, dtype=float)
        size_rod = 2.0 * np.asarray(part.half, dtype=float)
        self.payload_pub.publish(
            make_cube("long_rod_1500", 0, "piper_link6", stamp, c_rod, mount_q, size_rod, (1.0, 0.35, 0.08, 0.96))
        )

        with self.lock:
            if self.T_world_sim is None:
                return
            test_obs_copy = dict(self.test_obstacles)

        # 2. Scene buildings, walls, gates, beams, railings, platforms & stairs (display only).
        s_arr = MarkerArray()
        mid = 0
        for obs in self.scene.obstacles:
            c_w, q_w = self._sim_box_to_world(obs.center, getattr(obs, "R", None))
            size = 2.0 * np.asarray(obs.half, dtype=float)
            s_arr.markers.append(make_cube("scene_obstacles", mid, "world", stamp, c_w, q_w, size,
                                           self._color_for_obstacle(obs.name)))
            mid += 1

        terrain = self.scene.config.get("terrain", {})
        for plat in terrain.get("platforms", []):
            (x0, x1), (y0, y1) = plat["region"]
            h = float(plat["height"])
            c_w, q_w = self._sim_box_to_world([0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * h])
            s_arr.markers.append(make_cube("scene_platforms", mid, "world", stamp, c_w, q_w,
                                           [x1 - x0, y1 - y0, h], (0.50, 0.48, 0.44, 0.65)))
            mid += 1

        for st in terrain.get("stairs", []):
            sx, sy = float(st["start"][0]), float(st["start"][1])
            ax, ay = float(st["axis"][0]), float(st["axis"][1])
            width = float(st["width"])
            steps = int(st["steps"])
            tread = float(st["tread"])
            rise = float(st["rise"])
            up = (st.get("direction", "up") == "up")
            top_z = float(st.get("top_z", steps * rise))
            for k in range(steps):
                step_h = (k + 1) * rise if up else max(0.02, top_z - (k + 1) * rise)
                cx = sx + (k + 0.5) * tread * ax
                cy = sy + (k + 0.5) * tread * ay
                c_w, q_w = self._sim_box_to_world([cx, cy, 0.5 * step_h])
                size = [tread, width, step_h] if abs(ax) >= abs(ay) else [width, tread, step_h]
                s_arr.markers.append(make_cube("scene_stairs", mid, "world", stamp, c_w, q_w,
                                               size, (0.58, 0.52, 0.44, 0.78)))
                mid += 1

        for tid, (center, size) in test_obs_copy.items():
            c_w, q_w = self._sim_box_to_world(center)
            m = make_cube("injected_test_obstacles", tid, "world", stamp, c_w, q_w, size, (0.95, 0.25, 0.20, 0.80))
            m.lifetime = rospy.Duration(1.0)
            s_arr.markers.append(m)

        self.scene_pub.publish(s_arr)


if __name__ == "__main__":
    rospy.init_node("rviz_scene_visualizer")
    RvizSceneVisualizer()
    rospy.spin()
