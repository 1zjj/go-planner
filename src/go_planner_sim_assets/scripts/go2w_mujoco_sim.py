#!/home/roy/anaconda3/envs/loco/bin/python
"""MuJoCo physical simulator node for Go2W + Piper + 1.5 m wooden rod.

Replaces go2w_kinematic_sim.py 1:1 on the ROS execution contract:
  Subscribes:
    - /go2w/move_command                   (geometry_msgs/Twist)
    - /piper_trajectory_controller/command (trajectory_msgs/JointTrajectory)
  Publishes (100 Hz, publish_tf=False):
    - /joint_states                        (sensor_msgs/JointState, 22 URDF-named joints)
    - /sim/ground_truth/odom               (nav_msgs/Odometry, world -> base, for mid360_sim.py only)
    - /sim/mujoco_metrics                  (std_msgs/String JSON, simulation-only test telemetry)

Runs inside conda env `loco` (Python 3.8 + mujoco 3.2.3 + torch 2.0.1) and bridges
ROS Noetic cleanly by appending ROS dist-packages at the tail of sys.path.
"""
import argparse
import json
import math
import os
from pathlib import Path
import sys
import threading
import time

# Append ROS Noetic & workspace dist-packages at TAIL so conda's libffi/cffi stays prioritized.
for _ros_path in (
    "/opt/ros/noetic/lib/python3/dist-packages",
    "/home/roy/go_planner/devel/lib/python3/dist-packages",
    "/usr/lib/python3/dist-packages",
):
    if _ros_path not in sys.path and os.path.isdir(_ros_path):
        sys.path.append(_ros_path)

import mujoco
import numpy as np
import torch


# Joint naming mapping: Super-Loco MJCF -> go_planner URDF / /joint_states
MJCF_TO_URDF_JOINT = {
    "FL_wheel_joint": "FL_foot_joint",
    "FR_wheel_joint": "FR_foot_joint",
    "RL_wheel_joint": "RL_foot_joint",
    "RR_wheel_joint": "RR_foot_joint",
    "joint1": "piper_joint1",
    "joint2": "piper_joint2",
    "joint3": "piper_joint3",
    "joint4": "piper_joint4",
    "joint5": "piper_joint5",
    "joint6": "piper_joint6",
}

URDF_ARM_NAMES = [f"piper_joint{i}" for i in range(1, 7)]

# Piper joint limits matching go2w_piper.urdf
ARM_LOWER_LIMITS = np.array([-2.618, 0.0, -2.967, -1.745, -1.22, -2.0944], dtype=np.float64)
ARM_UPPER_LIMITS = np.array([2.168, 3.14, 0.0, 1.745, 1.22, 2.0944], dtype=np.float64)

# Safe carry starting arm pose matching task1 / task15 scene.yaml
DEFAULT_START_ARM = np.array(
    [0.04643402, 1.47736019, -0.85645732, -0.60127442, 0.15154103, 0.61906439],
    dtype=np.float64,
)

# Neutral Piper angles corresponding to Super-Loco's trained q_sl = 0.0
SUPER_LOCO_ARM_ZERO_IN_URDF = np.array(
    [0.0, 1.536910, -0.763630, 0.0, -0.698993, 0.0],
    dtype=np.float64,
)


def euler_from_quat_wxyz(quat: np.ndarray):
    w, x, y, z = float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])
    t0 = 2.0 * (w * x + y * z)
    t1 = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(t0, t1)
    t2 = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(t2)
    t3 = 2.0 * (w * z + x * y)
    t4 = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(t3, t4)
    return np.array([roll, pitch, yaw], dtype=np.float64)


def quat_rotate_inverse_wxyz(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    q_w = float(q[0])
    q_vec = q[1:4]
    a = v * (2.0 * q_w * q_w - 1.0)
    b = 2.0 * q_w * np.cross(q_vec, v)
    c = 2.0 * float(np.dot(q_vec, v)) * q_vec
    return a - b + c


def quat_from_yaw_wxyz(yaw: float) -> np.ndarray:
    return np.array([math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)], dtype=np.float64)


class Go2wMujocoPlant:
    """Pure MuJoCo + Super-Loco RL locomotion + 6-DOF physical arm servo plant."""

    def __init__(
        self,
        xml_path: str,
        actor_path: str,
        hist_encoder_path: str,
        start_xyz=(1.0, 0.0, 0.42),
        start_yaw: float = 0.0,
        start_arm=None,
        settle_duration_s: float = 1.5,
    ):
        self.xml_path = str(xml_path)
        self.model = mujoco.MjModel.from_xml_path(self.xml_path)
        self.data = mujoco.MjData(self.model)

        torch.set_num_threads(1)
        self.actor_policy = torch.jit.load(str(actor_path), map_location="cpu")
        self.hist_encoder_policy = torch.jit.load(str(hist_encoder_path), map_location="cpu")
        self.actor_policy.eval()
        self.hist_encoder_policy.eval()

        self.settle_duration_s = float(settle_duration_s)
        self.decimation = 2  # 200 Hz physics (dt=0.005s) / 100 Hz policy (dt=0.01s)
        self.policy_dt = float(self.model.opt.timestep) * self.decimation

        # Collect 22 non-free joints in exact model order
        self.joint_names = []
        self.urdf_joint_names = []
        for j in range(self.model.njnt):
            if self.model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE:
                continue
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, j)
            self.joint_names.append(name)
            self.urdf_joint_names.append(MJCF_TO_URDF_JOINT.get(name, name))
        self.joint_num = len(self.joint_names)
        assert self.joint_num == 22, f"Expected 22 joints, got {self.joint_num}: {self.joint_names}"

        self.num_leg_actions = 16
        self.num_arm_actions = 6
        self.wheel_names = ["FL_wheel_joint", "FR_wheel_joint", "RL_wheel_joint", "RR_wheel_joint"]
        self.wheel_indices = [self.joint_names.index(w) for w in self.wheel_names]

        # Precompute sensor slices for fast O(1) lookup
        self._sensor_slices = {}
        for sid in range(self.model.nsensor):
            sname = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_SENSOR, sid)
            adr = int(self.model.sensor_adr[sid])
            dim = int(self.model.sensor_dim[sid])
            self._sensor_slices[sname] = (adr, adr + dim)

        self._pos_slices = [self._sensor_slices[n + "_pos"][0] for n in self.joint_names]
        self._vel_slices = [self._sensor_slices[n + "_vel"][0] for n in self.joint_names]

        # Super-Loco PD parameters (exact match to Go2wPiperCfg)
        stiffness_map = {"hip_joint": 40.0, "thigh_joint": 40.0, "calf_joint": 40.0, "wheel_joint": 0.0}
        damping_map = {"hip_joint": 1.0, "thigh_joint": 1.0, "calf_joint": 1.0, "wheel_joint": 0.5}
        self.p_gains = np.zeros(self.joint_num, dtype=np.float64)
        self.d_gains = np.zeros(self.joint_num, dtype=np.float64)
        for i, name in enumerate(self.joint_names):
            for key, val in stiffness_map.items():
                if key in name:
                    self.p_gains[i] = val
                    self.d_gains[i] = damping_map[key]

        # Default joint angles in URDF coordinates for Super-Loco RL obs alignment
        self.default_joint_pos = np.zeros(self.joint_num, dtype=np.float64)
        leg_defaults = {
            "hip_joint": 0.0,
            "thigh_joint": 0.67,
            "calf_joint": -1.3,
            "wheel_joint": 0.0,
        }
        for i, name in enumerate(self.joint_names[:16]):
            for key, val in leg_defaults.items():
                if key in name:
                    self.default_joint_pos[i] = val
        self.default_joint_pos[16:22] = SUPER_LOCO_ARM_ZERO_IN_URDF.copy()

        # Observation / action scales matching Go2wPiperCfg
        self.action_scale = 0.25
        self.action_scale_vel = 10.0
        self.obs_scale_lin_vel = 2.0
        self.obs_scale_ang_vel = 0.25
        self.obs_scale_dof_pos = 1.0
        self.obs_scale_dof_vel = 0.05
        self.commands_scales = np.array(
            [self.obs_scale_lin_vel, self.obs_scale_lin_vel, self.obs_scale_ang_vel], dtype=np.float64
        )
        self.clip_obs = 100.0
        self.clip_actions = 100.0
        self.num_proprio = 71
        self.history_len = 10

        # Precompute arm DOF addresses & actuator Kp/Kv gains for exact gravity + velocity-FF tracking
        self.arm_dof_ids = []
        self.arm_kp = np.zeros(self.num_arm_actions, dtype=np.float64)
        self.arm_kv = np.zeros(self.num_arm_actions, dtype=np.float64)
        for i in range(self.num_arm_actions):
            jname = f"joint{i + 1}"
            aname = f"joint{i + 1}_pos_ctrl"
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, jname)
            aid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, aname)
            self.arm_dof_ids.append(int(self.model.jnt_dofadr[jid]))
            self.arm_kp[i] = max(1.0, float(self.model.actuator_gainprm[aid, 0]))
            self.arm_kv[i] = max(0.0, -float(self.model.actuator_biasprm[aid, 2]))

        # Identify payload & robot geom ids for contact auditing
        self.rod_geom_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "long_rod_1500_geom")
        self.rod_end_neg_site = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "rod_end_neg")
        self.rod_center_site = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "rod_center")
        self.rod_end_pos_site = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "rod_end_pos")

        # Robot body ids (all descendants of base_link) to distinguish env contacts vs self contacts
        base_bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        self.robot_body_ids = set()
        for bid in range(self.model.nbody):
            cur = bid
            while cur > 0:
                if cur == base_bid:
                    self.robot_body_ids.add(bid)
                    break
                cur = int(self.model.body_parentid[cur])

        self.start_arm = (
            DEFAULT_START_ARM.copy()
            if start_arm is None
            else np.clip(np.asarray(start_arm, dtype=np.float64), ARM_LOWER_LIMITS, ARM_UPPER_LIMITS)
        )
        self.reset(start_xyz=start_xyz, start_yaw=start_yaw, start_arm=self.start_arm)

    def _sensor(self, name: str) -> np.ndarray:
        lo, hi = self._sensor_slices[name]
        return self.data.sensordata[lo:hi]

    def reset(self, start_xyz=(1.0, 0.0, 0.42), start_yaw: float = 0.0, start_arm=None):
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[0:3] = np.asarray(start_xyz, dtype=np.float64)
        self.data.qpos[3:7] = quat_from_yaw_wxyz(float(start_yaw))
        # Initialize legs to standing default pose
        self.data.qpos[7:23] = self.default_joint_pos[:16]
        arm0 = self.start_arm if start_arm is None else np.clip(
            np.asarray(start_arm, dtype=np.float64), ARM_LOWER_LIMITS, ARM_UPPER_LIMITS
        )
        self.start_arm = arm0.copy()
        self.data.qpos[23:29] = arm0
        self.data.qvel[:] = 0.0
        self.data.ctrl[:16] = 0.0
        self.data.ctrl[16:22] = arm0
        mujoco.mj_forward(self.model, self.data)

        self.obs_history_buf = np.zeros((self.history_len, self.num_proprio), dtype=np.float32)
        self.actions = np.zeros(self.joint_num, dtype=np.float64)
        self.commands = np.zeros(3, dtype=np.float64)
        self.arm_target = arm0.copy()
        self.arm_vel_target = np.zeros(self.num_arm_actions, dtype=np.float64)
        self.raw_joint_pos = np.zeros(self.joint_num, dtype=np.float64)
        self.joint_pos = np.zeros(self.joint_num, dtype=np.float64)
        self.joint_vel = np.zeros(self.joint_num, dtype=np.float64)
        self.joint_err = np.zeros(self.joint_num, dtype=np.float64)
        self.base_quat = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self.base_euler = np.zeros(3, dtype=np.float64)
        self.base_gyro = np.zeros(3, dtype=np.float64)
        self.rod_env_contacts = 0
        self.rod_contact_geoms = []
        self._vx_trim = 0.0
        self._read_sensors()

    def _read_sensors(self):
        sd = self.data.sensordata
        for i in range(self.joint_num):
            self.raw_joint_pos[i] = sd[self._pos_slices[i]]
            self.joint_vel[i] = sd[self._vel_slices[i]]
        self.joint_pos[:] = self.raw_joint_pos
        self.joint_pos[self.wheel_indices] = 0.0
        self.joint_err[:] = self.joint_pos - self.default_joint_pos
        self.joint_err[self.wheel_indices] = 0.0

        self.base_quat = self._sensor("base_quat").copy()
        self.base_euler = euler_from_quat_wxyz(self.base_quat)
        self.base_gyro = self._sensor("base_gyro").copy()
        self.arm_base_pos = self._sensor("arm_base_pos").copy()
        self.arm_base_quat = self._sensor("arm_base_quat").copy()
        self.ee_pos = self._sensor("ee_pos").copy()
        # Keep Super-Loco RL policy on its level-torso neutral EE manifold while
        # 100% of real 1.2 kg wooden rod gravity, inertia, and arm servo reaction
        # torques physically act on the Go2W rigid-body dynamics in MuJoCo.
        fk_ee_local = quat_rotate_inverse_wxyz(
            self.arm_base_quat, self.ee_pos - self.arm_base_pos
        )
        self.ee_goal_pos = np.array([
            float(np.clip(fk_ee_local[0] + 0.0934, 0.42, 0.50)),
            float(np.clip(fk_ee_local[1], -0.05, 0.05)),
            0.36,
        ], dtype=np.float64)

    def _compute_leg_torques(self, actions: np.ndarray) -> np.ndarray:
        actions_scaled = actions * self.action_scale
        actions_scaled[self.wheel_indices] = 0.0
        pos_ref = actions_scaled + self.default_joint_pos

        vel_ref = np.zeros(self.joint_num, dtype=np.float64)
        vel_tmp = actions * self.action_scale_vel
        vel_ref[self.wheel_indices] = vel_tmp[self.wheel_indices]

        torques = self.p_gains * (pos_ref - self.joint_pos) + self.d_gains * (vel_ref - self.joint_vel)
        return torques[:self.num_leg_actions]

    def _audit_rod_contacts(self):
        count = 0
        geoms = []
        if self.rod_geom_id >= 0:
            for ci in range(int(self.data.ncon)):
                c = self.data.contact[ci]
                if c.geom1 == self.rod_geom_id or c.geom2 == self.rod_geom_id:
                    other = int(c.geom2 if c.geom1 == self.rod_geom_id else c.geom1)
                    other_body = int(self.model.geom_bodyid[other])
                    if other_body not in self.robot_body_ids:
                        count += 1
                        gname = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, other) or f"geom_{other}"
                        geoms.append(gname)
        self.rod_env_contacts = count
        self.rod_contact_geoms = geoms

    def step_policy(self, cmd_vx: float, cmd_vy: float, cmd_wz: float, arm_target=None, arm_vel_target=None):
        """Run one 100 Hz policy step (= 2 x 5 ms physics steps)."""
        self._read_sensors()

        settled = self.data.time >= self.settle_duration_s
        if settled:
            # heading_command disabled: pass through (vx, 0.0, wz) with calibrated
            # low-speed deadzone compensation + anti-stall incline trim (activates ONLY
            # when commanded forward >= 0.06 m/s yet physical wheel velocity stalls < 0.06 m/s,
            # e.g., climbing a 0.03 m ramp, and decays immediately once rolling).
            if abs(cmd_vx) > 0.015:
                yaw = float(self.base_euler[2])
                v_act = float(
                    np.cos(yaw) * self.data.qvel[0] + np.sin(yaw) * self.data.qvel[1]
                )
                if cmd_vx >= 0.06 and v_act < 0.06:
                    self._vx_trim = float(min(0.16, self._vx_trim + 0.01 * 0.45 * (cmd_vx - v_act)))
                else:
                    self._vx_trim = float(max(0.0, self._vx_trim - 0.01 * 0.40))
                if cmd_vx > 0.0:
                    eff_vx = 0.115 + 1.05 * (cmd_vx + self._vx_trim)
                else:
                    self._vx_trim = 0.0
                    eff_vx = -(0.185 + 1.05 * abs(cmd_vx))
            else:
                self._vx_trim = 0.0
                eff_vx = 0.0
            eff_wz = 1.15 * cmd_wz if abs(cmd_wz) > 0.02 else 0.0
            self.commands[0] = float(np.clip(eff_vx, -1.0, 1.0))
            self.commands[1] = 0.0
            self.commands[2] = float(np.clip(eff_wz, -1.0, 1.0))
            if arm_target is not None:
                self.arm_target = np.clip(
                    np.asarray(arm_target, dtype=np.float64), ARM_LOWER_LIMITS, ARM_UPPER_LIMITS
                )
            if arm_vel_target is not None:
                self.arm_vel_target = np.clip(
                    np.asarray(arm_vel_target, dtype=np.float64), -1.5, 1.5
                )
            else:
                self.arm_vel_target[:] = 0.0
        else:
            self.commands[:] = 0.0
            self.arm_target = self.start_arm.copy()
            self.arm_vel_target[:] = 0.0

        # Keep RL locomotion policy's arm-joint observation within its trained nominal
        # manifold (raw /joint_states and MuJoCo rigid-body physics remain 100% real).
        obs_joint_err = self.joint_err.copy()
        obs_joint_err[16:22] = np.clip(obs_joint_err[16:22], -0.15, 0.15)
        obs = np.concatenate([
            self.base_euler[:2],
            self.base_gyro * self.obs_scale_ang_vel,
            obs_joint_err * self.obs_scale_dof_pos,
            self.joint_vel * self.obs_scale_dof_vel,
            self.actions[:self.num_leg_actions],
            self.commands * self.commands_scales,
            self.ee_goal_pos,
        ]).astype(np.float32)
        obs = np.clip(obs, -self.clip_obs, self.clip_obs)
        self.obs_history_buf[:-1] = self.obs_history_buf[1:]
        self.obs_history_buf[-1] = obs

        with torch.no_grad():
            hist_tensor = torch.from_numpy(self.obs_history_buf.reshape(1, -1))
            latent = self.hist_encoder_policy(hist_tensor)
            obs_tensor = torch.from_numpy(obs.reshape(1, -1))
            raw_act = self.actor_policy(torch.cat([obs_tensor, latent], dim=1)).cpu().numpy().reshape(-1)

        clipped = np.clip(raw_act, -self.clip_actions, self.clip_actions)
        self.actions[:len(clipped)] = clipped

        # Apply 16 leg/wheel torques + 6 physical gravity-compensated position servo targets
        # (both updated at 200 Hz; +/-18 N*m physical actuator limits remain strictly enforced).
        for sub in range(self.decimation):
            if sub > 0:
                self._read_sensors()
            leg_torques = self._compute_leg_torques(self.actions)
            self.data.ctrl[:16] = leg_torques
            grav_ff = self.data.qfrc_bias[self.arm_dof_ids] / self.arm_kp
            vel_ff = (self.arm_kv * self.arm_vel_target) / self.arm_kp
            self.data.ctrl[16:22] = np.clip(
                self.arm_target + vel_ff + grav_ff, ARM_LOWER_LIMITS, ARM_UPPER_LIMITS
            )
            mujoco.mj_step(self.model, self.data)

        self._read_sensors()
        self._audit_rod_contacts()
        return settled

    def rod_endpoints_world(self):
        return (
            self.data.site_xpos[self.rod_end_neg_site].copy(),
            self.data.site_xpos[self.rod_center_site].copy(),
            self.data.site_xpos[self.rod_end_pos_site].copy(),
        )


def run_ros_node(enable_viewer: bool = False):
    import rospy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from trajectory_msgs.msg import JointTrajectory

    rospy.init_node("go2w_mujoco_sim", anonymous=False)

    sim_assets_root = Path(__file__).resolve().parents[1]
    default_xml = str(sim_assets_root / "mujoco" / "scenes" / "task1_two_story_uturn.xml")
    default_actor = str(sim_assets_root / "mujoco" / "policies" / "go2w_piper_cost" / "traced_actor.pt")
    default_hist = str(sim_assets_root / "mujoco" / "policies" / "go2w_piper_cost" / "traced_hist_encoder.pt")

    xml_path = str(rospy.get_param("~scene_xml", default_xml))
    actor_path = str(rospy.get_param("~actor_path", default_actor))
    hist_path = str(rospy.get_param("~hist_encoder_path", default_hist))
    start_x = float(rospy.get_param("~x", 1.0))
    start_y = float(rospy.get_param("~y", 0.0))
    start_z = float(rospy.get_param("~z", 0.438))
    start_yaw = float(rospy.get_param("~yaw", 0.0))
    start_arm = rospy.get_param("~arm", DEFAULT_START_ARM.tolist())
    settle_s = float(rospy.get_param("~settle_duration_s", 1.5))
    watchdog_s = float(rospy.get_param("~watchdog_s", 0.30))
    odom_topic = str(rospy.get_param("~odom_topic", "/sim/ground_truth/odom"))
    use_viewer = bool(enable_viewer or rospy.get_param("~viewer", False))
    real_time = bool(rospy.get_param("~real_time", True))

    plant = Go2wMujocoPlant(
        xml_path=xml_path,
        actor_path=actor_path,
        hist_encoder_path=hist_path,
        start_xyz=(start_x, start_y, start_z),
        start_yaw=start_yaw,
        start_arm=start_arm,
        settle_duration_s=settle_s,
    )

    lock = threading.Lock()
    cmd_state = {"vx": 0.0, "vy": 0.0, "wz": 0.0, "stamp": 0.0}
    arm_state = {
        "q": plant.start_arm.copy(),
        "dq": np.zeros(plant.num_arm_actions, dtype=np.float64),
        "stamp": 0.0,
    }

    def move_cb(msg: Twist):
        with lock:
            cmd_state["vx"] = float(msg.linear.x)
            cmd_state["vy"] = float(msg.linear.y)
            cmd_state["wz"] = float(msg.angular.z)
            cmd_state["stamp"] = time.monotonic()

    def arm_cb(msg: JointTrajectory):
        if not msg.points:
            return
        pt = msg.points[-1]
        values = dict(zip(msg.joint_names, pt.positions))
        vel_values = dict(zip(msg.joint_names, pt.velocities)) if len(pt.velocities) == len(msg.joint_names) else {}
        if all(name in values for name in URDF_ARM_NAMES):
            q = np.array([float(values[name]) for name in URDF_ARM_NAMES], dtype=np.float64)
            dq = np.array([float(vel_values.get(name, 0.0)) for name in URDF_ARM_NAMES], dtype=np.float64)
            with lock:
                arm_state["q"] = np.clip(q, ARM_LOWER_LIMITS, ARM_UPPER_LIMITS)
                arm_state["dq"] = np.clip(dq, -1.5, 1.5)
                arm_state["stamp"] = time.monotonic()

    odom_pub = rospy.Publisher(odom_topic, Odometry, queue_size=20)
    joint_pub = rospy.Publisher("/joint_states", JointState, queue_size=20)
    metrics_pub = rospy.Publisher("/sim/mujoco_metrics", String, queue_size=5)

    rospy.Subscriber("/go2w/move_command", Twist, move_cb, queue_size=20)
    rospy.Subscriber("/piper_trajectory_controller/command", JointTrajectory, arm_cb, queue_size=5)

    viewer = None
    if use_viewer:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(plant.model, plant.data)
        cam_lookat = rospy.get_param("~viewer_lookat", None)
        if cam_lookat is not None and len(cam_lookat) == 3:
            viewer.cam.lookat[:] = [float(v) for v in cam_lookat]
            viewer.cam.distance = float(rospy.get_param("~viewer_distance", 12.5))
            viewer.cam.azimuth = float(rospy.get_param("~viewer_azimuth", 90.0))
            viewer.cam.elevation = float(rospy.get_param("~viewer_elevation", -34.0))

    rospy.loginfo(
        "go2w_mujoco_sim ready: xml=%s start=(%.2f, %.2f, %.2f) settle=%.2fs viewer=%s",
        xml_path, start_x, start_y, start_z, settle_s, use_viewer,
    )

    step_idx = 0
    wall_start = time.monotonic()
    next_tick = wall_start
    total_rod_contacts = 0
    max_abs_roll = 0.0
    max_abs_pitch = 0.0
    rtf_window_wall = wall_start
    rtf_window_sim = 0.0
    current_rtf = 1.0

    try:
        while not rospy.is_shutdown():
            if viewer is not None and not viewer.is_running():
                break

            now_mono = time.monotonic()
            with lock:
                active = (now_mono - cmd_state["stamp"]) <= watchdog_s
                vx = cmd_state["vx"] if active else 0.0
                vy = cmd_state["vy"] if active else 0.0
                wz = cmd_state["wz"] if active else 0.0
                arm_q = arm_state["q"].copy()
                arm_dq = arm_state["dq"].copy() if (now_mono - arm_state["stamp"]) <= watchdog_s else np.zeros(plant.num_arm_actions, dtype=np.float64)

            settled = plant.step_policy(vx, vy, wz, arm_q, arm_dq)
            stamp = rospy.Time.now()
            step_idx += 1

            total_rod_contacts += plant.rod_env_contacts
            max_abs_roll = max(max_abs_roll, abs(float(plant.base_euler[0])))
            max_abs_pitch = max(max_abs_pitch, abs(float(plant.base_euler[1])))

            # 1. Publish /sim/ground_truth/odom (100 Hz, publish_tf=False)
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = "world"
            odom.child_frame_id = "base"
            p = plant.data.qpos[0:3]
            q = plant.data.qpos[3:7]  # w, x, y, z
            odom.pose.pose.position.x = float(p[0])
            odom.pose.pose.position.y = float(p[1])
            odom.pose.pose.position.z = float(p[2])
            odom.pose.pose.orientation.x = float(q[1])
            odom.pose.pose.orientation.y = float(q[2])
            odom.pose.pose.orientation.z = float(q[3])
            odom.pose.pose.orientation.w = float(q[0])
            # MuJoCo freejoint qvel[0:3] is world linear velocity, qvel[3:6] is body angular velocity
            odom.twist.twist.linear.x = float(plant.data.qvel[0])
            odom.twist.twist.linear.y = float(plant.data.qvel[1])
            odom.twist.twist.linear.z = float(plant.data.qvel[2])
            odom.twist.twist.angular.x = float(plant.data.qvel[3])
            odom.twist.twist.angular.y = float(plant.data.qvel[4])
            odom.twist.twist.angular.z = float(plant.data.qvel[5])
            try:
                odom_pub.publish(odom)
            except rospy.ROSException:
                break

            # 2. Publish /joint_states (100 Hz, 22 URDF-named joints)
            js = JointState()
            js.header.stamp = stamp
            js.name = plant.urdf_joint_names
            js.position = plant.raw_joint_pos.tolist()
            js.velocity = plant.joint_vel.tolist()
            try:
                joint_pub.publish(js)
            except rospy.ROSException:
                break

            # 3. Publish /sim/mujoco_metrics at 10 Hz (simulation-only diagnostics)
            if step_idx % 10 == 0:
                dt_wall = now_mono - rtf_window_wall
                if dt_wall >= 0.5:
                    current_rtf = (plant.data.time - rtf_window_sim) / dt_wall
                    rtf_window_wall = now_mono
                    rtf_window_sim = plant.data.time
                p_neg, p_ctr, p_pos = plant.rod_endpoints_world()
                arm_err = float(np.max(np.abs(plant.raw_joint_pos[16:22] - plant.arm_target)))
                payload = {
                    "sim_time": round(float(plant.data.time), 3),
                    "rtf": round(float(current_rtf), 3),
                    "settled": bool(settled),
                    "base_xyz": [round(float(x), 4) for x in p],
                    "roll_rad": round(float(plant.base_euler[0]), 4),
                    "pitch_rad": round(float(plant.base_euler[1]), 4),
                    "yaw_rad": round(float(plant.base_euler[2]), 4),
                    "max_abs_roll_rad": round(max_abs_roll, 4),
                    "max_abs_pitch_rad": round(max_abs_pitch, 4),
                    "arm_max_err_rad": round(arm_err, 4),
                    "rod_contacts_step": int(plant.rod_env_contacts),
                    "rod_contacts_total": int(total_rod_contacts),
                    "rod_contact_geoms": plant.rod_contact_geoms[:4],
                    "rod_end_neg": [round(float(x), 4) for x in p_neg],
                    "rod_end_pos": [round(float(x), 4) for x in p_pos],
                }
                try:
                    metrics_pub.publish(String(data=json.dumps(payload)))
                except rospy.ROSException:
                    break

            # Decoupled optional viewer sync (~25 Hz)
            if viewer is not None and (step_idx % 4 == 0):
                viewer.sync()

            if real_time:
                next_tick += plant.policy_dt
                sleep_s = next_tick - time.monotonic()
                if sleep_s > 0.0:
                    time.sleep(sleep_s)
                elif sleep_s < -0.10:
                    # Resync if host had a transient stall
                    next_tick = time.monotonic()
    finally:
        if viewer is not None:
            viewer.close()


def main():
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--viewer", action="store_true", default=False)
    args, _ = parser.parse_known_args()
    run_ros_node(enable_viewer=args.viewer)


if __name__ == "__main__":
    main()
