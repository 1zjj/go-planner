#!/usr/bin/env bash
# One-click launcher for the Cluttered Stone Pillar Forest Demo on isolated port 11419.
# Usage:
#   ./scripts/run_pillar_forest_demo.sh              # Manual 2D Nav Goal in RViz
#   ./scripts/run_pillar_forest_demo.sh --auto-goal  # Auto-publish East goal (11.90, 0.00) after FAST-LIO2 ready
set -euo pipefail

export DISPLAY="${DISPLAY:-:1}"
export XAUTHORITY="${XAUTHORITY:-/run/user/1000/gdm/Xauthority}"
export ROS_MASTER_URI="http://127.0.0.1:11419"
export ROS_HOSTNAME="127.0.0.1"

source /opt/ros/noetic/setup.bash
source /home/roy/go_planner/devel/setup.bash

AUTO_GOAL=0
if [[ "${1:-}" == "--auto-goal" ]]; then
  AUTO_GOAL=1
fi

if [[ "$AUTO_GOAL" == "1" ]]; then
  (
    python3 - <<'PY'
import math, time, rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from tf.transformations import euler_from_quaternion, quaternion_from_euler

time.sleep(4.0)
rospy.init_node("pillar_forest_auto_goal", anonymous=True)
t0 = time.time()
while time.time() - t0 < 30.0 and not rospy.is_shutdown():
    try:
        m = rospy.wait_for_message("/planning/fastlio_ready", Bool, timeout=2.0)
        if m.data:
            break
    except Exception:
        pass
lio0 = rospy.wait_for_message("/lio/odom", Odometry, timeout=5.0)
gt0 = rospy.wait_for_message("/sim/ground_truth/odom", Odometry, timeout=5.0)
pl, pg = lio0.pose.pose.position, gt0.pose.pose.position
yl = euler_from_quaternion([lio0.pose.pose.orientation.x, lio0.pose.pose.orientation.y,
                            lio0.pose.pose.orientation.z, lio0.pose.pose.orientation.w])[2]
yg = euler_from_quaternion([gt0.pose.pose.orientation.x, gt0.pose.pose.orientation.y,
                            gt0.pose.pose.orientation.z, gt0.pose.pose.orientation.w])[2]
dyaw = yl - yg
c, s = math.cos(dyaw), math.sin(dyaw)
dx, dy = 11.95 - pg.x, 0.00 - pg.y
gx_w, gy_w = pl.x + c * dx - s * dy, pl.y + s * dx + c * dy
pub = rospy.Publisher("/planning/goal_3d", PoseStamped, queue_size=2, latch=True)
time.sleep(0.5)
msg = PoseStamped()
msg.header.frame_id = "world"
msg.header.stamp = rospy.Time.now()
msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = gx_w, gy_w, 0.0
q = quaternion_from_euler(0.0, 0.0, dyaw)
msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = q
pub.publish(msg)
rospy.loginfo("Published Pillar Forest East goal sim=(11.90, 0.00) -> world=(%.2f, %.2f)", gx_w, gy_w)
time.sleep(1.0)
PY
  ) &
fi

exec roslaunch -p 11419 go_planner_bringup pillar_forest_demo.launch rviz:=true viewer:=true
