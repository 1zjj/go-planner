#!/usr/bin/env python3
"""Isolated Twist -> Go2W Move(vx,vy,vyaw) bridge with a hard watchdog.

Set ``~sdk_adapter`` to ``python.module:function`` for the real SDK.  The
function is called with exactly three floats.  Without an adapter the node
publishes the normalized command on ``/go2w/move_command`` for simulation.
"""
import importlib
import numpy as np
import rospy
from geometry_msgs.msg import Twist

from go_planner_sim_assets.mobile_control import FORWARD_SPEED_TOLERANCE,MoveWatchdog


class Bridge:
    def __init__(self):
        policy=str(rospy.get_param('~drive_direction_policy','bidirectional'))
        if policy not in ('bidirectional','forward_only'):
            raise ValueError('drive_direction_policy must be bidirectional or forward_only')
        self.allow_reverse=policy=='bidirectional'
        adapter=rospy.get_param('~sdk_adapter','');self.output=rospy.Publisher('/go2w/move_command',Twist,queue_size=10)
        if adapter:
            module,name=adapter.split(':',1);self.sdk=getattr(importlib.import_module(module),name)
        else:self.sdk=None
        limits=(rospy.get_param('~max_vx',.75),rospy.get_param('~max_vy',.35),rospy.get_param('~max_vyaw',1.))
        self.watchdog=MoveWatchdog(self.send,rospy.get_param('~watchdog_s',.3),limits)
        rospy.Subscriber('/cmd_vel',Twist,self.command_cb,queue_size=20)
        self.timer=rospy.Timer(rospy.Duration(.02),lambda event:self.watchdog.poll())

    def send(self,vx,vy,vyaw):
        if rospy.is_shutdown():return
        if self.sdk is not None:self.sdk(float(vx),float(vy),float(vyaw))
        msg=Twist();msg.linear.x=float(vx);msg.linear.y=float(vy);msg.angular.z=float(vyaw)
        try:self.output.publish(msg)
        except rospy.ROSException:
            return

    def command_cb(self,msg):
        vx=float(msg.linear.x)
        if not self.allow_reverse and vx<-FORWARD_SPEED_TOLERANCE:
            rospy.logerr_throttle(1.,'Hardware bridge blocked reverse command %.4f m/s',vx)
            self.watchdog.accept([0.,0.,0.]);return
        if not self.allow_reverse:vx=max(0.,vx)
        self.watchdog.accept([vx,msg.linear.y,msg.angular.z])


if __name__=='__main__':
    rospy.init_node('go2w_move_bridge');Bridge();rospy.spin()
