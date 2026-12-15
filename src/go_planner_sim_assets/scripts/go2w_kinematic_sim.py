#!/usr/bin/env python3
"""Holonomic Go2 Move kinematic simulator for the SCAN execution contract."""
import math
import threading
import numpy as np
import rospy
from geometry_msgs.msg import TransformStamped,Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory
import tf2_ros
from tf.transformations import quaternion_from_euler
from go_local_description.paths import MODELS as GENERATED
from go_local_core.robot import Robot
from go_local_sim.scenes import build_scene
from go_local_perception.scan_map import scene_to_sliding_map


class Simulator:
    def __init__(self):
        task=str(rospy.get_param('~simulation_task',rospy.get_param('~task',''))).strip()
        difficulty=rospy.get_param('~simulation_difficulty',rospy.get_param('~difficulty','easy'))
        seed=int(rospy.get_param('~simulation_seed',rospy.get_param('~seed',0)))
        scene=build_scene(task,difficulty,seed) if task else None
        initial=np.asarray(scene.start,float) if scene is not None else np.zeros(3)
        self.x=rospy.get_param('~x',float(initial[0]));self.y=rospy.get_param('~y',float(initial[1]))
        self.roll=0.;self.pitch=0.;self.vx=0.;self.vy=0.;self.w=0.;self.vz=0.
        self.yaw=rospy.get_param('~yaw',float(initial[2]));self.command=Twist();self.last_command=rospy.Time(0);self.last=rospy.Time.now();self.lock=threading.RLock()
        self.arm_names=['piper_joint'+str(i) for i in range(1,7)]
        default_arm=(scene.config.get('start_arm') if scene is not None else None)
        if default_arm is None:
            default_arm=[.94643168,3.03798056,-2.00027616,-.45209563,-.07428382,-1.30074237]
        self.arm=list(rospy.get_param('~arm',default_arm))
        # Visualization feedback only: locomotion still receives exclusively
        # Move(vx, vy, vyaw), never a leg or wheel trajectory.
        self.robot=Robot(rospy.get_param('~urdf',str(GENERATED/'go2w_piper.urdf')),rospy.get_param('~fixture',False))
        self.fixed_values=dict(self.robot.fixed_locomotion_values);self.fixed_names=sorted(self.fixed_values)
        self.terrain_map=None
        if scene is not None:
            self.terrain_map=scene_to_sliding_map(scene,.10);self.terrain_map.configure_support([leg.xy for leg in self.robot.legs])
        initial_z=.392
        if self.terrain_map is not None:
            initial_z=self.terrain_map.support_report(self.x,self.y,self.yaw).pose.z+self.robot.nominal_h
        self.z=rospy.get_param('~z',float(initial_z))
        self.timeout=rospy.get_param('~watchdog_s',.3)
        self.max_linear_acc=float(rospy.get_param('~max_linear_acc',.5))
        self.max_yaw_acc=float(rospy.get_param('~max_yaw_acc',2.0))
        # The default preserves the deterministic baseline.  FAST-LIO tests
        # publish simulator truth on a private sensor-only topic so neither
        # the planner nor executor can accidentally consume it as odometry.
        self.odom_topic=str(rospy.get_param('~odom_topic','/lio/odom'))
        self.publish_tf=bool(rospy.get_param('~publish_tf',True))
        self.publisher=rospy.Publisher(self.odom_topic,Odometry,queue_size=20)
        self.joint_publisher=rospy.Publisher('/joint_states',JointState,queue_size=20)
        self.tf=tf2_ros.TransformBroadcaster()
        rospy.Subscriber('/go2w/move_command',Twist,self.command_cb,queue_size=20);self.timer=rospy.Timer(rospy.Duration(.01),self.tick)
        rospy.Subscriber('/piper_trajectory_controller/command',JointTrajectory,self.arm_cb,queue_size=2)
    def command_cb(self,msg):
        with self.lock:self.command=msg;self.last_command=rospy.Time.now()
    def arm_cb(self,msg):
        if not msg.points:return
        values=dict(zip(msg.joint_names,msg.points[-1].positions))
        if all(name in values for name in self.arm_names):
            with self.lock:self.arm=[float(values[name]) for name in self.arm_names]
    def tick(self,event):
        if rospy.is_shutdown():return
        now=event.current_real;dt=max(0.,min(.2,(now-self.last).to_sec()));self.last=now
        with self.lock:
            active=(now-self.last_command).to_sec()<=self.timeout
            target_vx=self.command.linear.x if active else 0.
            target_vy=self.command.linear.y if active else 0.
            target_w=self.command.angular.z if active else 0.
        # The planner's certified braking tube assumes finite acceleration.
        # Applying an emergency zero command as an instantaneous velocity
        # discontinuity made the synthetic IMU emit a large impulse, which
        # in turn displaced FAST-LIO Z and repeatedly tripped map readiness.
        # Integrate the same bounded acceleration used by planning/execution.
        linear_step=self.max_linear_acc*dt;angular_step=self.max_yaw_acc*dt
        self.vx+=float(np.clip(target_vx-self.vx,-linear_step,linear_step))
        self.vy+=float(np.clip(target_vy-self.vy,-linear_step,linear_step))
        self.w+=float(np.clip(target_w-self.w,-angular_step,angular_step))
        c=math.cos(self.yaw);s=math.sin(self.yaw);wx=c*self.vx-s*self.vy;wy=s*self.vx+c*self.vy
        self.x+=wx*dt;self.y+=wy*dt;self.yaw=(self.yaw+self.w*dt+math.pi)%(2*math.pi)-math.pi
        report=None;previous_roll=self.roll;previous_pitch=self.pitch
        if self.terrain_map is not None:
            report=self.terrain_map.support_report(self.x,self.y,self.yaw);target_z=report.pose.z+self.robot.nominal_h
            desired_vz=np.clip((target_z-self.z)*4.,-.25,.25);self.vz+=float(np.clip(desired_vz-self.vz,-.8*dt,.8*dt));self.z+=self.vz*dt
            rate=.6*dt;self.roll+=float(np.clip(report.pose.roll-self.roll,-rate,rate));self.pitch+=float(np.clip(report.pose.pitch-self.pitch,-rate,rate))
            # Display-only leg IK: put each wheel centre over its queried tread.
            R=np.asarray([[math.cos(self.yaw)*math.cos(self.pitch),math.cos(self.yaw)*math.sin(self.pitch)*math.sin(self.roll)-math.sin(self.yaw)*math.cos(self.roll),math.cos(self.yaw)*math.sin(self.pitch)*math.cos(self.roll)+math.sin(self.yaw)*math.sin(self.roll)],
                          [math.sin(self.yaw)*math.cos(self.pitch),math.sin(self.yaw)*math.sin(self.pitch)*math.sin(self.roll)+math.cos(self.yaw)*math.cos(self.roll),math.sin(self.yaw)*math.sin(self.pitch)*math.cos(self.roll)-math.cos(self.yaw)*math.sin(self.roll)],
                          [-math.sin(self.pitch),math.cos(self.pitch)*math.sin(self.roll),math.cos(self.pitch)*math.cos(self.roll)]])
            body=np.array([self.x,self.y,self.z])
            for leg,xy,ground in zip(self.robot.legs,report.contacts_xy,report.contacts_z):
                target=np.r_[xy,ground+(leg.radius or .05)];solution=leg.analytic(R.T@(target-body))
                if solution is not None:
                    for joint,value in zip(leg.j,solution):self.fixed_values[joint.name]=float(value)
        roll_rate=(self.roll-previous_roll)/max(dt,1e-6)
        pitch_rate=(self.pitch-previous_pitch)/max(dt,1e-6)
        q=quaternion_from_euler(self.roll,self.pitch,self.yaw)
        msg=Odometry();msg.header.stamp=now;msg.header.frame_id='world';msg.child_frame_id='base';msg.pose.pose.position.x=self.x;msg.pose.pose.position.y=self.y;msg.pose.pose.position.z=self.z
        msg.pose.pose.orientation.x,msg.pose.pose.orientation.y,msg.pose.pose.orientation.z,msg.pose.pose.orientation.w=q
        # Sensor simulation consumes this twist to synthesize the IMU.  Omitting
        # vertical and roll/pitch motion made FAST-LIO interpret a staircase as
        # a flat traverse and left its Z estimate pinned to the initial floor.
        msg.twist.twist.linear.x=wx;msg.twist.twist.linear.y=wy;msg.twist.twist.linear.z=self.vz
        msg.twist.twist.angular.x=roll_rate;msg.twist.twist.angular.y=pitch_rate;msg.twist.twist.angular.z=self.w
        if rospy.is_shutdown():return
        try:self.publisher.publish(msg)
        except rospy.ROSException:
            # Publisher teardown can win the race against the global shutdown
            # flag in this 100 Hz timer thread.  Shutdown is never actionable.
            return
        if self.publish_tf:
            transform=TransformStamped();transform.header=msg.header;transform.child_frame_id='base';transform.transform.translation.x=self.x;transform.transform.translation.y=self.y;transform.transform.translation.z=self.z
            transform.transform.rotation=msg.pose.pose.orientation;self.tf.sendTransform(transform)
        joints=JointState();joints.header.stamp=now;joints.name=self.fixed_names+self.arm_names
        with self.lock:joints.position=[self.fixed_values[name] for name in self.fixed_names]+list(self.arm)
        try:self.joint_publisher.publish(joints)
        except rospy.ROSException:
            if not rospy.is_shutdown():raise


if __name__=='__main__':
    rospy.init_node('go2w_kinematic_sim');Simulator();rospy.spin()
