#!/usr/bin/env python3
"""Deterministic MID-360 raw LiDAR and IMU simulation for FAST-LIO2.

Ground truth is consumed only inside this sensor process.  It publishes no
registered cloud and no navigation odometry; those outputs must come from
FAST-LIO2.
"""
import math
import threading

import numpy as np
import rospy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from livox_ros_driver.msg import CustomMsg, CustomPoint
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker
from tf.transformations import quaternion_matrix

from go_local_description.livox_mount import load_livox_mount
from go_local_sim.lidar_sim import (mid360_directions,render_ray_scan,
    route_fraction,scene_ray_geometry)
from go_local_sim.scenes import build_scene, event_box
from go_local_core.geometry import box


class Mid360Simulator:
    def __init__(self):
        task=str(rospy.get_param('~task','15'))
        difficulty=str(rospy.get_param('~difficulty','easy'))
        self.seed=int(rospy.get_param('~seed',0))
        self.scene=build_scene(task,difficulty,self.seed)
        # Compile the declarative floor/platform/stair geometry once.  It is
        # sensor-internal and never published or copied into planning.
        self.terrain_truth=scene_ray_geometry(self.scene)
        mount=load_livox_mount()
        canonical_translation=mount['base_to_lidar']['xyz_m']
        canonical_pitch=math.degrees(float(mount['base_to_lidar']['rpy_rad'][1]))
        self.translation=np.asarray(rospy.get_param(
            '~extrinsic_translation',canonical_translation),float)
        self.down_pitch=math.radians(float(rospy.get_param(
            '~down_pitch_deg',canonical_pitch)))
        self.horizontal_samples=int(rospy.get_param('~horizontal_samples',900))
        self.vertical_samples=int(rospy.get_param('~vertical_samples',32))
        self.directions=mid360_directions(self.horizontal_samples,self.vertical_samples)
        elevation=np.arctan2(self.directions[:,2],np.maximum(
            np.linalg.norm(self.directions[:,:2],axis=1),1e-9))
        vertical_min=math.radians(-7.);vertical_span=math.radians(59.)
        self.ray_lines=np.clip(np.floor(
            (elevation-vertical_min)/vertical_span*4).astype(int),0,3)
        # Reuse message objects: allocating and garbage-collecting roughly
        # fourteen thousand CustomPoint instances per scan cost 20--25 ms.
        self.point_buffer=[CustomPoint() for _ in range(len(self.directions))]
        for point in self.point_buffer:
            point.offset_time=0;point.reflectivity=100;point.tag=0
        self.range_noise_std=float(rospy.get_param('~range_noise_std',.005))
        self.pose=None
        self.rotation=None
        self.velocity=None
        self.last_velocity=None
        self.last_stamp=None
        self.event_active=False
        self.test_obstacles={}
        self.frame=0
        self.lock=threading.RLock()
        self.rng=np.random.default_rng(self.seed)
        self.lidar_pub=rospy.Publisher('/livox/lidar',CustomMsg,queue_size=2)
        self.imu_pub=rospy.Publisher('/livox/imu',Imu,queue_size=100)
        self.event_pub=rospy.Publisher('/planning/dynamic_event_active',Bool,queue_size=1,latch=True)
        self.metrics_pub=rospy.Publisher('/planning/sensor_metrics',DiagnosticArray,queue_size=5)
        rospy.Subscriber('/sim/ground_truth/odom',Odometry,self.odom_cb,queue_size=50)
        if bool(rospy.get_param('~enable_test_obstacles',False)):
            rospy.Subscriber('/sim/test_obstacle',Marker,self.test_obstacle_cb,queue_size=20)
        self.event_pub.publish(Bool(False))
        rate=float(rospy.get_param('~lidar_rate',10.))
        self.timer=rospy.Timer(rospy.Duration(1./rate),self.scan_tick)

    def test_obstacle_cb(self,msg):
        # Simulation-only environment injection. It changes laser ray hits,
        # never publishes obstacle truth to any planning or control topic.
        if msg.header.frame_id!='sim_world':return
        with self.lock:
            if msg.action==Marker.DELETEALL:
                self.test_obstacles.clear()
                return
            if msg.action==Marker.DELETE:
                self.test_obstacles.pop(int(msg.id),None)
                return
            p=msg.pose.position;s=msg.scale
            values=np.array([p.x,p.y,p.z,s.x,s.y,s.z],float)
            if not np.isfinite(values).all() or np.any(values[3:]<=0):return
            name=msg.ns if msg.ns else ('sensor_test_obstacle' if int(msg.id)==0 else f'sensor_test_obstacle_{int(msg.id)}')
            self.test_obstacles[int(msg.id)]=box(name,values[:3],values[3:])

    def odom_cb(self,msg):
        p=msg.pose.pose.position
        q=msg.pose.pose.orientation
        rotation=quaternion_matrix([q.x,q.y,q.z,q.w])[:3,:3]
        velocity=np.array([msg.twist.twist.linear.x,msg.twist.twist.linear.y,msg.twist.twist.linear.z],float)
        stamp=msg.header.stamp
        with self.lock:
            previous_v=self.velocity
            previous_stamp=self.last_stamp
            self.pose=np.array([p.x,p.y,p.z],float)
            self.rotation=rotation
            self.velocity=velocity
            self.last_stamp=stamp
        acceleration=np.zeros(3)
        if previous_v is not None and previous_stamp is not None:
            dt=(stamp-previous_stamp).to_sec()
            if dt>1e-4:acceleration=(velocity-previous_v)/dt
        # An accelerometer measures specific force, a - gravity.  In a world
        # with +Z up the gravity vector is [0,0,-g].
        specific=rotation.T@(acceleration+np.array([0.,0.,9.80665]))
        imu=Imu();imu.header.stamp=stamp;imu.header.frame_id='base'
        imu.orientation_covariance[0]=-1.
        imu.angular_velocity.x=float(msg.twist.twist.angular.x)
        imu.angular_velocity.y=float(msg.twist.twist.angular.y)
        imu.angular_velocity.z=float(msg.twist.twist.angular.z)
        imu.linear_acceleration.x=float(specific[0])
        imu.linear_acceleration.y=float(specific[1])
        imu.linear_acceleration.z=float(specific[2])
        for index in (0,4,8):
            imu.angular_velocity_covariance[index]=1e-5
            imu.linear_acceleration_covariance[index]=1e-4
        if rospy.is_shutdown():return
        try:self.imu_pub.publish(imu)
        except rospy.ROSException:
            if not rospy.is_shutdown():raise

    def scan_tick(self,_event):
        with self.lock:
            if self.pose is None:return
            body=self.pose.copy();rotation=self.rotation.copy()
            # This simulator renders an instantaneous scan from the pose in
            # the latest odometry sample.  Rendering the dense Task15 scene
            # can take a substantial fraction of a scan period, so stamping
            # the result with ``rospy.Time.now()`` *after* ray casting makes
            # the scan appear newer than the pose that produced it.  At
            # 0.3 m/s that temporal mismatch is several centimetres and the
            # wall-dominated FAST-LIO update can incorrectly absorb it into
            # the weakly observable vertical state.  Preserve the acquisition
            # time together with the atomic pose snapshot instead.
            acquisition_stamp=self.last_stamp
        lidar_position=body+rotation@self.translation
        progress=route_fraction(body,self.scene)
        if self.scene.event and progress>=float(self.scene.event['progress']) and not self.event_active:
            self.event_active=True;self.event_pub.publish(Bool(True))
        boxes=list(self.scene.obstacles)
        with self.lock:
            if self.test_obstacles:boxes.extend(self.test_obstacles.values())
        if self.event_active and self.scene.event:boxes.append(event_box(self.scene.event))
        cp=math.cos(self.down_pitch);sp=math.sin(self.down_pitch)
        mount=np.array([[cp,0.,sp],[0.,1.,0.],[-sp,0.,cp]])
        lidar_rotation=rotation@mount
        # Fire every configured beam and keep exactly its nearest physical
        # return.  No Cartesian truth samples or artificial ground rings are
        # involved in the acquisition result.
        local,ray_indices=render_ray_scan(boxes,self.terrain_truth,
            lidar_position,lidar_rotation,minimum_range=.10,maximum_range=30.,
            noise_std=self.range_noise_std,seed=self.seed+self.frame,
            directions=self.directions)
        stamp=acquisition_stamp;message=CustomMsg();message.header.stamp=stamp;message.header.frame_id='lidar_link'
        message.timebase=stamp.to_nsec();message.lidar_id=1;message.rsvd=[0,0,0]
        message.points=self.point_buffer[:len(local)]
        # render_scan is an instantaneous snapshot: every return was rendered
        # from the same body pose.  Supplying azimuth-derived offsets here made
        # FAST-LIO deskew a scan that had no motion distortion, introducing a
        # false Z drift and corrugating otherwise flat planned trajectories.
        # A future rolling-shutter simulator must render each point at its
        # acquisition pose before non-zero offsets can be truthful.
        for output_index,(coordinates,ray_index) in enumerate(zip(local,ray_indices)):
            point=message.points[output_index]
            point.x,point.y,point.z=(float(value) for value in coordinates)
            point.line=int(self.ray_lines[ray_index])
        message.point_num=len(message.points);self.lidar_pub.publish(message);self.frame+=1
        status=DiagnosticStatus(name='task15/mid360_raw',hardware_id='mid360_sim',
            level=DiagnosticStatus.OK,message='raw_sensor_streaming')
        status.values=[KeyValue('points',str(message.point_num)),KeyValue('route_progress',str(progress)),
            KeyValue('rays_fired',str(len(self.directions))),
            KeyValue('hit_ratio',str(float(len(local))/max(1,len(self.directions)))),
            KeyValue('acquisition_model','instantaneous_zero_offsets'),
            KeyValue('range_noise_std_m',str(self.range_noise_std)),
            KeyValue('dynamic_event_active',str(self.event_active).lower()),KeyValue('truth_output_exposed','false')]
        self.metrics_pub.publish(DiagnosticArray(header=message.header,status=[status]))


if __name__=='__main__':
    rospy.init_node('mid360_sim');Mid360Simulator();rospy.spin()
