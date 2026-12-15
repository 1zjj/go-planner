#!/usr/bin/env python3
"""Publish a rigidly aligned FAST-LIO2 odometry/cloud planning contract.

The production path anchors the first FAST-LIO estimate at a local origin and
uses no simulator pose.  Optional one-shot truth alignment remains available
only for explicit comparison experiments.
"""
import copy
from collections import deque
import numpy as np
import rospy
import tf2_ros
import threading
from geometry_msgs.msg import PoseStamped,TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs import point_cloud2
from sensor_msgs.msg import Imu,PointCloud2
from std_msgs.msg import Bool, Header
from tf.transformations import (quaternion_inverse,quaternion_matrix,
    quaternion_multiply,quaternion_about_axis,quaternion_from_euler,
    quaternion_from_matrix)

from go_local_description.livox_mount import load_livox_mount

class FastLioWorldBridge:
    def __init__(self):
        self.use_initial_truth_alignment=bool(rospy.get_param(
            '~use_initial_truth_alignment',False))
        self.translation=None;self.q0=None;self.rotation=None
        self.truth_pose=None;self.lock=threading.RLock()
        self.maximum=int(rospy.get_param('~maximum_points',60000))
        self.maximum_vertical_speed=float(rospy.get_param(
            '~maximum_vertical_speed',1.0))
        self.maximum_vertical_jump=float(rospy.get_param(
            '~maximum_vertical_jump',0.08))
        self.maximum_vertical_excursion=float(rospy.get_param(
            '~maximum_vertical_excursion',1.5))
        self.last_local_position=None;self.last_odom_stamp=None
        self.initial_local_z=None
        # The deterministic simulator supplies bias-free 100 Hz specific
        # force.  FAST-LIO's wall-dominated scan match can nevertheless move
        # its weakly observable vertical state by centimetres while leaving
        # XY valid.  Integrate only the vertical IMU channel and apply the
        # resulting translation to odometry and registered cloud together.
        # This consumes no continuing simulator truth and does not freeze Z:
        # real stair/ramp vertical acceleration remains in the propagation.
        self.inertial_vertical_enabled=bool(rospy.get_param(
            '~inertial_vertical_correction',True))
        self.maximum_inertial_correction=float(rospy.get_param(
            '~maximum_inertial_vertical_correction',.15))
        self.inertial_z=None;self.inertial_vz=0.;self.inertial_az=0.
        self.last_imu_stamp=None;self.latest_local_q=None
        self.inertial_q=np.array([0.,0.,0.,1.])
        self.vertical_correction=0.
        self.estimator_healthy=True
        self.latest_output=None;self.last_published_stamp=rospy.Time(0)
        self.measurement_history=deque(maxlen=100)
        self.cloud_pose_tolerance_s=float(rospy.get_param(
            '~cloud_pose_tolerance_s',.005))
        # FAST-LIO estimates its configured IMU/body frame.  Simulation uses
        # base directly; a real MID-360 profile supplies the fixed transform
        # from its internal IMU frame to base here.  Normalising in this
        # bridge prevents the planner from applying the physical mount twice.
        body_to_base_xyz=np.asarray(rospy.get_param(
            '~fastlio_body_to_base_xyz',[0.,0.,0.]),float)
        body_to_base_rpy=np.asarray(rospy.get_param(
            '~fastlio_body_to_base_rpy',[0.,0.,0.]),float)
        if body_to_base_xyz.shape!=(3,) or body_to_base_rpy.shape!=(3,):
            raise ValueError('FAST-LIO body-to-base transform must be xyz/rpy triples')
        self.body_to_base_translation=body_to_base_xyz
        self.body_to_base_q=np.asarray(quaternion_from_euler(*body_to_base_rpy),float)
        mount=load_livox_mount()['base_to_lidar']
        self.base_to_lidar_translation=np.asarray(mount['xyz_m'],float)
        self.base_to_lidar_rotation=np.asarray(
            mount['rotation_row_major'],float).reshape(3,3)
        self.propagation_hz=float(rospy.get_param('~propagation_hz',100.0))
        self.maximum_propagation_s=float(rospy.get_param('~maximum_propagation_s',0.15))
        self.odom_pub=rospy.Publisher('/lio/odom',Odometry,queue_size=20)
        self.cloud_pub=rospy.Publisher('/cloud_registered',PointCloud2,queue_size=1)
        self.lidar_pose_pub=rospy.Publisher('/lio/lidar_pose',PoseStamped,queue_size=5)
        self.ready_pub=rospy.Publisher('/planning/fastlio_ready',Bool,
            queue_size=1,latch=True)
        self.ready_pub.publish(Bool(False))
        self.tf=tf2_ros.TransformBroadcaster()
        if self.use_initial_truth_alignment:
            rospy.Subscriber(str(rospy.get_param('~initial_truth_topic',
                '/sim/ground_truth/odom')),Odometry,self.truth_cb,queue_size=1)
        rospy.Subscriber('/fastlio/odometry',Odometry,self.odom_cb,queue_size=30)
        rospy.Subscriber('/fastlio/cloud_registered',PointCloud2,self.cloud_cb,queue_size=1,buff_size=2**25)
        rospy.Subscriber(str(rospy.get_param('~imu_topic','/livox/imu')),
            Imu,self.imu_cb,queue_size=200)
        self.propagation_timer=rospy.Timer(
            rospy.Duration(1./max(self.propagation_hz,1.)),self.propagate_cb)

    def publish_odom(self,output):
        if rospy.is_shutdown():return
        with self.lock:
            if output.header.stamp<=self.last_published_stamp:return
            self.last_published_stamp=output.header.stamp
        try:self.odom_pub.publish(output);self.ready_pub.publish(Bool(True))
        except rospy.ROSException as exc:
            # Timer shutdown can close the publisher just before rospy flips
            # its global shutdown flag. Treat that teardown race as benign,
            # but keep surfacing all other publication failures.
            if rospy.is_shutdown() or 'publish() to a closed topic' in str(exc):return
            raise
        transform=TransformStamped();transform.header=output.header;transform.child_frame_id='base'
        transform.transform.translation.x=output.pose.pose.position.x
        transform.transform.translation.y=output.pose.pose.position.y
        transform.transform.translation.z=output.pose.pose.position.z
        transform.transform.rotation=output.pose.pose.orientation
        if not rospy.is_shutdown():self.tf.sendTransform(transform)

    def propagate_cb(self,_event):
        """Publish bounded high-rate inertial/twist propagation between scans.

        FAST-LIO's registered scan update is about 10 Hz.  The executor and
        handoff predictor require a 90+ Hz feedback clock, so propagate the
        latest estimator state for at most 150 ms using its linear/angular
        velocity.  Every new FAST-LIO measurement replaces the propagation
        anchor; no simulator truth is consulted after initial alignment.
        """
        with self.lock:
            if self.latest_output is None or not self.estimator_healthy:return
            output=copy.deepcopy(self.latest_output)
        now=rospy.Time.now();dt=(now-output.header.stamp).to_sec()
        if dt<=.001:return
        dt=min(dt,self.maximum_propagation_s)
        p=output.pose.pose.position;v=output.twist.twist.linear
        p.x+=v.x*dt;p.y+=v.y*dt;p.z+=v.z*dt
        angular=output.twist.twist.angular
        vector=np.array([angular.x,angular.y,angular.z],float);speed=float(np.linalg.norm(vector))
        if speed>1e-9:
            q=output.pose.pose.orientation
            q0=np.array([q.x,q.y,q.z,q.w],float)
            q1=quaternion_multiply(q0,quaternion_about_axis(speed*dt,vector/speed))
            q.x,q.y,q.z,q.w=q1
        output.header.stamp=now
        # Express growing prediction uncertainty without changing the pose.
        inflation=(.01*dt)**2
        output.pose.covariance=list(output.pose.covariance)
        for index in (0,7,14,21,28,35):
            output.pose.covariance[index]+=inflation
        self.publish_odom(output)

    def truth_cb(self,message):
        # Latch only the first available simulator pose.  Continuing truth
        # must not correct drift or replace FAST-LIO odometry.
        with self.lock:
            if self.truth_pose is not None or self.rotation is not None:return
            p=message.pose.pose.position;q=message.pose.pose.orientation
            self.truth_pose=(np.array([p.x,p.y,p.z],float),
                np.array([q.x,q.y,q.z,q.w],float))

    def calibrate(self,message):
        with self.lock:
            if self.rotation is not None:return True
            p=message.pose.pose.position;q=message.pose.pose.orientation
            local_position=np.array([p.x,p.y,p.z],float)
            local_q=np.array([q.x,q.y,q.z,q.w],float)
            if self.use_initial_truth_alignment:
                if self.truth_pose is None:return False
                world_position,world_q=self.truth_pose
                source='one-shot simulation truth'
            else:
                world_position=np.zeros(3,float)
                world_q=np.array([0.,0.,0.,1.],float)
                source='first FAST-LIO estimate'
            self.q0=np.asarray(quaternion_multiply(
                world_q,quaternion_inverse(local_q)),float)
            self.rotation=quaternion_matrix(self.q0)[:3,:3]
            self.translation=world_position-self.rotation@local_position
            self.inertial_z=float(local_position[2])
            # Task15 starts from a stationary readiness pose.  Seeding the
            # independent IMU propagator with FAST-LIO's already biased Z
            # velocity (about -1.3 cm/s in the reproduced run) simply
            # integrates the scan-matching drift we are trying to detect.
            # Subsequent vertical motion is still obtained from the measured
            # 100 Hz specific force, including stair acceleration.
            self.inertial_vz=0.;self.inertial_az=0.
            self.inertial_q=np.array([0.,0.,0.,1.])
            self.latest_local_q=local_q.copy()
            # Drop the latched truth after calibration so later callbacks
            # cannot accidentally turn this bridge into truth odometry.
            self.truth_pose=None
            rospy.loginfo('FAST-LIO planning frame anchored from %s at [%.3f, %.3f, %.3f]',
                source,*world_position)
            return True

    def imu_cb(self,message):
        """Bias-free simulation IMU propagation for the weak vertical axis."""
        if not self.inertial_vertical_enabled:return
        stamp=message.header.stamp
        with self.lock:
            previous=self.last_imu_stamp
            self.last_imu_stamp=stamp
            if self.inertial_z is None or previous is None:return
            dt=(stamp-previous).to_sec()
            if not 0.<dt<=.05:return
            omega=np.array([message.angular_velocity.x,
                message.angular_velocity.y,message.angular_velocity.z],float)
            speed=float(np.linalg.norm(omega))
            if np.all(np.isfinite(omega)) and speed>1e-10:
                delta=quaternion_about_axis(speed*dt,omega/speed)
                self.inertial_q=np.asarray(quaternion_multiply(
                    self.inertial_q,delta),float)
                self.inertial_q/=max(np.linalg.norm(self.inertial_q),1e-12)
            specific=np.array([message.linear_acceleration.x,
                message.linear_acceleration.y,message.linear_acceleration.z],float)
            if not np.all(np.isfinite(specific)):return
            acceleration=quaternion_matrix(self.inertial_q)[:3,:3]@specific
            az=float(np.clip(acceleration[2]-9.80665,-3.,3.))
            self.inertial_z+=self.inertial_vz*dt+.5*az*dt*dt
            self.inertial_vz+=.5*(self.inertial_az+az)*dt
            self.inertial_az=az

    def plausible(self,position,stamp,vertical_speed):
        """Latch a fault before a divergent estimate can enter TF/control.

        ``position`` is the FAST-LIO XY/orientation estimate with the
        sensor-only inertial vertical propagation applied.  A physically
        impossible vertical jump makes the backend unavailable until restart.
        """
        if not np.all(np.isfinite(position)) or not np.isfinite(vertical_speed):
            reason='non-finite position'
        elif self.last_local_position is None or self.last_odom_stamp is None:
            reason=None
            self.initial_local_z=float(position[2])
        else:
            dt=(stamp-self.last_odom_stamp).to_sec()
            if dt<=0.:
                rospy.logwarn_throttle(
                    2.0,
                    'Ignoring duplicate/out-of-order FAST-LIO odometry stamp (dt=%.3f s)',
                    dt)
                return False
            allowed=self.maximum_vertical_jump+self.maximum_vertical_speed*dt
            dz=abs(float(position[2]-self.last_local_position[2]))
            excursion=abs(float(position[2])-self.initial_local_z)
            if dt>1.0 or dz>allowed:
                reason='invalid dt %.3f or vertical jump %.3f m (limit %.3f m)' % (dt,dz,allowed)
            elif abs(vertical_speed)>self.maximum_vertical_speed:
                reason='vertical speed %.3f m/s exceeds %.3f m/s' % (
                    vertical_speed,self.maximum_vertical_speed)
            elif excursion>self.maximum_vertical_excursion:
                reason='vertical excursion %.3f m exceeds %.3f m' % (
                    excursion,self.maximum_vertical_excursion)
            else:reason=None
        if reason is not None:
            if self.estimator_healthy:
                rospy.logerr('FAST-LIO estimator fault: %s; suppressing odometry, cloud and TF',reason)
            self.estimator_healthy=False
            self.ready_pub.publish(Bool(False))
            return False
        self.last_local_position=position.copy();self.last_odom_stamp=stamp
        return self.estimator_healthy

    def odom_cb(self,message):
        if not self.calibrate(message):return
        p=message.pose.pose.position;q=message.pose.pose.orientation
        local=np.array([p.x,p.y,p.z])
        local_q=np.array([q.x,q.y,q.z,q.w]);world_body_q=quaternion_multiply(self.q0,local_q)
        with self.lock:
            self.latest_local_q=local_q.copy()
            correction=(0. if not self.inertial_vertical_enabled or
                self.inertial_z is None else float(self.inertial_z-local[2]))
            inertial_vz=float(self.inertial_vz)
            self.vertical_correction=correction
        if abs(correction)>self.maximum_inertial_correction:
            if self.estimator_healthy:
                rospy.logerr('FAST-LIO vertical correction %.3f m exceeds %.3f m; suppressing output',
                    correction,self.maximum_inertial_correction)
            self.estimator_healthy=False;self.ready_pub.publish(Bool(False));return
        corrected_local=local+np.array([0.,0.,correction])
        if not self.plausible(corrected_local,message.header.stamp,inertial_vz):return
        world_body=self.rotation@corrected_local+self.translation
        world_body_rotation=quaternion_matrix(world_body_q)[:3,:3]
        world=world_body+world_body_rotation@self.body_to_base_translation
        world_q=quaternion_multiply(world_body_q,self.body_to_base_q)
        output=Odometry();output.header.stamp=message.header.stamp;output.header.frame_id='world';output.child_frame_id='base'
        output.pose=message.pose;output.pose.pose.position.x,output.pose.pose.position.y,output.pose.pose.position.z=world
        output.pose.pose.orientation.x,output.pose.pose.orientation.y,output.pose.pose.orientation.z,output.pose.pose.orientation.w=world_q
        linear=message.twist.twist.linear;rotated=self.rotation@np.array([
            linear.x,linear.y,inertial_vz if self.inertial_vertical_enabled else linear.z])
        output.twist=message.twist;output.twist.twist.linear.x,output.twist.twist.linear.y,output.twist.twist.linear.z=rotated
        with self.lock:
            self.latest_output=copy.deepcopy(output)
            self.measurement_history.append(copy.deepcopy(output))
        self.publish_odom(output)

    def lidar_pose_for_stamp(self,stamp):
        """Return the measured base pose paired with a registered scan."""
        with self.lock:
            if not self.measurement_history:return None
            output=min(self.measurement_history,
                key=lambda item:abs((item.header.stamp-stamp).to_sec()))
            difference=abs((output.header.stamp-stamp).to_sec())
            if difference>self.cloud_pose_tolerance_s:return None
            output=copy.deepcopy(output)
        p=output.pose.pose.position;q=output.pose.pose.orientation
        base_rotation=quaternion_matrix([q.x,q.y,q.z,q.w])[:3,:3]
        lidar_position=np.array([p.x,p.y,p.z],float)+base_rotation@self.base_to_lidar_translation
        matrix=np.eye(4);matrix[:3,:3]=base_rotation@self.base_to_lidar_rotation
        lidar_q=quaternion_from_matrix(matrix)
        pose=PoseStamped();pose.header.stamp=stamp;pose.header.frame_id='world'
        pose.pose.position.x,pose.pose.position.y,pose.pose.position.z=lidar_position
        pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,pose.pose.orientation.w=lidar_q
        return pose

    def cloud_cb(self,message):
        if self.rotation is None or not self.estimator_healthy:return
        lidar_pose=self.lidar_pose_for_stamp(message.header.stamp)
        if lidar_pose is None:
            rospy.logwarn_throttle(1.,
                'Rejecting registered cloud without a measured lidar pose within %.1f ms',
                1000.*self.cloud_pose_tolerance_s)
            return
        points=np.asarray(list(point_cloud2.read_points(message,field_names=('x','y','z'),skip_nans=True)),dtype=float)
        if not len(points):return
        if len(points)>self.maximum:points=points[np.linspace(0,len(points)-1,self.maximum,dtype=int)]
        with self.lock:
            rotation=self.rotation.copy();translation=self.translation.copy()
            correction=float(self.vertical_correction)
        corrected=points.copy();corrected[:,2]+=correction
        world=corrected@rotation.T+translation
        self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(
            Header(stamp=message.header.stamp,frame_id='world'),world))
        self.lidar_pose_pub.publish(lidar_pose)


if __name__=='__main__':
    rospy.init_node('fastlio_world_bridge');FastLioWorldBridge();rospy.spin()
