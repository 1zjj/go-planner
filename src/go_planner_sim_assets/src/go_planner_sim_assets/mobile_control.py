"""SCAN-style closed-loop Move tracking and atomic trajectory handoff."""
import math
import threading
import time
import numpy as np

FORWARD_SPEED_TOLERANCE=1e-3


class BrakeProfile:
    """Common body-twist decay matching the safety monitor's swept path.

    The caller holds the arm and may only activate this after checking the
    whole braking sweep. Emergency stop remains a separate immediate revoke.
    """
    def __init__(self,command,deceleration=.5,started=None):
        self.initial=np.asarray(command,float).copy()
        if self.initial.shape!=(3,) or not np.all(np.isfinite(self.initial)):
            raise ValueError('brake command must be a finite body twist')
        self.duration=max(float(np.linalg.norm(self.initial[:2]))/max(deceleration,1e-6),
            abs(float(self.initial[2]))/2.,.05)
        self.started=time.monotonic() if started is None else float(started)

    def command(self,now):
        return self.initial*max(0.,1.-max(0.,float(now)-self.started)/self.duration)


def wrap(angle):
    return (float(angle)+math.pi)%(2.*math.pi)-math.pi


def minimum_body_forward_speed(curve,step_s=.04,moving_threshold=.02):
    """Return the minimum certified planar speed along body +X."""
    samples=[]
    for a,b in zip(curve.span_boundaries[:-1],curve.span_boundaries[1:]):
        count=max(7,int(math.ceil(max(0.,b-a)/max(float(step_s),1e-3)))+1)
        samples.append(np.linspace(a,b,count))
    if not samples:return 0.
    times=np.unique(np.concatenate(samples))
    states,_=curve.evaluate_many(times)
    velocity,_=curve.evaluate_many(times,1)
    moving=np.linalg.norm(velocity[:,:2],axis=1)>float(moving_threshold)
    if not np.any(moving):return 0.
    heading=states[moving,2]
    forward=np.cos(heading)*velocity[moving,0]+np.sin(heading)*velocity[moving,1]
    return float(np.min(forward))


class VerticalReadinessGate:
    """Acquire vertical alignment strictly and reject brief sync reordering.

    Height/support failures are physical safety failures and therefore drop
    readiness immediately.  A timestamp miss is different: independent ROS
    callbacks can deliver the cloud just before the odometry message carrying
    the same scan stamp.  Once acquired, require consecutive sync misses
    before stopping an otherwise safe trajectory.
    """
    def __init__(self,acquire_count=5,sync_loss_count=3):
        self.acquire_count=max(1,int(acquire_count))
        self.sync_loss_count=max(1,int(sync_loss_count))
        self.good_streak=0;self.sync_loss_streak=0;self.ready=False

    def update(self,support_ok,height_ok,sync_ok):
        if not support_ok or not height_ok:
            self.good_streak=0;self.sync_loss_streak=0;self.ready=False
            return self.ready
        if sync_ok:
            self.good_streak+=1;self.sync_loss_streak=0
            if self.good_streak>=self.acquire_count:self.ready=True
            return self.ready
        self.good_streak=0;self.sync_loss_streak+=1
        if not self.ready or self.sync_loss_streak>=self.sync_loss_count:
            self.ready=False
        return self.ready


class TrajectoryIdentityError(ValueError):
    pass


class AtomicTrajectoryBuffer:
    def __init__(self):
        self._lock=threading.RLock();self._curve=None;self._identity=None;self._generation=0

    def commit(self,curve,identity,expected,actual_state,start_tolerance=(.03,.05,.03),
            reference_curve=None,reference_time=0.,derivative_tolerance=(.05,.15,.5),
            stationary_boundary=False):
        required=('model','map','payload','map_version')
        if any(identity.get(k)!=expected.get(k) for k in required):
            raise TrajectoryIdentityError('trajectory identity/map version mismatch')
        q0,_=curve.evaluate(0.);actual=np.asarray(actual_state,float)
        if actual.shape!=(9,):raise TrajectoryIdentityError('actual state must be 9-D')
        xy=np.linalg.norm(q0[:2]-actual[:2]);yaw=abs(wrap(q0[2]-actual[2]));arm=float(np.max(np.abs(q0[3:]-actual[3:])))
        if xy>start_tolerance[0] or yaw>start_tolerance[1] or arm>start_tolerance[2]:
            raise TrajectoryIdentityError('trajectory start does not match feedback')
        if reference_curve is not None or stationary_boundary:
            candidate_v,_=curve.evaluate(0.,1);candidate_a,_=curve.evaluate(0.,2)
            if reference_curve is None:
                reference_v=np.zeros(9);reference_a=np.zeros(9)
            else:
                reference_v,_=reference_curve.evaluate(float(reference_time),1)
                reference_a,_=reference_curve.evaluate(float(reference_time),2)
            planar=float(np.linalg.norm(candidate_v[:2]-reference_v[:2]))
            angular=float(np.max(np.abs(candidate_v[2:]-reference_v[2:])))
            acceleration=float(np.max(np.abs(candidate_a-reference_a)))
            if (planar>derivative_tolerance[0] or angular>derivative_tolerance[1] or
                    acceleration>derivative_tolerance[2]):
                raise TrajectoryIdentityError(
                    'trajectory derivative splice mismatch '
                    'dvxy={:.4f} dqdot={:.4f} dqddot={:.4f}'.format(
                        planar,angular,acceleration))
        with self._lock:
            if (self._identity is not None and
                    int(identity['map_version'])<int(self._identity['map_version'])):
                raise TrajectoryIdentityError('trajectory map version regressed')
            self._curve=curve;self._identity=dict(identity);self._generation+=1
            return self._generation

    def snapshot(self):
        with self._lock:return self._curve,dict(self._identity or {}),self._generation

    def clear(self):
        with self._lock:self._curve=None;self._identity=None;self._generation+=1


class MoveTracker:
    def __init__(self,max_vx=.75,max_vy=.35,max_vyaw=1.,kp_pos=.8,kp_yaw=1.5,
                 heading_threshold=.35,watchdog_s=.3,finish_dist=.03,max_acc=.5,
                 lookahead_s=.8,max_sideslip_rad=math.radians(15.),
                 goal_yaw_tolerance=.03,goal_arm_tolerance=.03,goal_clearance=.03,
                 goal_hold_s=.2,progress_lead_s=.10,max_tracking_error=.08,
                 max_yaw_tracking_error=.04,max_arm_tracking_error=.04):
        self.max_vx=float(max_vx);self.max_vy=float(max_vy);self.max_vyaw=min(float(max_vyaw),1.)
        self.kp_pos=float(kp_pos);self.kp_yaw=float(kp_yaw);self.heading_threshold=float(heading_threshold)
        self.watchdog_s=float(watchdog_s);self.finish_dist=float(finish_dist);self.curve=None;self.start_time=None;self.exec_time=0.;self.last_time=None
        self.max_acc=float(max_acc);self.lookahead_s=float(lookahead_s);self.max_sideslip_rad=float(max_sideslip_rad)
        self.goal_yaw_tolerance=float(goal_yaw_tolerance);self.goal_arm_tolerance=float(goal_arm_tolerance)
        self.goal_clearance=float(goal_clearance);self.goal_hold_s=float(goal_hold_s)
        self.progress_lead_s=float(progress_lead_s);self.max_tracking_error=float(max_tracking_error)
        self.max_yaw_tracking_error=float(max_yaw_tracking_error)
        self.max_arm_tracking_error=float(max_arm_tracking_error)
        self.last_feedback=None;self.arm_feedback=None;self.actual_clearance=float('-inf')
        self.final_segment=False;self.goal_hold_started=None;self.frozen=False;self.last_command=np.zeros(3)
        self.projection_times=None;self.projection_xy=None;self.projection_arc=None
        self.stationary_planar_spans=[]
        self.last_planned_speed=0.;self.speed_limit_reason='trajectory_time_law'

    def set_trajectory(self,curve,now=None,final_segment=False):
        now=time.monotonic() if now is None else float(now)
        # AtomicTrajectoryBuffer has already checked the splice derivatives.
        # Preserve the actuator command across a moving handoff: resetting it
        # restarts the acceleration limiter from zero on every new spline.
        previous_command=self.last_command.copy() if self.curve is not None else np.zeros(3)
        self.curve=curve;self.start_time=now;self.exec_time=0.;self.last_time=now;self.frozen=False;self.last_command=previous_command
        self.final_segment=bool(final_segment);self.goal_hold_started=None
        self.projection_times,self.projection_xy,self.projection_arc=curve.projection_table()
        self.stationary_planar_spans=[]
        for a,b in zip(curve.span_boundaries[:-1],curve.span_boundaries[1:]):
            times=np.linspace(a,b,7);velocity,_=curve.evaluate_many(times,1)
            if float(np.max(np.linalg.norm(velocity[:,:2],axis=1)))<=.01:
                self.stationary_planar_spans.append((float(a),float(b)))

    def stop(self):
        self.curve=None;self.start_time=None;self.exec_time=0.;self.last_time=None;self.frozen=False;self.last_command=np.zeros(3);self.goal_hold_started=None
        self.projection_times=None;self.projection_xy=None;self.projection_arc=None
        self.stationary_planar_spans=[]

    def update_feedback(self,pose,now=None):
        pose=np.asarray(pose,float)
        if pose.shape!=(3,) or not np.all(np.isfinite(pose)):raise ValueError('Base feedback must be [x,y,yaw]')
        self.last_feedback=(pose.copy(),time.monotonic() if now is None else float(now))

    def update_arm_feedback(self,arm):
        arm=np.asarray(arm,float)
        if arm.shape!=(6,) or not np.all(np.isfinite(arm)):raise ValueError('Arm feedback must be a finite 6-vector')
        self.arm_feedback=arm.copy()

    def update_safety_clearance(self,clearance):
        clearance=float(clearance)
        if not np.isfinite(clearance):raise ValueError('Safety clearance must be finite')
        self.actual_clearance=clearance

    def _project_progress(self,pose):
        if self.curve is None:return 0.
        times=self.projection_times;xy=self.projection_xy
        # A stationary base reconfiguration has no meaningful XY projection;
        # yaw/arm feedback gates shared progress instead.
        if self.projection_arc is not None and self.projection_arc[-1]<.01:
            return self.curve.duration
        lo=max(0.,self.exec_time-.20);hi=min(self.curve.duration,self.exec_time+max(.75,self.lookahead_s))
        first=max(0,int(np.searchsorted(times,lo))-1);last=min(len(times),int(np.searchsorted(times,hi))+2)
        local=xy[first:last];index=first+int(np.argmin(np.linalg.norm(local-pose[:2],axis=1)))
        # Refine the lookup-table result by projecting onto its adjacent line
        # segments.  This is monotone, inexpensive and substantially less
        # jittery than the previous 25-point moving grid.
        best_time=float(times[index]);best_distance=float(np.linalg.norm(xy[index]-pose[:2]))
        for a,b in ((index-1,index),(index,index+1)):
            if a<first or b>=last:continue
            edge=xy[b]-xy[a];den=float(edge@edge)
            u=0. if den<1e-12 else float(np.clip((pose[:2]-xy[a])@edge/den,0.,1.))
            point=xy[a]+u*edge;distance=float(np.linalg.norm(point-pose[:2]))
            if distance<best_distance:
                best_distance=distance;best_time=float(times[a]+u*(times[b]-times[a]))
        return best_time

    def _goal_errors(self,pose):
        goal,_=self.curve.evaluate(self.curve.duration)
        position=float(np.linalg.norm(goal[:2]-pose[:2]));yaw=abs(wrap(goal[2]-pose[2]))
        arm=float('inf') if self.arm_feedback is None else float(np.max(np.abs(goal[3:]-self.arm_feedback)))
        return goal,position,yaw,arm

    def command(self,now=None):
        now=time.monotonic() if now is None else float(now)
        if self.curve is None or self.last_feedback is None:return np.zeros(3),None,'no_trajectory'
        pose,stamp=self.last_feedback
        if now-stamp>self.watchdog_s:self.last_command[:]=0.;return np.zeros(3),pose.copy(),'feedback_timeout'
        dt=np.clip(now-self.last_time,0.,.2);self.last_time=now
        projected=self._project_progress(pose)
        tracking_state,_=self.curve.evaluate(self.exec_time)
        tracking_error=float(np.linalg.norm(tracking_state[:2]-pose[:2]))
        yaw_tracking_error=abs(wrap(tracking_state[2]-pose[2]))
        arm_tracking_error=(float('inf') if self.arm_feedback is None else
            float(np.max(np.abs(tracking_state[3:]-self.arm_feedback))))
        # One shared progress variable is a safety property, not merely a
        # playback convenience.  Advancing from base XY alone allows the base
        # yaw to reach a corner while Piper is still carrying the payload in
        # the previous posture, creating a state that was never audited.
        synchronized=(tracking_error<=self.max_tracking_error and
            yaw_tracking_error<=self.max_yaw_tracking_error and
            arm_tracking_error<=self.max_arm_tracking_error)
        stationary_planar=any(a-1e-9<=self.exec_time<b-1e-9
            for a,b in self.stationary_planar_spans)
        if synchronized:
            # XY projection has no ordering information inside a stationary
            # turn/posture span of an otherwise translating curve: every
            # sample in that span has the same base position, so nearest-point
            # projection returns its first timestamp forever.  Advance those
            # spans from the shared clock while yaw and arm remain inside the
            # synchronization tube.  Moving spans retain the geometric
            # projection cap.
            cap=self.exec_time+dt if stationary_planar else min(
                self.exec_time+dt,projected+self.progress_lead_s)
            self.exec_time=min(self.curve.duration,max(self.exec_time,cap))
        elif (stationary_planar and tracking_error<=self.max_tracking_error and
                arm_tracking_error<=self.max_arm_tracking_error):
            # Delayed lidar odometry can put feedback ahead of the frozen
            # intermediate yaw reference even though it remains on the same
            # certified monotone sweep.  Let the shared clock catch up; do
            # not command a reversal toward an obsolete intermediate state.
            tracking_velocity,_=self.curve.evaluate(self.exec_time,1)
            feedback_ahead=wrap(pose[2]-tracking_state[2])
            if float(tracking_velocity[2])*feedback_ahead>0.:
                self.exec_time=min(self.curve.duration,self.exec_time+dt)
        desired,z=self.curve.evaluate(self.exec_time);velocity,z_rate=self.curve.evaluate(self.exec_time,1)
        self.last_planned_speed=float(np.linalg.norm(velocity[:2]))
        future,future_z=self.curve.evaluate(min(self.curve.duration,self.exec_time+self.lookahead_s))
        # The planned yaw is part of the certified 9-D state.  Replacing it
        # online with the path tangent invalidates payload sweep checking.
        # Natural tangent-following must be generated by the base front-end;
        # intentional lateral motion keeps the explicitly planned yaw.
        yaw_reference=desired[2]
        desired=desired.copy();desired[2]=yaw_reference
        yaw_error=wrap(yaw_reference-pose[2])
        # Track the certified yaw time-law with feed-forward just as planar
        # motion tracks ``velocity[:2]`` below.  Pure proportional yaw control
        # combined with the 0.04 rad shared-clock synchronization tube caps
        # effective turning at kp_yaw*0.04 ~= 0.06 rad/s: progress freezes as
        # soon as the reference moves ahead, then advances one tiny step after
        # feedback catches up.  The planned angular velocity is already
        # retimed to max_vyaw; feedback only removes residual error.
        # When the shared clock freezes, drive only toward the frozen yaw
        # reference and cap speed by the angular stopping distance.  Clearing
        # feed-forward unconditionally left only kp_yaw*0.04 ~= 0.06 rad/s
        # and stretched a 90 degree bend to about 20 s; retaining the full
        # feed-forward overshot the frozen reference.  This reference
        # governor is both faster and braking-feasible:
        #     omega^2 / (2 * alpha) <= abs(yaw_error)
        planned_yaw_rate=float(velocity[2])
        if synchronized:
            yaw_target=planned_yaw_rate+self.kp_yaw*yaw_error
        else:
            if stationary_planar and planned_yaw_rate*yaw_error<0.:
                yaw_target=0.
            else:
                yaw_acceleration=2.
                stopping_speed=math.sqrt(max(0.,2.*yaw_acceleration*abs(yaw_error)))
                desired_speed=min(abs(planned_yaw_rate)+self.kp_yaw*abs(yaw_error),
                                  stopping_speed,self.max_vyaw)
                yaw_target=math.copysign(desired_speed,yaw_error) if abs(yaw_error)>1e-9 else 0.
        vyaw=float(np.clip(yaw_target,-self.max_vyaw,self.max_vyaw))
        if abs(yaw_error)>self.heading_threshold:
            self.frozen=True;target=np.array([0.,0.,vyaw]);limit=np.array([self.max_acc,self.max_acc,2.])*dt
            self.last_command+=np.clip(target-self.last_command,-limit,limit)
            return self.last_command.copy(),desired,'heading_alignment'
        self.frozen=False
        desired,z=self.curve.evaluate(self.exec_time);velocity,z_rate=self.curve.evaluate(self.exec_time,1)
        goal,position_error,yaw_goal_error,arm_error=self._goal_errors(pose)
        at_end=self.exec_time>=self.curve.duration-1e-9
        if at_end and position_error<=self.finish_dist and yaw_goal_error<=self.goal_yaw_tolerance:
            self.last_command[:]=0.
            if not self.final_segment:return np.zeros(3),goal,'safe_hold'
            stopped=np.linalg.norm(self.last_command)<1e-3
            complete=arm_error<=self.goal_arm_tolerance and self.actual_clearance>=self.goal_clearance and stopped
            if complete:
                if self.goal_hold_started is None:self.goal_hold_started=now
                if now-self.goal_hold_started>=self.goal_hold_s:return np.zeros(3),goal,'finished'
                return np.zeros(3),goal,'goal_settling'
            self.goal_hold_started=None
            return np.zeros(3),goal,'goal_waiting_for_arm_or_clearance'
        self.goal_hold_started=None
        world=velocity[:2]+self.kp_pos*(desired[:2]-pose[:2])
        # Reduce feed-forward as feedback leaves the certified tube, but keep
        # the proportional correction active so the robot can converge back
        # instead of advancing its time reference farther ahead.
        if not synchronized:
            # Shared 9-D progress is frozen because at least one base/yaw/arm
            # component is outside its certified synchronization tube.  The
            # frozen XY reference may now lie behind delayed odometry.  A
            # proportional correction toward that obsolete point reverses
            # the base; once the arm catches up, feed-forward drives it
            # forward again, producing the observed corner hunting.  Hold
            # planar motion at a controlled stop while yaw/arm converge.
            # The supervisor may then continue or re-anchor from feedback.
            world=np.zeros(2)
        elif tracking_error>.05:
            feed_scale=float(np.clip((self.max_tracking_error-tracking_error)/max(self.max_tracking_error-.05,1e-6),0.,1.))
            world=feed_scale*velocity[:2]+self.kp_pos*(desired[:2]-pose[:2])
        speed=float(np.linalg.norm(world))
        if speed>self.max_vx:world*=self.max_vx/speed
        c=math.cos(pose[2]);s=math.sin(pose[2])
        vx=c*world[0]+s*world[1];vy=-s*world[0]+c*world[1]
        mid,_=self.curve.evaluate(min(self.curve.duration,self.exec_time+self.lookahead_s*.5))
        future,_=self.curve.evaluate(min(self.curve.duration,self.exec_time+self.lookahead_s))
        path_delta=mid[:2]-desired[:2]
        path_yaw=math.atan2(path_delta[1],path_delta[0]) if np.linalg.norm(path_delta)>1e-5 else desired[2]
        # Lateral motion is a certified planner decision.  Inferring it from
        # yaw-vs-tangent error made any optimiser yaw excursion turn into an
        # unintended holonomic slide in the executor.
        mode=self.curve.motion_mode(self.exec_time)
        intentional_lateral=mode==self.curve.LATERAL_MANEUVER
        if mode==self.curve.RECOVERY_ESCAPE:planar_limit=.05
        elif mode==self.curve.STAIRS:planar_limit=.25
        elif intentional_lateral:planar_limit=.30
        else:planar_limit=self.max_vx
        planar_speed=math.hypot(vx,vy)
        if planar_speed>planar_limit:
            vx*=planar_limit/planar_speed;vy*=planar_limit/planar_speed
        # The trajectory time law reaches zero at its endpoint, but the
        # command acceleration limiter can still be carrying cruise speed
        # when feedback enters the last few centimetres.  With a forward-only
        # base, overshooting is unrecoverable because the proportional return
        # command is correctly rejected as blind reverse motion.  Bound the
        # target by the physical stopping speed to the certified endpoint so
        # ordinary acceleration limiting begins braking before that point.
        # This is a tighter execution limit, not a relaxation of the planned
        # trajectory or collision certificate.
        goal_braking_distance=max(0.,position_error-.5*self.finish_dist)
        goal_speed_limit=math.sqrt(max(0.,2.*self.max_acc*goal_braking_distance))
        planar_speed=math.hypot(vx,vy)
        if planar_speed>goal_speed_limit:
            scale=goal_speed_limit/max(planar_speed,1e-12)
            vx*=scale;vy*=scale
        if intentional_lateral:
            vy=np.clip(vy,-min(self.max_vy,.20),min(self.max_vy,.20))
        elif mode==self.curve.STAIRS:
            vy=np.clip(vy,-min(self.max_vy,.05),min(self.max_vy,.05))
        else:
            lateral_limit=min(self.max_vy,math.tan(self.max_sideslip_rad)*max(abs(vx),.05));vy=np.clip(vy,-lateral_limit,lateral_limit)
        target=np.array([np.clip(vx,-self.max_vx,self.max_vx),np.clip(vy,-self.max_vy,self.max_vy),vyaw])
        limit=np.array([self.max_acc,self.max_acc,2.])*dt;self.last_command+=np.clip(target-self.last_command,-limit,limit)
        if not intentional_lateral:
            post_limit=min(self.max_vy,math.tan(self.max_sideslip_rad)*max(abs(self.last_command[0]),.05))
            if mode==self.curve.STAIRS:post_limit=min(post_limit,.05)
            self.last_command[1]=np.clip(self.last_command[1],-post_limit,post_limit)
        if not synchronized:return self.last_command.copy(),desired,'synchronization_frozen'
        labels={self.curve.LATERAL_MANEUVER:'tracking_lateral',self.curve.STAIRS:'tracking_stairs',
                self.curve.RECOVERY_ESCAPE:'tracking_escape'}
        return self.last_command.copy(),desired,labels.get(mode,'tracking')

    def arm_target(self):
        if self.curve is None:return None
        state,_=self.curve.evaluate(self.exec_time);velocity,_=self.curve.evaluate(self.exec_time,1)
        return state[3:],velocity[3:]


class MoveWatchdog:
    """Vendor-neutral bridge policy; the ROS node supplies the SDK callback."""
    def __init__(self,send_move,timeout=.3,limits=(.75,.35,1.0)):
        self.send_move=send_move;self.timeout=float(timeout);self.limits=np.asarray(limits,float)
        self.last_command=None

    def accept(self,command,now=None):
        now=time.monotonic() if now is None else float(now);u=np.asarray(command,float)
        if u.shape!=(3,) or not np.all(np.isfinite(u)):raise ValueError('Move command must be finite vx/vy/vyaw')
        u=np.clip(u,-self.limits,self.limits);self.last_command=now;self.send_move(*u);return u

    def poll(self,now=None):
        now=time.monotonic() if now is None else float(now)
        if self.last_command is None or now-self.last_command>self.timeout:
            self.send_move(0.,0.,0.);return False
        return True
