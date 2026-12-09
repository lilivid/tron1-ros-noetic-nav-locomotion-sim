#!/usr/bin/env python3
"""Conservative classified-LaserScan command gate with a pure offline core.

Inputs: /wf_step/planner_cmd_vel and configurable obstacle/clearing LaserScan
topics (default /scan and /clearing_scan, both in base_footprint). A shared
topic is one measurement stream, not independent sensor corroboration.
Outputs: /cmd_vel, /wf_step/obstacle_guard/status (JSON String).
No robot/actor pose, map, identities, recorded case path or truth input.
This is a sampled obstacle gate, not a certified physical stopping envelope.
Optional industrial_stage_activation permits a pre-industrial terrain phase:
only spatial filtering is delegated to the existing terrain planner; command,
scan/frame/pair and clock validity remain mandatory. Activation is one-way.
The downstream bridge MUST also gate policy commands on fresh guard status.
"""
import json
import math
import threading
from dataclasses import dataclass, fields


@dataclass
class GuardConfig:
    enabled: bool = True
    frame: str = 'base_footprint'
    forward_reach: float = 1.65
    half_width: float = 1.0
    min_obstacle_points: int = 3
    min_clear_points: int = 3
    minimum_hold: float = .6
    clear_span: float = .35
    clear_samples: int = 2
    max_scan_age: float = .6
    max_pair_skew: float = .15
    future_tolerance: float = .02
    max_command_age: float = .5
    translation_epsilon: float = .01
    rotation_epsilon: float = .01
    rotation_radius: float = 1.0
    rotation_sectors: int = 8
    direction_reset_angle: float = .05
    rotation_escape_max_translation: float = .16
    rotation_escape_min_angular: float = .04

    def validate(self):
        numeric = ('forward_reach','half_width','minimum_hold','clear_span','max_scan_age',
                   'max_pair_skew','future_tolerance','max_command_age','translation_epsilon',
                   'rotation_epsilon','rotation_radius','direction_reset_angle',
                   'rotation_escape_max_translation','rotation_escape_min_angular')
        if not all(math.isfinite(float(getattr(self,k))) and float(getattr(self,k))>0 for k in numeric):
            raise ValueError('guard_configuration_requires_positive_finite_values')
        if self.min_obstacle_points < 3 or self.min_clear_points < 3 or self.clear_samples < 2 or self.rotation_sectors < 4:
            raise ValueError('guard_configuration_requires_at_least_3_points_2_scans_4_rotation_sectors')
        if not isinstance(self.frame,str) or not self.frame.strip('/'):
            raise ValueError('invalid_guard_frame')


def finite(value):
    return isinstance(value,(int,float)) and not isinstance(value,bool) and math.isfinite(value)


def angle_delta(a,b):
    return math.atan2(math.sin(a-b),math.cos(a-b))


class ObstacleGuard:
    """All mutating calls must be serialized by the ROS wrapper's single lock."""
    def __init__(self, config=None, industrial_stage_activation=False):
        self.config=config or GuardConfig();self.config.validate()
        if type(industrial_stage_activation) is not bool or type(self.config.enabled) is not bool:
            raise ValueError('guard_stage_flags_require_boolean_values')
        if not self.config.enabled and not industrial_stage_activation:
            raise ValueError('disabled_guard_requires_explicit_industrial_stage_activation')
        self.industrial_stage_activation=industrial_stage_activation
        self.activation_stamp=None
        self.command=[0.,0.,0.];self.command_stamp=None;self.command_error=None
        self.scans={'obstacle':None,'clearing':None};self.scan_errors={'obstacle':None,'clearing':None}
        self.matched_pair=None
        self.active=False;self.direction=None;self.holding=False;self.reason='idle_before_first_motion_intent'
        self.hold_since=None;self.last_hold_started=None;self.last_release=None;self.last_now=None
        self.clear_first=None;self.clear_last=None;self.clear_count=0;self.evidence_direction=None
        self.transition_count=0
        self.status_sequence=0
        self.rotation_escape=False
        self.rotation_clear_first=None;self.rotation_clear_last=None;self.rotation_clear_count=0

    def enable_industrial_guard(self, now):
        """One-way explicit phase transition; caller holds the publication lock.

        Pre-activation scans remain available for reverse-stamp validation,
        but neither of them may count as post-activation release evidence.
        """
        if not finite(now) or now < 0:
            self.active=True;self.rotation_escape=False
            self._hold(self.last_now if self.last_now is not None else 0.,'invalid_activation_clock')
            self.reset_rotation_clear()
            return False,'invalid_activation_clock'
        if self.last_now is not None and now < self.last_now-1e-9:
            self.active=True;self.rotation_escape=False
            self.tick(now)
            return False,'simulation_clock_reversed'
        if self.config.enabled:
            return True,'industrial_guard_already_enabled'
        if not self.industrial_stage_activation:
            return False,'industrial_stage_activation_not_configured'
        self.config.enabled=True;self.activation_stamp=float(now)
        self.active=True;self.rotation_escape=False
        self.reset_clear();self.reset_rotation_clear()
        self._hold(now,'industrial_activation_wait',reset=True)
        # Start a new full minimum-hold interval even if a terrain data hold
        # was already active. Old clear/rotation evidence cannot release it.
        self.hold_since=float(now);self.last_hold_started=float(now)
        return True,'industrial_guard_enabled_waiting_fresh_clear_scans'

    def reset_rotation_clear(self):
        self.rotation_clear_first=None;self.rotation_clear_last=None;self.rotation_clear_count=0

    def reset_clear(self):
        self.clear_first=None;self.clear_last=None;self.clear_count=0;self.evidence_direction=None

    def set_command(self, values, stamp):
        if len(values)!=3 or not finite(stamp) or not all(finite(v) for v in values):
            self.command_error='malformed_planner_command';self.active=True;self.command=[0.,0.,0.]
            return
        self.command=list(map(float,values));self.command_stamp=float(stamp);self.command_error=None
        vx,vy,wz=self.command;new=None
        if math.hypot(vx,vy)>=self.config.translation_epsilon:
            new=dict(mode='translation',angle=math.atan2(vy,vx))
        elif abs(wz)>=self.config.rotation_epsilon:
            new=dict(mode='rotation',angle=None)
        if new is not None:
            self.active=True
            old=self.direction
            if old is None or old['mode']!=new['mode'] or (new['mode']=='translation' and
                    abs(angle_delta(old['angle'],new['angle']))>self.config.direction_reset_angle):
                self.reset_clear()
            self.direction=new
        # Zero intent deliberately retains the last nonzero direction and mode.

    def set_scan(self, kind, stamp, frame, angle_min, angle_increment, range_min, range_max, ranges, angle_max=None):
        if kind not in self.scans:
            raise ValueError('unknown_scan_kind')
        error=None;angle_convention='not_supplied'
        values=(stamp,angle_min,angle_increment,range_min,range_max)
        if not all(finite(v) for v in values) or angle_increment<=0 or range_min<0 or range_max<=range_min:
            error='malformed_'+kind+'_scan'
        elif not isinstance(frame,str) or frame.lstrip('/')!=self.config.frame.lstrip('/'):
            error='wrong_'+kind+'_frame'
        elif not ranges or len(ranges)>100000:
            error='empty_or_oversize_'+kind+'_scan'
        elif angle_increment*(len(ranges)-1)>2*math.pi+.1:
            error='invalid_'+kind+'_angular_coverage'
        elif angle_max is not None:
            # LaserScan producers use either the last ray angle (inclusive)
            # or the next-bin boundary (exclusive, ROS1 pointcloud_to_laserscan
            # 1.4.1 uses ceil((max-min)/increment) rays). Accept only these two
            # explicit conventions within float32 roundoff, not a one-bin band.
            tolerance=max(1e-6,abs(angle_increment)*1e-4)
            if not finite(angle_max):error='inconsistent_'+kind+'_angles'
            elif abs(angle_max-(angle_min+(len(ranges)-1)*angle_increment))<=tolerance:
                angle_convention='inclusive_last_ray'
            elif abs(angle_max-(angle_min+len(ranges)*angle_increment))<=tolerance:
                angle_convention='exclusive_next_bin'
            else:error='inconsistent_'+kind+'_angles'
        old=self.scans[kind]
        if error is None and old is not None and stamp<old['stamp']-1e-9:
            error='reversed_'+kind+'_stamp'
        if error:
            self.scan_errors[kind]=error;self.reset_clear();return
        points=[]
        for index,value in enumerate(ranges):
            # NaN/inf/range_max mean no usable finite return, never free space.
            if finite(value) and range_min<float(value)<range_max:
                a=angle_min+index*angle_increment
                points.append((float(value)*math.cos(a),float(value)*math.sin(a)))
        self.scans[kind]=dict(stamp=float(stamp),points=points,total_beams=len(ranges),
                              angular_span=angle_increment*(len(ranges)-1),angle_convention=angle_convention)
        self.scan_errors[kind]=None
        obstacle,clearing=self.scans['obstacle'],self.scans['clearing']
        if obstacle is not None and clearing is not None and abs(obstacle['stamp']-clearing['stamp'])<=self.config.max_pair_skew:
            self.matched_pair=(obstacle,clearing)

    def region_evidence(self, pair=None, direction=None):
        obstacle,clearing=pair if pair is not None else (self.scans['obstacle'],self.scans['clearing'])
        direction=self.direction if direction is None else direction
        hits=0;free=0;sectors=set();mode=direction['mode'] if direction else None
        if not direction:
            return dict(obstacle_points=0,clear_points=0,clear_coverage=False,missing_rotation_sectors=[])
        if mode=='translation':
            c,s=math.cos(direction['angle']),math.sin(direction['angle'])
            def coordinate(point):return c*point[0]+s*point[1],-s*point[0]+c*point[1]
            for point in obstacle['points'] if obstacle else []:
                forward,lateral=coordinate(point)
                hits+=int(0<=forward<=self.config.forward_reach and abs(lateral)<=self.config.half_width)
            for point in clearing['points'] if clearing else []:
                forward,lateral=coordinate(point)
                # The measured finite ray crosses the front edge of the region.
                # Its endpoint need not remain inside the lateral strip after
                # passing that edge. Inf/missing beams never entered points.
                free+=int(forward>self.config.forward_reach and
                    abs(lateral*self.config.forward_reach/forward)<=self.config.half_width)
            coverage=free>=self.config.min_clear_points;missing=[]
        else:
            hits=sum(math.hypot(*point)<=self.config.rotation_radius for point in (obstacle['points'] if obstacle else []))
            for point in clearing['points'] if clearing else []:
                if math.hypot(*point)>self.config.rotation_radius:
                    free+=1
                    angle=(math.atan2(point[1],point[0])+2*math.pi)%(2*math.pi)
                    sectors.add(min(self.config.rotation_sectors-1,int(angle/(2*math.pi)*self.config.rotation_sectors)))
            missing=sorted(set(range(self.config.rotation_sectors))-sectors)
            coverage=not missing and free>=self.config.min_clear_points
        return dict(obstacle_points=hits,clear_points=free,clear_coverage=coverage,
                    missing_rotation_sectors=missing)

    def _hold(self, now, reason, reset=True):
        if not self.holding:
            self.holding=True;self.hold_since=now;self.last_hold_started=now;self.transition_count+=1
        self.reason=reason
        if reset:self.reset_clear()

    def tick(self, now):
        previous_escape=self.rotation_escape;self.rotation_escape=False
        if not finite(now):
            self._hold(self.last_now if self.last_now is not None else 0.,'invalid_simulation_clock')
            return [0.,0.,0.],self.status(self.last_now if self.last_now is not None else 0.,{},[0.,0.,0.])
        if self.last_now is not None and now<self.last_now-1e-9:
            self.scans={'obstacle':None,'clearing':None};self.command_stamp=None
            self.matched_pair=None
            self.reset_rotation_clear()
            self._hold(now,'simulation_clock_reversed')
        self.last_now=now
        evidence=self.region_evidence()
        coherent=self.region_evidence(self.matched_pair) if self.matched_pair is not None else None
        evidence.update(coherent_obstacle_points=coherent['obstacle_points'] if coherent else None,
                        coherent_clear_points=coherent['clear_points'] if coherent else None,
                        coherent_clear_coverage=coherent['clear_coverage'] if coherent else False,
                        coherent_missing_rotation_sectors=coherent['missing_rotation_sectors'] if coherent else [])
        if not self.active:
            self.reason='idle_before_first_motion_intent';return [0.,0.,0.],self.status(now,evidence,[0.,0.,0.])
        error=self.command_error
        if error is None and (self.command_stamp is None or now-self.command_stamp>self.config.max_command_age):error='stale_planner_command'
        if error is None and now-self.command_stamp < -self.config.future_tolerance:error='future_planner_command'
        if error is None and self.direction is None:error='no_valid_motion_direction'
        for kind in ('obstacle','clearing'):
            scan=self.scans[kind]
            if error is None and self.scan_errors[kind]:error=self.scan_errors[kind]
            if error is None and scan is None:error='missing_'+kind+'_scan'
            if error is None and now-scan['stamp'] < -self.config.future_tolerance:error='future_'+kind+'_scan'
            if error is None and now-scan['stamp']>self.config.max_scan_age:error='stale_'+kind+'_scan'
        pair=self.matched_pair
        if error is None and pair is None:error='awaiting_coherent_scan_pair'
        if error is None and any(now-s['stamp']>self.config.max_scan_age for s in pair):error='stale_coherent_scan_pair'
        if error is None and any(now-s['stamp'] < -self.config.future_tolerance for s in pair):error='future_coherent_scan_pair'
        if (error is None and self.activation_stamp is not None and
                any(s['stamp'] <= self.activation_stamp+1e-9 for s in pair)):
            error='awaiting_post_activation_scan_pair'
        if error is not None:self._hold(now,error)
        elif self.config.enabled and evidence['obstacle_points']>=self.config.min_obstacle_points:self._hold(now,'obstacle_in_motion_region')
        elif self.config.enabled and coherent['obstacle_points']>=self.config.min_obstacle_points:self._hold(now,'awaiting_clear_coherent_pair')
        elif self.config.enabled and not coherent['clear_coverage']:self._hold(now,'insufficient_finite_clearing_coverage')
        elif self.holding:
            stamps=tuple(s['stamp'] for s in pair)
            d=self.direction
            changed=self.evidence_direction is not None and (self.evidence_direction['mode']!=d['mode'] or
                (d['mode']=='translation' and abs(angle_delta(self.evidence_direction['angle'],d['angle']))>self.config.direction_reset_angle))
            if changed:self.reset_clear()
            if self.clear_last is None or all(new>old+1e-9 for new,old in zip(stamps,self.clear_last)):
                if self.clear_first is None:self.clear_first=stamps;self.evidence_direction=dict(d)
                self.clear_last=stamps;self.clear_count+=1
            span=0. if self.clear_first is None else min(b-a for a,b in zip(self.clear_first,self.clear_last))
            if (now-self.hold_since>=self.config.minimum_hold and self.clear_count>=self.config.clear_samples and span>=self.config.clear_span):
                self.holding=False;self.last_release=now;self.reason='clear_release';self.transition_count+=1
            else:self.reason='clear_recovery_wait'
        else:self.reason='clear_motion_region'
        if not self.config.enabled and not self.holding:
            self.reason='terrain_planner_forwarding'
        # Keep the translation hold and its independent clearing history even
        # when a safe, planner-requested slow turn can continue. Status holding
        # denotes full stop; translation_blocked distinguishes this exception.
        rotation=self.region_evidence(direction=dict(mode='rotation',angle=None))
        rotation_pair=self.region_evidence(self.matched_pair,dict(mode='rotation',angle=None)) if self.matched_pair else None
        evidence.update(rotation_obstacle_points=rotation['obstacle_points'],
            rotation_missing_sectors=rotation['missing_rotation_sectors'],
            coherent_rotation_obstacle_points=rotation_pair['obstacle_points'] if rotation_pair else None,
            coherent_rotation_missing_sectors=rotation_pair['missing_rotation_sectors'] if rotation_pair else [])
        candidate=(self.config.enabled and self.holding and error is None and self.direction['mode']=='translation' and
            math.hypot(*self.command[:2])<=self.config.rotation_escape_max_translation and
            abs(self.command[2])>=self.config.rotation_escape_min_angular and
            rotation['obstacle_points']<self.config.min_obstacle_points and rotation['clear_coverage'] and
            rotation_pair['obstacle_points']<self.config.min_obstacle_points and rotation_pair['clear_coverage'])
        if candidate:
            stamps=tuple(s['stamp'] for s in pair)
            if self.rotation_clear_last is None or all(new>old+1e-9 for new,old in zip(stamps,self.rotation_clear_last)):
                if self.rotation_clear_first is None:self.rotation_clear_first=stamps
                self.rotation_clear_last=stamps;self.rotation_clear_count+=1
            span=min(b-a for a,b in zip(self.rotation_clear_first,self.rotation_clear_last))
            if (now-self.hold_since>=self.config.minimum_hold and
                    self.rotation_clear_count>=self.config.clear_samples and span>=self.config.clear_span):
                self.rotation_escape=True;self.reason='translation_blocked_rotation_escape'
        else:
            self.reset_rotation_clear()
            if previous_escape and self.holding:
                # Returning from allowed rotation to a full stop starts a new
                # minimum hold, rather than reusing an old elapsed hold timer.
                self.hold_since=now;self.last_hold_started=now;self.transition_count+=1
        output=[0.,0.,0.] if self.holding else list(self.command)
        if self.rotation_escape:output=[0.,0.,self.command[2]]
        return output,self.status(now,evidence,output)

    def status(self, now, evidence, applied=None):
        self.status_sequence+=1
        applied=list(applied) if applied is not None else [0.,0.,0.]
        obstacle,clearing=self.scans['obstacle'],self.scans['clearing']
        span=0. if self.clear_first is None or self.clear_last is None else min(b-a for a,b in zip(self.clear_first,self.clear_last))
        direction=dict(self.direction) if self.direction else None
        if direction and direction['mode']=='translation':direction['unit_xy']=[math.cos(direction['angle']),math.sin(direction['angle'])]
        return dict(stamp=now,sim_time=now,status_sequence=self.status_sequence,
            enabled=self.config.enabled,active=self.active,applied_command=applied,
            stage='industrial_guard' if self.config.enabled else 'terrain_planner_only',
            industrial_stage_activation=self.industrial_stage_activation,activation_stamp=self.activation_stamp,
            holding=self.holding and not self.rotation_escape,motion_hold=self.holding and not self.rotation_escape,
            translation_blocked=bool(self.holding and direction and direction['mode']=='translation'),
            rotation_escape=self.rotation_escape,rotation_clear_sample_count=self.rotation_clear_count,
            rotation_clear_source_span=(min(b-a for a,b in zip(self.rotation_clear_first,self.rotation_clear_last))
                if self.rotation_clear_first is not None and self.rotation_clear_last is not None else 0.),
            reason=self.reason,frame=self.config.frame,
            scan_stamp=obstacle['stamp'] if obstacle else None,clearing_stamp=clearing['stamp'] if clearing else None,
            scan_errors=dict(self.scan_errors),
            scan_angle_convention=obstacle['angle_convention'] if obstacle else None,
            clearing_angle_convention=clearing['angle_convention'] if clearing else None,
            source_age=now-obstacle['stamp'] if obstacle else None,clearing_age=now-clearing['stamp'] if clearing else None,
            command_stamp=self.command_stamp,command_age=now-self.command_stamp if self.command_stamp is not None else None,
            planner_receipt_stamp=self.command_stamp,planner_message_has_header=False,
            direction=direction,active_direction=direction,hold_since=self.hold_since,
            coherent_scan_stamp=self.matched_pair[0]['stamp'] if self.matched_pair else None,
            coherent_clearing_stamp=self.matched_pair[1]['stamp'] if self.matched_pair else None,
            last_hold_started=self.last_hold_started,last_release=self.last_release,
            hold_elapsed=max(0.,now-self.hold_since) if self.holding and self.hold_since is not None else 0.,
            clear_sample_count=self.clear_count,clear_source_span=span,transition_count=self.transition_count,
            desired=list(self.command),parameters={f.name:getattr(self.config,f.name) for f in fields(self.config)},
            scope='Finite scan evidence and zero-command gate; no physical stopping-distance guarantee.',**evidence)


def main():
    import rospy
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import Trigger, TriggerResponse
    rospy.init_node('wf_obstacle_guard')
    defaults=GuardConfig()
    config=GuardConfig(**{f.name:rospy.get_param('~'+f.name,getattr(defaults,f.name)) for f in fields(defaults)})
    core=ObstacleGuard(config,rospy.get_param('~industrial_stage_activation',False));lock=threading.RLock()
    obstacle_topic=rospy.get_param('~obstacle_topic','/scan')
    clearing_topic=rospy.get_param('~clearing_topic','/clearing_scan')
    if not all(isinstance(t,str) and t.strip() for t in (obstacle_topic,clearing_topic)):
        raise ValueError('scan_topics_must_be_nonempty_strings')
    same_stream=rospy.resolve_name(obstacle_topic)==rospy.resolve_name(clearing_topic)
    command_pub=rospy.Publisher('/cmd_vel',Twist,queue_size=1)
    status_pub=rospy.Publisher('/wf_step/obstacle_guard/status',String,queue_size=2,latch=True)
    def publish():
        values,status=core.tick(rospy.get_time());message=Twist()
        message.linear.x,message.linear.y,message.angular.z=values
        status['applied']=values
        status['scan_source_topics']=dict(obstacle=obstacle_topic,clearing=clearing_topic,
            same_measurement_stream=same_stream)
        # A single lock protects state and both publications. Callback zeros
        # cannot be overwritten by a timer computed from an earlier scan.
        command_pub.publish(message);status_pub.publish(String(data=json.dumps(status,allow_nan=False)))
    def activate_callback(_request):
        with lock:
            success,message=core.enable_industrial_guard(rospy.get_time())
            publish()
            return TriggerResponse(success=success,message=message)
    rospy.Service('~enable_industrial_guard',Trigger,activate_callback)
    def command_callback(message):
        with lock:
            values=[message.linear.x,message.linear.y,message.angular.z]
            if not all(finite(v) and v==0. for v in (message.linear.z,message.angular.x,message.angular.y)):
                values=[float('nan')]*3
            core.set_command(values,rospy.get_time());publish()
    def scan_callback(message,kinds):
        with lock:
            for kind in kinds:
                core.set_scan(kind,message.header.stamp.to_sec(),message.header.frame_id,
                    message.angle_min,message.angle_increment,message.range_min,message.range_max,
                    message.ranges,message.angle_max)
            publish()
    def timer_callback(_event):
        with lock:publish()
    rospy.Subscriber('/wf_step/planner_cmd_vel',Twist,command_callback,queue_size=1,tcp_nodelay=True)
    if same_stream:
        rospy.Subscriber(obstacle_topic,LaserScan,scan_callback,callback_args=('obstacle','clearing'),queue_size=1,tcp_nodelay=True)
    else:
        rospy.Subscriber(obstacle_topic,LaserScan,scan_callback,callback_args=('obstacle',),queue_size=1,tcp_nodelay=True)
        rospy.Subscriber(clearing_topic,LaserScan,scan_callback,callback_args=('clearing',),queue_size=1,tcp_nodelay=True)
    rospy.Timer(rospy.Duration(.05),timer_callback)
    def shutdown():
        with lock:
            core.active=True;core.rotation_escape=False;core._hold(rospy.get_time(),'guard_shutdown')
            command_pub.publish(Twist());status_pub.publish(String(data=json.dumps(core.status(rospy.get_time(),{}),allow_nan=False)))
    rospy.on_shutdown(shutdown)
    rospy.spin()


if __name__=='__main__':main()
