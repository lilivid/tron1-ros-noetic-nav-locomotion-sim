#!/usr/bin/env python3
"""INACTIVE CANDIDATE. Optional LIO-only affine feedforward plus original travel feedback; disabled by default.

Never launch beside the existing bridge: both publish /policy/cmd_vel.
Official policy weights, emergency interlocks and Gym conversion are unchanged.
"""
import math,copy,json,threading,rospy,tf2_ros
from dataclasses import fields
from travel_velocity_feedforward import AdapterConfig,TravelVelocityAdapter
from travel_velocity_debug import TravelDebugPublisher
from navigation_origin_projection import LockedProjection
from hold_imu_rate import BodyYawRate
from geometry_msgs.msg import Twist,TransformStamped
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool,String
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion,quaternion_from_euler
rospy.init_node('wf_step_nav_bridge')
navigation_origin=LockedProjection(rospy,rospy.get_param('~projected_navigation_origin',False))
precalibration_hold=rospy.get_param('~precalibration_hold',False)
origin_applied=not navigation_origin.enabled
_adapter_defaults=AdapterConfig()
_adapter_config=AdapterConfig(**{f.name:rospy.get_param('~travel_feedback/'+f.name,getattr(_adapter_defaults,f.name)) for f in fields(AdapterConfig)})
travel_adapter=TravelVelocityAdapter(_adapter_config)
travel_debug=TravelDebugPublisher(rospy,String,travel_adapter)
hold_parameters={name:float(rospy.get_param('~'+name,default)) for name,default in
 dict(hold_yaw_tau=.25,hold_yaw_kp=.2,hold_yaw_ki=.08,hold_position_yaw_kp=.8).items()}
for name,limits in dict(hold_yaw_tau=(.02,.5),hold_yaw_kp=(0.,1.),hold_yaw_ki=(0.,.2),hold_position_yaw_kp=(0.,2.)).items():
 if not math.isfinite(hold_parameters[name]) or not limits[0]<=hold_parameters[name]<=limits[1]:
  raise ValueError('Invalid experimental hold parameter: '+name)
hold_yaw_source=rospy.get_param('~hold_yaw_source','lio')
if hold_yaw_source not in ('lio','imu'):raise ValueError('Invalid hold yaw source')
if hold_yaw_source=='imu' and hold_parameters['hold_yaw_ki']!=0.:
 raise ValueError('Experimental IMU damping requires zero yaw integral gain')
hold_imu=BodyYawRate(tau=.02);hold_imu_seen=False;hold_imu_latched=None
experimental_hold_yaw=hold_yaw_source!='lio' or hold_parameters!=dict(hold_yaw_tau=.25,hold_yaw_kp=.2,hold_yaw_ki=.08,hold_position_yaw_kp=.8)
yaw_integral_mode=None
hold_yaw_rate=0.;raw_yaw_rate=0.
hold_debug_pub=rospy.Publisher('/wf_step/hold_debug',String,queue_size=100)
tf=tf2_ros.TransformBroadcaster();odom_pub=rospy.Publisher('/odom',Odometry,queue_size=5)
pub=rospy.Publisher('/policy/cmd_vel',Twist,queue_size=1)
geometry_motion_gate=bool(rospy.get_param('~geometry_motion_gate',False))
obstacle_motion_gate=bool(rospy.get_param('~obstacle_motion_gate',False))
staged_obstacle_guard=bool(rospy.get_param('~staged_obstacle_guard',False))
obstacle_gate={'status':None,'receipt':None,'last_source_stamp':None,'last_sequence':None,'rejected_old_status':0,'industrial_seen':False}
geometry_monitor_required=bool(rospy.get_param('~geometry_monitor_required',rospy.get_param('/wf_step/geometry_monitor_required',False)))
if geometry_motion_gate and (not geometry_monitor_required or not navigation_origin.enabled):
 raise RuntimeError('geometry_motion_gate requires geometry monitor and projected origin')
motion_lock=threading.RLock()
gate_stop_pub=rospy.Publisher('/wf_step/emergency_stop',Bool,queue_size=1,latch=True) if geometry_motion_gate else None
gate_status_pub=rospy.Publisher('/wf_step/nav_bridge/motion_gate/status',String,queue_size=2,latch=True) if geometry_motion_gate else None
gate={'monitor':None,'receipt':None,'holding_since':None,'reason':None,'latched':None,
      'recovery_stamps':[],'recovered_at':None,'monitor_recovery_accepted':False,
      'last_clock':None,'last_lio_stamp':None,'last_monitor_stamp':None,
      'last_coherent_stamp':None,'recovery_requires_local':False}
# Operational watchdog values, not a certified physical stopping envelope.
gate_limits=dict(max_lio_age=.25,max_status_age=.15,max_hold=.75,
                 hard_source_age=.75,recovery_count=3,recovery_span=.2,future_tolerance=.02)
prev=None;pose_time=-1;vel=[0.,0.,0.];pos=[0.,0.,0.];cmd=Twist();cmd_time=-1
out=[0.,0.,0.];integral=[0.,0.,0.];anchor=None;zero_since=None
emergency_stop=False
def emergency_stop_callback(message):
 global emergency_stop,out,integral,anchor,zero_since
 with motion_lock:
  # Only an explicit existing emergency release may change this flag. A ready
  # geometry status never publishes False or clears either emergency latch.
  emergency_stop=bool(message.data) or bool(gate['latched']) or bool(hold_imu_latched)
  travel_adapter.reset('emergency_stop' if emergency_stop else 'released')
  out=[0.,0.,0.];integral=[0.,0.,0.];anchor=None;zero_since=None
  pub.publish(Twist())

def _gate_reset_output(reason):
 global out,integral,anchor,zero_since
 out=[0.,0.,0.];integral=[0.,0.,0.];anchor=None;zero_since=None
 travel_adapter.reset(reason)
 pub.publish(Twist())

def _obstacle_gate_problem(now):
 if not obstacle_motion_gate or not navigation_origin.ready_published:return None
 s=obstacle_gate['status'];receipt=obstacle_gate['receipt']
 if not isinstance(s,dict) or receipt is None:return 'obstacle_guard_missing'
 try:stamp=float(s['sim_time'])
 except (KeyError,TypeError,ValueError):return 'obstacle_guard_invalid_time'
 if not all(math.isfinite(v) for v in (now,stamp,receipt)):return 'obstacle_guard_nonfinite_time'
 if min(now-stamp,now-receipt)<-.02:return 'obstacle_guard_future'
 if max(now-stamp,now-receipt)>.20:return 'obstacle_guard_stale'
 terrain_stage=(staged_obstacle_guard and not obstacle_gate['industrial_seen'] and
  s.get('enabled') is False and s.get('stage')=='terrain_planner_only' and
  s.get('industrial_stage_activation') is True and s.get('activation_stamp') is None)
 if (s.get('enabled') is not True and not terrain_stage) or not isinstance(s.get('active'),bool) or not isinstance(s.get('holding'),bool):
  return 'obstacle_guard_invalid_status'
 if s.get('enabled') is True:obstacle_gate['industrial_seen']=True
 try:
  applied=s['applied_command']
  if type(s.get('status_sequence')) is not int or s['status_sequence']<0:raise ValueError()
  if not isinstance(applied,list) or len(applied)!=3 or not all(math.isfinite(float(v)) for v in applied):raise ValueError()
  if (s['holding'] or not s['active']) and any(float(v)!=0. for v in applied):raise ValueError()
  if not isinstance(s.get('rotation_escape'),bool) or not isinstance(s.get('translation_blocked'),bool):raise ValueError()
  if s['rotation_escape'] and (not s['translation_blocked'] or s['holding'] or not s['active'] or any(float(v)!=0. for v in applied[:2])):raise ValueError()
  if s['translation_blocked'] and not (s['rotation_escape'] or s['holding']):raise ValueError()
 except (KeyError,TypeError,ValueError,OverflowError):return 'obstacle_guard_invalid_command'
 if s['holding']:return 'obstacle_guard_'+str(s.get('reason','hold'))
 return None

def obstacle_status_callback(message):
 global cmd,cmd_time
 try:
  value=json.loads(message.data)
  if not isinstance(value,dict):raise ValueError('not_object')
 except (TypeError,ValueError):value=None
 with motion_lock:
  now=rospy.get_time()
  try:stamp=float(value['sim_time'])
  except (TypeError,KeyError,ValueError):stamp=float('nan')
  previous=obstacle_gate['last_source_stamp']
  sequence=value.get('status_sequence') if isinstance(value,dict) else None
  old=(previous is not None and (stamp<previous or
       (stamp==previous and (type(sequence) is not int or sequence<=obstacle_gate['last_sequence']))))
  if math.isfinite(stamp) and old:
   obstacle_gate['rejected_old_status']+=1
   return
  previous_escape=bool((obstacle_gate['status'] or {}).get('rotation_escape'))
  obstacle_gate['status']=value;obstacle_gate['receipt']=now
  reason=_obstacle_gate_problem(now)
  if math.isfinite(stamp) and -.02<=now-stamp<=.20 and type(sequence) is int and sequence>=0:
   obstacle_gate['last_source_stamp']=stamp;obstacle_gate['last_sequence']=sequence
  if reason:
   cmd=Twist();cmd_time=-1;_gate_reset_output(reason)
  elif navigation_origin.ready_published:
   # One message carries both clearance decision and its executable command.
   # No ordering assumption between guard status and /cmd_vel is required.
   applied=value['applied_command'];cmd=Twist()
   cmd.linear.x,cmd.linear.y,cmd.angular.z=map(float,applied);cmd_time=stamp
   if value['rotation_escape'] and not previous_escape:
    _gate_reset_output('obstacle_guard_rotation_escape_enter')

def _gate_latch(reason,now):
 global emergency_stop
 if gate['latched'] is None:
  gate['latched']=reason
  gate_stop_pub.publish(Bool(data=True))
 emergency_stop=True
 gate['reason']=reason
 _gate_reset_output(reason)

def _gate_status(now,reason):
 if gate_status_pub is None:return
 m=gate['monitor'] or {};stamps=gate['recovery_stamps'];since=gate['holding_since']
 value=dict(sim_time=now,enabled=geometry_motion_gate,active=navigation_origin.ready_published,
  motion_hold=bool(reason or emergency_stop),reason=reason or ('emergency_stop' if emergency_stop else 'ok'),latched_stop=bool(gate['latched'] or emergency_stop),
  contract_id=(navigation_origin.contract or {}).get('contract_id'),
  holding_since=since,hold_elapsed=0. if since is None else max(0.,now-since),
  recovery_count=len(stamps),recovery_span=stamps[-1]-stamps[0] if len(stamps)>1 else 0.,
  recovered_at=gate['recovered_at'],monitor_recovery_accepted=gate['monitor_recovery_accepted'],
  lio_source_stamp=pose_time,lio_age=now-pose_time,monitor_receipt=gate['receipt'],
  monitor_sim_time=m.get('sim_time'),monitor_motion_hold=m.get('motion_hold'),
  monitor_reason=m.get('reason'),recovery_requires_local=gate['recovery_requires_local'],parameters=gate_limits,
  scope='Policy-command zero gate only; zero command is not certified instantaneous physical rest.')
 def finite_json(v):
  if isinstance(v,float) and not math.isfinite(v):return None
  if isinstance(v,dict):return {k:finite_json(x) for k,x in v.items()}
  if isinstance(v,list):return [finite_json(x) for x in v]
  return v
 gate_status_pub.publish(json.dumps(finite_json(value),allow_nan=False))

def _gate_problem(now):
 """Return (reason, hard fault); only current-run measured status is trusted."""
 if not math.isfinite(now) or not math.isfinite(pose_time):return 'invalid_bridge_lio_time',True
 if gate['last_clock'] is not None and now<gate['last_clock']-1e-9:return 'bridge_clock_time_reversed',True
 if gate['last_lio_stamp'] is not None and pose_time<gate['last_lio_stamp']-1e-9:return 'bridge_lio_time_reversed',True
 gate['last_clock']=now;gate['last_lio_stamp']=pose_time
 age=now-pose_time
 # Cross-topic /clock delivery can trail finite source data briefly. Such data
 # still cannot authorize motion. Use the original absolute source-age bound
 # symmetrically for severe future data; do not widen the .02 eligibility rule.
 if age < -gate_limits['hard_source_age']:return 'bridge_lio_hard_future',True
 if age > gate_limits['hard_source_age']:return 'bridge_lio_hard_timeout',True
 lio_problem=('future_bridge_lio' if age < -gate_limits['future_tolerance'] else
              'bridge_stale_lio' if age > gate_limits['max_lio_age'] else None)
 m=gate['monitor'];receipt=gate['receipt']
 if m is None or receipt is None:return lio_problem or 'awaiting_geometry_status',False
 if m.get('latched_stop') is True or m.get('latched') is True:return 'geometry_monitor_latched',True
 if m.get('contract_id')!=(navigation_origin.contract or {}).get('contract_id'):
  # A pre-origin startup heartbeat can arrive just after origin publication.
  if m.get('contract_id') is None and m.get('reason')=='awaiting_origin_or_sensors':return 'awaiting_geometry_contract',False
  return 'geometry_monitor_wrong_contract',True
 if m.get('armed') is not True:return 'geometry_monitor_disarmed',True
 try:
  source=float(m['sim_time']);coherent=float(m['coherent_geometry_stamp'])
 except (KeyError,TypeError,ValueError):return 'invalid_geometry_status_time',True
 if not all(math.isfinite(v) for v in (receipt,source,coherent)):return 'nonfinite_geometry_status_time',True
 if gate['last_monitor_stamp'] is not None and source<gate['last_monitor_stamp']-1e-9:return 'geometry_status_time_reversed',True
 if gate['last_coherent_stamp'] is not None and coherent<gate['last_coherent_stamp']-1e-9:return 'geometry_coherent_time_reversed',True
 gate['last_monitor_stamp']=source;gate['last_coherent_stamp']=coherent
 future=min(now-receipt,now-source,now-coherent)
 if future < -gate_limits['hard_source_age']:return 'geometry_status_hard_future',True
 if now-coherent>gate_limits['hard_source_age']:return 'geometry_source_hard_timeout',True
 # Check all hard integrity faults before returning a transient timing fault.
 if lio_problem:return lio_problem,False
 if future < -gate_limits['future_tolerance']:return 'future_geometry_status',False
 if now-receipt>gate_limits['max_status_age']:return 'geometry_status_receipt_stale',False
 if now-source>gate_limits['max_status_age']:return 'geometry_status_source_stale',False
 if now-coherent>gate_limits['max_lio_age']:return 'geometry_coherent_source_stale',False
 if m.get('motion_hold') is not False or m.get('ready') is not True:return 'geometry_monitor_motion_hold',False
 return None,False

def _gate_decision(now):
 if not geometry_motion_gate or not navigation_origin.ready_published:return None
 if gate['latched']:return gate['latched']
 problem,hard=_gate_problem(now)
 since=gate['holding_since']
 if since is not None and now-since>gate_limits['max_hold']:
  problem,hard='bridge_geometry_hold_timeout',True
 if hard:
  _gate_latch(problem,now);return problem
 if problem:
  if since is None:gate['holding_since']=now
  if problem in ('future_bridge_lio','future_geometry_status'):gate['recovery_requires_local']=True
  gate['reason']=problem;gate['recovery_stamps']=[];gate['monitor_recovery_accepted']=False
  return problem
 if since is not None:
  m=gate['monitor'];stamp=float(m['coherent_geometry_stamp']);stamps=gate['recovery_stamps']
  if not stamps or stamp>stamps[-1]+1e-7:stamps.append(stamp)
  elif stamp<stamps[-1]-1e-7:
   _gate_latch('geometry_recovery_time_reversed',now);return gate['latched']
  # A monitor may have observed this same pause. Its explicitly retained
  # recovery evidence avoids imposing a second redundant .2 s recovery.
  accepted=False
  try:
   recovered=float(m.get('recovered_at') or -1.);span=float(m.get('recovery_span',0.))
   accepted=(not gate['recovery_requires_local'] and math.isfinite(recovered) and math.isfinite(span) and since-1e-9<=recovered<=now+1e-9 and
             int(m.get('recovery_count',0))>=gate_limits['recovery_count'] and
             span+1e-7>=gate_limits['recovery_span'])
  except (TypeError,ValueError,OverflowError):pass
  local=len(stamps)>=gate_limits['recovery_count'] and stamps[-1]-stamps[0]+1e-7>=gate_limits['recovery_span']
  if not (accepted or local):return 'bridge_geometry_recovering'
  gate['monitor_recovery_accepted']=accepted;gate['recovered_at']=now;gate['holding_since']=None
  gate['recovery_requires_local']=False
 gate['reason']=None
 return None

def geometry_status_callback(message):
 try:
  content=json.loads(message.data)
  if not isinstance(content,dict):raise ValueError('not_object')
 except (TypeError,ValueError):content=None
 with motion_lock:
  now=rospy.get_time();gate['monitor']=content;gate['receipt']=now
  if geometry_motion_gate and navigation_origin.ready_published:
   if content is None:_gate_latch('invalid_geometry_status_json',now)
   reason=_gate_decision(now)
   if reason:_gate_reset_output(reason)
   _gate_status(now,reason)
def clip(x,a):return max(-a,min(a,x))
def angle(x):return math.atan2(math.sin(x),math.cos(x))
def hold_imu_callback(message):
 global hold_imu_seen
 with motion_lock:
  accepted=hold_imu.update(message.header.stamp.to_nsec(),message.angular_velocity.z,message.header.frame_id)
  hold_imu_seen=hold_imu_seen or (accepted and hold_imu.updates>0)
def pose(m):
 global prev,pose_time,vel,pos,origin_applied,anchor,out,integral,zero_since,hold_yaw_rate,raw_yaw_rate
 locked=navigation_origin.try_lock()
 if navigation_origin.invalidated:return
 if not locked and not precalibration_hold:return
 if locked and not origin_applied:
  # Change internal reference exactly once. Do not interpret this constant
  # origin shift as motion, and do not carry a raw-origin hold anchor forward.
  prev=None;vel=[0.,0.,0.];anchor=None;out=[0.,0.,0.];integral=[0.,0.,0.];zero_since=None
  hold_yaw_rate=0.;raw_yaw_rate=0.
  travel_adapter.reset('navigation_origin_activated');origin_applied=True
 o=copy.deepcopy(m);p=o.pose.pose.position;q=o.pose.pose.orientation
 if locked:p.x,p.y=navigation_origin.transform_xy(p.x,p.y)
 yaw=euler_from_quaternion([q.x,q.y,q.z,q.w])[2];t=m.header.stamp.to_sec()
 pos=[p.x,p.y,yaw];o.child_frame_id='base_footprint';p.z=0.
 q.x,q.y,q.z,q.w=quaternion_from_euler(0,0,yaw)
 if prev and .001<t-prev[0]<.5:
  dt=t-prev[0];vx=(p.x-prev[1])/dt;vy=(p.y-prev[2])/dt
  v=[math.cos(yaw)*vx+math.sin(yaw)*vy,-math.sin(yaw)*vx+math.cos(yaw)*vy,angle(yaw-prev[3])/dt]
  alpha=1-math.exp(-dt/.25)
  vel=[(1-alpha)*a+alpha*b for a,b in zip(vel,v)]
  raw_yaw_rate=v[2]
  hold_alpha=1-math.exp(-dt/hold_parameters['hold_yaw_tau'])
  hold_yaw_rate=(1-hold_alpha)*hold_yaw_rate+hold_alpha*raw_yaw_rate
 o.twist.twist.linear.x,o.twist.twist.linear.y,o.twist.twist.angular.z=vel
 prev=(t,p.x,p.y,yaw);pose_time=t
 # Until calibration, preserve the original LIO hold controller internally.
 # Raw 3-D LIO stays public, but no uncalibrated navigation odom/TF is exposed.
 if not locked:return
 odom_pub.publish(o)
 tr=TransformStamped();tr.header=m.header;tr.child_frame_id='base_footprint'
 tr.transform.translation.x=p.x;tr.transform.translation.y=p.y;tr.transform.rotation=q;tf.sendTransform(tr)
 navigation_origin.published(t)
def command(m):
 global cmd,cmd_time
 if obstacle_motion_gate:return
 cmd=m;cmd_time=rospy.get_time()
def hold_velocity(anchor,position,requested,active,yaw_position_gain=.8):
 # A fresh zero yaw request must hold heading too. Explicit planner rotation
 # continuously refreshes the reference, so its eventual stop cannot snap
 # back to the heading that preceded the turn. Only LIO state is used here.
 dx=anchor[0]-position[0];dy=anchor[1]-position[1]
 c=math.cos(position[2]);s=math.sin(position[2])
 if active and abs(requested[2])>=.015:
  anchor[2]=position[2];yaw=requested[2]
 else:yaw=clip(yaw_position_gain*angle(anchor[2]-position[2]),.15)
 return [clip(.6*(c*dx+s*dy),.12),clip(.6*(-s*dx+c*dy),.12),yaw]
def _tick(e):
 global anchor,out,integral,zero_since,yaw_integral_mode,emergency_stop,hold_imu_latched
 if navigation_origin.invalidated or (navigation_origin.enabled and not navigation_origin.ready_published and not precalibration_hold):
  out=[0.,0.,0.];integral=[0.,0.,0.];anchor=None;zero_since=None
  travel_adapter.reset('awaiting_navigation_origin');pub.publish(Twist());return
 now=rospy.get_time();gate_reason=_gate_decision(now)
 if gate_reason:
  _gate_reset_output(gate_reason);_gate_status(now,gate_reason)
  travel_debug.emit(now,pose_time,out,vel,Twist(),gate_reason)
  return
 _gate_status(now,None)
 if emergency_stop or hold_imu_latched:
  travel_adapter.reset('emergency_stop')
  out=[0.,0.,0.];integral=[0.,0.,0.];anchor=None;zero_since=None
  pub.publish(Twist())
  travel_debug.emit(rospy.get_time(),pose_time,out,vel,Twist(),'emergency_stop')
  return
 obstacle_reason=_obstacle_gate_problem(now)
 if obstacle_reason:
  _gate_reset_output(obstacle_reason)
  travel_debug.emit(now,pose_time,out,vel,Twist(),obstacle_reason)
  return
 now=rospy.get_time();active=0<=now-cmd_time<.5
 if navigation_origin.enabled and not navigation_origin.ready_published:active=False
 desired=[clip(cmd.linear.x,.3),clip(cmd.linear.y,.16),clip(cmd.angular.z,.35)] if active else [0.,0.,0.]
 requested=list(desired)
 rotation_only=bool(obstacle_motion_gate and navigation_origin.ready_published and
                    obstacle_gate['status'].get('rotation_escape'))
 linear_zero=abs(desired[0])<.015 and abs(desired[1])<.015
 if linear_zero:
  if zero_since is None:zero_since=now
 else:zero_since=None
 hold_xy=not active or (zero_since is not None and now-zero_since>.2)
 if rotation_only:
  # A guard restriction also constrains the lower-level feedback controller.
  # Never restore translation from slew history, hold anchors, PI or FF bias.
  out[:2]=[0.,0.];integral[:2]=[0.,0.];anchor=None;zero_since=None
  desired[:2]=[0.,0.];hold_xy=False
 stationary_hold=hold_xy and (not active or abs(requested[2])<.015)
 yaw_control_mode='stationary' if stationary_hold else ('rotation' if hold_xy else 'travel')
 # Experimental stop tuning must not alter an intentional in-place turn.
 # A turn's integral also must not leak into the independently tuned stop.
 # Keep the legacy/default controller's transition behavior exactly intact.
 if experimental_hold_yaw and yaw_integral_mode!=yaw_control_mode:integral[2]=0.
 yaw_integral_mode=yaw_control_mode
 effective_yaw_gains=[hold_parameters['hold_yaw_kp'],hold_parameters['hold_yaw_ki']] if stationary_hold else [.2,.08]
 measured_yaw_rate=hold_yaw_rate if stationary_hold else vel[2]
 imu_status=None
 if stationary_hold and hold_yaw_source=='imu':
  imu_status=hold_imu.status(rospy.Time.now().to_nsec())
  if not imu_status['ready']:
   reason='hold_imu_'+imu_status['reason']
   if hold_imu_seen:
    hold_imu_latched=reason;emergency_stop=True
   # Keep zero_since: clearing it would temporarily return the next zero
   # command to the travel branch and bypass this stationary-only gate.
   out=[0.,0.,0.];integral=[0.,0.,0.];anchor=None
   travel_adapter.reset(reason);pub.publish(Twist())
   try:
    hold_debug_pub.publish(json.dumps(dict(stamp=now,source_stamp=pose_time,
     yaw_control_mode=yaw_control_mode,hold_yaw_source=hold_yaw_source,imu_status=imu_status,
     reason=reason,latched=hold_imu_latched is not None,policy=[0.,0.,0.],ground_truth_input=False),allow_nan=False))
   except Exception:pass
   travel_debug.emit(now,pose_time,out,vel,Twist(),reason)
   return
  measured_yaw_rate=imu_status['filtered']
 if hold_xy and pose_time>=0:
  if anchor is None:anchor=list(pos)
  desired=hold_velocity(anchor,pos,desired,active,hold_parameters['hold_position_yaw_kp'] if stationary_hold else .8)
 else:anchor=None
 out=[a+clip(b-a,lim) for a,b,lim in zip(out,desired,[.008,.008,.016])]
 corrected=[0.,0.,0.]
 if 0<=now-pose_time<.6 and not hold_xy:
  corrected=travel_adapter.update(out,vel,pose_time,now);integral=[0.,0.,0.]
 elif 0<=now-pose_time<.6:
  travel_adapter.reset('hold')
  hold_measured=[vel[0],vel[1],measured_yaw_rate]
  for i,(kp,ki,limit) in enumerate([(.45,.2,.5),(.5,.2,.3),(*effective_yaw_gains,.5)]):
   error=out[i]-hold_measured[i];integral[i]=clip(integral[i]+ki*error*.02,.2)
   corrected[i]=clip(out[i]+kp*error+integral[i],limit)
 else:
  travel_adapter.reset('bridge_watchdog')
  integral=[0.,0.,0.]
 if rotation_only:
  corrected[:2]=[0.,0.];out[:2]=[0.,0.];integral[:2]=[0.,0.];anchor=None;zero_since=None
 m=Twist();m.linear.x=2*corrected[0]/1.5;m.linear.y=2*corrected[1];m.angular.z=.25*corrected[2]/.5
 if emergency_stop:m=Twist()
 pub.publish(m)
 if hold_xy:
  try:
   hold_debug_pub.publish(json.dumps(dict(stamp=now,source_stamp=pose_time,
    anchor=anchor,position=pos,requested=requested,desired=desired,out=out,
    filtered_yaw_rate=hold_yaw_rate,raw_yaw_rate=raw_yaw_rate,travel_filtered_yaw_rate=vel[2],
    yaw_control_mode=yaw_control_mode,effective_yaw_gains=effective_yaw_gains,measured_yaw_rate=measured_yaw_rate,
    hold_yaw_source=hold_yaw_source,imu_status=imu_status,
    integral=integral,applied=corrected,policy=[m.linear.x,m.linear.y,m.angular.z],
    parameters=hold_parameters,ground_truth_input=False),allow_nan=False))
  except Exception as error:
   rospy.logwarn_throttle(5.,'hold diagnostics unavailable: %s',str(error))
 travel_debug.emit(now,pose_time,out,vel,m,'emergency_stop' if emergency_stop else travel_adapter.reason)
def tick(e):
 # Status/emergency callbacks and final policy publication share this lock:
 # an in-flight tick cannot overwrite a callback's zero with its older command.
 with motion_lock:
  _tick(e)
if geometry_motion_gate:
 rospy.Subscriber('/wf_step/geometry_monitor/status',String,geometry_status_callback,queue_size=2,tcp_nodelay=True)
if obstacle_motion_gate:
 rospy.Subscriber('/wf_step/obstacle_guard/status',String,obstacle_status_callback,queue_size=1,tcp_nodelay=True)
rospy.Subscriber('/wf_step/emergency_stop',Bool,emergency_stop_callback,queue_size=1)
rospy.Subscriber('/Odometry',Odometry,pose,queue_size=5)
if hold_yaw_source=='imu':
 rospy.Subscriber('/livox/imu',Imu,hold_imu_callback,queue_size=20,tcp_nodelay=True)
rospy.Subscriber('/cmd_vel',Twist,command,queue_size=1)
rospy.Timer(rospy.Duration(.02),tick);rospy.spin()
