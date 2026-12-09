#!/usr/bin/env python3
"""Known-course waypoint patrol. Localization is LIO, not Gazebo truth."""
import rospy,actionlib,time,json,math,os
from pathlib import Path
from move_base_msgs.msg import MoveBaseAction,MoveBaseGoal
from nav_msgs.msg import Odometry
from gazebo_msgs.msg import LinkStates
from geometry_msgs.msg import Twist
from tf.transformations import euler_from_quaternion,quaternion_from_euler
from terrain import route_world,metadata
from terrain_audit import TerrainAudit
rospy.init_node('pf_terrain_patrol')
root=Path('/mnt/e/大创/wsl/pointfoot/results');root.mkdir(exist_ok=True)
lio=None;truth=None;feet={};samples=[];cmd=[0.,0.,0.];audit=TerrainAudit();last_sample=-1
def loc(m):
 global lio
 p=m.pose.pose.position;q=m.pose.pose.orientation
 lio=[m.header.stamp.to_sec(),p.x,p.y,p.z,*euler_from_quaternion([q.x,q.y,q.z,q.w])]
def gt(m):
 global truth,last_sample
 p=m.pose.pose.position;q=m.pose.pose.orientation
 truth=[m.header.stamp.to_sec(),p.x,p.y,p.z,*euler_from_quaternion([q.x,q.y,q.z,q.w])]
 if truth[0]-last_sample>=.049 and lio:
  last_sample=truth[0];audit.update(truth[1:4],feet,truth[4:7],truth[0])
  samples.append({'time':truth[0],'truth':truth[1:],'lio_stamp':lio[0],'lio':lio[1:],'feet':dict(feet),'cmd':list(cmd)})
def links(m):
 global feet
 result={}
 for side in ['L','R']:
  name='tron1_pf::foot_'+side+'_Link'
  if name in m.name:
   p=m.pose[m.name.index(name)].position
   # The collision is a sphere: its bottom lies one radius below its centre.
   result[side]=[p.x,p.y,p.z-.032]
 feet=result
def command(m):
 global cmd
 cmd=[m.linear.x,m.linear.y,m.angular.z]
rospy.Subscriber('/Odometry',Odometry,loc,queue_size=2)
# These two streams feed acceptance recording only, never the waypoint values.
rospy.Subscriber('/ground_truth/odom',Odometry,gt,queue_size=2)
rospy.Subscriber('/gazebo/link_states',LinkStates,links,queue_size=1)
rospy.Subscriber('/cmd_vel',Twist,command,queue_size=1)
deadline=time.monotonic()+100
while (lio is None or truth is None or rospy.get_time()<8) and time.monotonic()<deadline:time.sleep(.1)
if lio is None or truth is None:raise RuntimeError('No LIO/physical evaluation data')
client=actionlib.SimpleActionClient('/move_base',MoveBaseAction)
if not client.wait_for_server(rospy.Duration(30)):raise RuntimeError('move_base unavailable')
goals=[];lap_audits=[];failure=None;start=rospy.get_time()
laps=int(os.environ.get('PF_LAPS','1'))
for lap in range(laps):
 if lap>0:audit=TerrainAudit()
 for waypoint in route_world():
  x,y,yaw=waypoint['x'],waypoint['y'],waypoint['yaw']
  g=MoveBaseGoal();g.target_pose.header.frame_id='camera_init';g.target_pose.header.stamp=rospy.Time.now()
  g.target_pose.pose.position.x=x;g.target_pose.pose.position.y=y
  q=quaternion_from_euler(0,0,yaw);g.target_pose.pose.orientation.x,g.target_pose.pose.orientation.y,g.target_pose.pose.orientation.z,g.target_pose.pose.orientation.w=q
  client.send_goal(g);t0=rospy.get_time();w0=time.monotonic();last=0
  while client.get_state() in [0,1,6,7] and rospy.get_time()-t0<120 and time.monotonic()-w0<330:
   if audit.minimum_clearance<.4 or audit.maximum_tilt>.8:failure='physical_fall';break
   if time.monotonic()-last>3:
    (root/'progress.json').write_text(json.dumps({'lap':lap+1,'goal':waypoint,'state':client.get_state(),'lio':lio,'truth':truth,'cmd':cmd,'goal_seconds':rospy.get_time()-t0},indent=2));last=time.monotonic()
   time.sleep(.1)
  state=client.get_state();result={'lap':lap+1,**waypoint,'state':state,'duration':rospy.get_time()-t0,'lio_error':math.hypot(lio[1]-x,lio[2]-y),'true_position':truth[1:4]}
  goals.append(result);print(result,flush=True)
  if failure or state!=3:failure=failure or 'navigation_goal_not_reached';client.cancel_all_goals();break
  time.sleep(.2)
 lap_report=audit.report();lap_audits.append({'lap':lap+1,**lap_report})
 if failure is None and not lap_report['passed']:failure='terrain_crossing_not_verified'
 if failure:break
physics_report=audit.report()
physics_report['laps']=lap_audits
physics_report['passed']=len(lap_audits)==laps and all(a['passed'] for a in lap_audits)
physics_report['distance_xy']=sum(a['distance_xy'] for a in lap_audits)
report={'failure':failure,'goals':goals,'requested_laps':laps,'duration_sim':rospy.get_time()-start,'terrain':metadata(),'physics_audit':physics_report,'trajectory':samples,
 'goal_frame':'camera_init','waypoints':'known-course coordinates referenced to configured initial spawn; no truth alignment used to send goals'}
(root/'patrol-validation.json').write_text(json.dumps(report,indent=2))
(root/'progress.json').write_text(json.dumps({'completed':True,'passed':failure is None and physics_report['passed'],
 'failure':failure,'goals_completed':len(goals),'requested_laps':laps,
 'duration_sim':report['duration_sim'],'report':'patrol-validation.json'},indent=2))
print({k:v for k,v in report.items() if k not in ['trajectory','terrain']},flush=True)
if failure:raise SystemExit(2)
