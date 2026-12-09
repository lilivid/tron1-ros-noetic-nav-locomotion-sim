#!/usr/bin/env python3
"""LIO-only PF velocity tracking and planar navigation frame. No Gazebo inputs."""
import math,copy,rospy,tf2_ros
from geometry_msgs.msg import Twist,TransformStamped
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion,quaternion_from_euler
rospy.init_node('pf_nav_bridge')
tf=tf2_ros.TransformBroadcaster();odom_pub=rospy.Publisher('/odom',Odometry,queue_size=5)
pub=rospy.Publisher('/policy/cmd_vel',Twist,queue_size=1)
prev=None;pose_time=-1;vel=[0.,0.,0.];pos=[0.,0.,0.];cmd=Twist();cmd_time=-1
out=[0.,0.,0.];integral=[0.,0.,0.];anchor=None;zero_since=None
def clip(x,a):return max(-a,min(a,x))
def angle(x):return math.atan2(math.sin(x),math.cos(x))
def pose(m):
 global prev,pose_time,vel,pos
 o=copy.deepcopy(m);p=o.pose.pose.position;q=o.pose.pose.orientation
 yaw=euler_from_quaternion([q.x,q.y,q.z,q.w])[2];t=m.header.stamp.to_sec()
 pos=[p.x,p.y,yaw];o.child_frame_id='base_footprint';p.z=0.
 q.x,q.y,q.z,q.w=quaternion_from_euler(0,0,yaw)
 if prev and .001<t-prev[0]<.5:
  dt=t-prev[0];vx=(p.x-prev[1])/dt;vy=(p.y-prev[2])/dt
  v=[math.cos(yaw)*vx+math.sin(yaw)*vy,-math.sin(yaw)*vx+math.cos(yaw)*vy,angle(yaw-prev[3])/dt]
  alpha=1-math.exp(-dt/.25)
  vel=[(1-alpha)*a+alpha*b for a,b in zip(vel,v)]
 o.twist.twist.linear.x,o.twist.twist.linear.y,o.twist.twist.angular.z=vel
 prev=(t,p.x,p.y,yaw);pose_time=t;odom_pub.publish(o)
 tr=TransformStamped();tr.header=m.header;tr.child_frame_id='base_footprint'
 tr.transform.translation.x=p.x;tr.transform.translation.y=p.y;tr.transform.rotation=q;tf.sendTransform(tr)
def command(m):
 global cmd,cmd_time
 cmd=m;cmd_time=rospy.get_time()
def tick(e):
 global anchor,out,integral,zero_since
 now=rospy.get_time();active=0<=now-cmd_time<.5
 desired=[clip(cmd.linear.x,.3),clip(cmd.linear.y,.16),clip(cmd.angular.z,.35)] if active else [0.,0.,0.]
 linear_zero=abs(desired[0])<.015 and abs(desired[1])<.015
 if linear_zero:
  if zero_since is None:zero_since=now
 else:zero_since=None
 hold_xy=not active or (zero_since is not None and now-zero_since>.2)
 if hold_xy and pose_time>=0:
  if anchor is None:anchor=list(pos)
  dx=anchor[0]-pos[0];dy=anchor[1]-pos[1];c=math.cos(pos[2]);s=math.sin(pos[2])
  desired=[clip(.6*(c*dx+s*dy),.12),clip(.6*(-s*dx+c*dy),.12),desired[2] if active else clip(.8*angle(anchor[2]-pos[2]),.15)]
 else:anchor=None
 out=[a+clip(b-a,lim) for a,b,lim in zip(out,desired,[.008,.008,.016])]
 corrected=[0.,0.,0.]
 if 0<=now-pose_time<.6 and not hold_xy:
  corrected=list(out);integral=[0.,0.,0.]
 elif 0<=now-pose_time<.6:
  for i,(kp,ki,limit) in enumerate([(.45,.2,.5),(.5,.2,.3),(.2,.08,.5)]):
   error=out[i]-vel[i];integral[i]=clip(integral[i]+ki*error*.02,.2)
   corrected[i]=clip(out[i]+kp*error+integral[i],limit)
 else:integral=[0.,0.,0.]
 m=Twist();m.linear.x=2*corrected[0]/1.5;m.linear.y=2*corrected[1];m.angular.z=.25*corrected[2]/.5;pub.publish(m)
rospy.Subscriber('/Odometry',Odometry,pose,queue_size=5)
rospy.Subscriber('/cmd_vel',Twist,command,queue_size=1)
rospy.Timer(rospy.Duration(.02),tick);rospy.spin()
