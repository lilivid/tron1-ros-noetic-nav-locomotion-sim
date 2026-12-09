#!/usr/bin/env python3
"""Navigation frame and velocity-command adapter. No simulator truth inputs."""
import rospy,math,copy,time
import tf2_ros
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist,TransformStamped
from tf.transformations import euler_from_quaternion,quaternion_from_euler
rospy.init_node('wf_nav_bridge')
odom_pub=rospy.Publisher('/odom',Odometry,queue_size=5)
motor_pub=rospy.Publisher('/policy/cmd_vel',Twist,queue_size=1)
tf=tf2_ros.TransformBroadcaster();prev=None;command=Twist();cmd_time=-1.;out=Twist()
filtered_v=0.;pose_time=-1.;speed_integral=0.
def pose(m):
 global prev,filtered_v,pose_time
 o=copy.deepcopy(m);p=o.pose.pose.position;q=o.pose.pose.orientation
 yaw=euler_from_quaternion([q.x,q.y,q.z,q.w])[2];t=m.header.stamp.to_sec()
 o.child_frame_id='base_footprint';p.z=0
 quat=quaternion_from_euler(0,0,yaw);q.x,q.y,q.z,q.w=quat
 if prev and .001<t-prev[0]<.5:
  dt=t-prev[0];vx=(p.x-prev[1])/dt;vy=(p.y-prev[2])/dt
  o.twist.twist.linear.x=(math.cos(yaw)*vx+math.sin(yaw)*vy)
  o.twist.twist.linear.y=(-math.sin(yaw)*vx+math.cos(yaw)*vy)
  o.twist.twist.angular.z=math.atan2(math.sin(yaw-prev[3]),math.cos(yaw-prev[3]))/dt
  filtered_v=.8*filtered_v+.2*o.twist.twist.linear.x
 pose_time=rospy.get_time()
 prev=(t,p.x,p.y,yaw);odom_pub.publish(o)
 tr=TransformStamped();tr.header=m.header;tr.child_frame_id='base_footprint'
 tr.transform.translation.x=p.x;tr.transform.translation.y=p.y;tr.transform.rotation=q;tf.sendTransform(tr)
def cmd(m):
 global command,cmd_time
 command=m;cmd_time=rospy.get_time()
def tick(e):
 global out,speed_integral
 t=rospy.get_time();active=cmd_time>=0 and t-cmd_time<.5
 vx=max(-.15,min(.35,command.linear.x)) if active else 0.
 wz=max(-.4,min(.4,command.angular.z)) if active else 0.
 # The official user command scales remain 1.5 m/s and 0.5 rad/s per unit.
 # Slew limit in SI units before conversion to that normalized input.
 out.linear.x+=max(-.012,min(.012,vx-out.linear.x));out.angular.z+=max(-.025,min(.025,wz-out.angular.z))
 # Close the navigation speed loop using LIO feedback. Gazebo/real-policy domain
 # mismatch otherwise leaves a low-speed reverse dead zone after forward travel.
 corrected=out.linear.x
 if pose_time>=0 and t-pose_time<.5:
  error=out.linear.x-filtered_v
  speed_integral=max(-.25,min(.25,speed_integral+.25*error*.02))
  corrected=max(-.5,min(.5,out.linear.x+.5*error+speed_integral))
 else:
  speed_integral=0.;corrected=0.
 m=Twist();m.linear.x=corrected/1.5;m.angular.z=out.angular.z/.5;motor_pub.publish(m)
rospy.Subscriber('/Odometry',Odometry,pose,queue_size=5)
rospy.Subscriber('/cmd_vel',Twist,cmd,queue_size=1)
rospy.Timer(rospy.Duration(.02),tick)
rospy.spin()
