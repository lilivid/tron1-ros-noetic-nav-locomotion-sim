#!/usr/bin/env python3
"""Supply navigation twist from LIO pose differences; no ground truth input."""
import math, copy, rospy
from nav_msgs.msg import Odometry
from tf.transformations import euler_from_quaternion
rospy.init_node('lio_bridge')
pub=rospy.Publisher('/odom',Odometry,queue_size=5)
previous=None
def callback(msg):
    global previous
    out=copy.deepcopy(msg); out.child_frame_id='base_footprint'
    q=msg.pose.pose.orientation; yaw=euler_from_quaternion([q.x,q.y,q.z,q.w])[2]
    p=msg.pose.pose.position; t=msg.header.stamp.to_sec()
    if previous:
        dt=t-previous[0]
        if .001<dt<.5:
            vx=(p.x-previous[1])/dt; vy=(p.y-previous[2])/dt
            out.twist.twist.linear.x=math.cos(yaw)*vx+math.sin(yaw)*vy
            out.twist.twist.linear.y=-math.sin(yaw)*vx+math.cos(yaw)*vy
            out.twist.twist.angular.z=math.atan2(math.sin(yaw-previous[3]),math.cos(yaw-previous[3]))/dt
    previous=(t,p.x,p.y,yaw)
    out.pose.pose.position.z-=.85
    pub.publish(out)
rospy.Subscriber('/Odometry',Odometry,callback,queue_size=5)
rospy.spin()
