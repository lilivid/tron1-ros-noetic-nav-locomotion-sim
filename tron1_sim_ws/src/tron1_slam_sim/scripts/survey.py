#!/usr/bin/env python3
"""Known-clear survey route, closed-loop LIO control; not autonomous exploration."""
import math, json, time
from pathlib import Path
import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from tf.transformations import euler_from_quaternion
rospy.init_node('survey')
pub=rospy.Publisher('/cmd_vel',Twist,queue_size=1)
state=None
def cb(msg):
    global state
    p=msg.pose.pose.position; q=msg.pose.pose.orientation
    state=(p.x,p.y,euler_from_quaternion([q.x,q.y,q.z,q.w])[2],msg.header.stamp.to_sec())
rospy.Subscriber('/Odometry',Odometry,cb,queue_size=1)
rospy.on_shutdown(lambda:pub.publish(Twist()))
deadline=time.monotonic()+90
while not rospy.is_shutdown() and (state is None or rospy.get_time()<8):
    if time.monotonic()>deadline: raise RuntimeError('SLAM initialization timed out')
    time.sleep(.2)
goals=[(6,0),(6,5),(-6,5),(-6,-4),(0,-4),(0,0)]
rate=rospy.Rate(20); reached=[]; v=0.; w=0.
for gx,gy in goals:
    start=rospy.get_time()
    while not rospy.is_shutdown():
        x,y,yaw,t=state
        distance=math.hypot(gx-x,gy-y)
        if distance<.18: break
        if rospy.get_time()-start>120: raise RuntimeError('Survey segment timeout')
        err=math.atan2(math.sin(math.atan2(gy-y,gx-x)-yaw),math.cos(math.atan2(gy-y,gx-x)-yaw))
        target_v=min(.5,.7*distance)*max(0.,math.cos(err)) if abs(err)<.65 else 0.
        target_w=max(-.5,min(.5,1.3*err))
        if rospy.get_time()-t>.5: target_v=target_w=0.
        v+=max(-.02,min(.02,target_v-v)); w+=max(-.025,min(.025,target_w-w))
        cmd=Twist(); cmd.linear.x=v; cmd.angular.z=w; pub.publish(cmd); rate.sleep()
    pub.publish(Twist()); v=w=0.; reached.append([gx,gy])
    rospy.loginfo('SURVEY_WAYPOINT %s',reached[-1]); rospy.sleep(1)
pub.publish(Twist())
Path('/mnt/e/大创/wsl/slam3d/results').mkdir(exist_ok=True)
Path('/mnt/e/大创/wsl/slam3d/results/survey.json').write_text(json.dumps({'completed':len(reached)==len(goals),'waypoints':reached,'final_lio_pose':state},indent=2))
rospy.loginfo('SURVEY_COMPLETE: ready for Save-3D-Map or RViz navigation goals')
