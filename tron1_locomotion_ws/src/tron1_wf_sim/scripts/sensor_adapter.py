#!/usr/bin/env python3
"""Gazebo instantaneous 3D ray scan -> Livox transport. Not a MID360 scan-pattern model.
All returns have the same acquisition time. The synthetic packet begins 100 ms
earlier, so each point offset is 100 ms and FAST-LIO's end stamp is exact.
Only ray observations are used; no simulator poses enter SLAM.
"""
import math, rospy
from sensor_msgs.msg import PointCloud
from livox_ros_driver2.msg import CustomMsg, CustomPoint
rospy.init_node('sensor_adapter')
pub=rospy.Publisher('/livox/lidar',CustomMsg,queue_size=3)
def scan(msg):
    if msg.header.stamp.to_sec()<8.0: return
    out=CustomMsg(); out.header.frame_id='body'
    out.header.stamp=msg.header.stamp-rospy.Duration(.1)
    out.timebase=out.header.stamp.to_nsec()
    for i,p in enumerate(msg.points):
        r2=p.x*p.x+p.y*p.y+p.z*p.z
        # Returns clamped to Gazebo's 0.55 m minimum have noise around that
        # limit. Reject a margin too, or self-returns form a false obstacle ring.
        if not math.isfinite(r2) or not .65**2<r2<24.95**2: continue
        # gazebo_ros_block_laser uses (index + .5) for XYZ even when its range
        # interpolation is exactly at index. Recover the range and reconstruct
        # with the actual SDF beam angles; otherwise flat floors appear tilted.
        # SDF samples/resolution must match these 360 x 24 rays.
        radius=math.sqrt(r2)
        az=-3.14159265+(i%360)*(3.12413936+3.14159265)/359
        el=-.55+(i//360)*1.2/23
        x=radius*math.cos(el)*math.cos(az)
        y=radius*math.cos(el)*math.sin(az)
        z=radius*math.sin(el)
        out.points.append(CustomPoint(offset_time=100000000,x=x,y=y,z=z,reflectivity=100,tag=0x10,line=0))
    out.point_num=len(out.points)
    pub.publish(out)
rospy.Subscriber('/sim/lidar_raw',PointCloud,scan,queue_size=2)
rospy.spin()
