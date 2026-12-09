#!/usr/bin/env python3
"""Independent evaluator. Ground truth is subscribed only here for scoring."""
import json, math, threading
from collections import deque
from pathlib import Path
import rospy
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import Imu, PointCloud2
from livox_ros_driver2.msg import CustomMsg
from visualization_msgs.msg import Marker
rospy.init_node('slam_audit')
truth=deque(maxlen=500); samples=[]; counts={}; latest={}; lock=threading.Lock()
out=Path('/mnt/e/大创/wsl/slam3d/results'); out.mkdir(exist_ok=True)
def count(name,msg):
    counts[name]=counts.get(name,0)+1
    if name=='map': latest['map_points']=msg.width*msg.height
    if name=='grid': latest['grid_cells']=len(msg.data); latest['free_cells']=sum(v==0 for v in msg.data); latest['occupied_cells']=sum(v>50 for v in msg.data)
    if name=='loops': latest['loop_marker_points']=len(msg.points)
def gt(msg):
    p=msg.pose.pose.position
    truth.append((msg.header.stamp.to_sec(),p.x,p.y))
def odom(msg):
    count('lio',msg)
    if not truth:return
    t=msg.header.stamp.to_sec(); g=min(list(truth),key=lambda a:abs(a[0]-t))
    if abs(g[0]-t)>.08:return
    p=msg.pose.pose.position
    with lock:samples.append([t,p.x,p.y,p.z,g[1],g[2],math.hypot(p.x-g[1],p.y-g[2])])
rospy.Subscriber('/ground_truth/odom',Odometry,gt,queue_size=100)
rospy.Subscriber('/Odometry',Odometry,odom,queue_size=30)
for name,topic,typ in [('lidar','/livox/lidar',CustomMsg),('imu','/livox/imu',Imu),('map','/corrected_map',PointCloud2),('grid','/projected_map',OccupancyGrid),('loops','/loop_detection',Marker)]:
    rospy.Subscriber(topic,typ,lambda msg,n=name:count(n,msg),queue_size=2)
def save(_=None):
    with lock: rows=list(samples)
    result={'counts':dict(counts),**latest,'matched_samples':len(rows)}
    if rows:
        result.update(xy_rmse_m=math.sqrt(sum(r[6]**2 for r in rows)/len(rows)),xy_max_error_m=max(r[6] for r in rows),last_xy_error_m=rows[-1][6],z_max_abs_m=max(abs(r[3]) for r in rows),sim_seconds=rows[-1][0],truth_path_m=sum(math.hypot(b[4]-a[4],b[5]-a[5]) for a,b in zip(rows,rows[1:])))
    (out/'live-summary.json').write_text(json.dumps(result,indent=2))
    (out/'trajectory.json').write_text(json.dumps(rows))
rospy.Timer(rospy.Duration(5),save); rospy.on_shutdown(save); rospy.spin()
