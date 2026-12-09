#!/usr/bin/env python3
import time, shutil, json, subprocess, math, yaml
import numpy as np
from pathlib import Path
import rospy, rospkg
from std_msgs.msg import String
from sensor_msgs.msg import PointCloud2
rospy.init_node('save_sim_map')
rospy.wait_for_message('/corrected_map',PointCloud2,timeout=20)
pkg=Path(rospkg.RosPack().get_path('fast_lio_sam_sc_qn'))
pub=rospy.Publisher('/save_dir',String,queue_size=1)
time.sleep(1); started=time.time(); pub.publish(String(data=''))
for _ in range(120):
    files=[pkg/'result.pcd',pkg/'result.bag']
    if all(p.exists() and p.stat().st_mtime>=started and p.stat().st_size>100 for p in files):
        size=[p.stat().st_size for p in files]; time.sleep(2)
        if size==[p.stat().st_size for p in files]:break
    time.sleep(.5)
else: raise RuntimeError('Official map save did not complete')
out=Path('/mnt/e/大创/wsl/locomotion/results')/time.strftime('map-%Y%m%d-%H%M%S'); out.mkdir(parents=True)
for p in files:shutil.copy2(p,out/p.name)
# Preserve official files verbatim. Supply a separate Z-up PCD for conventional viewers.
lines=(out/'result.pcd').read_text().splitlines()
data_line=next(i for i,s in enumerate(lines) if s.startswith('DATA '))
assert lines[data_line]=='DATA ascii'
fields=next(s.split()[1:] for s in lines if s.startswith('FIELDS '))
points=np.loadtxt(lines[data_line+1:])
for axis in ['y','z']:points[:,fields.index(axis)]*=-1
with (out/'result_enu.pcd').open('w') as f:
    f.write('\n'.join(lines[:data_line+1])+'\n'); np.savetxt(f,points,fmt='%.8g')
subprocess.run(['rosrun','map_server','map_saver','-f',str(out/'navigation'),'map:=/projected_map'],check=True,timeout=30)
# OctoMap's projected grid is axis-aligned. Its zero quaternion can make the
# legacy map_saver emit NaN yaw; encode the known identity orientation explicitly.
grid_path=out/'navigation.yaml'
grid=yaml.safe_load(grid_path.read_text())
grid['origin']=[float(grid['origin'][0]),float(grid['origin'][1]),0.0]
assert all(math.isfinite(v) for v in grid['origin'])
grid['image']='navigation.pgm'
grid_path.write_text(yaml.safe_dump(grid,sort_keys=False))
subprocess.run(['rosrun','octomap_server','octomap_saver','-f',str(out/'occupancy.bt')],check=True,timeout=30)
metadata={'point_count':len(points),'xyz_min_enu':points[:,:3].min(axis=0).tolist(),'xyz_max_enu':points[:,:3].max(axis=0).tolist(),'original_pcd_frame':'map (official X/Y-/Z- convention)','enu_transform':'x=x, y=-y, z=-z; origin at initial sensor height','source':'official FAST-LIO-SAM result; not simulator geometry'}
(out/'map-summary.json').write_text(json.dumps(metadata,indent=2))
for name in ['live-summary.json','trajectory.json','survey.json','navigation-validation.json','sensor-check.json']:
    p=out.parent/name
    if p.exists():shutil.copy2(p,out/name)
(out.parent/'latest-map.txt').write_text(str(out))
print('SAVED_MAP',out,flush=True)
