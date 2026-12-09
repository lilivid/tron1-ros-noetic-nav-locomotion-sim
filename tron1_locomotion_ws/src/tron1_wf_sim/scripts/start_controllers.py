#!/usr/bin/env python3
"""Load policy with physics paused, then start at first physical step."""
import rospy,threading,time
from controller_manager_msgs.srv import LoadController,SwitchController,SwitchControllerRequest
from std_srvs.srv import Empty
rospy.init_node('wf_start_controllers')
rospy.wait_for_service('/controller_manager/load_controller',timeout=90)
load=rospy.ServiceProxy('/controller_manager/load_controller',LoadController)
names=['joint_state_controller','/controllers/wheelfoot_controller']
for name in names:
 if not load(name).ok:raise RuntimeError('Cannot load '+name)
request=SwitchControllerRequest(start_controllers=names,strictness=2,start_asap=True)
done=[]
def start():done.append(rospy.ServiceProxy('/controller_manager/switch_controller',SwitchController)(request).ok)
t=threading.Thread(target=start);t.start();time.sleep(.1)
rospy.wait_for_service('/gazebo/unpause_physics',timeout=10)
rospy.ServiceProxy('/gazebo/unpause_physics',Empty)();t.join(15)
if not done or not done[0]:raise RuntimeError('Controller start failed')
rospy.loginfo('Official WF policy started from paused physics, no uncontrolled fall during loading')
