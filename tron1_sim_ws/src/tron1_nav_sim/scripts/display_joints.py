#!/usr/bin/env python3
"""Fixed leg posture and wheel animation for display only, not a balance controller."""
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState

rospy.init_node('display_joints')
publisher = rospy.Publisher('joint_states', JointState, queue_size=2)
angles = [0.0, 0.0]
previous = None

def update(msg):
    global previous
    now = msg.header.stamp
    dt = max(0.0, min(0.2, (now - previous).to_sec())) if previous else 0.0
    previous = now
    v, w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
    # Approximate display animation only. Stage handles the actual planar motion.
    angles[0] += (v - w * 0.15) * dt / 0.08
    angles[1] += (v + w * 0.15) * dt / 0.08
    out = JointState()
    out.header.stamp = now
    out.name = ['abad_L_Joint', 'hip_L_Joint', 'knee_L_Joint', 'wheel_L_Joint',
                'abad_R_Joint', 'hip_R_Joint', 'knee_R_Joint', 'wheel_R_Joint']
    out.position = [0., 0., 0., angles[0], 0., 0., 0., angles[1]]
    publisher.publish(out)

rospy.Subscriber('odom', Odometry, update, queue_size=2)
rospy.spin()
