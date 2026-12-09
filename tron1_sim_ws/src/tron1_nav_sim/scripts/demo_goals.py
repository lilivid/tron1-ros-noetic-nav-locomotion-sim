#!/usr/bin/env python3
"""Send reproducible navigation goals and save measured results (no scripted motion)."""
import json
import math
import time
from pathlib import Path
import actionlib
import rospy
import rospkg
import tf
import yaml
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import Odometry, Path as NavPath
from sensor_msgs.msg import LaserScan

rospy.init_node('demo_goals')
base = Path(rospkg.RosPack().get_path('tron1_nav_sim'))
goals = yaml.safe_load((base / 'config/demo_goals.yaml').read_text())['goals']
output = Path(rospy.get_param('~output', str(Path.home() / 'logs/navigation-sim')))
output.mkdir(parents=True, exist_ok=True)
listener = tf.TransformListener()
client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
samples, truth, plans, speeds, counts = [], [], [], [], {'scan': 0, 'odom': 0}

def odom(msg):
    counts['odom'] += 1
    try:
        p, q = listener.lookupTransform('map', 'base_footprint', rospy.Time(0))
        samples.append([rospy.Time.now().to_sec(), p[0], p[1], tf.transformations.euler_from_quaternion(q)[2]])
    except tf.Exception:
        pass

def scan(msg): counts['scan'] += 1
def actual(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    truth.append([msg.header.stamp.to_sec(), p.x, p.y, tf.transformations.euler_from_quaternion([q.x,q.y,q.z,q.w])[2]])
def command(msg): speeds.append([msg.linear.x, msg.angular.z])
def plan(msg):
    if msg.poses:
        plans.append([[p.pose.position.x,p.pose.position.y] for p in msg.poses])

rospy.Subscriber('odom', Odometry, odom)
rospy.Subscriber('scan', LaserScan, scan)
rospy.Subscriber('base_pose_ground_truth', Odometry, actual)
rospy.Subscriber('cmd_vel', Twist, command)
rospy.Subscriber('move_base/GlobalPlanner/plan', NavPath, plan)
rospy.wait_for_message('scan', LaserScan, timeout=30)
if not client.wait_for_server(rospy.Duration(30)):
    raise RuntimeError('move_base action server not ready')
listener.waitForTransform('map', 'base_footprint', rospy.Time(0), rospy.Duration(30))
rospy.sleep(2)
results = []
for index, pose in enumerate(goals):
    goal = MoveBaseGoal()
    goal.target_pose.header.frame_id = 'map'
    goal.target_pose.header.stamp = rospy.Time.now()
    goal.target_pose.pose.position.x = pose['x']
    goal.target_pose.pose.position.y = pose['y']
    q = tf.transformations.quaternion_from_euler(0, 0, pose['yaw'])
    goal.target_pose.pose.orientation.x, goal.target_pose.pose.orientation.y, goal.target_pose.pose.orientation.z, goal.target_pose.pose.orientation.w = q
    start = time.monotonic()
    rospy.loginfo('DEMO goal %d: %s', index + 1, pose)
    client.send_goal(goal)
    while not rospy.is_shutdown() and time.monotonic()-start < 180 and client.get_state() in (GoalStatus.PENDING, GoalStatus.ACTIVE):
        time.sleep(.1)
    completed = client.get_state() == GoalStatus.SUCCEEDED
    state = client.get_state()
    if not completed:
        client.cancel_goal()
    p, _ = listener.lookupTransform('map', 'base_footprint', rospy.Time(0))
    error = math.hypot(p[0] - pose['x'], p[1] - pose['y'])
    true_error = math.hypot(truth[-1][1]-pose['x'], truth[-1][2]-pose['y']) if truth else None
    result = dict(goal=pose, state=state, action_text=client.get_goal_status_text(), true_position_error_m=true_error,
                  position_error_m=error, wall_seconds=time.monotonic() - start)
    results.append(result)
    rospy.loginfo('DEMO result: %s', result)
    if state != GoalStatus.SUCCEEDED:
        break
    rospy.sleep(1)

report = dict(results=results, topic_counts=counts, samples=samples, ground_truth=truth,
              global_plans=plans, max_command_v=max([abs(v[0]) for v in speeds] or [0]),
              passed=len(results)==len(goals) and counts['scan']>0 and counts['odom']>0 and bool(plans) and all(r['state']==3 and r['position_error_m']<0.3 and r['true_position_error_m'] is not None and r['true_position_error_m']<0.3 for r in results),
              scope='Stage planar navigation; AMCL; official GlobalPlanner + TEB; no balance or FAST-LIO simulation')
(output/'result.json').write_text(json.dumps(report, indent=2))
rospy.loginfo('DEMO %s: %s', 'PASS' if report['passed'] else 'FAIL', output/'result.json')
if not report['passed']:
    raise SystemExit(1)
