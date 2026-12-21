#!/usr/bin/env python3
"""Send Nav2 goals in the obstacle world and report. Sim must run: ./run.sh nav"""
import json
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

GOALS = [(5.0, 0.0), (0.0, 0.0)]
# centre x, y, size x, y of box_1..3 in worlds/obstacles.sdf
BOXES = [(2.0, 0.0, 0.6, 0.6), (3.8, 1.6, 0.6, 1.0), (3.8, -1.7, 1.0, 0.6)]

rclpy.init()
node = rclpy.create_node('nav_test')
odom, scans, posture = [], [], []
node.create_subscription(Odometry, '/tron2/odom', lambda m: odom.append(
    (m.pose.pose.position.x, m.pose.pose.position.y)), 10)
node.create_subscription(LaserScan, '/tron2/scan', lambda m: scans.append(min(m.ranges)), 10)
node.create_subscription(String, '/tron2/posture', lambda m: posture.append(json.loads(m.data)), 10)
client = ActionClient(node, NavigateToPose, 'navigate_to_pose')


def wait(future, seconds):
    rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
    assert future.done(), 'timeout'
    return future.result()


def clearance(x, y):
    return min(math.hypot(max(abs(x - cx) - sx / 2, 0), max(abs(y - cy) - sy / 2, 0))
               for cx, cy, sx, sy in BOXES)


assert client.wait_for_server(timeout_sec=90), 'no Nav2'
ok = True
for gx, gy in GOALS:
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x, goal.pose.pose.position.y = gx, gy
    goal.pose.pose.orientation.w = 1.0
    end = time.time() + 90
    while True:                              # rejected until Nav2 is active
        handle = wait(client.send_goal_async(goal), 20)
        if handle.accepted:
            break
        assert time.time() < end, 'goal rejected'
        time.sleep(2)
    n, start = len(odom), time.time()
    status = wait(handle.get_result_async(), 180).status
    path = odom[n:]
    error = math.dist(path[-1], (gx, gy))
    gap = min(clearance(*p) for p in path)
    good = status == GoalStatus.STATUS_SUCCEEDED and error < 0.5 and gap > 0.2
    ok &= good
    print(f'goal ({gx}, {gy}): ok={good} status={status} error={error:.2f} m '
          f'closest box={gap:.2f} m time={time.time() - start:.0f} s', flush=True)
print('falls:', sum(p['posture'] in ('FALLEN', 'UNSTABLE') for p in posture),
      ' nearest lidar return:', round(min(scans), 2))
sys.exit(0 if ok else 1)
