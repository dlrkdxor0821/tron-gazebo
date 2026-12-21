#!/usr/bin/env python3
"""End-to-end check against a running sim: stand -> sit -> stand (x N) -> walk.

Saves camera shots and a summary to results/. Exit code 1 on any failure.
"""
import json
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

OUT = Path(__file__).resolve().parent / 'results'
CYCLES = int(sys.argv[1]) if len(sys.argv) > 1 else 3

rclpy.init()
node = rclpy.create_node('verify', parameter_overrides=[Parameter('use_sim_time', value=True)])
log, frame = [], [None]
node.create_subscription(String, '/tron2/posture', lambda m: log.append(json.loads(m.data)), 50)
cmd = node.create_publisher(Twist, '/cmd_vel', 1)


def sim_now():
    return node.get_clock().now().nanoseconds * 1e-9


def run(seconds, vx=None):
    """spin for `seconds` of SIM time; returns the posture samples."""
    start, i0, wall = None, len(log), time.time()
    while start is None or sim_now() - start < seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
        if start is None and sim_now() > 0:
            start = sim_now()
        if vx is not None:
            t = Twist()
            t.linear.x = vx
            cmd.publish(t)
        assert time.time() - wall < 30 + seconds * 10, 'sim not running'
    return log[i0:]


def shot(name):
    sub = node.create_subscription(Image, '/tron2/camera', lambda m: frame.__setitem__(0, m), 1)
    frame[0] = None
    while frame[0] is None:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(sub)
    m = frame[0]
    rgb = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    (OUT / f'{name}.ppm').write_bytes(f'P6 {m.width} {m.height} 255\n'.encode() + rgb.tobytes())


def call(name):
    client = node.create_client(Trigger, f'/tron2/{name}')
    assert client.wait_for_service(timeout_sec=10)
    f = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, f, timeout_sec=10)
    return f.result().success


results = []


def check(name, samples, posture):
    last = samples[-50:]                       # final 1 s
    ok = (len(last) > 10 and all(s['posture'] == posture for s in last)
          and not any(s['posture'] in ('FALLEN', 'UNSTABLE') for s in samples))
    row = dict(step=name, ok=ok, posture=last[-1]['posture'],
               height=last[-1]['height_m'], max_tilt=max(s['tilt_deg'] for s in samples),
               xy=last[-1]['xy'])
    results.append(row)
    print(row, flush=True)
    shot(name)


wall = time.time()
while not (log and log[-1]['mode'] == 'STAND'):
    rclpy.spin_once(node, timeout_sec=0.1)
    assert time.time() - wall < 60, 'controller never reached STAND'
check('0_stand', run(5), 'STANDING')
for i in range(1, CYCLES + 1):
    assert call('sit')
    check(f'{i}_sit', run(10), 'KNEELING')
    assert call('stand')
    check(f'{i}_rise', run(7), 'STANDING')
x0 = log[-1]['xy'][0]
walk = run(5, vx=0.3)
print('walked x:', round(walk[-1]['xy'][0] - x0, 3), 'm in 5 s at cmd 0.3')
check('walk_stop', walk + run(4, vx=0.0), 'STANDING')
assert call('sit') and True
check('final_sit', run(30), 'KNEELING')            # long hold
assert call('stand')
check('final_stand', run(7), 'STANDING')
(OUT / 'summary.json').write_text(json.dumps(results, indent=1))
failed = [r['step'] for r in results if not r['ok']]
print('FAILED:' if failed else 'ALL PASS', failed or len(results))
sys.exit(bool(failed))
