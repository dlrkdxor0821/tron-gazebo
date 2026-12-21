#!/usr/bin/env python3
"""LimX upper-layer WebSocket JSON API (the part a wheel-foot TRON2 needs), served for the sim.

Message shapes follow LimX's public clients (tron2-navigation-ros2 bridge,
tron2_visual_grasp driver). This is an emulation, not robot firmware: the values of
notify_robot_info "status" and most "fail_*" strings are made up here.
"""
import asyncio
import json
import math
import threading
import time

import rclpy
import websockets
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


class Api(Node):
    def __init__(self):
        super().__init__('tron2_ws_api')
        self.host = self.declare_parameter('host', '127.0.0.1').value
        self.port = self.declare_parameter('port', 5000).value
        self.accid = self.declare_parameter('accid', 'WF_TRON2A_SIM').value
        self.mode = None                  # HANG, STAND, SITTING, SIT, RISING, FALLEN
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 1)
        self.create_subscription(String, '/tron2/posture',
                                 lambda m: setattr(self, 'mode', json.loads(m.data)['mode']), 1)
        self.services_ = {'kneel': self.create_client(Trigger, '/tron2/sit'),
                          'stand': self.create_client(Trigger, '/tron2/stand')}

    def message(self, title, data, guid=''):
        return json.dumps({'accid': self.accid, 'title': title, 'guid': guid,
                           'timestamp': int(time.time() * 1000), 'data': data})

    def refused(self):
        return {'result': 'fail_state_not_allowed', 'current_state': self.mode}

    def drive(self, data, yaw_key):
        try:
            v = [float(data.get(k, 0.0)) for k in ('x', 'y', yaw_key)]
        except (TypeError, ValueError):
            return {'result': 'fail_invalid_data'}
        if not all(map(math.isfinite, v)):
            return {'result': 'fail_invalid_data'}
        if self.mode != 'STAND':
            return self.refused()
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = v
        self.cmd_pub.publish(t)
        return {'result': 'success'}

    async def posture(self, action):
        client = self.services_.get(action)
        if client is None:
            return {'result': 'fail_invalid_data'}
        if not client.service_is_ready():
            return {'result': 'fail_not_ready'}
        future = client.call_async(Trigger.Request())
        for _ in range(500):              # 5 s
            if future.done():
                return {'result': 'success'} if future.result().success else self.refused()
            await asyncio.sleep(0.01)
        return {'result': 'fail_timeout'}

    async def reply_to(self, request):
        """-> reply JSON, or None where the robot stays silent."""
        title, guid = request.get('title'), request.get('guid', '')
        data = request.get('data') if isinstance(request.get('data'), dict) else {}
        if request.get('accid') not in (None, self.accid):
            return self.message('notify_invalid_request', {'result': 'fail_accid'}, guid)
        if title in ('request_walk_mode', 'request_set_walk_mode'):
            result = {'result': 'success'} if self.mode == 'STAND' else self.refused()
        elif title == 'request_twist':            # acknowledged only when rejected
            result = self.drive(data, 'z')
            if result['result'] == 'success':
                return None
        elif title == 'request_set_walk_vel_sync':
            result = self.drive(data, 'yaw')
        elif title == 'request_wf_stand_kneel':
            result = await self.posture(data.get('action'))
        else:
            return self.message('notify_invalid_request', {'result': 'fail_unsupported'}, guid)
        return self.message(title.replace('request_', 'response_', 1), result, guid)


async def serve(node):
    clients = set()

    async def connection(ws):
        clients.add(ws)
        try:
            await ws.send(node.message('notify_robot_info',
                                       {'accid': node.accid, 'status': node.mode}))
            async for text in ws:
                try:
                    request = json.loads(text)
                    assert isinstance(request, dict)
                except (ValueError, AssertionError):
                    await ws.send(node.message('notify_invalid_request', {'result': 'fail_json'}))
                    continue
                reply = await node.reply_to(request)
                if reply:
                    await ws.send(reply)
        except websockets.ConnectionClosed:
            pass
        finally:
            clients.discard(ws)

    async with websockets.serve(connection, node.host, node.port):
        node.get_logger().info(f'ws://{node.host}:{node.port} accid={node.accid}')
        while rclpy.ok():
            websockets.broadcast(clients, node.message(
                'notify_robot_info', {'accid': node.accid, 'status': node.mode}))
            await asyncio.sleep(1.0)


def main():
    rclpy.init()
    node = Api()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    try:
        asyncio.run(serve(node))
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
