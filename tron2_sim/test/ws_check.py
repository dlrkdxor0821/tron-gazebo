#!/usr/bin/env python3
"""Drive a running sim through the WebSocket API only. python3 test/ws_check.py [ws://ip:port]"""
import asyncio
import json
import sys
import time
import uuid

import websockets


async def main(url):
    info, replies = {}, {}
    end = time.time() + 60
    while True:                              # the sim may still be starting
        try:
            ws = await websockets.connect(url)
            break
        except OSError:
            assert time.time() < end, f'no server at {url}'
            await asyncio.sleep(1)
    try:
        async def receive():
            async for text in ws:
                m = json.loads(text)
                if m['title'] == 'notify_robot_info':
                    info.update(m['data'])
                else:
                    replies[m['guid']] = m

        async def send(title, data=None):
            guid = str(uuid.uuid4())
            await ws.send(json.dumps({'accid': info.get('accid'), 'title': title, 'guid': guid,
                                      'timestamp': int(time.time() * 1000), 'data': data or {}}))
            return guid

        async def ask(title, data=None):
            guid = await send(title, data)
            for _ in range(600):
                if guid in replies:
                    return replies[guid]['title'], replies[guid]['data']['result']
                await asyncio.sleep(0.01)
            return title, 'no reply'

        async def status(wanted, seconds=60):
            end = time.time() + seconds
            while info.get('status') != wanted:
                assert time.time() < end, f'status {info.get("status")}, wanted {wanted}'
                await asyncio.sleep(0.2)
            print('status', wanted, flush=True)

        async def expect(title, result, data=None):
            got = await ask(title, data)
            print(title, data or '', '->', got, flush=True)
            assert got[1] == result, got

        task = asyncio.create_task(receive())
        await status('STAND')
        await expect('request_walk_mode', 'success')
        for _ in range(60):                                   # 3 s forward, legacy
            guid = await send('request_twist', {'x': 0.3, 'y': 0.0, 'z': 0.0})
            await asyncio.sleep(0.05)
        assert guid not in replies, replies[guid]             # success is silent
        print('request_twist: 3 s at 0.3 m/s accepted')
        await expect('request_set_walk_vel_sync', 'success', {'x': 0.0, 'y': 0.0, 'yaw': 0.5})
        await asyncio.sleep(3)
        await expect('request_wf_stand_kneel', 'success', {'action': 'kneel'})
        await status('SIT')
        await expect('request_set_walk_vel_sync', 'fail_state_not_allowed', {'x': 0.3})
        await expect('request_wf_stand_kneel', 'fail_state_not_allowed', {'action': 'kneel'})
        await expect('request_wf_stand_kneel', 'success', {'action': 'stand'})
        await status('STAND')
        await expect('request_movej', 'fail_unsupported')
        task.cancel()
    finally:
        await ws.close()
    print('WS API CHECK PASSED')


asyncio.run(main(sys.argv[1] if len(sys.argv) > 1 else 'ws://127.0.0.1:5000'))
