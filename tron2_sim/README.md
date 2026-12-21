# tron2_sim: LimX TRON2A wheel-foot in Gazebo (ROS 2 Jazzy, Gazebo Harmonic)

Your program talks to the simulated robot over the same kind of WebSocket JSON API as the
real one; change only the address (`ws://127.0.0.1:5000`, robot: `ws://10.192.1.2:5000`).

## Setup
```bash
ln -s /path/to/tron2_sim <your_ws>/src/
cd <your_ws> && rosdep install --from-paths src -y --ignore-src
pip install onnxruntime numpy          # in the Python that runs ROS nodes
colcon build --packages-select tron2_sim && source install/setup.bash
ros2 launch tron2_sim sim.launch.py    # gui:=false rviz:=true world:=/abs/path.sdf x:=1 y:=2 yaw:=1.57
```
From another launch file, include `share/tron2_sim/launch/sim.launch.py`.
Own world: copy `worlds/empty.sdf` and add objects. Keep the world name `empty`, its plugins and the
`hanger` model. Flat floor at z=0 only.

Check: `python3 test/ws_check.py` with the sim running.

## API
Envelope: `{"accid", "title", "timestamp", "guid", "data"}`. The sim sends `notify_robot_info`
(accid `WF_TRON2A_SIM`, `status`) on connect and every second.

| request | data | reply (`data.result`) |
|---|---|---|
| `request_walk_mode`, `request_set_walk_mode` | `{}` | `response_*`: success / fail |
| `request_twist` | `x, y, z` (z = yaw rate) | silent on success, `response_twist` on refusal |
| `request_set_walk_vel_sync` | `x, y, yaw` | `response_set_walk_vel_sync` |
| `request_wf_stand_kneel` | `action: kneel\|stand` | `response_wf_stand_kneel` |
| anything else | | `notify_invalid_request` |

- Stream velocity (10-20 Hz): it stops 0.5 s after the last message. m/s and rad/s, x within +-0.7,
  yaw within +-1.0. y is ignored (wheels cannot strafe).
- `success` for kneel/stand means accepted; the motion takes 3 s (watch `status`).

## Differences from the real robot
- An emulation written from LimX's public clients, not the official spec or firmware.
  `status` values (STAND, SITTING, SIT, RISING, FALLEN) and `fail_*` strings are this sim's own.
  Test against the real robot before relying on them.
- No arm, head, body pitch, gripper, lifter or low-level (limxsdk) API.
- Kneel/stand is not physical: a virtual force holds the base level. Standing and driving are physical
  (LimX's WF walking policy, masses and inertia from the public URDF).
- No authentication: keep `ws_host` at 127.0.0.1 unless the network is trusted.

## Also available as ROS
`/cmd_vel`, `/tron2/sit`, `/tron2/stand`, `/tron2/scan` (lidar), `/tron2/imu`, `/tron2/odom`
(ground truth), `/joint_states`, TF `odom -> base_Link`.

Robot description and policy files come from LimX's public repositories; see their licences.
