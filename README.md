# tron-gazebo: TRON2A wheel-foot (WF_TRON2A) on ROS 2 Jazzy + Gazebo Harmonic

## Setup (once)
Needs Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (`ros-jazzy-ros-gz`, `ros-jazzy-gz-ros2-control`,
`ros-jazzy-ros2-controllers`, `ros-jazzy-navigation2`, `ros-jazzy-slam-toolbox`).
```bash
git clone git@github.com:dlrkdxor0821/tron-gazebo.git && cd tron-gazebo
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt   # env.sh adds it to PYTHONPATH
```

## Run
```bash
(cd ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install)
./run.sh rviz:=true        # Gazebo GUI + RViz   (gui:=false for headless)
./stop.sh                  # shut everything down (Ctrl+C in the run.sh terminal also works)
./test.sh 3                # fresh headless sim -> stand/sit x3, drive -> shut down
```

In another terminal (`source env.sh` first):

```bash
ros2 service call /tron2/sit   std_srvs/srv/Trigger
ros2 service call /tron2/stand std_srvs/srv/Trigger
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"   # only while standing; vx <= 0.7, yaw <= 1.0
ros2 topic echo /tron2/posture
```

## Control
| State | How |
|---|---|
| stand / drive | LimX official WF_TRON2A ONNX policy (tron2_rl_deploy_ros), 50 Hz |
| sit / rise | sit = **kneel** (pose from LimX tron2_visual_grasp). **Not physical**: legs interpolate between poses over 3 s while a virtual wrench on the base (gz ApplyLinkWrench) holds it level. LimX ships kneel/stand only as real-robot firmware (`request_wf_stand_kneel`), not as a policy |
| low level | ros2_control `pid_controller`, 500 Hz, LimX gains: legs position, wheels velocity; torque 140/40/20 Nm |

The robot is welded to a "hanger" until controllers are up, then released.
A sit request is accepted only in STAND, a stand request only in SIT.
After a fall the node holds the joints; restart the sim.

## Posture judgement (`scripts/posture.py`)
| Result | Condition |
|---|---|
| FALLEN | tilt > 80 deg (LimX training termination) or base height < 0.15 m |
| UNSTABLE | tilt > 34 deg (0.6 rad) |
| STANDING | tilt < 15 deg, height 0.65-0.82 m, both wheels in contact, speed < 0.2 m/s |
| KNEELING | height 0.19-0.30 m, both knees in contact |
| TRANSITION | anything else |

Height comes from simulator ground truth; a real robot would need state estimation.

## Physics
Gravity 9.81, DART, 2 ms step, ground/wheel friction 1.0. Masses and inertias from
the official URDF, plus the rotor armature used in LimX training added to link inertia.

## Optimisation
Visual meshes 714k -> 71k triangles, collision = a few boxes plus the two official
wheel cylinders, no shadows, IMU/joint states 200 Hz, camera 10 Hz and only when subscribed.

## GPU
`env.sh` renders on the NVIDIA GPU. If the driver was upgraded without a reboot
it uses matching libraries in `.nvidia-<kernel module version>/` (~1 GB).
**After a reboot delete that folder.**

## Navigation (obstacle and path planning tests)
```bash
./run.sh nav               # Gazebo + obstacle world + SLAM Toolbox + Nav2 + RViz ("Nav2 Goal" to send)
python3 nav_test.py        # second terminal (source env.sh; export ROS_DOMAIN_ID=77): two goals, report
./stop.sh
```
- Files: `launch/nav.launch.py`, `config/nav2.yaml`, `config/slam.yaml`, `worlds/obstacles.sdf`
  (the world is still named `empty` inside, so the bridge topics stay valid).
- Own map: copy obstacles.sdf, edit, `./run.sh nav world:=<name>`. Flat floor at z=0 only.
- Lidar: 360 deg, 10 Hz, 0.3 m above the base (`/tron2/scan`). It cannot see objects lower than ~1 m.
- Controller: Regulated Pure Pursuit at 0.4 m/s. MPPI stalled, the walking policy barely
  reacts to very small commands. `/cmd_vel` older than 0.5 s is dropped.
- Odometry is simulator ground truth.
- 3 fresh runs reached both goals (error <= 0.28 m, >= 0.64 m from boxes, no falls);
  the controller sometimes reports "Failed to make progress" and recovers.

## Verified / known limits
- `./test.sh 3` passed all 10 steps in 2 consecutive fresh sims; tilt stays under 5 deg.
- Sit / rise get virtual support, so they say nothing about real-robot balance.
  Standing, driving and resting on the knees are unassisted.
- Position is not held; it drifts while driving and standing.
- Demo: results/tron2_wf_demo.mp4

## tron2_sim (use the robot from another ROS 2 package)
`tron2_sim/` is a self-contained ament package: robot physics, appearance, policy and a
LimX-style WebSocket API (default `ws://127.0.0.1:5000`) so SDK-like clients can drive the sim.
Copy/symlink it into any workspace `src/`, `colcon build`, then
`ros2 launch tron2_sim sim.launch.py`. See `tron2_sim/README.md`.
Message formats follow LimX public clients; status/fail strings are not from an official spec.
