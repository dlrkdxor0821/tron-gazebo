#!/usr/bin/env python3
"""TRON2A wheel-foot controller.

STAND: LimX's official WF_TRON2A ONNX policy (cmd_vel 0 = balance in place),
ported from tron2_rl_deploy_ros WheelfootController.
SIT = kneel: knees behind, on the floor, wheels in front (statically stable).
SITTING and RISING are NOT physical: the legs interpolate between the poses while a
virtual wrench on the base (gz ApplyLinkWrench) holds it level, so it cannot fall.
LimX's own kneel is real-robot firmware and not published.

Services: /tron2/sit, /tron2/stand (std_srvs/Trigger). Topics: /cmd_vel in,
/tron2/posture out (JSON).
"""
import json
import math
import os

import numpy as np
import onnxruntime as ort
import rclpy
from ament_index_python.packages import get_package_share_directory
from control_msgs.msg import MultiDOFCommand
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import Imu, JointState
from ros_gz_interfaces.msg import Entity, EntityWrench
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker

from kinematics import WHEEL_R, Model, kneel_pose, solve_pose
from posture import judge, projected_gravity, tilt_deg

LEG = ['proximal_pitch', 'proximal_roll', 'proximal_yaw', 'knee', 'wheel']
JOINTS = [f'{n}_{s}_Joint' for s in 'LR' for n in LEG]
WHEELS = [4, 9]
DT = 0.005                # s, /joint_states period
POLICY_EVERY = 4          # control ticks (200 Hz) per policy tick (50 Hz)
NOT_WHEELS = [0, 1, 2, 3, 5, 6, 7, 8]
HANG_TIME = 1.0           # s on the crane before release
MOVE_TIME = 3.0           # s for sit / rise
CMD_TIMEOUT = 0.5         # s of silence on /cmd_vel before stopping
FADE_TIME = 0.5           # s to remove the support after rising
KNEEL_HEIGHT, READY_HEIGHT = 0.24, 0.72   # base above ground [m]
# sit and rise are NOT physical: a virtual force and torque on the base holds it level
# and at the height the legs ask for. Standing and driving get no help.
SUPPORT = 0.8             # part of the weight carried directly; the rest rests on the ground
KP_Z, KD_Z = 2000.0, 300.0          # N/m, Ns/m
KP_ANG, KD_ANG = 300.0, 30.0        # Nm/rad, Nms/rad
KD_XY = 100.0                       # Ns/m


def pose(pitch, knee):
    return np.array([pitch, 0, 0, knee, 0, pitch, 0, 0, knee, 0])


DEFAULT = np.zeros(10)    # policy default pose


class Tron2(Node):
    def __init__(self):
        super().__init__('tron2_policy')
        share = get_package_share_directory('tron2_sim')
        d = os.path.join(share, 'policy')
        self.model = Model(os.path.join(share, 'urdf', 'tron2.urdf'))
        self.kneel_pose = pose(*kneel_pose(self.model, KNEEL_HEIGHT))
        self.ready_pose = pose(*solve_pose(self.model, READY_HEIGHT))
        self.mass = self.model.body({})[0]
        opt = ort.SessionOptions()
        opt.intra_op_num_threads = opt.inter_op_num_threads = 1
        self.policy, self.encoder = (
            ort.InferenceSession(os.path.join(d, f), opt, providers=['CPUExecutionProvider'])
            for f in ('policy.onnx', 'encoder.onnx'))

        self.mode = 'HANG'
        self.ticks = 0
        self.policy_out = (np.zeros(10), np.zeros(2))
        self.t = 0.0
        self.cmd = np.zeros(3)
        self.cmd_age = 0.0
        self.imu = None
        self.odom = None
        self.contact_time = dict.fromkeys(
            ['contact_L', 'contact_R', 'knee_L', 'knee_R'], -1.0)
        self.q_from = self.q_to = DEFAULT
        self.command = DEFAULT    # last joint position reference sent
        self.wrench = np.zeros(6)  # support wrench now applied by the simulator
        self.fade = 0.0            # s of support left after rising
        self.reset_policy()

        self.ref_pub = self.create_publisher(MultiDOFCommand, '/pd/reference', 1)
        self.release_pub = self.create_publisher(Empty, '/tron2/release', 1)
        self.wrench_pub = self.create_publisher(EntityWrench, '/tron2/wrench', 10)
        self.clear_pub = self.create_publisher(Entity, '/tron2/wrench_clear', 1)
        self.posture_pub = self.create_publisher(String, '/tron2/posture', 1)
        self.marker_pub = self.create_publisher(Marker, '/tron2/posture_marker', 1)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(JointState, '/joint_states', self.step, 1)
        self.create_subscription(Imu, '/tron2/imu', lambda m: setattr(self, 'imu', m), 1)
        self.create_subscription(Odometry, '/tron2/odom', self.on_odom, 1)
        for name in self.contact_time:
            self.create_subscription(Contacts, f'/tron2/{name}',
                                     lambda m, n=name: self.on_contact(n, m), 1)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 1)
        self.create_service(Trigger, '/tron2/sit', self.on_sit)
        self.create_service(Trigger, '/tron2/stand', self.on_stand)

    def reset_policy(self):
        self.last_action = np.zeros(10)
        self.history = None

    def on_odom(self, m):
        self.odom = m
        t = TransformStamped()
        t.header.stamp = m.header.stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_Link'
        p = m.pose.pose.position
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p.x, p.y, p.z
        t.transform.rotation = m.pose.pose.orientation
        self.tf.sendTransform(t)

    def publish_marker(self, text):
        m = Marker()
        m.header.frame_id = 'base_Link'
        m.type, m.text = Marker.TEXT_VIEW_FACING, text
        m.pose.position.z = 0.45
        m.scale.z = 0.08
        m.color.r = m.color.g = m.color.b = m.color.a = 1.0
        self.marker_pub.publish(m)

    def on_contact(self, side, msg):
        if msg.contacts:
            self.contact_time[side] = seconds(msg.header.stamp)

    def on_cmd(self, m):
        self.cmd_age = 0.0
        self.cmd = np.clip([m.linear.x, m.linear.y, m.angular.z], -1.0, 1.0)

    def on_sit(self, _, res):
        res.success = self.mode == 'STAND'
        if res.success:
            self.fade = 0.0
            self.move('SITTING', self.kneel_pose)
        res.message = self.mode
        return res

    def on_stand(self, _, res):
        res.success = self.mode == 'SIT'
        if res.success:
            self.move('RISING', self.ready_pose)
        res.message = self.mode
        return res

    def move(self, mode, target):
        start = self.q if mode == 'FALLEN' else self.command   # keeps the holding torque
        self.mode, self.t, self.q_from, self.q_to = mode, 0.0, start.copy(), target
        self.get_logger().info(mode)

    def support(self, share):
        """Apply share (0..1) of the virtual support that keeps the base level."""
        if share <= 0.0:
            if self.wrench.any():
                self.clear_pub.publish(Entity(name='tron2::base_Link', type=Entity.LINK))
                self.wrench[:] = 0.0
            return
        o = self.imu.orientation
        w = self.imu.angular_velocity
        g = projected_gravity(o.x, o.y, o.z, o.w)
        roll, pitch = math.asin(max(-1.0, min(1.0, -g[1]))), math.asin(max(-1.0, min(1.0, g[0])))
        yaw = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))
        c, sn = math.cos(yaw), math.sin(yaw)
        turn = np.array([[c, -sn, 0], [sn, c, 0], [0, 0, 1.0]])
        twist = self.odom.twist.twist.linear                   # base frame
        v = turn @ [twist.x, twist.y, twist.z]
        # height at which the wheels of the commanded leg pose just touch the floor
        height = WHEEL_R - self.model.body(dict(zip(JOINTS, self.command)))[2][2]
        force = [-KD_XY * v[0], -KD_XY * v[1],
                 SUPPORT * self.mass * 9.81
                 + KP_Z * (height - self.odom.pose.pose.position.z) - KD_Z * v[2]]
        torque = turn @ [-KP_ANG * roll - KD_ANG * w.x, -KP_ANG * pitch - KD_ANG * w.y,
                         -KD_ANG * w.z]
        wanted = share * np.concatenate([force, torque])
        # persistent wrenches add up, so only the change is sent
        d = wanted - self.wrench
        self.wrench = wanted
        m = EntityWrench(entity=Entity(name='tron2::base_Link', type=Entity.LINK))
        m.wrench.force.x, m.wrench.force.y, m.wrench.force.z = d[:3].tolist()
        m.wrench.torque.x, m.wrench.torque.y, m.wrench.torque.z = d[3:].tolist()
        self.wrench_pub.publish(m)

    def run_policy(self, q, dq):
        """-> (joint position targets, wheel velocity targets)."""
        o = self.imu.orientation
        w = self.imu.angular_velocity
        obs = np.concatenate([
            0.25 * np.array([w.x, w.y, w.z]),
            projected_gravity(o.x, o.y, o.z, o.w),
            q[NOT_WHEELS], 0.05 * dq, self.last_action,
        ]).clip(-100, 100).astype(np.float32)
        self.history = (np.tile(obs, 10) if self.history is None
                        else np.concatenate([self.history[34:], obs]))
        latent = self.encoder.run(None, {'mlp_input': self.history})[0]
        cmd = np.clip(self.cmd, [-0.7, 0.0, -1.0], [0.7, 0.0, 1.0])
        x = np.concatenate([latent.ravel(), obs, cmd]).astype(np.float32)
        self.last_action = self.policy.run(None, {'mlp_input': x})[0].ravel().clip(-100, 100)
        target = 0.25 * self.last_action          # default pose is all zeros
        target[WHEELS] = 0.0
        return target, self.last_action[WHEELS] * 1.0

    def step(self, js):
        if self.imu is None or self.odom is None:
            return
        idx = [js.name.index(j) for j in JOINTS]
        self.q = np.array(js.position)[idx]
        dq = np.array(js.velocity)[idx]
        self.t += DT
        self.cmd_age += DT
        if self.cmd_age > CMD_TIMEOUT:
            self.cmd = np.zeros(3)
        o = self.imu.orientation
        tilt = tilt_deg((o.x, o.y, o.z, o.w))
        height = self.odom.pose.pose.position.z
        v = self.odom.twist.twist.linear
        t = seconds(js.header.stamp)
        left, right, kl, kr = (t - v < 0.1 for v in self.contact_time.values())
        state = judge(tilt, height, math.hypot(v.x, v.y), (left, right), (kl, kr))

        if self.mode not in ('HANG', 'FALLEN') and state == 'FALLEN':
            self.move('FALLEN', self.q.copy())
        wheel_vel = np.zeros(2)
        share = 0.0
        if self.mode == 'HANG':
            target = DEFAULT
            if self.t >= HANG_TIME:
                self.release_pub.publish(Empty())
                self.mode = 'STAND'
                self.get_logger().info('released -> STAND (policy)')
        elif self.mode == 'STAND':
            if self.ticks % POLICY_EVERY == 0 or self.history is None:
                self.policy_out = self.run_policy(self.q, dq)
            target, wheel_vel = self.policy_out
            self.fade = max(0.0, self.fade - DT)
            share = self.fade / FADE_TIME
        elif self.mode == 'FALLEN':
            target = self.q_to
        else:
            s = min(self.t / MOVE_TIME, 1.0)
            s = s * s * (3 - 2 * s)            # smoothstep: zero end velocity
            target = self.q_from + s * (self.q_to - self.q_from)
            target[WHEELS] = 0.0
            if self.mode in ('SITTING', 'RISING'):
                share = 1.0
                wheel_vel = dq[WHEELS]         # free wheels: they roll where the legs push them
                if self.t >= MOVE_TIME:
                    if self.mode == 'SITTING':
                        self.mode = 'SIT'
                        self.get_logger().info('SIT')
                    else:
                        self.reset_policy()
                        self.fade = FADE_TIME
                        self.mode = 'STAND'
                        self.get_logger().info('STAND (policy)')

        self.command = target
        self.support(share)
        velocity = np.zeros(10)
        velocity[WHEELS] = wheel_vel
        self.ref_pub.publish(MultiDOFCommand(
            dof_names=JOINTS, values=target.tolist(), values_dot=velocity.tolist()))
        self.ticks += 1
        if self.ticks % POLICY_EVERY:
            return
        self.publish_marker(f'{self.mode} / {state}')
        self.posture_pub.publish(String(data=json.dumps({
            'mode': self.mode, 'posture': state, 'tilt_deg': round(tilt, 2),
            'height_m': round(height, 3), 'contact': [left, right], 'knees': [kl, kr],
            'xy': [round(self.odom.pose.pose.position.x, 3),
                   round(self.odom.pose.pose.position.y, 3)]})))


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def main():
    rclpy.init()
    try:
        rclpy.spin(Tron2())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
