#!/usr/bin/env python3
"""Official WF_TRON2A (wheel-foot) URDF -> lightweight Gazebo URDF (urdf/tron2.urdf).

usage: gen_model.py <dir with official STL meshes>
Changes vs. official: meshes decimated, mesh collisions -> boxes (wheel
cylinders kept), training armature/effort limits, ros2_control
and Gazebo sensor tags.
"""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import fast_simplification
import numpy as np

PKG = Path(__file__).resolve().parent.parent
MESH_KEEP = 0.1                      # fraction of triangles kept for visuals
# from tron2_rl_lab wheelfoot_tron2a_cfg.py (what the policy was trained with)
HEAVY = ('proximal_pitch', 'proximal_roll', 'knee')
ARMATURE = {True: 0.161777558, False: 0.053923687}

STL = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])


def decimate(src, dst):
    tri = np.fromfile(src, STL, offset=84)['v']
    pts, faces = np.unique(tri.reshape(-1, 3), axis=0, return_inverse=True)
    pts, faces = fast_simplification.simplify(
        pts, faces.reshape(-1, 3).astype(np.int64), 1.0 - MESH_KEEP)
    out = np.zeros(len(faces), STL)
    out['v'] = pts[faces]
    n = np.cross(out['v'][:, 1] - out['v'][:, 0], out['v'][:, 2] - out['v'][:, 0])
    out['n'] = n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    with open(dst, 'wb') as f:
        f.write(bytes(80) + np.uint32(len(out)).tobytes() + out.tobytes())
    return pts.min(0), pts.max(0), len(tri), len(out)


def box_collision(link, name, center, size):
    col = ET.SubElement(link, 'collision', name=name)
    ET.SubElement(col, 'origin', xyz=' '.join(f'{v:.5f}' for v in center), rpy='0 0 0')
    ET.SubElement(ET.SubElement(col, 'geometry'), 'box',
                  size=' '.join(f'{v:.5f}' for v in size))


def main(mesh_dir):
    tree = ET.parse(PKG / 'urdf' / 'official_WF_TRON2A.urdf')
    robot = tree.getroot()
    robot.set('name', 'tron2')
    robot.remove(robot.find('mujoco'))
    links = {l.get('name'): l for l in robot.findall('link')}

    before = after = 0
    for name, link in links.items():
        mesh = link.find('visual/geometry/mesh')
        if mesh is None:
            continue
        fname = mesh.get('filename').rsplit('/', 1)[1]
        lo, hi, n0, n1 = decimate(Path(mesh_dir) / fname, PKG / 'meshes' / fname)
        before, after = before + n0, after + n1
        mesh.set('filename', f'package://tron2_gz/meshes/{fname}')
        for c in link.findall('collision'):
            if c.find('geometry/mesh') is None:
                continue                       # wheels keep the official cylinder
            link.remove(c)
            # base keeps its real extent; leg boxes shrunk so they don't snag
            k = 1.0 if name == 'base_Link' else 0.7
            box_collision(link, f'{name}_box', (lo + hi) / 2, (hi - lo) * k)

    for side, y in (('L', -0.032), ('R', 0.032)):
        links[f'wheel_{side}_Link'].find('collision').set('name', f'wheel_{side}')
        # the robot kneels on these: a cylinder of the real knee radius, and a
        # shank box that stays clear of it
        knee = links[f'knee_{side}_Link']
        knee.remove(knee.find('collision'))
        col = ET.SubElement(knee, 'collision', name=f'knee_{side}')
        ET.SubElement(col, 'origin', xyz=f'0 {y} 0', rpy='1.5707963 0 0')
        ET.SubElement(ET.SubElement(col, 'geometry'), 'cylinder', radius='0.071', length='0.055')
        box_collision(knee, f'shank_{side}', (0.0, y, -0.19), (0.06, 0.05, 0.22))

    revolute = [j for j in robot.findall('joint') if j.get('type') == 'revolute']
    for j in revolute:
        heavy = j.get('name').startswith(HEAVY)
        wheel = j.get('name').startswith('wheel')
        j.find('limit').set('effort', str(20.0 if wheel else 140.0 if heavy else 40.0))
        if wheel:
            continue                           # no armature on wheels in training
        # SDF/DART has no rotor armature: add it to the child inertia about the axis
        a = np.array(list(map(float, j.find('axis').get('xyz').split())))
        I = links[j.find('child').get('link')].find('inertial/inertia')
        add = ARMATURE[heavy] * np.outer(a, a)
        M = np.array([[float(I.get(k)) for k in r] for r in
                      (('ixx', 'ixy', 'ixz'), ('ixy', 'iyy', 'iyz'), ('ixz', 'iyz', 'izz'))])
        w, V = np.linalg.eigh(M + add)
        # physical inertia needs largest <= sum of the other two; pad just enough
        excess = max(w[2] - w[0] - w[1], 0.0)
        w[:2] += 0.51 * excess
        add = V @ np.diag(w) @ V.T - M
        for key, (r, c) in {'ixx': (0, 0), 'iyy': (1, 1), 'izz': (2, 2),
                            'ixy': (0, 1), 'ixz': (0, 2), 'iyz': (1, 2)}.items():
            I.set(key, f'{float(I.get(key)) + add[r, c]:.8f}')

    rc = ET.SubElement(robot, 'ros2_control', name='tron2_gz', type='system')
    ET.SubElement(ET.SubElement(rc, 'hardware'), 'plugin').text = 'gz_ros2_control/GazeboSimSystem'
    for j in revolute:
        rj = ET.SubElement(rc, 'joint', name=j.get('name'))
        ET.SubElement(rj, 'command_interface', name='effort')
        sp = ET.SubElement(rj, 'state_interface', name='position')
        ET.SubElement(sp, 'param', name='initial_value').text = '0.0'
        ET.SubElement(rj, 'state_interface', name='velocity')

    extra = ['''<gazebo><plugin filename="gz_ros2_control-system"
        name="gz_ros2_control::GazeboSimROS2ControlPlugin">
        <parameters>$(find tron2_gz)/config/controllers.yaml</parameters>
      </plugin></gazebo>''', '''<gazebo><plugin filename="gz-sim-odometry-publisher-system"
        name="gz::sim::systems::OdometryPublisher">
        <dimensions>3</dimensions><odom_publish_frequency>50</odom_publish_frequency>
        <odom_topic>/tron2/odom</odom_topic></plugin></gazebo>''',
             '''<gazebo reference="base_Link"><sensor name="imu" type="imu">
        <always_on>true</always_on><update_rate>200</update_rate><topic>/tron2/imu</topic>
      </sensor></gazebo>''']
    for side in 'LR':
        extra.append(f'''<gazebo reference="knee_{side}_Link">
          <mu1>1.0</mu1><mu2>1.0</mu2>
          <sensor name="knee_contact_{side}" type="contact"><always_on>true</always_on>
          <update_rate>50</update_rate><contact><collision>knee_{side}_Link_fixed_joint_lump__knee_{side}_collision</collision>
          <topic>/tron2/knee_{side}</topic></contact></sensor></gazebo>''')
        extra.append(f'''<gazebo reference="wheel_{side}_Link">
          <mu1>1.0</mu1><mu2>1.0</mu2>
          <sensor name="contact_{side}" type="contact"><always_on>true</always_on>
          <update_rate>50</update_rate><contact><collision>wheel_{side}_Link_fixed_joint_lump__wheel_{side}_collision</collision>
          <topic>/tron2/contact_{side}</topic></contact></sensor></gazebo>''')
    robot.extend(ET.fromstring(e) for e in (
        '<link name="lidar_link"><inertial><mass value="0.01"/><inertia ixx="1e-6" ixy="0" '
        'ixz="0" iyy="1e-6" iyz="0" izz="1e-6"/></inertial></link>',
        '<joint name="lidar_joint" type="fixed"><parent link="base_Link"/>'
        '<child link="lidar_link"/><origin xyz="0 0 0.30" rpy="0 0 0"/></joint>'))
    extra.append('''<gazebo reference="lidar_link"><sensor name="lidar" type="gpu_lidar">
        <topic>/tron2/scan</topic><gz_frame_id>lidar_link</gz_frame_id><update_rate>10</update_rate>
        <lidar><scan><horizontal><samples>360</samples><min_angle>-3.14159</min_angle>
        <max_angle>3.14159</max_angle></horizontal></scan>
        <range><min>0.3</min><max>12</max></range></lidar></sensor></gazebo>''')
    robot.extend(ET.fromstring(e) for e in extra)
    ET.indent(tree)
    tree.write(PKG / 'urdf' / 'tron2.urdf', xml_declaration=True, encoding='utf-8')
    print(f'triangles {before} -> {after}')


if __name__ == '__main__':
    main(sys.argv[1])
