#!/usr/bin/env python3
"""FK and the stand/kneel leg poses. Run for a self-check."""
import xml.etree.ElementTree as ET

import numpy as np

WHEEL_R = 0.1


def vec(e, attr):
    return np.array([float(v) for v in (e.get(attr) if e is not None else '0 0 0').split()])


def rot(axis, q):
    a = axis / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(q) * K + (1 - np.cos(q)) * K @ K


def rpy(r):
    return (rot(np.array([0, 0, 1.]), r[2]) @ rot(np.array([0, 1., 0]), r[1])
            @ rot(np.array([1., 0, 0]), r[0]))


class Model:
    def __init__(self, urdf_path):
        root = ET.parse(urdf_path).getroot()
        self.joints = []
        for j in root.findall('joint'):
            o = j.find('origin')
            axis = vec(j.find('axis'), 'xyz') if j.get('type') == 'revolute' else None
            self.joints.append((j.get('name'), j.find('parent').get('link'),
                                j.find('child').get('link'), vec(o, 'xyz'), rpy(vec(o, 'rpy')), axis))
        self.inertial = {}
        for link in root.findall('link'):
            i = link.find('inertial')
            t = i.find('inertia')
            g = {k: float(t.get(k)) for k in ('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz')}
            self.inertial[link.get('name')] = (
                float(i.find('mass').get('value')), vec(i.find('origin'), 'xyz'),
                np.array([[g['ixx'], g['ixy'], g['ixz']], [g['ixy'], g['iyy'], g['iyz']],
                          [g['ixz'], g['iyz'], g['izz']]]))

    def fk(self, q):
        """link -> (R, p) in the base frame."""
        T = {'base_Link': (np.eye(3), np.zeros(3))}
        for name, parent, child, xyz, R0, axis in self.joints:
            R, p = T[parent]
            R2 = R @ R0
            if axis is not None:
                R2 = R2 @ rot(axis, q.get(name, 0.0))
            T[child] = (R2, p + R @ xyz)
        return T

    def body(self, q):
        """(mass, COM, axle midpoint, pitch inertia about COM) without the wheels."""
        T = self.fk(q)
        parts = []
        for link, (m, c, I) in self.inertial.items():
            if not link.startswith('wheel'):
                R, p = T[link]
                parts.append((m, p + R @ c, R @ I @ R.T))
        mass = sum(m for m, _, _ in parts)
        com = sum(m * c for m, c, _ in parts) / mass
        Iy = sum(I[1, 1] + m * ((c - com)[0] ** 2 + (c - com)[2] ** 2) for m, c, I in parts)
        axle = (T['wheel_L_Link'][1] + T['wheel_R_Link'][1]) / 2
        return mass, com, axle, Iy


def leg_pose(pitch, knee):
    return {f'{n}_{s}_Joint': v for s in 'LR'
            for n, v in (('proximal_pitch', pitch), ('knee', knee))}


def solve_pose(model, height):
    """(hip pitch, knee) with the base `height` above ground and COM over the axle."""
    def err(x):
        _, com, axle, _ = model.body(leg_pose(*x))
        return np.array([WHEEL_R - axle[2] - height, com[0] - axle[0]])

    x = np.array([0.5, -1.0])
    for _ in range(40):
        J = np.column_stack([(err(x + d) - err(x - d)) / 2e-6 for d in np.eye(2) * 1e-6])
        x -= 0.7 * np.linalg.solve(J, err(x))
    assert np.abs(err(x)).max() < 1e-4, f'no balanced pose at {height} m'
    return x


KNEE_R = 0.071


def kneel_pose(model, height):
    """(hip pitch, knee) with wheels and knees both on the floor, knees behind."""
    def err(x):
        T = model.fk(leg_pose(*x))
        return np.array([WHEEL_R - T['wheel_L_Link'][1][2] - height,
                         KNEE_R - T['knee_L_Link'][1][2] - height])

    x = np.array([0.95, -2.5])
    for _ in range(40):
        J = np.column_stack([(err(x + d) - err(x - d)) / 2e-6 for d in np.eye(2) * 1e-6])
        x -= 0.7 * np.linalg.solve(J, err(x))
    assert np.abs(err(x)).max() < 1e-4, f'no kneel pose at {height} m'
    return x


if __name__ == '__main__':
    from pathlib import Path
    m = Model(Path(__file__).resolve().parent.parent / 'urdf' / 'tron2.urdf')
    print(f'h=0.72 pitch,knee={solve_pose(m, 0.72).round(3)}')
    x = kneel_pose(m, 0.24)
    T = m.fk(leg_pose(*x))
    com = m.body(leg_pose(*x))[1][0]
    # static rest: COM between the knee and wheel contacts
    assert T['knee_L_Link'][1][0] < com - 0.05 and com + 0.05 < T['wheel_L_Link'][1][0]
    print(f'kneel pitch,knee={x.round(3)}')
    print('kinematics self-check OK')
