#!/usr/bin/env python3
"""Posture judge. Run directly for the self-check.

FALLEN limit (80 deg) is the termination used in LimX's training config
(tron2_rl_lab bad_orientation). 34 deg (0.6 rad) is a common fall-warning
threshold. The height bands and 15 deg / 0.2 m/s "settled" margins are ours.
"""
import math

STAND_HEIGHT = (0.65, 0.82)
KNEEL_HEIGHT = (0.19, 0.30)     # LimX's visual-grasp demo kneels at 0.24 m


def projected_gravity(x, y, z, w):
    """World gravity direction expressed in the body frame."""
    return (-2 * (x * z - w * y), -2 * (y * z + w * x), -(1 - 2 * (x * x + y * y)))


def tilt_deg(quat):
    return math.degrees(math.acos(max(-1.0, min(1.0, -projected_gravity(*quat)[2]))))


def judge(tilt, height, speed, wheels, knees):
    """wheels / knees: (left, right) ground contact."""
    if tilt > 80 or height < 0.15:
        return 'FALLEN'
    if tilt > 34:
        return 'UNSTABLE'
    if tilt < 15 and speed < 0.2 and all(wheels):
        if STAND_HEIGHT[0] < height < STAND_HEIGHT[1] and not any(knees):
            return 'STANDING'
        if KNEEL_HEIGHT[0] < height < KNEEL_HEIGHT[1] and all(knees):
            return 'KNEELING'
    return 'TRANSITION'


if __name__ == '__main__':
    up, down = (True, True), (False, False)
    assert tilt_deg((0, 0, 0, 1)) < 1e-6
    assert abs(tilt_deg((math.sin(math.pi / 4), 0, 0, math.cos(math.pi / 4))) - 90) < 1e-6
    assert judge(2, 0.73, 0.0, up, down) == 'STANDING'
    assert judge(2, 0.24, 0.0, up, up) == 'KNEELING'
    assert judge(2, 0.24, 0.0, up, down) == 'TRANSITION'
    assert judge(2, 0.50, 0.0, up, down) == 'TRANSITION'      # crouching is not sitting
    assert judge(50, 0.6, 0.0, up, down) == 'UNSTABLE'
    assert judge(90, 0.2, 0.0, down, down) == 'FALLEN'
    print('posture self-check OK')
