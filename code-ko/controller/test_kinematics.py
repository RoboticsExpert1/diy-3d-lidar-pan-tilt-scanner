# -*- coding: utf-8 -*-
"""기구학 검증: 제어기 수식(scanmap) 과 URDF 순기구학이 같은 점을 주는지 확인한다.

    python controller/test_kinematics.py
"""
import math

import numpy as np

import config as C
from scanmap import spherical_to_xyz
from urdf_model import Robot


def main():
    robot = Robot(C.URDF_PATH)
    rng = np.random.default_rng(1)
    worst = 0.0
    for _ in range(5000):
        pan = rng.uniform(-C.PAN_LIMIT, C.PAN_LIMIT)
        tilt = rng.uniform(C.TILT_MIN, C.TILT_MAX)
        mm = rng.uniform(C.LASER_MIN_RANGE_MM, C.LASER_MAX_RANGE_MM)
        T = robot.fk({'pan_joint': math.radians(pan), 'tilt_joint': math.radians(tilt)})['laser_link']
        truth = T[:3, 3] + T[:3, 0] * mm / 1000.0                      # 레이저는 laser_link 의 +X
        calc = spherical_to_xyz(mm / 1000.0 + C.LASER_OFFSET_M, pan, tilt)
        worst = max(worst, float(np.linalg.norm(truth - np.array(calc))))
    print('O=%.4f m, 광축 오프셋=%.4f m, 위 오프셋=%.4f m' % (C.O_BASE[2], C.LASER_OFFSET_M, C.LASER_UP_M))
    print('URDF 순기구학 대비 최대 오차 %.2e mm (5000 자세)' % (worst * 1000))
    assert worst < 1e-9


if __name__ == '__main__':
    main()
