# -*- coding: utf-8 -*-
"""공통 상수 (펌웨어/설계와 일치해야 함)."""
import os
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
URDF_PATH = os.path.join(ROOT, 'urdf', 'pan_tilt_lidar.urdf')
SCAN_DIR = os.path.join(ROOT, 'scans')

STEPS_PER_REV = 4075.7728            # 28BYJ-48 하프스텝
SPD = STEPS_PER_REV / 360.0          # steps / deg
STEP_DEG = 1.0 / SPD                 # 0.0883 deg

ACC = 1500.0                          # steps/s^2 (펌웨어 ACC_PAN)
V_FAST = 600.0
V_MAX_STEPS = 750.0

# 스캔 여유 구간 (펌웨어와 동일). 가속 거리에 더해서, 측정 범위에 들어가기 전에
BACKLASH_DEG = 3.0                    # 기어 유격이 다 메워지고
SETTLE_DEG = 1.5                      # 가속 직후 헤드 출렁임이 가라앉도록

# 속도(팬 등속 구간) 범위 deg/s : 28BYJ-48 5V 하프스텝 탈조 없이 쓰기 좋은 범위
SPEED_MIN_DPS = 2.0
SPEED_MAX_DPS = 45.0

# VL53L0X 측정 주기 (timing budget, back-to-back 연속 모드)
LASER_T_MIN = 0.020                   # 20 ms (최소 budget)
LASER_T_MAX = 0.200                   # 200 ms
LASER_MAX_RANGE_MM = 2000             # 장거리 모드 유효 거리
LASER_MIN_RANGE_MM = 40               # 이보다 가까우면 자기 몸체

PAN_LIMIT = 150.0                     # 스캔 범위 한계 (케이블 슬롯 브릿지)
PAN_TRAVEL = 155.0                    # 가감속 마진 포함 실제 이동 한계 (펌웨어와 동일)
TILT_MIN, TILT_MAX = -80.0, 90.0
SELF_RADIUS_M, SELF_TOP_M = 0.050, 0.055   # 자기 베이스를 본 점은 버린다

# ---------------------------------------------------------------- 기구학 치수 (URDF 에서 읽음, m)
# 점 P = O + Rz(pan) · [ (LASER_OFFSET + 측정거리)·f(tilt) + LASER_UP·u(tilt) ]
#   f = (cos t, 0, sin t) 광축,  u = (-sin t, 0, cos t) 광축에 수직인 위쪽
def _urdf_origin(joint):
    j = ET.parse(URDF_PATH).getroot().find("joint[@name='%s']" % joint)
    return [float(v) for v in j.find('origin').get('xyz').split()]


O_BASE = (0.0, 0.0, _urdf_origin('pan_joint')[2] + _urdf_origin('tilt_joint')[2])   # 팬/틸트 축 교점
LASER_OFFSET_M, _, LASER_UP_M = _urdf_origin('laser_joint')

# STL 격자 간격[deg]: 이보다 촘촘해도 센서 시야(25도)와 잡음 때문에 형상이 늘지 않는다
MAP_CELL_DEG = 1.0
MAP_MAX_INCIDENCE = 80.0    # 시선에서 이 각도[deg]까지 누운 면은 이어 붙인다
MAP_JUMP_MIN_M = 0.15       # 이보다 작은 거리 차는 항상 이어 붙인다 (잡음)
