# -*- coding: utf-8 -*-
"""Shared constants (must match the firmware and the design)."""
import os
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
URDF_PATH = os.path.join(ROOT, 'urdf', 'pan_tilt_lidar.urdf')
SCAN_DIR = os.path.join(ROOT, 'scans')

STEPS_PER_REV = 4075.7728            # 28BYJ-48 half-step
SPD = STEPS_PER_REV / 360.0          # steps / deg
STEP_DEG = 1.0 / SPD                 # 0.0883 deg

ACC = 1500.0                          # steps/s^2 (firmware ACC_PAN)
V_FAST = 600.0
V_MAX_STEPS = 750.0

# Scan margin (same as the firmware). On top of the acceleration distance, before entering the measured range
BACKLASH_DEG = 3.0                    # the gear backlash is fully taken up
SETTLE_DEG = 1.5                      # and the head wobble after acceleration settles

# Speed range (pan constant-speed part) deg/s: comfortable for a 28BYJ-48 at 5 V half-step without skipping steps
SPEED_MIN_DPS = 2.0
SPEED_MAX_DPS = 45.0

# VL53L0X measurement period (timing budget, back-to-back continuous mode)
LASER_T_MIN = 0.020                   # 20 ms (minimum budget)
LASER_T_MAX = 0.200                   # 200 ms
LASER_MAX_RANGE_MM = 2000             # valid range in long-range mode
LASER_MIN_RANGE_MM = 40               # anything closer is the scanner's own body

PAN_LIMIT = 150.0                     # scan range limit (cable-slot bridge)
PAN_TRAVEL = 155.0                    # real travel limit incl. accel/decel margin (same as the firmware)
TILT_MIN, TILT_MAX = -80.0, 90.0
SELF_RADIUS_M, SELF_TOP_M = 0.050, 0.055   # drop points that hit the scanner's own base

# ---------------------------------------------------------------- kinematic dimensions (read from the URDF, m)
# point P = O + Rz(pan) · [ (LASER_OFFSET + measured distance)·f(tilt) + LASER_UP·u(tilt) ]
#   f = (cos t, 0, sin t) optical axis,  u = (-sin t, 0, cos t) up, perpendicular to the axis
def _urdf_origin(joint):
    j = ET.parse(URDF_PATH).getroot().find("joint[@name='%s']" % joint)
    return [float(v) for v in j.find('origin').get('xyz').split()]


O_BASE = (0.0, 0.0, _urdf_origin('pan_joint')[2] + _urdf_origin('tilt_joint')[2])   # pan/tilt axis intersection
LASER_OFFSET_M, _, LASER_UP_M = _urdf_origin('laser_joint')

# STL grid spacing [deg]: finer than this adds no shape detail because of the 25° sensor field of view and noise
MAP_CELL_DEG = 1.0
MAP_MAX_INCIDENCE = 80.0    # surfaces tilted up to this angle [deg] from the line of sight are joined
MAP_JUMP_MIN_M = 0.15       # distance jumps smaller than this are always joined (noise)
