# -*- coding: utf-8 -*-
"""Device link: real Arduino (serial) / simulator.

Both devices put lines of the same text protocol as the firmware into a queue.
"""
import math
import queue
import random
import threading
import time

import config as C

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pragma: no cover
    serial = None


def list_ports():
    if serial is None:
        return []
    return [p.device for p in serial.tools.list_ports.comports()]


class SerialDevice:
    def __init__(self, port, baud=115200):
        self.q = queue.Queue()
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self._run = True
        self.th = threading.Thread(target=self._reader, daemon=True)
        self.th.start()

    def _reader(self):
        buf = b''
        while self._run:
            try:
                data = self.ser.read(256)
            except Exception as ex:  # pylint:disable=broad-except
                self.q.put('E,serial: %s' % ex)
                break
            if not data:
                continue
            buf += data
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                s = line.decode('ascii', 'ignore').strip()
                if s:
                    self.q.put(s)

    def send(self, cmd):
        self.ser.write((cmd.strip() + '\n').encode('ascii'))

    def close(self):
        self._run = False
        try:
            self.ser.close()
        except Exception:  # pylint:disable=broad-except
            pass


# ======================================================================== scan plan (same math as the firmware)
def scan_extent(pmin_deg, pmax_deg, vpan):
    """Range the pan really travels [steps]: measured range + margin (accel distance + backlash + settle), clipped at the travel limit."""
    margin = int(vpan ** 2 / (2 * C.ACC)) + round((C.BACKLASH_DEG + C.SETTLE_DEG) * C.SPD) + 3
    lim = round(C.PAN_TRAVEL * C.SPD)
    return max(round(pmin_deg * C.SPD) - margin, -lim), min(round(pmax_deg * C.SPD) + margin, lim)


def pass_time(d, v, a=C.ACC):
    """Time for stop -> d[steps] -> stop (trapezoidal/triangular speed)."""
    return d / v + v / a if d >= v * v / a else 2 * math.sqrt(d / a)


def line_time(d, vpan, uni):
    """Time for one measured line [s] (one-way: measure + return)."""
    t = pass_time(d, vpan) + (pass_time(d, C.V_FAST) if uni else 0.0)
    return t + 2 * 0.002


# ======================================================================== simulator
class _Axis:
    def __init__(self):
        self.pos = 0.0
        self.v = 0.0
        self.vmax = C.V_FAST
        self.acc = C.ACC
        self.target = 0
        self.active = False
        self.cruise = False

    def move_to(self, target, vmax):
        self.target = int(target)
        self.vmax = min(max(vmax, 0.002), C.V_MAX_STEPS)
        self.active = True

    def plan(self, dt):
        if not self.active:
            self.v = 0.0
            self.cruise = False
            return
        dist = self.target - self.pos
        d = 1.0 if dist >= 0 else -1.0
        crawl = min(30.0, self.vmax)
        if abs(dist) <= 1.0 and abs(self.v) <= crawl + self.acc * dt:
            self.v = 0.0
            self.active = False
            self.cruise = False
            return
        stopd = self.v * self.v / (2 * self.acc)
        toward = self.v * dist > 0
        decel = toward and abs(dist) <= stopd + abs(self.v) * dt
        vdes = 0.0 if decel else d * self.vmax
        dv = self.acc * dt
        self.v = min(self.v + dv, vdes) if self.v < vdes else max(self.v - dv, vdes)
        if decel and abs(self.v) < crawl:
            self.v = d * crawl
        self.cruise = (not decel) and abs(self.v) >= self.vmax * 0.999

    def step(self, dt):
        self.pos += self.v * dt


class Room:
    """Virtual room: boxes/cylinders/spheres (base frame, m). The scanner sits on a table."""

    def __init__(self):
        # room interior (relative to the scanner origin)
        self.room = ((-1.3, -1.1, -0.75), (1.6, 1.3, 1.45))
        self.boxes = [
            ((0.6, -0.9, -0.75), (1.2, -0.3, -0.05)),     # low cabinet
            ((-1.3, 0.6, -0.75), (-0.8, 1.3, 1.2)),       # bookshelf
            ((0.9, 0.3, -0.75), (1.6, 1.3, 0.0)),         # desk
            ((1.0, 0.5, 0.0), (1.25, 0.8, 0.35)),         # box on the desk
            ((-0.35, -0.25, -0.75), (0.35, 0.25, -C.O_BASE[2])),  # table the scanner sits on
        ]
        self.cyls = [((-0.6, -0.6), 0.15, (-0.75, 1.45))]  # pillar
        self.spheres = [((0.5, 0.9, -0.4), 0.2)]

    @staticmethod
    def _slab(o, d, lo, hi, inside):
        tmin, tmax = -1e9, 1e9
        for k in range(3):
            if abs(d[k]) < 1e-12:
                if o[k] < lo[k] or o[k] > hi[k]:
                    return None
                continue
            t1 = (lo[k] - o[k]) / d[k]
            t2 = (hi[k] - o[k]) / d[k]
            if t1 > t2:
                t1, t2 = t2, t1
            tmin, tmax = max(tmin, t1), min(tmax, t2)
        if tmax < max(tmin, 0):
            return None
        return tmax if inside else (tmin if tmin > 1e-6 else None)

    def cast(self, o, d):
        best = self._slab(o, d, self.room[0], self.room[1], True) or 1e9
        for lo, hi in self.boxes:
            t = self._slab(o, d, lo, hi, False)
            if t is not None and t < best:
                best = t
        for (cx, cy), r, (z0, z1) in self.cyls:
            ox, oy = o[0] - cx, o[1] - cy
            a = d[0] ** 2 + d[1] ** 2
            b = 2 * (ox * d[0] + oy * d[1])
            c = ox * ox + oy * oy - r * r
            disc = b * b - 4 * a * c
            if a > 1e-12 and disc >= 0:
                t = (-b - math.sqrt(disc)) / (2 * a)
                if 1e-6 < t < best and z0 <= o[2] + t * d[2] <= z1:
                    best = t
        for (cx, cy, cz), r in self.spheres:
            oc = (o[0] - cx, o[1] - cy, o[2] - cz)
            b = 2 * sum(oc[k] * d[k] for k in range(3))
            c = sum(v * v for v in oc) - r * r
            disc = b * b - 4 * c
            if disc >= 0:
                t = (-b - math.sqrt(disc)) / 2
                if 1e-6 < t < best:
                    best = t
        return best


class SimDevice:
    """Virtual device that ports the planner/scan logic of the lidar_scanner firmware as is."""

    ST_IDLE, ST_PREP, ST_RUN, ST_FINISH, ST_MOVE = range(5)

    def __init__(self, speed=1.0):
        self.q = queue.Queue()
        self.speed = speed
        self.ax = [_Axis(), _Axis()]
        self.state = self.ST_IDLE
        self.line = 0
        self.sweep = 1
        self.uni = False
        self.two_d = False
        self.bad = True
        self.budget = 0.033
        self.room = Room()
        self.cmdq = queue.Queue()
        self._run = True
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()
        self.q.put('I,ready laser=ok (SIMULATION)')

    # ----------------------------------------------------------- commands
    def send(self, cmd):
        self.cmdq.put(cmd.strip())

    def close(self):
        self._run = False

    def _handle(self, s):
        t = s.split()
        if not t:
            return
        c = t[0]
        if c == 'SCAN' and len(t) >= 8:
            self._start_scan(*[float(x) for x in t[1:8]], uni=len(t) > 8 and int(t[8]) != 0)
        elif c == 'SCAN2D' and len(t) >= 6:          # SCAN2D pmin pmax tilt vpan budget [uni]
            pmin, pmax, tilt, vdps, budget = [float(x) for x in t[1:6]]
            self._start_scan(pmin, pmax, tilt, tilt, vdps, 1.0, budget,
                             uni=len(t) > 6 and int(t[6]) != 0, two_d=True)
        elif c == 'STOP':
            for a in self.ax:
                if a.active:
                    stopd = a.v * a.v / (2 * a.acc)
                    a.target = int(a.pos + (stopd if a.v >= 0 else -stopd))
            self.state = self.ST_MOVE
            self.q.put('I,stopped')
        elif c == 'HOME':
            self.state = self.ST_MOVE
            self.ax[0].move_to(0, C.V_FAST)
            self.ax[1].move_to(0, C.V_FAST)
        elif c == 'ZERO':
            self.ax[0].pos = self.ax[1].pos = 0.0
            self.q.put('I,zeroed')
        elif c == 'MOVE' and len(t) >= 3:
            p = max(-C.PAN_LIMIT, min(C.PAN_LIMIT, float(t[1])))
            ti = max(C.TILT_MIN, min(C.TILT_MAX, float(t[2])))
            self.state = self.ST_MOVE
            self.ax[0].move_to(round(p * C.SPD), C.V_FAST)
            self.ax[1].move_to(round(ti * C.SPD), C.V_FAST)
        elif c == 'BUDGET' and len(t) >= 2:
            self.budget = max(0.02, min(0.2, float(t[1]) * 1e-6))
        elif c in ('INV', 'PING'):
            self.q.put('I,pong laser=ok (SIMULATION)')

    def _start_scan(self, pmin, pmax, tmin, tmax, vdps, res, budget, uni=False, two_d=False):
        pmin, pmax = max(pmin, -C.PAN_LIMIT), min(pmax, C.PAN_LIMIT)
        tmin, tmax = max(tmin, C.TILT_MIN), min(tmax, C.TILT_MAX)
        if pmax <= pmin or (not two_d and tmax <= tmin) or res <= 0:
            self.q.put('E,bad scan args')
            return
        self.uni = uni
        self.two_d = two_d
        self.vpan = min(max(vdps * C.SPD, 5.0), C.V_MAX_STEPS)
        self.pmin, self.pmax = scan_extent(pmin, pmax, self.vpan)
        self.tmax = round(tmax * C.SPD)
        tsweep = line_time(self.pmax - self.pmin, self.vpan, uni)
        self.vtilt = 120.0 if two_d else res * C.SPD / tsweep
        self.budget = max(0.02, min(0.2, budget * 1e-6))
        self.ax[0].move_to(self.pmin, C.V_FAST)
        self.ax[1].move_to(round(tmin * C.SPD) - round(C.BACKLASH_DEG * C.SPD), C.V_FAST)
        self.state = self.ST_PREP
        self.line = 0
        self.q.put('I,scan uni=%d 2d=%d vpan=%.1f vtilt=%.3f tsweep=%.2f' % (uni, two_d, self.vpan, self.vtilt, tsweep))

    # ----------------------------------------------------------- loop
    def _planner(self, dt):
        a0, a1 = self.ax
        if self.state == self.ST_PREP and not a0.active and not a1.active:
            a1.move_to(self.tmax, self.vtilt)
            a0.move_to(self.pmax, self.vpan)
            self.sweep = 1
            self.bad = True
            self.state = self.ST_RUN
        elif self.state == self.ST_RUN:
            if not self.two_d and not a1.active:      # 2D keeps going until STOP
                self.state = self.ST_FINISH
                a0.move_to(0, C.V_FAST)
                a1.move_to(0, C.V_FAST)
            elif not a0.active:
                self.sweep = -self.sweep
                if not self.uni:
                    self.line += 1
                    a0.move_to(self.pmax if self.sweep > 0 else self.pmin, self.vpan)
                elif self.sweep < 0:                 # measuring done -> fast return
                    a0.move_to(self.pmin, C.V_FAST)
                else:                                # return done -> measure the next line
                    self.line += 1
                    a0.move_to(self.pmax, self.vpan)
        elif self.state == self.ST_FINISH and not a0.active and not a1.active:
            self.state = self.ST_IDLE
            self.q.put('D')
        elif self.state == self.ST_MOVE and not a0.active and not a1.active:
            self.state = self.ST_IDLE
        a0.plan(dt)
        a1.plan(dt)
        if not self._measuring():
            self.bad = True

    def _measuring(self):
        a0, a1 = self.ax
        tilt_ok = (not a1.active) if self.two_d else a1.cruise
        return (self.state == self.ST_RUN and a0.cruise and tilt_ok
                and (not self.uni or self.sweep > 0))

    def _measure(self, pan_steps, tilt_steps):
        p = math.radians(pan_steps / C.SPD)
        t = math.radians(tilt_steps / C.SPD)
        d = (math.cos(t) * math.cos(p), math.cos(t) * math.sin(p), math.sin(t))
        org = (-C.LASER_UP_M * math.sin(t) * math.cos(p), -C.LASER_UP_M * math.sin(t) * math.sin(p),
               C.LASER_UP_M * math.cos(t))
        r = (self.room.cast(org, d) - C.LASER_OFFSET_M) * 1000.0
        # measurement noise: smaller with a longer budget
        sigma = 2.0 + 0.012 * r * math.sqrt(0.033 / self.budget)
        r += random.gauss(0, sigma)
        if r > C.LASER_MAX_RANGE_MM or random.random() < 0.01:
            return 8190, 4
        return max(0, int(r)), 11

    def _loop(self):
        dt = 0.002
        sim_t = 0.0
        next_ready = self.budget
        next_p = 0.0
        last = [0.0, 0.0]
        wall0 = time.perf_counter()
        while self._run:
            while not self.cmdq.empty():
                self._handle(self.cmdq.get())
            self._planner(dt)
            for a in self.ax:
                a.step(dt)
            sim_t += dt
            if sim_t >= next_ready:
                now = [round(self.ax[0].pos), round(self.ax[1].pos)]
                mid = ((last[0] + now[0]) / 2, (last[1] + now[1]) / 2)
                mm, st = self._measure(*mid)
                valid = not self.bad
                self.bad = not self._measuring()
                if valid:
                    self.q.put('S,%d,%d,%d,%d,%d' % (self.line, last[0] + now[0], last[1] + now[1], mm, st))
                else:
                    self.q.put('R,%d,%d' % (mm, st))
                last = now
                next_ready = sim_t + self.budget + 0.0006
            if sim_t >= next_p:
                next_p = sim_t + 0.05
                self.q.put('P,%d,%d,%d,%d' % (round(self.ax[0].pos), round(self.ax[1].pos), self.state, self.line))
                self.q.put('T,%d' % int((self.budget + 0.0006) * 1e6))
            # real-time sync (speed multiplier)
            target_wall = wall0 + sim_t / self.speed
            lag = target_wall - time.perf_counter()
            if lag > 0:
                time.sleep(lag)
            elif lag < -0.5:
                wall0 -= lag  # resync if it falls too far behind
