# -*- coding: utf-8 -*-
"""Pan-Tilt LiDAR controller.

top left   : URDF model (synced with the real device)
bottom left: connect / start / stop / speed / resolution
right      : live 3D map (STL faces + points)

    python app.py              # GUI
    python app.py --sim        # connect to the simulator right away
"""
import argparse
import math
import os
import queue
import sys
import time

import numpy as np
import pyqtgraph as pg
import pyqtgraph.opengl as gl
from PySide6 import QtCore, QtGui, QtWidgets

import config as C
import device
from scanmap import ScanMap, spherical_to_xyz
from urdf_model import Robot

SIM = 'Simulation'
STATE_NAMES = ['Idle', 'To start', 'Scanning', 'Homing', 'Moving']
BUDGET_OVERHEAD = 0.0006      # measurement period = budget + processing time
SWEEPS_2D = 4                 # number of recent sweeps kept on screen in 2D mode


def qmat(T):
    return QtGui.QMatrix4x4(*[float(v) for v in np.asarray(T).reshape(16)])


def resolution_limits(speed_dps):
    """Resolution range for a speed: angle step = speed x laser measurement period."""
    lo = max(C.STEP_DEG, speed_dps * (C.LASER_T_MIN + BUDGET_OVERHEAD))
    hi = speed_dps * (C.LASER_T_MAX + BUDGET_OVERHEAD)
    return lo, hi


def height_colors(z, alpha=1.0):
    """Colour by height (blue -> green -> red)."""
    t = np.clip((z + 0.65) / 1.8, 0, 1)
    c = np.ones((len(z), 4), dtype=np.float32)
    c[:, 0] = np.clip(1.6 * t - 0.4, 0.1, 1)
    c[:, 1] = np.clip(1.4 - np.abs(t - 0.5) * 2.2, 0.15, 1)
    c[:, 2] = np.clip(1.2 - 1.8 * t, 0.1, 1)
    c[:, 3] = alpha
    return c


LIGHT = np.array([0.45, -0.35, 0.82], dtype=np.float32) / np.linalg.norm([0.45, -0.35, 0.82])


def shade(tris, rgba):
    """Face colours shaded from the face normal and light direction (two-sided lighting)."""
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    ln = np.linalg.norm(n, axis=1)
    k = np.abs(n @ LIGHT) / np.where(ln == 0, 1, ln)
    c = np.array(rgba, dtype=np.float32) * np.ones((len(tris), 1), np.float32)
    c[:, :3] *= (0.38 + 0.62 * k)[:, None]
    return c


def add_legend(view, html):
    """Legend text overlaid at the top left of a 3D view."""
    lab = QtWidgets.QLabel(html, view)
    lab.setStyleSheet('QLabel{color:#c8ccd4;background:rgba(0,0,0,110);padding:4px 7px;'
                      'border-radius:3px;font-size:12px}')
    lab.setAttribute(QtCore.Qt.WA_TransparentForMouseEvents)
    lab.move(8, 8)
    lab.adjustSize()
    return lab


class ModelView(gl.GLViewWidget):
    """URDF model + laser beam."""

    def __init__(self):
        super().__init__()
        self.setBackgroundColor('#20242b')
        self.opts['center'] = pg.Vector(-0.01, 0, 0.085)
        self.setCameraPosition(distance=0.30, elevation=18, azimuth=-60)
        grid = gl.GLGridItem()
        grid.setSize(0.4, 0.4)
        grid.setSpacing(0.02, 0.02)
        grid.setColor((255, 255, 255, 40))
        self.addItem(grid)
        add_legend(self, '1 grid cell = 2 cm')
        self.robot = Robot(C.URDF_PATH)
        self.link_items = {}
        for link in self.robot.links:
            v = self.robot.mesh(link)
            if v is None:
                continue
            tris = v.reshape(-1, 3, 3)
            fc = shade(tris, self.robot.links[link]['rgba'])
            md = gl.MeshData(vertexes=np.ascontiguousarray(tris),
                             vertexColors=np.ascontiguousarray(np.repeat(fc[:, None, :], 3, axis=1)))
            item = gl.GLMeshItem(meshdata=md, smooth=False)
            self.addItem(item)
            self.link_items[link] = item
        self.beam = gl.GLLinePlotItem(color=(1.0, 0.15, 0.15, 1.0), width=2, antialias=True)
        self.addItem(self.beam)
        self.set_pose(0, 0, None)

    def set_pose(self, pan_deg, tilt_deg, mm):
        fk = self.robot.fk({'pan_joint': math.radians(pan_deg), 'tilt_joint': math.radians(tilt_deg)})
        for link, item in self.link_items.items():
            item.setTransform(qmat(fk[link]))
        T = fk['laser_link']
        length = 0.25 if mm is None or mm > C.LASER_MAX_RANGE_MM else mm / 1000.0
        p0 = T[:3, 3]
        self.beam.setData(pos=np.array([p0, p0 + T[:3, 0] * length], dtype=np.float32))


class MapView(gl.GLViewWidget):
    def __init__(self):
        super().__init__()
        self.setBackgroundColor('#101318')
        self.setCameraPosition(distance=4.5, elevation=35, azimuth=-130)
        grid = gl.GLGridItem()
        grid.setSize(4, 4)
        grid.setSpacing(0.25, 0.25)
        grid.setColor((255, 255, 255, 35))
        grid.translate(0, 0, -0.02)
        self.addItem(grid)
        major = gl.GLGridItem()                     # thick line every 1 m
        major.setSize(4, 4)
        major.setSpacing(1, 1)
        major.setColor((255, 255, 255, 90))
        major.translate(0, 0, -0.019)
        self.addItem(major)
        axis = gl.GLAxisItem()
        axis.setSize(0.25, 0.25, 0.25)
        self.addItem(axis)
        # distance ticks every 0.5 m along the X (front) and Y (left) axes
        font = QtGui.QFont('Malgun Gothic', 9)
        for d in (0.5, 1.0, 1.5, 2.0):
            txt = ('%g m' % d) if d >= 1 else '50 cm'
            for pos, col in (((d, 0.03, 0), (150, 170, 255, 220)), ((0.03, d, 0), (255, 240, 120, 220))):
                self.addItem(gl.GLTextItem(pos=pos, text=txt, color=col, font=font))
        add_legend(self, '1 grid cell = 25 cm &nbsp;·&nbsp; thick line 1 m &nbsp;·&nbsp; total 4 × 4 m<br>'
                         '<span style="color:#7f9cff">■</span> X front &nbsp;'
                         '<span style="color:#ffe26a">■</span> Y left &nbsp;'
                         '<span style="color:#6be27a">■</span> Z up &nbsp;(axis length 25 cm, origin = scanner bottom)')
        self.mesh = gl.GLMeshItem(smooth=False, drawEdges=False)
        self.mesh.setVisible(False)
        self.addItem(self.mesh)
        self.scatter = gl.GLScatterPlotItem(size=3, pxMode=True)
        self.scatter.setGLOptions('translucent')
        self.scatter.setVisible(False)
        self.addItem(self.scatter)

    def view_top(self, on):
        """2D mode looks down from above (like a robot-vacuum map)."""
        if on:
            self.setCameraPosition(distance=5.0, elevation=89, azimuth=-90)
        else:
            self.setCameraPosition(distance=4.5, elevation=35, azimuth=-130)

    def update_2d(self, sweeps):
        """sweeps: oldest -> newest [(N,3) arrays]. The newest sweep is a bright orange line + points, older ones fade."""
        self.mesh.setVisible(False)
        if not hasattr(self, 'line2d'):
            self.line2d = gl.GLLinePlotItem(width=2, antialias=True, mode='lines')
            self.line2d.setGLOptions('translucent')
            self.addItem(self.line2d)
        if not sweeps:
            self.scatter.setVisible(False)
            self.line2d.setVisible(False)
            return 0
        k = len(sweeps)
        pts, cols = [], []
        for j, sw in enumerate(sweeps):
            a = 0.18 + 0.82 * (j + 1) / k                  # newer = stronger
            c = (1.0, 0.55, 0.15, a) if j == k - 1 else (0.45, 0.65, 1.0, a * 0.7)
            pts.append(sw)
            cols.append(np.tile(np.array(c, np.float32), (len(sw), 1)))
        P = np.concatenate(pts).astype(np.float32)
        self.scatter.setData(pos=P, color=np.concatenate(cols), size=4)
        self.scatter.setVisible(True)
        last = sweeps[-1]
        o = last[np.argsort(np.arctan2(last[:, 1], last[:, 0]))]
        if len(o) > 1:
            # join only neighbouring points: a gap over 12 cm is a different object, so break the line
            ok = np.linalg.norm(np.diff(o[:, :2], axis=0), axis=1) < 0.12
            seg = np.stack([o[:-1][ok], o[1:][ok]], axis=1).reshape(-1, 3)
            self.line2d.setVisible(len(seg) > 0)
            if len(seg):
                self.line2d.setData(pos=seg.astype(np.float32), color=(1.0, 0.6, 0.2, 0.9))
        else:
            self.line2d.setVisible(False)
        return len(P)

    def update_map(self, smap, show_mesh, show_points):
        if hasattr(self, 'line2d'):
            self.line2d.setVisible(False)
        tris = smap.triangles() if show_mesh else np.zeros((0, 3, 3), np.float32)
        if len(tris):
            colors = shade(tris, (1, 1, 1, 1)) * height_colors(tris[:, :, 2].mean(axis=1))
            # pyqtgraph sometimes keeps the old colours after setMeshData, so create a new item
            self.removeItem(self.mesh)
            vcol = np.ascontiguousarray(np.repeat(colors[:, None, :], 3, axis=1), dtype=np.float32)
            self.mesh = gl.GLMeshItem(meshdata=gl.MeshData(vertexes=np.ascontiguousarray(tris),
                                                           vertexColors=vcol),
                                      smooth=False, drawEdges=False)
            self.addItem(self.mesh)
        self.mesh.setVisible(len(tris) > 0)
        pts = smap.points() if show_points else np.zeros((0, 3), np.float32)
        if len(pts):
            if len(tris):   # with faces shown, draw points small and dark (so they do not hide the faces)
                color = np.tile(np.array([0.05, 0.05, 0.08, 0.6], np.float32), (len(pts), 1))
                self.scatter.setData(pos=pts, color=color, size=1.5)
            else:
                self.scatter.setData(pos=pts, color=height_colors(pts[:, 2]), size=3)
        self.scatter.setVisible(len(pts) > 0)
        return len(tris)


class Main(QtWidgets.QMainWindow):
    def __init__(self, simspeed=1.0):
        super().__init__()
        self.setWindowTitle('Pan-Tilt LiDAR 3D Mapper')
        self.resize(1440, 860)
        self.dev = None
        self.simspeed = simspeed
        self.smap = ScanMap()
        self.pan = self.tilt = 0.0
        self.mm = None
        self.state = 0
        self.line = 0
        self.laser_period = None
        self.scanning = False
        self.map_dirty = False
        self.last_draw = 0.0
        self.draw_cost = 0.0
        self.t_start = 0.0
        self.total_est = 0.0
        self.n_tris = 0
        self.mode2d = False          # is the current scan in 2D mode
        self.sweeps2d = {}           # line -> [xyz, ...]  (2D mode, only the last few kept)
        self.last_rx = 0.0
        self._build_ui()
        self._update_limits()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(30)

    # ------------------------------------------------------------- UI
    def _build_ui(self):
        split = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        self.setCentralWidget(split)

        left = QtWidgets.QWidget()
        lv = QtWidgets.QVBoxLayout(left)
        lv.setContentsMargins(6, 6, 6, 6)
        self.model = ModelView()
        self.model.setMinimumHeight(300)
        lv.addWidget(self.model, 1)

        # connection
        row = QtWidgets.QHBoxLayout()
        self.port = QtWidgets.QComboBox()
        self.btn_refresh = QtWidgets.QPushButton('Refresh')
        self.btn_connect = QtWidgets.QPushButton('Connect')
        row.addWidget(QtWidgets.QLabel('Port'))
        row.addWidget(self.port, 1)
        row.addWidget(self.btn_refresh)
        row.addWidget(self.btn_connect)
        lv.addLayout(row)
        self._refresh_ports()

        # start / stop
        row = QtWidgets.QHBoxLayout()
        self.btn_start = QtWidgets.QPushButton('▶  Start')
        self.btn_stop = QtWidgets.QPushButton('■  Stop')
        self.btn_start.setStyleSheet('QPushButton{background:#2e7d32;color:white;font-size:17px;padding:9px}'
                                     'QPushButton:disabled{background:#55605a;color:#aaa}')
        self.btn_stop.setStyleSheet('QPushButton{background:#c62828;color:white;font-size:17px;padding:9px}'
                                    'QPushButton:disabled{background:#665a5a;color:#aaa}')
        row.addWidget(self.btn_start)
        row.addWidget(self.btn_stop)
        lv.addLayout(row)

        form = QtWidgets.QGridLayout()
        self.speed = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.speed.setRange(int(C.SPEED_MIN_DPS), int(C.SPEED_MAX_DPS))
        self.speed.setValue(20)
        self.lbl_speed = QtWidgets.QLabel()
        form.addWidget(QtWidgets.QLabel('Speed (pan cruise)'), 0, 0)
        form.addWidget(self.speed, 0, 1)
        form.addWidget(self.lbl_speed, 0, 2)
        self.res = QtWidgets.QDoubleSpinBox()
        self.res.setDecimals(2)
        self.res.setSingleStep(0.1)
        self.res.setSuffix(' °')
        self.res.setValue(1.0)
        self.lbl_res = QtWidgets.QLabel()
        form.addWidget(QtWidgets.QLabel('Resolution (point spacing)'), 1, 0)
        form.addWidget(self.res, 1, 1)
        form.addWidget(self.lbl_res, 1, 2)

        def rng(lo, hi, v0, v1):
            a, b = QtWidgets.QSpinBox(), QtWidgets.QSpinBox()
            for s, v in ((a, v0), (b, v1)):
                s.setRange(lo, hi)
                s.setSuffix(' °')
                s.setValue(v)
            h = QtWidgets.QHBoxLayout()
            h.addWidget(a)
            h.addWidget(QtWidgets.QLabel('~'))
            h.addWidget(b)
            return a, b, h

        self.pmin, self.pmax, h1 = rng(-int(C.PAN_LIMIT), int(C.PAN_LIMIT), -90, 90)
        self.tmin, self.tmax, h2 = rng(int(C.TILT_MIN), int(C.TILT_MAX), -60, 45)
        form.addWidget(QtWidgets.QLabel('Pan range'), 2, 0)
        form.addLayout(h1, 2, 1)
        form.addWidget(QtWidgets.QLabel('Tilt range'), 3, 0)
        form.addLayout(h2, 3, 1)
        self.chk_uni = QtWidgets.QCheckBox('One-way scan (measure → only, fast return ←)')
        self.chk_uni.setChecked(True)
        self.chk_uni.setToolTip('Always measures with the same gear flank engaged, so the zigzag between lines caused by '
                                'backlash and measurement lag disappears. Takes about 1.4x longer.')
        form.addWidget(self.chk_uni, 4, 1, 1, 2)
        self.chk_2d = QtWidgets.QCheckBox('2D mode (fixed height · keep sweeping until [Stop])')
        self.chk_2d.setToolTip('Like the 2D LiDAR of a robot vacuum or serving robot: keeps sweeping one height and draws a top-down map. '
                               'Tilt is fixed at the height below and the tilt range is not used.')
        self.tilt2d = QtWidgets.QSpinBox()
        self.tilt2d.setRange(int(C.TILT_MIN), int(C.TILT_MAX))
        self.tilt2d.setSuffix(' °')
        self.tilt2d.setValue(0)
        self.tilt2d.setToolTip('0° = level. Sweeps horizontally at sensor height (about %d cm above the base bottom).' % round(
            (C.O_BASE[2] + C.LASER_UP_M) * 100))
        form.addWidget(self.chk_2d, 5, 1, 1, 2)
        form.addWidget(QtWidgets.QLabel('2D height'), 6, 0)
        form.addWidget(self.tilt2d, 6, 1)
        lv.addLayout(form)

        # zero alignment
        box = QtWidgets.QGroupBox('Zero alignment (28BYJ-48 has no home sensor: point it straight ahead and level, then [Set zero])')
        g = QtWidgets.QGridLayout(box)
        self.jog_buttons = []
        for col, (text, dp, dt) in enumerate([('◀ Left 5°', 5, 0), ('◁ Left 1°', 1, 0), ('Right 1° ▷', -1, 0),
                                              ('Right 5° ▶', -5, 0), ('▲ Up 5°', 0, 5), ('△ Up 1°', 0, 1),
                                              ('Down 1° ▽', 0, -1), ('Down 5° ▼', 0, -5)]):
            b = QtWidgets.QPushButton(text)
            b.clicked.connect(lambda _=False, p=dp, t=dt: self._jog(p, t))
            g.addWidget(b, col // 4, col % 4)
            self.jog_buttons.append(b)
        self.btn_zero = QtWidgets.QPushButton('Set zero')
        self.btn_home = QtWidgets.QPushButton('Go home')
        self.inv_pan = QtWidgets.QCheckBox('Invert pan')
        self.inv_tilt = QtWidgets.QCheckBox('Invert tilt')
        g.addWidget(self.btn_zero, 2, 0)
        g.addWidget(self.btn_home, 2, 1)
        g.addWidget(self.inv_pan, 2, 2)
        g.addWidget(self.inv_tilt, 2, 3)
        self.jog_buttons += [self.btn_zero, self.btn_home]
        lv.addWidget(box)

        self.status = QtWidgets.QLabel()
        self.status.setWordWrap(True)
        self.status.setStyleSheet('font-family:Consolas,Malgun Gothic')
        lv.addWidget(self.status)
        self.log = QtWidgets.QLabel('Choose a port and press [Connect].')
        self.log.setWordWrap(True)
        lv.addWidget(self.log)

        right = QtWidgets.QWidget()
        rv = QtWidgets.QVBoxLayout(right)
        rv.setContentsMargins(6, 6, 6, 6)
        top = QtWidgets.QHBoxLayout()
        self.chk_mesh = QtWidgets.QCheckBox('STL faces')
        self.chk_mesh.setChecked(True)
        self.chk_points = QtWidgets.QCheckBox('Points')
        self.chk_points.setChecked(True)
        self.btn_clear = QtWidgets.QPushButton('Clear map')
        self.btn_stl = QtWidgets.QPushButton('Save STL')
        self.btn_xyz = QtWidgets.QPushButton('Save point cloud (XYZ)')
        self.lbl_map = QtWidgets.QLabel()
        top.addWidget(self.chk_mesh)
        top.addWidget(self.chk_points)
        top.addWidget(self.lbl_map, 1)
        top.addWidget(self.btn_clear)
        top.addWidget(self.btn_xyz)
        top.addWidget(self.btn_stl)
        rv.addLayout(top)
        self.map = MapView()
        rv.addWidget(self.map, 1)

        split.addWidget(left)
        split.addWidget(right)
        split.setSizes([560, 880])

        self.btn_refresh.clicked.connect(self._refresh_ports)
        self.btn_connect.clicked.connect(self.toggle_connect)
        self.btn_start.clicked.connect(self.start_scan)
        self.btn_stop.clicked.connect(self.stop_scan)
        self.btn_zero.clicked.connect(lambda: self._send('ZERO'))
        self.btn_home.clicked.connect(lambda: self._send('HOME'))
        self.inv_pan.toggled.connect(self._send_inv)
        self.inv_tilt.toggled.connect(self._send_inv)
        self.speed.valueChanged.connect(self._update_limits)
        for w in (self.res, self.pmin, self.pmax, self.tmin, self.tmax):
            w.valueChanged.connect(self._update_labels)
        self.chk_uni.toggled.connect(self._update_labels)
        self.chk_2d.toggled.connect(self._update_labels)
        self.chk_2d.toggled.connect(self._set_enabled)
        self.chk_2d.toggled.connect(lambda on: self.map.view_top(on))
        self.chk_mesh.toggled.connect(self._redraw)
        self.chk_points.toggled.connect(self._redraw)
        self.btn_clear.clicked.connect(self.clear_map)
        self.btn_stl.clicked.connect(lambda: self._save('stl'))
        self.btn_xyz.clicked.connect(lambda: self._save('xyz'))
        self._set_enabled()

    def _refresh_ports(self):
        cur = self.port.currentText()
        self.port.clear()
        ports = device.list_ports()
        self.port.addItems(ports + [SIM])
        if cur in ports + [SIM]:
            self.port.setCurrentText(cur)

    def _update_limits(self):
        v = self.speed.value()
        lo, hi = resolution_limits(v)
        lo, hi = math.ceil(lo * 100) / 100, math.floor(hi * 100) / 100
        self.res.setRange(lo, hi)
        self.lbl_speed.setText('%d °/s' % v)
        self._res_range = (lo, hi)
        self._update_labels()

    def _scan_params(self):
        v = float(self.speed.value())
        res = self.res.value()
        budget = res / v - BUDGET_OVERHEAD
        budget = min(max(budget, C.LASER_T_MIN), C.LASER_T_MAX)
        return v, res, int(budget * 1e6)

    def _update_labels(self, *_):
        v, res, budget = self._scan_params()
        span_t = max(self.tmax.value() - self.tmin.value(), 0) + C.BACKLASH_DEG
        vpan = min(max(v * C.SPD, 5.0), C.V_MAX_STEPS)
        lo, hi = device.scan_extent(self.pmin.value(), self.pmax.value(), vpan)
        t_line = device.line_time(max(hi - lo, 1), vpan, self.chk_uni.isChecked())
        self.total_est = span_t / res * t_line if res > 0 else 0
        if self.chk_2d.isChecked():
            self.total_est = 0
            self.lbl_res.setText('possible %.2f~%.2f°\nmeasure %d ms · one sweep %.1f s' % (
                self._res_range[0], self._res_range[1], budget / 1000, t_line))
            return
        self.lbl_res.setText('possible %.2f~%.2f°\nmeasure %d ms · est. %d min %02d s' % (
            self._res_range[0], self._res_range[1], budget / 1000,
            self.total_est // 60, self.total_est % 60))

    def _set_enabled(self):
        con = self.dev is not None
        self.btn_start.setEnabled(con and not self.scanning)
        self.btn_stop.setEnabled(con)
        for b in self.jog_buttons:
            b.setEnabled(con and not self.scanning)
        for w in (self.speed, self.res, self.pmin, self.pmax, self.tmin, self.tmax, self.chk_uni,
                  self.chk_2d, self.tilt2d):
            w.setEnabled(not self.scanning)
        two_d = self.chk_2d.isChecked()
        for w in (self.tmin, self.tmax):
            w.setEnabled(not self.scanning and not two_d)
        self.tilt2d.setEnabled(not self.scanning and two_d)
        self.btn_connect.setText('Disconnect' if con else 'Connect')
        self.port.setEnabled(not con)

    # ------------------------------------------------------------- device
    def toggle_connect(self):
        if self.dev:
            self._send('STOP')
            self.dev.close()
            self.dev = None
            self.scanning = False
            self.log.setText('Disconnected.')
        else:
            name = self.port.currentText()
            try:
                self.dev = device.SimDevice(self.simspeed) if name == SIM else device.SerialDevice(name)
            except Exception as ex:  # pylint:disable=broad-except
                self.log.setText('Connection failed: %s' % ex)
                return
            self.log.setText('%s connected' % name)
            self.last_rx = time.time()
            if name != SIM:
                # the Uno resets when the port opens, so send the settings a little later
                QtCore.QTimer.singleShot(2500, self._send_inv)
                QtCore.QTimer.singleShot(2600, lambda: self._send('PING'))
        self._set_enabled()

    def _send(self, cmd):
        if self.dev:
            try:
                self.dev.send(cmd)
            except Exception as ex:  # pylint:disable=broad-except
                self.log.setText('Send failed: %s' % ex)

    def _send_inv(self, *_):
        self._send('INV %d %d' % (self.inv_pan.isChecked(), self.inv_tilt.isChecked()))

    def _jog(self, dp, dt):
        # relative to the last target so repeated clicks add up
        now = time.time()
        if now - getattr(self, '_jog_time', 0) > 1.0:
            self._jog_target = [self.pan, self.tilt]
        self._jog_time = now
        self._jog_target[0] += dp
        self._jog_target[1] += dt
        self._send('MOVE %.2f %.2f' % tuple(self._jog_target))

    def start_scan(self):
        if self.chk_2d.isChecked():
            self.start_scan_2d()
            return
        self.mode2d = False
        self.map.view_top(False)
        if self.pmax.value() <= self.pmin.value() or self.tmax.value() <= self.tmin.value():
            self.log.setText('Range: the minimum must be smaller than the maximum.')
            return
        v, res, budget = self._scan_params()
        self.clear_map()
        self.smap.res = res
        self._send('SCAN %d %d %d %d %.2f %.3f %d %d' % (
            self.pmin.value(), self.pmax.value(), self.tmin.value(), self.tmax.value(), v, res, budget,
            self.chk_uni.isChecked()))
        self.scanning = True
        self.t_start = time.time()
        self._set_enabled()

    def start_scan_2d(self):
        if self.pmax.value() <= self.pmin.value():
            self.log.setText('Pan range: the minimum must be smaller than the maximum.')
            return
        v, res, budget = self._scan_params()
        self.clear_map()
        self.mode2d = True
        self.sweeps2d = {}
        self.map.view_top(True)
        self._send('SCAN2D %d %d %d %.2f %d %d' % (
            self.pmin.value(), self.pmax.value(), self.tilt2d.value(), v, budget, self.chk_uni.isChecked()))
        self.scanning = True
        self.t_start = time.time()
        self._set_enabled()
        self.log.setText('2D mode: sweeping continuously at %d°. Move things and the map changes right away. Press [Stop] to finish.'
                         % self.tilt2d.value())

    def stop_scan(self):
        self._send('STOP')
        if self.scanning:
            self.scanning = False
            self.log.setText('Scan stopped. The map so far can still be saved.')
        self._set_enabled()

    # ------------------------------------------------------------- receive
    def _handle(self, line):
        f = line.split(',')
        try:
            if f[0] == 'P':
                self.pan = int(f[1]) / C.SPD
                self.tilt = int(f[2]) / C.SPD
                self.state = int(f[3])
                self.line = int(f[4])
            elif f[0] == 'S':
                self.mm = int(f[4])
                if self.scanning:
                    pan = int(f[2]) / 2 / C.SPD
                    tilt = int(f[3]) / 2 / C.SPD
                    lo, hi = self.pmin.value(), self.pmax.value()
                    # outside the range = margin (below the tilt range the backlash is still being taken up, so the angle is wrong)
                    if self.mode2d:
                        if lo - 0.5 <= pan <= hi + 0.5 and abs(tilt - self.tilt2d.value()) <= 0.5 \
                                and int(f[5]) == 11 and C.LASER_MIN_RANGE_MM <= self.mm <= C.LASER_MAX_RANGE_MM:
                            ln = int(f[1])
                            x, y, z = spherical_to_xyz(self.mm / 1000.0 + C.LASER_OFFSET_M, pan, tilt)
                            self.sweeps2d.setdefault(ln, []).append((x, y, z))
                            for old in [k for k in self.sweeps2d if k < ln - SWEEPS_2D + 1]:
                                del self.sweeps2d[old]
                            self.map_dirty = True
                    elif lo - 0.5 <= pan <= hi + 0.5 and tilt >= self.tmin.value() - 0.5:
                        if self.smap.add(int(f[1]), pan, tilt, self.mm, int(f[5])):
                            self.map_dirty = True
            elif f[0] == 'R':
                self.mm = int(f[1])
            elif f[0] == 'T':
                self.laser_period = int(f[1]) / 1000.0
            elif f[0] == 'D':
                self.scanning = False
                self._set_enabled()
                self._redraw()
                self.log.setText('Scan complete. Press [Save STL].')
            elif f[0] in ('I', 'E'):
                self.log.setText(('Error: ' if f[0] == 'E' else '') + ','.join(f[1:]))
                if f[0] == 'E' and self.state == 0:
                    self.scanning = False
                    self._set_enabled()
        except (ValueError, IndexError):
            pass                 # ignore broken lines

    def _tick(self):
        if self.dev:
            for _ in range(500):
                try:
                    self._handle(self.dev.q.get_nowait())
                    self.last_rx = time.time()
                except queue.Empty:
                    break
            if time.time() - self.last_rx > 4.0:      # a healthy device sends at least 20 lines per second
                self.log.setText('⚠ No data from the Arduino. Press [Disconnect], unplug and replug the USB cable, then connect again.')
        self.model.set_pose(self.pan, self.tilt, self.mm)
        txt = 'state %-8s pan %7.2f°  tilt %6.2f°  dist %s' % (
            STATE_NAMES[self.state] if 0 <= self.state < 5 else '?', self.pan, self.tilt,
            '-' if self.mm is None or self.mm > C.LASER_MAX_RANGE_MM else '%d mm' % self.mm)
        if self.laser_period:
            txt += '  period %.0f ms' % self.laser_period
        if self.scanning and self.mode2d:
            el = time.time() - self.t_start
            txt += '\n2D sweeps %d   elapsed %d:%02d' % (self.line + 1, el // 60, el % 60)
        elif self.scanning:
            el = time.time() - self.t_start
            txt += '\nline %d   elapsed %d:%02d / est. %d:%02d' % (
                self.line, el // 60, el % 60, self.total_est // 60, self.total_est % 60)
        self.status.setText(txt)
        # map refresh: the slower the drawing, the longer the interval
        now = time.time()
        if self.map_dirty and now - self.last_draw > max(0.4, self.draw_cost * 5):
            self._redraw()

    def _redraw(self, *_):
        t0 = time.time()
        if self.mode2d:
            sw = [np.array(self.sweeps2d[k], np.float32) for k in sorted(self.sweeps2d) if self.sweeps2d[k]]
            n = self.map.update_2d(sw)
            self.draw_cost = time.time() - t0
            self.last_draw = time.time()
            self.map_dirty = False
            self.lbl_map.setText('2D map · last %d sweeps · %d points' % (len(sw), n))
            return
        self.n_tris = self.map.update_map(self.smap, self.chk_mesh.isChecked(), self.chk_points.isChecked())
        self.draw_cost = time.time() - t0
        self.last_draw = time.time()
        self.map_dirty = False
        self.lbl_map.setText('points %d   triangles %d   rejected %d' % (self.smap.count, self.n_tris, self.smap.rejected))

    def clear_map(self):
        self.smap.clear(self.res.value())
        self._redraw()

    def _save(self, kind):
        if self.mode2d:
            pts = [p for k in sorted(self.sweeps2d) for p in self.sweeps2d[k]]
            if kind == 'stl' or not pts:
                self.log.setText('2D mode has no faces (STL). Use [Save point cloud (XYZ)] to save the recent sweeps.'
                                 if kind == 'stl' else 'Nothing to save.')
                return
            os.makedirs(C.SCAN_DIR, exist_ok=True)
            default = os.path.join(C.SCAN_DIR, time.strftime('scan2d_%Y%m%d_%H%M%S.xyz'))
            path, _ = QtWidgets.QFileDialog.getSaveFileName(self, 'Save', default, '*.xyz')
            if not path:
                return
            with open(path, 'w', encoding='utf-8') as fp:
                for x, y, z in pts:
                    fp.write('%.1f %.1f %.1f\n' % (x * 1000, y * 1000, z * 1000))
            self.log.setText('Saved: %s (%d points, mm)' % (path, len(pts)))
            return
        if not self.smap.count:
            self.log.setText('Nothing to save.')
            return
        os.makedirs(C.SCAN_DIR, exist_ok=True)
        default = os.path.join(C.SCAN_DIR, time.strftime('scan_%Y%m%d_%H%M%S.') + kind)
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, 'Save', default, '*.' + kind)
        if not path:
            return
        n = self.smap.save_stl(path) if kind == 'stl' else self.smap.save_xyz(path)
        self.log.setText('Saved: %s (%d %s, mm)' % (path, n, 'triangles' if kind == 'stl' else 'points'))

    def closeEvent(self, ev):
        if self.dev:
            self._send('STOP')
            time.sleep(0.05)
            self.dev.close()
        ev.accept()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--sim', action='store_true', help='connect to the simulator right away')
    ap.add_argument('--simspeed', type=float, default=1.0, help='simulation speed multiplier')
    args = ap.parse_args()
    app = QtWidgets.QApplication(sys.argv)
    w = Main(args.simspeed)
    if args.sim:
        w.port.setCurrentText(SIM)
        w.toggle_connect()
    w.show()
    sys.exit(app.exec())


if __name__ == '__main__':
    main()
