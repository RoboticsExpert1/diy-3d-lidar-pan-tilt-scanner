# -*- coding: utf-8 -*-
"""Spherical coordinates -> point cloud -> live triangle mesh (STL).

Joining the raw points as vertices does not work: the distance noise (a few cm) is
much larger than the point spacing (a few mm), so faces stand up like needles. Instead we keep a (pan, tilt) angle grid and place
each vertex at the median distance of the 3x3 cells around a grid node, then split the grid into triangles.
Only grid nodes that received new points are recomputed, so the mesh updates live during a scan.
"""
import math
import struct

import numpy as np

import config as C


def spherical_to_xyz(r, pan_deg, tilt_deg):
    """r[m], pan (azimuth, + = left), tilt (elevation, + = up) -> base frame [m]. Includes the sensor's upper arm (LASER_UP_M).

    Accepts both scalars and numpy arrays.
    """
    p, t = np.radians(pan_deg), np.radians(tilt_deg)
    h = C.LASER_UP_M
    fwd = r * np.cos(t) - h * np.sin(t)              # horizontal distance (looking down moves the arm forward)
    return (C.O_BASE[0] + fwd * np.cos(p),
            C.O_BASE[1] + fwd * np.sin(p),
            C.O_BASE[2] + r * np.sin(t) + h * np.cos(t))


class ScanMap:
    def __init__(self, res_deg=1.0):
        self.clear(res_deg)

    def clear(self, res_deg=1.0):
        self.res = res_deg
        self.cell = max(res_deg, C.MAP_CELL_DEG)     # grid spacing [deg]
        self.lines = {}        # line -> [(pan, r, x, y, z)]  raw samples
        self.count = 0
        self.rejected = 0
        self._bins = {}        # (i, j) -> [r, ...]
        self._nodes = {}       # (i, j) -> median r
        self._dirty = set()
        self._tris = np.zeros((0, 3, 3), dtype=np.float32)

    def add(self, line, pan_deg, tilt_deg, mm, status):
        if status != 11 or not C.LASER_MIN_RANGE_MM <= mm <= C.LASER_MAX_RANGE_MM:
            self.rejected += 1
            return None
        r = mm / 1000.0 + C.LASER_OFFSET_M      # distance from O (axis intersection)
        xyz = tuple(float(v) for v in spherical_to_xyz(r, pan_deg, tilt_deg))
        if math.hypot(xyz[0], xyz[1]) < C.SELF_RADIUS_M and -0.01 < xyz[2] < C.SELF_TOP_M:
            self.rejected += 1                  # own base
            return None
        self.lines.setdefault(line, []).append((pan_deg, r) + xyz)
        self.count += 1
        i, j = round(pan_deg / self.cell), round(tilt_deg / self.cell)
        self._bins.setdefault((i, j), []).append(r)
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                self._dirty.add((i + di, j + dj))
        return xyz

    # ------------------------------------------------------------- mesh
    def _update_nodes(self):
        b = self._bins
        for i, j in self._dirty:
            # fill a cell only if it has data, or is a one-cell gap with neighbours on both sides (or above and below)
            if not ((i, j) in b or ((i - 1, j) in b and (i + 1, j) in b)
                    or ((i, j - 1) in b and (i, j + 1) in b)):
                continue
            rs = sorted(v for di in (-1, 0, 1) for dj in (-1, 0, 1) for v in b.get((i + di, j + dj), ()))
            n = len(rs)
            self._nodes[(i, j)] = (rs[(n - 1) // 2] + rs[n // 2]) / 2
        self._dirty.clear()

    def triangles(self):
        """(N,3,3) [m]. Triangles are oriented so normals face the scanner."""
        if not self._dirty:
            return self._tris
        self._update_nodes()
        if not self._nodes:
            return self._tris
        ij = np.array(list(self._nodes), dtype=int)
        lo = ij.min(0)
        shape = ij.max(0) - lo + 1
        R = np.full(shape, np.nan)
        R[ij[:, 0] - lo[0], ij[:, 1] - lo[1]] = list(self._nodes.values())
        pan = (np.arange(shape[0]) + lo[0])[:, None] * self.cell * np.ones((1, shape[1]))
        tilt = (np.arange(shape[1]) + lo[1])[None, :] * self.cell * np.ones((shape[0], 1))
        V = np.stack(spherical_to_xyz(R, pan, tilt), axis=-1)

        # cell corners A(i,j) B(i+1,j) C(i+1,j+1) D(i,j+1)
        cut = {'A': (slice(None, -1), slice(None, -1)), 'B': (slice(1, None), slice(None, -1)),
               'C': (slice(1, None), slice(1, None)), 'D': (slice(None, -1), slice(1, None))}
        ok = {k: ~np.isnan(R[s]) for k, s in cut.items()}
        out = []
        for names, need_missing in (('ACB', None), ('ADC', None), ('ADB', 'C'), ('BDC', 'A')):
            use = ok[names[0]] & ok[names[1]] & ok[names[2]]
            if need_missing:
                use &= ~ok[need_missing]
            rs = np.stack([R[cut[k]][use] for k in names], axis=1)
            # no face across a sudden distance jump (object edge).
            # threshold: surfaces tilted up to MAP_MAX_INCIDENCE from the line of sight must stay joined, so it scales with the (diagonal) grid spacing
            slope = math.tan(math.radians(C.MAP_MAX_INCIDENCE)) * math.radians(1.5 * self.cell)
            keep = np.ptp(rs, axis=1) <= np.maximum(C.MAP_JUMP_MIN_M, slope * rs.min(axis=1))
            out.append(np.stack([V[cut[k]][use][keep] for k in names], axis=1))
        tris = np.concatenate(out).astype(np.float32)
        n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
        flip = np.einsum('ij,ij->i', n, np.array(C.O_BASE, dtype=np.float32) - tris[:, 0]) < 0
        tris[flip] = tris[flip][:, [0, 2, 1]]
        self._tris = tris
        return tris

    def points(self):
        pts = [p[2:5] for k in self.lines for p in self.lines[k]]
        return np.array(pts, dtype=np.float32).reshape(-1, 3)

    # ------------------------------------------------------------- save
    def save_stl(self, path):
        """Binary STL in mm. Returns the triangle count."""
        tris = self.triangles() * 1000.0
        n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
        ln = np.linalg.norm(n, axis=1, keepdims=True)
        n = n / np.where(ln == 0, 1, ln)
        rec = np.zeros(len(tris), dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
        rec['n'] = n
        rec['v'] = tris
        with open(path, 'wb') as f:
            f.write(b'PanTiltLidar scan (mm)'.ljust(80, b' '))
            f.write(struct.pack('<I', len(tris)))
            f.write(rec.tobytes())
        return len(tris)

    def save_xyz(self, path):
        """Point cloud as text, in mm."""
        pts = self.points() * 1000.0
        np.savetxt(path, pts, fmt='%.1f')
        return len(pts)
