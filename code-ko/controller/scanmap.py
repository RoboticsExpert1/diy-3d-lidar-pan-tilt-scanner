# -*- coding: utf-8 -*-
"""구면좌표 -> 점군 -> 실시간 삼각망(STL).

측정점을 그대로 꼭짓점으로 이으면 안 된다: 점 간격(수 mm)보다 거리 잡음(수 cm)이
훨씬 커서 면이 바늘처럼 선다. 대신 (팬, 틸트) 각도 격자를 두고, 격자점 주변 3x3 칸의
거리 중앙값으로 꼭짓점을 놓은 뒤 격자를 삼각형으로 나눈다.
새 점이 들어온 격자점만 다시 계산하므로 스캔 중에 실시간으로 갱신할 수 있다.
"""
import math
import struct

import numpy as np

import config as C


def spherical_to_xyz(r, pan_deg, tilt_deg):
    """r[m], 팬(방위각, +왼쪽), 틸트(고도각, +위) -> base 좌표 [m]. 센서의 위쪽 팔(LASER_UP_M) 보정 포함.

    스칼라와 numpy 배열 모두 받는다.
    """
    p, t = np.radians(pan_deg), np.radians(tilt_deg)
    h = C.LASER_UP_M
    fwd = r * np.cos(t) - h * np.sin(t)              # 수평 거리 (아래를 보면 팔이 앞으로 나온다)
    return (C.O_BASE[0] + fwd * np.cos(p),
            C.O_BASE[1] + fwd * np.sin(p),
            C.O_BASE[2] + r * np.sin(t) + h * np.cos(t))


class ScanMap:
    def __init__(self, res_deg=1.0):
        self.clear(res_deg)

    def clear(self, res_deg=1.0):
        self.res = res_deg
        self.cell = max(res_deg, C.MAP_CELL_DEG)     # 격자 간격 [deg]
        self.lines = {}        # line -> [(pan, r, x, y, z)]  원시 측정점
        self.count = 0
        self.rejected = 0
        self._bins = {}        # (i, j) -> [r, ...]
        self._nodes = {}       # (i, j) -> 중앙값 r
        self._dirty = set()
        self._tris = np.zeros((0, 3, 3), dtype=np.float32)

    def add(self, line, pan_deg, tilt_deg, mm, status):
        if status != 11 or not C.LASER_MIN_RANGE_MM <= mm <= C.LASER_MAX_RANGE_MM:
            self.rejected += 1
            return None
        r = mm / 1000.0 + C.LASER_OFFSET_M      # O(축 교점) 기준 거리
        xyz = tuple(float(v) for v in spherical_to_xyz(r, pan_deg, tilt_deg))
        if math.hypot(xyz[0], xyz[1]) < C.SELF_RADIUS_M and -0.01 < xyz[2] < C.SELF_TOP_M:
            self.rejected += 1                  # 자기 베이스
            return None
        self.lines.setdefault(line, []).append((pan_deg, r) + xyz)
        self.count += 1
        i, j = round(pan_deg / self.cell), round(tilt_deg / self.cell)
        self._bins.setdefault((i, j), []).append(r)
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                self._dirty.add((i + di, j + dj))
        return xyz

    # ------------------------------------------------------------- 삼각망
    def _update_nodes(self):
        b = self._bins
        for i, j in self._dirty:
            # 데이터가 있는 칸이거나, 양옆(또는 위아래)이 있는 한 칸짜리 빈틈만 채운다
            if not ((i, j) in b or ((i - 1, j) in b and (i + 1, j) in b)
                    or ((i, j - 1) in b and (i, j + 1) in b)):
                continue
            rs = sorted(v for di in (-1, 0, 1) for dj in (-1, 0, 1) for v in b.get((i + di, j + dj), ()))
            n = len(rs)
            self._nodes[(i, j)] = (rs[(n - 1) // 2] + rs[n // 2]) / 2
        self._dirty.clear()

    def triangles(self):
        """(N,3,3) [m]. 법선이 스캐너를 향하도록 정렬."""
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

        # 칸 네 귀퉁이 A(i,j) B(i+1,j) C(i+1,j+1) D(i,j+1)
        cut = {'A': (slice(None, -1), slice(None, -1)), 'B': (slice(1, None), slice(None, -1)),
               'C': (slice(1, None), slice(1, None)), 'D': (slice(None, -1), slice(1, None))}
        ok = {k: ~np.isnan(R[s]) for k, s in cut.items()}
        out = []
        for names, need_missing in (('ACB', None), ('ADC', None), ('ADB', 'C'), ('BDC', 'A')):
            use = ok[names[0]] & ok[names[1]] & ok[names[2]]
            if need_missing:
                use &= ~ok[need_missing]
            rs = np.stack([R[cut[k]][use] for k in names], axis=1)
            # 거리가 갑자기 튀면(물체 경계) 면을 만들지 않는다.
            # 기준: 시선에서 MAP_MAX_INCIDENCE 까지 비스듬한 면은 이어져야 하므로 격자 간격(대각)에 비례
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

    # ------------------------------------------------------------- 저장
    def save_stl(self, path):
        """바이너리 STL, 단위 mm. 반환: 삼각형 수."""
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
        """점군 텍스트, 단위 mm."""
        pts = self.points() * 1000.0
        np.savetxt(path, pts, fmt='%.1f')
        return len(pts)
