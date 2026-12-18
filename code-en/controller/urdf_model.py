# -*- coding: utf-8 -*-
"""Minimal URDF loader + forward kinematics (revolute / fixed / mimic)."""
import math
import os
import struct
import xml.etree.ElementTree as ET

import numpy as np


def load_stl(path):
    """STL -> (N*3, 3) float32 vertices (triangle soup)."""
    with open(path, 'rb') as f:
        data = f.read()
    if len(data) >= 84:
        n = struct.unpack('<I', data[80:84])[0]
        if 84 + n * 50 == len(data):
            rec = np.frombuffer(data[84:], dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
            return rec['v'].reshape(-1, 3).astype(np.float32)
    pts = [list(map(float, ln.split()[1:4])) for ln in data.decode('ascii', 'ignore').splitlines()
           if ln.strip().startswith('vertex')]
    return np.array(pts, dtype=np.float32)


def _xyz(el, attr, default='0 0 0'):
    return np.array([float(v) for v in (el.get(attr, default) if el is not None else default).split()])


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle(axis, a):
    x, y, z = axis / (np.linalg.norm(axis) or 1)
    c, s, C = math.cos(a), math.sin(a), 1 - math.cos(a)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def tf(R=None, t=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if t is not None:
        T[:3, 3] = t
    return T


class Robot:
    def __init__(self, path):
        self.dir = os.path.dirname(path)
        root = ET.parse(path).getroot()
        self.links = {}
        mats = {m.get('name'): m for m in root.findall('material')}
        for ln in root.findall('link'):
            vis = ln.find('visual')
            entry = None
            if vis is not None:
                mesh = vis.find('geometry/mesh')
                if mesh is not None:
                    org = vis.find('origin')
                    scale = _xyz(mesh, 'scale', '1 1 1')
                    rgba = (0.8, 0.8, 0.8, 1.0)
                    mat = vis.find('material')
                    if mat is not None:
                        col = mat.find('color')
                        if col is None and mat.get('name') in mats:
                            col = mats[mat.get('name')].find('color')
                        if col is not None:
                            rgba = tuple(float(v) for v in col.get('rgba').split())
                    entry = {
                        'file': os.path.join(self.dir, mesh.get('filename')),
                        'T': tf(rpy_matrix(*_xyz(org, 'rpy')), _xyz(org, 'xyz')),
                        'scale': scale,
                        'rgba': rgba,
                    }
            self.links[ln.get('name')] = entry
        self.joints = {}
        children = set()
        for j in root.findall('joint'):
            org = j.find('origin')
            mimic = j.find('mimic')
            self.joints[j.get('name')] = {
                'type': j.get('type'),
                'parent': j.find('parent').get('link'),
                'child': j.find('child').get('link'),
                'T': tf(rpy_matrix(*_xyz(org, 'rpy')), _xyz(org, 'xyz')),
                'axis': _xyz(j.find('axis'), 'xyz', '1 0 0'),
                'mimic': (mimic.get('joint'), float(mimic.get('multiplier', 1)), float(mimic.get('offset', 0)))
                if mimic is not None else None,
            }
            children.add(j.get('child'))
        self.root = [n for n in self.links if n not in children][0]

    def mesh(self, link):
        """Vertices in the link frame (triangle soup)."""
        e = self.links.get(link)
        if not e:
            return None
        v = load_stl(e['file']) * e['scale']
        v = (np.c_[v, np.ones(len(v))] @ e['T'].T)[:, :3]
        return v.astype(np.float32)

    def fk(self, q):
        """q: {joint: rad} -> {link: 4x4 world}."""
        out = {self.root: np.eye(4)}
        pending = list(self.joints.items())
        while pending:
            rest = []
            for name, j in pending:
                if j['parent'] not in out:
                    rest.append((name, j))
                    continue
                if j['mimic']:
                    src, mul, off = j['mimic']
                    a = q.get(src, 0.0) * mul + off
                else:
                    a = q.get(name, 0.0)
                T = out[j['parent']] @ j['T']
                if j['type'] in ('revolute', 'continuous'):
                    T = T @ tf(axis_angle(j['axis'], a))
                elif j['type'] == 'prismatic':
                    T = T @ tf(t=j['axis'] * a)
                out[j['child']] = T
            if len(rest) == len(pending):
                break
            pending = rest
        return out
