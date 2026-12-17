#!/usr/bin/env python3
"""Sinks the raised road markings in Silverstone's cooked asphalt collision mesh.

The source model draws its lines and painted markings as separate quads that sit
0.9-2.1 cm above the asphalt. CARLA's wheel raycasts hit them like small speed
bumps, and at racing speed one crossing unloads a rear wheel to ~160 N. This
script edits the PhysX triangle mesh cooked into Object_68_001.uexp in place:
every island that lies fully over the road surface is lowered to `SINK_M` below
it. The render mesh is left alone, so the markings stay visible. A backup of the
original file is written once, outside Content/, and a second run changes
nothing because sunk islands no longer sit above the road.

Usage: flatten_silverstone_markings.py [--dry-run] [carla_root]
"""
import shutil
import struct
import sys
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

MESH = 'CarlaUE4/Content/Carla/Maps/silverstone/silverstone/Meshes/Object_68_001.uexp'
UP_AXIS, UP_SIGN = 1, -1  # world up is local -Y (glTF Y-up import rolled 90 deg)
MAX_RAISE_CM = 5.0
SINK_M = 0.01


def read_trimesh(buf):
    """Returns the vertex offset, vertices (cm, local frame) and triangles of the cooked PhysX mesh."""
    at = buf.find(b'NXS\x01MESH')
    if at < 0 or buf.find(b'NXS\x01MESH', at + 1) >= 0:
        sys.exit('error: expected exactly one cooked PhysX mesh')
    version, _midphase, flags, nv, nt = struct.unpack_from('<5I', buf, at + 8)
    if version != 14:
        sys.exit(f'error: PhysX mesh version {version}, this script reads 14')
    vo = at + 28
    verts = np.frombuffer(buf, '<f4', nv * 3, vo).reshape(-1, 3).astype(np.float64)
    itype = '<u1' if flags & 4 else '<u2' if flags & 8 else '<u4'
    tris = np.frombuffer(buf, itype, nt * 3, vo + nv * 12).reshape(-1, 3).astype(np.int64)
    return vo, verts, tris


def surface_below(tris_xyh, points):
    """Highest triangle height at or below each point, NaN where nothing lies beneath."""
    centre = tris_xyh[:, :, :2].mean(1)
    reach = np.linalg.norm(tris_xyh[:, :, :2] - centre[:, None], axis=2).max()
    tree = cKDTree(centre)
    out = np.full(len(points), np.nan)
    for i, p in enumerate(points):
        for k in tree.query_ball_point(p[:2], reach):
            a, b, c = tris_xyh[k]
            d = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
            if abs(d) < 1e-9:
                continue
            l1 = ((b[1] - c[1]) * (p[0] - c[0]) + (c[0] - b[0]) * (p[1] - c[1])) / d
            l2 = ((c[1] - a[1]) * (p[0] - c[0]) + (a[0] - c[0]) * (p[1] - c[1])) / d
            l3 = 1 - l1 - l2
            if min(l1, l2, l3) < -1e-6:
                continue
            h = l1 * a[2] + l2 * b[2] + l3 * c[2]
            if h <= p[2] + 0.05 and not out[i] >= h:
                out[i] = h
    return out


def main():
    args = [a for a in sys.argv[1:] if a != '--dry-run']
    dry = '--dry-run' in sys.argv
    root = Path(args[0] if args else Path(__file__).resolve().parents[2] / 'ASU_RT_Carla')
    path = root / MESH
    buf = bytearray(path.read_bytes())
    vo, v, t = read_trimesh(buf)

    # Horizontal axes first, then height in cm pointing up.
    hor = [a for a in range(3) if a != UP_AXIS]
    xyh = np.c_[v[:, hor], UP_SIGN * v[:, UP_AXIS]]
    n = len(v)
    edges = np.r_[t[:, 0], t[:, 1], t[:, 2]], np.r_[t[:, 1], t[:, 2], t[:, 0]]
    graph = coo_matrix((np.ones(len(edges[0])), edges), shape=(n, n))
    label = connected_components(graph, directed=False)[1]
    tri_label = label[t[:, 0]]
    main_island = np.bincount(tri_label).argmax()

    lowered, moved = 0, np.zeros(n, bool)
    for comp in np.unique(tri_label):
        if comp == main_island:
            continue
        vi = np.where(label == comp)[0]
        below = surface_below(xyh[t[tri_label != comp]], xyh[vi])
        raise_cm = xyh[vi, 2] - below
        if np.isnan(raise_cm).any() or raise_cm.min() <= 0 or raise_cm.max() > MAX_RAISE_CM:
            continue
        xyh[vi, 2] = below - SINK_M * 100
        moved[vi] = True
        lowered += 1

    new_up = UP_SIGN * xyh[moved, 2]
    drop = np.abs(new_up - v[moved, UP_AXIS]).max() if lowered else 0.0
    print(f'{path.name}: {lowered} raised islands, {moved.sum()} vertices, largest drop {drop:.1f} cm')
    if dry or not lowered:
        return
    v[moved, UP_AXIS] = new_up
    backup = Path(__file__).resolve().parents[2] / 'map_backups' / path.name
    if not backup.exists():
        backup.parent.mkdir(exist_ok=True)
        shutil.copy2(path, backup)
        print(f'backup: {backup}')
    buf[vo:vo + n * 12] = v.astype('<f4').tobytes()
    path.write_bytes(buf)
    print('patched; restart CARLA to load it')


if __name__ == '__main__':
    main()
