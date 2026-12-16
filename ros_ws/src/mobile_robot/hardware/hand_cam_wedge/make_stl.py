"""hinge_wedge.scad 와 같은 모양을 파이썬(manifold3d)으로 만들어 STL 로 (OpenSCAD 없이). 각도별로 몇 개."""
import math
import sys

import numpy as np
import trimesh
from manifold3d import CrossSection, JoinType, Manifold


def wedge(angle=45, width=34, leg=32, hinge_r=4.5, clear=1.2, tie_w=5.2, tie_h=2.4, tie_in=2.2, tie_holes=False, frame=3.0):
    a = math.radians(angle)
    tri = CrossSection([[(0, 0), (leg, 0), (leg * math.cos(a), leg * math.sin(a))]])
    body = tri.extrude(width)
    if frame > 0:   # 속 비우기 (12-10: 빨리·필라멘트 적게): 세 변만 frame 두께로 남기고 가운데를 뚫음
        inner = tri.offset(-frame, join_type=JoinType.Miter)
        body = body - inner.extrude(width + 2).translate((0, 0, -1))
    hole = Manifold.cylinder(width + 2, hinge_r + clear, hinge_r + clear, 96).translate((0, 0, -1))
    body = body - hole
    for d in ((leg * 0.47, leg * 0.72) if tie_holes else ()):
        # 아래 판 면(0°): 면 위쪽 tie_in 안쪽
        c = Manifold.cube((tie_w, tie_h, width + 2)).translate((d - tie_w / 2, tie_in, -1))
        body = body - c
        # 위 판 면(angle): 면 아래쪽 tie_in 안쪽 → 0° 에서 만든 뒤 회전 (y 를 음수 쪽으로)
        c2 = Manifold.cube((tie_w, tie_h, width + 2)).translate((d - tie_w / 2, -tie_in - tie_h, -1))
        body = body - c2.rotate((0, 0, angle))
    return body


def save(m, path):
    mesh = m.to_mesh()
    t = trimesh.Trimesh(vertices=np.asarray(mesh.vert_properties)[:, :3], faces=np.asarray(mesh.tri_verts))
    t.export(path)
    return t


if __name__ == '__main__':
    for ang in (45,):
        t = save(wedge(angle=ang), f'hinge_wedge_{ang}deg.stl')
        print(ang, 'watertight', t.is_watertight, 'vol cm3', round(t.volume / 1000, 1), 'bbox', np.round(t.extents, 1))
