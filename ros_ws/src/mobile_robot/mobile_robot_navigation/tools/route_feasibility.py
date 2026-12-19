#!/usr/bin/env python3
"""정해 둔 길(areas.yaml routes)을 우리 몸으로 지나갈 수 있는지 오프라인으로 봄 (12-17 밤 D151).

Smac Hybrid-A* 를 흉내 낸 작은 탐색: 상태 (x, y, 방향 5°), 한 걸음 = 직진 10 cm 또는 반경 R 원호 15°,
몸 사각형(축 앞 0.12·뒤 0.52, 폭 ±0.29, +여유) 안 2.5 cm 점이 맵의 막힌·모르는 칸에 닿으면 안 됨.
경유점 방향 = 다음 점 쪽 (go_area through_poses 와 같음). 출발 home = 오픈암 언도킹 뒤 출구.

  python3 tools/route_feasibility.py                 # 전진만, R 0.20, 여유 0.03 (nav2_params_smac.yaml 과 같음)
  python3 tools/route_feasibility.py --radius 0.35   # 문 길 실패 (12-17 밤 확인)
  python3 tools/route_feasibility.py --reverse       # 후진 허용 (REEDS_SHEPP 흉내)
결과는 '이 맵·이 몸이면 길이 있는가' 만 말함 — Nav2 가 실제로 그 길을 찾는지·따라가는지는 실기로 봐야 함. 몇 분 걸림.
"""
import argparse
import heapq
import math
import os
import re

import numpy as np
import yaml

PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')


def load_map(path_yaml):
    m = yaml.safe_load(open(path_yaml))
    raw = open(os.path.join(os.path.dirname(path_yaml), m['image']), 'rb').read()
    h = re.match(rb'P5\s+(?:#.*\s+)*(\d+)\s+(\d+)\s+(\d+)\s', raw)
    w, hh, _ = map(int, h.groups())
    img = np.frombuffer(raw[h.end():], np.uint8)[:w * hh].reshape(hh, w)
    grid = np.flipud(img < 250).T          # [ix, iy], 막힘 + 모름 = True
    return grid, m['origin'][0], m['origin'][1], m['resolution']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--radius', type=float, default=0.20)
    ap.add_argument('--margin', type=float, default=0.03)
    ap.add_argument('--reverse', action='store_true')
    ap.add_argument('--max-nodes', type=int, default=150000)
    a = ap.parse_args()
    areas = yaml.safe_load(open(os.path.join(PKG, 'config', 'areas.yaml')))
    grid, ox, oy, res = load_map(os.path.join(PKG, 'maps', areas['map'] + '.yaml'))
    W, H = grid.shape
    xs = np.arange(-0.52 - a.margin, 0.12 + a.margin + 1e-9, 0.025)
    ys = np.arange(-0.29 - a.margin, 0.29 + a.margin + 1e-9, 0.025)
    PX, PY = (v.ravel() for v in np.meshgrid(xs, ys))
    nb, dth = 72, 2 * math.pi / 72

    def collide(x, y, th):
        c, s = math.cos(th), math.sin(th)
        ix = np.floor((x + c * PX - s * PY - ox) / res).astype(int)
        iy = np.floor((y + s * PX + c * PY - oy) / res).astype(int)
        if ix.min() < 0 or iy.min() < 0 or ix.max() >= W or iy.max() >= H:
            return True
        return bool(grid[ix, iy].any())

    arc = a.radius * 3 * dth
    prims = [(0.10, 0), (arc, 3), (arc, -3)]
    if a.reverse:
        prims += [(-0.10, 0), (-arc, -3), (-arc, 3)]

    def step(x, y, t, ds, dk):
        if dk == 0:
            return x + ds * math.cos(t), y + ds * math.sin(t), t
        d, r = dk * dth, a.radius * (1 if dk > 0 else -1)
        return x + r * (math.sin(t + d) - math.sin(t)), y - r * (math.cos(t + d) - math.cos(t)), t + d

    def plan(s, g):
        if collide(*s):
            return 'start collides'
        if collide(*g):
            return 'goal collides'
        key = lambda x, y, t: (round((x - ox) / res), round((y - oy) / res), round(t / dth) % nb)
        hd = lambda x, y: math.hypot(g[0] - x, g[1] - y)
        op, seen, n = [(hd(s[0], s[1]), 0.0, s)], {key(*s): 0.0}, 0
        while op and n < a.max_nodes:
            _, gc, (x, y, t) = heapq.heappop(op)
            n += 1
            if hd(x, y) < 0.15 and abs(math.atan2(math.sin(t - g[2]), math.cos(t - g[2]))) < 0.3:
                return 'OK'
            for ds, dk in prims:
                nx, ny, nt = step(x, y, t, ds, dk)
                mx, my, mt = step(x, y, t, ds / 2, dk / 2) if dk else step(x, y, t, ds / 2, 0)
                if collide(mx, my, mt) or collide(nx, ny, nt):
                    continue
                k = key(nx, ny, nt)
                c = gc + abs(ds) * (1.0 if dk == 0 else 1.2) * (2.0 if ds < 0 else 1.0)
                if seen.get(k, 1e9) <= c:
                    continue
                seen[k] = c
                heapq.heappush(op, (c + hd(nx, ny), c, (nx, ny, nt)))
        return 'FAIL'

    nodes = dict(areas['nodes'])
    nodes['home'] = {'x': 1.45, 'y': -4.60, 'yaw': math.pi}   # 오픈암 언도킹 뒤 출구 (12-17 22:02 실기 amcl)
    bad = 0
    for key_, vias in areas['routes'].items():
        fr, to = key_.split('>')
        tgt = nodes[to].get('pre') or to
        pts = [nodes[fr]] + [nodes[v] for v in vias] + [nodes[tgt]]
        poses = []
        for i, p in enumerate(pts):
            yaw = p.get('yaw')
            if yaw is None or 0 < i < len(pts) - 1:
                yaw = math.atan2(pts[i + 1]['y'] - p['y'], pts[i + 1]['x'] - p['x'])
            poses.append((p['x'], p['y'], yaw))
        res_ = []
        for s, g in zip(poses, poses[1:]):
            res_.append(plan(s, g))
            if res_[-1] != 'OK':
                bad += 1
                break
        print(f'{key_:22s} {vias} -> {res_}', flush=True)
    print('모두 됨' if bad == 0 else f'안 되는 길 {bad}개')
    return 1 if bad else 0


if __name__ == '__main__':
    raise SystemExit(main())
