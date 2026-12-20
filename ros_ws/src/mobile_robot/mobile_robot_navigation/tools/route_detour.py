#!/usr/bin/env python3
"""정해 둔 길에서 Nav2(Smac Hybrid) 가 쓸데없이 둘러 갈 구간 찾기 (12-20, 오프라인).

route_feasibility.py 탐색 + 벽 벌점(global costmap inflation 1.0 m·2.5, cost_penalty 3.0 흉내).
구간마다: 직선 거리, 찾은 길 길이(+%), 직선에서 가장 멀리 벗어난 거리, 출발 방향과 목표 방향 차이.
문 쌍(doors)은 실기에서 라이다로 곧게 가므로 '라이다' 로만 표시. 진짜 Nav2 와 똑같진 않음 — 둘러 갈 '후보' 찾기용.
  python3 tools/route_detour.py
"""
import heapq
import math
import os
import sys

import cv2
import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from route_feasibility import PKG, load_map  # noqa: E402

R, MARGIN, NB = 0.20, 0.03, 72
INFL, SCALE, INSCR, PEN = 1.0, 2.5, 0.12, 3.0


def main():
    areas = yaml.safe_load(open(os.path.join(PKG, 'config', 'areas.yaml')))
    grid, ox, oy, res = load_map(os.path.join(PKG, 'maps', areas['map'] + '.yaml'))
    W, H = grid.shape
    dist = cv2.distanceTransform((~grid).astype(np.uint8), cv2.DIST_L2, 5) * res
    cost = np.where(dist > INFL, 0.0, np.exp(-SCALE * np.maximum(dist - INSCR, 0)))
    xs = np.arange(-0.52 - MARGIN, 0.12 + MARGIN + 1e-9, 0.025)
    ys = np.arange(-0.29 - MARGIN, 0.29 + MARGIN + 1e-9, 0.025)
    PX, PY = (v.ravel() for v in np.meshgrid(xs, ys))
    dth = 2 * math.pi / NB

    def cell(x, y):
        return int((x - ox) / res), int((y - oy) / res)

    def collide(x, y, th):
        c, s = math.cos(th), math.sin(th)
        ix = np.floor((x + c * PX - s * PY - ox) / res).astype(int)
        iy = np.floor((y + s * PX + c * PY - oy) / res).astype(int)
        if ix.min() < 0 or iy.min() < 0 or ix.max() >= W or iy.max() >= H:
            return True
        return bool(grid[ix, iy].any())

    arc = R * 3 * dth
    prims = [(0.10, 0), (arc, 3), (arc, -3)]

    def step(x, y, t, ds, dk):
        if dk == 0:
            return x + ds * math.cos(t), y + ds * math.sin(t), t
        d, r = dk * dth, R * (1 if dk > 0 else -1)
        return x + r * (math.sin(t + d) - math.sin(t)), y - r * (math.cos(t + d) - math.cos(t)), t + d

    def plan(s, g):
        if collide(*s) or collide(*g):
            return None
        key = lambda x, y, t: (round((x - ox) / res), round((y - oy) / res), round(t / dth) % NB)
        hd = lambda x, y: math.hypot(g[0] - x, g[1] - y)
        op, seen, par, n = [(hd(s[0], s[1]), 0.0, s)], {key(*s): 0.0}, {key(*s): None}, 0
        while op and n < 250000:
            _, gc, cur = heapq.heappop(op)
            x, y, t = cur
            n += 1
            if hd(x, y) < 0.15 and abs(math.atan2(math.sin(t - g[2]), math.cos(t - g[2]))) < 0.3:
                path, k = [], key(*cur)
                while k is not None:
                    path.append(k[:2])
                    k = par[k][0] if par[k] else None
                return [(ox + (i + .5) * res, oy + (j + .5) * res) for i, j in reversed(path)]
            for ds, dk in prims:
                nx, ny, nt = step(x, y, t, ds, dk)
                mx, my, mt = step(x, y, t, ds / 2, dk / 2) if dk else step(x, y, t, ds / 2, 0)
                if collide(mx, my, mt) or collide(nx, ny, nt):
                    continue
                ci, cj = cell(nx, ny)
                c = gc + ds * (1.0 if dk == 0 else 1.2) * (1 + PEN * cost[ci, cj])
                k = key(nx, ny, nt)
                if seen.get(k, 1e9) <= c:
                    continue
                seen[k] = c
                par[k] = (key(*cur),)
                heapq.heappush(op, (c + hd(nx, ny), c, (nx, ny, nt)))
        return None

    nodes = dict(areas['nodes'])
    nodes['home'] = {'x': 1.67, 'y': -5.11, 'yaw': -math.pi / 2}   # 오픈암 언도킹 출구 (12-19 16:39 실기, 남쪽 봄)
    nodes['origin'] = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
    routes = dict(areas['routes'])
    routes['origin>assembly'] = []
    routes['origin>workspace'] = []
    door = {tuple(d) for d in areas.get('doors', [])} | {tuple(reversed(d)) for d in areas.get('doors', [])}   # 양쪽 다 라이다
    for rk, vias in routes.items():
        fr, to = rk.split('>')
        names = [fr] + list(vias) + [nodes[to].get('pre') or to]
        pts = [nodes[n] for n in names]
        print(rk)
        for i in range(len(pts) - 1):
            a, b = pts[i], pts[i + 1]
            lab = f'  {names[i]}→{names[i + 1]}'
            if (names[i], names[i + 1]) in door:
                print(f'{lab:28s} 라이다 직진')
                continue
            yb = math.atan2(b['y'] - a['y'], b['x'] - a['x'])
            ya = a['yaw'] if i == 0 and 'yaw' in a else yb   # 경유점에선 다음 점 쪽
            if i > 0:   # 앞 구간 도착 방향 = 그 점으로 온 방향
                p = pts[i - 1]
                ya = math.atan2(a['y'] - p['y'], a['x'] - p['x'])
            turn = math.degrees(math.atan2(math.sin(yb - ya), math.cos(yb - ya)))
            if abs(turn) > 45:   # go_area '먼저 돌기'
                ya = yb
            last = i == len(pts) - 2
            yg = b.get('yaw', yb) if last else (math.atan2(pts[i + 2]['y'] - b['y'], pts[i + 2]['x'] - b['x']) if i + 2 < len(pts) else yb)
            path = plan((a['x'], a['y'], ya), (b['x'], b['y'], yg))
            d = math.hypot(b['x'] - a['x'], b['y'] - a['y'])
            if not path:
                print(f'{lab:28s} 길 못 찾음 ({d:.2f} m)')
                continue
            L = sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(path, path[1:]))
            ux, uy = (b['x'] - a['x']) / max(d, 1e-6), (b['y'] - a['y']) / max(d, 1e-6)
            dev = max(abs((p[0] - a['x']) * -uy + (p[1] - a['y']) * ux) for p in path)
            ex = 100 * (L / max(d, 1e-6) - 1)
            tag = '둘러감?' if ex > 25 or dev > 0.5 else ''
            pre = f' (먼저 돌기 {turn:+.0f}°)' if abs(turn) > 45 else ''
            print(f'{lab:28s} 직선 {d:4.2f} m, 길 {L:4.2f} m (+{ex:3.0f}%), 최대 벗어남 {100 * dev:3.0f} cm{pre} {tag}', flush=True)


if __name__ == '__main__':
    main()
