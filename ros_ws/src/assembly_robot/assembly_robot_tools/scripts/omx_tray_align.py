#!/usr/bin/env python3
"""완성품 트레이 맞추기: 녹화 때 칸마다 '놓은 자리'를 녹화 데이터에서 계산 → 오른팔을 그 자리로 보내고 → 트레이를 손으로 맞춤

  1) 숫자만 보기 (로봇 없이, 아무 파이썬):
       python3 omx_tray_align.py --src episodes_place
     칸마다 녹화 때 놓은 손끝 위치(오른팔 기준 mm), 흩어짐, 칸 사이 거리를 출력.
     칸 사이 거리가 실제 트레이 칸 간격과 다르거나 들쭉날쭉하면 → 녹화 때 트레이를 대충 둔 것

  2) 로봇으로 맞추기 (jazzy 터미널, 오른팔 팔로워만):
       python3 omx_tray_align.py --src episodes_place --go
     - 완성품을 오른팔 그리퍼에 넣고 Enter → 쥠
     - 칸 1 → 칸 5 순서로: 녹화 때 놓은 자리 --above (기본 8 mm) 위로 감 → 트레이를 손으로 옮겨
       완성품 바닥이 칸 중심 바로 위에 오게 → Enter → 다음 칸 (q 종료)
     - 두 칸(1, 5)만 맞추면 트레이 방향까지 정해짐. 나머지 칸은 확인용
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def release_points(src):
    import omx_bi_record as B
    R = B.R
    out = {}
    for d in sorted(os.listdir(src)):
        f, mf = os.path.join(src, d, 'data.npz'), os.path.join(src, d, 'meta.json')
        if not (os.path.exists(f) and os.path.exists(mf)):
            continue
        meta = json.load(open(mf))
        if not meta.get('success') or meta.get('target_slot') is None:
            continue
        z = np.load(f)
        S, A = z['state'], z['action']
        k = 5 if S.shape[1] == 6 else 11
        g0 = A[0, k]
        idx = np.where(A[:, k] > g0 + 0.05)[0]
        if len(idx) == 0:
            continue
        i = max(0, int(idx[0]) - 2)                          # 열기 직전
        q = S[i, k - 5:k]
        p = R.fk(R.to_model(q))[0]
        out.setdefault(int(meta['target_slot']), []).append((p, q))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--src', default='episodes_place')
    ap.add_argument('--go', action='store_true', help='오른팔을 칸마다 녹화 때 놓은 자리로 보내서 트레이 맞추기')
    ap.add_argument('--slots', type=int, nargs='+', default=[1, 5, 2, 3, 4], help='--go: 가는 순서')
    ap.add_argument('--above', type=float, default=0.008, help='--go: 놓은 높이보다 이만큼 위 (m)')
    ap.add_argument('--teach-left', default='teach_left.yaml')
    ap.add_argument('--teach-right', default='teach_right.yaml')
    ap.add_argument('--ready-dth-l', type=float, default=12.0)
    ap.add_argument('--ready-dth-r', type=float, default=-35.0)
    ap.add_argument('--dom-right', type=int, default=97)
    ap.add_argument('--dom-right-leader', type=int, default=99)
    ap.add_argument('--js-topic', default='/joint_states')
    ap.add_argument('--action', default='/arm_controller/follow_joint_trajectory')
    ap.add_argument('--leader-topic', default='/leader/joint_trajectory')
    ap.add_argument('--cmd-topic', default='/leader/joint_trajectory')
    ap.add_argument('--g-open-r', type=float, default=0.47)
    ap.add_argument('--g-close', type=float, default=0.0)
    ap.add_argument('--squeeze', type=float, default=0.03)
    a = ap.parse_args()

    pts = release_points(a.src)
    if not pts:
        sys.exit('성공 에피소드에서 놓은 순간을 못 찾음')
    print('녹화 때 놓은 손끝 위치 (오른팔 베이스 기준, mm)')
    mean = {}
    for s in sorted(pts):
        P = np.array([p for p, _ in pts[s]])
        mean[s] = P.mean(axis=0)
        sd = P.std(axis=0)
        print(f'  칸 {s}: x {mean[s][0] * 1000:6.1f}  y {mean[s][1] * 1000:6.1f}  z {mean[s][2] * 1000:6.1f}   '
              f'흩어짐 x {sd[0] * 1000:4.1f} y {sd[1] * 1000:4.1f}   ({len(P)}개)')
    ks = sorted(mean)
    print('칸 사이 거리 (수평, mm): ' + '  '.join(
        f'{ks[i]}-{ks[i + 1]} {np.linalg.norm((mean[ks[i + 1]] - mean[ks[i]])[:2]) * 1000:.1f}' for i in range(len(ks) - 1)))
    if len(ks) >= 2:
        d = (mean[ks[-1]] - mean[ks[0]])[:2]
        print(f'칸 {ks[0]}→{ks[-1]} 방향: {np.degrees(np.arctan2(d[1], d[0])):.1f}° (오른팔 x 축 기준), '
              f'칸당 평균 {np.linalg.norm(d) / (ks[-1] - ks[0]) * 1000:.1f} mm')
    if not a.go:
        return

    import omx_bi_record as B
    import omx_cell_infer as C
    R = B.R
    rp = B.ready_poses(a)
    zones = [z for z in rp['right_P']['zones'] if z.name != '완성품 트레이']
    for z in zones:
        z.occ = [True] * len(z.occ)
    right = B.ArmIO('오른팔', 'right', a.dom_right, a.dom_right_leader, a)
    right.wait_js()
    with B.Keys() as keys:
        try:
            if not keys.wait_enter('완성품을 오른팔 그리퍼에 넣고 Enter (q 종료)'):
                return
            right.grip_hold(a.g_close, a.squeeze, '완성품 쥐기')
            for s in a.slots:
                if s not in pts:
                    print(f'  칸 {s}: 녹화 없음 → 건너뜀')
                    continue
                Q = np.array([q for _, q in pts[s]])
                q = np.median(Q, axis=0)
                q_up = C.shift_right_tip(np.concatenate([q, [0.0]]), np.array([0, 0, a.above]))[:5]
                cur = right.arm_cmd if right.arm_cmd is not None else right.wait_js()[:5]
                ok, zn, bad = B.right_path_ok(cur, q_up, 0.08, zones)
                if ok:
                    right.move(q_up, None, f'칸 {s} 놓은 자리 위로')
                else:
                    right.send_points(B.right_route_to(cur, rp, q_up, 0.08, zones), f'위로 들고 돌아서 칸 {s} 위로')
                if not keys.wait_enter(f'  칸 {s}: 트레이를 옮겨 완성품 바닥이 칸 {s} 중심 바로 위에 오게 → Enter (q 종료)'):
                    break
            print('끝. 트레이를 이 자리에 고정하고 omx_slot_cam.py calib --group product 로 칸을 다시 찍기')
        finally:
            right.close()


if __name__ == '__main__':
    main()
