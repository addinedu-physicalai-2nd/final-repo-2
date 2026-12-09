#!/usr/bin/env python3
"""티칭 파일의 slotN_grip 을 칸별로 옮겨서 다시 저장 (IK 로 관절값 재계산, 티칭한 공구 방향/roll 유지)
  python3 omx_teach_shift.py teach_left.yaml --slot-dz 2 0 0 0 0 --slot-dr 0 0 1 1 0
  단위 mm. dz +면 위로, dr +면 반지름 방향(바깥)으로 더 깊이. 원본은 .bak 으로 백업
"""
import argparse
import math
import shutil
import time

import numpy as np
import yaml

import omx_left_pickplace as L


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('teach')
    ap.add_argument('--slot-dz', type=float, nargs=5, default=[0, 0, 0, 0, 0], help='칸별 높이 (mm, +위)')
    ap.add_argument('--slot-dr', type=float, nargs=5, default=[0, 0, 0, 0, 0], help='칸별 깊이 (mm, +바깥)')
    ap.add_argument('--dry', action='store_true', help='계산만 하고 저장 안 함')
    a = ap.parse_args()

    with open(a.teach) as f:
        data = yaml.safe_load(f)

    for i in range(5):
        dz, dr = a.slot_dz[i] / 1000.0, a.slot_dr[i] / 1000.0
        if dz == 0 and dr == 0:
            continue
        key = f'slot{i + 1}_grip'
        e = data.get(key)
        if e is None:
            print(f'  {key} 없음 → 건너뜀')
            continue
        q0 = np.array([e['joints_rad'][j] for j in L.ARM], float)
        G0, x0 = L.fk(q0)
        G1 = G0 + np.array([0.0, 0.0, dz]) + dr * L.radial(G0)
        q1, err, ang = L.ik(G1, x0 / np.linalg.norm(x0), q0, float(q0[4]))
        if err > 5e-4 or ang > 1.0:
            print(f'  !! {key}: IK 실패 (위치오차 {err * 1000:.2f} mm, 각도 {ang:.2f}°) → 안 바꿈')
            continue
        G2, x2 = L.fk(q1)
        print(f'  {key}: dz {dz * 1000:+.1f} dr {dr * 1000:+.1f} mm  '
              f'끝 {np.round(G0 * 1000, 1)} → {np.round(G2 * 1000, 1)}  '
              f'관절변화(deg) {np.round(np.degrees(q1 - q0), 2)}')
        for j, v in zip(L.ARM, q1):
            e['joints_rad'][j] = round(float(v), 5)
        e['tip_mm'] = [round(float(v) * 1000, 1) for v in G2]
        e['tip_radius_mm'] = round(float(np.linalg.norm(G2[:2] - L.J1_AXIS)) * 1000, 1)
        e['tip_yaw_deg'] = round(math.degrees(math.atan2(G2[1] - L.J1_AXIS[1], G2[0] - L.J1_AXIS[0])), 1)
        e['shift_mm'] = {'dz': a.slot_dz[i], 'dr': a.slot_dr[i], 'time': time.strftime('%Y-%m-%d %H:%M:%S')}

    if a.dry:
        print('(--dry: 저장 안 함)')
        return
    shutil.copy(a.teach, a.teach + '.bak')
    with open(a.teach, 'w') as f:
        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
    print(f'저장: {a.teach}  (원본: {a.teach}.bak)')


if __name__ == '__main__':
    main()
