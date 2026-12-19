#!/usr/bin/env python3
"""건넴 자세의 pan 을 정면(+100)으로 (D26). mobile_robot_arm/config/tray_seq.json 의 숫자만 고침, 모터·팔은 건드리지 않음.

LeRobot 때는 ±100 경계를 못 넘어 건넴 자세 pan 을 97 근처로 잘라 둠 → 약 5° 왼쪽으로 내밂.
ros2_control(기본)은 pan 을 ±103 까지 쓸 수 있어서, 건넴 자세(give, give_grid)만 100 으로 바꾼다.
집기 경로(pick_*·cycle 등)는 칸·공구 위치에 맞춰 찍은 값이라 절대 안 바꿈.

  python3 pan_front.py           # 보기만 (무엇이 바뀌는지)
  python3 pan_front.py --apply   # 백업(tray_seq.json.bak-날짜) 후 바꾸기
  python3 pan_front.py --undo    # 가장 최근 백업으로 되돌리기
주의: 바꾼 뒤엔 예전 방식(arm_backend:=lerobot)에서 건넴 자세가 경계 밖이라 거부됨 → 되돌리기로 복구.
"""
import glob
import json
import os
import shutil
import sys
import time

FILE = (os.environ.get('TRAY_SEQ') or os.path.expanduser('~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm/config/tray_seq.json'))   # 저장소 (12-17)
KEYS = ('give', 'give_grid')          # 바꾸는 건 건넴 자세만
LO, FRONT = 95.0, 100.0               # pan 이 95~100 사이인 건넴 자세만 100 으로


def changes(d):
    out = []
    for k in KEYS:
        for i, w in enumerate(d.get(k) or []):
            p = w.get('q', {}).get('shoulder_pan')
            if p is not None and LO <= p < FRONT:
                out.append((k, i, p))
    return out


def main():
    if '--undo' in sys.argv:
        baks = sorted(glob.glob(FILE + '.bak-*'))
        if not baks:
            sys.exit('백업 없음')
        shutil.copy2(baks[-1], FILE)
        print(f'되돌림: {baks[-1]} → {FILE}')
        return
    with open(FILE) as f:
        d = json.load(f)
    for k, v in d.items():
        if isinstance(v, list) and v and isinstance(v[0], dict) and 'q' in v[0]:
            pans = [w['q']['shoulder_pan'] for w in v]
            mark = '  ← 바꿀 대상' if k in KEYS else ''
            print(f'{k:14s} 점 {len(v):3d}개  pan {min(pans):+7.1f} ~ {max(pans):+7.1f}{mark}')
    ch = changes(d)
    if not ch:
        print('바꿀 건넴 자세 없음 (이미 100 이거나 95 아래)')
        return
    for k, i, p in ch:
        print(f'  {k}[{i}] pan {p:+.1f} → {FRONT:+.1f}')
    if '--apply' not in sys.argv:
        print('보기만 했습니다. 바꾸려면 --apply')
        return
    bak = FILE + time.strftime('.bak-%Y%m%d-%H%M%S')
    shutil.copy2(FILE, bak)
    for k, i, _ in ch:
        d[k][i]['q']['shoulder_pan'] = FRONT
    tmp = FILE + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(d, f, ensure_ascii=False, indent=1)
    os.replace(tmp, FILE)
    print(f'바꿈 {len(ch)}개, 백업: {bak}')


if __name__ == '__main__':
    main()
