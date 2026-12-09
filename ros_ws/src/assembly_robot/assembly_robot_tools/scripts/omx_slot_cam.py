#!/usr/bin/env python3
"""탑캠으로 트레이 3종(소켓 받침대 / 플러그 트레이 / 완성품 트레이)의 칸별 있음·없음 판정 (OpenCV, ROS 2 선택)

원리: 칸마다 원형 관심영역(ROI) 안에서 '부품 픽셀 비율'을 계산해서 기준값보다 크면 '있음'.
      socket  : 남색 소켓 → 어두운 픽셀(dark). 빈 받침대는 밝은 회색
      plug    : 하늘색 플러그 → 하늘색 픽셀(blue). 빈 칸은 회색 판·구멍
      product : 완성품 위에서 보이는 건 하늘색 플러그 뚜껑 → blue
      팔이 가리거나 순간 잡음은 최근 N 프레임 중앙값으로 거름.

1) 칸 위치 지정 (그룹마다 한 번, 카메라나 트레이를 옮기면 다시)
   python3 omx_slot_cam.py calib --group socket
   python3 omx_slot_cam.py calib --group plug
   python3 omx_slot_cam.py calib --group product
     - slot1 → slot5 순서로 '부품 윗면 중심' 클릭 (키 큰 부품은 칸보다 바깥쪽으로 밀려 보임 → 윗면을 찍기)
       부품이 꽂혀 있는 상태에서 찍는 게 정확함
     - + / - : 원 크기,  r : 다시 찍기,  s : 저장(slots_cam.yaml, 다른 그룹은 유지),  q : 종료
2) 판정 보기 / 기준값 맞추기
   python3 omx_slot_cam.py run
     - 1 / 2 / 3 : 기준값 조절할 그룹 선택,  [ / ] : 기준값 내리기/올리기,  s : 저장,  q : 종료
3) ROS 토픽으로 내보내기
   python3 omx_slot_cam.py run --ros
     - /left_cell/slots (std_msgs/String, JSON) 5 Hz
       {"occupied": [소켓 5칸], "scores": [...], "thresh": ...,
        "groups": {"socket": {"occupied": [...], "scores": [...]}, "plug": {...}, "product": {...}}, "stamp": ...}
       occupied/scores/thresh 는 예전처럼 socket 그룹 (집기 프로그램 호환)
4) 한 번만 판정해서 출력:  python3 omx_slot_cam.py check
5) 카메라 대신 사진으로 시험:  python3 omx_slot_cam.py check --image shot.png
"""
import argparse
import json
import os
import sys
import time
from collections import deque

import cv2
import numpy as np
import yaml

# 남색(소켓) 색 범위 (OpenCV HSV: H 0~179). 조명에 따라 run 화면에서 점수를 보고 기준값을 조절
NAVY_LO = np.array([95, 50, 15])
NAVY_HI = np.array([135, 255, 170])
# 하늘색(플러그) 범위. 실측: H 103~105, S 79~88, V 183~195 / 빈 칸 회색은 S 0~3
BLUE_LO = np.array([92, 40, 80])
BLUE_HI = np.array([118, 255, 255])

GROUPS = ['socket', 'plug', 'product']
GROUP_DEFAULT = {
    # 사진 실측: 소켓 남색 테두리 밝기 85~130, 빈 받침대 185~195 → v_max 140, 기준 0.4 (있음 0.55~0.77 / 없음 ≤0.29)
    'socket':  {'mode': 'dark', 'v_max': 140, 'inner_ratio': 0.5, 'radius': 20, 'thresh': 0.4},
    'plug':    {'mode': 'blue', 'inner_ratio': 0.0, 'radius': 12, 'thresh': 0.4},
    'product': {'mode': 'blue', 'inner_ratio': 0.0, 'radius': 10, 'thresh': 0.4},
}


def open_cam(dev, w, h, fps):
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    cap.set(cv2.CAP_PROP_FPS, fps)
    if not cap.isOpened():
        sys.exit(f'카메라 {dev} 를 열 수 없음')
    for _ in range(5):          # 자동 노출 안정화
        cap.read()
    return cap


def load_cfg(path):
    if not os.path.exists(path):
        sys.exit(f'{path} 가 없음. 먼저 calib 를 실행하세요.')
    with open(path) as f:
        cfg = yaml.safe_load(f) or {}
    if 'groups' not in cfg and 'centers' in cfg:            # 예전(소켓만) 설정 파일 → socket 그룹으로
        old = {k: cfg.pop(k) for k in list(cfg) if k not in ('cam', 'size')}
        old.setdefault('mode', 'dark'); old.setdefault('v_max', 100)
        cfg['groups'] = {'socket': old}
    cfg.setdefault('groups', {})
    return cfg


def save_cfg(path, cfg):
    with open(path, 'w') as f:
        yaml.safe_dump(cfg, f, allow_unicode=True, sort_keys=False)


def scores(frame, cfg):
    """칸별 '소켓 픽셀' 비율 (0~1)
    mode=dark : 밝기(V)가 v_max 보다 어두운 픽셀 (웹캠에서 남색이 무채색 어두운 회색으로 찍힐 때, 기본)
    mode=navy : 남색 HSV 범위
    mode=blue : 하늘색 HSV 범위 (플러그, 완성품 뚜껑)
    cfg 는 그룹 하나의 설정"""
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
    mode = cfg.get('mode', 'dark')
    if mode == 'dark':
        navy = cv2.inRange(hsv[..., 2], 0, int(cfg.get('v_max', 100)))
    elif mode == 'blue':
        navy = cv2.inRange(hsv, BLUE_LO, BLUE_HI)
    else:
        navy = cv2.inRange(hsv, NAVY_LO, NAVY_HI)
    out = []
    for (x, y) in cfg['centers']:
        mask = np.zeros(navy.shape, np.uint8)
        cv2.circle(mask, (int(x), int(y)), int(cfg['radius']), 255, -1)
        r_in = int(cfg['radius'] * cfg.get('inner_ratio', 0.0))
        if r_in > 0:                                   # 가운데(구멍·자석) 빼고 테두리 링만
            cv2.circle(mask, (int(x), int(y)), r_in, 0, -1)
        n = cv2.countNonZero(mask)
        out.append(cv2.countNonZero(cv2.bitwise_and(navy, mask)) / max(n, 1))
    return out


def draw(frame, cfg, res, sel, extra=''):
    """res: {그룹: (scores, occ)}, sel: 기준값 조절 중인 그룹"""
    vis = frame.copy()
    for g, (sc, occ) in res.items():
        gc = cfg['groups'][g]
        for k, ((x, y), s_, o) in enumerate(zip(gc['centers'], sc, occ)):
            col = (0, 200, 0) if o else (0, 0, 255)
            cv2.circle(vis, (int(x), int(y)), int(gc['radius']), col, 2 if g == sel else 1)
            if gc.get('inner_ratio', 0) > 0:
                cv2.circle(vis, (int(x), int(y)), int(gc['radius'] * gc['inner_ratio']), col, 1)
            cv2.putText(vis, f'{k + 1}:{s_:.2f}', (int(x) - 18, int(y) - int(gc['radius']) - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, col, 1)
    gc = cfg['groups'].get(sel, {})
    cv2.putText(vis, f'[{sel}] thresh {gc.get("thresh", 0):.2f}  1/2/3 group  [ ] adjust  s save  q quit {extra}',
                (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 2)
    cv2.putText(vis, f'[{sel}] thresh {gc.get("thresh", 0):.2f}  1/2/3 group  [ ] adjust  s save  q quit {extra}',
                (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
    return vis


# ---------------------------------------------------------------- calib
def cmd_calib(a):
    cap = open_cam(a.cam, a.width, a.height, a.fps)
    full = load_cfg(a.cfg) if os.path.exists(a.cfg) else {'groups': {}}
    full['cam'], full['size'] = a.cam, [a.width, a.height]
    cfg = dict(GROUP_DEFAULT[a.group])
    if a.group in full['groups']:                              # 원 크기만 이어받고 나머지는 기본값으로 새로
        cfg['radius'] = full['groups'][a.group].get('radius', cfg['radius'])
    cfg['centers'] = []
    if a.mode:
        cfg['mode'] = a.mode
    if a.v_max:
        cfg['v_max'] = a.v_max
    if a.inner_ratio is not None:
        cfg['inner_ratio'] = a.inner_ratio

    def on_mouse(ev, x, y, *_):
        if ev == cv2.EVENT_LBUTTONDOWN and len(cfg['centers']) < a.n:
            cfg['centers'].append([x, y])
            print(f'  slot{len(cfg["centers"])}: ({x}, {y})')

    cv2.namedWindow('calib')
    cv2.setMouseCallback('calib', on_mouse)
    print(f'[{a.group}] slot1 → slot{a.n} 순서로 부품 윗면 중심을 클릭하세요. +/- 크기, r 다시, s 저장, q 종료')
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        vis = frame.copy()
        for g, gc in full['groups'].items():                     # 다른 그룹은 회색으로 참고 표시
            if g == a.group:
                continue
            for (x, y) in gc['centers']:
                cv2.circle(vis, (int(x), int(y)), int(gc['radius']), (160, 160, 160), 1)
        for k, (x, y) in enumerate(cfg['centers']):
            cv2.circle(vis, (x, y), cfg['radius'], (0, 255, 255), 2)
            cv2.circle(vis, (x, y), int(cfg['radius'] * cfg['inner_ratio']), (0, 255, 255), 1)
            cv2.putText(vis, str(k + 1), (x - 5, y + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        nxt = len(cfg['centers']) + 1
        msg = f'[{a.group}] click slot{nxt}' if nxt <= a.n else f'[{a.group}] done - press s to save'
        cv2.putText(vis, f'{msg}   radius {cfg["radius"]}px', (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        cv2.imshow('calib', vis)
        k = cv2.waitKey(30) & 0xFF
        if k in (ord('+'), ord('=')):
            cfg['radius'] += 1
        elif k == ord('-'):
            cfg['radius'] = max(5, cfg['radius'] - 1)
        elif k == ord('r'):
            cfg['centers'] = []
            print('  다시 찍기')
        elif k == ord('s'):
            if len(cfg['centers']) != a.n:
                print(f'  {a.n} 칸을 다 찍어야 저장 가능 (지금 {len(cfg["centers"])})')
                continue
            full['groups'][a.group] = cfg
            save_cfg(a.cfg, full)
            print(f'  저장: {a.cfg} [{a.group}]')
        elif k == ord('q'):
            break
    cap.release()
    cv2.destroyAllWindows()


# ---------------------------------------------------------------- run / check
def cmd_run(a, once=False):
    cfg = load_cfg(a.cfg)
    groups = [g for g in GROUPS if g in cfg['groups']] + [g for g in cfg['groups'] if g not in GROUPS]
    if not groups:
        sys.exit(f'{a.cfg} 에 지정된 칸이 없음. calib --group socket 부터 실행하세요.')
    for g in groups:                                   # 빠진 키는 기본값
        for k, v in GROUP_DEFAULT.get(g, GROUP_DEFAULT['socket']).items():
            cfg['groups'][g].setdefault(k, v)
    if a.thresh is not None:
        cfg['groups'][groups[0]]['thresh'] = a.thresh
    for g in groups:
        gc = cfg['groups'][g]
        print(f"  {g:8s}: {gc['mode']}" + (f" (밝기 < {gc['v_max']})" if gc['mode'] == 'dark' else '')
              + f", 기준 {gc['thresh']:.2f}, {len(gc['centers'])} 칸")
    sel = groups[0]
    if a.image:                                        # 사진 한 장으로 시험
        frame = cv2.imread(a.image)
        if frame is None:
            sys.exit(f'{a.image} 를 읽을 수 없음')
        res = {}
        for g in groups:
            sc = scores(frame, cfg['groups'][g])
            res[g] = (sc, [int(x > cfg['groups'][g]['thresh']) for x in sc])
            print(f"{g:8s} " + ' '.join(f'{k + 1}:{"●" if o else "○"}{x:.2f}' for k, (x, o) in enumerate(zip(*res[g]))))
        if a.save_vis:
            cv2.imwrite(a.save_vis, draw(frame, cfg, res, sel))
        return
    cap = open_cam(a.cam, a.width, a.height, a.fps)
    hist = {g: deque(maxlen=a.median) for g in groups}

    pub = node = None
    if a.ros:
        import rclpy
        from std_msgs.msg import String
        rclpy.init()
        node = rclpy.create_node('omx_slot_cam')
        pub = node.create_publisher(String, a.topic, 10)
        print(f'ROS 발행: {a.topic}')

    last_pub = 0.0
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                continue
            res = {}
            for g in groups:
                gc = cfg['groups'][g]
                hist[g].append(scores(frame, gc))
                sc = list(np.median(np.array(hist[g]), axis=0))
                res[g] = (sc, [int(x > gc['thresh']) for x in sc])
            ready = len(hist[groups[0]]) == a.median

            if once and ready:
                for g in groups:
                    sc, occ = res[g]
                    print(f"{g:8s} " + ' '.join(f'{k + 1}:{"●" if o else "○"}{x:.2f}' for k, (x, o) in enumerate(zip(sc, occ))))
                break

            if pub is not None and time.time() - last_pub > 0.2 and ready:
                from std_msgs.msg import String
                main_g = 'socket' if 'socket' in res else groups[0]
                msg = String()
                msg.data = json.dumps({
                    'occupied': res[main_g][1], 'scores': [round(x, 3) for x in res[main_g][0]],
                    'thresh': cfg['groups'][main_g]['thresh'],
                    'groups': {g: {'occupied': res[g][1], 'scores': [round(x, 3) for x in res[g][0]]} for g in groups},
                    'stamp': time.time()})
                pub.publish(msg)
                last_pub = time.time()

            if not once and not a.headless:
                cv2.imshow('slots', draw(frame, cfg, res, sel, '(ROS)' if pub else ''))
                k = cv2.waitKey(1) & 0xFF
                gc = cfg['groups'][sel]
                if ord('1') <= k <= ord('9') and k - ord('1') < len(groups):
                    sel = groups[k - ord('1')]
                    print(f'  기준값 조절: {sel}')
                elif k == ord('['):
                    gc['thresh'] = round(max(0.0, gc['thresh'] - 0.01), 3)
                elif k == ord(']'):
                    gc['thresh'] = round(min(1.0, gc['thresh'] + 0.01), 3)
                elif k == ord('s'):
                    save_cfg(a.cfg, cfg)
                    print('  기준값 저장: ' + ', '.join(f"{g} {cfg['groups'][g]['thresh']:.2f}" for g in groups))
                elif k == ord('q'):
                    break
            elif a.headless:
                time.sleep(0.03)
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        cv2.destroyAllWindows()
        if node is not None:
            node.destroy_node()
            import rclpy
            rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=['calib', 'run', 'check'])
    ap.add_argument('--cam', default='/dev/video4', help='탑캠 장치')
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--height', type=int, default=480)
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--cfg', default='slots_cam.yaml')
    ap.add_argument('--n', type=int, default=5, help='칸 수')
    ap.add_argument('--inner-ratio', type=float, default=None,
                    help='가운데를 빼고 링만 볼 때 안쪽 반지름 비율 (예: 0.5). calib 에서 저장됨')
    ap.add_argument('--thresh', type=float, default=None, help='첫 그룹(socket) 기준값 덮어쓰기 (기본: 저장값)')
    ap.add_argument('--group', choices=GROUPS, default='socket', help='calib 할 트레이 (socket/plug/product)')
    ap.add_argument('--mode', choices=['dark', 'navy', 'blue'], default=None,
                    help='calib 때 판정 방식 덮어쓰기. 기본: socket=dark, plug/product=blue')
    ap.add_argument('--image', default=None, help='run/check: 카메라 대신 사진 한 장으로 판정')
    ap.add_argument('--save-vis', default=None, help='--image 결과 그림 저장 경로')
    ap.add_argument('--v-max', type=int, default=None, help='dark 모드 밝기 기준 (0~255, 기본 100)')
    ap.add_argument('--median', type=int, default=15, help='판정에 쓰는 최근 프레임 수 (중앙값)')
    ap.add_argument('--ros', action='store_true', help='ROS 2 토픽으로 발행')
    ap.add_argument('--topic', default='/left_cell/slots')
    ap.add_argument('--headless', action='store_true', help='화면 없이 (ROS 발행만)')
    a = ap.parse_args()
    if a.cmd == 'calib':
        cmd_calib(a)
    elif a.cmd == 'run':
        cmd_run(a)
    else:
        cmd_run(a, once=True)


if __name__ == '__main__':
    main()
