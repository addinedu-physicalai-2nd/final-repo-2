#!/usr/bin/env python3
"""OMX 시연 녹화기  (--mode insert: 양팔 결합, --mode place: 오른팔 완성품 꽂기)

[place 모드]
  python3 omx_bi_record.py --mode place --cam-top /dev/video4 --cam-right-wrist /dev/video6 --order 1 2 3 4 5
  --place-near: 시작 자세에서 완성품 쥐기 → IK 로 목표 칸 위(옆 칸 윗면 + 15 mm, 무작위 ±6 mm)까지 → 마지막 꽂기만 텔레옵.
                배치는 칸마다 '양옆 빈/참' 조합을 고르게 돌림 (화면에 채울 칸 / 목표 칸 표시)
  오른팔이 시작 자세(결합 에피소드 끝 자세 평균)로 → 화면에 '트레이 준비: 칸 [..] 채움 / 목표 칸 k' →
  완성품을 오른팔에 넣고 Enter → 쥐기 → 3초 → 오른팔 리더 맞추면 연결 → 목표 칸에 꽂고 놓고 살짝 들기 → 방향키
  → 오른팔 시작 자세로. 꽂은 완성품은 그대로 두면 다음 에피소드(다음 칸) 배치가 됨. 다 차면 트레이 비우기.
  저장: episodes_place/ (meta.json 에 target_slot, filled_slots 기록)

[insert 모드] (ROS 2 Jazzy, 시스템 파이썬 3.12. venv/conda 끄고 실행)

한 에피소드 = 준비 자세(왼팔 ready_L 소켓, 오른팔 ready_R 플러그) → 양팔 텔레옵으로 M 에서 결합
            → 오른팔은 완성품 들고 '두기 전 중간 자리', 왼팔은 놓고 아래로 빠져 홈 근처 → 방향키로 끝

진행
  1) 양팔 그리퍼 열고 준비 자세로 (IK, 오른팔 먼저)
  2) 왼팔 그리퍼에 소켓을 넣고 Enter → 왼팔 닫힘
  3) 오른팔 그리퍼에 플러그를 넣고 Enter → 오른팔 닫힘
  4) 3 초 카운트 → 리더 두 개를 준비 자세 근처(20° 이내)에 두고 리더 그리퍼를 쥐면 연결 (삑)
     → 1.5 초 동안 팔로워가 리더 자세로 천천히 따라감 → 녹화 시작
  5) 시연 → 방향키  → : 저장(성공)   ← : 버림   ↓ : 저장(실패로 표시)
  6) 텔레옵 끊김 → 오른팔(완성품 든 채) ready_R, 왼팔 홈 거쳐 ready_L (IK)
  7) 오른팔 완성품 잡고 Enter → 오른팔 열림 → 2) 로
  q : 종료 (대기 중일 때)

도메인 구성 (리더를 팔로워와 다른 도메인에 두면, 이 녹화기가 연결할 때만 팔로워가 리더를 따라감)
  왼팔 팔로워 96 / 오른팔 팔로워 97 / 왼팔 리더 98 / 오른팔 리더 99   (--dom-* 로 변경)
  launch 는 그대로, 터미널에서 ROS_DOMAIN_ID 만 바꿔서.

저장: episodes/episode_000000/{top.mp4, left_wrist.mp4, right_wrist.mp4, data.npz, meta.json}
  data.npz: t(s), state(N,12)=팔로워 [왼 j1..j5,그리퍼, 오 j1..j5,그리퍼], action(N,12)=팔로워로 보낸 명령(리더값, 그리퍼는 하한 적용),
            frame_age(N,카메라 수) — 로봇 원래 값(rad) 그대로 (오른팔 joint4 180° 보정 안 한 값)
  LeRobot 데이터셋 변환은 omx_bi_to_lerobot.py (lerobot venv 에서)
"""
import argparse
import json
import math
import os
import select
import sys
import termios
import threading
import time
import tty
import io
import contextlib

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import omx_left_pickplace as L      # noqa: E402
import omx_right_pickplace as R     # noqa: E402

ARM = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
GRIP = 'gripper_joint_1'
JOINTS = ARM + [GRIP]


# ---------------------------------------------------------------- 준비 자세 계산 (티칭 파일에서)
def ready_poses(a):
    import yaml
    # 왼팔: M_hold 반지름·높이 원호 위, M 에서 칸 쪽으로 ready_dth_l
    la = argparse.Namespace(angles=[0] * 5, z_safe=None, grip_dz=0.0, slot_dz=0.0, grip_dr=0.0, slot_dr=0.0)
    with contextlib.redirect_stdout(io.StringIO()):
        slots = L.slots_from_teach(a.teach_left, la)
        L.configure_zone(slots, la)
    e = yaml.safe_load(open(a.teach_left))['M_hold']
    qM = np.array([e['joints_rad'][j] for j in ARM])
    PM, x = L.fk(qM)
    x = x / np.linalg.norm(x)
    rM, thM = L._polar(PM)
    pM = math.asin(max(-1, min(1, -x[2])))
    side = 1 if np.mean([L._polar(s.G)[1] for s in slots]) > thM else -1
    th = thM + side * math.radians(a.ready_dth_l)
    qL, err, ang = L.ik(L._xyz(rM, th, PM[2]), L._dvec(th, pM), qM, qM[4])
    if err > 1e-3 or ang > 2.0:
        sys.exit('ready_L IK 실패')
    # 오른팔: omx_right_pickplace 와 같은 계산 (안쪽 원 r_in, 이동 높이, M 각도 + ready_dth_r)
    extra = []
    if getattr(a, 'r_transit_z', None) is not None:
        extra += ['--transit-z', str(a.r_transit_z)]
    if getattr(a, 'r_in', None) is not None:
        extra += ['--r-in', str(a.r_in)]
    ra = R.build_parser().parse_args(['--teach', a.teach_right] + extra)
    R.finish_args(ra)
    with contextlib.redirect_stdout(io.StringIO()):
        P, bad = R.plan(ra, verbose=False)
    m = P['m']
    _, thR = R.polar(m.G)
    pr = R.xyz(ra.r_in, thR + math.radians(a.ready_dth_r), ra.transit_z)
    qR, err, ang = R.ik(pr, R.DOWN, m.q, m.roll)
    if err > 1e-3 or ang > 2.0:
        sys.exit('ready_R IK 실패')
    return {'qL': qL, 'pL': L.fk(qL)[0], 'qR_raw': R.to_raw(qR), 'pR': pr, 'right_P': P, 'right_args': ra}


def right_reset_path(q_raw, rp, below, zones):
    """오른팔 리셋: 지금 자리에서 수직으로 이동 높이까지 들기(공구 수직으로 세움) → 안쪽 원으로 돌아 ready_R.
    반환 [(q_raw, dt)] 또는 RuntimeError"""
    ra = rp['right_args']
    q = R.to_model(q_raw)
    p0, x0 = R.fk(q)
    x0 = x0 / np.linalg.norm(x0)
    up = None
    z = max(ra.transit_z, p0[2])
    while z >= p0[2] - 1e-9:
        try:
            up = np.array([p0[0], p0[1], z])
            lift = R.line_points(q, p0, up, x0, float(q[4]), ra.slow_speed * 1.5, d1=R.DOWN) if z - p0[2] > 1e-3 else []
            break
        except RuntimeError:
            up = None
            z -= 0.01
    if up is None:
        raise RuntimeError('지금 자리에서 위로 못 올라감')
    q_up = lift[-1][0] if lift else q
    qr_model = R.to_model(rp['qR_raw'])
    pts, cart = R.route_points(q_up, up, rp['pR'], ra.r_in, float(q_up[4]), float(qr_model[4]),
                               ra.mid_speed, ra.arc_vel, z_arc=ra.transit_z)
    # 지금 있는 자리 바로 아래 칸(완성품 두기 전 자리)은 이미 그 위에 있으니 검사에서 뺌
    skip = {z.name: tuple(k for k, c in enumerate(z.pts) if np.linalg.norm(c - p0[:2]) < 0.045) for z in zones}
    ok, zn, pt = R.cart_path_ok(cart, below, zones, skip)
    if not ok:
        raise RuntimeError(f'안쪽으로 도는 길이 {zn} 를 지남 {np.round(pt * 1000)} mm')
    return [(R.to_raw(qq), dt) for qq, dt in lift + pts]


def right_route_to(q_raw, rp, target_raw, below, zones):
    """오른팔: 지금 자리에서 수직으로 이동 높이까지 → 안쪽 원으로 돌아 → 목표 자세 (공구 수직)"""
    ra = rp['right_args']
    q = R.to_model(q_raw)
    p0, x0 = R.fk(q)
    x0 = x0 / np.linalg.norm(x0)
    qt = R.to_model(target_raw)
    pt_, _ = R.fk(qt)
    lift, z = [], max(ra.transit_z, p0[2])
    while z >= p0[2] - 1e-9:
        try:
            lift = R.line_points(q, p0, np.array([p0[0], p0[1], z]), x0, float(q[4]), ra.slow_speed * 1.5, d1=R.DOWN) \
                if z - p0[2] > 1e-3 else []
            break
        except RuntimeError:
            z -= 0.01
    up = np.array([p0[0], p0[1], z])
    q_up = lift[-1][0] if lift else q
    pts, cart = R.route_points(q_up, up, pt_, ra.r_in, float(q_up[4]), float(qt[4]), ra.mid_speed, ra.arc_vel,
                               z_arc=ra.transit_z)
    skip = {zz.name: tuple(k for k, c in enumerate(zz.pts) if np.linalg.norm(c - p0[:2]) < 0.045) for zz in zones}
    ok, zn, bad = R.cart_path_ok(cart, below, zones, skip)
    if not ok:
        raise RuntimeError(f'{zn} 를 지남 {np.round(bad * 1000)} mm')
    return [(R.to_raw(qq), dt) for qq, dt in lift + pts]


def run_place(a, cams, rp, zones):
    """완성품 꽂기 시연: 오른팔만. 시작 자세(결합 에피소드 끝 자세 평균)에서 완성품을 들고 → 빈 칸에 꽂고 놓기"""
    import random
    right = ArmIO('오른팔', 'right', a.dom_right, a.dom_right_leader, a)
    right.wait_js()
    print('오른팔 팔로워 연결 OK')
    q_start = np.array(a.place_start if a.place_start is not None else rp['qR_raw'], float)
    p_start = R.fk(R.to_model(q_start))[0]
    print(f'시작 자세: 손끝 {np.round(p_start * 1000, 1)} mm (오른팔 기준)')
    order = list(a.order)
    out = a.out
    near = a.place_near
    if near:                                              # IK 로 목표 칸 위까지 → 마지막 꽂기만 텔레옵
        all_zones = rp['right_P']['zones']
        pz = next(z_ for z_ in all_zones if z_.name == '완성품 트레이')
        prods = rp['right_P']['prods']
        ra = rp['right_args']
        pz.top_full += a.zone_margin                      # 들고 이동할 때 옆 완성품 윗면과 여유 (실제 처짐·쥔 높이 차이)
        print(f'[근접 시작] 이동 높이 {ra.transit_z * 1000:.0f} mm, 돌아가는 원 r {ra.r_in * 1000:.0f} mm, '
              f'완성품 윗면 검사 여유 {a.zone_margin * 1000:.0f} mm')
        dz0 = ra.product_below + ra.product_top + a.near_clear      # 들고 있는 완성품 바닥이 옆 완성품 윗면보다 near_clear 위
        dz_min = ra.product_below + ra.product_top
        print(f'[근접 시작] 목표 칸 위 {dz0 * 1000:.0f} mm (완성품 바닥이 옆 칸 윗면보다 {a.near_clear * 1000:.0f} mm 위), '
              f'무작위 xy ±{a.near_jit_xy * 1000:.0f} mm, z ±{a.near_jit_z * 1000:.0f} mm')
        rng = random.Random()
        # 전체 배치: 목표 칸 5 × 나머지 4칸 빈/참 16 = 80 가지를 한 번씩 (고정 순서로 섞음 → 다시 켜도 이어서)
        layouts = [(t_, [o_ for i_, o_ in enumerate([x for x in range(1, 6) if x != t_]) if m_ >> i_ & 1], 'near')
                   for t_ in range(1, 6) for m_ in range(16)]
        random.Random(1234).shuffle(layouts)
        print(f'[근접 시작] 배치 {len(layouts)} 가지 (목표 칸 5 × 나머지 칸 빈/참 16) 를 한 번씩 돌림')

        def near_target(t_):
            pd = prods[t_ - 1]
            jx, jy = (rng.uniform(-a.near_jit_xy, a.near_jit_xy) for _ in range(2))
            jz = rng.uniform(-a.near_jit_z, a.near_jit_z)
            dz = dz0
            while dz >= dz_min - 1e-9:
                pt_ = pd.G + np.array([jx, jy, max(dz + jz, dz_min)])
                q_, err, ang = R.ik(pt_, R.DOWN, pd.q, pd.roll)
                if err < 1e-3 and ang < 2.0:
                    return R.to_raw(q_), pt_, (jx, jy, float(pt_[2] - pd.G[2]))
                dz -= 0.005
            raise RuntimeError(f'product{t_} 위 근접 자세 IK 실패')

    def plan_for(idx):
        """idx 번째 에피소드: 채울 순서 order 에서 k 번째 칸이 목표, 그 앞 칸들은 차 있음.
        random_frac 확률로 '중간에 빈 칸이 있는 배치' — 이때도 목표는 항상 '순서상 첫 번째 빈 칸'
        (규칙이 하나여야 정책이 화면만 보고 목표를 알 수 있음)"""
        if near:
            if a.targets:
                t_ = a.targets[idx % len(a.targets)]
                nb = [n_ for n_ in (t_ - 1, t_ + 1) if 1 <= n_ <= 5]
                return t_, sorted(n_ for n_ in nb if random.random() < 0.5), 'near'
            return layouts[idx % len(layouts)]
        if a.targets:                                       # 부족한 칸만 더 찍기: 그 칸 앞까지 채운 순서대로 배치
            t_ = a.targets[idx % len(a.targets)]
            return t_, sorted(order[:order.index(t_)]), 'sequence'
        k = idx % len(order)
        if random.random() < a.random_frac:
            while True:                                      # 빈 칸이 중간에 끼는 배치 (최소 1칸은 빔)
                filled = sorted(s_ for s_ in order if random.random() < 0.5)
                empty = [s_ for s_ in order if s_ not in filled]
                if empty and filled and any(order.index(f_) > order.index(empty[0]) for f_ in filled):
                    break
            return empty[0], filled, 'gap'
        return order[k], sorted(order[:k]), 'sequence'

    def go_start(first):
        cur = right.wait_js()[:5]
        ok, zn, bad = right_path_ok(cur, q_start, 0.0, zones)
        try:
            if ok:
                right.move(q_start, a.g_open_r, '시작 자세로')
            else:
                right.send_points(right_route_to(cur, rp, q_start, 0.0, zones), '위로 들고 돌아서 시작 자세로')
                right.grip(a.g_open_r, '열기')
            return True
        except RuntimeError as e:
            print(f'  !! 시작 자세로 못 감: {e}')
            return False

    with Keys() as keys:
        try:
            if not go_start(True):
                return
            n_done = sum(1 for d in os.listdir(out) if d.startswith('episode_')) if os.path.isdir(out) else 0
            if near and not a.targets:                     # 80 가지 배치 순서는 이 방식으로 찍은 것만 세서 이어감
                n_old = n_done
                n_done = 0
                for d in (os.listdir(out) if os.path.isdir(out) else []):
                    try:
                        m_ = json.load(open(os.path.join(out, d, 'meta.json')))
                        n_done += m_.get('layout_scheme') == 'all80'
                    except Exception:
                        pass
                print(f'  폴더에 에피소드 {n_old} 개 (80 가지 배치 방식 {n_done} 개) → 배치 {n_done % 80 + 1}/80 부터')
            while True:
                idx = next_index(out)
                target, filled, kind = plan_for(n_done)
                ok_n, bad_n = count_eps(out)
                print(f'\n===== 에피소드 {idx} (성공 {ok_n}, 실패 {bad_n}) =====')
                print(f'  트레이 준비: 칸 {filled if filled else "없음"} 채움 / 칸 {target} 비움 → 목표 칸 {target}'
                      + ('  [중간 빈 칸 배치]' if kind == 'gap' else ''))
                if not keys.wait_enter('  트레이 맞추고, 완성품(플러그 쪽)을 오른팔 그리퍼에 넣고 Enter (q 종료)'):
                    break
                right.grip_hold(right.g_close, a.squeeze, '완성품 쥐기')
                near_info = None
                if near:
                    pz.occ = [(k_ + 1) in filled for k_ in range(5)]
                    try:
                        q_near, p_near, jit = near_target(target)
                        cur = right.wait_js()[:5]
                        right.send_points(right_route_to(cur, rp, q_near, ra.product_below, all_zones),
                                          f'IK 로 칸 {target} 위로 (완성품 들고)')
                        near_info = {'start_raw': np.asarray(q_near).tolist(), 'tip_mm': np.round(p_near * 1000, 1).tolist(),
                                     'jitter_mm': [round(jit[0] * 1000, 1), round(jit[1] * 1000, 1)],
                                     'above_place_mm': round(jit[2] * 1000, 1)}
                        print(f"  칸 {target} 위 도착: 손끝 {near_info['tip_mm']} mm, 무작위 {near_info['jitter_mm']} mm, "
                              f"놓는 자세보다 {near_info['above_place_mm']} mm 위")
                    except RuntimeError as e:
                        print(f'  !! 근접 자세로 못 감: {e} → 이 배치 건너뜀 (완성품은 시작 자세에서 계속 쥐고 있음)')
                        n_done += 1
                        continue
                for s_ in range(int(a.countdown), 0, -1):
                    print(f'  {s_}...', flush=True); time.sleep(1.0)
                if not gate_wait(a, [right], keys):
                    break
                ep_dir = os.path.join(out, f'episode_{idx:06d}')
                res, T, S, A, AGE, stale = record_episode(a, [right], cams, keys, ep_dir)
                right.gate = False
                right.release_cmd()
                print('  ■ 텔레옵 끊김')
                if res == 'left' or len(T) < 10:
                    import shutil
                    shutil.rmtree(ep_dir, ignore_errors=True)
                    print('  ✗ 버림 (같은 칸으로 다시)')
                else:
                    np.savez_compressed(os.path.join(ep_dir, 'data.npz'), t=T, state=S, action=A, frame_age=AGE)
                    meta = {'episode': idx, 'task': f'place product into slot {target}', 'success': res == 'right',
                            'target_slot': target, 'filled_slots': filled, 'layout': kind, 'order': order,
                            'frames': int(len(T)), 'fps': a.fps, 'duration': float(T[-1]), 'skipped_frames': int(stale),
                            'cameras': [c.name for c in cams], 'state_names': [f'right_{j}' for j in JOINTS],
                            'start_raw': (near_info['start_raw'] if near_info else q_start.tolist()),
                            'right_j4_offset_rad': float(R.OFF[3]),
                            'time': time.strftime('%Y-%m-%d %H:%M:%S')}
                    if near_info:
                        meta['near'] = near_info
                    meta['teleop'] = 'rel' if a.rel else 'abs'
                    if near and not a.targets:
                        meta['layout_scheme'] = 'all80'
                    meta['teleop_offset_rad'] = np.round(right.offset[:5], 5).tolist()
                    json.dump(meta, open(os.path.join(ep_dir, 'meta.json'), 'w'), ensure_ascii=False, indent=1)
                    print(f"  ✓ 저장 {ep_dir} ({'성공' if res == 'right' else '실패로 표시'})")
                    n_done += 1
                while not go_start(False):
                    print('  t: 오른팔 텔레옵 잠깐 켜기/끄기 (위쪽 빈 곳으로 옮기기), Enter: 다시 시도, q: 종료')
                    keys.flush()
                    while True:
                        k = keys.get(0.1)
                        if k == 't':
                            if right.gate:
                                right.gate = False; right.release_cmd(); print('  ■ 텔레옵 끔')
                            else:
                                right.connect(a.ramp); print('  ▶ 텔레옵 켬')
                        elif k == 'enter' and not right.gate:
                            break
                        elif k == 'q':
                            return
        except KeyboardInterrupt:
            print('\n중단')
        except RuntimeError as e:
            print(f'\n정지: {e}')
        finally:
            right.gate = False
            for c in cams:
                c.stop()
            right.close()
            ok_n, bad_n = count_eps(out)
            print(f'\n저장된 에피소드: 성공 {ok_n}, 실패 {bad_n}  ({out})')


def left_path_ok(q0, q1, carrying):
    return L.joint_path_ok(np.asarray(q0, float), np.asarray(q1, float), carrying)


def right_path_ok(q0_raw, q1_raw, below, zones):
    return R.joint_path_ok(R.to_model(q0_raw), R.to_model(q1_raw), below, zones)


# ---------------------------------------------------------------- 카메라
class Cam(threading.Thread):
    def __init__(self, name, dev, w, h, fps, exposure):
        super().__init__(daemon=True)
        import cv2
        self.cv2, self.name, self.dev = cv2, name, dev
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        if exposure is not None:                         # 자동 노출 끄기 (어두우면 fps 떨어지는 것 방지)
            self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
            self.cap.set(cv2.CAP_PROP_EXPOSURE, exposure)
        if not self.cap.isOpened():
            sys.exit(f'카메라 {name} ({dev}) 를 열 수 없음 (다른 프로그램이 쓰는 중? omx_slot_cam 끄기)')
        self.frame, self.stamp, self.run_ = None, 0.0, True
        self.size = (w, h)

    def run(self):
        while self.run_:
            ok, f = self.cap.read()
            if ok:
                if (f.shape[1], f.shape[0]) != self.size:
                    f = self.cv2.resize(f, self.size)
                self.frame, self.stamp = f, time.time()

    def stop(self):
        self.run_ = False
        self.join(timeout=1.0)                              # 읽는 중에 release 하면 cv2 에러 → 스레드 끝난 뒤 해제
        self.cap.release()


# ---------------------------------------------------------------- 팔 하나 (자기 도메인의 rclpy 컨텍스트)
class ArmIO:
    def __init__(self, name, key, dom_follower, dom_leader, a):
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.executors import SingleThreadedExecutor
        from control_msgs.action import FollowJointTrajectory
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectory
        self.rclpy, self.name, self.a = rclpy, name, a
        self.FJT = FollowJointTrajectory
        self.js, self.js_t = None, 0.0
        self.lead, self.lead_t, self.lead_msg = None, 0.0, None
        self.gate = False
        # 팔로워 도메인
        self.ctx_f = rclpy.Context()
        rclpy.init(context=self.ctx_f, domain_id=dom_follower)
        self.nf = rclpy.create_node(f'omx_bi_record_{key}_f', context=self.ctx_f)   # 노드 이름은 영문만
        self.nf.create_subscription(JointState, a.js_topic, self._on_js, 20)
        self.ac = ActionClient(self.nf, FollowJointTrajectory, a.action)
        self.pub = self.nf.create_publisher(JointTrajectory, a.cmd_topic, 10)
        self.ex_f = SingleThreadedExecutor(context=self.ctx_f)
        self.ex_f.add_node(self.nf)
        # 리더 도메인
        self.ctx_l = rclpy.Context()
        rclpy.init(context=self.ctx_l, domain_id=dom_leader)
        self.nl = rclpy.create_node(f'omx_bi_record_{key}_l', context=self.ctx_l)
        self.nl.create_subscription(JointTrajectory, a.leader_topic, self._on_leader, 20)
        self.ex_l = SingleThreadedExecutor(context=self.ctx_l)
        self.ex_l.add_node(self.nl)
        for ex in (self.ex_f, self.ex_l):
            threading.Thread(target=ex.spin, daemon=True).start()
        self.arm_cmd = None
        self.grip_cmd = None             # 마지막 그리퍼 명령 (전류제어 그리퍼라 측정값을 다시 명령하면 쥐는 힘이 빠짐)
        self.lead_names = None
        self.ramp_t0, self.ramp_T, self.ramp_from = 0.0, 0.0, None   # 천천히 연결: ramp_T 동안 팔로워 자세 → 리더 자세
        self.g_floor = None              # 그리퍼 명령 하한 (부품에 닿은 위치 - squeeze)
        side = 'r' if key == 'right' else 'l'
        self.g_min = getattr(a, f'g_min_{side}', None)      # 그리퍼 절대 하한: 빈손으로 닫아도 패드끼리 밀어붙이지 않게
        self.g_close = getattr(a, f'g_close_{side}', getattr(a, 'g_close', 0.0))   # 쥐기 목표 (패드에 맞춘 값)
        self.sent = None                 # 텔레옵 때 팔로워로 실제로 보낸 명령
        self.offset = np.zeros(6)        # 상대 텔레옵: 팔로워 명령 = 리더 + offset (연결 순간 차이를 그대로 유지)

    def _on_js(self, msg):
        d = dict(zip(msg.name, msg.position))
        if all(j in d for j in JOINTS):
            self.js, self.js_t = np.array([d[j] for j in JOINTS]), time.time()

    def _on_leader(self, msg):
        if not msg.points:
            return
        self.lead_names = list(msg.joint_names)
        d = dict(zip(msg.joint_names, msg.points[-1].positions))
        if all(j in d for j in JOINTS):
            self.lead, self.lead_t, self.lead_msg = np.array([d[j] for j in JOINTS]), time.time(), msg
            if self.gate:                                   # 연결 중이면 팔로워로 전달
                from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
                u = (time.time() - self.ramp_t0) / self.ramp_T if self.ramp_T > 0 else 1.0
                tgt = self.lead + self.offset
                cmd = tgt.copy()
                if u < 1.0 and self.ramp_from is not None:  # 천천히 연결: 시작 자세와 리더 사이를 min-jerk 로 섞음
                    cmd = self.ramp_from + (tgt - self.ramp_from) * L.minjerk(max(0.0, u))
                if self.g_floor is not None:                # 그리퍼를 부품보다 깊게 누르지 않게 (과부하로 토크 꺼짐 방지)
                    cmd[5] = max(cmd[5], self.g_floor)
                if self.g_min is not None:                  # 빈손일 때 패드끼리 밀어붙이지 않게
                    cmd[5] = max(cmd[5], self.g_min)
                out = JointTrajectory()
                out.joint_names = JOINTS
                pt = JointTrajectoryPoint()
                pt.positions = [float(v) for v in cmd]
                tfs = getattr(msg.points[-1], 'time_from_start', None)
                if tfs is not None:
                    pt.time_from_start = tfs
                out.points = [pt]
                self.pub.publish(out)
                self.sent = cmd                             # 실제로 보낸 명령 = 녹화하는 action

    def connect(self, T, rel=False):
        """천천히 연결 시작: 지금 팔로워 자세(그리퍼는 마지막 명령)에서 T 초 동안 리더 자세로.
        rel=True: 상대 텔레옵. 팔 5축은 연결 순간의 (팔로워 명령 - 리더) 차이를 끝까지 더해서 보냄
                  → 리더를 정확히 못 맞춰도 팔로워가 튀지 않고 지금 자리에서 리더 움직임만큼 따라감 (그리퍼는 절대값)"""
        cur = self.js.copy()
        if self.arm_cmd is not None:
            cur[:5] = self.arm_cmd                         # 처짐 말고 명령 자세 기준
        if self.grip_cmd is not None:
            cur[5] = self.grip_cmd
        self.offset = np.zeros(6)
        if rel and self.lead is not None:
            self.offset[:5] = cur[:5] - self.lead[:5]
        self.ramp_from, self.ramp_t0, self.ramp_T = cur, time.time(), T
        self.gate = True

    def wait_js(self, timeout=5.0):
        t0 = time.time()
        while self.js is None:
            if time.time() - t0 > timeout:
                sys.exit(f'{self.name}: {self.a.js_topic} 못 받음 (팔로워 launch, ROS_DOMAIN_ID 확인)')
            time.sleep(0.05)
        return self.js.copy()

    def send(self, q_arm_raw, grip, T, label):
        """현재 측정값 → 목표까지 min-jerk (로봇 원래 값)"""
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        cur = self.wait_js()
        q0 = cur[:5] if self.arm_cmd is None else self.arm_cmd
        g0 = cur[5] if self.grip_cmd is None else self.grip_cmd
        q1 = q0 if q_arm_raw is None else np.asarray(q_arm_raw, float)
        g1 = g0 if grip is None else float(grip)
        if self.g_min is not None:
            g1 = max(g1, self.g_min)
        n = max(3, int(round(T / 0.1)))
        traj = JointTrajectory()
        traj.joint_names = JOINTS
        for i in range(1, n + 1):
            u = L.minjerk(i / n)
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in (q0 + (q1 - q0) * u)] + [float(g0 + (g1 - g0) * u)]
            if getattr(self.a, 'smooth_traj', True):         # 속도도 같이 → 컨트롤러가 점 사이를 곡선으로 (계단식 떨림 줄임)
                x = i / n
                du = (30 * x ** 2 - 60 * x ** 3 + 30 * x ** 4) / T
                pt.velocities = [float(v) for v in (q1 - q0) * du] + [float((g1 - g0) * du)]
            t = T * i / n
            pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            traj.points.append(pt)
        traj.points[-1].velocities = [0.0] * 6
        goal = self.FJT.Goal()
        goal.trajectory = traj
        if not self.ac.wait_for_server(timeout_sec=5.0):
            raise RuntimeError(f'{self.name}: 액션 서버 {self.a.action} 없음')
        fut = self.ac.send_goal_async(goal)
        while not fut.done():
            time.sleep(0.01)
        gh = fut.result()
        if not gh.accepted:
            raise RuntimeError(f'{self.name} {label}: 궤적 거부됨')
        rf = gh.get_result_async()
        while not rf.done():
            time.sleep(0.01)
        self.arm_cmd, self.grip_cmd = q1, g1
        print(f'  ✓ {self.name} {label} ({T:.1f}s)')

    def send_points(self, pts_raw, label):
        """[(q_arm_raw, dt)] 경로를 그대로 (그리퍼는 마지막 명령 유지)"""
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        cur = self.wait_js()
        g = cur[5] if self.grip_cmd is None else self.grip_cmd
        traj = JointTrajectory()
        traj.joint_names = JOINTS
        q_start = np.asarray(cur[:5] if self.arm_cmd is None else self.arm_cmd, float)
        Q = [q_start] + [np.asarray(q, float) for q, _ in pts_raw]
        Ts = np.concatenate([[0.0], np.cumsum([dt for _, dt in pts_raw])])
        smooth = getattr(self.a, 'smooth_traj', True)
        for i, (q, dt) in enumerate(pts_raw, start=1):
            t = float(Ts[i])
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q] + [float(g)]
            if smooth:                                       # 앞뒤 점 차이로 속도 (마지막 점은 0) → 점 사이를 곡선으로 이음
                if i < len(Q) - 1:
                    v = (Q[i + 1] - Q[i - 1]) / max(Ts[i + 1] - Ts[i - 1], 1e-3)
                else:
                    v = np.zeros(5)
                pt.velocities = [float(x) for x in v] + [0.0]
            pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            traj.points.append(pt)
        t = float(Ts[-1])
        traj.points[-1].velocities = [0.0] * 6
        goal = self.FJT.Goal()
        goal.trajectory = traj
        if not self.ac.wait_for_server(timeout_sec=5.0):
            raise RuntimeError(f'{self.name}: 액션 서버 없음')
        fut = self.ac.send_goal_async(goal)
        while not fut.done():
            time.sleep(0.01)
        gh = fut.result()
        if not gh.accepted:
            raise RuntimeError(f'{self.name} {label}: 궤적 거부됨')
        rf = gh.get_result_async()
        while not rf.done():
            time.sleep(0.01)
        self.arm_cmd, self.grip_cmd = np.asarray(pts_raw[-1][0], float), g
        print(f'  ✓ {self.name} {label} ({t:.1f}s)')

    def move(self, q_raw, grip, label, vel=0.6):
        cur = self.wait_js()
        q0 = cur[:5] if self.arm_cmd is None else self.arm_cmd
        T = max(1.0, 1.875 * float(np.max(np.abs(np.asarray(q_raw) - q0))) / vel)
        self.send(q_raw, grip, T, label)

    def grip(self, g, label):
        self.g_floor = None
        self.send(None, g, 0.45 if getattr(self.a, 'grip_fast', True) else 0.8, label)

    def set_grip_target(self, g):
        """다음 궤적(send_points)과 함께 그리퍼를 이 값으로 (이동하면서 열기 → 따로 멈춰서 여는 시간 없앰)"""
        self.g_floor = None
        self.grip_cmd = float(g)

    def grip_hold(self, g_close, squeeze, label):
        """쥐기: 끝까지 닫아 부품에 닿게 한 뒤, 닿은 위치보다 squeeze 만큼만 더 닫힌 값으로 유지.
        목표를 0 으로 계속 두면 전류가 한계까지 계속 흘러 모터가 데워지고 과부하로 토크가 꺼짐(그리퍼 풀림)"""
        self.g_floor = None
        fast = getattr(self.a, 'grip_fast', True)
        self.send(None, g_close, 0.5 if fast else 0.8, label)
        if fast:                                             # 그리퍼가 멈출 때까지만 기다림 (최대 0.4 s)
            t0, prev = time.time(), float(self.wait_js()[5])
            while time.time() - t0 < 0.4:
                time.sleep(0.05)
                cur_g = float(self.wait_js()[5])
                if abs(cur_g - prev) < 0.003:
                    break
                prev = cur_g
        else:
            time.sleep(0.3)
        g_touch = float(self.wait_js()[5])
        hold = max(g_close, g_touch - squeeze)
        self.send(None, hold, 0.15 if fast else 0.3, f'{label} 힘 줄이기 (닿은 {g_touch:.3f} → 유지 {hold:.3f})')
        self.g_floor = hold
        return g_touch

    def release_cmd(self):
        """텔레옵 끝난 뒤: 팔은 측정 위치에서 다시 시작, 그리퍼는 리더가 마지막으로 보낸 명령 유지"""
        self.arm_cmd = None
        src = self.sent if self.sent is not None else self.lead
        self.grip_cmd = float(src[5]) if src is not None else None
        self.sent = None

    def close(self):
        for n_, c in ((self.nf, self.ctx_f), (self.nl, self.ctx_l)):
            try:
                n_.destroy_node()
                self.rclpy.shutdown(context=c)
            except Exception:
                pass


# ---------------------------------------------------------------- 키보드
class Keys:
    def __enter__(self):
        self.old = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        return self

    def __exit__(self, *a):
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old)

    def get(self, timeout=0.0):
        fd = sys.stdin.fileno()                             # sys.stdin.read 는 버퍼링돼서 방향키 3바이트가 select 에 안 잡힘 → os.read
        if not select.select([fd], [], [], timeout)[0]:
            return None
        c = os.read(fd, 1).decode(errors='ignore')
        if c == '\x1b':                                     # 방향키: ESC [ A/B/C/D
            seq = ''
            while select.select([fd], [], [], 0.05)[0] and len(seq) < 2:
                seq += os.read(fd, 1).decode(errors='ignore')
            return {'[A': 'up', '[B': 'down', '[C': 'right', '[D': 'left'}.get(seq, 'esc')
        return {'\n': 'enter', '\r': 'enter', ' ': 'space'}.get(c, c)

    def flush(self):
        termios.tcflush(sys.stdin, termios.TCIFLUSH)

    def wait_enter(self, msg):
        self.flush()
        print(msg, flush=True)
        while True:
            k = self.get(0.1)
            if k == 'enter':
                return True
            if k == 'q':
                return False


# ---------------------------------------------------------------- 녹화
def next_index(out):
    os.makedirs(out, exist_ok=True)
    ids = [int(d.split('_')[1]) for d in os.listdir(out) if d.startswith('episode_') and d.split('_')[1].isdigit()]
    return max(ids) + 1 if ids else 0


def count_eps(out):
    ok = bad = 0
    for d in os.listdir(out) if os.path.isdir(out) else []:
        p = os.path.join(out, d, 'meta.json')
        if os.path.exists(p):
            if json.load(open(p)).get('success'):
                ok += 1
            else:
                bad += 1
    return ok, bad


def record_episode(a, arms, cams, keys, ep_dir, on_key=None):
    """on_key(k): 끝내는 키(→ ← ↓) 말고 다른 키를 눌렀을 때 호출. arm.scripted=True 인 팔은 리더 없이 프로그램이 명령(sent)을 줌"""
    import cv2
    os.makedirs(ep_dir, exist_ok=True)
    writers = {c.name: cv2.VideoWriter(os.path.join(ep_dir, f'{c.name}.mp4'), cv2.VideoWriter_fourcc(*'mp4v'),
                                       a.fps, c.size) for c in cams}
    T, S, A, AGE = [], [], [], []
    dt = 1.0 / a.fps
    t0 = time.time()
    t_next = t0
    stale = 0
    result = None
    print('  ● 녹화 중  (→ 저장 / ← 버림 / ↓ 실패로 저장)', flush=True)
    while result is None:
        now = time.time()
        if now >= t_next:
            t_next += dt
            if now - t_next > dt:                           # 밀렸으면 따라잡지 말고 다음 틱으로
                t_next = now + dt
            ages = [now - c.stamp for c in cams]
            js_age = max(now - x.js_t for x in arms)
            ld_age = max([now - x.lead_t for x in arms if not getattr(x, 'scripted', False)] or [0.0])
            if max(ages + [js_age]) > a.max_age or ld_age > a.max_age_leader:
                stale += 1                                   # 오래된 값이 섞이면 이 프레임은 건너뜀
                if stale % 30 == 1:
                    print(f'  (경고) 오래된 값: 카메라 {[round(x, 2) for x in ages]} s, 관절 {js_age:.2f} s, 리더 {ld_age:.2f} s')
            else:
                T.append(now - t0)
                S.append(np.concatenate([x.js for x in arms]))
                A.append(np.concatenate([x.sent if x.sent is not None else x.lead for x in arms]))
                AGE.append(ages)
                for c in cams:
                    writers[c.name].write(c.frame)
        k = keys.get(0.002)
        if k in ('right', 'left', 'down'):
            result = k
        elif k is not None and on_key is not None:
            on_key(k)
    for w in writers.values():
        w.release()
    n = len(T)
    dur = T[-1] if T else 0
    print(f'  ■ 녹화 끝: {n} 프레임, {dur:.1f} s ({n / max(dur, 1e-6):.1f} Hz), 건너뛴 프레임 {stale}')
    return result, np.array(T), np.array(S), np.array(A), np.array(AGE), stale


def gate_wait(a, arms, keys):
    """리더 두 개가 팔로워 자세에 맞을 때까지 관절 차이 표시 → 맞으면 연결"""
    print('  리더를 준비 자세 근처에 두고 그리퍼를 쥐세요 (팔 관절 < %.0f°) — q 취소' % a.match_deg)
    ok_since = None
    while True:
        k = keys.get(0.05)
        if k == 'q':
            return False
        rows, all_ok = [], True
        for arm in arms:
            if arm.lead is None or time.time() - arm.lead_t > 0.5:
                why = '리더 신호 없음' if arm.lead_names is None else f'리더 관절 이름 {arm.lead_names} (그리퍼 포함 6개 필요)'
                rows.append(f'{arm.name}: {why}'); all_ok = False
                continue
            d = arm.lead - arm.js
            dj = np.degrees(np.abs(d[:5]))
            g_ok = d[5] < a.match_grip                       # 리더 그리퍼가 팔로워보다 더 열려 있으면 안 됨 (부품 떨어짐)
            lim = a.match_deg_rel if a.rel else a.match_deg   # 상대 텔레옵은 차이를 그대로 유지하니 느슨하게
            ok = dj.max() < lim and g_ok
            all_ok &= ok
            rows.append(f'{arm.name}: 최대 {dj.max():3.0f}°' + ('' if g_ok else ' 리더 그리퍼를 쥐세요') + (' ✓' if ok else ''))
        sys.stdout.write('\r  ' + '  |  '.join(rows) + '      ')
        sys.stdout.flush()
        if all_ok:
            ok_since = ok_since or time.time()
            if time.time() - ok_since > 0.3:
                for x in arms:
                    x.connect(a.ramp, rel=a.rel)
                if a.rel:
                    offs = '  '.join(f'{x.name} 차이 {np.round(np.degrees(x.offset[:5])).astype(int).tolist()}°' for x in arms)
                    print(f'\a\n  ▶ 상대 텔레옵 연결: 팔로워는 지금 자리에서 리더 움직임만큼만 따라감 ({offs})')
                else:
                    print(f'\a\n  ▶ 텔레옵 연결 ({a.ramp:.1f} s 동안 천천히 따라감)')
                time.sleep(a.ramp + 0.2)
                return True
        else:
            ok_since = None


def build_parser():
    """녹화 인자 (omx_place_test.py 도 같은 인자를 씀)"""
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=['insert', 'place'], default='insert',
                    help='insert: 양팔 결합 시연 (기본) / place: 오른팔 완성품 꽂기 시연')
    ap.add_argument('--place-start', type=float, nargs=5, default=None,
                    help='place: 시작 자세 (오른팔 로봇 값 rad). 기본: ready_R (티칭에서 계산). '
                         '예전 기체 값 [-0.82826, -0.44567, 0.06392, -1.34578, -0.72133] 은 새 오른팔에 쓰면 안 됨')
    ap.add_argument('--order', type=int, nargs='+', default=[1, 2, 3, 4, 5],
                    help='place: 칸을 채우는 순서 (먼저 채울 칸부터). 시작 자세에서 먼 칸부터 채우는 것을 추천')
    ap.add_argument('--targets', type=int, nargs='+', default=None,
                    help='place: 이 칸들만 돌아가며 찍기 (부족한 칸 보충용, 예: --targets 4 5 4)')
    ap.add_argument('--random-frac', type=float, default=0.3,
                    help='place: 이 비율만큼은 중간에 빈 칸이 있는 배치 (목표는 항상 순서상 첫 번째 빈 칸)')
    ap.add_argument('--teach-left', default='teach_left.yaml')
    ap.add_argument('--teach-right', default='teach_right.yaml')
    ap.add_argument('--out', default='episodes')
    ap.add_argument('--task', default='bimanual insert plug into socket at M')
    ap.add_argument('--place-out', default='episodes_place', help='place: 저장 폴더')
    ap.add_argument('--place-near', action='store_true',
                    help='place: IK 로 목표 칸 위까지 가서 마지막 꽂기만 텔레옵 녹화 (옆 칸 빈/참 조합을 고르게 배치)')
    ap.add_argument('--near-clear', type=float, default=0.015,
                    help='place-near: 시작할 때 들고 있는 완성품 바닥이 옆 칸 완성품 윗면보다 이만큼 위 (m)')
    ap.add_argument('--near-jit-xy', type=float, default=0.006, help='place-near: 시작점 xy 무작위 (m, ±)')
    ap.add_argument('--near-jit-z', type=float, default=0.005, help='place-near: 시작점 높이 무작위 (m, ±)')
    ap.add_argument('--r-transit-z', type=float, default=None,
                    help='오른팔 칸 사이 이동 높이 (m). 기본: place-near 면 0.165, 아니면 0.155')
    ap.add_argument('--r-in', type=float, default=None,
                    help='오른팔 돌아가는 원 반지름 (m). 기본: place-near 면 0.135, 아니면 0.12')
    ap.add_argument('--zone-margin', type=float, default=0.008,
                    help='place-near: 완성품 들고 이동할 때 옆 완성품 윗면보다 최소 이만큼 위로 지나가게 검사 (m)')
    ap.add_argument('--teleop', choices=['auto', 'abs', 'rel'], default='auto',
                    help='abs: 리더 자세 그대로 / rel: 연결 순간 차이를 유지(팔로워가 안 튐) / auto: place-near 면 rel, 아니면 abs')
    ap.add_argument('--match-deg-rel', type=float, default=35.0, help='상대 텔레옵 연결 조건: 리더·팔로워 관절 차이 (deg)')
    ap.add_argument('--dom-left', type=int, default=96)
    ap.add_argument('--dom-right', type=int, default=97)
    ap.add_argument('--dom-left-leader', type=int, default=98)
    ap.add_argument('--dom-right-leader', type=int, default=99)
    ap.add_argument('--js-topic', default='/joint_states')
    ap.add_argument('--action', default='/arm_controller/follow_joint_trajectory')
    ap.add_argument('--leader-topic', default='/leader/joint_trajectory', help='리더가 내보내는 토픽 (리더 도메인)')
    ap.add_argument('--cmd-topic', default='/leader/joint_trajectory', help='팔로워가 받는 토픽 (팔로워 도메인)')
    ap.add_argument('--cam-top', default='/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._HCAM01Q_SN0001-video-index0')
    ap.add_argument('--cam-left-wrist', default='/dev/v4l/by-path/pci-0000:05:00.4-usb-0:1.4:1.0-video-index0')
    ap.add_argument('--cam-right-wrist', default='/dev/v4l/by-path/pci-0000:05:00.4-usb-0:1.1:1.0-video-index0')
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--height', type=int, default=480)
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--exposure', type=float, default=None, help='카메라 노출 고정값 (기본: 자동)')
    ap.add_argument('--max-age', type=float, default=0.1, help='카메라·관절 값이 이보다 오래되면 프레임 건너뜀 (s)')
    ap.add_argument('--max-age-leader', type=float, default=0.15)
    ap.add_argument('--match-deg', type=float, default=20.0, help='연결 조건: 리더·팔로워 관절 차이 (deg)')
    ap.add_argument('--match-grip', type=float, default=0.05, help='연결 조건: 리더 그리퍼가 팔로워보다 이만큼 이상 열려 있으면 안 됨')
    ap.add_argument('--ramp', type=float, default=1.5, help='연결 후 리더 자세까지 천천히 따라가는 시간 (s). 녹화는 그 뒤부터')
    ap.add_argument('--countdown', type=float, default=3.0)
    ap.add_argument('--ready-dth-l', type=float, default=12.0, help='ready_L: M 앞 원호 각도 (deg)')
    ap.add_argument('--ready-dth-r', type=float, default=-35.0, help='ready_R: M 방향에서 이 각도 (deg)')
    ap.add_argument('--jitter', type=float, default=0.0, help='준비 자세 관절에 매번 더하는 랜덤 (deg, 0 이면 끔)')
    ap.add_argument('--product-zone', action='store_true',
                    help='오른팔 경로 검사에 완성품 트레이도 넣기 (기본: 안 넣음, teach_right.yaml 의 product 칸이 정확할 때만)')
    ap.add_argument('--g-open-l', type=float, default=0.28)
    ap.add_argument('--g-open-r', type=float, default=0.88, help='새 오른팔(2026-12): 평소 열림 0.69, 쥔 값 0.13')
    ap.add_argument('--g-close', type=float, default=0.0)
    ap.add_argument('--g-close-l', type=float, default=0.0, help='왼팔 쥐기 목표 (패드에 맞춤)')
    ap.add_argument('--g-close-r', type=float, default=0.0, help='오른팔 쥐기 목표: 새 오른팔 쥔 값 약 0.13, 빈손 닿음 약 -0.03')
    ap.add_argument('--g-min-l', type=float, default=None, help='왼팔 그리퍼 절대 하한 (빈손 닫힘 보호)')
    ap.add_argument('--g-min-r', type=float, default=0.0, help='오른팔 그리퍼 절대 하한 (빈손 패드 닿음 -0.03 보다 덜)')
    ap.add_argument('--squeeze', type=float, default=0.03,
                    help='부품에 닿은 위치보다 이만큼만 더 닫아서 유지 (rad). 미끄러지면 키우고, 모터가 데워지면 줄이기')
    ap.add_argument('--home-l', type=float, nargs=5, default=[0.0, -1.55, 1.45, 1.45, 0.0])
    ap.add_argument('--no-smooth', dest='smooth_traj', action='store_false',
                    help='IK 궤적에 속도값 안 넣기 (예전 방식, 점 사이 직선)')
    ap.add_argument('--slow-grip', dest='grip_fast', action='store_false', help='그리퍼 대기 시간 예전처럼 길게')
    return ap


def finish_args(a):
    a.rel = a.teleop == 'rel' or (a.teleop == 'auto' and a.mode == 'place' and a.place_near)
    if a.mode == 'place' and a.place_near:                # 완성품 들고 옆 칸 위를 지나가니 더 높이·바깥으로 (IK 확인된 조합)
        a.r_transit_z = 0.165 if a.r_transit_z is None else a.r_transit_z
        a.r_in = 0.135 if a.r_in is None else a.r_in
    return a


def main():
    a = finish_args(build_parser().parse_args())

    print('준비 자세 계산...')
    rp = ready_poses(a)
    print(f"  ready_L 손끝 {np.round(rp['pL'] * 1000, 1)} mm (왼팔 기준), ready_R 손끝 {np.round(rp['pR'] * 1000, 1)} mm (오른팔 기준)")
    zones = rp['right_P']['zones']
    for z in zones:
        z.occ = [True] * len(z.occ)
    if not a.product_zone:                                         # 완성품 쪽은 따로 모방학습 → 기본은 검사 안 함
        zones = [z for z in zones if z.name != '완성품 트레이']
    prod_below = rp['right_args'].product_below
    home_l = np.array(a.home_l, float)
    tuck_l = home_l.copy(); tuck_l[0] = rp['qL'][0]               # 홈 자세에서 1축만 ready_L 방향으로

    cams = []
    for name, dev in (('top', a.cam_top), ('left_wrist', a.cam_left_wrist), ('right_wrist', a.cam_right_wrist)):
        if dev and dev != 'none':
            c = Cam(name, dev, a.width, a.height, a.fps, a.exposure); c.start(); cams.append(c)
    print(f"카메라: {', '.join(f'{c.name}={c.dev}' for c in cams) or '없음'}")

    if a.mode == 'place':
        a.out = a.place_out if a.out == 'episodes' else a.out
        run_place(a, cams, rp, zones)
        return
    left = ArmIO('왼팔', 'left', a.dom_left, a.dom_left_leader, a)
    right = ArmIO('오른팔', 'right', a.dom_right, a.dom_right_leader, a)
    left.wait_js(); right.wait_js()
    print('팔로워 두 대 연결 OK')

    rng = np.random.default_rng()

    def go_ready(first):
        jl = np.radians(rng.uniform(-a.jitter, a.jitter, 5)) if a.jitter > 0 else np.zeros(5)
        jr = np.radians(rng.uniform(-a.jitter, a.jitter, 5)) if a.jitter > 0 else np.zeros(5)
        qL = rp['qL'] + jl
        qR = rp['qR_raw'] + jr
        # 오른팔 먼저 (완성품을 들고 있을 수 있음 → 트레이 영역 검사)
        cur_r = right.wait_js()[:5]
        below = 0.0 if first else prod_below
        ok, zn, pt = right_path_ok(cur_r, qR, below, zones)
        if ok:
            right.move(qR, None if not first else a.g_open_r, 'ready_R 로')
        else:                                   # 바로 가면 트레이 위를 지남 → 위로 들고 안쪽으로 돌아서
            try:
                right.send_points(right_reset_path(cur_r, rp, below, zones), '위로 들고 안쪽으로 돌아 ready_R 로')
                if a.jitter > 0:
                    right.move(qR, None, 'ready_R 흔들기')
                if first:
                    right.grip(a.g_open_r, '열기')
            except RuntimeError as e:
                print(f'  !! 오른팔 → ready_R: {e}')
                return 'right'
        # 왼팔: (홈 근처) → 홈 → 1축 돌리기 → ready_L
        cur_l = left.wait_js()[:5]
        for tgt, lab in ((home_l, '홈'), (tuck_l, '1축 돌리기'), (qL, 'ready_L 로')):
            ok, bad = left_path_ok(cur_l, tgt, False)
            if not ok and lab != '홈':
                print(f'  !! 왼팔 {lab}: 받침대 영역 {np.round(bad * 1000)} mm'); return 'left'
            left.move(tgt, a.g_open_l, lab)
            cur_l = tgt
        return True

    with Keys() as keys:
        try:
            if go_ready(True) is not True:
                print('  준비 자세로 못 감. 팔을 옮긴 뒤 다시 실행하세요.')
                return
            while True:
                ok_n, bad_n = count_eps(a.out)
                print(f'\n===== 에피소드 {next_index(a.out)} (지금까지 성공 {ok_n}, 실패 {bad_n}) =====')
                if not keys.wait_enter('  왼팔 그리퍼에 소켓을 넣고 Enter (q 종료)'):
                    break
                left.grip_hold(left.g_close, a.squeeze, '소켓 쥐기')
                if not keys.wait_enter('  오른팔 그리퍼에 플러그를 넣고 Enter (q 종료)'):
                    break
                right.grip_hold(right.g_close, a.squeeze, '플러그 쥐기')
                time.sleep(0.4)
                print(f"  쥔 값: 왼 {left.js[5]:.3f}, 오 {right.js[5]:.3f}")
                for s_ in range(int(a.countdown), 0, -1):
                    print(f'  {s_}...', flush=True); time.sleep(1.0)
                if not gate_wait(a, [left, right], keys):
                    break
                idx = next_index(a.out)
                ep_dir = os.path.join(a.out, f'episode_{idx:06d}')
                res, T, S, A, AGE, stale = record_episode(a, [left, right], cams, keys, ep_dir)
                left.gate = right.gate = False                     # 텔레옵 끊기 (팔로워는 마지막 명령 위치 유지)
                left.release_cmd(); right.release_cmd()
                print('  ■ 텔레옵 끊김')
                if res == 'left' or len(T) < 10:
                    import shutil
                    shutil.rmtree(ep_dir, ignore_errors=True)
                    print('  ✗ 버림')
                else:
                    np.savez_compressed(os.path.join(ep_dir, 'data.npz'), t=T, state=S, action=A, frame_age=AGE)
                    meta = {'episode': idx, 'task': a.task, 'success': res == 'right', 'frames': int(len(T)),
                            'fps': a.fps, 'duration': float(T[-1]), 'skipped_frames': int(stale),
                            'cameras': [c.name for c in cams], 'state_names': [f'{s}_{j}' for s in ('left', 'right') for j in JOINTS],
                            'ready_L': rp['qL'].tolist(), 'ready_R_raw': rp['qR_raw'].tolist(), 'jitter_deg': a.jitter,
                            'right_j4_offset_rad': float(R.OFF[3]), 'time': time.strftime('%Y-%m-%d %H:%M:%S')}
                    json.dump(meta, open(os.path.join(ep_dir, 'meta.json'), 'w'), ensure_ascii=False, indent=1)
                    print(f"  ✓ 저장 {ep_dir} ({'성공' if res == 'right' else '실패로 표시'})")
                # 리셋
                while True:
                    r_ = go_ready(False)
                    if r_ is True:
                        break
                    arm = left if r_ == 'left' else right
                    print(f'  → {arm.name}을 손으로(리더로) 옮겨야 함. t: {arm.name} 텔레옵 잠깐 켜기/끄기, Enter: 다시 시도, q: 종료')
                    keys.flush()
                    while True:
                        k = keys.get(0.1)
                        if k == 't':
                            if arm.gate:
                                arm.gate = False; arm.release_cmd(); print(f'  ■ {arm.name} 텔레옵 끔')
                            elif arm.lead is not None and arm.lead[5] - arm.js[5] < a.match_grip:
                                arm.connect(a.ramp); print(f'  ▶ {arm.name} 텔레옵 켬 (리더로 위쪽 빈 곳으로 옮긴 뒤 t)')
                            else:
                                print('  리더 그리퍼를 쥔 상태에서 t (부품 떨어짐 방지)')
                        elif k == 'enter' and not arm.gate:
                            break
                        elif k == 'q':
                            return
                if not keys.wait_enter('  오른팔 완성품을 손으로 잡고 Enter → 오른팔 열림 (부품 분리해서 다시 준비)'):
                    break
                right.grip(a.g_open_r, '열기')
                left.grip(a.g_open_l, '열기')
        except KeyboardInterrupt:
            print('\n중단')
        except RuntimeError as e:
            print(f'\n정지: {e}')
        finally:
            left.gate = right.gate = False
            for c in cams:
                c.stop()
            left.close(); right.close()
            ok_n, bad_n = count_eps(a.out)
            print(f'\n저장된 에피소드: 성공 {ok_n}, 실패 {bad_n}  ({a.out})')


if __name__ == '__main__':
    main()
