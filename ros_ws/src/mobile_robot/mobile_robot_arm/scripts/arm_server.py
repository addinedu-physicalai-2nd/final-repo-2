#!/usr/bin/env python3
"""arm_server.py - OMX 받침 트레이 동작 서버 (LeRobot venv ~/venv/il 에서 실행, ROS 없음)

왜 따로 도는가
- LeRobot venv 는 Python 3.10, ROS 2 Jazzy(rclpy)는 Python 3.12 라서 한 프로세스에 못 넣는다.
- 그래서 팔은 이 서버가 맡고, ROS 쪽 arm_bridge 노드가 127.0.0.1 소켓으로 명령만 보낸다.
- 팔로워 연결을 계속 유지한다. LeRobot 은 연결할 때마다 팔 힘을 잠깐 빼므로,
  트레이를 든 채 다시 연결하면 위험하다.

동작 (tray_teach.py 로 저장한 경로 하나를 둘로 나눔)
  support (받쳐줘): 1 ~ support_end 번 점   → 트레이를 들고 내민 채 힘 유지
  done    (됐어)  : support_end+1 ~ 끝 번 점 → 거치대에 돌려놓고 home, 끝나면 팔 힘 OFF
  stop    (멈춰)  : 지금 자리에서 멈추고 힘 유지
  status          : 상태 확인
  sense           : 그리퍼 위치(0~100)와 팔 밀림(마지막 목표 자세와의 최대 차이) 읽기. 가져와줘의 "잡았나"·"당겼나" 판단용
                    응답에 grip_pos, arm_dev 가 붙는다 (움직이는 중이면 없음)
  run             : 이름 있는 경로 하나 실행 (가져와줘 임무용). {"cmd":"run","seq":"pick_slot1","reverse":false,"after":"holding"}
                    after: 끝난 뒤 상태. holding(공구를 든 채 힘 유지) / idle(home, 힘 OFF)
                    reverse: 경로를 거꾸로 (pick 을 거꾸로 = 공구를 칸에 도로 넣기). 경로 파일은 실행할 때마다 다시 읽음

상태: idle(home, 힘 OFF) → moving_support → supporting → moving_done → idle
      run: idle/holding → moving_run → holding 또는 idle
      offline: 팔이 아직 연결 안 됨. 2초마다 다시 연결을 시도하므로 서버를 먼저 켜고 팔을 나중에 꽂아도 된다.
               쉬던 중(idle)에 빠졌으면 다시 꽂았을 때 idle, 움직이거나 받치던 중이었으면 stopped 로 돌아온다
      stop 을 받으면 stopped. stopped / error 에서는 support(처음부터) / done(돌려놓기) 둘 다 받는다.

프로토콜: TCP 127.0.0.1:5577, 한 줄 JSON
  요청 {"cmd": "support" | "done" | "stop" | "status"}
  응답 {"ok": true/false, "state": "...", "msg": "..."}

Ctrl+C: 멈춤. home 이면 팔 힘 OFF, 아니면 그 자리에서 힘 유지 (떨어져 부딪히지 않게)
"""
import argparse
import json
import math
import os
import socketserver
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tray_teach as tt  # noqa: E402  (LeRobot 연결·자세 읽기·파일 형식을 같이 쓴다)


DIRECT_MARGIN = 3.0   # 직접 자세(qs)가 찍어 둔 자세 범위 밖으로 나가도 되는 여유 [단위]
MOVE_ERR = 12.0       # 경로 이동 중 보낸 자세와 실제 자세 차이가 이 값[단위]을 넘고
MOVE_ERR_SEC = 0.3    #   이 시간[s] 넘게 이어지면 부딪힌 것으로 보고 그 자리에서 멈춤 (힘 유지)
HOME_NEAR = 25.0      # "제자리로": 찍어 둔 길의 가장 가까운 점이 이보다 멀면 거절 [단위] (모르는 곳에서 직선으로 가면 부딪힐 수 있음)
SETUP_REACH = 60.0    # give_setup 높이 찾기에서 give 자세로부터 갈 수 있는 최대 [단위]
JOINT_HARD = 98.5     # 직접 자세·따라가기는 어떤 관절도 이 값을 넘지 않음 (±100 = 엔코더 경계)
CLAMP_TOL = 1.2       # 범위를 이만큼까지 넘은 자세는 범위 끝으로 잘라서 씀 (예: 찍은 pan 99.1 → 98.5, ≈1°). 더 넘으면 거절
# 손 따라가기(track): 위(임무 노드)는 목표만 보내고, 속도·가속 제한과 멈춤은 여기 제어 루프가 한다
TRACK_VMAX = 8.0      # 관절 최대 속도 [단위/s] (≈14°/s)
TRACK_AMAX = 20.0     # 관절 최대 가속 [단위/s²] → 손이 튀어도 팔은 서서히 빨라지고 서서히 멈춤
TRACK_KP = 2.0        # 목표까지 거리 → 원하는 속도 (가까울수록 느려짐)
TRACK_STALE = 0.5     # 목표가 이 시간[s] 넘게 안 오면 그 자리에 부드럽게 멈춤 (손을 놓침·통신 끊김)
TRACK_ERR = 10.0      # 보낸 자세와 실제 자세 차이가 이 값[단위]을 0.3초 넘게 넘으면 멈춤 (절대 상한)
TRACK_JUMP = 3.5      # 늘 있는 처짐(느린 평균) 대비 차이가 이만큼 갑자기 커져 0.3초 이어지면 멈춤 (닿음)
JOG_LEAD = 2.5        # jog: 지금 자세보다 이만큼 앞을 목표로 → 속도 ≈ TRACK_KP × JOG_LEAD = 5 단위/s
TRACK_ERR_TAU = 1.5   # 처짐 평균이 따라가는 시간[s]
TRACK_LAG_SEC = 1.2   # 움직일 때 실제 팔이 목표보다 늦는 정도 [s]: 기준 += 속도 × 이 값 (5 단위/s → +6)


def load_path(name, reverse=False, holding=False):
    """tray_seq.json 의 경로를 [(보낼 자세, 천천히?)] 로 (꽉 쥐기 반영, tray_teach.build). 없으면 None.
    holding: 지금 공구를 쥐고 있는지. 쥐기 표시가 없는 경로(give 등)는 이 상태로 시작한다.
    거꾸로 돌릴 때 쥐기 표시가 있는 경로(pick)는 원래 방향 시작이 '빈손'이므로 holding 을 쓰지 않는다."""
    w = tt.load().get(name)
    if not w:
        return None
    has_grip = any(p.get('grip') for p in w)
    start_closed = holding and not (reverse and has_grip)
    return tt.build(w, reverse=reverse, start_closed=start_closed)


class Arm:
    def __init__(self, a):
        d = tt.load()
        if a.seq not in d:
            sys.exit(f'{tt.FILE} 에 경로 "{a.seq}" 가 없습니다. 먼저 tray_teach.py teach {a.seq}')
        pts = d[a.seq]
        n = a.support_end
        if not 1 <= n < len(pts):
            sys.exit(f'--support-end 는 1 ~ {len(pts) - 1} 사이여야 합니다 (경로 점 {len(pts)}개)')
        self.seq_name, self.support_end = a.seq, n
        self.support_path = [(w['q'], w['slow']) for w in pts[:n]]
        self.done_path = [(w['q'], w['slow']) for w in pts[n:]]
        self.speed = a.speed
        self.release_at_home = not a.hold_at_home
        self.lock = threading.Lock()
        self.stop_evt = threading.Event()
        self.worker = None
        self.a = a
        self.r = None
        self.state = 'offline'
        self.msg = ''
        self.resume = 'idle'          # 다시 연결됐을 때 돌아갈 상태
        self.wrap_msg = ''
        self.hold_q = None            # 마지막으로 도착한 목표 자세 (팔 밀림 기준)
        self.track_tgt, self.track_t, self.track_env = None, 0.0, None
        self.track_info, self.track_end = {}, threading.Event()
        self.track_sp = None
        self.track_jump = TRACK_JUMP
        self.grip_cmd = None          # 마지막으로 보낸 그리퍼 목표 (10 = 꽉 쥐는 중)
        self.kind = 'tray'            # 마지막으로 움직인 동작 종류: tray(받쳐줘/됐어) / run(가져와줘 경로)
        self.last_err = None
        print(f'[arm] 경로 "{a.seq}": 받쳐줘 1~{n}번, 됐어 {n + 1}~{len(pts)}번, 속도 x{a.speed}')
        # 팔(USB·12V)을 나중에 꽂아도, 중간에 빠졌다 다시 꽂아도 알아서 연결한다
        threading.Thread(target=self.watchdog, daemon=True).start()

    # ---------- 연결 관리 ----------
    def connect(self):
        try:
            r = tt.follower(self.a)
        except Exception as e:
            if repr(e) != self.last_err:
                print(f'[arm] 팔 연결 대기 중 (USB·12V 전원 확인): {e}')
                self.last_err = repr(e)
            return False
        self.r, self.last_err = r, None
        self.gc = tt.GripCurrent(r)                 # 다시 연결될 때마다 쥐기 전류를 원래대로
        if self.resume == 'idle':                   # 처음 켤 때
            cur = tt.now(r)
            if tt.at_home(cur):
                if self.release_at_home:
                    self.torque(False)
            else:                                   # home 이 아님 → 힘 유지. 그리퍼가 공구에 막혀 덜 닫혀 있으면 쥔 것으로
                held = cur['gripper'] < tt.GRIP_OPEN - 4
                if held:
                    self.grip_cmd = tt.GRIP_FIRM
                    self.r.send_action({'gripper.pos': tt.GRIP_FIRM})
                self.resume = 'holding' if held else 'stopped'
                print(f'[arm] 켤 때 home 이 아님 → 힘 유지 ({"공구 쥠" if held else "빈손"}). "핑키야, 제자리로 가"')
        self.set(self.resume, '팔 연결됨')
        return True

    def drop(self, e):
        print(f'[arm] 팔 연결 끊김: {e}')
        if self.r is not None:
            try:
                self.r.disconnect()
            except Exception:
                pass
        self.r = None
        # 쉬던 중이었으면 그대로 idle, 아니면 다시 연결된 뒤 받쳐줘/됐어 둘 다 받도록 stopped
        self.resume = 'idle' if self.state == 'idle' else 'stopped'
        self.set('offline', '팔 연결 끊김')

    def busy(self):
        return self.worker is not None and self.worker.is_alive()

    def watchdog(self):
        while True:
            with self.lock:
                if not self.busy():
                    if self.r is None:
                        self.connect()
                    else:
                        try:
                            tt.now(self.r)                 # 살아 있는지 읽어 본다
                        except Exception as e:
                            self.drop(e)
            time.sleep(2.0)

    # ---------- 저수준 ----------
    def torque(self, on):
        if on:
            # 목표 위치를 지금 자세로 먼저 써 둔다. 안 그러면 힘이 들어가는 순간 예전 목표로 튄다.
            cur = tt.now(self.r)
            g = getattr(self, 'grip_cmd', None)
            if g is not None and g <= tt.GRIP_FIRM + 0.5:
                cur['gripper'] = g                     # 공구를 쥔 채면 그 순간에도 꽉
            self.r.send_action({f'{m}.pos': v for m, v in cur.items()})
            self.r.bus.enable_torque()
        else:
            self.r.bus.disable_torque()

    def sense(self):
        """그리퍼 위치와 팔 밀림. 움직이는 중이거나 연결 안 됐으면 빈 dict."""
        with self.lock:
            if self.r is None or self.busy():
                return {}
            q = tt.now(self.r)
            temp = self.grip_temp()
        out = {'grip_pos': q['gripper'], 'q': {m: q[m] for m in tt.ARM}}   # q: 관절 자세 그대로 (당김 = 자세가 움직인 양)
        cur = self.joint_current()
        if cur:
            out['cur'] = cur                               # 관절 모터 전류(부하) 원시값: 당김 = 힘의 변화
        if temp is not None:
            out['grip_temp'] = temp
        if self.hold_q is not None:
            out['arm_dev'] = round(max(abs(q[m] - self.hold_q[m]) for m in tt.ARM), 2)
        return out

    def joint_current(self):
        """팔 관절 + 그리퍼의 Present_Current 원시값 (부호 있음). 모델마다 단위가 달라 '변화량'만 쓴다. 못 읽으면 None."""
        try:
            with self.lock:
                raw = self.r.bus.sync_read('Present_Current', tt.ARM + ['gripper'], normalize=False)
            return {m: (int(v) - 65536 if int(v) > 32767 else int(v)) for m, v in raw.items()}
        except Exception:
            return None

    def grip_temp(self):
        """그리퍼 모터 온도 [°C]. 못 읽으면 None (꽉 쥐기가 오래 가면 데워지는지 보려고)."""
        try:
            return int(self.r.bus.sync_read('Present_Temperature', ['gripper'], normalize=False)['gripper'])
        except Exception:
            return None

    def hold_here(self):
        cur = tt.now(self.r)
        if getattr(self, 'grip_cmd', None) is not None and self.grip_cmd <= tt.GRIP_FIRM + 0.5:
            cur['gripper'] = self.grip_cmd             # 멈춰도 쥔 공구는 계속 꽉
        self.r.send_action({f'{m}.pos': v for m, v in cur.items()})

    def move(self, target, vel):
        """tray_teach.move 와 같고, stop 이 오면 중간에 멈춘다. 멈췄으면 False."""
        cur = tt.now(self.r)
        bad = tt.wrap_risk(cur, target)
        if bad:                                     # 경계를 넘어 한 바퀴 돌 위험 → 움직이지 않고 멈춤
            print('[arm] 이동 거부 (한 바퀴 돌 위험): ' + ' / '.join(bad))
            self.wrap_msg = '관절이 경계를 넘어가 있음: 손으로 돌려 놓아야 함'
            self.hold_here()
            return False
        d = max(abs(target[m] - cur[m]) for m in tt.ARM)
        sec = max(0.6, d / vel) / self.speed
        n = max(1, int(sec * tt.HZ))
        err_since = None
        for i in range(1, n + 1):
            if self.stop_evt.is_set():
                self.hold_here()
                return False
            s = 0.5 - 0.5 * math.cos(math.pi * i / n)
            cmd = tt.blend(cur, target, s)
            self.r.send_action({f'{m}.pos': v for m, v in cmd.items()})
            self.grip_cmd = target['gripper']
            if i % 5 == 0:                          # 10Hz 로 '보낸 자세 vs 실제 자세' 확인 → 크게 벌어지면 부딪힌 것
                meas = tt.now(self.r)
                err = max(abs(meas[m] - cmd[m]) for m in tt.ARM)
                if err > MOVE_ERR:
                    err_since = err_since or time.time()
                    if time.time() - err_since > MOVE_ERR_SEC:
                        print(f'[arm] 이동 중 멈춤: 보낸 자세와 실제 차이 {err:.1f} (부딪힘?)')
                        self.wrap_msg = f'움직이다 무언가에 걸려 멈췄어요 (차이 {err:.0f})'
                        self.hold_here()
                        return False
                else:
                    err_since = None
            time.sleep(1.0 / tt.HZ)
        time.sleep(0.2)
        return True

    def run(self, path, moving, after):
        try:
            self.gc.full()                          # 움직이는 동안은 최대 힘 (흔들림·가속에도 안 빠지게)
            self.torque(True)
            g = getattr(self, 'grip_cmd', None)     # 마지막으로 보낸 그리퍼 목표 (쥔 채 시작하는 release 도 열 때 기다리게)
            prev = {'gripper': g} if g is not None else None
            for i, (q, slow) in enumerate(path, 1):
                self.wrap_msg = ''
                gs = tt.grip_step(prev, q)
                if not self.move(gs[0] if gs else q, tt.VEL_FINE if slow else tt.VEL_NORMAL):
                    self.set('stopped', self.wrap_msg or f'{moving} {i}/{len(path)} 에서 멈춤')
                    return
                if gs:                              # 팔이 그 자리에 다 선 뒤 쥐기/열기 → 1초 기다림 (속도 배율과 무관)
                    tt.settle(self.r, gs[0], stop=self.stop_evt.is_set)
                    if not tt.firm(q):              # 놓기: 스르르 열기 (현재 그리퍼 위치에서)
                        self.gc.full()
                        tt.open_ramp(self.r, q, tt.now(self.r)['gripper'])
                    else:
                        self.r.send_action({f'{m}.pos': v for m, v in q.items()})
                    self.grip_cmd = q['gripper']
                    time.sleep(tt.GRIP_SETTLE)
                prev = q
            if path and tt.firm(path[-1][0]) and after == 'holding':
                self.gc.hold()                      # 쥔 채 멈춰 기다림 → 버티는 힘으로 (덜 데워짐)
            else:
                self.gc.full()
            if after == 'idle' and self.release_at_home:
                self.torque(False)
            self.hold_q = path[-1][0] if path else None
            self.set(after, '')
        except Exception as e:                      # USB 빠짐·모터 에러 등 → 연결을 끊고 watchdog 가 다시 연결
            self.state = 'error'
            self.drop(e)

    def home_path(self):
        """지금 자세에서 home 까지 '찍어 둔 길'로 가는 경로. 지금 자세와 가장 가까운 점부터 그 길의 끝(home)까지.
        후보: release(건넴 → 물러나기 → home), cycle 의 됐어 구간(트레이 → home), pick_* 거꾸로(칸 쪽 → home).
        공구를 꽉 쥐고 있으면 pick_* 거꾸로만 (칸까지 쥔 채 → 칸에서 열기 → home). 칸 길과 멀면 거절 → "됐어"로 임무가 정리."""
        cur = tt.now(self.r)
        if tt.at_home(cur):
            return None, 'already'
        g = self.grip_cmd
        held = g is not None and g <= tt.GRIP_FIRM + 0.5
        d = tt.load()
        cands = []
        if held:                                    # 공구를 쥐었으면 pick 거꾸로만 = 칸에 넣고(거기서 열고) home
            for name in d:
                if name.startswith('pick_') and d[name]:
                    cands.append((f'{name} 거꾸로 (공구 넣기)', tt.build(d[name], reverse=True)))
            if not cands:
                return None, '공구를 쥐고 있어서 그냥은 못 돌아가요. 손으로 받아 주세요.'
        elif d.get('release'):
            cands.append(('release', tt.build(d['release'])))
        if not held and d.get(self.seq_name) and len(d[self.seq_name]) > self.support_end:
            cands.append((f'{self.seq_name} 됐어 구간', tt.build(d[self.seq_name])[self.support_end:]))
        if not held:
            for name in d:
                if name.startswith('pick_') and d[name]:
                    cands.append((f'{name} 거꾸로', tt.build(d[name], reverse=True)))
        best = None
        for name, path in cands:
            for i, (q, _) in enumerate(path):
                dist = max(abs(q[m] - cur[m]) for m in tt.ARM)
                if best is None or dist < best[0]:
                    best = (dist, name, path[i:])
        if best is None:
            return None, '돌아갈 길(release / cycle / pick_*)이 저장돼 있지 않아요.'
        if best[0] > HOME_NEAR:
            return None, f'찍어 둔 길과 너무 멀어서 못 돌아가요 (가장 가까운 점과 {best[0]:.0f} 단위). 손으로 home 근처로 옮겨 주세요.'
        print(f'[arm] home: {best[1]} 에서 가장 가까운 점(차이 {best[0]:.1f})부터 {len(best[2])}점')
        if held:                                    # 경로대로: 칸까지 꽉, 칸에서 열기
            return best[2], ''
        # 빈손으로 가는 길: 그리퍼는 열어 둔다 (pick 거꾸로의 '꽉 쥐기' 구간도 열린 채)
        return [(dict(q, gripper=max(q['gripper'], tt.GRIP_OPEN)), slow) for q, slow in best[2]], ''

    def setup_envelope(self, cur):
        """give_setup 의 높이 찾기용: give 자세 ± SETUP_REACH (pan·roll 은 ±3). |관절| ≤ JOINT_HARD."""
        d = tt.load()
        if not d.get('give'):
            return None
        g = d['give'][0]['q']
        out = {}
        for m in tt.ARM:
            r = 3.0 if m in ('shoulder_pan', 'wrist_roll') else SETUP_REACH
            lo, hi = min(g[m], cur[m]) - r, max(g[m], cur[m]) + r
            out[m] = (max(-JOINT_HARD, lo), min(JOINT_HARD, hi))
        return out

    def envelope(self, cur=None):
        """give_grid·give 자세(+지금 자세)를 감싸는 상자 ±DIRECT_MARGIN, 그리고 |관절| ≤ JOINT_HARD."""
        d = tt.load()
        ref = [w['q'] for w in d.get('give_grid', [])] + [w['q'] for w in d.get('give', [])]
        if not ref:
            return None
        if cur is not None:
            ref.append(cur)
        return {m: (max(-JOINT_HARD, min(q[m] for q in ref) - DIRECT_MARGIN),
                    min(JOINT_HARD, max(q[m] for q in ref) + DIRECT_MARGIN)) for m in tt.ARM}

    def start_track(self, setup=False):
        """holding → tracking (따라가기 제어 루프 시작). setup: give 자세 ± SETUP_REACH 범위(give_setup jog)."""
        if self.state != 'holding':
            return False, f'지금({self.state})은 따라가기를 시작할 수 없음 (holding 에서)'
        cur = tt.now(self.r)
        self.track_env = self.setup_envelope(cur) if setup else self.envelope(cur)
        if self.track_env is None:
            return False, 'give_grid / give 경로가 없음'
        self.track_jump = TRACK_JUMP
        self.track_tgt, self.track_info = None, {}
        base = self.hold_q or cur
        self.track_sp = {m: base[m] for m in tt.ARM}
        self.track_end.clear()
        self.stop_evt.clear()
        self.kind = 'run'
        self.set('tracking', '')
        self.gc.full()                      # 움직이는 동안은 최대 힘
        self.worker = threading.Thread(target=self.track_loop, daemon=True)
        self.worker.start()
        return True, '따라가기 시작'

    def track_loop(self):
        """따라가기 제어 루프 (HZ). 목표 → 속도 제한(가까울수록 느리게) → 가속 제한 → 보냄.
        목표가 끊기면 감속해서 그 자리에 멈추고, 다시 오면 거기서부터 이어서 감."""
        dt = 1.0 / tt.HZ
        try:
            base = self.hold_q or tt.now(self.r)
            sp = {m: base[m] for m in tt.ARM}
            vel = {m: 0.0 for m in tt.ARM}
            g = self.grip_cmd
            grip = g if g is not None else tt.now(self.r)['gripper']
            err_since, why = None, ''
            stopping = False
            ebase = None                                # 관절별 '보낸 자세 − 실제' 의 느린 평균 (처짐은 늘 있음)
            a_base = dt / TRACK_ERR_TAU
            while True:
                if self.stop_evt.is_set() or self.track_end.is_set():
                    stopping = True
                tgt, t = self.track_tgt, self.track_t
                if stopping or tgt is None or time.time() - t > TRACK_STALE:
                    tgt = sp                            # 목표 없음 → 감속해서 멈춤
                for m in tt.ARM:
                    want = max(-TRACK_VMAX, min(TRACK_VMAX, TRACK_KP * (tgt[m] - sp[m])))
                    dv = max(-TRACK_AMAX * dt, min(TRACK_AMAX * dt, want - vel[m]))
                    vel[m] += dv
                    sp[m] += vel[m] * dt
                    lo, hi = self.track_env[m]
                    sp[m] = max(lo, min(hi, sp[m]))
                self.r.send_action({**{f'{m}.pos': v for m, v in sp.items()}, 'gripper.pos': grip})
                self.track_sp = dict(sp)
                meas = tt.now(self.r)
                e = {m: meas[m] - sp[m] for m in tt.ARM}
                if ebase is None:
                    ebase = dict(e)
                jump = max(abs(e[m] - ebase[m]) for m in tt.ARM)   # 처짐 대비 갑자기 벌어진 양 = 닿음
                err = max(abs(v) for v in e.values())
                for m in tt.ARM:                                     # 처짐은 자세 따라 천천히 바뀌니 천천히 따라감
                    ebase[m] += a_base * (e[m] - ebase[m])
                moving = max(abs(v) for v in vel.values())
                self.track_info = {'err': round(err, 2), 'jump': round(jump, 2), 'speed': round(moving, 2),
                                   'sp': {m: round(v, 2) for m, v in sp.items()},
                                   'settled': moving < 0.3 and max(abs(tgt[m] - sp[m]) for m in tt.ARM) < 0.8}
                # 움직이는 동안은 '따라오는 지연'(속도 × 지연시간)만큼 차이가 원래 생김 → 그만큼 기준을 늘림
                spd = max(abs(v) for v in vel.values())
                if jump > self.track_jump + TRACK_LAG_SEC * spd or err > TRACK_ERR + TRACK_LAG_SEC * spd:
                    err_since = err_since or time.time()
                    if time.time() - err_since > 0.3:
                        why = f'따라가다 멈춤: 자세 차이 {err:.1f}, 갑자기 {jump:.1f} (부딪힘?)'
                        sp = {m: meas[m] for m in tt.ARM}
                        self.r.send_action({**{f'{m}.pos': v for m, v in sp.items()}, 'gripper.pos': grip})
                        break
                else:
                    err_since = None
                if stopping and moving < 0.05:
                    break
                time.sleep(dt)
            self.hold_q = {**sp, 'gripper': grip}
            self.gc.hold()
            self.track_tgt = None
            if self.stop_evt.is_set():
                self.set('stopped', '따라가다 멈춤 (멈춰)')
            else:
                self.set('holding', why)
        except Exception as e:
            self.state = 'error'
            self.drop(e)

    def direct_path(self, req):
        """{"qs":[{"q":{관절},"slow":bool}], "grip":"keep"|"open"} → path. 범위 밖이면 거부.
        범위 = give_grid·give 자세들과 지금 자세를 감싸는 상자 (±DIRECT_MARGIN). 그 밖으로 가는 자세는 받지 않는다."""
        cur = tt.now(self.r)
        env = self.setup_envelope(cur) if req.get('setup') else self.envelope(cur)
        if env is None:
            return None, 'give_grid / give 경로가 없음'
        g = self.grip_cmd
        held = self.state == 'holding' and g is not None and g <= tt.GRIP_FIRM + 0.5
        if req.get('grip') == 'open':
            grip = tt.GRIP_OPEN
        else:
            grip = tt.GRIP_FIRM if held else cur['gripper']
        path = []
        for w in req['qs']:
            q = {m: float(w['q'][m]) for m in tt.ARM}
            bad = [m for m in tt.ARM if not env[m][0] - CLAMP_TOL <= q[m] <= env[m][1] + CLAMP_TOL]
            if bad:
                return None, '범위 밖 자세 거부: ' + ', '.join(f'{m}={q[m]:.1f}' for m in bad)
            for m in tt.ARM:                        # 살짝 넘은 건 범위 끝으로 자름
                c = max(env[m][0], min(env[m][1], q[m]))
                if abs(c - q[m]) > 0.01:
                    print(f'[arm] {m} {q[m]:.1f} → {c:.1f} (경계 여유)')
                    q[m] = c
            q['gripper'] = grip
            path.append((q, bool(w.get('slow', False))))
        return path, ''

    def set(self, state, msg):
        self.state, self.msg = state, msg
        print(f'[arm] {state} {msg}')

    # ---------- 명령 ----------
    def handle(self, cmd, req=None):
        req = req or {}
        with self.lock:
            busy = self.busy()
            if cmd == 'status':
                return True, ''
            if cmd == 'stop':
                if busy:
                    self.stop_evt.set()
                    return True, '멈추는 중'
                return True, '움직이는 중이 아님'
            if cmd == 'track':                      # 따라가기 목표 갱신 (범위 밖이면 범위 끝으로 자름)
                if self.state != 'tracking' or self.track_env is None:
                    return False, f'따라가는 중이 아님({self.state})'
                try:
                    q = {m: float(req['q'][m]) for m in tt.ARM}
                except (KeyError, TypeError, ValueError):
                    return False, 'q 형식 오류'
                self.track_tgt = {m: max(self.track_env[m][0], min(self.track_env[m][1], q[m])) for m in tt.ARM}
                self.track_t = time.time()
                return True, ''
            if cmd == 'jog':                        # give_setup: dir +1/-1 = 그 방향으로, 0 = 멈춤. 0.5초 안 오면 스스로 멈춤(데드맨)
                if self.state == 'holding':
                    ok, msg = self.start_track(True)
                    if not ok:
                        return False, msg
                if self.state != 'tracking':
                    return False, f'지금({self.state})은 jog 불가'
                try:
                    d = max(-1, min(1, int(req.get('dir', 0))))
                    joint = req.get('joint', 'elbow_flex')
                    comp = float(req.get('comp', 1.0))
                except (TypeError, ValueError):
                    return False, 'jog 형식 오류'
                if joint not in ('elbow_flex', 'shoulder_lift'):
                    return False, f'jog 관절 불가: {joint}'
                sp = dict(self.track_sp or {})
                if not sp:
                    return False, '아직 준비 중'
                tgt = dict(sp)
                if d:                               # 지금 자세보다 JOG_LEAD 만큼 앞 → 따라가기 루프가 KP×LEAD 속도로 부드럽게
                    tgt[joint] += d * JOG_LEAD
                    tgt['wrist_flex'] -= d * JOG_LEAD * comp   # 손목 반대로 → 그리퍼 각도 유지
                self.track_tgt = {m: max(self.track_env[m][0], min(self.track_env[m][1], tgt[m])) for m in tt.ARM}
                self.track_t = time.time()
                return True, ''
            if cmd == 'track_stop':
                if self.state == 'tracking':
                    self.track_end.set()
                    return True, '멈추는 중'
                return True, '따라가는 중이 아님'
            if busy:
                return False, '아직 움직이는 중'
            if self.r is None:
                return False, '팔이 연결되지 않음 (USB·12V 전원 확인)'
            # 가져와줘 경로를 하다 멈춘 팔(공구를 들고 있을 수 있음)에는 트레이 동작을 하지 않는다
            if cmd in ('support', 'done') and self.state in ('stopped', 'error') and self.kind == 'run':
                return False, '가져와줘 하다 멈춘 상태: "됐어"로 공구부터 정리 (임무 노드)'
            if cmd == 'support':
                if self.state not in ('idle', 'stopped', 'error'):
                    return False, f'지금({self.state})은 받쳐줘를 할 수 없음'
                path, moving, after = self.support_path, 'moving_support', 'supporting'
            elif cmd == 'done':
                if self.state not in ('supporting', 'stopped', 'error'):
                    return False, f'지금({self.state})은 됐어를 할 수 없음'
                path, moving, after = self.done_path, 'moving_done', 'idle'
            elif cmd == 'home':
                if self.state == 'supporting':      # 트레이를 받치는 중이면 '됐어'와 같은 길
                    path, moving, after = self.done_path, 'moving_done', 'idle'
                else:
                    if self.state not in ('idle', 'holding', 'stopped', 'error'):
                        return False, f'지금({self.state})은 돌아갈 수 없음'
                    path, err = self.home_path()
                    if err == 'already':
                        if self.state != 'idle' and tt.at_home(tt.now(self.r)):
                            self.torque(False)
                            self.set('idle', '')
                        return True, 'already'
                    if err:
                        return False, err
                    moving, after = 'moving_run', 'idle'
            elif cmd == 'track_start':
                return self.start_track(bool(req.get('setup')))
            elif cmd == 'run':
                if self.state not in ('idle', 'holding', 'stopped', 'error'):
                    return False, f'지금({self.state})은 경로를 실행할 수 없음'
                if req.get('open_here'):            # 그 자리에서 그리퍼만 스르르 열기 (팔은 마지막으로 보낸 자세 그대로)
                    if self.state != 'holding' or self.hold_q is None:
                        return False, f'지금({self.state})은 그 자리에서 열 수 없음'
                    path = [(dict(self.hold_q, gripper=tt.GRIP_OPEN), True)]
                elif req.get('qs'):                 # 손 따라 건네기: 계산한 자세를 직접 (찍어 둔 범위 안에서만)
                    path, err = self.direct_path(req)
                    if err:
                        return False, err
                else:
                    name = req.get('seq', '')
                    path = load_path(name, bool(req.get('reverse', False)), holding=self.state == 'holding')
                    if path is None:
                        return False, f'저장된 경로 없음: {name} (tray_teach.py teach {name})'
                    start = int(req.get('start', 1))  # 예: release 를 2번부터 (1번 '열기'는 이미 한 경우)
                    path = path[max(0, start - 1):]
                after = req.get('after', 'holding')
                if after not in ('holding', 'idle'):
                    return False, f'after 는 holding 또는 idle: {after}'
                moving = 'moving_run'
            else:
                return False, f'모르는 명령: {cmd}'
            self.kind = 'run' if cmd == 'run' else 'tray'
            self.stop_evt.clear()
            self.set(moving, '')
            self.worker = threading.Thread(target=self.run, args=(path, moving, after), daemon=True)
            self.worker.start()
            return True, '시작'

    def shutdown(self):
        self.stop_evt.set()
        if self.worker is not None:
            self.worker.join(timeout=2.0)
        if self.r is not None:                     # home 이면 힘 빼기, 트레이·공구를 든 채면 그 자리에서 힘 유지
            g = self.grip_cmd
            tt.safe_end(self.r, grip=g if g is not None and g <= tt.GRIP_FIRM + 0.5 else None)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seq', default='cycle', help='tray_teach.py 로 저장한 경로 이름')
    ap.add_argument('--support-end', type=int, default=6, help='받쳐줘가 끝나는 점 번호 (그 뒤가 됐어)')
    ap.add_argument('--speed', type=float, default=1.5)
    ap.add_argument('--hold-at-home', action='store_true', help='됐어 뒤 home 에서도 힘 유지')
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=5577)
    ap.add_argument('--follower-port', default='/dev/omx_follower')
    ap.add_argument('--follower-id', default='omx_follower_arm')
    a = ap.parse_args()

    arm = Arm(a)

    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            for line in self.rfile:
                try:
                    req = json.loads(line)
                    cmd = req.get('cmd', '')
                except ValueError:
                    req, cmd = {}, ''
                extra = {}
                if cmd == 'sense':
                    extra = arm.sense()
                    ok, msg = bool(extra), ''
                else:
                    ok, msg = arm.handle(cmd, req)
                    if cmd == 'status' and arm.state == 'tracking':
                        extra = {'track': arm.track_info}
                if cmd not in ('status', 'sense', 'track', 'jog'):
                    what = f'{cmd} {req.get("seq", "")}{" (거꾸로)" if req.get("reverse") else ""}'.strip()
                    print(f'[arm] 요청 {what!r} → {"OK" if ok else "거절"} {msg}')
                out = {'ok': ok, 'state': arm.state, 'msg': msg or arm.msg, **extra}
                self.wfile.write((json.dumps(out, ensure_ascii=False) + '\n').encode())

    socketserver.ThreadingTCPServer.allow_reuse_address = True
    srv = socketserver.ThreadingTCPServer((a.host, a.port), Handler)
    srv.daemon_threads = True
    print(f'[arm] 대기 중 {a.host}:{a.port}  (Ctrl+C = 멈춤. home 이면 팔 힘 OFF, 아니면 그 자리에서 유지)')
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print('\n[arm] Ctrl+C')
    finally:
        srv.server_close()
        arm.shutdown()


if __name__ == '__main__':
    main()
