"""모방학습 정책으로 잡기·내려놓기 한 번 (D40). il_run_ros.py(실기로 검증, D36·D37)의 루프를 그대로 옮긴 것.

정책 노드(il_policy_node.py)가 부름. 팔·카메라·추론은 밖에서 넣어 줌 → ROS·LeRobot 없이 테스트 가능 (tests/test_il_grasp.py).
  arm   : il_record_ros.Arm 과 같은 함수 (follower, stream, hold_here, go)
  cams  : read() → {'top': 영상, 'wrist': 영상}
  infer : (obs) → 행동 6개 [joint1~5, 그리퍼] (rad)
  stop  : () → 멈출 이유 문자열 또는 '' (사람의 "멈춰" / 액션 취소)

il_run_ros.py 와 다른 점 (이유)
  - 끝을 사람이 Enter 로 확인하지 않음. 그리퍼 위치로 '빈손'을 판단하지 않음 (check_empty 기본 끔):
    12-09 실기 — 오픈암 공구는 얇은 곳(고리)을 잡아 쥐어도 47.3~47.4 = 빈손(47.5)과 구분이 안 됨 → 쥐고도 '빈손'으로 열었음
  - "멈춰"/취소: 그 자리에서 힘 유지만 (열거나 움직이지 않음, 팔 전체 규칙 '어디서 멈춰도 힘 유지'와 같게)
  - 그 밖의 안전 멈춤(너무 깊음·너무 멂·시간 초과): il_run_ros 와 같게 그 자리 유지 → 열기 → 위로 → 칸 위(p3)
"""
import time

from mobile_robot_arm import il_core as c
from mobile_robot_arm.joint_units import rad_to_lerobot

RUN_MAX = 20.0          # il_run_ros 와 같음
FAR = 40 * c.U          # 칸 위(p3)에서 어느 관절이든 이만큼 넘게 멀어지면 멈춤
LATCH_N = 3             # 정책이 '닫기'를 이만큼 연달아 내면 쥠으로 고정
AFTER_GRIP = 1.0        # 쥐고 이만큼 뒤 끝 (녹화와 같음)
SLOW = 0.35             # 내려놓을 때 [rad/s] (il_record_ros.SLOW)
LIFT_VEL = 0.6          # 쥔 채 위로 빼기 [rad/s] (12-09 사용자 결정: 0.35 는 느림. 내려놓기·정리는 SLOW 그대로)
SLOW_INFER = 0.5        # 추론 한 번이 이보다 오래 걸리면 그 결과는 버림 (녹화는 15 Hz = 0.067초. 노트북이 잠깐 멈추면 느려짐, 12-09 실기)
GRACE = 1.0             # 카메라 끊김·느린 추론을 이만큼까지 기다림: 그동안 새 명령 없음(팔은 마지막 목표에서 힘 유지) → 돌아오면
                        # 정책을 비우고(옛 동작 덩어리로 튀지 않게) 새 화면으로 이어 감. 넘으면 멈춤 (LeRobot 원격 추론의 1초 hold 와 같은 생각)
DEEP_STOP = 0.3         # 깊이: 기준(deep)까지는 잘라서 보내고, 기준+이만큼 넘게 가려 하면 멈춤 (D45, 시연 최대가 기준과 거의 같음)
MINOR_GAP = 0.2         # 카메라를 이보다 짧게 기다렸으면 정책은 그대로 (쌓인 동작 계속, 비우면 오히려 머뭇거림 — D44)
LOG_INFER = 0.2         # 이보다 느린 추론은 기록만 (동작은 그대로, 멈춤 원인 찾기용 12-09)
MAX_STALLS = 3          # 한 번 잡는 동안 이만큼 넘게 멈추면 그만 (계속 멈추는 상태에서 잡지 않음)
GRASP_MIN = 48.2        # 그리퍼(LeRobot 단위)가 이 이상 = 공구에 막혀 덜 닫힘 = 쥠 (빈손 47.5, 미션 grasp_min 과 같음)


EMPTY_SIM = 0.8         # 손목 카메라 아래쪽(집게)이 빈손 기준 사진과 이만큼 넘게 닮으면 빈손 (D46: 빈손 0.99~1.00, 공구 −0.24~0.55, 12-09 13판)


def empty_score(img, ref):
    """손목 카메라(RGB) 아래쪽 45% = 집게가 보이는 자리를 빈손 기준 사진과 비교 (정규화 상관, 1 = 똑같음).
    카메라가 집게에 붙어 있어 빈손이면 늘 같은 그림, 공구를 쥐면 바로 앞을 가림 (D46). 밝기가 바뀌어도 덜 흔들리게 평균·크기를 맞춤."""
    import cv2
    import numpy as np

    def roi(x):
        g = cv2.cvtColor(x, cv2.COLOR_RGB2GRAY)
        h = g.shape[0]
        r = cv2.resize(g[int(h * 0.55):, :], (80, 27), interpolation=cv2.INTER_AREA).astype(np.float32)
        r -= r.mean()
        return r / (float(np.linalg.norm(r)) + 1e-6)
    return float((roi(img) * roi(ref)).sum())


TOP_WARN_PX = 10.0       # 위 카메라가 정답 사진과 이만큼 넘게 밀리면 경고 (12-10 임시, 실기 기록을 보고 다시 정함)


def top_shift(img, ref):
    """위 카메라(RGB)가 찍어 둔 정답 사진(~/il_data/cam_ref/top.jpg)과 몇 픽셀 밀렸나 (12-10).
    ACT 는 녹화 때와 같은 각도의 화면으로 배움 → 카메라가 틀어지면 칸 위치를 다르게 봄.
    화면 전체 닮음은 팔·공구·놓임새로도 흔들려서 안 씀. 위상 상관(phaseCorrelate) = 화면 전체가 같이 움직인 양만 잼
    (판·벽처럼 안 움직이는 배경이 대부분일 때 강함). 돌려줌: (dx, dy, 거리, 믿음 0~1) — 원래 화면 픽셀 기준."""
    import cv2
    import numpy as np

    def g(x):
        x = cv2.cvtColor(x, cv2.COLOR_RGB2GRAY)
        return cv2.resize(x, (320, 240), interpolation=cv2.INTER_AREA).astype(np.float32)
    a, b = g(ref), g(img)
    win = cv2.createHanningWindow((320, 240), cv2.CV_32F)
    (dx, dy), resp = cv2.phaseCorrelate(a, b, win)
    dx, dy = dx * img.shape[1] / 320.0, dy * img.shape[0] / 240.0
    return round(dx, 1), round(dy, 1), round(float(np.hypot(dx, dy)), 1), round(float(resp), 3)


def has_tool(grip_rad, grasp_min=GRASP_MIN):
    return rad_to_lerobot('gripper', grip_rad) >= grasp_min


class Stopped(Exception):
    """팔 움직임 중 멈춤 (arm.go 가 stop 을 보고 냄). il_record_ros.Stopped 와 같은 뜻."""


def _go(arm, q, grip, stop=None, **k):
    """stop 을 받는 팔이면 넘김 (정책 노드). 테스트의 가짜 팔도 같은 모양."""
    if stop is None:
        return arm.go(q, grip, **k)
    return arm.go(q, grip, stop=stop, **k)


def retreat(arm, p3, p4, holding, stop=None):
    """그 자리 유지 → 열기 → 위로 → 칸 위. il_run_ros 의 안전 멈춤 처리 그대로."""
    arm.hold_here(c.GRIP_FIRM if holding else c.GRIP_OPEN)
    here = arm.follower()
    _go(arm, here, c.GRIP_OPEN, stop, tol=0.35)              # 쥐고 있었으면 그 자리에서 놓기
    _go(arm, c.up_from(here, p3, p4), c.GRIP_OPEN, stop)
    _go(arm, p3, c.GRIP_OPEN, stop)


def exec_goal(p3, p4, start, deep, run_max, speed):
    """C++ policy_executor 목표 (PolicyExec.action). 숫자는 모두 이 파일·il_core 의 것 → 파이썬 루프와 같은 규칙."""
    p4 = p4 if p4 is not None else p3                    # 12-19 3점 경로: p4 = p3 이면 C++ depth() 가 늘 0 → 깊이 자르기·멈춤 없음 (파이썬 c.depth(…, None) = 0 과 같음)
    return {'p3': [p3[m] for m in c.ARM], 'p4': [p4[m] for m in c.ARM], 'start': [start[m] for m in c.ARM],
            'deep': deep, 'deep_stop': DEEP_STOP, 'far': FAR, 'run_max': run_max, 'speed': speed,
            'grip_open': c.GRIP_OPEN, 'grip_firm': c.GRIP_FIRM, 'step': c.STEP, 'sub': c.SUB, 'fps': float(c.FPS),
            'latch_n': LATCH_N, 'after_grip': AFTER_GRIP, 'grace': GRACE}


def _exec_loop(ex, arm, read_cams, infer, future, p3, p4, start, deep, stop, run_max, speed, st, stalled, note, feedback,
               trace, now, sleep, t0):
    """C++ 실행 모드의 파이썬 쪽 (12-10, C++ 전환 ②): 정책 한 스텝마다 화면 → 추론 → 묶음 보내기.
    팔에 보내는 건 C++ 만. 여기서 멈춰·카메라 끊김·느린 추론은 지금과 같게 판단하고, 그만둘 땐 C++ 목표를 취소.
    돌려줌: (why, stop_src, latched(쥠이면 True·아니면 None), q_grasp, slow_t, 스텝 수). why '' = 쥐고 1초 지남(정상)."""
    import numpy as np
    step_dt = 1.0 / (c.FPS * speed)
    ok, msg = ex.start(exec_goal(p3, p4, start, deep, run_max, speed))
    if not ok:
        raise RuntimeError(f'C++ 실행 노드가 목표를 안 받음: {msg}')
    why, stop_src, slow_t, k, gripped = '', '', 0.0, 0, False

    def cancel(reason, src=''):
        ex.cancel()
        return reason, src
    while True:
        tic = now()
        r = ex.result()
        if r is not None:
            break
        s = stop()
        if s:
            why, stop_src = cancel('stopped', s)
            break
        imgs, s = read_cams()
        if s:
            why, stop_src = cancel('stopped', s)
            break
        fq = arm.follower()
        obs = {'observation.state': np.array([fq[m] for m in c.NAMES], np.float32)}
        for key, img in imgs.items():
            obs[f'observation.images.{key}'] = img
        t_inf = now()
        act = list(infer(obs))
        dt = now() - t_inf
        st['mean_ms'] = (st['mean_ms'] * st['n'] + dt * 1000) / (st['n'] + 1)
        st['n'] += 1
        st['max_ms'] = max(st['max_ms'], dt * 1000)
        if st['n'] > 1 and LOG_INFER < dt <= SLOW_INFER:
            stalled('infer_minor', dt, count=False)
        if st['n'] > 1 and dt > SLOW_INFER:                   # 늦은 화면으로 만든 동작은 안 보냄 (C++ 는 받아 둔 다음 동작을 이어 감)
            slow_t = max(slow_t, dt)
            stalled('infer', dt)
            if slow_t > GRACE or st['stalls'] > MAX_STALLS:
                why, _ = cancel('slow')
                break
            continue
        acts = [act]
        if future:
            try:
                acts += [list(a) for a in future()]
            except Exception:
                pass                                            # 앞으로 할 동작을 못 꺼내면 지금 동작만 (C++ 는 묶음 끝에서 섬)
        ex.publish(now(), step_dt, acts)
        if trace is not None:
            # 시각 = 관절을 읽은 때 (12-10: 추론 뒤 시각을 쓰면 추론이 튄 다음 줄 간격이 짧아져 '속도 튐'이 부풀었음 — 369°/s 같은 가짜)
            trace.append([round(t_inf - t0, 3)] + [round(fq[m], 4) for m in c.ARM]
                         + [round(act[i], 4) for i in range(len(c.ARM))] + [st['stalls'], 0.0, round(dt * 1000, 1), 0.0, 0.0])
        if not gripped and ex.latched():
            gripped = True
            note('grip')
        if feedback:
            feedback('policy', now() - t0, k)
        k += 1
        sleep(max(0.0, step_dt - (now() - tic)))
    r = ex.wait_result(2.0) if why else r                       # 취소했으면 C++ 가 그 자리 유지하고 끝낼 때까지
    r = r or {}
    latched = True if r.get('latched') else None
    q = r.get('q_grasp') or []
    q_grasp = {m: q[i] for i, m in enumerate(c.ARM)} if len(q) == 5 else None
    st['exec'] = {x: r.get(x) for x in ('reason', 'n_actions', 'chunks', 'future_used', 'clamped', 'tick_max_ms', 'late_max_ms')}
    st['depth_max'] = r.get('depth_max', 0.0)
    if r.get('clamped'):
        st['clamped'] = r['clamped']
    if not why:
        cr = r.get('reason', 'error')
        if cr == 'held':
            why = ''
        elif cr == 'stopped':
            why, stop_src = 'stopped', stop_src or r.get('message', '') or 'C++'
        elif cr in ('too_deep', 'too_far', 'timeout', 'slow'):
            why = cr
            if cr == 'too_deep':
                st['depth_stop'] = round(r.get('depth_stop', 0.0), 3)
        else:
            raise RuntimeError(f'C++ 실행 오류: {r.get("message", cr)}')
    return why, stop_src, latched, q_grasp, slow_t, k


def grasp(arm, cams, infer, p3, p4, deep, stop, feedback=None, run_max=RUN_MAX, grasp_min=GRASP_MIN,
          now=time.time, sleep=time.sleep, check_empty=False, mark=None, stats=None, speed=1.0,
          reset=None, on_stall=None, watch=None, empty_check=None, start=None, trace=None,
          executor=None, future=None):
    """칸 위(p3)에서 시작해 잡고 위로 빼기. (reason, q_grasp, 말).
    mark(phase): 기록용 (start=칸 위, grip=쥐기 시작, held=쥐고 1초 뒤, lifted=들어 올린 뒤). 팔 동작에는 영향 없음.
    speed: 정책 재생 배속 (1.0 = 녹화와 같은 15 Hz). 1.2 면 추론·명령을 1.2배 자주, 틱당 이동 제한은 같아서 최대 속도도 1.2배.
           정책은 녹화 속도로 배웠으므로 빠르게 하면 성공률이 떨어질 수 있음 → 시험으로 고름 (12-09).
    stats: 넘기면 추론 시간 기록 {'n', 'mean_ms', 'max_ms', 'stalls'} (느린지 확인용).
    trace: 넘기면(list) 정책 결과를 쓸 때마다 한 줄 [시각, 실제 자세 ARM…, 정책 목표 ARM…, 멈춤 수,
           카메라 읽기 ms, 추론 ms, 앞 줄 이후 가장 긴 틱 ms, 앞 줄 이후 가장 늦게 깬 sleep ms]
           (12-10, 끊김·블렌딩 비교 + 루프가 어디서 멈췄나: 일하는 시간 vs 쉬었다 늦게 깨어남).
           이미 잰 값만 붙임 (새로 읽지 않음) → 팔 동작·루프 시간에 영향 없음.
    reset: 정책의 쌓인 동작을 비우는 함수 (멈췄다 이어 갈 때). on_stall(kind, sec): 멈춤마다 (기록용, 원인 찾기).
    executor: 넘기면 (12-10, C++ 전환 ②) 45 Hz 따라가기·안전 검사·쥠 고정은 C++ policy_executor 가 함.
              여기서는 15 Hz(배속 곱)로 화면 → 추론 → 묶음 보내기만. 들기·빈손 확인·정리는 아래 그대로.
              모양: start(목표 dict) → (ok, 말), publish(t0, dt, 동작들), result() → None(도는 중)/dict, latched(), cancel().
    future: () → 지금 동작 뒤로 정책이 이미 계산해 둔 동작들 (C++ 가 파이썬이 늦을 때 이어 씀). 없으면 지금 동작만.
    reason: ok(쥔 채 위로 뺌) / empty(빈손 → 열고 p3) / too_deep·too_far·timeout·slow(추론이 느림)(→ 열고 p3)
            / stopped(그 자리 유지, 빈손) / stopped_holding(그 자리 유지, 쥔 채 → 되돌려 넣기는 place). 멈춤이면 q_grasp 도 돌려줌."""
    import numpy as np

    def note(phase):
        if mark:
            try:
                mark(phase)
            except Exception:
                pass                                            # 기록이 실패해도 팔은 그대로
    note('start')
    mid = (c.GRIP_OPEN + c.GRIP_FIRM) / 2
    closed_is_low = c.GRIP_FIRM < c.GRIP_OPEN
    speed = min(1.5, max(0.5, float(speed)))
    period = 1.0 / (c.FPS * c.SUB * speed)                      # 한 틱 (기본 1/45 초)
    sent, t0, tick = dict(start or p3), now(), 0                # start: 실제로 선 자세 (3번보다 조금 위일 수 있음, D55) — 3번으로 먼저 내려가지 않게
    closes, latched, q_grasp = 0, None, None
    target, g = dict(start or p3), c.GRIP_OPEN
    why, stop_src, slow_t = '', '', 0.0
    st = stats if stats is not None else {}
    st.update(n=0, mean_ms=0.0, max_ms=0.0, stalls=0)
    tick_mx = over_mx = 0.0                                     # 앞 정책 결과 이후 가장 오래 걸린 틱 / 가장 늦게 깬 sleep (trace 용, 12-10)

    def stalled(kind, sec, detail='', count=True):
        if on_stall:
            try:
                on_stall(kind, sec, detail)
            except Exception:
                pass
        if not count:                                           # 기록만 (조금 느린 추론)
            return
        st['stalls'] += 1
        if reset:
            reset()                                             # 쌓아 둔 동작은 멈추기 전 화면으로 만든 것 → 버림

    def read_cams():
        """최신 화면. 끊겼으면 GRACE 까지 기다림 (그동안 stop 도 봄). (화면, 멈춤 이유) — 못 받으면 예외."""
        t_gap, first = None, ''
        while True:
            try:
                imgs = cams.read()
                if t_gap is not None:                                # sec = 기다린 시간, first = 처음 알았을 때 장면이 묵은 정도
                    waited = now() - t_gap
                    stalled('camera' if waited >= MINOR_GAP else 'camera_minor', waited, first, count=waited >= MINOR_GAP)
                return imgs, ''
            except RuntimeError as e:
                first = first or str(e)
                t_gap = t_gap if t_gap is not None else now()
                if now() - t_gap > GRACE:
                    raise
                s = stop()                                      # 기다리는 동안에도 "멈춰"·살아 있음 신호
                if s:
                    return None, s
                sleep(0.02)
    if executor is not None:
        why, stop_src, latched, q_grasp, slow_t, tick = _exec_loop(
            executor, arm, read_cams, infer, future, p3, p4, dict(start or p3), deep, stop, run_max, speed, st, stalled, note, feedback,
            trace, now, sleep, t0)
    else:
        while True:
            tic = now()
            if watch:
                watch(True)                                         # 원인 찾기: 이 루프가 0.3초 넘게 안 돌면 모든 스레드 위치를 파일로 (D44)
            if tick % c.SUB == 0:                                   # 15 Hz: 녹화와 같은 속도로 정책 한 번
                t_cam = now()
                imgs, s = read_cams()
                t_cam = now() - t_cam
                if s:
                    why, stop_src = 'stopped', s
                    break
                fq = arm.follower()                                 # 화면을 받은 뒤의 자세 (기다렸으면 그 사이 자세)
                obs = {'observation.state': np.array([fq[m] for m in c.NAMES], np.float32)}
                for k, img in imgs.items():
                    obs[f'observation.images.{k}'] = img
                t_inf = now()
                act = list(infer(obs))
                dt = now() - t_inf
                st['mean_ms'] = (st['mean_ms'] * st['n'] + dt * 1000) / (st['n'] + 1)
                st['n'] += 1
                st['max_ms'] = max(st['max_ms'], dt * 1000)
                if st['n'] > 1 and LOG_INFER < dt <= SLOW_INFER:
                    stalled('infer_minor', dt, count=False)
                if st['n'] > 1 and dt > SLOW_INFER:                 # 첫 추론은 GPU 준비로 느릴 수 있어 빼고 봄
                    slow_t = max(slow_t, dt)
                    stalled('infer', dt)
                    if dt <= GRACE and st['stalls'] <= MAX_STALLS:
                        # 이 결과(늦은 화면으로 만든 동작)는 버림: 목표 = 마지막으로 보낸 자세(그 자리 유지), 바로 새 화면으로 다시 추론
                        target = dict(sent)
                        s = stop()
                        if s:
                            why, stop_src = 'stopped', s
                            break
                        continue
                target = {m: act[i] for i, m in enumerate(c.ARM)}
                if trace is not None:
                    trace.append([round(t_inf - t0, 3)] + [round(fq[m], 4) for m in c.ARM]   # 시각 = 관절 읽은 때
                                 + [round(target[m], 4) for m in c.ARM] + [st['stalls'],
                                 round(t_cam * 1000, 1), round(dt * 1000, 1), round(tick_mx * 1000, 1), round(over_mx * 1000, 1)])
                    tick_mx = over_mx = 0.0
                if latched is None:
                    want_close = (act[5] < mid) if closed_is_low else (act[5] > mid)
                    closes = closes + 1 if want_close else 0
                    if closes >= LATCH_N:
                        latched, q_grasp = now(), dict(fq)
                        note('grip')
                g = c.GRIP_FIRM if latched else c.GRIP_OPEN
                if feedback:
                    feedback('policy', now() - t0, tick)
            tick += 1
            # 안전 검사 (보낼 값 기준, il_run_ros 와 같은 순서)
            dep = c.depth(target, p3, p4)
            st['depth_max'] = max(st.get('depth_max', 0.0), dep)
            if dep > deep + DEEP_STOP:                              # 시연과 동떨어지게 깊음 = 정책이 이상함 → 멈춤
                why, st['depth_stop'] = 'too_deep', round(dep, 3)
            elif dep > deep:                                        # 시연 최대 근처: 멈추지 않고 기준 깊이까지만 (내려가기 방향으로만 되돌림)
                target = dict(target)
                for m in c.DOWN:
                    target[m] -= (dep - deep) * (p4[m] - p3[m])
                st['clamped'] = st.get('clamped', 0) + 1
            elif max(abs(target[m] - p3[m]) for m in c.ARM) > FAR:
                why = 'too_far'
            elif now() - t0 > run_max:
                why = 'timeout'
            elif slow_t > GRACE or st['stalls'] > MAX_STALLS:
                why = 'slow'
            else:
                s = stop()
                if s:
                    why, stop_src = 'stopped', s
            if why:
                break
            sent = c.follow_step(sent, target, c.STEP / c.SUB)
            arm.stream(sent, g, dt=0.01)
            if latched and now() - latched > AFTER_GRIP:
                break
            tick_mx = max(tick_mx, now() - tic)
            want = max(0.0, period - (now() - tic))
            t_sl = now()
            sleep(want)
            over_mx = max(over_mx, now() - t_sl - want)           # 쉬라고 한 것보다 늦게 깬 시간 (다른 스레드가 파이썬을 쥐고 있으면 커짐)
    if watch:
        watch(False)                                            # 루프 끝: 아래 들기·정리 동작은 오래 걸려도 정상

    holding = latched is not None
    if why == 'stopped':
        arm.hold_here(c.GRIP_FIRM if holding else None)
        return ('stopped_holding' if holding else 'stopped'), q_grasp, f'멈춤({stop_src}): 그 자리에서 힘 유지'
    if why:
        retreat(arm, p3, p4, holding, stop)                     # 움직이는 동안에도 stop 을 봄 (= 정책 노드가 살아 있다는 신호도 계속)
        return why, None, {'too_deep': f'너무 깊이 내려가려 함 ({st.get("depth_stop", 0):.2f} > 멈춤 기준 {deep + DEEP_STOP:.2f})', 'too_far': '칸 위에서 너무 멀리 가려 함',
                           'timeout': f'{run_max:.0f}초 안에 못 잡음',
                           'slow': f'계속 멈춤 (멈춤 {st["stalls"]}번, 가장 긴 추론 {slow_t * 1000:.0f}ms) → 기록의 원인 확인'}[why]
    here = arm.follower()
    note('held')
    if check_empty and not has_tool(here['gripper_joint_1'], grasp_min):   # 공구마다 쥔 값이 달라 기본은 안 봄 (위 설명)
        retreat(arm, p3, p4, holding=False, stop=stop)
        return 'empty', None, f'빈손 (그리퍼 {rad_to_lerobot("gripper", here["gripper_joint_1"]):.1f})'
    if empty_check:                                             # 들어 올리기 전에 손목 카메라로 (D46). 잘못 '빈손'이어도 칸 안에서 여는 것 = 제자리에 둠
        try:
            empty, st['empty_score'] = empty_check()
        except Exception as e:                                  # 카메라를 못 읽음: 판단 없이 지금처럼 들어 올림
            empty, st['empty_err'] = False, repr(e)
        if empty:
            retreat(arm, p3, p4, holding=False, stop=stop)
            return 'empty', None, f'빈손 (손목 카메라에 빈 집게가 보임, 닮음 {st["empty_score"]:.2f})'
    if feedback:
        feedback('lift', now() - t0, tick)
    try:
        _go(arm, c.up_from(here, p3, p4), c.GRIP_FIRM, stop, vel=LIFT_VEL)   # 쥔 채로 들어 올리기 ("멈춰"면 그 자리)
    except Exception as e:
        if type(e).__name__ != 'Stopped':
            raise
        return 'stopped_holding', q_grasp, '들어 올리다 멈춤: 그 자리에서 힘 유지'
    note('lifted')
    return 'ok', q_grasp, '쥠'


def place(arm, q_grasp, p3, p4, stop=None):
    """되돌려 넣기: 쥐었던 자세 위 → 쥐었던 자세 → 천천히 열기 → 위로 → 칸 위. il_run_ros 의 '제자리에 내려놓기' 그대로."""
    _go(arm, c.up_from(q_grasp, p3, p4), c.GRIP_FIRM, stop)
    _go(arm, q_grasp, c.GRIP_FIRM, stop, tol=0.35)
    _go(arm, q_grasp, c.GRIP_OPEN, stop, vel=SLOW, tol=0.35)
    _go(arm, c.up_from(q_grasp, p3, p4), c.GRIP_OPEN, stop)
    _go(arm, p3, c.GRIP_OPEN, stop)


def straight_pose(q_grasp, p_grip):
    """되돌려 넣을 자세 (D49→D51, 사용자): 쥐었던 자세 그대로(공구가 있던 자리·높이) + 손목 회전(joint5)만 찍어 둔 쥐는 점처럼 똑바로.
    판(칸)이 조금 밀려도 실제로 쥐었던 자리에 넣음 (찍어 둔 좌표 전체를 쓰면 판이 밀렸을 때 어긋나고, 12-09 실기에서 살짝 아래로 들어감)."""
    t = {m: q_grasp[m] for m in c.ARM}
    t['joint5'] = p_grip['joint5']
    return t


def wait_stable(read, now=time.time, sleep=time.sleep, min_sec=1.0, max_sec=4.0, spread=4.0, n=5):
    """카메라를 막 켰을 때 노출이 자리 잡을 때까지 (D41). 정책은 안정된 화면으로 배움.
    read() → {'top': 영상, 'wrist': 영상}. min_sec 이 지나고 최근 n 번(0.1초 간격) 밝기 평균의 폭이 카메라마다 spread 안이면 True.
    max_sec 안에 안 되면 False (영상이 안 와도 False)."""
    t0, hist = now(), []
    while now() - t0 < max_sec:
        try:
            imgs = read()
            hist.append({k: float(v[::8, ::8].mean()) for k, v in imgs.items()})
        except Exception:
            hist.clear()
        hist = hist[-n:]
        if now() - t0 >= min_sec and len(hist) == n:
            if all(max(h[k] for h in hist) - min(h[k] for h in hist) <= spread for k in hist[0]):
                return True
        sleep(0.1)
    return False
