"""건네기 1단계: 팔이 손을 따라갈 위·아래 끝(로봇 한계)을 정한다. 손은 필요 없음 → 노트북 앞에서 키보드로.
2단계(손 높이 매핑)는 give_sweep (정면에 서서, 키보드 없이).

  ros2 run mobile_robot_calibration give_setup          # robot 이 켜져 있고, 팔은 home, 공구는 빼 둠

팔 노드(ros2_control, 기본) — 한 칸씩 (12-14)
  w = 한 칸 위   x = 한 칸 아래   Enter = 지금 높이 저장 (1번째 위 끝, 2번째 아래 끝)   q = 그만
  한 칸 = 기존 위·아래 사이의 5% (팔꿈치 약 3°). 팔꿈치·손목을 같이 움직여 그리퍼 각도 유지 (give_sweep 과 같은 선).
  **처음 정한 위·아래(give_limits_outer) 바깥으로는 안 감.** 움직이다 걸려 멈추면(카메라 선이 당김 등) 한 칸 되돌아옴.
  12-14: 그리퍼 카메라 선이 맨 위에서 팽팽해져 팔 제어기가 멈춤 → 선이 당기기 전 높이를 위 끝으로.

예전 팔 서버(robot arm_backend:=lerobot) — 꾹 눌러 연속 (아래 설명)

조작 (팔이 건넴 자세로 간 뒤)
  w 꾹  위로      x 꾹  아래로      떼면  멈춤      Enter  저장      r  위아래 반대      q  그만
  1) 팔을 위 끝까지 올리고 Enter      2) 아래 끝까지 내리고 Enter
  (한글 입력 상태여도 ㅈ/ㅌ 로 동작)

움직이는 방식
  키를 누르고 있는 동안 팔 서버에 jog(방향)을 0.05초마다 보낸다. 속도·가속 제한과 '0.5초 안 오면 멈춤'(데드맨)은
  팔 서버가 한다 → 키를 떼거나 이 프로그램이 죽어도 팔은 스스로 감속해서 선다.
  팔꿈치를 움직이고 손목은 반대로 돌려 그리퍼 각도를 유지한다.

저장
  tray_seq.json 의 give_limits = [위 자세, 아래 자세] (원본 → tray_seq.json.bak-setup).
  기록: ~/handover_logs/setup-날짜/setup.log
"""
import json
import math
import os
import statistics
import sys
import threading
import time

from mobile_robot_common import handover as ho

SEQ_FILE = (os.environ.get('TRAY_SEQ') or os.path.expanduser('~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm/config/tray_seq.json'))   # 저장소 (12-17)
LOG_ROOT = os.path.expanduser('~/handover_logs')
ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
JOINT = 'elbow_flex'
UP = -1                 # 팔꿈치 값이 작아지는 쪽이 위 (2026-11-30 실측). 반대면 실행 중 r
HOLD_SEC = 0.7          # 마지막 w/x 입력 후 이 시간까지는 '누르고 있음' (터미널 키 반복이 ~0.5초 뒤 시작)
TICK = 0.05             # jog 를 보내는 간격 (팔 서버 데드맨 0.5초보다 훨씬 짧게)
MEASURE_SEC = 1.5       # Enter 때 손목 y 를 재는 시간
MIN_SPAN_PX = 40.0      # 위·아래 손목 y 차이가 이보다 작으면 저장 안 함
EDGE_V = 8.0            # 아래 끝에서 손이 안 보이면 화면 아래 끝(h − EDGE_V)


# ---------- 키보드 (한 글자씩) ----------
# 한글 입력 상태(한/영)여도 같은 자리 키로 동작: w=ㅈ x=ㅌ r=ㄱ q=ㅂ (2026-12-01: 한글 상태라 w/x 가 안 먹었음)
KO_KEYS = {'ㅈ': 'w', 'ㅉ': 'w', 'ㅌ': 'x', 'ㄱ': 'r', 'ㄲ': 'r', 'ㅂ': 'q', 'ㅃ': 'q'}


def normalize_key(c):
    return KO_KEYS.get(c, c.lower() if c in 'WXRQ' else c)


class Keys:
    def __init__(self):
        import queue
        self.q = queue.Queue()
        self.fd = self.old = None
        if sys.stdin.isatty():
            import termios
            import tty
            self.fd = sys.stdin.fileno()
            self.old = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        import codecs
        dec = codecs.getincrementaldecoder('utf-8')(errors='ignore')   # 한글(3바이트)도 한 글자로
        while True:
            if self.fd is not None:
                b = os.read(self.fd, 1)
                if not b:
                    return
                c = dec.decode(b)
                if not c:
                    continue
            else:
                c = sys.stdin.read(1)
                if not c:
                    return
            self.q.put('\n' if c == '\r' else normalize_key(c))

    def get(self):
        import queue
        try:
            return self.q.get_nowait()
        except queue.Empty:
            return None

    def wait_enter(self, msg):
        print(msg, end='', flush=True)
        while self.get() is not None:
            pass
        while self.q.get() != '\n':
            pass
        print()

    def restore(self):
        if self.old is not None:
            import termios
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)
            self.old = None


# ---------- 계산 (테스트 가능) ----------
def key_dir(last_key, t_key, now, up=UP):
    """마지막 w/x 와 그 시각 → 보낼 방향 (+1/-1/0). HOLD_SEC 지나면 뗀 것."""
    if last_key not in ('w', 'x') or now - t_key > HOLD_SEC:
        return 0
    return up if last_key == 'w' else -up


def save_limits(d, top_q, bottom_q):
    """위·아래 팔 자세 → tray_seq dict (give_limits). 문제가 있으면 ValueError."""
    if abs(top_q[JOINT] - bottom_q[JOINT]) < 3:
        raise ValueError('위·아래 팔 높이 차이가 너무 작습니다 (w/x 로 움직인 뒤 Enter)')
    d = dict(d)
    d['give_limits'] = [{'q': {**{m: round(q[m], 2) for m in ARM}, 'gripper': 47.0}, 'slow': True}
                        for q in (top_q, bottom_q)]
    return d


STEP_F = 0.05           # 한 칸 (팔 노드 모드)


def outer_limits(d):
    """한 칸씩 움직일 선의 양 끝 = 처음 정한 위·아래 (한 번 좁혀도 다시 넓힐 수 있게 따로 둠)."""
    lim = d.get('give_limits_outer') or d.get('give_limits')
    if not lim or len(lim) != 2:
        raise ValueError('give_limits 가 없습니다 (예전 팔 서버로 처음 한계를 정해야 함)')
    return lim[0]['q'], lim[1]['q']


def f_of(q, top, bottom):
    """지금 자세 → 선 위 위치 f (0 = 위 끝, 1 = 아래 끝, 팔꿈치 기준, 범위 안으로)."""
    span = bottom[JOINT] - top[JOINT]
    if abs(span) < 1e-6:
        return 0.0
    return min(1.0, max(0.0, (q[JOINT] - top[JOINT]) / span))


def next_f(f, key, step=STEP_F):
    """w = 위로 한 칸, x = 아래로 한 칸. 끝에서 더는 안 감 (None)."""
    n = round(f - step, 3) if key == 'w' else round(f + step, 3) if key == 'x' else f
    n = min(1.0, max(0.0, n))
    return None if abs(n - f) < 1e-9 else n


def save_step_limits(d, f_top, f_bot):
    """저장한 두 f → 새 give_limits (처음 한계는 give_limits_outer 로 남김). 문제가 있으면 ValueError."""
    from mobile_robot_calibration.give_sweep import lerp_pose
    top, bottom = outer_limits(d)
    if f_bot - f_top < 2 * STEP_F - 1e-9:
        raise ValueError(f'위({f_top:.0%})가 아래({f_bot:.0%})보다 두 칸 이상 위여야 합니다')
    d2 = dict(d)
    d2['give_limits_outer'] = d.get('give_limits_outer') or d['give_limits']
    d2['give_limits'] = [{'q': {**lerp_pose(top, bottom, f), 'gripper': 47.0}, 'slow': True} for f in (f_top, f_bot)]
    return d2


def status_line(elbow, dr, up, hv):
    arrow = '▲위' if dr and dr == up else '▼아래' if dr else '■'
    e = '  -  ' if elbow is None or (isinstance(elbow, float) and math.isnan(elbow)) else f'{elbow:6.1f}'
    return f'  팔꿈치 {e}  {arrow}  ' + ('손 없음' if hv is None else f'손 y={hv:.0f}')


# ---------- 실행: 팔 노드(한 칸씩) ----------
def run_steps(send, log):
    """팔 노드용: w/x 한 번 = 한 칸 (팔이 서고 나서 다음 키). 걸려 멈추면 한 칸 되돌아옴. 끝나면 찍어 둔 길로 home."""
    from mobile_robot_calibration.give_sweep import lerp_pose

    def call(cmd, **kw):
        try:
            r = send(cmd, **kw)
        except Exception as e:
            r = {'ok': False, 'msg': f'팔 연결 안 됨: {e}'}
        if cmd not in ('status', 'sense'):
            log('send', cmd, kw, '→', r)
        return r

    def settle(timeout=25.0):
        """움직임이 끝날 때까지 → 끝난 상태 (holding = 잘 섬, stopped/error = 걸려 멈춤 등)."""
        t_end = time.time() + timeout
        st = None
        while time.time() < t_end:
            st = call('status').get('state')
            if st not in ('moving_run', None):
                return st
            time.sleep(0.1)
        return st

    def go(q):
        r = call('run', seq='', qs=[{'q': q, 'slow': True}], after='holding', setup=True)
        if not r.get('ok'):
            print(f'  팔 거절: {r.get("msg")}')
            return False
        return settle() == 'holding'

    d, moved = None, False
    kb = None
    try:
        with open(SEQ_FILE) as f:
            d = json.load(f)
        if not d.get('give') or not d.get('release'):
            raise SystemExit('give·release 경로가 필요합니다')
        try:
            top, bottom = outer_limits(d)
        except ValueError as e:
            raise SystemExit(str(e))
        if call('status').get('state') != 'idle':
            raise SystemExit('팔이 home(idle)이 아닙니다. "핑키야, 제자리로 가" 뒤 다시')
        kb = Keys()
        kb.wait_enter('공구를 빼고 팔 주변을 비워 주세요. 시작하려면 Enter (건넴 자세로 갑니다) ')
        moved = True
        r = call('run', seq='release', reverse=True, after='holding')   # home → 건넴 자세 (찍어 둔 길)
        if not r.get('ok'):
            raise SystemExit(f'팔 거절: {r.get("msg")}')
        st = settle()
        if st != 'holding':
            raise SystemExit(f'건넴 자세로 못 갔습니다 ({st}). 카메라 선이 당기는지 확인')
        cur = call('sense').get('q') or {}
        f = round(f_of(cur, top, bottom) / STEP_F) * STEP_F if JOINT in cur else 0.5
        if not go(lerp_pose(top, bottom, f)):
            raise SystemExit('선 위로 못 옮겼습니다')
        print('\n  w = 한 칸 위   x = 한 칸 아래   Enter = 저장   q = 그만   (한 칸 ≈ 팔꿈치 3°)')
        print('  카메라 선을 보면서 올리세요. 당기기 시작하면 한 칸 내리고 Enter')
        print('  [1/2] 위 끝을 정하고 Enter')
        saved = []
        print(f'  지금 {f:.0%} (0% = 처음 위 끝, 100% = 처음 아래 끝)')
        while len(saved) < 2:
            c = kb.get()
            if c is None:
                time.sleep(0.05)                           # Ctrl+C 가 바로 먹게 (막히는 get 대신)
                continue
            if c == 'q':
                raise SystemExit('그만')
            if c == '\n':
                saved.append(f)
                log('save', len(saved), f)
                print(f'  저장 {len(saved)}/2: {f:.0%}')
                if len(saved) == 1:
                    print('  [2/2] 아래 끝을 정하고 Enter')
                continue
            if c not in ('w', 'x'):
                continue
            n = next_f(f, c)
            if n is None:
                print('  처음 정한 끝입니다. 더는 안 갑니다')
                continue
            ok = go(lerp_pose(top, bottom, n))
            while kb.get() is not None:                    # 움직이는 동안 쌓인 키는 버림 (한 번 = 한 칸)
                pass
            if ok:
                f = n
                print(f'  {"▲" if c == "w" else "▼"} {f:.0%}  (팔꿈치 {lerp_pose(top, bottom, f)[JOINT]:.1f})')
                continue
            print(f'  ⚠️ {n:.0%} 에서 걸려 멈춤 → {f:.0%} 로 되돌아감 (여기가 끝)')
            log('blocked', n)
            if not go(lerp_pose(top, bottom, f)):
                raise SystemExit('되돌아가지 못했습니다')
        f_top, f_bot = min(saved), max(saved)
        try:
            d2 = save_step_limits(d, f_top, f_bot)
        except ValueError as e:
            raise SystemExit(f'저장 안 함: {e}')
        with open(SEQ_FILE + '.bak-setup', 'w') as fo:
            json.dump(d, fo, indent=1)
        with open(SEQ_FILE, 'w') as fo:
            json.dump(d2, fo, indent=1)
        lim = d2['give_limits']
        print(f'저장 → {f_top:.0%} ~ {f_bot:.0%} (팔꿈치 {lim[0]["q"][JOINT]:.1f} ~ {lim[1]["q"][JOINT]:.1f}), 원본 {SEQ_FILE}.bak-setup')
        log('saved', lim)
    except KeyboardInterrupt:
        print('\n멈춤')
    except SystemExit as e:
        if str(e):
            print(e)
    finally:
        if kb:
            kb.restore()
        try:
            if moved and d:                                # 어디서 끝나든: 건넴 자세 → 찍어 둔 길로 home
                print('home 으로 돌아갑니다')
                call('run', seq='', qs=[{'q': {m: d['give'][0]['q'][m] for m in ARM}, 'slow': True}],
                     after='holding', setup=True)
                settle()
                call('run', seq='release', after='idle')
                settle()
        except Exception as e:
            print('home 으로 못 감:', e, '→ "핑키야, 제자리로 가"')


# ---------- 실행 ----------
def main():
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String

    stamp = time.strftime('%Y%m%d-%H%M%S')
    log_dir = os.path.join(LOG_ROOT, f'setup-{stamp}')
    os.makedirs(log_dir, exist_ok=True)
    logf = open(os.path.join(log_dir, 'setup.log'), 'w')

    def log(*a):
        logf.write(f'{time.time():.3f} ' + ' '.join(str(x) for x in a) + '\n')
        logf.flush()

    class N(Node):
        def __init__(self):
            super().__init__('give_setup')
            self.msg, self.t = None, 0.0
            self.create_subscription(String, '/person/wrists', self.on_w, 10)
            self.rec = self.create_publisher(String, '/handover/record', 10)

        def on_w(self, m):
            try:
                self.msg, self.t = json.loads(m.data), time.time()
            except ValueError:
                pass

        def hand(self, ref, side):
            if self.msg and time.time() - self.t < 0.3:
                return ho.offered_hand(self.msg, ref, side=side)
            return None

    from rclpy.signals import SignalHandlerOptions
    # Ctrl+C 를 rclpy 가 가로채 ROS 를 먼저 닫으면 finally 의 '건넴 자세 → home' 복귀가 안 됨 (arm_node 와 같은 이유)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = N()
    ex = SingleThreadedExecutor()
    ex.add_node(node)

    def spin():
        try:
            ex.spin()
        except Exception as e:
            if rclpy.ok():
                print(f'  (ROS 받기 멈춤: {e!r})')
    spin_t = threading.Thread(target=spin, daemon=True)
    spin_t.start()
    from mobile_robot_arm.arm_link import make_call
    send, backend = make_call(node)
    if backend != 'lerobot':                         # 팔 노드(ros2_control): jog 가 없음 → 한 칸씩 (12-14)
        try:
            run_steps(send, log)
        finally:
            ex.shutdown(timeout_sec=1.0)
            spin_t.join(timeout=2.0)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            print(f'기록: {log_dir}')
            logf.close()
        return
    kb = Keys()

    def call(cmd, **kw):
        try:
            r = send(cmd, **kw)
        except Exception as e:
            r = {'ok': False, 'msg': f'팔 서버 연결 안 됨: {e}'}
        if cmd not in ('jog', 'status', 'sense'):
            log('send', cmd, kw, '→', r)
        return r

    def wait_state(goal, timeout=20.0):
        t_end = time.time() + timeout
        while time.time() < t_end:
            st = call('status').get('state')
            if st in goal:
                return st
            time.sleep(0.1)
        return call('status').get('state')

    def arm_pose():
        st = call('status')
        sp = (st.get('track') or {}).get('sp')
        return dict(sp) if sp else dict(call('sense').get('q') or {})

    d, moved = None, False
    try:
        with open(SEQ_FILE) as f:
            d = json.load(f)
        if not d.get('give') or not d.get('release'):
            raise SystemExit('give·release 경로가 필요합니다 (tray_teach.py 로 찍기)')
        st = call('status').get('state')
        if st != 'idle':
            raise SystemExit(f'팔이 home(idle)이 아닙니다({st}). "핑키야, 제자리로 가" 뒤 다시')
        t_end = time.time() + 15
        while not node.msg and time.time() < t_end:
            time.sleep(0.3)
        if not node.msg:
            raise SystemExit('/person/wrists 가 안 옵니다. robot hand_give:=true 로 켰는지 확인하세요')
        w, h = node.msg.get('w', 640), node.msg.get('h', 480)
        node.rec.publish(String(data=f'start setup-{stamp}'))
        log('start', 'w', w, 'h', h)

        kb.wait_enter('공구를 빼고 팔 주변을 비워 주세요. 시작하려면 Enter (건넴 자세로 갑니다) ')
        r = call('run', seq='release', reverse=True, after='holding')   # home → 물러난 자세 → 건넴 자세 (찍어 둔 길)
        if not r.get('ok'):
            raise SystemExit(f'팔 거절: {r.get("msg")}')
        moved = True
        if wait_state(('holding',)) != 'holding':
            raise SystemExit('건넴 자세로 못 갔습니다')

        print('\n  w 꾹 = 위로   x 꾹 = 아래로   떼면 멈춤   Enter = 저장   r = 위아래 반대   q = 그만')
        labels = ['팔을 위 끝까지 올리고 Enter', '팔을 아래 끝까지 내리고 Enter']
        print('  [1/2] ' + labels[0])
        up, side, ref = UP, None, (w / 2, h / 2)
        disp = ho.OneEuro()
        saved = []
        last_key, t_key, last_dir, shown = None, 0.0, 0, ''
        elbow = arm_pose().get(JOINT)
        while len(saved) < 2:
            enter = False
            c = kb.get()
            while c is not None:                       # 쌓인 키를 다 읽음 (꾹 누르면 반복 입력이 들어옴)
                if c in ('w', 'x'):
                    last_key, t_key = c, time.time()
                elif c == 'r':
                    up = -up
                    print('\n  위아래를 바꿨습니다')
                    shown = ''
                elif c == 'q':
                    raise SystemExit('\n그만')
                elif c == '\n':
                    enter = True
                    last_key = None
                c = kb.get()
            dr = 0 if enter else key_dir(last_key, t_key, time.time(), up)
            if dr or last_dir:                         # 움직이는 중이거나 막 멈출 때 (멈춤 0 은 꼭 한 번)
                r = call('jog', dir=dr, joint=JOINT, comp=1.0)
                if dr != last_dir:
                    log('jog', dr, '→', r)
                if not r.get('ok'):
                    print(f'\n  팔: {r.get("msg")}')
                    shown = ''
            last_dir = dr
            st = call('status')
            if st.get('state') not in ('tracking', 'holding'):
                raise SystemExit(f'\n팔이 멈춤: {st.get("state")} {st.get("msg", "")}')
            sp = (st.get('track') or {}).get('sp')
            if sp:
                elbow = sp.get(JOINT, elbow)
            hd = node.hand(ref, side)
            hv = None
            if hd:
                ref = (hd['u'], hd['v'])
                hv = disp(time.time(), hd['v'])
            line = status_line(elbow, dr, up, hv)
            if line != shown:
                print('\r\x1b[2K' + line, end='', flush=True)
                shown = line

            if enter:                                  # 저장: 설 때까지 기다리고 손목 재기 (그동안 jog 0 → 그 자리)
                t_end = time.time() + 2.0
                while time.time() < t_end and not (call('status').get('track') or {}).get('settled', True):
                    time.sleep(0.05)
                pose = arm_pose()
                print()
                log('save', len(saved) + 1, pose)
                saved.append(pose)
                print(f'  저장 {len(saved)}/2: 팔꿈치 {pose.get(JOINT, 0):.1f}')
                if len(saved) < 2:
                    print('  [2/2] ' + labels[1])
                shown = ''
            time.sleep(TICK)

        call('jog', dir=0, joint=JOINT)
        try:
            d2 = save_limits(d, saved[0], saved[1])
        except ValueError as e:
            raise SystemExit(f'저장 안 함: {e}')
        with open(SEQ_FILE + '.bak-setup', 'w') as f:
            json.dump(d, f, indent=1)
        with open(SEQ_FILE, 'w') as f:
            json.dump(d2, f, indent=1)
        print(f'저장 → 팔꿈치 {d2["give_limits"][0]["q"][JOINT]:.1f}(위) ~ {d2["give_limits"][1]["q"][JOINT]:.1f}(아래)')
        print('다음: 로봇 정면, 그리퍼에 손이 닿는 자리에서  ros2 run mobile_robot_calibration give_sweep')
        log('saved', d2['give_limits'])
    except KeyboardInterrupt:
        print('\n멈춤')
    except SystemExit as e:
        if str(e):
            print(e)
    finally:
        kb.restore()
        try:
            if moved:                                  # 어디서 끝나든: 멈추고 → 건넴 자세 → 찍어 둔 길로 home
                call('jog', dir=0, joint=JOINT)
                call('track_stop')
                wait_state(('holding', 'idle', 'stopped'))
                print('home 으로 돌아갑니다')
                call('run', seq='', qs=[{'q': {m: d['give'][0]['q'][m] for m in ARM}, 'slow': True}],
                     after='holding', setup=True)
                wait_state(('holding',))
                call('run', seq='release', after='idle')
                wait_state(('idle',))
        except Exception as e:
            print('home 으로 못 감:', e, '→ "핑키야, 제자리로 가"')
        node.rec.publish(String(data='stop'))
        time.sleep(0.3)
        print(f'기록: {log_dir}')
        logf.close()
        ex.shutdown(timeout_sec=1.0)
        spin_t.join(timeout=2.0)          # 도는 스레드를 먼저 끝냄 ('terminate called without an active exception' 방지)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
