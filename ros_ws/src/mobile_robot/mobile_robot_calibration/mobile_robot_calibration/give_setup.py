"""건네기 1단계: 팔이 손을 따라갈 위·아래 끝(로봇 한계)을 정한다. 손은 필요 없음 → 노트북 앞에서 키보드로.
2단계(손 높이 매핑)는 give_sweep (정면에 서서, 키보드 없이).

  ros2 run mobile_robot_calibration give_setup          # robot hand_give:=true 가 켜져 있고, 팔은 home, 공구는 빼 둠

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

SEQ_FILE = os.path.expanduser('~/tray_seq.json')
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


def status_line(elbow, dr, up, hv):
    arrow = '▲위' if dr and dr == up else '▼아래' if dr else '■'
    e = '  -  ' if elbow is None or (isinstance(elbow, float) and math.isnan(elbow)) else f'{elbow:6.1f}'
    return f'  팔꿈치 {e}  {arrow}  ' + ('손 없음' if hv is None else f'손 y={hv:.0f}')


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
    if backend != 'lerobot':                         # 손으로 미세 조정(jog)은 예전 팔 서버에만 있음
        ex.shutdown()
        spin_t.join(2.0)
        node.destroy_node()
        rclpy.shutdown()
        logf.close()
        raise SystemExit('give_setup 은 예전 팔 서버에서만 됩니다: robot arm_backend:=lerobot 로 켠 뒤 (높이 보정은 give_sweep 이 기본)')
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
