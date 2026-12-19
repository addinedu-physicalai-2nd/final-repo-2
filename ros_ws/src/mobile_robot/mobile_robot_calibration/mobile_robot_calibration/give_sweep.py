"""건네기 2단계: 손 높이(화면 y) ↔ 팔 높이 매핑을 키보드 없이 잰다 (자동 훑기).

  ros2 run mobile_robot_calibration give_sweep          # robot hand_give:=true, 팔은 home, 공구는 빼 둠, give_setup(팔 한계) 먼저

사람은 로봇 정면, 그리퍼에 손이 닿는 자리에 선다. 프로그램을 켠 뒤 Enter 한 번이면 나머지는 스피커 안내대로:
  팔이 위 끝 → 아래 끝을 N(기본 5)단계로 스스로 옮겨 감. 단계마다
    1) "손을 떼 주세요"  → 손이 그리퍼에서 떨어진 걸 확인한 뒤에만 팔이 움직임 (손을 댄 채로 팔이 움직이지 않게)
    2) 팔이 다음 높이에 서면 "그리퍼에 손을 대 주세요"
    3) 손목이 1초 가만있으면 그 y(중앙값)를 저장하고 "좋아요"
  끝나면 손 y 가 아래로 갈수록 커지는 점만 남겨(뒤집힌 점은 버림) 저장.
저장: tray_seq.json 의 give_grid = 단계별 팔 자세, ~/give_grid.json = 단계별 손 y (원본은 .bak-sweep)
설계 근거: 아래에서 올려다보는 카메라는 높이 ↔ y 가 직선이 아님 → 점을 여러 개 (독립 검토 2건 같은 결론, 2026-12-01)
"""
import json
import os
import statistics
import sys
import threading
import time

from mobile_robot_common import handover as ho

SEQ_FILE = (os.environ.get('TRAY_SEQ') or os.path.expanduser('~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm/config/tray_seq.json'))   # 저장소 (12-17)
ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
N_STEPS = 5
STILL_SEC = 1.0         # 손목이 이만큼 가만있으면 저장
STILL_TOL = 10.0        # px
TOUCH_TIMEOUT = 15.0    # 이 안에 손을 안 대면 한 번 더 안내, 그래도 없으면 그 단계 건너뜀
AWAY_PX = 60.0          # 손을 뗐다 = 저장한 y 에서 이만큼 멀어지거나 손이 안 보임
AWAY_TIMEOUT = 6.0
MIN_POINTS = 3
MOVED_PX = 30.0         # 안내 뒤 이만큼 움직여 와서 멈춘 손만 '댄 손' (가만히 늘어뜨린 손을 잘못 재지 않게)
MIN_SPAN_PX = 60.0


def lerp_pose(top, bottom, f):
    return {m: round(top[m] + (bottom[m] - top[m]) * f, 2) for m in ARM}


def touched_side(stables, v0, moved_px=MOVED_PX):
    """손마다 (안정이면 (u, v), 아니면 None), 안내 때 손 y v0 → 그리퍼에 '와서' 멈춘 손 'l'/'r' 또는 None (테스트 가능).
    2026-12-01: 내려놓은 손(가만있음)을 댄 손으로 잘못 잼 / 1번에서 고른 손과 다른 손을 대면 엉뚱한 손을 잼 → 손을 고정하지 않고 '움직여 온 손'."""
    best = None
    for sd, st in stables.items():
        if st is None:
            continue
        if v0.get(sd) is not None and abs(st[1] - v0[sd]) < moved_px:
            continue
        if best is None or st[1] < best[1][1]:          # 둘 다면 더 높은 손 (내린 손보다 내민 손)
            best = (sd, st)
    return best[0] if best else None


def build_result(d, limits, pts, w, h, u_ref, sh_w, dist=None):
    """pts = [(f, v 또는 None)] → (새 tray_seq, calib). 문제가 있으면 ValueError (테스트 가능)."""
    good = ho.monotonic_points(pts)
    if len(good) < MIN_POINTS:
        raise ValueError(f'쓸 수 있는 점이 {len(good)}개뿐입니다 (최소 {MIN_POINTS})')
    if good[-1][1] - good[0][1] < MIN_SPAN_PX:
        raise ValueError(f'손 높이 범위가 {good[-1][1] - good[0][1]:.0f}px 로 작습니다')
    top, bottom = limits[0]['q'], limits[1]['q']
    d = dict(d)
    d['give_grid'] = [{'q': {**lerp_pose(top, bottom, f), 'gripper': 47.0}, 'slow': True} for f, _ in good]
    calib = {'u_ref': round(u_ref, 1), 'sh_w': sh_w, 'w': w, 'h': h, 'kind': 'sweep',
             'points': [{'i': i + 1, 'v': round(v, 1), 'f': round(f, 3)} for i, (f, v) in enumerate(good)],
             'dropped': [f for f, v in pts if (f, v) not in good],
             'made': time.strftime('%Y-%m-%d %H:%M')}
    if dist is not None:
        calib['dist'] = round(dist, 3)      # 건넴 거리 D: 이리 와 정지 거리 + 가져와줘 거리 맞추기 기준
    return d, calib


def main():
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String

    n_steps = int(sys.argv[1]) if sys.argv[1:] else N_STEPS
    stamp = time.strftime('%Y%m%d-%H%M%S')
    log_dir = os.path.expanduser(f'~/handover_logs/sweep-{stamp}')
    os.makedirs(log_dir, exist_ok=True)
    logf = open(os.path.join(log_dir, 'sweep.log'), 'w')

    def log(*a):
        logf.write(f'{time.time():.3f} ' + ' '.join(str(x) for x in a) + '\n')
        logf.flush()

    class N(Node):
        def __init__(self):
            super().__init__('give_sweep')
            self.msg, self.t = None, 0.0
            self.create_subscription(String, '/person/wrists', self.on_w, 10)
            self.rec = self.create_publisher(String, '/handover/record', 10)
            self.say_pub = self.create_publisher(String, '/robot/say', 10)
            try:
                from mobile_robot_common.scan_reader import ScanReader
                self.scan = ScanReader(self)
            except Exception as e:
                print('  라이다 못 읽음 (건넴 거리 D 없이 저장):', e)
                self.scan = None

        def dist(self):
            """지금 사람까지 거리 [m] (라이다, 이리 와·가져와줘와 같은 계산). 못 재면 None."""
            from mobile_robot_common import geometry as geo
            m = self.msg if self.msg and time.time() - self.t < 0.3 else None
            pts = self.scan.points() if self.scan else None
            per = ho.biggest(m) if m else None
            u = geo.torso_u(per) if per else None
            if u is None or pts is None:
                return None
            return geo.person_distance(pts, geo.bearing_from_u(u, m.get('w', 640)))

        def on_w(self, m):
            try:
                self.msg, self.t = json.loads(m.data), time.time()
            except ValueError:
                pass

        def hands(self):
            """가장 큰 사람의 두 손목 {'l': {'u','v_raw','sh_w',...} 또는 None, 'r': ...} (원시 y)."""
            if not self.msg or time.time() - self.t > 0.3:
                return {'l': None, 'r': None}
            return {sd: ho.offered_hand(self.msg, (0, 0), side=sd) for sd in ('l', 'r')}

        def say(self, text):
            print('  🔊', text)
            if not rclpy.ok():
                return
            log('say', text)
            self.say_pub.publish(String(data=text))

    from rclpy.signals import SignalHandlerOptions
    # Ctrl+C 를 rclpy 가 가로채 ROS 를 먼저 닫으면 finally 의 '건넴 자세 → home' 복귀가 안 됨 (arm_node 와 같은 이유)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = N()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    def spin():
        try:
            ex.spin()
        except Exception as e:                            # Ctrl+C 로 ROS 가 먼저 꺼질 때
            if rclpy.ok():
                print(f'  (ROS 받기 멈춤: {e!r})')
    spin_t = threading.Thread(target=spin, daemon=True)
    spin_t.start()
    from mobile_robot_arm.arm_link import make_call
    send, backend = make_call(node)                  # 팔 노드(ros2_control, 기본) 또는 예전 팔 서버 소켓
    print(f'  팔 연결: {backend}')

    def call(cmd, **kw):
        try:
            r = send(cmd, **kw)
        except Exception as e:
            r = {'ok': False, 'msg': f'팔 서버 연결 안 됨: {e}'}
        if cmd not in ('status', 'sense'):
            log('send', cmd, kw, '→', r)
        return r

    def wait_state(goal, timeout=25.0):
        t_end = time.time() + timeout
        while time.time() < t_end:
            if call('status').get('state') in goal:
                return True
            time.sleep(0.1)
        return False

    def move_to(q):
        r = call('run', seq='', qs=[{'q': q, 'slow': True}], after='holding', setup=True)
        if not r.get('ok'):
            raise SystemExit(f'팔 거절: {r.get("msg")}')
        if not wait_state(('holding',)):
            raise SystemExit('팔이 그 높이에 도착하지 않았습니다')

    d, moved = None, False
    try:
        with open(SEQ_FILE) as f:
            d = json.load(f)
        limits = d.get('give_limits')
        if not limits or len(limits) != 2:
            raise SystemExit('팔 한계가 없습니다. 먼저 노트북 앞에서  ros2 run mobile_robot_calibration give_setup')
        if call('status').get('state') != 'idle':
            raise SystemExit('팔이 home(idle)이 아닙니다. "핑키야, 제자리로 가" 뒤 다시')
        t_end = time.time() + 10
        while not node.msg and time.time() < t_end:
            time.sleep(0.3)
        if not node.msg:
            raise SystemExit('/person/wrists 가 안 옵니다. robot hand_give:=true 로 켰는지 확인하세요')
        w, h = node.msg.get('w', 640), node.msg.get('h', 480)
        input(f'공구를 빼 주세요. Enter 를 누르고 로봇 정면, 그리퍼에 손이 닿는 자리에 서 주세요 ({n_steps}단계) ')
        node.rec.publish(String(data=f'start sweep-{stamp}'))
        moved = True                                 # 받아들여지기 전부터: 늦게 받아들여져도 끝날 때 되돌림
        r = call('run', seq='release', reverse=True, after='holding')
        if not r.get('ok'):
            raise SystemExit(f'팔 거절: {r.get("msg")}')
        if not wait_state(('holding',)):
            raise SystemExit('건넴 자세로 못 갔습니다')
        time.sleep(3.0)                                 # 자리 잡을 시간

        top, bottom = limits[0]['q'], limits[1]['q']
        fracs = [i / (n_steps - 1) for i in range(n_steps)] if n_steps > 1 else [0.0]
        pts, side, us, shs, last_v, dists = [], None, [], [], None, []
        for k, f in enumerate(fracs):
            if last_v is not None:                     # 1) 손을 뗀 걸 확인한 뒤에만 팔을 움직임
                node.say('손을 떼 주세요')
                t_end = time.time() + AWAY_TIMEOUT
                while time.time() < t_end:
                    hd = node.hands()[side]
                    if hd is None or abs(hd['v_raw'] - last_v) > AWAY_PX:
                        break
                    time.sleep(0.05)
                else:
                    node.say('손을 떼야 팔이 움직여요')
                    raise SystemExit('손이 그리퍼에서 떨어지지 않아 멈춤 (안전)')
                time.sleep(0.5)
            print(f'\n[{k + 1}/{n_steps}] 팔 높이 {f:.0%} (위 0% → 아래 100%)')
            move_to(lerp_pose(top, bottom, f))
            node.say(f'{k + 1}번. 그리퍼에 손을 대 주세요')
            hs = node.hands()
            v0 = {sd: (hs[sd]['v_raw'] if hs[sd] else None) for sd in ('l', 'r')}   # 안내 때 손 위치
            still = {sd: ho.HandFilter(window=STILL_SEC, tol=STILL_TOL) for sd in ('l', 'r')}
            got, asked = None, False
            t_end = time.time() + TOUCH_TIMEOUT
            while got is None:
                if time.time() > t_end:
                    if asked:
                        break
                    node.say('그리퍼에 손을 대고 잠깐 가만히 있어 주세요')
                    asked, t_end = True, time.time() + TOUCH_TIMEOUT
                hs = node.hands()
                for sd in ('l', 'r'):
                    if hs[sd]:
                        still[sd].add(time.time(), hs[sd]['u'], hs[sd]['v_raw'])
                    else:
                        still[sd].clear()
                sd = touched_side({k: f.stable() for k, f in still.items()}, v0)
                if sd:
                    got, side = still[sd].stable(), sd
                    if hs[sd] and hs[sd]['sh_w']:
                        shs.append(hs[sd]['sh_w'])
                    for _ in range(5):                  # 손을 댄 그 순간 사람까지 거리 (라이다)
                        dv = node.dist()
                        if dv is not None:
                            dists.append(dv)
                        time.sleep(0.1)
                time.sleep(0.03)
            if got is None:
                print('  손이 안 잡혀서 이 단계는 건너뜀')
                log('point', f, None)
                pts.append((f, None))
                continue
            us.append(got[0])
            last_v = got[1]
            pts.append((f, got[1]))
            log('point', f, got, side)
            print(f'  손 y = {got[1]:.0f} ({"왼" if side == "l" else "오른"}손, 화면 기준)')
            node.say('좋아요')

        node.say('측정 끝. 손을 떼 주세요')
        try:
            d2, calib = build_result(d, limits, pts, w, h, statistics.median(us) if us else w / 2,
                                     round(statistics.median(shs)) if shs else None,
                                     statistics.median(dists) if len(dists) >= 3 else None)
        except ValueError as e:
            raise SystemExit(f'저장 안 함: {e}')
        for path, data in ((SEQ_FILE, d2), (ho.CALIB_FILE, calib)):
            if os.path.exists(path):
                os.replace(path, path + '.bak-sweep')
            with open(path, 'w') as f:
                json.dump(data, f, indent=1)
        log('saved', calib)
        print('\n저장: ' + '  '.join(f'{p["f"]:.0%}→y{p["v"]:.0f}' for p in calib['points'])
              + (f'  (버린 점: {calib["dropped"]})' if calib['dropped'] else ''))
        print(f'건넴 거리 D = {calib["dist"]:.2f} m (이리 와는 여기서 멈추고, 가져와줘는 이 거리로 맞춤)'
              if 'dist' in calib else '건넴 거리 D 못 잼 (라이다/사람 확인) → 이리 와·가져와줘 거리 맞추기 안 함')
        time.sleep(2.0)                                 # 손 뗄 시간
    except KeyboardInterrupt:
        print('\n멈춤')
    except SystemExit as e:
        if str(e):
            print(e)
    finally:
        try:
            if moved and d:                            # 어디서 끝나든: 건넴 자세 → 찍어 둔 길로 home
                print('home 으로 돌아갑니다')
                wait_state(('holding',), 10)
                call('run', seq='', qs=[{'q': {m: d['give'][0]['q'][m] for m in ARM}, 'slow': True}],
                     after='holding', setup=True)
                wait_state(('holding',))
                call('run', seq='release', after='idle')
                wait_state(('idle',))
        except Exception as e:
            print('home 으로 못 감:', e, '→ "핑키야, 제자리로 가"')
        try:
            node.rec.publish(String(data='stop'))
        except Exception:
            pass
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
