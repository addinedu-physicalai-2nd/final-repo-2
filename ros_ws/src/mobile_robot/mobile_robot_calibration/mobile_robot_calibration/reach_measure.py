"""건넴 거리(D) 측정: 몸이 카메라에 다 보이면서, 팔만 뻗어 그리퍼에 닿는 거리를 찾는다.

  ros2 run mobile_robot_calibration reach_measure                 # robot hand_give:=true 가 켜져 있고, 팔은 home, 공구는 빼 둠
  ros2 run mobile_robot_calibration reach_measure 0.7 0.9 1.1     # 잴 거리 바꾸기 [m]

거리를 미리 잴 필요 없음: 그리퍼에 손이 겨우 닿는 곳에서 시작해 한 번에 반 걸음씩 뒤로 물러나며 잰다.
(미터 값은 정한 자리 하나만 나중에 재면 됨. 어깨 폭 px 가 거리 대신 기록됨)
순서 (자리마다)
  1) Enter → 5초 안에 그 자리에 섬 (스피커가 안내)
  2) "지금"이라고 하면 받을 손을 그리퍼 쪽으로 뻗고 3초 가만히 (반대 손은 내림)
  3) 돌아와서 "그리퍼에 손이 닿았나요?" y/n
팔은 처음에 건넴 자세로 한 번 가고, 끝나면 찍어 둔 길로 home. 측정 중엔 팔이 움직이지 않는다.
결과: ~/handover_logs/dmeasure-<시각>/result.csv + 화면 표 (녹화 노드가 켜져 있으면 영상도)
"""
import csv
import json
import math
import os
import statistics
import sys
import threading
import time

from mobile_robot_common import handover as ho

KP = ('ls', 'rs', 'le', 're', 'lw', 'rw')
MEASURE_SEC = 3.0
COUNTDOWN = 5


def summarize(frames, w=640, h=480, min_conf=ho.MIN_CONF):
    """frames = [사람 dict(가장 큰 사람) 또는 None] → 이 거리에서 얼마나 잘 보였나 (테스트 가능)."""
    seen = [p for p in frames if p]
    n = len(frames)
    out = {'frames': n, 'person': round(len(seen) / n, 2) if n else 0.0}
    for k in KP:
        out[k] = round(sum(1 for p in seen if p[k][2] >= min_conf) / n, 2) if n else 0.0
    side_frac = {sd: min(out[sd + 's'], out[sd + 'e'], out[sd + 'w']) for sd in ('l', 'r')}
    side = max(side_frac, key=side_frac.get)
    out['side'] = side
    out['arm_visible'] = side_frac[side]           # 내민 팔(어깨·팔꿈치·손목 셋 다) 보인 비율
    vs = [p[side + 'w'][1] for p in seen if p[side + 'w'][2] >= min_conf]
    out['wrist_v'] = round(statistics.median(vs)) if vs else None
    out['wrist_jitter'] = round(statistics.pstdev(vs), 1) if len(vs) > 2 else None
    shs = [abs(p['ls'][0] - p['rs'][0]) for p in seen if min(p['ls'][2], p['rs'][2]) >= min_conf]
    out['sh_w'] = round(statistics.median(shs)) if shs else None
    rs = [ho.reach_score(p, side) for p in seen]
    rs = [r for r in rs if r is not None]
    out['reach'] = round(statistics.median(rs), 2) if rs else None
    out['cut_top'] = round(sum(1 for p in seen if p['box'][1] <= 3) / len(seen), 2) if seen else None
    out['cut_bottom'] = round(sum(1 for p in seen if p['box'][3] >= h - 3) / len(seen), 2) if seen else None
    return out


def hfov_from(sh_w_px, dist_m, shoulder_m, w=640):
    """어깨 폭(px)·거리·실제 어깨 폭으로 화각 추정 [deg]. 거리는 카메라→어깨 (대략)."""
    f = sh_w_px * dist_m / shoulder_m
    return math.degrees(2 * math.atan((w / 2) / f))


def good(r):
    return r['arm_visible'] >= 0.8 and (r['wrist_jitter'] or 99) < 15


def main():
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String

    dists = [float(a) for a in sys.argv[1:]] or list(range(1, 9))     # 거리 [m] 또는 자리 번호
    named = bool(sys.argv[1:])
    stamp = time.strftime('%Y%m%d-%H%M%S')
    out_dir = os.path.expanduser(f'~/handover_logs/dmeasure-{stamp}')
    os.makedirs(out_dir, exist_ok=True)

    class N(Node):
        def __init__(self):
            super().__init__('reach_measure')
            self.msg, self.t = None, 0.0
            self.create_subscription(String, '/person/wrists', self.on_w, 10)
            self.rec = self.create_publisher(String, '/handover/record', 10)
            self.say_pub = self.create_publisher(String, '/robot/say', 10)

        def on_w(self, m):
            try:
                self.msg, self.t = json.loads(m.data), time.time()
            except ValueError:
                pass

        def say(self, text):
            print('  🔊', text)
            if not rclpy.ok():
                return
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
            return send(cmd, **kw)
        except Exception as e:
            return {'ok': False, 'msg': f'팔 서버 연결 안 됨: {e}'}

    def wait_state(goal, timeout=25.0):
        t_end = time.time() + timeout
        while time.time() < t_end:
            if call('status').get('state') in goal:
                return True
            time.sleep(0.1)
        return False

    results, moved = [], False
    try:
        if call('status').get('state') != 'idle':
            raise SystemExit('팔이 home(idle)이 아닙니다. "핑키야, 제자리로 가" 뒤 다시')
        t_end = time.time() + 10
        while not node.msg and time.time() < t_end:
            time.sleep(0.3)
        if not node.msg:
            raise SystemExit('/person/wrists 가 안 옵니다. robot hand_give:=true 로 켰는지 확인하세요')
        w, h = node.msg.get('w', 640), node.msg.get('h', 480)
        input('공구를 빼고 팔 주변을 비워 주세요. Enter 를 누르면 팔이 건넴 자세로 갑니다 ')
        moved = True                                 # 받아들여지기 전부터: 늦게 받아들여져도 끝날 때 되돌림
        r = call('run', seq='release', reverse=True, after='holding')
        if not r.get('ok'):
            raise SystemExit(f'팔이 못 감: {r.get("msg")}')
        if not wait_state(('holding',)):
            raise SystemExit('팔이 건넴 자세에 도착하지 않았습니다')
        node.rec.publish(String(data=f'start dmeasure-{stamp}'))

        for D in dists:
            where = (f'{D:.1f} m 표시' if named else
                     ('그리퍼에 손이 겨우 닿는 곳' if D == 1 else f'{D}번 자리 (앞 자리에서 반 걸음 뒤)'))
            a = input(f'\n[{where}] Enter = 측정 시작 (5초 뒤), q = 끝내기: ').strip().lower()
            if a == 'q':
                break
            if a == 's':
                continue
            node.say(f'{D:.1f} 미터 자리로 가 주세요' if named else f'{D}번 자리로 가 주세요')
            time.sleep(COUNTDOWN)
            node.say('지금 손을 그리퍼 쪽으로 뻗고 가만히')
            frames, last_t = [], 0.0
            t_end = time.time() + MEASURE_SEC + 1.0       # 말하는 1초 뒤부터
            time.sleep(1.0)
            while time.time() < t_end:
                if node.t != last_t:
                    last_t = node.t
                    frames.append(ho.biggest(node.msg))
                time.sleep(0.01)
            node.say('끝')
            res = summarize(frames, w, h)
            touch = input('  그리퍼에 손이 닿았나요? (y/n): ').strip().lower()
            res.update({'D': D, 'touch': touch in ('y', 'ㅛ')})
            results.append(res)
            print(f'  → 내민 팔 보임 {res["arm_visible"]:.0%}, 손목 y {res["wrist_v"]}, 흔들림 {res["wrist_jitter"]}px, '
                  f'어깨폭 {res["sh_w"]}px, 내민 정도 {res["reach"]}, 닿음 {"예" if res["touch"] else "아니오"}')
            with open(os.path.join(out_dir, f'frames-{D}.json'), 'w') as f:
                json.dump(frames, f)

        if results:
            keys = ['D', 'touch', 'frames', 'person', 'arm_visible', 'side', 'wrist_v', 'wrist_jitter', 'sh_w',
                    'reach', 'cut_top', 'cut_bottom'] + list(KP)
            with open(os.path.join(out_dir, 'result.csv'), 'w', newline='') as f:
                cw = csv.DictWriter(f, fieldnames=keys)
                cw.writeheader()
                cw.writerows(results)
            print('\n자리  닿음  팔보임  손목y  흔들림  어깨폭(클수록 가까움)  판단')
            for r in results:
                ok = good(r) and r['touch']
                print(f'{r["D"]:>4}  {"예" if r["touch"] else "아니오":<3} {r["arm_visible"]:>5.0%}  '
                      f'{str(r["wrist_v"]):>5}  {str(r["wrist_jitter"]):>5}  {str(r["sh_w"]):>5}  {"◎ 후보" if ok else ""}')
            sw = input('\n(선택) 어깨 폭 실제 길이 cm (화각 계산용, 모르면 Enter): ').strip() if named else ''
            if sw:
                est = [hfov_from(r['sh_w'], r['D'], float(sw) / 100, w) for r in results if r['sh_w']]
                if est:
                    print(f'화각 추정: {statistics.median(est):.0f}° (거리별 {", ".join(f"{e:.0f}" for e in est)})')
                    with open(os.path.join(out_dir, 'hfov.txt'), 'w') as f:
                        f.write(f'{statistics.median(est):.1f}\n')
    except KeyboardInterrupt:
        print('\n멈춤')
    except SystemExit as e:
        if str(e):
            print(e)
    finally:
        try:
            node.rec.publish(String(data='stop'))
        except Exception:
            pass
        if moved:
            print('home 으로 돌아갑니다')
            wait_state(('holding',), 10)
            call('run', seq='release', after='idle')
            wait_state(('idle',))
        print(f'기록: {out_dir}')
        time.sleep(0.3)
        ex.shutdown(timeout_sec=1.0)
        spin_t.join(timeout=2.0)          # 도는 스레드를 먼저 끝냄 ('terminate called without an active exception' 방지)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
