"""당김 측정: 사람이 공구를 잡고 당길 때 팔 관절이 얼마나 밀리고(위치), 모터 전류(힘)가 얼마나 바뀌는지 높이별로 잰다.

  ros2 run mobile_robot_calibration pull_probe          # robot hand_give:=true, 팔은 home, 드라이버는 칸에

순서 (스피커 안내대로, 키보드는 처음 Enter 한 번)
  팔이 드라이버를 집어 건넴 높이(위·가운데·아래)로 차례로 감. 높이마다
    "손 대지 말고 기다려 주세요" 4초 (기준, 아무도 안 건드림)
    → "편하게 두세 번 잡고 당겼다 놓아 주세요" 15초 동안 계속 기록 (시간에 쫓기지 않게: 당긴 순간은 데이터에서 찾음)
  공구를 빼 가지는 말고, 가져가려는 정도로만 당기기. 빠지면 그냥 들고 있으면 됨.
  Ctrl+C 로 멈춰도 공구는 칸에 넣고 home (팔 명령은 ROS 와 상관없이 보냄).
  끝나면 드라이버를 칸에 넣고 home.
결과: ~/handover_logs/pull-<시각>/samples.csv (20Hz) + 화면 표: 높이별 '당길 때 변화 ÷ 가만있을 때 흔들림'
"""
import csv
import json
import os
import statistics
import threading
import time

ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
PHASES = [('rest', '손 대지 말고 기다려 주세요', 4.0), ('pull', '이제 편하게 두세 번 잡고 당겼다 놓아 주세요', 15.0)]


def summarize(rows):
    """rows = [{'phase', 'q': {m}, 'cur': {m}}] (한 높이) → 관절마다 위치·전류 '당김 변화 / 가만 흔들림' (테스트 가능)."""
    rest = [r for r in rows if r['phase'] == 'rest']
    pull = [r for r in rows if r['phase'] == 'pull']
    if len(rest) < 5 or len(pull) < 5:
        return None
    out = {}
    for key in ('q', 'cur'):
        joints = [m for m in (ARM + ['gripper']) if all(m in (r.get(key) or {}) for r in rest + pull)]
        for m in joints:
            base = statistics.median(r[key][m] for r in rest)
            noise = max(abs(r[key][m] - base) for r in rest)
            peak = max(abs(r[key][m] - base) for r in pull)
            out[f'{key}:{m}'] = {'noise': round(noise, 2), 'peak': round(peak, 2),
                                 'ratio': round(peak / noise, 1) if noise > 0 else float('inf')}
    return out


def main():
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String

    stamp = time.strftime('%Y%m%d-%H%M%S')
    out_dir = os.path.expanduser(f'~/handover_logs/pull-{stamp}')
    os.makedirs(out_dir, exist_ok=True)

    class N(Node):
        def __init__(self):
            super().__init__('pull_probe')
            self.say_pub = self.create_publisher(String, '/robot/say', 10)
            self.rec = self.create_publisher(String, '/handover/record', 10)

        def say(self, text):
            print('  🔊', text)
            try:
                self.say_pub.publish(String(data=text))
            except Exception:                        # Ctrl+C 뒤엔 ROS 가 먼저 꺼짐 → 말은 못 해도 정리는 계속
                pass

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

    def wait_state(goal, timeout=30.0):
        t_end = time.time() + timeout
        while time.time() < t_end:
            if call('status').get('state') in goal:
                return True
            time.sleep(0.1)
        return False

    def run(after, **kw):
        r = call('run', after=after, **kw)
        if not r.get('ok'):
            raise SystemExit(f'팔 거절: {r.get("msg")}')
        if not wait_state((after,)):
            raise SystemExit(f'팔이 {after} 상태가 되지 않음')

    picked, rows_all = False, []
    try:
        with open((os.environ.get('TRAY_SEQ') or os.path.expanduser('~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm/config/tray_seq.json'))) as f:
            d = json.load(f)
        grid = [w['q'] for w in d.get('give_grid', [])]
        if not grid or not d.get('pick_driver') or not d.get('give'):
            raise SystemExit('give_grid(give_sweep), pick_driver, give 경로가 필요합니다')
        if call('status').get('state') != 'idle':
            raise SystemExit('팔이 home(idle)이 아닙니다. "핑키야, 제자리로 가" 뒤 다시')
        if not call('sense').get('cur'):
            print('주의: 모터 전류를 못 읽습니다 (팔 서버를 새로 빌드하고 robot 을 다시 켰는지). 위치만 잽니다.')
        heights = [('위', grid[0])] + ([('가운데', grid[len(grid) // 2])] if len(grid) > 2 else []) + [('아래', grid[-1])]
        input('드라이버가 칸에 있고 팔 주변이 비었으면 Enter. 그다음 로봇 정면, 손이 닿는 자리로 ')
        node.rec.publish(String(data=f'start pull-{stamp}'))
        picked = True
        run('holding', seq='pick_driver')
        sense = call('sense')
        if sense.get('grip_pos', 0) < 48.2:
            raise SystemExit(f'드라이버를 못 집은 것 같습니다 (그리퍼 {sense.get("grip_pos")})')
        run('holding', seq='give')

        for name, q in heights:
            run('holding', seq='', qs=[{'q': {m: q[m] for m in ARM}, 'slow': True}])
            time.sleep(1.0)                                # 선 뒤 흔들림 가라앉기
            node.say(f'{name} 높이')
            rows = []
            for phase, text, sec in PHASES:
                node.say(text)
                time.sleep(1.5)                            # 말이 나오는 시간 (음성이 1~2초 늦음)
                t_end = time.time() + sec
                while time.time() < t_end:
                    s = call('sense')
                    if s.get('q'):
                        rows.append({'t': time.time(), 'height': name, 'phase': phase, 'q': s['q'],
                                     'cur': s.get('cur'), 'grip': s.get('grip_pos')})
                    time.sleep(0.05)
            rows_all += rows
            res = summarize(rows)
            print(f'\n[{name}] 당길 때 변화 ÷ 가만있을 때 흔들림 (클수록 잘 구별됨)')
            if res:
                for k, v in sorted(res.items(), key=lambda kv: -min(kv[1]['ratio'], 1e9)):
                    print(f'  {k:<22} 흔들림 {v["noise"]:>7}  당김 {v["peak"]:>8}  → {v["ratio"]}배')
                with open(os.path.join(out_dir, f'summary-{name}.json'), 'w') as f:
                    json.dump(res, f, ensure_ascii=False, indent=1)
    except KeyboardInterrupt:
        print('\n멈춤')
    except SystemExit as e:
        if str(e):
            print(e)
    finally:
        if rows_all:
            with open(os.path.join(out_dir, 'samples.csv'), 'w', newline='') as f:
                cw = csv.writer(f)
                cw.writerow(['t', 'height', 'phase', 'grip'] + [f'q_{m}' for m in ARM]
                            + [f'cur_{m}' for m in ARM + ['gripper']])
                for r in rows_all:
                    cur = r['cur'] or {}
                    cw.writerow([f'{r["t"]:.3f}', r['height'], r['phase'], r['grip']]
                                + [r['q'][m] for m in ARM] + [cur.get(m, '') for m in ARM + ['gripper']])
        try:
            if picked:                                     # 어디서 끝나든: 건넴 자세 → 칸에 넣기 → home
                node.say('드라이버를 제자리에 넣을게요')
                wait_state(('holding', 'idle', 'error', 'offline'), 30)   # 움직이던 중이면 끝날 때까지
                st = call('status').get('state')
                if st == 'holding':
                    run('holding', seq='give', reverse=True)
                    run('idle', seq='pick_driver', reverse=True)
                else:
                    print(f'팔 상태 {st}: "핑키야, 됐어" 또는 "제자리로 가" 로 정리해 주세요')
        except SystemExit as e:
            print(e, '→ "핑키야, 제자리로 가"')
        try:
            node.rec.publish(String(data='stop'))
        except Exception:
            pass
        print(f'기록: {out_dir}')
        time.sleep(0.3)
        try:
            ex.shutdown(timeout_sec=1.0)
            spin_t.join(timeout=2.0)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
