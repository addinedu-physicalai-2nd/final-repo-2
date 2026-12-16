#!/usr/bin/env python3
"""도킹 마커 자세가 얼마나 흔들리는지 잰다 (2026-12-14 D99): 로봇을 가만히 둔 채 N초 동안 PoseStamped 를 모아
받은 장수·초당 장수·평균·흔들림(표준편차, mm·도)을 한 줄씩. 도킹 서버가 받는 것과 같은 /detected_dock_pose.

  python3 scripts/dock_pose_stats.py                     # 10초, /detected_dock_pose
  python3 scripts/dock_pose_stats.py --sec 20 --topic /detected_dock_pose
  python3 scripts/dock_pose_stats.py --save assembly_final   # 평균을 ~/dock_snaps/dock_pose_assembly_final.json 에 (가르치기 기록)
기준(검토 1건): 가만히 있을 때 ±2 mm·±0.3° 안이면 좋음.
"""
import argparse
import math
import statistics
import time


def quat_to_rpy(x, y, z, w):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def summarize(samples, sec):
    """samples = [(x,y,z,roll,pitch,yaw)] (m, rad) → 출력 줄들 (테스트 가능)."""
    n = len(samples)
    lines = [f'받은 장수 {n} ({n / sec:.1f}/s, {sec:.0f}초)']
    if n < 2:
        return lines + ['⚠️ 너무 적음: 마커가 보이는지·track_marker 가 켜졌는지 확인']
    names = [('x', 1000, 'mm'), ('y', 1000, 'mm'), ('z', 1000, 'mm'),
             ('roll', 180 / math.pi, '°'), ('pitch', 180 / math.pi, '°'), ('yaw', 180 / math.pi, '°')]
    for i, (nm, k, u) in enumerate(names):
        col = [s[i] for s in samples]
        if nm in ('roll', 'pitch', 'yaw'):              # ±180° 근처에서 튀지 않게 첫 값 기준으로 펼침
            col = [c - 2 * math.pi * round((c - col[0]) / (2 * math.pi)) for c in col]
        lines.append(f'{nm:5s} 평균 {statistics.mean(col) * k:9.1f} {u}   흔들림(표준편차) {statistics.stdev(col) * k:6.2f} {u}'
                     f'   최대-최소 {(max(col) - min(col)) * k:6.2f} {u}')
    return lines


def record(samples, sec, topic, frame):
    """저장할 내용: 평균 자세(m, rad)·흔들림·장수 (테스트 가능). 각도는 첫 값 기준으로 펼친 평균."""
    out = {'t': time.strftime('%Y-%m-%d %H:%M:%S'), 'topic': topic, 'frame': frame, 'n': len(samples), 'sec': sec}
    if len(samples) < 2:
        return out
    keys = ['x', 'y', 'z', 'roll', 'pitch', 'yaw']
    for i, k in enumerate(keys):
        col = [s[i] for s in samples]
        if k in ('roll', 'pitch', 'yaw'):
            col = [c - 2 * math.pi * round((c - col[0]) / (2 * math.pi)) for c in col]
        out[k] = statistics.mean(col)
        out[k + '_std'] = statistics.stdev(col)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/detected_dock_pose')
    ap.add_argument('--sec', type=float, default=10.0)
    ap.add_argument('--save', default='', help='이름을 주면 평균을 ~/dock_snaps/dock_pose_<이름>.json 에 저장')
    a = ap.parse_args()
    import rclpy
    from geometry_msgs.msg import PoseStamped
    rclpy.init()
    n = rclpy.create_node('dock_pose_stats')
    samples = []
    frame = ['']

    def on(m):
        frame[0] = m.header.frame_id
        p, q = m.pose.position, m.pose.orientation
        samples.append((p.x, p.y, p.z, *quat_to_rpy(q.x, q.y, q.z, q.w)))
    n.create_subscription(PoseStamped, a.topic, on, 10)
    print(f'{time.strftime("%H:%M:%S")} 📏 {a.topic} {a.sec:.0f}초 모으는 중 (로봇·마커 움직이지 않기)', flush=True)
    t_end = time.time() + a.sec
    while time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
    for line in summarize(samples, a.sec):
        print('  ' + line)
    if a.save:
        import json
        import os
        d = os.path.expanduser('~/dock_snaps')
        os.makedirs(d, exist_ok=True)
        path = os.path.join(d, f'dock_pose_{a.save}.json')
        rec = record(samples, a.sec, a.topic, frame[0])
        if rec['n'] < 2:
            print('  ⚠️ 저장 안 함 (너무 적음)')
        else:
            if os.path.exists(path):
                os.replace(path, path + '.bak')
            with open(path, 'w') as f:
                json.dump(rec, f, indent=1)
            print(f'  💾 {path}')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
