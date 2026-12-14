"""건네기 녹화: 손·팔이 왜 튀는지 나중에 숫자로 보려고, 영상과 프레임별 수치를 저장한다.

받기  /handover/record  std_msgs/String   "start <이름>" / "stop"   (give_setup, 가져와줘 임무가 보냄)
      /camera/image/compressed (기본, 손 카메라 인식 노드가 보냄) 또는 /camera/image_raw
      /person/wrists    std_msgs/String JSON  (사람마다 어깨·팔꿈치·손목 좌표·신뢰도)
      /handover/debug   std_msgs/String JSON  (임무: 고른 손, 원래 y → 튐 버리기 → 필터 → 보낸 y, 팔 목표·실제)
      /arm/state        std_msgs/String
저장  ~/handover_logs/<날짜시각>-<이름>/
      video.mp4   카메라 영상 + 그림: 사람 박스, 어깨(파랑)·팔꿈치(하늘)·왼손목(초록)·오른손목(노랑), 고른 손목(빨강 원),
                  필터 거친 y(빨강 가로선), 아래쪽에 숫자
      frames.csv  영상 한 장마다 한 줄: 받은 시각·카메라 시각·인식 시각, 가장 큰 사람의 키포인트 + 마지막 debug 값 + 팔 상태
      wrists.csv  손목 메시지 하나마다 한 줄 (인식이 몇 Hz 로, 끊김 없이 오는지)
최대 MAX_SEC 초. 너무 길면 스스로 멈춤.
"""
import csv
import json
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

LOG_ROOT = os.path.expanduser('~/handover_logs')
MAX_SEC = 180.0
KP = ('ls', 'rs', 'le', 're', 'lw', 'rw', 'lh', 'rh')
DBG = ('side', 'raw_v', 'r', 'band_v', 'gated', 'filt', 'sent', 'tgt', 'arm', 'err', 'jump', 'lost')
HEADER = (['t', 'img_stamp', 'wr_t', 'wrists_age', 'n_people', 'box_area']
          + [f'{k}_{c}' for k in KP for c in ('u', 'v', 'c')]
          + [f'dbg_{k}' for k in DBG] + ['dbg_age', 'arm_state'])


def image_to_bgr(msg):
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding in ('rgb8', 'bgr8'):
        img = buf.reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img.copy()
    if msg.encoding in ('yuv422_yuy2', 'yuyv'):
        img = buf.reshape(msg.height, msg.step // 2, 2)[:, :msg.width]
        return cv2.cvtColor(img, cv2.COLOR_YUV2BGR_YUY2)
    raise ValueError(msg.encoding)


def biggest(wrists):
    people = (wrists or {}).get('people') or []
    if not people:
        return None
    return max(people, key=lambda p: (p['box'][2] - p['box'][0]) * (p['box'][3] - p['box'][1]))


def csv_row(t, wrists, w_t, dbg, d_t, arm_state, stamp=None):
    """한 줄 (테스트 가능). 값이 없으면 빈칸.
    t: 이 프로그램이 받은 시각, img_stamp: 카메라가 찍은 시각, wr_t: 인식 노드가 이 손목을 계산한 시각.
    셋을 비교하면 끊김이 카메라 탓인지, 인식이 느린 탓인지, 컴퓨터가 바빠서인지 갈린다."""
    p = biggest(wrists)
    row = [f'{t:.3f}', f'{stamp:.3f}' if stamp else '', f"{wrists['t']:.3f}" if wrists and wrists.get('t') else '',
           f'{t - w_t:.3f}' if wrists else '', len((wrists or {}).get('people') or [])]
    row.append(round((p['box'][2] - p['box'][0]) * (p['box'][3] - p['box'][1])) if p else '')
    for k in KP:
        row += ([round(p[k][0], 1), round(p[k][1], 1), p[k][2]] if p and k in p else ['', '', ''])
    row += [('' if dbg.get(k) is None else dbg.get(k)) for k in DBG] if dbg else [''] * len(DBG)
    row += [f'{t - d_t:.3f}' if dbg else '', arm_state or '']
    return row


def draw(img, wrists, dbg, arm_state):
    """영상 위에 그림 (테스트 가능)."""
    out = img.copy()
    colors = {'ls': (255, 120, 0), 'rs': (255, 120, 0), 'le': (255, 255, 0), 're': (255, 255, 0),
              'lw': (0, 220, 0), 'rw': (0, 220, 255)}
    big = biggest(wrists)
    for p in (wrists or {}).get('people') or []:
        x0, y0, x1, y1 = (int(v) for v in p['box'])
        cv2.rectangle(out, (x0, y0), (x1, y1), (0, 0, 255) if p is big else (128, 128, 128), 1)
        for k, col in colors.items():
            if k in p and p[k][2] >= 0.3:
                cv2.circle(out, (int(p[k][0]), int(p[k][1])), 4, col, -1)
                cv2.putText(out, f'{k}{p[k][2]:.1f}', (int(p[k][0]) + 5, int(p[k][1]) - 5),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.35, col, 1)
    if dbg:
        side = dbg.get('side')
        if big and side and big.get(side + 'w'):
            u, v = big[side + 'w'][:2]
            cv2.circle(out, (int(u), int(v)), 10, (0, 0, 255), 2)
        if dbg.get('filt') is not None:
            y = int(dbg['filt'])
            cv2.line(out, (0, y), (out.shape[1], y), (0, 0, 255), 1)
    h = out.shape[0]
    txt = ' '.join(f'{k}={dbg.get(k)}' for k in DBG if dbg and dbg.get(k) is not None) if dbg else 'no debug'
    cv2.rectangle(out, (0, h - 34), (out.shape[1], h), (0, 0, 0), -1)
    cv2.putText(out, txt[:110], (4, h - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1)
    cv2.putText(out, f'arm={arm_state}', (4, h - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1)
    return out


class Recorder(Node):
    def __init__(self):
        super().__init__('handover_recorder')
        self.wrists, self.w_t, self.dbg, self.d_t, self.arm_state = None, 0.0, None, 0.0, ''
        self.dir = self.vw = self.csv_f = self.csv_w = self.wr_f = None
        self.t0 = self.t_last = 0.0
        self.n = 0
        self.pub_event = self.create_publisher(String, '/robot/event', 10)
        self.create_subscription(String, '/handover/record', self.on_rec, 10)
        self.create_subscription(String, '/person/wrists', self.on_wrists, 10)
        self.create_subscription(String, '/handover/debug', self.on_dbg, 10)
        self.create_subscription(String, '/arm/state', self.on_arm, 10)
        # 기본: 인식 노드가 보내는 압축 영상(이미 돌린 영상, 15장/s). compressed=false 면 예전 원본 영상
        if self.declare_parameter('compressed', True).value:
            self.create_subscription(CompressedImage, '/camera/image/compressed', self.on_image, qos_profile_sensor_data)
        else:
            self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.rotate180 = self.declare_parameter('rotate180', False).value   # 인식 노드와 같은 방향으로 (그림 좌표가 맞게)
        self.get_logger().info(f'handover_recorder 대기 중 → {LOG_ROOT}')

    def on_wrists(self, m):
        try:
            self.wrists, self.w_t = json.loads(m.data), time.time()
        except ValueError:
            return
        if self.wr_f:                                   # 손목 메시지는 영상과 따로 전부 기록 (인식 속도·끊김)
            p = biggest(self.wrists)
            vals = [p[k][i] if p else '' for k in ('lw', 'rw') for i in (1, 2)]
            self.wr_f.write(','.join(str(x) for x in [f'{self.w_t:.3f}', self.wrists.get('t', ''), self.wrists.get('stamp', ''),
                                                       len(self.wrists.get('people') or [])] + vals) + '\n')

    def on_dbg(self, m):
        try:
            self.dbg, self.d_t = json.loads(m.data), time.time()
        except ValueError:
            pass

    def on_arm(self, m):
        self.arm_state = m.data

    def on_rec(self, m):
        cmd = m.data.strip()
        if cmd.startswith('start'):
            self.stop()
            name = cmd[5:].strip() or 'rec'
            self.dir = os.path.join(LOG_ROOT, f'{time.strftime("%Y%m%d-%H%M%S")}-{name}')
            os.makedirs(self.dir, exist_ok=True)
            self.csv_f = open(os.path.join(self.dir, 'frames.csv'), 'w', newline='')
            self.csv_w = csv.writer(self.csv_f)
            self.csv_w.writerow(HEADER)
            self.wr_f = open(os.path.join(self.dir, 'wrists.csv'), 'w')
            self.wr_f.write('recv,t,stamp,n_people,lw_v,lw_c,rw_v,rw_c\n')
            self.t0, self.n, self.dbg = time.time(), 0, None
            self.get_logger().info(f'녹화 시작 → {self.dir}')
        elif cmd == 'stop':
            self.stop()

    def stop(self):
        if self.dir is None:
            return
        if self.vw is not None:
            self.vw.release()
        if self.csv_f:
            self.csv_f.close()
        if self.wr_f:
            self.wr_f.close()
        self.get_logger().info(f'녹화 끝 ({self.n}장) → {self.dir}')
        try:
            self.pub_event.publish(String(data=json.dumps({'icon': '🎥', 'text': f'기록: {os.path.basename(self.dir)}',
                                                           'src': 'recorder'}, ensure_ascii=False)))
        except Exception:
            pass
        self.dir = self.vw = self.csv_f = self.csv_w = self.wr_f = None

    def on_image(self, m):
        if self.dir is None:
            return
        if time.time() - self.t0 > MAX_SEC:
            self.get_logger().warn('녹화가 너무 길어서 멈춤')
            self.stop()
            return
        try:
            img = (cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR) if isinstance(m, CompressedImage)
                   else image_to_bgr(m))
        except ValueError:
            return
        if img is None:
            return
        if self.rotate180 and not isinstance(m, CompressedImage):   # 압축 영상은 인식 노드가 이미 돌림
            img = cv2.rotate(img, cv2.ROTATE_180)
        t = time.time()
        dbg = self.dbg if self.dbg and t - self.d_t < 1.0 else None
        if self.vw is None:
            self.vw = cv2.VideoWriter(os.path.join(self.dir, 'video.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), 30,
                                      (img.shape[1], img.shape[0]))
        wr = self.wrists if self.wrists and t - self.w_t < 0.5 else None
        frame = draw(img, wr, dbg, self.arm_state)
        # 영상은 30fps 실제 시간으로: 프레임이 늦게 오면 같은 장면을 그만큼 반복 (빨리 감기처럼 보이지 않게)
        n = 1 if self.n == 0 else max(1, min(90, round((t - self.t_last) * 30)))
        for _ in range(n):
            self.vw.write(frame)
        self.t_last = t
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.csv_w.writerow(csv_row(t, wr, self.w_t, dbg, self.d_t, self.arm_state, stamp))
        self.n += 1


def main():
    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
