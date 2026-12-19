"""임무 노드: 여러 단계 작업(지금은 "가져와줘")을 순서대로 지휘한다. 상태 머신은 fetch_mission.py.

구독  /mission/request (std_msgs/String, JSON)   ← command_node
        {"cmd": "fetch", "tool": "driver"}   가져와줘 시작
        {"cmd": "confirm"}                   "됐어" (공구를 잡았음 / 멈춘 뒤 정리)
        {"cmd": "cancel"}                    "멈춰"
      /odom (nav_msgs/Odometry)              손 쪽으로 몸 돌릴 때 (제자리 회전)
발행  /mission/state   (std_msgs/String, 마지막 값 유지)  IDLE / CHECK / PICK / ... / STOPPED
      /robot/say       (std_msgs/String)     → tts_node
      /cmd_vel_mission (geometry_msgs/Twist) → twist_mux (손 쪽으로 몸 돌릴 때)
      /mission/event   (std_msgs/String, JSON) {"task": id, "event": started|done|failed|stopped, "message": …}
                       요청에 task_id 가 있을 때만 (12-14: 팀 통역 노드 mobile_robot_link 가 TaskEvent 로 바꿈.
                       조립 셀 /mission/event 와 같은 모양). 음성 요청(task_id 없음)은 예전 그대로

팔은 arm_server 에 소켓으로 "run" 명령을 보낸다 (mobile_robot_arm.arm_client). 경로는 mobile_robot_arm/config/tray_seq.json.
파라미터
  take_timeout (30.0)  내민 뒤 "됐어"를 기다리는 시간 [s]. 지나면 공구를 칸에 도로 넣음
  grasp_min (48.2)     집은 뒤 그리퍼 위치가 이보다 작으면 빈손 → 한 번 다시 집기
                       (측정: 빈손 47.5 / 꽉 쥐기로 드라이버 48.8~50.5. 49 는 쥐었는데 빈손으로 봄)
  use_pull (true)      내민 뒤 사람이 당기면 "됐어" 없이 놓기
  pull_delta (0.6)     내민 직후 자세에서 관절이 이만큼 움직이면 당김 (2026-12-01 pull_probe: 당김 2.5~6.7, 가만히 0.05 이하)
  cur_delta (25)       그리고 관절 모터 전류가 이만큼 바뀌어야 (당김 50~130, 가만히 5 이하). 센서 값이 한 번 튀거나 스친 걸로는 안 놓게.
                       전류를 못 읽으면 위치만 봄
                       예전엔 '목표와의 차이'가 커지는 걸 봤는데, 당기면 처짐이 펴져 오히려 작아져서 못 잡았음
  grip_delta (1.0)     또는 그리퍼가 이만큼 벌어지면 당김 (꽉 쥔 공구를 빼면 집게가 밀려 벌어짐)
  pull_hold (0.25)     그 상태가 이 시간 넘게 이어져야 당김으로 봄 [s]
  hand_give (false)    손 건네기 (/person/wrists + ~/give_grid.json + give_grid 경로 필요). 안 되면 고정 give
  hand_hfov (70.0)     카메라 가로 화각 [°]
  hand_deadband (4.0)  손이 이 각도 안이면 몸을 안 돌림 [°]
  hand_max_turn (20.0) 손 쪽으로 최대 이만큼만 돎 [°]
  hand_turn_sign (1.0) 도는 방향이 반대로 나오면 -1
  hand_look_sec (6.0)  "손을 내밀어 주세요" 뒤 내민 손을 보는 시간 [s]. 못 보면 기본 높이로 내밂 (한 번만 봄)
  hand_react_sec (1.5) 말한 뒤 보기 시작까지 [s]
  hand_dir_tol (20)    '그 사람' 방향 허용 [°] / hand_search_offsets ([30,-30]) 앞에 사람이 없을 때 둘러보는 각도
  hand_grace_sec (2.0) 손을 찾아 가만있기를 기다리던 중이면 이만큼 더 봄 [s]
  hand_peek_sec (1.0)  둘러볼 때 멈춰서 보는 시간 [s] (손 카메라가 느려도 한두 장은 보게)
  min_give_dist (0.6)  팔 뻗기 직전 라이다로 잰 사람 거리가 이 이상일 때만 뻗음 [m]. 못 재면 안 뻗음
  내민 뒤에는 팔을 움직이지 않는다 (2026-12-07 단순화, docs/ENGINEERING_LOG.md D22)
"""
import json
import math
import os
import threading
import traceback
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from mobile_robot_arm.arm_client import send

from mobile_robot_common import geometry as geo

from mobile_robot_common import handover
from mobile_robot_common.diag import diag_logger
from .fetch_mission import FetchMission, StoreMission, pick_path, recover
from . import mission_record

SEQ_FILE = (os.environ.get('TRAY_SEQ') or os.path.expanduser('~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm/config/tray_seq.json'))   # 저장소 (12-17)


ARM_MOVING = ('moving_support', 'moving_done', 'moving_run', 'moving_policy', 'tracking')   # mobile_robot_safety.mux_core 와 같게


def steer(pos, speed, k=1.0, max_ang=0.3, deadband_deg=3.0, full_stop_deg=35.0):
    """사람 위치(base_link) → (전진, 회전). 가면서 사람 쪽으로 방향도 맞춤 (2026-12-02: 곧게만 가서 사람이 옆으로
    움직이면 못 따라감). 많이 틀어질수록 전진을 줄이고, 35° 넘으면 제자리에서 돌기만."""
    h = math.atan2(pos[1], pos[0])
    db = math.radians(deadband_deg)
    h_eff = math.copysign(max(0.0, abs(h) - db), h)
    ang = max(-max_ang, min(max_ang, k * h_eff))
    lin = speed * max(0.0, 1.0 - abs(h) / math.radians(full_stop_deg))
    return lin, ang


class Stall:
    """바퀴에 계속 명령하는데 window 초 동안 min_move 만큼도 안 움직이면 '막힘'.
    값은 누적 이동량(도 또는 m). 가속 제한(0.4 m/s²)을 넣어도 1.5초면 최소 속도로 6 cm·12° 는 움직인다."""

    def __init__(self, window=1.5, min_move=1.0):
        self.window, self.min_move = window, min_move
        self.t0, self.v0 = None, None

    def pause(self, now):
        self.t0 = None

    def stuck(self, now, value):
        if self.t0 is None or abs(value - self.v0) >= self.min_move:
            self.t0, self.v0 = now, value
            return False
        return now - self.t0 > self.window


class MissionNode(Node):
    def __init__(self):
        super().__init__('mission_node')
        p = self.declare_parameter
        self.take_timeout = p('take_timeout', 30.0).value
        self.slots = list(p('slots', ['driver', 'wrench']).value)   # 적재표: N번 칸의 공구 (D28)
        # 모방학습으로 잡을 칸 (D40): '2' / '1,2' / '' (끔 = 예전처럼 좌표로만). 정책 노드(il_policy_node)가 따로 떠 있어야 함
        from rcl_interfaces.msg import ParameterDescriptor
        ps = p('policy_slots', '', ParameterDescriptor(dynamic_typing=True)).value     # launch 가 '2' 를 숫자로 바꿔도 받게
        self.policy_slots = {int(x) for x in str(ps).replace(' ', '').strip('[]').split(',') if x.isdigit() and int(x) > 0}
        self.policy_timeout = float(p('policy_timeout', 20.0).value)
        self.approach_up = float(p('approach_up', 0.3).value)
        self.start_up = float(p('start_up', 0.1).value)         # 정책 시작 = 3번보다 이만큼 위 (3번에 서 있으면 공구에 닿음, D55, 0 = 3번)   # 칸 위(3번)에 위에서 수직으로 들어가는 높이 (3→4 거리 대비, 0 = 끔, D54)
        self.port = int(p('arm_port', 5577).value)
        # 팔 연결: lerobot = 예전 arm_server 소켓 / ros2_control = arm_node 의 /arm/run 액션 + 표준 관절 토픽 (D24)
        self.arm_backend = p('arm_backend', 'ros2_control').value
        self.ros_arm = None
        self.grasp_min = p('grasp_min', 48.2).value
        self.use_pull = p('use_pull', True).value
        self.pull_delta = p('pull_delta', 0.6).value
        self.cur_delta = p('cur_delta', 25).value
        self.grip_delta = p('grip_delta', 1.0).value
        self.hot_temp = p('hot_temp', 60).value              # 기다리는 중 그리퍼 모터가 이 온도[°C]면 되돌려 넣기 (한계 70)      # 당겨서 그리퍼가 벌어지는 양으로도 감지
        self.pull_hold = p('pull_hold', 0.25).value
        self.hand_cfg = None
        if p('hand_give', False).value:
            self.hand_cfg = {'hfov': p('hand_hfov', 70.0).value, 'deadband': p('hand_deadband', 4.0).value,
                             'max_turn': p('hand_max_turn', 20.0).value, 'turn_sign': p('hand_turn_sign', 1.0).value,
                             'look_sec': p('hand_look_sec', 6.0).value,
                             # 그 사람 방향 허용, 둘러보기, 팔 뻗기 전 최소 거리
                             'grace_sec': p('hand_grace_sec', 2.0).value,
                             'dir_tol': p('hand_dir_tol', 20.0).value,
                             'search_offsets': list(p('hand_search_offsets', [30.0, -30.0]).value),
                             'settle_sec': p('hand_settle_sec', 0.3).value, 'peek_sec': p('hand_peek_sec', 1.0).value,
                             'react_sec': p('hand_react_sec', 1.5).value,
                             'min_give_dist': p('min_give_dist', 0.6).value}
        self.wrists, self.wrists_t = None, 0.0
        self.front, self.front_t = None, 0.0                       # 앞 카메라(노트북): 몸 전체가 보임 → '사람이 아직 있나'
        self.cam_x = p('camera_x', geo.CAM_X).value               # approach_node 와 같은 값 (robot.launch 에서 같이 넘김)
        self.dist_tol = p('dist_tol', 0.08).value                 # 건넴 거리 D 허용 오차 [m]
        self.dist_max_move = p('dist_max_move', 0.40).value       # 거리 맞추려 바퀴로 최대 이만큼만 [m]
        self.dist_speed = p('dist_speed', 0.06).value             # 그때 속도 [m/s] (천천히)
        try:
            from mobile_robot_common.scan_reader import ScanReader
            self.scan = ScanReader(self, p('scan_topic', '/scan_filtered').value)
        except Exception as e:                       # 라이다 없이도 임무는 돎 (거리 맞추기만 건너뜀)
            self.scan = None
            self.get_logger().warn(f'라이다 못 읽음 → 건넴 거리 맞추기 안 함: {e}')
        self.odom_xy = None
        self.mux_report = ''
        self.diag = diag_logger('mission')            # 1초마다 값(당김 대기·온도)은 이 파일로만 (터미널·ROS 로그 X)
        self.arm_topic = ''
        self.arm_topic_t = 0.0
        self.create_subscription(String, '/arm/state', self.on_arm_state, 10)
        self.create_subscription(String, '/cmd_vel_mux/active', self.on_mux, 10)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_state = self.create_publisher(String, '/mission/state', latched)
        self.pub_say = self.create_publisher(String, '/robot/say', 10)
        self.pub_event = self.create_publisher(String, '/robot/event', 10)
        self.last_said = ''
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel_mission', 10)
        self.create_subscription(String, '/mission/request', self.on_request, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(String, '/person/wrists', self.on_wrists, 10)
        self.create_subscription(String, '/front/person/wrists', self.on_front, 10)
        self.pub_rec = self.create_publisher(String, '/handover/record', 10)
        self.pub_mev = self.create_publisher(String, '/mission/event', 50)
        self.task_for_start = ''                     # 다음 start() 가 결과를 알릴 task_id (팀 서버 명령)
        self.home_task = ''                          # 다음 go_home() 의 task_id

        self.cur = 'IDLE'
        self.worker = None
        self.cancel = threading.Event()
        self.confirm = threading.Event()
        self.last_tool, self.last_gave, self.last_yaw, self.last_pick = None, False, 0.0, None
        self.last_slot, self.last_by_policy, self.last_policy_mid, self.last_near_slot = None, False, False, False
        self.ac_policy = None
        if self.policy_slots:
            from rclpy.action import ActionClient
            from mobile_robot_interfaces.action import RunPolicy
            self.RunPolicy = RunPolicy
            self.ac_policy = ActionClient(self, RunPolicy, '/policy/run')
            self.get_logger().info(f'모방학습으로 잡을 칸: {sorted(self.policy_slots)} (/policy/run)')
        self.yaw = None
        if self.arm_backend == 'ros2_control':
            from .arm_ros import RosArm
            self.ros_arm = RosArm(self)
        self.set_state('IDLE')
        self.get_logger().info('mission_node 시작: /mission/request 대기')

    # ---------- io (fetch_mission 이 부르는 것) ----------
    def set_state(self, s):
        if s != self.cur:
            self.get_logger().info(f'임무 상태: {self.cur} → {s}')
        self.cur = s
        self.pub_state.publish(String(data=s))

    def say(self, text):
        self.get_logger().info(f'말하기: {text}')
        self.last_said = text
        self.pub_say.publish(String(data=text))

    def log(self, text):
        self.get_logger().info(text)                 # 자세한 기록은 파일로 (터미널엔 event 만)

    # 임무 기록 (12-10, mission_record): FetchMission 이 부름. 실패해도 임무에 영향 없음 (부르는 쪽이 예외를 삼킴)
    def mission_record(self, rec):
        mission_record.write(rec)

    def slot_put(self, slot):
        return mission_record.slot_put(slot)

    def set_slot_put(self, slot, how):
        mission_record.set_slot_put(slot, how)

    def event(self, icon, text):
        """터미널 한 줄 사건 (event_console 이 찍음)."""
        self.pub_event.publish(String(data=json.dumps({'icon': icon, 'text': text, 'src': 'mission'},
                                                      ensure_ascii=False)))

    def arm_state(self):
        if self.ros_arm:
            return self.ros_arm.state()
        return send('status', port=self.port)['state']

    def on_arm_state(self, m):
        self.arm_topic, self.arm_topic_t = m.data, time.time()

    def arm_stop_async(self):
        """콜백(요청 처리) 안에서 부를 때: 이 노드는 스레드 하나로 돌아서 그 안에서 서비스 답을 기다리면 영영 안 옴 → 따로."""
        threading.Thread(target=self.arm_stop, daemon=True).start()

    def arm_stop(self):
        if self.ros_arm:
            return self.ros_arm.stop()
        return send('stop', port=self.port)

    def has_path(self, name):
        try:
            with open(SEQ_FILE) as f:
                return bool(json.load(f).get(name))
        except (OSError, ValueError):
            return False

    def arm_run(self, seq, after, reverse=False, **extra):
        if self.ros_arm:
            return self.ros_arm.run(seq, after, reverse, **extra)
        r = send('run', port=self.port, seq=seq, after=after, reverse=reverse, **extra)
        return r['ok'], r['msg']

    def arm_wait(self):
        if self.ros_arm:
            return self.ros_arm.wait(self.cancel.is_set)
        time.sleep(0.3)                               # 서버가 moving_run 으로 바뀔 시간
        sent_stop = False
        while True:
            if self.cancel.is_set() and not sent_stop:
                send('stop', port=self.port)
                sent_stop = True
            st = send('status', port=self.port)['state']
            if st not in ('moving_run', 'tracking'):
                return st
            time.sleep(0.2)

    def on_wrists(self, m):
        try:
            self.wrists, self.wrists_t = json.loads(m.data), time.time()
        except ValueError:
            pass

    def on_front(self, m):
        try:
            self.front, self.front_t = json.loads(m.data), time.time()
        except ValueError:
            pass

    def front_sees_person(self, half_deg=25.0):
        """앞 카메라에 정면 근처(±half_deg)에 사람이 있나. 앞 카메라가 없거나 오래됐으면 False."""
        if self.front is None or time.time() - self.front_t > 0.5:
            return False
        w = self.front.get('w', 640)
        for p in self.front.get('people') or []:
            u = (p['box'][0] + p['box'][2]) / 2
            if abs((u - w / 2) / (w / 2)) * (geo.HFOV_DEG / 2) <= half_deg:
                return True
        return False

    def mission_event(self, task, event, message=''):
        """팀 서버 명령의 진행·결과 (task_id 가 있을 때만). mobile_robot_link 가 TaskEvent 로 바꿈."""
        if task:
            self.pub_mev.publish(String(data=json.dumps({'task': task, 'event': event, 'message': message},
                                                        ensure_ascii=False)))

    # 녹화 (handover_recorder 노드가 받음)
    def record(self, cmd):
        self.pub_rec.publish(String(data=cmd))

    # 손 따라 건네기용 io
    def now(self):
        return time.time()

    def sleep(self, sec):
        time.sleep(sec)

    def hand_camera_ok(self, sec=2.0):
        """손 카메라가 영상을 보고 있나 (쉬는 중에도 초당 1장은 보냄). 정책이 위·손목 카메라를 쓰느라 일부러 놓은 동안(paused)은 아님 (D41)."""
        return time.time() - self.wrists_t < sec and not (self.wrists or {}).get('paused')

    def hand_camera_paused(self, sec=2.0):
        """손 카메라 노드는 살아 있는데 일부러 장치를 놓은 상태인가 (D41)."""
        return time.time() - self.wrists_t < sec and bool((self.wrists or {}).get('paused'))

    def hand_frame(self):
        """최근 0.3초 안의 /person/wrists 한 프레임 (없으면 None). 카메라를 놓은 동안의 표시(paused)는 장면이 아님."""
        if (self.wrists or {}).get('paused'):
            return None
        return self.wrists if time.time() - self.wrists_t < 0.3 else None

    def hand_calib(self):
        c = handover.load_calib()
        if c and self.wrists:
            c.setdefault('w', self.wrists.get('w', 640))
        return c

    def path_q(self, name):
        try:
            with open(SEQ_FILE) as f:
                return [w['q'] for w in json.load(f).get(name, [])]
        except (OSError, ValueError):
            return []

    def path_slow(self, name):
        """찍어 둔 경로의 점마다 '천천히' 표시 (경로 이름으로 돌릴 때와 같은 속도로 qs 를 보내려고, 12-10)."""
        try:
            with open(SEQ_FILE) as f:
                return [bool(w.get('slow', False)) for w in json.load(f).get(name, [])]
        except (OSError, ValueError):
            return []

    def arm_cmd(self, cmd, **kw):
        r = send(cmd, port=self.port, **kw)
        return bool(r.get('ok')), r.get('msg', '')

    def arm_pose(self):
        return self.arm_sense().get('q')

    def cancelled(self):
        return self.cancel.is_set()

    def arm_sense(self):
        if self.ros_arm:
            return self.ros_arm.sense()
        r = send('sense', port=self.port)
        return {k: r[k] for k in ('grip_pos', 'arm_dev', 'q', 'grip_temp', 'cur') if k in r}   # cur 빠뜨렸던 버그 (2026-12-01)

    def wait_take(self, timeout, remind=None):
        """사람이 공구를 당기거나 "됐어" 할 때까지. 'pull' / 'confirm' / 'timeout' / 'cancel' / 'hot' / 'slip'.
        hot : 그리퍼 모터가 hot_temp 이상 → 더 쥐지 말고 되돌려 넣기
        slip: 당기지 않았는데 그리퍼가 grasp_min 아래로 닫힘 = 공구가 빠짐
        당김 = 내민 직후 자세(기준)에서 팔 관절이 pull_delta 이상 움직이고 관절 전류도 cur_delta 이상 바뀜 (어느 방향이든),
               또는 그리퍼가 grip_delta 이상 벌어짐, pull_hold 초 동안. 1초마다 로그."""
        self.confirm.clear()
        t0 = time.time()
        t_end = t0 + timeout
        reminded = remind is None
        q0, gbase, n_base, over_since, slip_since = None, 0.0, 0, None, None
        t_start = None
        c0 = None                                   # 기준 전류 (진단 기록용)
        peak, gpeak, t_log = 0.0, 0.0, 0.0
        while time.time() < t_end:
            if self.cancel.is_set():
                return 'cancel'
            if not reminded and time.time() - t0 >= remind[0]:     # 한 번 다시 안내 (기준은 그대로 유지)
                reminded = True
                remind[1]()
            if self.confirm.wait(0.05):
                self.get_logger().info(f'"됐어" 받음. 그때까지 최대 움직임 {peak:.2f}, 그리퍼 +{gpeak:.2f}')
                return 'confirm'
            if not self.use_pull:
                continue
            s = self.arm_sense()
            q, g = s.get('q'), s.get('grip_pos')
            if q is None or g is None:
                if time.time() - t_log > 1.0:
                    self.log(f'당김 값을 못 읽음 (팔 서버를 새로 빌드했는지): {s}')
                    t_log = time.time()
                continue
            if t_start is None:
                t_start = time.time()
            if time.time() - t_start < 0.4:          # 멈춘 직후 0.4초는 흔들림이 남아 있음 → 기준에서 뺌
                continue
            if n_base < 5:                            # 그다음 0.25초 평균 자세 = 기준
                q0 = dict(q) if q0 is None else {m: (q0[m] * n_base + q[m]) / (n_base + 1) for m in q0}
                gbase = (gbase * n_base + g) / (n_base + 1)
                c0 = s.get('cur') if c0 is None else c0
                n_base += 1
                continue
            dq = {m: q[m] - q0[m] for m in q0}
            d_arm = max(abs(v) for v in dq.values())
            cur = s.get('cur') or {}
            dc = {m: cur[m] - c0[m] for m in cur if c0 and m in c0 and m != 'gripper'}
            d_cur = max((abs(v) for v in dc.values()), default=None)   # None = 전류를 못 읽음 → 위치만
            d_grip = g - gbase
            peak, gpeak = max(peak, d_arm), max(gpeak, d_grip)
            if time.time() - t_log > 1.0:
                tmp = s.get('grip_temp')
                self.diag.info(f'당김 대기: 팔 움직임 {d_arm:.2f}/{self.pull_delta} '
                                       + (f'전류 {d_cur:.0f}/{self.cur_delta} ' if d_cur is not None else '')
                                       + 
                                       f'그리퍼 +{d_grip:.2f}/{self.grip_delta} (최대 {peak:.2f}, +{gpeak:.2f})'
                                       + (f' 그리퍼 온도 {tmp}°C' if tmp is not None else ''))
                if tmp is not None and tmp >= 55:
                    self.log(f'그리퍼 모터가 뜨거움 {tmp}°C (한계 70°C)')
                t_log = time.time()
            tmp = s.get('grip_temp')
            if tmp is not None and tmp >= self.hot_temp:
                self.log(f'그리퍼 {tmp}°C ≥ {self.hot_temp}°C → 되돌려 넣기')
                return 'hot'
            if g < self.grasp_min:
                slip_since = slip_since or time.time()
                if time.time() - slip_since >= 0.5:
                    self.log(f'그리퍼 위치 {g:.1f} < {self.grasp_min}: 공구가 빠진 것 같음')
                    return 'slip'
            else:
                slip_since = None
            pulled = d_arm >= self.pull_delta and (d_cur is None or d_cur >= self.cur_delta)
            if pulled or d_grip >= self.grip_delta:
                over_since = over_since or time.time()
                if time.time() - over_since >= self.pull_hold:
                    # 진단: 어느 관절이 얼마나 (2026-12-01: 안 닿았는데 5.47 로 놓음 → 원인 찾기용)
                    self.get_logger().info(
                        f'당김 감지: 팔 {d_arm:.2f}, 그리퍼 +{d_grip:.2f} | 관절 밀림 '
                        + ' '.join(f'{m[:6]}{v:+.2f}' for m, v in dq.items())
                        + (' | 전류 변화 ' + ' '.join(f'{m[:6]}{v:+d}' for m, v in dc.items()) if dc else ''))
                    return 'pull'
            else:
                over_since = None
        return 'timeout'

    def wait_arm_still(self, sec=1.5):
        """mux 가 보는 /arm/state 가 '움직이는 중'이 아닐 때까지 (바퀴 명령이 팔 잠금에 걸리지 않게)."""
        t_end = time.time() + sec
        while self.arm_topic in ARM_MOVING and time.time() < t_end and not self.cancel.is_set():
            time.sleep(0.05)

    def turn(self, deg):
        """/odom 방향을 보면서 제자리 회전. 성공 True."""
        self.wait_arm_still()
        if self.yaw is None:
            self.log('/odom 이 없어서 회전 못 함')
            return False
        goal = math.radians(deg)
        total, prev = 0.0, self.yaw                   # 돌아간 각도를 조금씩 더해서 180° 도 정확히
        t_end = time.time() + 15.0
        stall = Stall()
        while time.time() < t_end and not self.cancel.is_set():
            y = self.yaw
            total += math.atan2(math.sin(y - prev), math.cos(y - prev))
            prev = y
            left = goal - total
            if abs(left) < math.radians(3):
                break
            if stall.stuck(time.time(), math.degrees(total)):
                self.stalled('돌기')
                break
            t = Twist()
            t.angular.z = max(-0.5, min(0.5, 1.2 * left))
            if abs(t.angular.z) < 0.15:
                t.angular.z = math.copysign(0.15, left)
            self.pub_cmd.publish(t)
            time.sleep(0.05)
        self.pub_cmd.publish(Twist())
        return not self.cancel.is_set() and time.time() < t_end

    def follow_off(self):
        """다가가기(approach_node)를 끄고 응답을 확인. 가져와줘 동안 바퀴는 임무만 움직인다.
        노드가 없으면 True (끌 게 없음). 응답이 없으면 False."""
        from std_srvs.srv import SetBool
        if not hasattr(self, 'cli_follow'):
            self.cli_follow = self.create_client(SetBool, '/follow/enable')
        if not self.cli_follow.wait_for_service(timeout_sec=0.5):
            return True
        req = SetBool.Request()
        req.data = False
        fut = self.cli_follow.call_async(req)
        t_end = time.time() + 2.0
        while not fut.done() and time.time() < t_end:
            time.sleep(0.05)
        ok = fut.done() and fut.result() is not None and fut.result().success
        self.log(f'다가가기 끄기: {"확인" if ok else "응답 없음"}')
        return ok

    def person_dist(self, sec=0.8):
        """라이다로 잰 사람까지 거리 [m] (sec 초 동안 잰 값의 중앙값). 카메라로 사람 방향을 잡고 그 방향의 다리를 잰다.
        보정(give_sweep)·다가가기와 같은 함수(geo.person_distance)라 D 와 바로 비교할 수 있다. 못 재면 None."""
        if self.scan is None:
            return None
        hfov = (self.hand_cfg or {}).get('hfov', geo.HFOV_DEG)
        vals, t_end = [], time.time() + sec
        while time.time() < t_end and not self.cancel.is_set():
            m, pts = self.hand_frame(), self.scan.points()
            per = handover.biggest(m) if m else None
            u = geo.torso_u(per) if per else None
            if u is not None and pts is not None:
                d = geo.person_distance(pts, geo.bearing_from_u(u, m.get('w', 640), hfov), (self.cam_x, geo.CAM_Y))
                if d is not None:
                    vals.append(d)
            time.sleep(0.1)
        if len(vals) < 3:
            return None
        vals.sort()
        return vals[len(vals) // 2]

    def drive_to(self, target):
        """사람 쪽으로 천천히 가서 거리를 target 으로. 가면서 사람 쪽으로 방향도 맞춤(steer). 앞으로만 간다
        (뒤는 안 봄 → 뒤로는 사람에게 부탁). 돈 각도는 self.last_drive_yaw [도] (끝나고 되돌리기에 더함).
        멈추는 조건: 거리 도달 / dist_max_move 만큼 감 / 사람을 놓침 / 앞에 다른 물체 / 멈춤 / 15초.
        이 동안 팔은 공구를 든 채 가만히 있다 (mux 가 팔이 움직이면 바퀴를 막음). 반환 (성공, 이유)."""
        if self.odom_xy is None or self.scan is None:
            return False, 'odom/라이다 없음'
        self.wait_arm_still()
        x0, y0 = self.odom_xy
        yaw0, prev, turned = self.yaw, self.yaw, 0.0
        self.last_drive_yaw = 0.0
        hfov = (self.hand_cfg or {}).get('hfov', geo.HFOV_DEG)
        t_end, lost_since, why = time.time() + 15.0, None, '시간 초과'
        stall = Stall(min_move=0.01)
        while time.time() < t_end:
            if self.cancel.is_set():
                why = '멈춤'
                break
            if yaw0 is not None and self.yaw is not None:
                turned += math.atan2(math.sin(self.yaw - prev), math.cos(self.yaw - prev))
                prev = self.yaw
                self.last_drive_yaw = math.degrees(turned)
            moved = math.hypot(self.odom_xy[0] - x0, self.odom_xy[1] - y0) + 0.2 * abs(turned)   # 돌기만 해도 '움직임'
            if stall.stuck(time.time(), moved):
                why = self.stalled('거리 맞추기')
                break
            if math.hypot(self.odom_xy[0] - x0, self.odom_xy[1] - y0) >= self.dist_max_move:
                why = f'{self.dist_max_move:.2f} m 까지만'
                break
            m, pts = self.hand_frame(), self.scan.points()
            per = handover.biggest(m) if m else None
            u = geo.torso_u(per) if per else None
            pos = None
            if u is not None and pts is not None:
                pos = geo.find_person(pts, (self.cam_x, geo.CAM_Y),
                                      geo.bearing_from_u(u, m.get('w', 640), hfov))
            if pos is None:
                stall.pause(time.time())                       # 일부러 멈춘 동안은 '안 움직임'으로 안 셈
                lost_since = lost_since or time.time()
                if time.time() - lost_since > 0.5:
                    why = '사람을 놓침'
                    break
                self.pub_cmd.publish(Twist())
                time.sleep(0.05)
                continue
            lost_since = None
            if math.hypot(*pos) <= target + 0.02:
                why = ''
                break
            if geo.front_clearance(pts, exclude=pos) < 0.15:     # 사람 말고 다른 게 앞에 있음
                why = '앞에 물체'
                break
            t = Twist()
            lin, ang = steer(pos, self.dist_speed)
            t.linear.x, t.angular.z = float(lin), float(ang)
            self.pub_cmd.publish(t)
            time.sleep(0.05)
        for _ in range(3):
            self.pub_cmd.publish(Twist())
            time.sleep(0.05)
        time.sleep(0.4)                              # 완전히 선 뒤에 팔을 움직이도록
        return why == '', why

    def on_mux(self, m):
        self.mux_report = m.data

    def stalled(self, what):
        """바퀴에 명령했는데 안 움직임: 무엇이 막는지 터미널에 알리고 멈춤 (조용히 15초 기다리지 않음)."""
        self.pub_cmd.publish(Twist())
        why = self.mux_report or 'wheel_guard 응답 없음 (robot 다시 켜기)'
        self.get_logger().warn(f'{what}: 바퀴가 안 움직임 ({why})')
        self.event('🚧', f'{what} 못 함: 바퀴가 안 움직임 ({why})')
        return '바퀴가 안 움직임'

    def on_odom(self, m):
        self.odom_xy = (m.pose.pose.position.x, m.pose.pose.position.y)
        q = m.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    # ---------- 요청 ----------
    def busy(self):
        return self.worker is not None and self.worker.is_alive()

    def start(self, fn):
        self.cancel.clear()
        self.confirm.clear()
        tid, self.task_for_start = getattr(self, 'task_for_start', ''), ''

        def body():
            self.mission_event(tid, 'started')
            try:
                result = fn()
            except Exception as e:                     # 코드 문제로 임무가 죽어도 팔은 멈춘 채 들고 있고, 정리할 길을 남긴다
                self.get_logger().error(f'임무 중 오류: {e!r}\n{traceback.format_exc()}')
                self.event('❌', f'임무 중 오류: {e!r} → "됐어"로 공구를 제자리에')
                self.arm_stop()
                self.say('문제가 생겨서 멈췄어요. "됐어"라고 하시면 공구를 제자리에 넣을게요.')
                self.set_state('STOPPED')
                self.mission_event(tid, 'stopped', f'임무 중 오류: {e!r}')
                return
            self.mission_event(tid, {'DONE': 'done', 'STOPPED': 'stopped'}.get(result, 'failed'),
                               '' if result == 'DONE' else (self.last_said if result != 'STOPPED' else '멈춤'))
            if result != 'STOPPED':
                self.set_state('IDLE')
        self.worker = threading.Thread(target=body, daemon=True)
        self.worker.start()

    def on_request(self, msg):
        try:
            req = json.loads(msg.data)
        except ValueError:
            self.log(f'잘못된 요청: {msg.data}')
            return
        cmd = req.get('cmd')
        tid = str(req.get('task_id') or '')            # 팀 서버 명령 (mobile_robot_link) 이면 결과를 /mission/event 로

        def refuse(text):
            self.say(text)
            if tid:
                self.mission_event(tid, 'failed', text)
        self.get_logger().info(f'요청: {req} (지금 {self.cur})')

        if cmd == 'cancel':
            if self.busy():
                self.cancel.set()
                self.arm_stop_async()
            return

        if cmd == 'confirm':
            if self.cur == 'WAIT_TAKE':
                self.confirm.set()
            elif self.cur == 'STOPPED' and not self.busy():
                self.start(self.recover_last)
            return

        if cmd == 'fetch':
            if self.cur == 'STOPPED':
                refuse('멈춘 작업이 있어요. "됐어"라고 하시면 먼저 정리할게요.')
                return
            if self.busy():
                refuse('지금 공구를 가져가는 중이에요.')
                return
            tool = req.get('tool', '')
            slot, pick = pick_path(tool, self.slots, self.has_path)
            if req.get('slot') and self.has_path(f'pick_slot{int(req["slot"])}'):   # 팀 시스템(DB)이 칸을 알려 주면 그 칸
                slot, pick = int(req['slot']), f'pick_slot{int(req["slot"])}'
            m = FetchMission(self, tool, take_timeout=self.take_timeout,
                             grasp_min=self.grasp_min, hand=self.hand_cfg, pick=pick, slot=slot,
                             policy=slot in self.policy_slots, approach_up=self.approach_up, start_up=self.start_up)
            self.last_tool, self.last_pick, self.last_slot = tool, pick, slot

            def run():
                try:
                    return m.run()
                finally:
                    self.last_gave, self.last_yaw = m.gave, m.hand_yaw
                    self.last_by_policy, self.last_policy_mid, self.last_near_slot = m.by_policy, m.policy_mid, m.near_slot
            self.task_for_start = tid
            self.start(run)
            return

        if cmd == 'store':                                     # "이거 N번 칸에 넣어줘" (D55)
            if self.cur == 'STOPPED' or self.busy():
                refuse('하던 작업이 있어요. 먼저 끝내 주세요.')
                return
            tool, slot = req.get('tool', ''), int(req.get('slot') or 0)
            if not slot and tool:
                slot = pick_path(tool, self.slots, self.has_path)[0] or 0
            if not slot or not self.has_path(f'pick_slot{slot}'):
                refuse('몇 번 칸에 넣을지 말씀해 주세요.' if not slot else f'{slot}번 칸 동작을 배우지 않았어요.')
                return
            m = StoreMission(self, tool, slot, f'pick_slot{slot}', take_timeout=self.take_timeout,
                             grasp_min=self.grasp_min, hand=self.hand_cfg)
            self.last_tool, self.last_pick, self.last_slot = tool or 'tool', f'pick_slot{slot}', slot

            def run():                                         # 멈춘 뒤 "됐어" = 쥐고 있으면 그 칸에 좌표로 넣기 (가져와줘 정리와 같은 길)
                try:
                    return m.run()
                finally:
                    self.last_gave, self.last_yaw = m.gave, m.hand_yaw
                    self.last_by_policy = self.last_policy_mid = self.last_near_slot = False
            self.task_for_start = tid
            self.start(run)
            return

        if cmd == 'home':
            self.home_task = tid
            self.go_home()
            return

        self.log(f'모르는 요청: {cmd}')

    def recover_last(self):
        """STOPPED 뒤 정리: 가져오던 공구를 제자리에 (정책으로 쥐었으면 정책으로 내려놓기, D40)."""
        r = recover(self, self.last_tool, self.last_gave, self.last_yaw, self.last_pick,
                    slot=self.last_slot, by_policy=self.last_by_policy, policy_mid=self.last_policy_mid,
                    near_slot=self.last_near_slot)
        if r == 'DONE':
            self.last_by_policy = self.last_policy_mid = self.last_near_slot = False
        return r

    # 모방학습 정책 (RunPolicy 액션, D40)
    def run_policy(self, name, tool, slot):
        """정책 노드에 한 번 시키고 끝날 때까지 기다림. {'success','reason','message'} 또는 None(정책 노드 없음).
        "멈춰"(cancel) 이면 목표를 취소 → 정책 노드가 그 자리에서 힘 유지하고 'stopped' 로 끝냄."""
        if self.ac_policy is None or not self.ac_policy.wait_for_server(timeout_sec=2.0):
            return None
        goal = self.RunPolicy.Goal()
        goal.policy_name, goal.tool, goal.slot, goal.timeout_sec = name, tool or '', int(slot or 0), self.policy_timeout
        fut = self.ac_policy.send_goal_async(goal)
        t_end = time.time() + 3.0
        while not fut.done() and time.time() < t_end:
            time.sleep(0.01)
        if not fut.done() or not fut.result().accepted:      # 늦게 받아들여질 수 있음 → 좌표로 넘기지 않고 움직이지 않음
            return {'success': False, 'reason': 'error', 'message': '정책 노드가 목표를 받지 않음'}
        gh = fut.result()
        res = gh.get_result_async()
        sent_cancel, t_end = False, time.time() + self.policy_timeout + 60.0   # 잡기 + 들어 올리기·내려놓기 여유
        lent, left_t, gone_t = False, None, None          # D47: 정책 노드가 죽으면 결과가 영영 안 옴 → 80초 기다리지 않게
        while not res.done():
            now = time.time()
            if self.arm_topic == 'moving_policy':
                lent, left_t = True, None
            elif lent and left_t is None:
                left_t = now                              # 정상이면 팔을 돌려준 뒤 곧 결과가 옴
            gone_t = None if self.ac_policy.server_is_ready() else (gone_t or now)
            if (left_t and now - left_t > 3.0) or (gone_t and now - gone_t > 1.0):
                return {'success': False, 'reason': 'lost',
                        'message': '정책 노드 응답 없음 (꺼졌을 수 있음, 팔은 arm_node 가 그 자리에서 힘 유지)'}
            if self.cancel.is_set() and not sent_cancel:
                gh.cancel_goal_async()
                sent_cancel = True
            if time.time() > t_end:
                gh.cancel_goal_async()
                return {'success': False, 'reason': 'error', 'message': '정책 노드 응답 없음'}
            time.sleep(0.05)
        r = res.result().result
        if sent_cancel and r.reason not in ('ok', 'stopped', 'stopped_holding'):
            return {'success': False, 'reason': 'stopped', 'message': r.message}
        return {'success': r.success, 'reason': r.reason, 'message': r.message}

    def go_home(self):
        """"제자리로 가": 공구를 들고 있을 수 있으면 제자리에 넣고 home, 아니면 arm_server 가 찍어 둔 길로 home."""
        tid, self.home_task = getattr(self, 'home_task', ''), ''
        if self.busy():                                # 가져와줘 하는 중 → 멈추고 → 정리
            self.say('하던 걸 멈추고 공구를 제자리에 넣을게요.')
            self.event('🏠', '제자리로: 하던 걸 멈추고 공구를 제자리에')     # 화면에도 한 줄 (12-14 사용자)
            self.cancel.set()
            self.arm_stop_async()

            def after():
                while self.busy():
                    time.sleep(0.1)
                if self.cur == 'STOPPED':
                    self.task_for_start = tid
                    self.start(self.recover_last)
                else:
                    self.mission_event(tid, 'done', '하던 작업이 끝남')
            threading.Thread(target=after, daemon=True).start()
            return
        if self.cur == 'STOPPED':
            self.say('공구를 제자리에 넣고 돌아갈게요.')
            self.event('🏠', '제자리로: 멈춘 공구를 제자리에 넣고 home')
            self.task_for_start = tid
            self.start(self.recover_last)
            return
        def home():
            r = self.ros_arm.call('home') if self.ros_arm else send('home', port=self.port)
            if r.get('ok'):
                already = r.get('msg') == 'already'
                self.say('이미 제자리에 있어요.' if already else '제자리로 돌아갈게요.')
                self.event('🏠', '이미 제자리' if already else '제자리로 돌아감')
                self.mission_event(tid, 'done', 'already' if already else '')
            else:
                self.say(r.get('msg') or '팔이 준비되지 않았어요.')
                self.event('⚠️', f'제자리로 못 감: {r.get("msg") or "팔이 준비되지 않음"}')
                self.mission_event(tid, 'failed', r.get('msg') or '팔이 준비되지 않음')
        threading.Thread(target=home, daemon=True).start()   # 콜백 안에서 서비스 답을 기다리지 않게


def main():
    rclpy.init()
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
