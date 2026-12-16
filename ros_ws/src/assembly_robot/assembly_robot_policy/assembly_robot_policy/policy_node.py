"""③ 기술층: ACT 정책 실행 (PolicyRun action 서버, 외부 도메인)

omx_cell_infer.run_stage 이식. 추론은 il_venv 의 scripts/omx_policy_server.py (127.0.0.1:6000) 가 하고,
이 노드는 관측(관절·카메라)을 모아 보내고 받은 행동을 팔로워(도메인 96/97)로 바로 보냄 (30 Hz).
결합(bi) 단계의 안전 규칙(왼팔 놓기 판단, 오른팔 상승 막기, 두 팔 거리, 결합 IK 넘기기)과 자동 끝 판정은 원본 그대로.

명령 토픽 ~/command (std_msgs/String): release(o 키: 왼팔 놓기 강제) / pause / resume / next(→) / abort(←)
"""
import array
import json
import math
import os
import threading
import time
from multiprocessing.connection import Client

import numpy as np
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image, JointState
from std_msgs.msg import Float64MultiArray, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from assembly_robot_interfaces.action import ArmMove, PolicyRun

from . import kin

STAGE = {'combine': 'bi', 'bi': 'bi', 'place': 'place'}
TASK = {'bi': 'bimanual insert plug into socket at M', 'place': 'place product'}


# ---------------------------------------------------------------- 정책 서버 통신 (omx_cell_infer.PolicyClient 그대로)
class PolicyClient:
    def __init__(self, port):
        self.c = Client(('127.0.0.1', port), authkey=b'omx')

    def _req(self, head, arrays=None):
        arrays = arrays or {}
        head = dict(head)
        head['arrays'] = {k: [list(v.shape), str(v.dtype)] for k, v in arrays.items()}
        hb = json.dumps(head).encode()
        self.c.send_bytes(len(hb).to_bytes(4, 'little') + hb + b''.join(np.ascontiguousarray(v).tobytes() for v in arrays.values()))
        return json.loads(self.c.recv_bytes().decode())

    def info(self):
        return self._req({'cmd': 'info'})

    def reset(self, name):
        return self._req({'cmd': 'reset', 'policy': name})

    def act(self, name, obs, task, insert=False):
        r = self._req({'cmd': 'act', 'policy': name, 'task': task, 'insert': insert}, obs)
        if 'error' in r:
            raise RuntimeError(r['error'])
        return np.array(r['action'], float), r.get('ms', 0.0), r.get('insert_p')


def prep_image(key, frame_bgr, shape, crop):
    """학습 때와 같은 자르기·크기 (omx_cell_infer.prep_image)"""
    import cv2
    _, h, w = shape
    img = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
    H, W = img.shape[:2]
    if (h, w) == (H, W):
        return img
    if key.endswith('top') and crop and (w, h) == (crop[2], crop[3]):
        x, y, cw, ch = crop
        return np.ascontiguousarray(img[y:y + ch, x:x + cw])
    return cv2.resize(img, (w, h), interpolation=cv2.INTER_AREA)


def image_to_bgr(msg):
    a = np.frombuffer(msg.data, np.uint8)
    if msg.encoding in ('bgr8', 'rgb8'):
        img = a.reshape(msg.height, msg.step // 3 if msg.step else msg.width, 3)[:, :msg.width]
        return img[:, :, ::-1].copy() if msg.encoding == 'rgb8' else img.copy()
    raise ValueError(f'지원 안 하는 이미지 인코딩 {msg.encoding}')


# ---------------------------------------------------------------- 카메라 (omx_bi_record.Cam 그대로: 정책 입력은 원본처럼 직접 읽음)
class Cam(threading.Thread):
    def __init__(self, name, dev, w, h, fps, exposure):
        super().__init__(daemon=True)
        import cv2
        self.cv2, self.name, self.dev = cv2, name, dev
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        if exposure is not None:                         # 자동 노출 끄기 (어두우면 fps 떨어지는 것 방지)
            self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
            self.cap.set(cv2.CAP_PROP_EXPOSURE, exposure)
        if not self.cap.isOpened():
            raise RuntimeError(f'카메라 {name} ({dev}) 를 열 수 없음 (다른 프로그램이 쓰는 중?)')
        self.frame, self.stamp, self.run_ = None, 0.0, True
        self.size = (w, h)

    def run(self):
        while self.run_:
            ok, f = self.cap.read()
            if ok:
                if (f.shape[1], f.shape[0]) != self.size:
                    f = self.cv2.resize(f, self.size)
                self.frame, self.stamp = f, time.time()

    def stop(self):
        self.run_ = False
        self.join(timeout=1.0)
        self.cap.release()


# ---------------------------------------------------------------- 탑캠 녹화 (omx_cell_infer --record-top 과 같음: 원본 크기 + 단계 표시)
class TopRecorder:
    def __init__(self, cam, fps):
        self.cam, self.fps = cam, fps
        self.th, self.run_, self.label, self.path = None, False, '', None

    def start(self, path):
        import cv2
        self.stop()
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        W, H = self.cam.size
        vw = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'mp4v'), self.fps, (W, H))
        self.run_, self.path = True, path

        def loop():
            blank = np.zeros((H, W, 3), np.uint8)
            t0 = time.time()
            while self.run_:
                t = time.time()
                f = self.cam.frame
                img = blank.copy() if f is None else f.copy()
                txt = f'{self.label}   {t - t0:5.1f}s'
                cv2.putText(img, txt, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
                cv2.putText(img, txt, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
                vw.write(img)
                time.sleep(max(0.0, 1.0 / self.fps - (time.time() - t)))
            vw.release()
        self.th = threading.Thread(target=loop, daemon=True)
        self.th.start()

    def stop(self):
        if self.th is not None:
            self.run_ = False
            self.th.join(timeout=2.0)
            self.th = None
            return self.path
        return None


# ---------------------------------------------------------------- 팔로워 한 대 (도메인 따로)
class Follower:
    def __init__(self, key, domain, js_topic, cmd_topic, g_min):
        self.key, self.g_min = key, g_min
        self.js = None
        self.g_floor = None                  # arm_node 가 쥘 때 정한 그리퍼 하한 (arm_grip_state 로 받음)
        self.grip_cmd = None
        self.ctx = rclpy.Context()
        rclpy.init(context=self.ctx, domain_id=domain)
        self.node = rclpy.create_node(f'assembly_policy_{key}', context=self.ctx)
        self.node.create_subscription(JointState, js_topic, self._on_js, 20)
        self.pub = self.node.create_publisher(JointTrajectory, cmd_topic, 10)
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.node)
        threading.Thread(target=self.ex.spin, daemon=True).start()

    def _on_js(self, msg):
        d = dict(zip(msg.name, msg.position))
        if all(j in d for j in kin.JOINTS):
            self.js = np.array([d[j] for j in kin.JOINTS])

    def wait_js(self, timeout=5.0):
        t0 = time.time()
        while self.js is None:
            if time.time() - t0 > timeout:
                raise RuntimeError(f'{self.key}: /joint_states 못 받음 (팔로워 launch, 도메인 확인)')
            time.sleep(0.05)
        return self.js.copy()

    def publish(self, cmd):
        cmd = np.array(cmd, float)
        if self.g_min is not None:           # 빈손일 때 패드끼리 밀어붙이지 않게
            cmd[5] = max(cmd[5], self.g_min)
        msg = JointTrajectory()
        msg.joint_names = kin.JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in cmd]
        msg.points = [pt]                    # time_from_start 0 = 즉시 (리더와 같은 방식)
        self.pub.publish(msg)
        self.grip_cmd = float(cmd[5])

    def close(self):
        try:
            self.ex.shutdown()
            self.node.destroy_node()
            rclpy.shutdown(context=self.ctx)
        except Exception:                    # noqa: BLE001
            pass


class PolicyNode(Node):
    def __init__(self):
        super().__init__('policy_node')
        P = self.declare_parameter
        self.p = {}
        for k, v in dict(port=6000, dom_left=96, dom_right=97, js_topic='/joint_states', cmd_topic='/leader/joint_trajectory',
                         fps=30, crop_top=[30, 0, 610, 296], crop_place=[0, 0, 348, 320], ramp=1.0, max_step=0.08,
                         resume_ramp=1.5, min_dist=0.045, max_time=25.0,
                         release='auto', insert_thr=-1.0, insert_hold=6, block_p=0.3, engage_xy=0.012, engage_z=0.012,
                         insert_z_tol=0.005, insert_xy_tol=0.008, policy_gate=True, no_left_hold=False, no_right_hold=False,
                         insert_takeover=True, ins_takeover_r=0.012, ins_takeover_z=0.025,
                         teach_left='teach_left.yaml', teach_right='teach_right.yaml', insert_ref_from='',
                         insert_ref_E=[0.0, 0.0, 0.0],   # 결합 기준 E 고정값 (m). 0,0,0 이면 안 씀 → insert_ref_from(로컬 녹화) → 티칭 순
                         insert_ref_dataset='',          # E 를 구한 녹화 (허깅페이스, 기록용)
                         j4_offset=0.0, g_open_l=0.28, g_min_l=-1.0, g_min_r=0.0,
                         auto_next=True, bi_cut='release', bi_done_lift=0.010, bi_done_left=0.030, place_done_open=0.2,
                         after_min=1.5, after_max=5.0, still_rad=0.004, smooth_place=0.0, smooth_bi=1.0,
                         cameras='own',     # own: 카메라 3대를 이 노드가 직접 읽음 (원본과 같음) / topic: perception 영상 구독
                         cam_top='/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._HCAM01Q_SN0001-video-index0',
                         cam_left_wrist='/dev/v4l/by-path/pci-0000:05:00.4-usb-0:1.4:1.0-video-index0',
                         cam_right_wrist='/dev/v4l/by-path/pci-0000:05:00.4-usb-0:1.1:1.0-video-index0',
                         width=640, height=480, exposure=-1.0, top_pub_hz=15.0,
                         record_top='', record_top_set=5, top_jpeg_hz=10.0,   # HMI 탑캠 (JPEG, 정책 중에도)   # 탑캠 녹화 폴더 (비우면 안 함), 몇 사이클을 한 파일로
                         log_dir='infer_logs').items():
            self.p[k] = P(k, v).value
        a = self.p
        self.rm = kin.RightModel(a['j4_offset'])
        self.cb = ReentrantCallbackGroup()
        # 가벼운 입출력(명령·그리퍼 상태·arm_node 호출·탑캠 내보내기)은 따로 노드 + 스레드.
        # 이 노드(액션 서버)는 정책 실행 중 executor 를 막아 두어 제어 루프와 GIL 을 안 다툼 (원본의 메인 루프와 같음)
        self.io = rclpy.create_node('policy_node_io')
        self.left = Follower('left', a['dom_left'], a['js_topic'], a['cmd_topic'], None if a['g_min_l'] < -0.5 else a['g_min_l'])
        self.right = Follower('right', a['dom_right'], a['js_topic'], a['cmd_topic'], a['g_min_r'])
        self.frames = {}                     # topic 모드: 이름 → Image 메시지
        self.cams = {}                       # own 모드: 이름 → Cam
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        if a['cameras'] == 'own':
            for cam in ('top', 'left_wrist', 'right_wrist'):
                dev = a[f'cam_{cam}']
                if dev and dev != 'none':
                    c = Cam(cam, dev, a['width'], a['height'], a['fps'], None if a['exposure'] < 0 else a['exposure'])
                    c.start()
                    self.cams[cam] = c
                    self.get_logger().info(f'카메라 {cam}: {dev}')
            # 탑캠은 perception_node 칸 판정용으로 낮은 주기로만 내보냄 (정책 입력은 ROS 안 거침)
            self.top_pub = self.io.create_publisher(Image, '/camera/top/image_raw', qos)
            self.io.create_timer(1.0 / max(a['top_pub_hz'], 0.1), self._pub_top)
            # HMI(link) 화면용 JPEG: 정책 실행 중에도 보냄 (작아서 부담 적음, cv2 인코딩은 GIL 풀고 함)
            self.jpg_pub = self.io.create_publisher(CompressedImage, '/camera/top/image_raw/compressed', qos)
            self.io.create_timer(1.0 / max(a['top_jpeg_hz'], 0.1), self._pub_jpeg)
        else:
            for cam in ('top', 'left_wrist', 'right_wrist'):
                self.io.create_subscription(Image, f'/camera/{cam}/image_raw',
                                            lambda m, c=cam: self.frames.__setitem__(c, m), qos)
        self.io.create_subscription(Float64MultiArray, 'arm_grip_state', self._on_grip, 10)
        self.io.create_subscription(String, '/policy_node/command', self._on_cmd, 10)
        # 탑캠 녹화: 사이클마다 단계 표시, record_top_set 사이클을 한 파일로 (mission 상태를 보고 자동)
        self.rec = TopRecorder(self.cams['top'], a['fps']) if 'top' in self.cams else None
        self.rec_on = bool(a['record_top'])
        self.rec_dir = a['record_top'] or 'videos_top'
        self.rec_cycle, self.rec_n = None, 0
        self.io.create_subscription(String, '/mission/state', self._on_mission,
                                    QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.arm_client = ActionClient(self.io, ArmMove, 'arm_move')
        self.io_ex = SingleThreadedExecutor()
        self.io_ex.add_node(self.io)
        threading.Thread(target=self.io_ex.spin, daemon=True).start()
        self.cmd_q = []
        self.cmd_lock = threading.Lock()
        self.busy = False

        self.pc = PolicyClient(a['port'])
        self.info = self.pc.info()
        self.ins_info = self.info.pop('_insert', None)
        for k, v in self.info.items():
            self.get_logger().info(f"정책 {k}: {v['features']} → 행동 {v['act_dim']}")
        if a['release'] == 'auto':
            a['release'] = 'vision' if self.ins_info else 'manual'
        if a['release'] == 'vision' and not self.ins_info:
            raise SystemExit('서버에 꽂힘 분류기가 없음 (omx_policy_server.py --insert-model insert_clf.pt)')
        self.thr_ins = a['insert_thr'] if a['insert_thr'] >= 0 else (self.ins_info or {}).get('thr', 0.9)
        self.E, self.E_from_rec = self._insert_ref()
        self.get_logger().info(f"왼팔 놓기 판단: {a['release']} / 결합 기준 E = {np.round(self.E * 1000, 1)} mm "
                               f"[{'녹화' if self.E_from_rec else '티칭'}]")
        ActionServer(self, PolicyRun, 'policy_run', execute_callback=self._execute, goal_callback=self._goal,
                     cancel_callback=lambda g: CancelResponse.ACCEPT, callback_group=self.cb)
        self.get_logger().info('policy_node 준비 완료 (action /policy_run)')

    # ---------------------------------------------------------------- 준비
    def _insert_ref(self):
        """결합 기준 E: yaml 고정값 → 녹화 에피소드 (왼팔 놓는 순간 중앙값, 3개 이상) → 티칭 M_hold / M_insert"""
        a = self.p
        E = np.array(a['insert_ref_E'], dtype=float)
        if E.shape == (3,) and np.any(E != 0.0):   # 녹화에서 한 번 구해 둔 값 (yaml) → 녹화 폴더 없이도 같음
            return E, True
        if not a['insert_ref_from']:
            self.get_logger().warn('insert_ref_E 가 비어 있음 → 티칭값 (결합 IK 넘기기 안 함). '
                                   'il_venv 에서 assembly_robot_tools/scripts/omx_insert_ref.py --write 로 구하기')
        if a['insert_ref_from'] and os.path.isdir(a['insert_ref_from']):
            Es = kin.insert_ref_from_episodes(a['insert_ref_from'], self.rm)
            if len(Es) >= 3:
                return np.median(Es, axis=0), True
        import yaml
        qL = np.array([yaml.safe_load(open(a['teach_left']))['M_hold']['joints_rad'][j] for j in kin.ARM])
        qR = np.array([yaml.safe_load(open(a['teach_right']))['M_insert']['joints_rad'][j] for j in kin.ARM])
        return kin.fk(self.rm.to_model(qR))[0] + kin.T_RIGHT - kin.fk(qL)[0], False

    def _on_grip(self, m):
        """arm_node 의 그리퍼 명령·하한. 정책 실행 중에는 안 바꿈 (정책이 직접 보내고, 왼팔 하한은 결합 확인 때 풂)"""
        if self.busy:
            return
        v = [None if math.isnan(x) else x for x in m.data] + [None] * 4
        self.left.grip_cmd, self.left.g_floor, self.right.grip_cmd, self.right.g_floor = v[:4]

    def _pub_top(self):
        """탑캠을 perception 칸 판정용으로. 정책 실행 중에는 안 보냄 (그때는 판정 안 함, 제어 루프 우선)"""
        c = self.cams.get('top')
        if self.busy or c is None or c.frame is None:
            return
        f = c.frame
        m = Image()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'top'
        m.height, m.width = f.shape[:2]
        m.encoding, m.step = 'bgr8', f.shape[1] * 3
        m.data = array.array('B', f.tobytes())     # bytes 로 넣으면 rclpy 가 원소 92만 개를 하나씩 검사함 (수십 ms, GIL 잡음)
        self.top_pub.publish(m)

    def _pub_jpeg(self):
        import cv2
        c = self.cams.get('top')
        if c is None or c.frame is None:
            return
        ok, buf = cv2.imencode('.jpg', c.frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if not ok:
            return
        m = CompressedImage()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'top'
        m.format = 'jpeg'
        m.data = array.array('B', buf.tobytes())
        self.jpg_pub.publish(m)

    def _on_mission(self, m):
        if self.rec is None:
            return
        try:
            st = json.loads(m.data)
        except ValueError:
            return
        n_set = self.p['record_top_set']
        # 사이클 수는 '집기(2단계)' 가 시작될 때만 셈. (시작 직후 준비 자세·부품 없을 때 판정은 사이클로 안 셈)
        if self.rec_on and st.get('state') == 'running' and st.get('step') == 2 and st.get('cycle') != self.rec_cycle:
            self.rec_cycle = st.get('cycle')
            if self.rec.th is None or self.rec_n >= n_set:     # 세트 다 찍었으면 새 파일
                self._rec_start()
            self.rec_n += 1
        if st.get('state') in ('idle', 'error') and self.rec.th is not None and self.rec_on:
            self._rec_stop()
        # cv2 글자는 한글이 안 나와서 영어로 (예: [2/5] 3 COMBINE (ACT)  S1 P1 -> 3)
        names = {1: 'DETECT', 2: 'PICK (IK)', 3: 'COMBINE (ACT)', 4: 'TO SLOT (IK)', 5: 'PLACE (ACT)',
                 6: 'READY', 7: 'WAIT', 8: 'PAUSED', 0: 'IDLE'}
        self.rec.label = (f'[{self.rec_n}/{n_set}] {st.get("step")} {names.get(st.get("step"), "")}'
                          f'  S{st.get("socket")} P{st.get("plug")} -> {st.get("product")}')

    def _rec_start(self):
        path = os.path.join(self.rec_dir, time.strftime('top_set_%Y%m%d_%H%M%S.mp4'))
        self.rec.start(path)
        self.rec_n = 0
        self.get_logger().info(f'(탑캠 녹화: {path})')

    def _rec_stop(self):
        path = self.rec.stop()
        self.rec_cycle, self.rec_n = None, 0
        if path:
            self.get_logger().info(f'(탑캠 녹화 끝: {path})')

    def _on_cmd(self, m):
        c = m.data.strip()
        if c in ('record_start', 'record_stop'):          # robot_cli record start / stop
            if self.rec is None:
                self.get_logger().warn('탑캠이 없어서 녹화 못 함')
            elif c == 'record_start':
                self.rec_on = True
                self._rec_start()
            else:
                self.rec_on = bool(self.p['record_top'])
                self._rec_stop()
            return
        with self.cmd_lock:
            self.cmd_q.append(m.data.strip())

    def _key(self):
        with self.cmd_lock:
            return self.cmd_q.pop(0) if self.cmd_q else None

    def _goal(self, req):
        if self.busy or STAGE.get(req.policy_name) not in self.info:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def obs_for(self, name, arms, target):
        a = self.p
        obs = {}
        for k, shape in self.info[name]['features'].items():
            if k == 'observation.state':
                st = np.concatenate([x.js for x in arms]).astype(np.float32)
                extra = int(shape[0]) - len(st) if shape else 0
                if extra == 5:                                   # 목표 칸 원-핫을 입력으로 받는 정책
                    if target not in (1, 2, 3, 4, 5):
                        raise RuntimeError('이 정책은 목표 칸이 필요함 (target_slot)')
                    oh = np.zeros(5, np.float32)
                    oh[target - 1] = 1.0
                    st = np.concatenate([st, oh])
                obs[k] = st
            elif k.startswith('observation.images.'):
                cam = k.split('.')[-1]
                if self.cams:
                    f = self.cams[cam].frame if cam in self.cams else None
                else:
                    f = image_to_bgr(self.frames[cam]) if cam in self.frames else None
                if f is None:
                    raise RuntimeError(f'{cam} 카메라 프레임 없음')
                obs[k] = prep_image(k, f, shape, a['crop_place'] if name == 'place' else a['crop_top'])
        return obs

    def insert_takeover(self):
        """결합 마지막을 arm_node 의 IK 로 (insert_ik). 반환: 오른팔 관절 명령 (raw 5)"""
        g = ArmMove.Goal(arm='right', pose='insert_ik', values=[float(x) for x in self.E])
        if not self.arm_client.wait_for_server(timeout_sec=2.0):
            raise RuntimeError('arm_node 없음')
        ev, box = threading.Event(), {}

        def on_goal(f):
            gh = f.result()
            if not gh.accepted:
                box['err'] = 'insert_ik 거부됨'
                ev.set()
                return
            gh.get_result_async().add_done_callback(lambda r: (box.__setitem__('res', r.result().result), ev.set()))
        self.arm_client.send_goal_async(g).add_done_callback(on_goal)
        ev.wait(30.0)
        if 'res' not in box:
            raise RuntimeError(box.get('err', 'insert_ik 시간 초과'))
        if not box['res'].ok:
            raise RuntimeError(box['res'].message)
        return np.array(box['res'].q, float)

    # ---------------------------------------------------------------- 실행 (run_stage)
    def _execute(self, gh):
        """정책 실행 동안 이 노드의 executor 는 여기서 멈춰 있음 (취소 요청은 /policy_node/command abort 로)"""
        req = gh.request
        name = STAGE[req.policy_name]
        res = PolicyRun.Result()
        self.busy = True
        try:
            with self.cmd_lock:
                self.cmd_q.clear()
            arms = [self.left, self.right] if name == 'bi' else [self.right]
            for x in arms:
                x.wait_js()
            out = self.run_stage(name, arms, req.target_slot, req.timeout_sec if req.timeout_sec > 0 else self.p['max_time'], gh)
            res.ok = out == 'next'
            res.state = {'next': 'done', 'abort': 'stopped', 'timeout': 'timeout'}.get(out, out)
            res.message = {'next': '끝', 'abort': '중단', 'timeout': '시간 초과 (팔은 마지막 명령에서 멈춤)'}.get(out, out)
        except Exception as e:                                   # noqa: BLE001
            res.ok, res.state, res.message = False, 'failed', str(e)
            self.get_logger().error(f'정책 {name}: {e}')
        finally:
            self.busy = False
        if gh.is_cancel_requested:
            gh.canceled()
        elif res.ok:
            gh.succeed()
        else:
            gh.abort()
        return res

    def run_stage(self, name, arms, target, max_time, gh):
        a, left, right = self.p, self.left, self.right
        say = self.get_logger().info
        fps = a['fps']
        self.pc.reset(name)
        task = TASK[name]
        start = [np.concatenate([x.js[:5], [x.grip_cmd if x.grip_cmd is not None else x.js[5]]]) for x in arms]
        last = [s.copy() for s in start]
        allow_release, ins_count, waited, release_t, force_release = False, 0, 0, 0.0, False
        r_held, resume_t0, resume_from = False, None, None
        l_held, l_resume_t0, l_resume_from = False, None, None
        took_over, ik_released = False, False
        done_t, still, z_rel_r, p_rel_l = None, 0, None, None
        p_ins = None
        thr_ins = self.thr_ins
        os.makedirs(a['log_dir'], exist_ok=True)
        log = open(os.path.join(a['log_dir'], time.strftime(f'{name}_%Y%m%d_%H%M%S.csv')), 'w')
        log.write('t,Dx_mm,Dy_mm,Dz_mm,insert_p,inserted,released,right_held,policy_left_grip,cmd_left_grip\n'
                  if name == 'bi' else 't,policy_grip,cmd_grip,meas_grip,g_floor\n')
        fb = PolicyRun.Feedback()
        phase = '정책 실행'
        paused = False
        t0 = time.time()
        n, ms_sum, t_rate = 0, 0.0, time.time()
        say(f'▶ [{name}] 정책 실행' + (f' (목표 칸 {target})' if name == 'place' and target > 0 else ''))
        try:
            while True:
                if gh.is_cancel_requested:
                    return 'abort'
                k = self._key()
                if k in ('next', 'abort'):
                    return k
                if k == 'pause':
                    paused = True
                elif k == 'resume':
                    paused = False
                elif k == 'release':
                    force_release = True
                    say('(왼팔 놓기 강제)')
                if paused:
                    time.sleep(0.03)
                    continue
                if time.time() - t0 > max_time:
                    say(f'⏱ {max_time:.0f} s 지남 → 멈춤')
                    return 'timeout'
                tick = time.time()
                act, ms, p_ins = self.pc.act(name, self.obs_for(name, arms, target), task,
                                             insert=(name == 'bi' and a['release'] == 'vision'))
                ms_sum += ms
                u = min(1.0, (time.time() - t0) / a['ramp']) if a['ramp'] > 0 else 1.0
                cmds = []
                for i, arm in enumerate(arms):
                    tgt = act[6 * i: 6 * i + 6]
                    c = start[i] + (tgt - start[i]) * kin.minjerk(u)            # 시작 때 천천히 섞기
                    c[:5] = last[i][:5] + np.clip(c[:5] - last[i][:5], -a['max_step'], a['max_step'])
                    if arm.g_floor is not None:
                        c[5] = max(c[5], arm.g_floor)                          # 그리퍼 과부하 방지 하한
                    if arm.g_min is not None:
                        c[5] = max(c[5], arm.g_min)
                    cmds.append(c)
                if name == 'bi':
                    pL = kin.fk(left.js[:5])[0]
                    pR = kin.fk(self.rm.to_model(right.js[:5]))[0] + kin.T_RIGHT
                    D = (pR - pL) - self.E
                    dxy = float(np.linalg.norm(D[:2]))
                    if a['insert_takeover'] and self.E_from_rec and not took_over and not allow_release \
                            and dxy < a['ins_takeover_r'] and D[2] < a['ins_takeover_z']:
                        took_over = True
                        q_r = None
                        try:
                            q_r = self.insert_takeover()
                        except RuntimeError as e:
                            say(f'!! 결합 IK 실패: {e} → 정책으로 계속')
                        # 꽂은 뒤: 정책이 다시 이어받을 때 지금 자세에서 천천히
                        last = [np.concatenate([left.js[:5], [cmds[0][5]]]),
                                np.concatenate([q_r if q_r is not None else right.js[:5], [cmds[1][5]]])]
                        r_held, resume_t0, resume_from = False, None, None
                        if a['release'] != 'vision':
                            force_release = True
                        continue
                    if a['release'] == 'vision':
                        inserted = p_ins is not None and p_ins >= thr_ins
                        near = p_ins is not None and p_ins >= a['block_p']
                    elif a['release'] == 'fk':
                        inserted = abs(D[2]) < a['insert_z_tol'] and dxy < a['insert_xy_tol']
                        near = dxy < a['engage_xy'] and D[2] < a['engage_z']
                    else:                                                     # manual / policy
                        inserted = False
                        near = dxy < a['engage_xy'] and D[2] < a['engage_z']
                    ins_count = ins_count + 1 if inserted else 0
                    if not allow_release and (ins_count >= a['insert_hold'] or force_release):
                        allow_release, release_t = True, time.time()
                        left.g_floor = None
                        phase = '결합 확인'
                        say('✓ 결합 확인' + (f' (꽂힘 확률 {p_ins:.2f})' if p_ins is not None else '')
                            + (' [release 명령]' if force_release else '') + ' → 왼팔 열기')
                    wants_open_l = act[5] > (left.g_floor or 0) + 0.04
                    gate_ok = True
                    if a['release'] == 'policy' and a['policy_gate'] and self.E_from_rec:
                        gate_ok = abs(D[2]) < a['insert_z_tol'] and dxy < a['insert_xy_tol']
                    if a['release'] == 'policy' and not allow_release and wants_open_l and gate_ok:
                        allow_release, release_t = True, time.time()
                        left.g_floor = None
                        phase = '결합 확인'
                        say(f'✓ 정책이 왼팔을 엶 (높이 {D[2] * 1000:+.1f} mm 수평 {dxy * 1000:.1f} mm) → 결합으로 보고 진행')
                    if not allow_release:
                        if a['release'] != 'policy' or cmds[0][5] > (left.g_floor or 0) + 0.04:
                            cmds[0][5] = left.g_floor if left.g_floor is not None else left.js[5]
                    else:
                        cmds[0][5] = max(cmds[0][5], a['g_open_l']) if a['release'] != 'policy' else cmds[0][5]
                    # 왼팔: 결합 확인 전에는 정책이 놓고 내려가려 해도 그 자리에서 대기
                    l_block = not allow_release and a['release'] != 'policy' and not a['no_left_hold'] and (near or wants_open_l)
                    if l_block:
                        cmds[0][:5] = last[0][:5]
                        if not l_held:
                            say('(왼팔 대기: 아직 결합 확인 안 됨)')
                            phase = '결합 대기'
                        l_held = True
                    elif l_held:
                        l_held = False
                        l_resume_t0, l_resume_from = time.time(), last[0].copy()
                    if l_resume_t0 is not None:
                        v_ = (time.time() - l_resume_t0) / a['resume_ramp']
                        if v_ >= 1.0:
                            l_resume_t0 = None
                        else:
                            g_ = cmds[0][5]
                            cmds[0] = l_resume_from + (cmds[0] - l_resume_from) * kin.minjerk(v_)
                            cmds[0][5] = g_
                            cmds[0][:5] = last[0][:5] + np.clip(cmds[0][:5] - last[0][:5], -a['max_step'] / 3, a['max_step'] / 3)
                    # IK 로 꽂은 뒤: 왼팔이 놓고 0.6 s 지날 때까지 오른팔은 그대로
                    if took_over and not ik_released:
                        if allow_release and time.time() - release_t >= 0.6:
                            ik_released = True
                            resume_t0, resume_from = time.time(), last[1].copy()
                        else:
                            cmds[1] = last[1].copy()
                    # 오른팔: 소켓 근처에서는 왼팔이 놓고 0.6 s 지날 때까지 위로 못 감
                    block_up = (not allow_release and near) or (allow_release and time.time() - release_t < 0.6)
                    if block_up and not a['no_right_hold']:
                        z_cmd = kin.fk(self.rm.to_model(cmds[1][:5]))[0][2]
                        if z_cmd > pR[2] + 0.001:
                            cmds[1] = last[1].copy()
                            if not r_held:
                                say('(오른팔 위로 못 감: 왼팔이 아직 쥐고 있음)')
                            r_held = True
                    if not allow_release and near:
                        waited += 1
                    log.write(f'{time.time() - t0:.3f},{D[0] * 1000:.1f},{D[1] * 1000:.1f},{D[2] * 1000:.1f},'
                              f'{-1 if p_ins is None else p_ins:.3f},{int(inserted)},'
                              f'{int(allow_release)},{int(r_held)},{act[5]:.3f},{cmds[0][5]:.3f}\n')
                    if r_held and not block_up:
                        r_held = False
                        resume_t0, resume_from = time.time(), last[1].copy()
                    if resume_t0 is not None:
                        v = (time.time() - resume_t0) / a['resume_ramp']
                        if v >= 1.0:
                            resume_t0 = None
                        else:
                            cmds[1] = resume_from + (cmds[1] - resume_from) * kin.minjerk(v)
                            cmds[1][:5] = last[1][:5] + np.clip(cmds[1][:5] - last[1][:5], -a['max_step'] / 3, a['max_step'] / 3)
                    dmin = kin.arm_distance(cmds[0][:5], self.rm.to_model(cmds[1][:5]))
                    if dmin < a['min_dist']:
                        say(f'!! 두 팔 링크 거리 {dmin * 1000:.0f} mm < {a["min_dist"] * 1000:.0f} → 일시정지 (resume / next / abort)')
                        paused = True
                        continue
                if name == 'place':
                    log.write(f'{time.time() - t0:.3f},{act[5]:.3f},{cmds[0][5]:.3f},{arms[0].js[5]:.3f},'
                              f'{-1 if arms[0].g_floor is None else arms[0].g_floor:.3f}\n')
                if a['auto_next']:
                    # 끝 조건: bi = 왼팔 놓은 뒤 / place = 정책이 그리퍼를 연 뒤. 그 뒤 팔이 멈추면(또는 최대 시간) 끝
                    if done_t is None:
                        if name == 'bi' and allow_release:
                            done_t = release_t
                        elif name == 'place' and act[5] > (arms[0].g_floor or 0) + 0.1:
                            done_t = time.time()
                            phase = '완성품 놓음'
                            say('✓ 완성품 놓음')
                    if done_t is not None:
                        mv = max(float(np.max(np.abs(c[:5] - l_[:5]))) for c, l_ in zip(cmds, last))
                        still = still + 1 if mv < a['still_rad'] else 0
                        el = time.time() - done_t
                        lifted = False
                        if name == 'bi' and a['bi_cut'] == 'release':     # 왼팔 그리퍼가 실제로 열리면 바로 끝 → IK 가 이어받음
                            lifted = el > 0.15 and (left.js[5] > 0.15 or el > 0.6)
                        elif name == 'bi' and a['bi_done_lift'] > 0:
                            z_r = kin.fk(self.rm.to_model(right.js[:5]))[0][2]
                            p_l = kin.fk(left.js[:5])[0]
                            if z_rel_r is None:
                                z_rel_r, p_rel_l = z_r, p_l
                            lifted = el > 0.6 and z_r - z_rel_r > a['bi_done_lift'] \
                                and float(np.linalg.norm(p_l - p_rel_l)) > a['bi_done_left']
                        if name == 'place' and a['place_done_open'] > 0:
                            lifted = el > 0.3 and arms[0].js[5] > (arms[0].g_floor or 0) + a['place_done_open']
                        if lifted or (el > a['after_min'] and still >= int(0.5 * fps)) or el > a['after_max']:
                            for arm, c in zip(arms, cmds):
                                arm.publish(c)
                            say(f'→ {name} 끝 (자동, {el:.1f} s 뒤)')
                            return 'next'
                alpha = a['smooth_place'] if name == 'place' else a['smooth_bi']
                if 0.0 < alpha < 1.0:                                   # 떨림 줄이기: 관절 명령 지수 평활
                    for i in range(len(cmds)):
                        cmds[i][:5] = last[i][:5] + alpha * (cmds[i][:5] - last[i][:5])
                for arm, c in zip(arms, cmds):
                    arm.publish(c)
                last = cmds
                n += 1
                if n % 10 == 0:
                    fb.elapsed_sec, fb.step, fb.phase = float(time.time() - t0), n, phase
                    fb.insert_p = float(p_ins) if p_ins is not None else -1.0
                    gh.publish_feedback(fb)
                if n % 90 == 0:
                    hz = 90 / (time.time() - t_rate)
                    t_rate = time.time()
                    say(f'... {hz:.0f} Hz, 추론 {ms_sum / 90:.0f} ms')
                    ms_sum = 0.0
                time.sleep(max(0.0, 1.0 / fps - (time.time() - tick)))
        finally:
            log.close()


def main():
    rclpy.init()
    node = PolicyNode()
    ex = SingleThreadedExecutor()             # 콜백은 가벼운 것뿐 (정책 루프는 전용 스레드)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.left.close()
        node.right.close()
        if node.rec is not None:
            node.rec.stop()
        for c in node.cams.values():
            c.stop()
        node.io_ex.shutdown()
        node.io.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
