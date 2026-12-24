#!/usr/bin/env python3
"""LeRobot policy 상주 서버 — 카메라를 한 곳에서 열어 두고, ROS 명령으로 모델을 실행·정지한다 (Enter 없음).

교안 policy(openarm_lerobot/policy.py)와 추론은 같다 (load_policy · predict_action 그대로 씀). 다른 점:
  - 카메라를 이 프로세스가 관리. 지금 모델에 필요한 것만 열어 둠 (같은 장치 top 은 그대로 두고 손목만 바꿔 끼움)
    → 카메라 3개가 한 USB 허브라 동시에 다 열면 대역폭 부족으로 하나가 안 열림
  - 모델은 미리 올려 둠(preload) + 처음 쓰일 때 올림. 실행할 때마다 다시 로딩 안 함
  - 시작·정지는 터미널 Enter 대신 토픽 /policy_server/cmd (std_msgs/String, JSON)
  - 입력(/joint_states·카메라)이 아직 없으면 거부하지 않고 wait_inputs_s 까지 기다렸다가 시작
  - 보낸 쪽이 keepalive_s 동안 alive 를 안 보내면 멈춤 (policy_node·hang_demo 가 죽어도 팔이 혼자 안 움직이게)
  - 실행 중 입력이 잠깐(input_grace_s 안) 끊기면 그 주기만 건너뜀 (교안은 0.2 s 한 번에 바로 멈춤)
  - 모델을 올릴 때 가짜 입력으로 한 번 추론해 GPU 예열 (첫 실행 때 멈칫 방지)
  - n_action_steps 를 줄인 모델은 첫 청크만 first_chunk_steps 만큼 길게 (시작 자세에서 멈춰 버리는 것 방지)
  - 실행(run)마다 스텝별 시간(입력 읽기·추론·주기)을 ~/openarm_logs/policy_timing/ 에 CSV 로 남기고
    끝날 때 요약 한 줄 (timing_log: false 로 끔). 요약은 policy_timing_report.py 로 모아 봄

명령 (JSON):
  {"cmd":"load",  "model":<경로>, "profile":<이름>}                 미리 올리기 (카메라도 염)
  {"cmd":"start", "model":<경로>, "profile":<이름>, "run":<id>}     실행 (없으면 올리고 시작)
  {"cmd":"alive", "run":<id>}                                         실행 중 0.3 s 마다
  {"cmd":"stop",  "run":<id 또는 "">}                                 멈춤 (팔은 그 자리, safety_filter 가 붙잡음)
  {"cmd":"release"}                                                    카메라 전부 닫기 (녹화·align_cam 쓸 때. 다음 start 때 다시 염)
  {"cmd":"unload"}                                                     모델 전부 내리기
상태: /policy_server/status (std_msgs/String, JSON, 5 Hz) state = idle | loading | waiting | running

  model  : WS 기준 상대경로 또는 절대경로 (…/pretrained_model)
  profile: lerobot_profiles/<이름>.yaml (arm·cameras·fps·해상도·device). 빈 문자열이면 지금 lerobot.yaml

실행 (보통은 oa_nodes 가 같이 띄움):  bash ~/dev_ws/edu_openarm/oa_policy_server.sh
시스템 파이썬으로 명령만 보내기:      python3 ~/dev_ws/edu_openarm/policy_server.py --send release
                                       python3 ~/dev_ws/edu_openarm/policy_server.py --send status
"""
import argparse
import json
import os
import queue
import sys
import threading
import time

import yaml

CMD_TOPIC = '/policy_server/cmd'
STATUS_TOPIC = '/policy_server/status'
COMMAND_OUT = '/safety_filter/command'
MAX_AGE = 0.2   # 교안과 같음: 이보다 오래된 입력이면 멈춤 [s]

ap = argparse.ArgumentParser()
ap.add_argument('--ws', default='~/dev_ws/edu_openarm')
ap.add_argument('--config', default='~/dev_ws/edu_openarm/policy_server.yaml')
ap.add_argument('--send', default='', help='서버 대신 명령만 보내고 끝 (release | unload | stop | status)')


def send_only(what):
    import rclpy
    from std_msgs.msg import String
    rclpy.init()
    n = rclpy.create_node('policy_server_send')
    got = []
    n.create_subscription(String, STATUS_TOPIC, lambda m: got.append(m.data), 5)
    pub = n.create_publisher(String, CMD_TOPIC, 20)
    t0 = time.time()
    while time.time() - t0 < 3.0 and not got:
        rclpy.spin_once(n, timeout_sec=0.1)
    if not got:
        print('policy_server 상태가 안 보임 (안 떠 있거나 ROS_DOMAIN_ID 다름)')
        sys.exit(1)
    if what != 'status':
        for _ in range(3):
            pub.publish(String(data=json.dumps({'cmd': what, 'run': ''})))
            rclpy.spin_once(n, timeout_sec=0.2)
        got.clear()
        t0 = time.time()
        while time.time() - t0 < 2.0 and not got:
            rclpy.spin_once(n, timeout_sec=0.1)
    print(json.dumps(json.loads(got[-1]), ensure_ascii=False, indent=1) if got else '(상태 없음)')
    n.destroy_node()
    rclpy.try_shutdown()


class Server:
    def __init__(self, ws, cfg):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        self.JointState, self.String = JointState, String
        self.ws = ws
        self.cfg = cfg
        self.keepalive_s = float(cfg.get('keepalive_s', 1.5))
        self.wait_inputs_s = float(cfg.get('wait_inputs_s', 10.0))
        self.max_models = int(cfg.get('max_models', 8))
        self.input_grace_s = float(cfg.get('input_grace_s', 1.0))
        self.timing_log = bool(cfg.get('timing_log', True))
        # n_action_steps 를 줄인 모델은 시작 자세(녹화 첫 부분이 거의 정지)에서 다시 보고 또 정지를 예측해 안 움직임
        # → 첫 청크만 이 스텝 수만큼 길게 실행하고 그다음부터 모델의 n_action_steps (0 = 끔)
        self.first_chunk_steps = int(cfg.get('first_chunk_steps', 0))
        self.run_steps = 0
        self.timing_dir = os.path.expanduser(cfg.get('timing_dir', '~/openarm_logs/policy_timing'))
        self.tm, self.tm_info = [], {}
        self.q = queue.Queue()
        self.lock = threading.Lock()
        self.joints = {}          # 이름 → (받은 시각, 값)
        self.models = {}          # realpath → dict(policy, pre, post, prof, device, used)
        self.cams = {}            # realpath(장치) → (OpenCVCamera, (w, h, fps))
        self.state, self.msg, self.run_id, self.model_key = 'idle', '', '', ''
        self.last_run = ''        # 마지막으로 받은 start 의 run (보낸 쪽이 "받았나" 확인용)
        self.last_alive = 0.0

        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('policy_server')
        self.node.create_subscription(JointState, '/joint_states', self._js, 10)
        self.node.create_subscription(String, CMD_TOPIC, lambda m: self.q.put(m.data), 50)
        self.pub = self.node.create_publisher(JointState, COMMAND_OUT, 10)
        self.st_pub = self.node.create_publisher(String, STATUS_TOPIC, 5)
        self.node.create_timer(0.2, self._pub_status)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()
        self.log = self.node.get_logger()

    # ---------- ROS 입력·상태
    def _js(self, m):
        if len(m.name) != len(m.position):
            return
        now = time.monotonic()
        with self.lock:
            for k, v in zip(m.name, m.position):
                self.joints[k] = (now, float(v))

    def _pub_status(self):
        d = {'t': time.time(), 'state': self.state, 'run': self.run_id, 'last_run': self.last_run,
             'model': self.model_key, 'msg': self.msg,
             'loaded': sorted(self.models), 'cams': sorted(self.cams)}
        self.st_pub.publish(self.String(data=json.dumps(d, ensure_ascii=False)))

    def set(self, state, msg=''):
        if (state, msg) != (self.state, self.msg) and msg:
            self.log.info(f'[{state}] {msg}')
        self.state, self.msg = state, msg

    # ---------- 프로필·카메라·모델
    def profile(self, name):
        from openarm_lerobot import config as config_io
        path = os.path.join(self.ws, 'lerobot_profiles', f'{name}.yaml') if name else None
        if path and not os.path.exists(path):
            raise RuntimeError(f'프로필 없음: {path}')
        return config_io.load(path)

    def camera(self, dev, w, h, fps):
        from lerobot.cameras.opencv import OpenCVCamera, OpenCVCameraConfig
        if not os.path.exists(str(dev)):
            raise RuntimeError(f'카메라 장치 없음: {dev} (뽑혔거나 경로 틀림)')
        key = os.path.realpath(str(dev))
        if key in self.cams:
            cam, spec = self.cams[key]
            if spec == (w, h, fps) and cam.is_connected:
                return cam
            self.log.warn(f'카메라 {dev} 설정 다름 {spec} → {(w, h, fps)}: 다시 엶')
            if cam.is_connected:
                cam.disconnect()
            del self.cams[key]
        cam = OpenCVCamera(OpenCVCameraConfig(index_or_path=dev, fps=fps, width=w, height=h, fourcc='MJPG'))
        try:
            cam.connect()
        except (ConnectionError, RuntimeError) as e:
            raise RuntimeError(f'카메라 {dev} 를 열 수 없음 — {e} (다른 프로그램이 쓰는 중?)')
        self.cams[key] = (cam, (w, h, fps))
        self.log.info(f'카메라 열림: {dev} → {key} {w}x{h}@{fps}')
        return cam

    def use_cams(self, prof):
        """이 프로필 카메라만 열어 둠: 필요 없는 건 닫고(대역폭), 없는 건 엶. 같은 장치·설정이면 그대로."""
        want = {os.path.realpath(str(d)) for d in prof['cameras'].values()}
        for key in [k for k in self.cams if k not in want]:
            cam, _ = self.cams.pop(key)
            try:
                if cam.is_connected:
                    cam.disconnect()
                self.log.info(f'카메라 닫음 (지금 모델에 안 씀): {key}')
            except Exception as e:  # noqa: BLE001
                self.log.warn(f'카메라 닫기 실패 {key}: {e}')
        for dev in prof['cameras'].values():
            self.camera(dev, prof['image_width'], prof['image_height'], prof['fps'])

    def release(self):
        for cam, _ in self.cams.values():
            try:
                if cam.is_connected:
                    cam.disconnect()
            except Exception as e:  # noqa: BLE001
                self.log.warn(f'카메라 닫기 실패: {e}')
        self.cams.clear()

    def model_path(self, p):
        p = os.path.expanduser(p)
        if not os.path.isabs(p):
            p = os.path.join(self.ws, p)
        return os.path.realpath(p)

    def get(self, model, prof_name, cams=True):
        """모델(+cams 면 그 프로필 카메라) 준비. 이미 올라가 있으면 그대로."""
        import torch
        from openarm_lerobot.policy import load_policy
        key = self.model_path(model)
        if not os.path.isdir(key):
            raise RuntimeError(f'모델 없음: {key}')
        prof = self.profile(prof_name)
        m = self.models.get(key)
        if m is None or m['prof_name'] != prof_name:
            if len(self.models) >= self.max_models:      # 제일 오래 안 쓴 것 내림
                old = min(self.models, key=lambda k: self.models[k]['used'])
                self.log.info(f'모델 내림 (최대 {self.max_models}): {old}')
                del self.models[old]
                torch.cuda.empty_cache() if torch.cuda.is_available() else None
            device = prof['policy']['device']
            if device == 'cuda' and not torch.cuda.is_available():
                self.log.warn('CUDA 를 쓸 수 없어 cpu 로 추론')
                device = 'cpu'
            self.set('loading', f'모델 올리는 중: {key}')
            t0 = time.time()
            policy, pre, post = load_policy(key, device)
            want = {k.split('observation.images.', 1)[1] for k in policy.config.input_features
                    if k.startswith('observation.images.')}
            have = set(prof['cameras'])
            if want and want != have:
                raise RuntimeError(f'카메라 이름 안 맞음: 모델 {sorted(want)} / 프로필 {prof_name} {sorted(have)}')
            m = dict(policy=policy, pre=pre, post=post, prof=prof, prof_name=prof_name, device=device, used=time.time(),
                     n0=getattr(policy.config, 'n_action_steps', None))
            self.warmup(m)
            self.models[key] = m
            info = ''
            if policy.config.type == 'act':
                info = (f' (chunk {policy.config.chunk_size} 중 {policy.config.n_action_steps} 사용, '
                        f'ensembling {policy.config.temporal_ensemble_coeff})')
            self.log.info(f'모델 올림 {time.time() - t0:.1f}s: {key} [{prof_name or "lerobot.yaml"}, {prof["arm"]}, {device}]{info}')
        if cams:
            self.use_cams(prof)
        m['used'] = time.time()
        return key, m

    def warmup(self, m):
        """가짜 입력(0)으로 몇 번 추론 → CUDA 초기화·메모리 할당을 미리 (첫 실행 때 0.5 s 넘게 멈칫하던 것)"""
        import numpy as np
        import torch
        from lerobot.common.control_utils import predict_action
        prof = m['prof']
        obs = {'observation.state': np.zeros(8, dtype=np.float32)}
        for cname in prof['cameras']:
            obs[f'observation.images.{cname}'] = np.zeros((prof['image_height'], prof['image_width'], 3), dtype=np.uint8)
        t0 = time.time()
        try:
            for _ in range(3):
                predict_action(obs, m['policy'], torch.device(m['device']), m['pre'], m['post'],
                               use_amp=False, task=prof['dataset']['task'], robot_type=prof['robot_type'])
            self.log.info(f'  예열 {time.time() - t0:.2f}s')
        except Exception as e:  # noqa: BLE001
            self.log.warn(f'  예열 실패 (실행엔 지장 없을 수 있음): {e}')
        finally:
            m['policy'].reset()
            m['pre'].reset()
            m['post'].reset()

    def snapshot(self, m):
        """교안 snapshot 과 같음: 관절(그 팔 8개)+카메라, 하나라도 없거나 오래되면 (None, 이유)."""
        import numpy as np
        from openarm_lerobot.features import ros_joint_names
        prof = m['prof']
        names = ros_joint_names(prof['arm'])
        now = time.monotonic()
        with self.lock:
            js = [self.joints.get(k) for k in names]
        if any(j is None for j in js):
            return None, '아직 받지 못한 topic — /joint_states'
        age = now - min(j[0] for j in js)
        if age > MAX_AGE:
            return None, f'{age:.1f} s 동안 끊긴 topic — /joint_states'
        vals = {'state': np.array([j[1] for j in js], dtype=np.float32)}
        for cname, dev in prof['cameras'].items():
            cam = self.cams.get(os.path.realpath(str(dev)), (None,))[0]
            if cam is None:
                return None, f'카메라 {cname} 안 열림'
            try:
                vals[cname] = cam.read_latest(max_age_ms=int(MAX_AGE * 1000))
            except (TimeoutError, RuntimeError) as e:
                return None, f'카메라 {cname} — {e}'
        return vals, None

    def publish(self, arm, values):
        from openarm_lerobot.features import ros_joint_names
        msg = self.JointState()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name = list(ros_joint_names(arm))
        msg.position = [float(v) for v in values]
        self.pub.publish(msg)

    # ---------- 명령
    def handle(self, raw, cur):
        """cur = 실행 중이면 (key, m, task) 아니면 None. 새 cur 돌려줌."""
        try:
            c = json.loads(raw)
        except ValueError:
            self.log.warn(f'명령 JSON 아님: {raw!r}')
            return cur
        cmd = c.get('cmd', '')
        if cmd == 'alive':
            if c.get('run') == self.run_id:
                self.last_alive = time.monotonic()
            return cur
        if cmd == 'stop':
            if cur and c.get('run', '') in ('', self.run_id):
                self.set('idle', f'멈춤 (요청, run {self.run_id})')
                self.run_id = ''
                return None
            return cur
        if cmd == 'start' and c.get('run') and c.get('run') == self.last_run:
            return cur                                   # 같은 start 가 다시 온 것 (보낸 쪽 재전송)
        if cur and cmd in ('load', 'start', 'release', 'unload'):
            if cmd == 'start':
                self.last_run = c.get('run', '')
                self.msg = f'실행 중이라 거부: 지금 run {self.run_id} (먼저 stop)'
            self.log.warn(f'실행 중이라 무시: {cmd} (지금 run {self.run_id}, 먼저 stop)')
            return cur
        try:
            if cmd == 'release':
                self.release()
                self.set('idle', '카메라 전부 닫음 (다음 start 때 다시 엶)')
            elif cmd == 'unload':
                self.models.clear()
                self.set('idle', '모델 전부 내림')
            elif cmd == 'load':
                key, _ = self.get(c['model'], c.get('profile', ''))
                self.set('idle', f'준비됨: {key}')
            elif cmd == 'start':
                self.last_run = self.run_id = c.get('run', '')
                key, m = self.get(c['model'], c.get('profile', ''))
                self.model_key = key
                self.last_alive = time.monotonic()
                self.set('waiting', f'입력 기다림 (최대 {self.wait_inputs_s:.0f}s)')
                t0 = time.monotonic()
                while True:
                    _, reason = self.snapshot(m)
                    if not reason:
                        break
                    if time.monotonic() - t0 > self.wait_inputs_s:
                        self.set('idle', f'실행할 수 없음 — {reason}')
                        self.run_id = ''
                        return None
                    if self._stop_requested():
                        self.set('idle', '시작 전 멈춤 요청')
                        self.run_id = ''
                        return None
                    time.sleep(0.05)
                pc = m['policy'].config
                n0 = m.get('n0')
                first = int(c.get('first_chunk_steps', self.first_chunk_steps) or 0)
                boost = (pc.type == 'act' and n0 and getattr(pc, 'temporal_ensemble_coeff', None) is None
                         and first > n0)
                if n0:
                    pc.n_action_steps = min(first, pc.chunk_size) if boost else n0   # reset 전에 (큐 maxlen)
                m['boost'] = bool(boost)
                self.run_steps = 0
                m['policy'].reset()
                m['pre'].reset()
                m['post'].reset()
                if boost:
                    self.log.info(f'첫 청크 {pc.n_action_steps} 스텝 실행 뒤 n_action_steps {n0}')
                self.set('running', f'실행 중: {key} (run {self.run_id}, {time.monotonic() - t0:.1f}s 기다림)')
                return (key, m, c.get('task') or m['prof']['dataset']['task'])
            else:
                self.log.warn(f'모르는 명령: {cmd}')
        except Exception as e:  # noqa: BLE001
            self.run_id = ''
            self.set('idle', f'실패: {e}')
        return None

    def _stop_requested(self):
        """start 기다리는 중에 온 명령 중 stop 만 확인 (나머지는 다시 넣음)."""
        keep, stop = [], False
        while True:
            try:
                raw = self.q.get_nowait()
            except queue.Empty:
                break
            try:
                c = json.loads(raw)
            except ValueError:
                continue
            if c.get('cmd') == 'stop' and c.get('run', '') in ('', self.run_id):
                stop = True
            elif c.get('cmd') == 'alive':
                if c.get('run') == self.run_id:
                    self.last_alive = time.monotonic()
            else:
                keep.append(raw)
        for r in keep:
            self.q.put(r)
        return stop

    def preload(self):
        """모델만 올려 둠 (카메라는 start 때 그 모델 것만). 첫 번째 것의 카메라는 미리 열어 둠."""
        first = None
        for item in self.cfg.get('preload') or []:
            model, prof = item.get('model', ''), item.get('profile', '')
            if not os.path.isdir(self.model_path(model)):
                self.log.info(f'preload 건너뜀 (모델 없음): {model}')
                continue
            try:
                self.get(model, prof, cams=False)
                first = first or self.models[self.model_path(model)]['prof']
            except Exception as e:  # noqa: BLE001
                self.log.warn(f'preload 실패 {model} [{prof}]: {e}')
        if first:
            try:
                self.use_cams(first)
            except Exception as e:  # noqa: BLE001
                self.log.warn(f'카메라 미리 열기 실패: {e}')
        self.set('idle', f'준비됨: 모델 {len(self.models)}개, 카메라 {len(self.cams)}개')

    def loop(self, stop):
        import torch
        from lerobot.common.control_utils import predict_action
        self.preload()
        cur = None
        stale, n_skip, reason_last = None, 0, ''
        t_last, a_last = None, None
        period = 1.0 / 30
        nxt = time.monotonic()
        while not stop:
            while True:
                try:
                    raw = self.q.get_nowait()
                except queue.Empty:
                    break
                prev = cur
                cur = self.handle(raw, cur)
                if cur and cur is not prev:              # 새 실행 시작
                    period = 1.0 / float(cur[1]['prof']['fps'])
                    nxt = time.monotonic()
                    stale, n_skip = None, 0
                    self._tm_begin(cur[0], cur[1])
                    t_last, a_last = None, None
            if cur is None and self.tm:                  # 실행이 끝남 (멈춤·끊김·alive 끊김 모두)
                self._tm_flush()
            if cur:
                key, m, task = cur
                if time.monotonic() - self.last_alive > self.keepalive_s:
                    self.set('idle', f'멈춤: 보낸 쪽 alive 끊김 {self.keepalive_s:.1f}s (run {self.run_id})')
                    self.run_id, cur = '', None
                    continue
                t_s = time.monotonic()
                vals, reason = self.snapshot(m)
                now = time.monotonic()
                if reason:
                    stale, reason_last = stale or now, reason
                    if now - stale > self.input_grace_s:
                        self.set('idle', f'입력이 {now - stale:.1f}s 끊겨 멈춤 — {reason}')
                        self.run_id, cur, stale = '', None, None
                    else:
                        n_skip += 1
                        time.sleep(0.005)
                    continue
                if stale:
                    self.log.warn(f'입력 {now - stale:.2f}s 끊겼다 돌아옴 ({reason_last}) → 계속 (건너뛴 주기 {n_skip})')
                stale, n_skip = None, 0
                reason_last = ''
                obs = {'observation.state': vals['state']}
                for cname in m['prof']['cameras']:
                    obs[f'observation.images.{cname}'] = vals[cname]
                pol = m['policy']
                aq = getattr(pol, '_action_queue', None)
                new_chunk = getattr(pol, 'temporal_ensembler', None) is not None \
                    or getattr(pol.config, 'temporal_ensemble_coeff', None) is not None \
                    or (aq is not None and len(aq) == 0)
                t_p = time.monotonic()
                action = predict_action(obs, m['policy'], torch.device(m['device']), m['pre'], m['post'],
                                        use_amp=False, task=task, robot_type=m['prof']['robot_type'])
                act = action.squeeze(0).cpu().numpy()            # GPU 작업이 끝날 때까지 포함해서 잼
                t_a = time.monotonic()
                dt = t_a - t_p
                if dt > 0.15:
                    self.log.warn(f'추론 느림 {dt * 1000:.0f} ms')
                self.publish(m['prof']['arm'], act)
                t_e = time.monotonic()
                self.run_steps += 1
                if m.get('boost') and aq is not None and len(aq) == 0 and self.run_steps > 1:
                    pol.config.n_action_steps = m['n0']          # 첫 청크 다 씀 → 다음 청크부터 원래 n
                    m['boost'] = False
                if self.timing_log and self.tm_info:
                    step = (t_e - t_last) * 1000 if t_last else 0.0
                    # 직전 명령과의 관절 변화 (그리퍼 뺀 7개 중 최대, deg) — 청크가 바뀔 때 튐 크기
                    jump = float(max(abs(float(x) - float(y)) for x, y in zip(act[:7], a_last[:7]))) * 57.2958 \
                        if a_last is not None else 0.0
                    self.tm.append((t_e - self.tm_info['t0m'], (t_p - t_s) * 1000,
                                    dt * 1000, (t_e - t_a) * 1000, step, int(bool(new_chunk)), jump))
                    t_last, a_last = t_e, list(act)
                nxt += period
                d = nxt - time.monotonic()
                if d > 0:
                    time.sleep(d)
                else:
                    nxt = time.monotonic()
            else:
                time.sleep(0.02)

    # ---------- 추론 시간 기록
    def _tm_begin(self, key, m):
        self._tm_flush()
        c = m['policy'].config
        self.tm_info = dict(run=self.run_id or 'run', model=key, type=c.type,
                            chunk=getattr(c, 'chunk_size', ''), n_steps=m.get('n0') or getattr(c, 'n_action_steps', ''),
                            first=getattr(c, 'n_action_steps', '') if m.get('boost') else 0,
                            te=getattr(c, 'temporal_ensemble_coeff', None),
                            period_ms=1000.0 / float(m['prof']['fps']), t0=time.time(), t0m=time.monotonic())
        self.tm = []

    def _tm_flush(self):
        """지금까지 모은 스텝 기록을 CSV 로 쓰고 요약 로그. 실행이 끝날 때마다 부름."""
        rows, info = self.tm, self.tm_info
        self.tm, self.tm_info = [], {}
        if not self.timing_log or not rows or not info:
            return
        try:
            import numpy as np
            os.makedirs(self.timing_dir, exist_ok=True)
            mname = os.path.basename(os.path.dirname(os.path.dirname(os.path.dirname(info['model'])))) \
                or os.path.basename(info['model'])
            tag = os.path.basename(info['model'])                    # pretrained_model / _te / _n20 …
            stamp = time.strftime('%m%d_%H%M%S', time.localtime(info['t0']))
            run = ''.join(ch if ch.isalnum() or ch in '-_' else '_' for ch in str(info['run']))[:40]
            path = os.path.join(self.timing_dir, f'{stamp}_{mname}_{tag}_{run}.csv')
            with open(path, 'w') as f:
                f.write(f"# model={info['model']} type={info['type']} chunk={info['chunk']} "
                        f"n_action_steps={info['n_steps']} te={info['te']} first_chunk={info['first']} period_ms={info['period_ms']:.1f}\n")
                f.write('t_s,snap_ms,infer_ms,pub_ms,step_ms,new_chunk,jump_deg\n')
                for r in rows:
                    f.write('%.3f,%.2f,%.2f,%.2f,%.2f,%d,%.3f\n' % r)
            a = np.array([r[1:5] for r in rows])
            inf, step = a[:, 1], a[1:, 3] if len(a) > 1 else a[:, 3]
            ch = np.array([r[2] for r in rows if r[5]])
            jb = np.array([r[6] for r in rows[1:] if r[5]])        # 새 청크 스텝의 변화
            jn = np.array([r[6] for r in rows[1:] if not r[5]])    # 보통 스텝의 변화
            over = float((step > info['period_ms'] * 1.1).mean() * 100) if len(step) else 0.0
            self.log.info(
                f"[타이밍] {mname}/{tag} n_steps {info['n_steps']} te {info['te']}"
                + (f" 첫 청크 {info['first']}" if info['first'] else '') + f": 스텝 {len(rows)}, "
                f"추론 중앙 {np.median(inf):.1f} / p95 {np.percentile(inf, 95):.1f} / 최대 {inf.max():.1f} ms, "
                f"새 청크 {len(ch)}번" + (f" 중앙 {np.median(ch):.1f} ms" if len(ch) else '') +
                (f", 튐(청크 경계) 중앙 {np.median(jb):.2f}° 최대 {jb.max():.2f}°" if len(jb) else '') +
                (f" / 보통 스텝 중앙 {np.median(jn):.2f}°" if len(jn) else '') +
                f", 주기 중앙 {np.median(step):.1f} ms, {info['period_ms']:.0f} ms 넘긴 주기 {over:.1f}% → {path}")
        except Exception as e:  # noqa: BLE001
            self.log.warn(f'타이밍 기록 실패: {e}')

    def close(self):
        self._tm_flush()
        self.release()
        self.ex.shutdown()
        self.th.join(timeout=2.0)
        self.node.destroy_node()
        import rclpy
        rclpy.try_shutdown()


def main():
    a = ap.parse_args()
    if a.send:
        send_only(a.send)
        return
    ws = os.path.expanduser(a.ws)
    cfgp = os.path.expanduser(a.config)
    cfg = {}
    if os.path.exists(cfgp):
        cfg = yaml.safe_load(open(cfgp)) or {}
    else:
        print(f'설정 {cfgp} 없음 → preload 없이 (처음 쓰일 때 올림)')
    import signal
    stop = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.append(True))
    s = Server(ws, cfg)
    try:
        s.loop(stop)
    finally:
        s.close()


if __name__ == '__main__':
    main()
