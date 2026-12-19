#!/usr/bin/env python3
"""모방학습 정책 노드 (D40): RunPolicy 액션 서버 /policy/run. 임무 노드가 "잡아"/"넣어" 하고 부름.

  [노트북, il_ros venv] (robot 이 켜진 뒤, 빈 터미널)
  source ~/venvs/il_ros/bin/activate
  export PYTHONPATH=~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm:$PYTHONPATH
  python3 mobile_robot_arm/scripts/il_policy_node.py --slot2 ~/il_models/grasp_v1_good [--slot1 <1번 칸 모델>]

- 칸마다 다른 모델 (D39). 켤 때 전부 읽고 한 번씩 미리 돌려 둠 (첫 추론이 몇 초 걸리는 것 방지).
- 도는 동안 팔은 이 노드만 움직임: arm_node 에서 /arm/lend 로 빌리고, 0.2초마다 /arm/lend_alive. 끝나면 돌려줌.
  이 노드가 죽으면 2초 뒤 arm_node 가 거둬 감 (팔은 마지막 목표에서 힘 유지).
- "멈춰"(/robot/stop_lock) 또는 액션 취소 → 그 자리에서 힘 유지.
- 기록 (판단은 안 함, '잡았나' 기준을 정하려고 12-09): 잡을 때마다 ~/robot_logs/<날짜>/il_grasp.jsonl 에 한 줄,
  쥔 뒤·들어 올린 뒤 위·손목 사진은 il_grasp_img/ (그리퍼 카메라로 '잡았나'를 볼 수 있는지 정하려고)
  = 칸 위·쥐기 시작·쥐고 1초 뒤·들어 올린 뒤의 그리퍼 위치·모터 전류(부하)·관절 자세. 빈손 시험은 칸을 비워 두고 돌리면 됨.
- 카메라 넘겨주기 (D41, USB 허브 하나에 영상 2대까지): 위·손목 카메라는 미션이 집는 동안(/mission/state = PICK)만 켬.
  켜기 전에 /policy/camera_on=true → 손 카메라(robot)가 장치를 놓음. 잡기가 끝나거나 PICK 이 끝나면 끄고 false → 손 카메라 다시 엶.
  켠 뒤 노출이 자리 잡을 때까지(밝기가 0.5초 동안 거의 안 변함) 기다렸다가 정책 시작. 안 되면 팔을 움직이지 않고 error.
- 팔·카메라·속도 제한은 녹화·시험(il_record_ros, il_run_ros)과 같은 코드. robot 은 arm_teleop:=true 로 켜야 녹화 때와 같은 모터 설정.
"""
import argparse
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import il_grasp as G  # noqa: E402
import il_record_ros as R  # noqa: E402
from il_common import Cameras  # noqa: E402
from il_run_ros import load_policy  # noqa: E402

from mobile_robot_arm import arm_core as core  # noqa: E402
from mobile_robot_arm import il_core as c  # noqa: E402
from mobile_robot_arm.joint_units import lerobot_to_rad  # noqa: E402

ALIVE_SEC = 1.0         # 제어 루프·팔 움직임이 이 안에 멈춤 검사를 했으면 '살아 있음' (GPU 가 바빠 추론이 늦을 때 여유, arm_node 는 2초)
TOOL_KO = {'hammer': '망치', 'driver': '드라이버', 'axe': '도끼', 'wrench': '스패너'}
NAME_KO = {'grasp': '잡기', 'place': '내려놓기', 'retreat': '정리(열고 칸 위로)', 'receive': '받기(공구 보기)', 'check': '쥐었나 확인'}
CAM_STATES = ('PICK', 'RECEIVE', 'GRIP')   # 이 미션 상태 동안 위·손목 카메라를 켜 둠 (넣어줘 받기 포함, D55)
RECEIVE_HOLD = 1.0                         # 손목 카메라가 공구를 이만큼 계속 보면 '들어왔다' (손이 스쳐 지나가는 것과 구분)


def say(icon, text):
    """robot 화면과 같은 모양: '14:11:15  🧠 …' 한 줄."""
    print(f'{time.strftime("%H:%M:%S")}  {icon} {text}', flush=True)


P3_TOL = 5 * c.U        # 시작 자세가 칸 위(p3)에서 이보다 멀면 정책을 돌리지 않음 (다른 칸·경로 번호 착오 방지)


class PolicyServer:
    def __init__(self, models, device, grip_open, speed=1.0, empty_ref='', stall_stacks=False, slot_speed=None, slot_blend=None,
                 top_ref='', debug=True, ros_threads=2, executor='cpp'):
        import rclpy
        from rclpy.action import ActionServer, CancelResponse, GoalResponse
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.executors import MultiThreadedExecutor
        from std_msgs.msg import Bool
        from std_srvs.srv import SetBool
        from mobile_robot_interfaces.action import RunPolicy

        c.GRIP_OPEN = grip_open
        self.speed = speed
        self.slot_speed = {s: v for s, v in (slot_speed or {}).items() if v}   # 칸마다 재생 배속 (없으면 --speed, D52)
        self.slot_blend = {s: v for s, v in (slot_blend or {}).items() if v}   # 칸마다 시간 앙상블 계수 (없으면 끔, D52)
        self.empty_ref = self.load_ref(empty_ref)    # 손목 카메라 빈손 기준 사진 (D46). 없으면 빈손 판단 안 함
        self.top_ref = self.load_top_ref(top_ref)    # 위 카메라 정답 사진 (12-10). 없으면 어긋남 확인 안 함
        # debug (12-10, 업계에서 흔한 이름): True = 개발·시험용 진단 기록 전부 / False = 시연용, 잡는 루프 밖의 진단은 끔.
        # 안전 동작(멈춤 세기·정책 비우기·빈손 판단·깊이·위 카메라 확인)은 둘 다 같음. 다른 것은 기록뿐.
        self.debug = debug
        say('⚙️', f'ROS 스레드 {max(2, int(ros_threads))}개, GIL 차례 {sys.getswitchinterval() * 1000:.1f}ms')
        say('⚙️', '모드: 디버그 (진단 기록 전부: 관절·멈춤 원인·사진·전류)' if debug
            else '모드: 시연 (진단 기록 끔: 관절·멈춤 원인·사진·전류. 안전 동작은 같음)')
        self.top_last = None
        self.RunPolicy, self.Bool, self.SetBool = RunPolicy, Bool, SetBool
        self.arm = R.Arm()                            # rclpy.init + 관절 읽기·움직이기 (녹화와 같은 코드, 따로 도는 실행기)
        self.arm.ready(leader=False)
        self.cams, self.cam_lock = None, threading.Lock()
        self.models, self.q_grasp, self.busy = {}, {}, False
        self.cam_on = None                                   # 카메라를 켜 둔 이유 표시 (켤 때 publish 하려고 노드보다 먼저 준비)

        self.node = rclpy.create_node('il_policy')
        from rclpy.qos import DurabilityPolicy, QoSProfile
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_cam = self.node.create_publisher(Bool, '/policy/camera_on', latched)
        self.cams_open('켤 때 모델 미리 돌리기')
        for key, path in models.items():                    # key = 칸 번호(1·2) 또는 (칸, 공구) (12-19: 3번 칸은 공구별)
            slot = key[0] if isinstance(key, tuple) else key
            say('📦', f'{label(key)} 모델 읽는 중: {path}')
            self.models[key] = load_policy(path, device, self.slot_blend.get(slot, 0.0)) + (path,)
            say('⚙️', f'{label(key)}: 재생 {self.slot_speed.get(slot, self.speed):.2f}배, '
                      + (f'시간 앙상블 {self.slot_blend[slot]}' if slot in self.slot_blend else '앙상블 끔 (chunk 15개씩)'))
            self.warm(key)
        self.top_check('켤 때')                      # 정책을 쓰기 전에 위 카메라가 녹화 때 자리인지 (경고·기록만, 팔 안 움직임)
        self.cams_close('미리 돌리기 끝')
        # 기록용 전류는 계속 받지 않고 기록하는 순간에만 한 번 (12-09 실기: 초당 수백 번 오는 토픽을 계속 풀면 추론이 1/7 로 느려짐)
        self.rec_node = rclpy.create_node('il_policy_rec')  # 실행기에 안 넣음: 기록할 때만 spin_once 로 최신 한 장
        from control_msgs.msg import DynamicJointState
        from mobile_robot_arm import topics
        self.dyn_last = None
        self.rec_node.create_subscription(DynamicJointState, topics.DYNAMIC_JOINT_STATES,
                                          lambda m: setattr(self, 'dyn_last', m), 1)   # 깊이 1 = 가장 최근 것만
        cb = ReentrantCallbackGroup()
        self.cli_lend = self.node.create_client(SetBool, '/arm/lend', callback_group=cb)
        self.pub_alive = self.node.create_publisher(Bool, '/arm/lend_alive', 10)
        self.stop_lock = False
        self.arm_state, self.loop_t = '', 0.0
        self.create_arm_state_sub(cb)
        # command_node·mission_node 가 latched 로 냄 → 켤 때 지금 값
        self.node.create_subscription(Bool, '/robot/stop_lock', self.on_stop, latched, callback_group=cb)
        from std_msgs.msg import String
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        self.mission = ''
        # 멈춤 원인 기록용 (12-09): 음성 인식이 받아 적는 중인가, 파이썬 GC 가 돌았나
        self.voice_busy, self.voice_t = False, 0.0
        self.stack_f = None                              # 멈춘 순간 스레드 위치 (watch)
        self.stall_stacks = stall_stacks                 # 기본 끔: 16:32 실기에서 정책 노드가 Segmentation fault (D47, 이것 의심)
        self.node.create_subscription(Bool, '/voice/busy', self.on_voice_busy, 10, callback_group=cb)
        import gc
        self.gc_log, self.gc_t0 = [], 0.0
        gc.callbacks.append(self.on_gc)
        # 미션 상태는 한 줄로 순서대로 (여러 스레드가 동시에 받으면 늦게 처리된 CHECK 가 PICK 을 덮어써 카메라를 껐다 켰음, 12-09)
        self.node.create_subscription(String, '/mission/state', self.on_mission, latched,
                                      callback_group=MutuallyExclusiveCallbackGroup())
        # 실행 방식 (12-10, C++ 전환 ②): py = 지금처럼 이 노드가 45 Hz 로 팔에 보냄 / cpp = 추론만 하고 C++ policy_executor 가 보냄
        self.exec_mode, self.cpp = executor, None
        if executor == 'cpp':
            from il_exec_ros import CppExecutor
            self.cpp = CppExecutor(self.node, cb)
            say('⚙️', '실행: C++ policy_executor (파이썬은 추론·묶음 보내기만)')
        else:
            say('⚙️', '실행: 파이썬 (이 노드가 팔에 보냄)')
        ActionServer(self.node, RunPolicy, '/policy/run', execute_callback=self.execute,
                     goal_callback=lambda g: GoalResponse.ACCEPT, cancel_callback=lambda g: CancelResponse.ACCEPT,
                     callback_group=cb)
        # 실행기 스레드 (12-10 D69): 4 → 2. py-spy 로 보니 실행기가 잡기 루프보다 GIL 을 5배 오래 쥠 (D68).
        # 2개면 잡기(execute) 하나 + 나머지(멈춰·팔 상태·빌리기 응답·목표 받기) 하나. 두 번째 목표는 시작하자마자 busy 로 돌려보냄
        self.ex = MultiThreadedExecutor(num_threads=max(2, int(ros_threads)))
        self.ex.add_node(self.node)
        say('✅', f'정책 노드 준비됨: {", ".join(label(k) for k in sorted(self.models, key=lambda k: (k, "") if isinstance(k, int) else k))}, 재생 {self.speed:.2f}배, 들기 {G.LIFT_VEL} rad/s '
                  f'(미션이 부르면 잡음, 끄기: Ctrl+C)')

    def on_stop(self, m):
        self.stop_lock = bool(m.data)

    # ---------- 멈춤 원인 기록 (12-09) ----------
    def on_voice_busy(self, m):
        self.voice_busy = bool(m.data)
        self.voice_t = time.time()

    def on_gc(self, phase, info):
        if phase == 'start':
            self.gc_t0 = time.time()
        else:
            self.gc_log = [(t, d) for t, d in self.gc_log if time.time() - t < 5.0] + [(time.time(), time.time() - self.gc_t0)]

    def watch_tool(self, name, timeout, gh):
        """손목 카메라로 집게 사이에 공구가 있나 (D46 과 같은 기준 사진 비교). 팔은 안 움직임.
        receive: 공구를 RECEIVE_HOLD 초 계속 보면 ok, timeout 이면 'timeout', 멈춰면 'stopped'.
        check: 지금 세 장(0.1초 간격) 가운데 값으로 쥠 = ok / 빈손 = 'empty'."""
        if self.empty_ref is None:
            return 'no_model', '빈손 기준 사진 없음 (--empty-ref)'
        self.busy = True
        try:
            if not self.cams_open('넣어줘 받기' if name == 'receive' else '쥐었나 확인'):
                return 'error', '위·손목 카메라를 못 켬'
            # 닮음 점수는 평균·크기를 맞춰 밝기에 덜 민감 → 노출을 오래 기다리지 않음 (12-09 18:01: 켜기 2초 + 4초 기다림, D56)
            G.wait_stable(self.cams.read, min_sec=max(0.0, 0.3 - (time.time() - self.cams_t)), max_sec=1.0)
            if name == 'check':
                s = []
                for _ in range(3):
                    s.append(G.empty_score(self.cams.read()['wrist'], self.empty_ref))
                    time.sleep(0.1)
                v = sorted(s)[1]
                say('👀', f'쥐었나 확인: 닮음 {v:.2f} → {"빈손" if v >= G.EMPTY_SIM else "쥠"}')
                return ('ok' if v < G.EMPTY_SIM else 'empty'), f'닮음 {v:.2f}'
            t0, since = time.time(), None
            say('👀', f'손목 카메라로 공구를 기다림 ({timeout:.0f}초)')
            while True:
                if gh.is_cancel_requested or self.stop_lock:
                    return 'stopped', '멈춤'
                try:
                    v = G.empty_score(self.cams.read()['wrist'], self.empty_ref)
                except RuntimeError:
                    v = 1.0                                  # 화면이 끊기면 '없음'으로 (닫지 않는 쪽)
                if v < G.EMPTY_SIM:
                    since = since or time.time()
                    if time.time() - since >= RECEIVE_HOLD:
                        say('👀', f'공구가 들어옴: 닮음 {v:.2f} ({RECEIVE_HOLD:.0f}초 계속)')
                        return 'ok', f'닮음 {v:.2f}'
                else:
                    since = None
                if time.time() - t0 > timeout:
                    return 'timeout', f'{timeout:.0f}초 동안 공구가 안 들어옴'
                time.sleep(0.1)
        finally:
            self.busy = False
            if self.mission not in CAM_STATES:
                threading.Thread(target=self.cams_close, args=('넣어줘 끝',), daemon=True).start()

    def grip_point(self, slot):
        """pick_slot<N> 에서 grip='close' 로 찍어 둔 점 = 처음 만든 좌표의 쥐는 자세 [rad]. 없으면 None."""
        try:
            for w in core.load().get(f'pick_slot{slot}', []):
                if w.get('grip') == 'close':
                    return c.to_rad(w['q'])
        except Exception:
            pass
        return None

    def load_ref(self, path):
        path = os.path.expanduser(path or '')
        if not path or not os.path.exists(path):
            say('⚠️', f'빈손 기준 사진 없음 ({path or "-"}) → 손목 카메라 빈손 판단 안 함')
            return None
        import cv2
        img = cv2.imread(path)
        if img is None:
            say('⚠️', f'빈손 기준 사진을 못 읽음: {path} → 빈손 판단 안 함')
            return None
        say('📷', f'빈손 기준 사진: {path} (닮음 {G.EMPTY_SIM} 이상 = 빈손)')
        return cv2.cvtColor(img, cv2.COLOR_BGR2RGB)

    def load_top_ref(self, path):
        path = os.path.expanduser(path or '')
        import cv2
        img = cv2.imread(path) if path and os.path.exists(path) else None
        if img is None:
            say('⚠️', f'위 카메라 정답 사진 없음 ({path or "-"}) → 카메라 어긋남 확인 안 함 (il_cam.py 에서 s 로 찍기)')
            return None
        say('📷', f'위 카메라 정답 사진: {path} ({G.TOP_WARN_PX:.0f}px 넘게 밀리면 경고)')
        return cv2.cvtColor(img, cv2.COLOR_BGR2RGB)

    def top_check(self, when):
        """위 카메라가 정답 사진과 몇 px 밀렸나 (12-10). 경고·기록만 (기준은 실기 기록으로 정함). 실패해도 None, 팔과 무관."""
        if self.top_ref is None or self.cams is None:
            return None
        try:
            dx, dy, d, resp = G.top_shift(self.cams.read()['top'], self.top_ref)
        except Exception as e:
            say('⚠️', f'위 카메라 어긋남 확인 못 함 ({when}): {e}')
            return None
        bad = d > G.TOP_WARN_PX
        say('⚠️' if bad else '📐', f'위 카메라 정답 사진과 {d:.0f}px 어긋남 ({when}, 좌우 {dx:+.0f} 위아래 {dy:+.0f}, 믿음 {resp:.2f})'
                                  + (' → il_cam.py 로 맞춘 뒤 다시 켜기 권장' if bad else ''))
        self.top_last = {'dx': dx, 'dy': dy, 'dist': d, 'resp': resp, 'when': when}
        return self.top_last

    def empty_check(self):
        """쥔 뒤(들기 전) 손목 카메라: (빈손인가, 닮음 점수)."""
        score = G.empty_score(self.cams.read()['wrist'], self.empty_ref)
        say('👀', f'손목 카메라 빈손 확인: 닮음 {score:.2f} → {"빈손" if score >= G.EMPTY_SIM else "쥠"}')
        return score >= G.EMPTY_SIM, round(score, 3)

    def watch(self, on):
        """잡는 루프가 0.3초 넘게 안 돌면 그 순간 모든 스레드가 어디서 멈췄는지 파일로 (D44).
        faulthandler 는 C 쪽 타이머라 파이썬 전체가 멈춰도(GIL) 찍힘. 루프가 돌 때마다 다시 맞춤 = 안 멈추면 아무것도 안 씀."""
        import faulthandler
        if not on:
            faulthandler.cancel_dump_traceback_later()
            return
        self.stack_mark()
        faulthandler.dump_traceback_later(0.3, repeat=False, file=self.stack_f)

    def stack_mark(self, text=''):
        """il_stall_stacks.log 를 열고 (처음 한 번) 구분 줄을 씀: 어느 잡기·어느 멈춤의 스택인지."""
        if self.stack_f is None:
            d = os.path.expanduser(f'~/robot_logs/{time.strftime("%Y%m%d")}')
            os.makedirs(d, exist_ok=True)
            self.stack_f = open(os.path.join(d, 'il_stall_stacks.log'), 'a')
        if text:
            self.stack_f.write(f'{time.strftime("%H:%M:%S")} {text}\n')
            self.stack_f.flush()

    def stall_info(self, kind, sec):
        """멈춘 순간의 상황 (팔·정책을 붙잡지 않게 빨리 읽는 것만 여기서, GPU 는 따로 스레드)."""
        now = time.time()

        def read(path):
            try:
                return open(path).read().strip()
            except OSError:
                return ''
        info = {'t': round(now, 3), 'kind': kind, 'sec': round(sec, 3),
                'voice_busy': self.voice_busy or (now - self.voice_t < sec + 0.2 and self.voice_t > 0),
                'gc_ms_2s': round(sum(d for t, d in self.gc_log if now - t < 2.0) * 1000, 1),
                'loadavg': read('/proc/loadavg').split()[:3],
                'cpu_psi': read('/proc/pressure/cpu').splitlines()[:1],
                'mem_psi': read('/proc/pressure/memory').splitlines()[:1]}

        def gpu():
            import subprocess
            try:
                q = subprocess.run(['nvidia-smi', '--query-gpu=utilization.gpu,memory.used,memory.total,pstate,clocks.gr,clocks.max.gr',
                                    '--format=csv,noheader,nounits'], capture_output=True, text=True, timeout=2)
                a = subprocess.run(['nvidia-smi', '--query-compute-apps=pid,process_name,used_memory',
                                    '--format=csv,noheader,nounits'], capture_output=True, text=True, timeout=2)
                info['gpu'] = q.stdout.strip()
                info['gpu_apps'] = [l.strip() for l in a.stdout.splitlines() if l.strip()]
            except Exception as e:
                info['gpu'] = repr(e)
        threading.Thread(target=gpu, daemon=True).start()
        return info

    # ---------- 카메라 넘겨주기 (D41) ----------
    def cams_open(self, why=''):
        """손 카메라에 놓으라고 알리고 → 잠깐 뒤 위·손목 카메라 열기. 이미 열려 있으면 그대로."""
        with self.cam_lock:
            if self.cams is not None:
                return True
            self.pub_cam.publish(self.Bool(data=True))
            time.sleep(0.5)                                  # 손 카메라가 장치를 놓을 시간
            try:
                self.cams = Cameras()
            except (SystemExit, Exception) as e:
                say('❌', f'위·손목 카메라 열기 실패: {e}')
                self.pub_cam.publish(self.Bool(data=False))
                return False
            self.cams_t = time.time()
            say('📷', f'위·손목 카메라 켬 (손 카메라는 놓음) ← {why}')
            return True

    def cams_close(self, why=''):
        with self.cam_lock:
            if self.cams is None:
                return
            self.cams.close()
            self.cams = None
            self.pub_cam.publish(self.Bool(data=False))      # 손 카메라 다시 열어도 됨
            say('📷', f'위·손목 카메라 끔 (손 카메라에 넘김) ← {why}')

    def on_mission(self, m):
        """집기(PICK) 시작 → 미리 켬 (팔이 칸 위로 가는 몇 초 동안 노출이 자리 잡게). PICK 이 끝나면 끔."""
        prev, self.mission = self.mission, m.data
        if prev != m.data:
            say('🔄', f'미션 상태 {prev or "-"} → {m.data}')
        if m.data in ('PICK', 'RECEIVE') and prev not in CAM_STATES:   # 넣어줘: 팔을 내미는 동안 미리 켬 (D56)
            threading.Thread(target=self.cams_open, args=(f'미션 {prev}→{m.data}',), daemon=True).start()
        elif m.data not in CAM_STATES and prev in CAM_STATES and not self.busy:
            threading.Thread(target=self.cams_close, args=(f'미션 PICK→{m.data}',), daemon=True).start()

    def create_arm_state_sub(self, cb):
        from std_msgs.msg import String
        self.node.create_subscription(String, '/arm/state', self.on_arm_state, 10, callback_group=cb)

    def on_arm_state(self, m):
        self.arm_state = m.data

    def model_key(self, slot, tool):
        """이 칸·공구에 쓸 모델: (칸, 공구) 전용이 있으면 그것, 없으면 칸 모델 (1·2번 칸은 공구 섞어 학습한 칸 모델 하나, D39)."""
        return (slot, tool) if (slot, tool) in self.models else slot

    def infer_fn(self, slot, task):
        from lerobot.utils.control_utils import predict_action
        policy, pre, post, dev, _ = self.models[slot]

        def infer(obs):
            a = predict_action(obs, policy, dev, pre, post, use_amp=False, task=task, robot_type='omx_f_ros2_control')
            return a.squeeze().cpu().numpy().tolist()
        return infer

    def future(self, slot):
        from il_exec_ros import future_fn
        policy, pre, post, dev, _ = self.models[slot]
        return future_fn(policy, post)

    def warm(self, slot, rounds=45):
        """켤 때 정책을 실제 잡기처럼 여러 번 돌려 둠 (팔은 안 움직임, 명령도 안 보냄).
        12-10 D72: 켠 뒤 **첫 잡기만** 유독 느림 (8.9·6.4·6.0초, 시간 초과도 첫 판) → 한 번만 돌리면 GPU·cuDNN·메모리 준비가 덜 됨.
        45번 = 앙상블 칸은 매번 추론 45번, 묶음 칸(15개씩)은 추론 3번. 매번 새 화면으로 (카메라·전처리 길도 같이 데움)."""
        import numpy as np
        infer = self.infer_fn(slot, f'grasp the {slot[1] if isinstance(slot, tuple) else "hammer"}')
        t0, times = time.time(), []
        for _ in range(rounds):
            fq = self.arm.follower()
            obs = {'observation.state': np.array([fq[m] for m in c.NAMES], np.float32)}
            for k, img in self.cams.read().items():
                obs[f'observation.images.{k}'] = img
            t = time.time()
            infer(obs)
            times.append(time.time() - t)
        self.models[slot][0].reset()                    # 미리 돌린 동작은 버림 (잡기는 새로 시작)
        last = sorted(times[-15:])
        say('📦', f'{label(slot)} 미리 돌림 {rounds}번 {time.time() - t0:.1f}초 (마지막 15번 최대 {last[-1] * 1000:.0f}ms)')

    # ---------- 팔 빌리기 ----------
    def lend(self, on):
        if not self.cli_lend.wait_for_service(timeout_sec=2.0):
            return False, 'arm_node 의 /arm/lend 가 없음'
        fut = self.cli_lend.call_async(self.SetBool.Request(data=on))
        t = time.time() + 3.0
        while not fut.done() and time.time() < t:
            time.sleep(0.02)
        if not fut.done():
            return False, '/arm/lend 응답 없음'
        return fut.result().success, fut.result().message

    def alive_loop(self, flag):
        """제어 루프가 살아 있을 때만 (0.5초 안에 멈춤 검사를 했을 때만) 보냄. 루프가 멈추면 arm_node 가 2초 뒤 거둠."""
        while flag.is_set():
            if time.time() - self.loop_t < ALIVE_SEC:
                self.pub_alive.publish(self.Bool(data=True))
            time.sleep(0.2)

    # ---------- 액션 ----------
    def execute(self, gh):
        g, res = gh.request, self.RunPolicy.Result()
        name, slot, tool = g.policy_name or 'grasp', int(g.slot), g.tool or 'tool'
        key = self.model_key(slot, tool)                     # 3번 칸이면 공구별 모델, 아니면 칸 모델

        def done(reason, msg):
            res.success, res.reason, res.message = reason == 'ok', reason, msg
            res.model = self.models[key][4] if key in self.models else ''
            icon = '✅' if reason == 'ok' else ('🛑' if reason.startswith('stopped') else '⚠️')
            say(icon, f'{slot}번 칸 {TOOL_KO.get(tool, tool)} {NAME_KO.get(name, name)}: {reason} — {msg}')
            if gh.is_cancel_requested:
                gh.canceled()
            elif res.success:
                gh.succeed()
            else:
                gh.abort()
            return res

        if self.busy:
            return done('busy', '이미 정책이 도는 중')
        if key not in self.models:
            return done('no_model', f'{slot}번 칸 {tool} 모델이 없음 (--slot{slot}' + (f' 또는 --slot{slot}-{tool})' if slot == 3 else ')'))
        if name in ('receive', 'check'):                     # 넣어줘 (D55): 팔은 안 움직임 → 팔을 빌리지 않음
            return done(*self.watch_tool(name, float(g.timeout_sec or 20.0), gh))
        if name not in ('grasp', 'place', 'retreat'):
            return done('error', f'모르는 policy_name: {name}')
        if name == 'place' and slot not in self.q_grasp:
            return done('error', '이번에 쥔 자세를 모름 (정책 노드가 다시 켜졌음)')
        t_goal = time.time()
        if name == 'grasp':                                  # 카메라 준비는 팔을 빌리기 전에 (기다리는 동안 팔은 arm_node 가 붙잡고 있음)
            if not self.cams_open('잡기 목표'):
                return done('error', '위·손목 카메라를 못 켬 → 움직이지 않음')
            # 노출 안정은 '켠 뒤 1초'부터: 미션이 PICK 에서 미리 켜 두면 칸 위에 왔을 땐 이미 지남 (12-09: 목표 시각부터 세서 3초 멈췄음)
            if not G.wait_stable(self.cams.read, min_sec=max(0.0, 1.0 - (time.time() - self.cams_t))):
                return done('error', '카메라 화면이 안정되지 않음 (노출) → 움직이지 않음')
            self.top_check(f'{slot}번 칸 위')            # 팔을 빌리기 전 (기록용, 팔이 화면에 들어와 있음)
        ok, msg = self.lend(True)
        if not ok:
            return done('busy', f'팔을 빌리지 못함: {msg}')
        self.busy, alive, self.loop_t = True, threading.Event(), time.time()
        t_lend = time.time()
        alive.set()
        threading.Thread(target=self.alive_loop, args=(alive,), daemon=True).start()
        fb = self.RunPolicy.Feedback()

        def feedback(phase, sec, step):
            fb.phase, fb.elapsed_sec, fb.step = phase, float(sec), int(step)
            gh.publish_feedback(fb)

        def stop():
            """제어 루프·팔 움직임이 자주 부름 → 살아 있다는 표시도 여기서."""
            self.loop_t = time.time()
            if gh.is_cancel_requested:
                return '취소'
            if self.stop_lock:
                return '멈춰'
            if time.time() - t_lend > 0.5 and self.arm_state not in ('moving_policy', ''):
                return '팔을 거둬 감'                         # arm_node 가 돌려받았으면 더 보내지 않음
            return ''

        try:
            pts = R.slot_path(core.load(), slot)             # 칸 경로를 다시 찍었을 수 있음 → 목표마다 읽음
            p3 = pts[2]
            p4 = pts[3] if len(pts) > 3 else None            # 12-19: 3점 경로(pick_slot3)면 깊이 자르기 없음, 위로 빼기·내려놓기 = 칸 위 높이로 똑바로 (il_run_ros 와 같음)
            if name == 'grasp':
                here = self.arm.follower()                   # 칸 위(p3)에서만 시작 (녹화도 정확히 p3 에서 시작, D34)
                off = max(abs(here[m] - p3[m]) for m in c.ARM)
                if off > P3_TOL:
                    return done('error', f'{slot}번 칸 위(p3)에 있지 않음 ({c.units(off):.0f}단위 차이) → 움직이지 않음')
                c.DEEP = R.R_DEEP.get(slot, 1.4)
                self.models[key][0].reset()
                say('🧠', f'{slot}번 칸 · {TOOL_KO.get(tool, tool)} → 정책 {self.models[key][4]}')
                rec = {'time': time.strftime('%Y-%m-%d %H:%M:%S'), 'tool': tool, 'slot': slot, 'model': self.models[key][4],
                       'infer': {}, 't_goal': t_goal, 'speed': self.slot_speed.get(slot, self.speed), 'lift_vel': G.LIFT_VEL,
                       'blend': self.slot_blend.get(slot, 0.0), 'stalls': [], 'top_shift': self.top_last,
                       'executor': self.exec_mode}

                def on_stall_demo(kind, sec, detail=''):     # 시연: 원인 조사(/proc·nvidia-smi) 없이 한 줄만, 기록만 하는 작은 지연은 조용히
                    rec['stalls'].append({'kind': kind, 'sec': round(sec, 3), 'detail': detail})
                    if kind in ('camera', 'infer'):
                        say('⏸️', f'{"카메라" if kind == "camera" else "추론"} {sec * 1000:.0f}ms 늦음 → 정책 비우고 이어 감')

                def on_stall(kind, sec, detail=''):
                    info = self.stall_info(kind, sec)
                    info['detail'] = detail
                    if self.stall_stacks:
                        self.stack_mark(f'--- 위 스택 = {kind} {sec * 1000:.0f}ms {detail}')
                    rec['stalls'].append(info)
                    what = {'camera': f'카메라 끊김 ({detail.replace("카메라 끊김: ", "")} 묵음, {sec * 1000:.0f}ms 기다림)',
                            'infer': f'추론 지연 {sec * 1000:.0f}ms'}.get(kind)
                    if what is None:                     # 조금 느린 추론: 기록만, 화면은 짧게
                        say('🐢', f'{"카메라" if kind.startswith("camera") else "추론"} {sec * 1000:.0f}ms (기록만)')   # 12-10: 카메라 짧은 지연도 '추론'으로 찍히던 것
                        return
                    say('⏸️', f'{what} → 정책 비우고 이어 감 (음성 인식 {"중" if info["voice_busy"] else "안 함"}, '
                              f'GC {info["gc_ms_2s"]}ms, 부하 {" ".join(info["loadavg"])})')
                say('🧠', f'{slot}번 칸 {TOOL_KO.get(tool, tool)} 정책으로 잡는 중')
                if self.stall_stacks:
                    self.stack_mark(f'=== 잡기 시작: {slot}번 칸 {tool} (아래 스택은 루프가 0.3초 넘게 멈춘 순간)')

                trace = {'stop': threading.Event(), 'q': []}
                ptrace = [] if self.debug else None          # 정책이 움직이는 동안 (실제 자세 + 정책 목표, 15 Hz) — 끊김·블렌딩 비교 (12-10), debug 만

                def sample():                                # 들어 올리는 동안 관절 자세 20 Hz ('팍' 튀는 원인, D46)
                    t0 = time.time()
                    while not trace['stop'].is_set() and time.time() - t0 < 6.0:
                        try:
                            q = self.arm.follower(wait=0.1)
                            trace['q'].append([round(time.time() - t0, 3)] + [round(q[m], 4) for m in c.ARM])
                        except Exception:
                            pass
                        time.sleep(0.05)

                def mark(phase):
                    if phase == 'held' and self.debug:      # 들기 관절 20 Hz 기록은 debug 만
                        threading.Thread(target=sample, daemon=True).start()
                    if phase == 'lifted':
                        time.sleep(0.3)                      # 들어 올린 뒤 부하가 자리 잡게 (팔은 힘 유지 중)
                        trace['stop'].set()
                    rec[phase] = self.snapshot(currents=self.debug and phase != 'grip')   # 쥐는 순간은 루프 안이라 자세만. 전류는 debug 만
                    if self.debug and phase in ('start', 'held', 'lifted'):         # start = 정책이 처음 본 장면 (12-10: 못 잡은 판을 사진으로 비교)
                        rec[phase]['img'] = self.save_imgs(rec['time'], phase)
                try:
                    reason, q, msg = G.grasp(self.arm, self.cams, self.infer_fn(key, f'grasp the {tool}'), p3, p4,
                                             c.DEEP, stop, feedback, run_max=float(g.timeout_sec or G.RUN_MAX), mark=mark,
                                             stats=rec['infer'], speed=self.slot_speed.get(slot, self.speed),
                                             reset=self.models[key][0].reset, on_stall=on_stall if self.debug else on_stall_demo,
                                             watch=self.watch if self.stall_stacks else None,
                                             empty_check=self.empty_check if self.empty_ref is not None else None,
                                             start={m: here[m] for m in c.ARM}, trace=ptrace,
                                             executor=self.cpp, future=self.future(key) if self.cpp else None)
                finally:
                    if self.stall_stacks:
                        self.watch(False)
                    trace['stop'].set()
                    if trace['q']:
                        rec['lift_trace'] = {'joints': list(c.ARM), 'rows': trace['q']}
                    if ptrace:                               # 열: 시각, 실제 자세 ARM, 정책 목표 ARM, 그때까지 멈춤 수
                        rec['policy_trace'] = {'joints': list(c.ARM), 'rows': ptrace}
                    rec['reason'] = locals().get('reason', 'error')
                    if rec['reason'] != 'ok' and self.debug:  # 못 잡은 판: 끝난 뒤 장면도 (공구가 밀렸나, 12-10)
                        rec['end_img'] = self.save_imgs(rec['time'], 'end')
                    self.save_record(rec)
                if reason in ('ok', 'stopped_holding'):
                    self.q_grasp[slot] = q
                if reason == 'ok':
                    threading.Thread(target=self.cams_close, args=('잡기 끝',), daemon=True).start()   # 다 잡음 → 손 카메라에 바로 넘김 (들고 가는 동안 열림)
                return done(reason, msg)
            if name == 'place':
                feedback('place', 0.0, 0)
                q_g, how = self.q_grasp[slot], '쥐었던 자세로'
                p_grip, p6 = self.grip_point(slot), pts[5] if len(pts) > 5 else None
                here = self.arm.follower()
                # 미션이 찍어 둔 6번(들어 올린 점)에 데려다 놓았으면 = 칸 위가 비어 있음 → 쥐었던 자리에 손목(joint5)만 똑바로 (D51).
                # 그 밖(들다 멈춤 등, 공구가 아직 칸 안일 수 있음)은 지금처럼 쥐었던 자세로 같은 길을 되돌아감
                if p_grip is not None and p6 is not None and max(abs(here[m] - p6[m]) for m in c.ARM) <= P3_TOL:
                    q_g, how = G.straight_pose(q_g, p_grip), '쥐었던 자리에 손목만 똑바로'
                say('↩️', f'{slot}번 칸 내려놓기: {how} (깊이 {c.depth(q_g, p3, p4):.2f})')
                G.place(self.arm, q_g, p3, p4, stop)
                self.q_grasp.pop(slot, None)
                return done('ok', f'제자리에 넣고 칸 위 ({how})')
            feedback('retreat', 0.0, 0)                      # 멈춘 뒤 정리 (빈손일 때만 미션이 부름): 그 자리 → 열기 → 칸 위
            G.retreat(self.arm, p3, p4, holding=True, stop=stop)
            self.q_grasp.pop(slot, None)
            return done('ok', '열고 칸 위로')
        except SystemExit as e:                              # Arm.go 가 '못 감'·'거절'·경로 없음을 SystemExit 로 알림
            self.hold_safe()
            return done('error', str(e) or repr(e))
        except Exception as e:                               # 멈춤(Stopped) 또는 예상 밖 오류(카메라·CUDA …): 그 자리에서 힘 유지
            self.hold_safe()
            if type(e).__name__ == 'Stopped':                # 내려놓기 중이면 쥔 것으로 (열지 않는 쪽), 정리 중이면 이미 여는 중
                return done('stopped_holding' if name == 'place' else 'stopped', '멈춤: 그 자리에서 힘 유지')
            return done('error', f'정책 노드 오류: {e!r}')
        finally:
            alive.clear()
            self.lend(False)
            self.busy = False
            if self.mission not in CAM_STATES:               # 도는 사이 집기가 끝났으면 카메라도 넘겨줌
                threading.Thread(target=self.cams_close, args=(f'목표 끝, 미션 {self.mission}',), daemon=True).start()

    def snapshot(self, currents=True):
        """기록 한 장: 관절 자세(rad)·그리퍼(LeRobot 단위)·모터 전류(원시값, arm_sense 와 같은 뜻). 못 읽으면 빈 칸."""
        from mobile_robot_arm.joint_units import rad_to_lerobot
        q = self.arm.follower()
        out = {'q': {m: round(q[m], 4) for m in c.NAMES if m in q},
               'grip_pos': round(rad_to_lerobot('gripper', q['gripper_joint_1']), 2)}
        out['t'] = round(time.time(), 3)
        if currents:
            try:
                import rclpy
                from mobile_robot_arm.arm_sense import parse_dynamic
                self.dyn_last = None
                rclpy.spin_once(self.rec_node, timeout_sec=0.05)    # 쌓인 최신 한 장 (구독은 계속 열려 있어 새로 찾는 시간 없음)
                if self.dyn_last is not None:
                    out['cur'] = parse_dynamic(self.dyn_last.joint_names, self.dyn_last.interface_values)[0]
            except Exception as e:
                out['cur_err'] = repr(e)
        return out

    def save_imgs(self, when, phase):
        """'잡았나'를 그리퍼 카메라로 볼 수 있는지 정하려는 사진 (12-09, 판단은 아직 안 함).
        위·손목 한 장씩 ~/robot_logs/<날짜>/il_grasp_img/<시각>_<단계>_<카메라>.jpg. 저장은 따로 스레드 (팔 안 기다림)."""
        try:
            imgs = {k: v.copy() for k, v in self.cams.read().items()}
        except Exception as e:
            return {'err': repr(e)}
        d = os.path.expanduser(f'~/robot_logs/{time.strftime("%Y%m%d")}/il_grasp_img')
        stem = when.replace('-', '').replace(':', '').replace(' ', '-')
        paths = {k: os.path.join(d, f'{stem}_{phase}_{k}.jpg') for k in imgs}

        def write():
            import cv2
            try:
                os.makedirs(d, exist_ok=True)
                for k, img in imgs.items():
                    cv2.imwrite(paths[k], cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
            except Exception as e:
                say('⚠️', f'사진 저장 실패: {e!r}')
        threading.Thread(target=write, daemon=True).start()
        return paths

    def save_record(self, rec):
        import json
        try:
            d = os.path.expanduser(f'~/robot_logs/{time.strftime("%Y%m%d")}')
            os.makedirs(d, exist_ok=True)
            with open(os.path.join(d, 'il_grasp.jsonl'), 'a') as f:
                f.write(json.dumps(rec, ensure_ascii=False) + '\n')
            ts = {k: rec[k]['t'] for k in ('start', 'grip', 'held', 'lifted') if isinstance(rec.get(k), dict) and 't' in rec[k]}
            if 'start' in ts:
                parts = [f'{a}→{b} {ts[b] - ts[a]:.1f}s' for a, b in (('start', 'grip'), ('grip', 'held'), ('held', 'lifted'))
                         if a in ts and b in ts]
                say('⏱️', '구간: ' + (', '.join(parts) or '-') + (f', 목표→정책 시작 {ts["start"] - rec["t_goal"]:.1f}s'
                                                                 if 't_goal' in rec else ''))
            st = rec.get('infer', {})
            g = {k: round(rec[k]['grip_pos'], 1) for k in ('held', 'lifted') if rec.get(k, {}).get('grip_pos') is not None}
            say('📝', f'기록: 추론 평균 {st.get("mean_ms", 0):.0f}ms·최대 {st.get("max_ms", 0):.0f}ms ({st.get("n", 0)}번), 그리퍼 {g or "-"}, '
                      f'가장 깊이 {st.get("depth_max", 0):.2f}' + (f' (기준에서 자름 {st["clamped"]}번)' if st.get('clamped') else ''))
        except Exception as e:
            say('⚠️', f'기록 실패: {e!r}')

    def hold_safe(self):
        try:
            self.arm.hold_here()
        except Exception:
            pass

    def spin(self):
        try:
            self.ex.spin()
        except (KeyboardInterrupt, Exception) as e:          # Ctrl+C (rclpy 는 ExternalShutdownException 으로도 옴)
            if not isinstance(e, KeyboardInterrupt) and type(e).__name__ != 'ExternalShutdownException':
                raise
        finally:
            say('🛑', '끄는 중… (정책이 팔을 쓰던 중이면 그 자리에서 힘 유지, 2초 뒤 arm_node 가 돌려받음)')
            if self.busy:
                self.hold_safe()
            try:
                self.cams_close('끄는 중')
            except Exception:
                pass
            self.arm.close()
            say('✅', '종료 완료')


def label(key):
    """모델 키를 사람이 읽는 말로: 1 → '1번 칸', (3, 'axe') → '3번 칸 도끼'."""
    if isinstance(key, tuple):
        return f'{key[0]}번 칸 {TOOL_KO.get(key[1], key[1])}'
    return f'{key}번 칸'


def main():
    def quiet_shutdown(args):                                # Ctrl+C 때 다른 스레드의 실행기가 내는 긴 오류는 숨김
        if args.exc_type.__name__ in ('ExternalShutdownException', 'KeyboardInterrupt'):
            return
        # 12-10: Ctrl+C 로 ROS 가 먼저 닫히면 팔 도우미 실행기 스레드가 'context is not valid' (RCLError) 를 냄 → 끄는 중의 소음.
        # 그 문구일 때만 숨김 (다른 RCLError 는 그대로 보임)
        if args.exc_type.__name__ == 'RCLError' and 'context is not valid' in str(args.exc_value):
            return
        sys.__excepthook__(args.exc_type, args.exc_value, args.exc_traceback)
    threading.excepthook = quiet_shutdown
    ap = argparse.ArgumentParser()
    ap.add_argument('--slot1', default='', help='1번 칸 모델: 폴더 또는 Hub 이름 leeswallow/act_grasp_slot1 (없으면 1번 칸은 좌표로)')
    ap.add_argument('--slot2', default='', help='2번 칸 모델: 폴더 또는 Hub 이름 leeswallow/act_grasp_slot2')
    # 12-19: 3번 칸(오픈암 트레이)은 공구별 정책. 공구 전용이 없으면 --slot3 (칸 모델) 을 씀
    ap.add_argument('--slot3', default='', help='3번 칸(오픈암 트레이) 공용 모델 (공구 전용이 없을 때)')
    ap.add_argument('--slot3-hammer', default='', help='3번 칸 망치: leeswallow/act_grasp_slot3 (실기 3/3)')
    ap.add_argument('--slot3-axe', default='', help='3번 칸 도끼: leeswallow/act_grasp_slot3_axe (망치 정책과 같은 가중치, 도끼 실기 3/3)')
    ap.add_argument('--slot3-driver', default='', help='3번 칸 드라이버: leeswallow/act_grasp_slot3_driver (에피소드 165~179)')
    ap.add_argument('--open', type=float, default=56.0, help='칸 위에서 그리퍼 연 값 (il_run_ros 와 같음)')
    ap.add_argument('--device', default='cuda')
    ap.add_argument('--speed', type=float, default=1.2,
                    help='정책 재생 배속 (기본 1.2 = 12-09 실기로 고름, 1.0 = 녹화 속도 15 Hz, 0.5~1.5)')
    ap.add_argument('--empty-ref', default='~/il_models/grasp_empty_wrist.jpg',
                    help='손목 카메라 빈손 기준 사진 (D46). 없으면 빈손 판단 안 함')
    ap.add_argument('--top-ref', default='~/il_data/cam_ref/top.jpg',
                    help='위 카메라 정답 사진 (il_cam.py s 로 찍음, 12-10). 켤 때·잡기마다 몇 px 밀렸나 확인 (경고·기록만)')
    ap.add_argument('--stall-stacks', action='store_true',
                    help='잡는 루프가 0.3초 넘게 멈추면 모든 스레드 위치를 파일로 (faulthandler). 기본 끔 (D47: 노드가 죽은 것과 관련 의심)')
    ap.add_argument('--speed1', type=float, default=0.0, help='1번 칸만 재생 배속 (0 = --speed)')
    ap.add_argument('--speed2', type=float, default=0.0, help='2번 칸만 재생 배속 (0 = --speed)')
    ap.add_argument('--blend1', type=float, default=0.01, help='1번 칸 시간 앙상블 계수 (기본 0.01 = 12-09 실기로 고정, 0 = 끔)')
    ap.add_argument('--blend2', type=float, default=0.0, help='2번 칸 시간 앙상블 계수 (0 = 끔)')
    ap.add_argument('--threads', type=int, default=2, help='torch CPU 스레드 수 (0 = 손대지 않음). 기본 2 (D44)')
    ap.add_argument('--ros-threads', type=int, default=2, help='ROS 실행기 스레드 수 (예전 4, 최소 2, D69)')
    ap.add_argument('--gil-switch-ms', type=float, default=1.0,
                    help='파이썬 스레드 차례 넘기는 간격 ms (파이썬 기본 5). 잡기 루프가 GIL 을 덜 기다리게 (0 = 손대지 않음, D69)')
    ap.add_argument('--executor', choices=['py', 'cpp'], default='cpp',
                    help='팔에 보내는 쪽: cpp = C++ policy_executor (기본, 먼저 켜 둠, D75 실기 확인) / py = 이 노드 (예전 방식, 되돌리기)')
    ap.add_argument('--debug', action=argparse.BooleanOptionalAction, default=True,
                    help='진단 기록 전부 (관절 15 Hz·멈춤 원인·사진·전류). 시연은 --no-debug (안전 동작은 같음, 12-10)')
    a = ap.parse_args()
    models = {s: p for s, p in ((1, a.slot1), (2, a.slot2), (3, a.slot3)) if p}
    models.update({(3, t): p for t, p in (('hammer', a.slot3_hammer), ('axe', a.slot3_axe), ('driver', a.slot3_driver)) if p})
    if not models:
        sys.exit('모델이 하나도 없습니다: --slot1 / --slot2 / --slot3-<공구>')
    from il_common import model_ok
    for s, p in models.items():
        if not model_ok(p):                                  # 로컬 폴더 또는 Hub 이름 (12-10: leeswallow/act_grasp_slot1)
            sys.exit(f'{label(s)} 모델이 없음 (폴더도 Hub 이름도 아님): {p}')
    if a.gil_switch_ms > 0:                                  # 다른 스레드가 GIL 을 오래 쥐지 않게 (D69)
        sys.setswitchinterval(a.gil_switch_ms / 1000.0)
    if a.threads > 0:                                        # 카메라 스레드·torch CPU 스레드가 코어를 다투지 않게 (D44)
        import cv2
        import torch
        torch.set_num_threads(a.threads)
        cv2.setNumThreads(1)
    PolicyServer(models, a.device, lerobot_to_rad('gripper', a.open), speed=a.speed, empty_ref=a.empty_ref, stall_stacks=a.stall_stacks,
                 slot_speed={1: a.speed1, 2: a.speed2}, slot_blend={1: a.blend1, 2: a.blend2},
                 top_ref=a.top_ref, debug=a.debug, ros_threads=a.ros_threads, executor=a.executor).spin()


if __name__ == '__main__':
    main()
