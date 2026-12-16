#!/usr/bin/env python3
"""모방학습 녹화: 칸 위(3번)에서 시작하는 '잡기' 구간만 (D29). LeRobot v0.4.4, robot(ROS) 은 끈 상태.

  [노트북, il venv]  python -I il_record.py              # 2번 칸(스패너), 50번
                     python -I il_record.py --slot 1 -n 30
                     python -I il_record.py --test       # 저장 없이 흐름만 (처음 한 번)

사람이 하는 일 (한 번에 20초쯤):
  ① 화면이 말한 대로 공구를 칸에 놓고 Enter
  ② 리더 팔을 들어 화면의 관절 숫자가 전부 ✅ 가 되게 맞춤 → 저절로 녹화 시작
  ③ 리더로 내려가 손잡이를 쥐고 살짝 들기 → 쥔 뒤 1초에 저절로 끝
  ④ "잡혔나요?" Enter = 저장 / r = 버리기
나머지(칸 위로 옮기기, 공구 내려놓기, 다음 준비, 끝나고 home)는 이 도구가 함.

안전 (D29 교차 검증 + 코드 검토):
  - 팔로워는 home 에서만 연결 (LeRobot 은 연결 순간 힘을 잠깐 뺌). 끊을 때 힘을 빼지 않음 → 끝은 home 에서 힘 빼기.
  - 팔로워는 ② 의 관절이 다 맞은 뒤 ③ 동안에만 리더를 따라감. 나머지 시간엔 리더를 무시(제자리 유지).
  - ③ 에서 리더가 갑자기 움직이면(손을 놓쳐 떨어짐 등) 그 자리에 멈추고 그 녹화는 버림. 보내는 값도 프레임당 제한.
  - 그리퍼는 두 값만: 리더를 닫으면 꽉(10), 한 번 쥐면 이번 녹화 끝까지 꽉. 기다릴 때는 전류를 낮춤.
  - 업로드 안 함 (데이터는 ~/il_data/ 에만).
"""
import argparse
import math
import os
import queue
import shutil
import signal
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # python -I 에서도 옆 파일을 찾게
import tray_teach as tt                                          # noqa: E402
from il_common import CAMS, cam_path                             # noqa: E402

FPS = 15                     # 로보티즈 OMX 녹화 권장
START_I, LIFT_I = 3, 6       # pick_slot<N> 의 칸 위(시작) / 들어 올린 점 (1부터)
MATCH_TOL = 4.0              # 리더-팔로워 관절 차이 [단위] 가 전부 이 안이면 시작
MATCH_HOLD = 0.6             # 그 상태로 이만큼 [s]
AFTER_GRIP = 1.0             # 쥔 뒤 이만큼 [s] 더 녹화 (살짝 들기)
EP_MAX = 25.0                # 녹화 한 번 최대 [s]
JUMP = 12.0                  # ③ 리더가 한 프레임에 이보다 많이 움직이면 = 놓침 → 멈춤 [단위]
STEP = 6.0                   # ③ 팔로워에 보내는 값은 직전보다 프레임당 이만큼까지만 [단위]
DEEP = 1.4                   # ③ 찍어 둔 3→4 내려가기의 이 배보다 깊으면 멈춤 (트레이 바닥 보호)
SLOW = tt.VEL_FINE * 1.5     # 도구가 혼자 움직일 때 속도 [단위/s]
VARIATIONS = [               # 돌아가며 안내 (배치를 고르게 섞기)
    '기본 자리 (자연스럽게 놓기)',
    '왼쪽으로 30° 정도 돌려 놓기',
    '오른쪽으로 30° 정도 돌려 놓기',
    '앞뒤 뒤집기 (손잡이가 반대쪽)',
    '칸 안에서 조금 밀어 놓기 (앞/뒤/옆 중 하나)',
]
TOOL = {1: 'driver', 2: 'wrench'}
TOOL_KO = {1: '드라이버', 2: '스패너'}
LINE = '━' * 52
DOWN = ('shoulder_lift', 'elbow_flex', 'wrist_flex')


def say(msg=''):
    print(msg, flush=True)


class Quit(Exception):
    pass


class Keys:
    """Enter 로 끝나는 입력을 따로 받아 둠 (녹화 루프를 막지 않게). 입력이 끊기면(Ctrl+D) q."""
    def __init__(self):
        self.q = queue.Queue()

        def run():
            for s in sys.stdin:
                self.q.put(s.strip().lower())
            self.q.put('q')
        threading.Thread(target=run, daemon=True).start()

    def get(self):
        try:
            return self.q.get_nowait()
        except queue.Empty:
            return None

    def wait(self, r=None, q=None):
        """입력을 기다리는 동안 팔은 q 에 세워 둠."""
        while True:
            k = self.get()
            if k is not None:
                return k
            if r is not None and q is not None:
                hold(r, q)
            time.sleep(0.05)

    def clear(self):
        while self.get() is not None:
            pass


def go(r, target, vel=SLOW):
    """도구가 혼자 움직임 (리더 무시). 경계 넘음 위험이면 멈춤. tray_teach.move 와 같고 출력만 없음."""
    cur = tt.now(r)
    bad = tt.wrap_risk(cur, target)
    if bad:
        raise SystemExit('이동 거부 (한 바퀴 돌 위험): ' + ' / '.join(bad))
    d = max(abs(target[m] - cur[m]) for m in tt.ARM)
    n = max(1, int(max(0.6, d / vel) * tt.HZ))
    for i in range(1, n + 1):
        s = 0.5 - 0.5 * math.cos(math.pi * i / n)
        r.send_action({f'{m}.pos': v for m, v in tt.blend(cur, target, s).items()})
        time.sleep(1.0 / tt.HZ)
    tt.settle(r, target)


def hold(r, q):
    r.send_action({f'{m}.pos': v for m, v in q.items()})


def depth(q, p3, p4):
    """찍어 둔 3→4(내려가기) 방향으로 얼마나 내려갔나 (0 = 칸 위, 1 = 4번 높이)."""
    v = {m: p4[m] - p3[m] for m in DOWN}
    vv = sum(x * x for x in v.values()) or 1.0
    return sum((q[m] - p3[m]) * v[m] for m in DOWN) / vv


def up_from(q, p3, p4):
    """q 에서 위로 빼기: 내려간 만큼만 3→4 의 반대로 되돌림 (좌우·회전은 그대로)."""
    f = max(0.0, depth(q, p3, p4))
    out = dict(q)
    for m in DOWN:
        out[m] = q[m] - f * (p4[m] - p3[m])
    return out


def leader_q(t):
    a = t.get_action()
    return {m: float(a[f'{m}.pos']) for m in tt.MOTORS}


def bar(diff):
    names = {'shoulder_pan': '좌우', 'shoulder_lift': '어깨', 'elbow_flex': '팔꿈치', 'wrist_flex': '손목', 'wrist_roll': '회전'}
    out = [f'{names[m]} ' + ('✅' if abs(diff[m]) < MATCH_TOL else f'{abs(diff[m]):.0f}') for m in tt.ARM]
    return ' '.join(out)


def drop_unsaved_images(dataset):
    """버린 녹화의 프레임 사진 지우기 (v0.4.4 clear_episode_buffer 는 영상용 사진을 안 지움 → 다음 영상에 섞임)."""
    try:
        dataset._wait_image_writer()
        for k in dataset.meta.video_keys:
            shutil.rmtree(dataset._get_image_file_dir(dataset.num_episodes, k), ignore_errors=True)
    except Exception as e:
        say(f'  (사진 정리 못 함: {e})')


def discard(dataset):
    if dataset is None:
        return
    if dataset.episode_buffer and dataset.episode_buffer.get('size'):
        dataset.clear_episode_buffer()
    drop_unsaved_images(dataset)


def save(dataset):
    """저장하는 동안 Ctrl+C 무시 (반쯤 저장돼 데이터가 깨지지 않게)."""
    old = signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        dataset.save_episode()
    finally:
        signal.signal(signal.SIGINT, old)


def open_dataset(a, r, cams):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.datasets.pipeline_features import aggregate_pipeline_dataset_features, create_initial_features
    from lerobot.datasets.utils import combine_feature_dicts
    from lerobot.processor import make_default_processors
    root = os.path.join(a.root, f'slot{a.slot}_grasp')
    repo = f'local/gongubot_slot{a.slot}_grasp'
    if os.path.exists(os.path.join(root, 'meta', 'tasks.parquet')):         # 하나라도 저장된 적 있음 → 이어쓰기
        ds = LeRobotDataset(repo, root=root)
        ds.start_image_writer(num_processes=0, num_threads=4 * len(cams))
    else:
        shutil.rmtree(root, ignore_errors=True)                              # 빈 폴더면 새로
        tap, _, rop = make_default_processors()
        feats = combine_feature_dicts(
            aggregate_pipeline_dataset_features(pipeline=tap, initial_features=create_initial_features(
                action=r.action_features), use_videos=True),
            aggregate_pipeline_dataset_features(pipeline=rop, initial_features=create_initial_features(
                observation=r.observation_features), use_videos=True))
        ds = LeRobotDataset.create(repo, FPS, root=root, robot_type=r.name, features=feats,
                                   use_videos=True, image_writer_threads=4 * len(cams))
    try:
        ds.meta.metadata_buffer_size = 1                                     # 끊겨도 저장한 만큼은 남게
    except Exception:
        pass
    drop_unsaved_images(ds)                                                  # 지난번에 끊긴 녹화 찌꺼기
    say(f'  저장 위치: {root}  (지금 {ds.num_episodes}개)')
    return ds


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--slot', type=int, default=2)
    ap.add_argument('-n', '--episodes', type=int, default=50)
    ap.add_argument('--test', action='store_true', help='저장 없이 흐름만 시험')
    ap.add_argument('--root', default=os.path.expanduser('~/il_data'))
    ap.add_argument('--follower-port', default='/dev/omx_follower')
    ap.add_argument('--follower-id', default='omx_follower_arm')
    ap.add_argument('--leader-port', default='/dev/omx_leader')
    ap.add_argument('--leader-id', default='omx_leader_arm')
    a = ap.parse_args()

    d = tt.load()
    name = f'pick_slot{a.slot}'
    if name not in d or len(d[name]) < LIFT_I:
        sys.exit(f'{name} 경로가 없거나 짧습니다 (tray_teach.py teach {name})')
    pts = [w['q'] for w in d[name]]
    home, p2, p3, p4 = pts[0], pts[1], pts[START_I - 1], pts[START_I]
    p3o = dict(p3, gripper=tt.GRIP_OPEN)
    tool = TOOL.get(a.slot, f'slot{a.slot}')
    task = f'grasp the {tool} in slot {a.slot}'

    say(LINE)
    say(f'  모방학습 녹화: {a.slot}번 칸 ({tool}) {"[시험: 저장 안 함]" if a.test else ""}')
    say(LINE)
    paths = {k: cam_path(v) for k, v in CAMS.items()}
    for k, p in paths.items():
        say(f'  카메라 {k:5s}: {p or "❌ 못 찾음"}')
    if not all(paths.values()):
        sys.exit('카메라를 못 찾았습니다. USB 연결 확인 (v4l2-ctl --list-devices)')
    keys = Keys()
    say('\n  팔로워 팔이 home(접힌 자세)에 있나요? 연결하는 순간 힘이 잠깐 빠집니다.  [Enter = 예]')
    if keys.wait() == 'q':
        return

    from lerobot.cameras.configs import Cv2Backends
    from lerobot.cameras.opencv.configuration_opencv import OpenCVCameraConfig
    from lerobot.datasets.utils import build_dataset_frame
    from lerobot.robots.omx_follower import OmxFollower, OmxFollowerConfig
    from lerobot.teleoperators.omx_leader import OmxLeader, OmxLeaderConfig
    from lerobot.utils.constants import ACTION, OBS_STR

    t = OmxLeader(OmxLeaderConfig(port=a.leader_port, id=a.leader_id))
    try:
        t.connect()                                            # 리더 먼저: 없으면 팔로워는 건드리지 않음
    except Exception as e:
        sys.exit(f'리더 팔 연결 안 됨 ({a.leader_port}): USB·전원 확인. 팔로워는 건드리지 않았습니다.\n  {e}')
    cams = {k: OpenCVCameraConfig(index_or_path=p, fps=30, width=640, height=480, fourcc='MJPG',
                                  backend=Cv2Backends.V4L2) for k, p in paths.items()}
    r = OmxFollower(OmxFollowerConfig(port=a.follower_port, id=a.follower_id, cameras=cams,
                                      disable_torque_on_disconnect=False))
    dataset, gripping, saved = None, False, 0
    try:
        r.connect()
        tt.apply_profile(r)
        gc = tt.GripCurrent(r)
        if not tt.at_home(tt.now(r), d):
            raise SystemExit('팔로워가 home 이 아닙니다. tray_teach.py go/off 로 home 에 둔 뒤 다시 실행하세요.')

        # 리더 그리퍼 열림·닫힘 값 재기 (쥐었는지 판단 기준)
        say('\n  리더 그리퍼를 활짝 연 채로 Enter')
        if keys.wait() == 'q':
            raise Quit
        g_open = leader_q(t)['gripper']
        say('  리더 그리퍼를 꽉 닫은 채로 Enter')
        if keys.wait() == 'q':
            raise Quit
        g_closed = leader_q(t)['gripper']
        if abs(g_open - g_closed) < 5:
            raise SystemExit(f'리더 그리퍼 열림({g_open:.0f})과 닫힘({g_closed:.0f})이 거의 같습니다. 다시 실행하세요.')
        close_at = g_closed + (g_open - g_closed) * 0.35         # 이만큼 닫으면 '쥠'
        sign = 1 if g_open > g_closed else -1

        def leader_closed(g):
            return sign * (g - close_at) < 0

        if not a.test:
            dataset = open_dataset(a, r, cams)
            saved = dataset.num_episodes
        ep = 0

        say('\n  팔이 칸 위로 갑니다...')
        go(r, dict(p2, gripper=tt.GRIP_OPEN))
        go(r, p3o)
        while saved < a.episodes:
            var = VARIATIONS[ep % len(VARIATIONS)]
            say(f'\n{LINE}\n  {saved + 1} / {a.episodes}   놓는 방법: {var}\n{LINE}')
            say(f'  ① {TOOL_KO.get(a.slot, "공구")}를 {a.slot}번 칸에 위 방법대로 놓고 Enter   (s = 이 방법 건너뛰기, q = 그만)')
            keys.clear()
            k = keys.wait(r, p3o)
            if k == 'q':
                break
            if k == 's':
                ep += 1
                continue

            # ② 맞추기: 팔로워는 3번에 서 있고, 리더가 다 맞으면 시작
            say('  ② 리더 팔을 칸 위 자세로 맞추세요 (그리퍼는 연 채로, 숫자가 줄어드는 쪽으로)')
            ok_since, last, quit_now = None, 0.0, False
            while True:
                hold(r, p3o)
                lq = leader_q(t)
                diff = {m: p3[m] - lq[m] for m in tt.ARM}
                closed = leader_closed(lq['gripper'])
                if time.time() - last > 0.2:
                    print('\r\033[K     ' + bar(diff) + (' | 그리퍼 열기' if closed else ''), end='', flush=True)   # 한 줄에서 갱신
                    last = time.time()
                if all(abs(v) < MATCH_TOL for v in diff.values()) and not closed:
                    ok_since = ok_since or time.time()
                    if time.time() - ok_since > MATCH_HOLD:
                        break
                else:
                    ok_since = None
                if keys.get() == 'q':
                    quit_now = True
                    break
                time.sleep(0.03)
            if quit_now:
                say('')
                break

            # ③ 녹화: 팔로워가 리더를 따라감 (급변·너무 깊음 = 멈추고 버림)
            say('\n  ③ ● 녹화 중 — 내려가서 손잡이를 쥐고 살짝 드세요 (r = 다시)')
            gc.full()
            t0, latched, q_grasp, why = time.time(), None, None, ''
            sent = dict(p3o)
            prev_l = leader_q(t)
            while time.time() - t0 < EP_MAX:
                tic = time.time()
                try:
                    lq = leader_q(t)
                    obs = r.get_observation()
                except Exception as e:
                    why = f'읽기 실패 ({e.__class__.__name__})'
                    break
                if max(abs(lq[m] - prev_l[m]) for m in tt.ARM) > JUMP:
                    why = '리더가 갑자기 움직임 (놓쳤나요?) → 멈춤'
                    break
                prev_l = lq
                if depth(lq, p3, p4) > DEEP:
                    why = '너무 깊이 내려감 (트레이 바닥 보호) → 멈춤'
                    break
                if latched is None and leader_closed(lq['gripper']):
                    latched, gripping = time.time(), True
                    q_grasp = {m: float(obs[f'{m}.pos']) for m in tt.MOTORS}
                    say('     쥠 ✊ (1초 뒤 끝)')
                for m in tt.ARM:                                   # 보내는 값은 프레임당 STEP 까지만
                    sent[m] = sent[m] + max(-STEP, min(STEP, lq[m] - sent[m]))
                sent['gripper'] = tt.GRIP_FIRM if latched else tt.GRIP_OPEN
                act = {f'{m}.pos': sent[m] for m in tt.MOTORS}
                r.send_action(act)
                if dataset is not None:
                    dataset.add_frame({**build_dataset_frame(dataset.features, obs, prefix=OBS_STR),
                                       **build_dataset_frame(dataset.features, act, prefix=ACTION), 'task': task})
                if keys.get() == 'r':
                    why = '다시 찍기 (r)'
                    break
                if latched and time.time() - latched > AFTER_GRIP:
                    break
                time.sleep(max(0.0, 1.0 / FPS - (time.time() - tic)))
            else:
                why = why or '시간 초과'
            cur = tt.now(r)
            hold(r, dict(cur, gripper=tt.GRIP_FIRM if gripping else tt.GRIP_OPEN))   # 이제 리더 무시
            if latched is None and not why:
                why = '안 쥠'

            # ④ 저장할지
            redo = bool(why)
            if redo:
                say(f'  ⚠ {why} → 이번 녹화는 버림')
            else:
                gc.hold()                                           # 기다리는 동안 전류 낮춤 (발열)
                missed = cur['gripper'] < tt.GRIP_FIRM + 3           # 끝까지 닫힘 = 헛잡음 (SR-20)
                say('  ④ 잡혔나요?  Enter = 저장   r = 버리기' + ('   (그리퍼가 끝까지 닫혔어요: 헛잡은 듯)' if missed else ''))
                keys.clear()
                redo = keys.wait(r, dict(cur, gripper=tt.GRIP_FIRM)) == 'r'
            if dataset is not None:
                if redo:
                    discard(dataset)
                else:
                    say('     저장 중... (몇 초)')
                    save(dataset)
            if not redo:
                saved += 1
                ep += 1
                say(f'  ✅ 저장 {saved} / {a.episodes}' if dataset is not None else '  ✅ (시험이라 저장 안 함)')
            else:
                say('  ↩️ 같은 배치로 다시')

            # 정리: 쥔 자리에 내려놓고 위로 빼서 칸 위로 (사람은 다음 배치로 다시 놓으면 됨)
            gc.full()
            if gripping and q_grasp is not None:
                go(r, dict(q_grasp, gripper=tt.GRIP_FIRM))
                tt.open_ramp(r, dict(q_grasp, gripper=tt.GRIP_OPEN), tt.GRIP_FIRM)
                gripping = False
                go(r, dict(up_from(q_grasp, p3, p4), gripper=tt.GRIP_OPEN))
            else:
                go(r, dict(up_from(tt.now(r), p3, p4), gripper=tt.GRIP_OPEN))
            go(r, p3o)
        say(f'\n  끝: 저장 {saved}개. 팔이 home 으로 갑니다...')
        go(r, dict(p2, gripper=tt.GRIP_OPEN))
        go(r, dict(home, gripper=tt.GRIP_OPEN))
    except (KeyboardInterrupt, Quit):
        say('\n  멈춤. 팔은 그 자리에서 힘 유지 (home 이면 힘 뺌)')
    finally:
        try:
            if dataset is not None:
                discard(dataset)
                dataset.finalize()
        except Exception as e:
            say(f'  (데이터 정리 중 문제: {e})')
        if r.bus.is_connected:
            tt.safe_end(r, d, tt.GRIP_FIRM if gripping else None)
        try:
            for c in r.cameras.values():
                if c.is_connected:
                    c.disconnect()
        except Exception:
            pass
        try:
            t.disconnect()
        except Exception:
            pass


if __name__ == '__main__':
    main()
