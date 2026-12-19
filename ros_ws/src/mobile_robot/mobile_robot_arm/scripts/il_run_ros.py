#!/usr/bin/env python3
"""학습한 ACT 로 잡기 시험 (D36). 녹화(il_record_ros.py)와 같은 팔·카메라·속도 제한을 씀.

  [노트북 터미널 A, venv 없이]  ros2 launch mobile_robot_arm_control il_hw.launch.py   (팔로워는 home 에서)
  [노트북 터미널 B, il_ros venv] python3 il_run_ros.py --model ~/il_models/act_grasp/060000 --tool hammer

한 번 시험: 칸 위(p3) → 정책이 내려가 쥠 → 1초 뒤 위로 들어 올림 → [Enter] 그 자리에 다시 내려놓기 → 다음.
안전 (정책이 이상하게 움직여도):
  - 한 틱에 가는 양 제한 (녹화와 같음), 너무 깊이 내려가면 멈춤, 칸 위에서 너무 멀어지면 멈춤, 20초 넘으면 멈춤
  - 멈추면 그 자리에서 힘 유지 → 그리퍼 열고 위로 빼기
  - 시험 중 아무 때나 x + Enter → 바로 멈춤
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import il_record_ros as R  # noqa: E402  (Arm, Keys, say 같이 씀)
from il_common import Cameras  # noqa: E402

from mobile_robot_arm import arm_core as core  # noqa: E402
from mobile_robot_arm import il_core as c  # noqa: E402
from mobile_robot_arm.joint_units import lerobot_to_rad, rad_to_lerobot  # noqa: E402

RUN_MAX = 20.0          # 한 번 시험 최대 시간 [s]
FAR = 40 * c.U          # 칸 위(p3)에서 어느 관절이든 이만큼 넘게 멀어지면 멈춤 (녹화 데이터는 이 안)
LATCH_N = 3             # 정책이 '닫기'를 이만큼 연달아 내면 쥠으로 고정


def load_policy(path, device, blend=0.0):
    """blend > 0: ACT 의 시간 앙상블 (논문 기본 0.01) — 매 번 추론해서 겹치는 chunk 들을 가중 평균 → chunk 경계의 '뚝' 이 줄어듦.
    다시 학습할 필요 없음 (실행 설정만). 대신 매 번(15 Hz) 추론하고, 반응이 조금 늦어짐 (D52)."""
    import torch
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.factory import make_pre_post_processors
    path = os.path.expanduser(path)
    pm = os.path.join(path, 'pretrained_model')
    if os.path.isdir(pm):
        path = pm
    if blend > 0:
        from lerobot.configs.policies import PreTrainedConfig
        cfg = PreTrainedConfig.from_pretrained(path)
        cfg.temporal_ensemble_coeff, cfg.n_action_steps = float(blend), 1
        policy = ACTPolicy.from_pretrained(path, config=cfg)
    else:
        policy = ACTPolicy.from_pretrained(path)
    policy.to(device).eval()
    pre, post = make_pre_post_processors(policy.config, pretrained_path=path,
                                         preprocessor_overrides={'device_processor': {'device': str(device)}})
    return policy, pre, post, torch.device(device)


def main():
    import numpy as np
    from lerobot.utils.control_utils import predict_action
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', required=True, help='체크포인트 폴더 (…/060000 또는 …/pretrained_model)')
    ap.add_argument('--tool', default='hammer', choices=list(R.TOOLS))
    ap.add_argument('--slot', type=int, default=2)
    ap.add_argument('--deep', type=float, default=None,
                    help='너무 깊음 기준 = 찍어 둔 칸 위→내려간 점(3→4) 거리의 몇 배 (기본 2번 칸 1.4, 1번 칸 1.8)')
    ap.add_argument('--open', type=float, default=56.0)
    ap.add_argument('--device', default='cuda')
    ap.add_argument('--hold-high', action='store_true',
                    help='쥐고 든 뒤 공구를 쥔 채 최고점(경로 1번 점)까지 올라가 기다림 (12-19: 오픈암이 트레이를 빼는 동안 공구가 안 걸리게)')
    a = ap.parse_args()
    c.GRIP_OPEN = lerobot_to_rad('gripper', a.open)
    c.DEEP = a.deep if a.deep else R.R_DEEP.get(a.slot, 1.4)
    mid = (c.GRIP_OPEN + c.GRIP_FIRM) / 2
    closed_is_low = c.GRIP_FIRM < c.GRIP_OPEN

    d = core.load()
    pts = R.slot_path(d, a.slot)
    home, p2, p3 = pts[0], pts[1], pts[2]
    p4 = pts[3] if len(pts) > 3 else None          # 12-18: 칸 위까지 3점 경로(pick_slot3)면 깊이 검사 없음, 위로 빼기 = 칸 위 높이로
    if p4 is None:
        print('  ⚠️ 이 경로엔 쥐는 깊이(4번 점)가 없음 → 너무 깊이 검사 없음. x 키로 멈출 준비 (20초·멀어짐 검사는 그대로)')
    task = f'grasp the {a.tool}'

    R.say(R.LINE)
    R.say(f'  잡기 시험 (ACT): {a.slot}번 칸 · {R.TOOLS[a.tool]}\n  모델: {a.model}')
    R.say(R.LINE)
    R.say('  모델 읽는 중...')
    policy, pre, post, dev = load_policy(a.model, a.device)
    keys = R.Keys()
    cams = Cameras()
    arm = R.Arm()
    gripping, q_grasp = False, None
    try:
        arm.ready(leader=False)
        f = arm.follower()
        if not core.at_home({R.LR[n]: rad_to_lerobot(R.LR[n], v) for n, v in f.items() if n in R.LR}, d):
            raise SystemExit('팔로워가 home 이 아닙니다. home 에 둔 뒤 터미널 A 부터 다시 켜세요.')
        arm.torque_on()
        R.say('\n  팔이 칸 위로 갑니다...')
        arm.go(p2, c.GRIP_OPEN)
        arm.go(p3, c.GRIP_OPEN)
        n = 0
        while True:
            n += 1
            R.say(f'\n{R.LINE}\n  시험 {n}: {R.TOOLS[a.tool]}를 칸에 놓고 Enter   (q = 그만)')
            keys.clear()
            if keys.wait() == 'q':
                break
            R.say('  ● 정책 실행 중 — 멈추려면 x + Enter')
            policy.reset()
            sent, t0, tick = dict(p3), time.time(), 0
            closes, latched, why = 0, None, ''
            target = dict(p3)
            g = c.GRIP_OPEN
            while True:
                tic = time.time()
                if tick % c.SUB == 0:                                  # 15 Hz: 녹화와 같은 속도로 정책 한 번
                    fq = arm.follower()
                    obs = {'observation.state': np.array([fq[m] for m in c.NAMES], np.float32)}
                    for k, img in cams.read().items():
                        obs[f'observation.images.{k}'] = img
                    act = predict_action(obs, policy, dev, pre, post, use_amp=False,
                                         task=task, robot_type='omx_f_ros2_control')
                    act = act.squeeze().cpu().numpy().tolist()
                    target = {m: act[i] for i, m in enumerate(c.ARM)}
                    if latched is None:
                        want_close = (act[5] < mid) if closed_is_low else (act[5] > mid)
                        closes = closes + 1 if want_close else 0
                        if closes >= LATCH_N:
                            latched, q_grasp, gripping = time.time(), dict(fq), True
                            R.say('     쥠 ✊ (1초 뒤 들어 올림)')
                    g = c.GRIP_FIRM if latched else c.GRIP_OPEN
                tick += 1
                # 안전 검사 (보낼 값 기준)
                if c.depth(target, p3, p4) > c.DEEP:
                    why = '너무 깊이 내려가려 함'
                elif max(abs(target[m] - p3[m]) for m in c.ARM) > FAR:
                    why = '칸 위에서 너무 멀리 가려 함'
                elif time.time() - t0 > RUN_MAX:
                    why = f'{RUN_MAX:.0f}초 안에 못 잡음'
                elif keys.get() == 'x':
                    why = '사람이 멈춤 (x)'
                if why:
                    break
                sent = c.follow_step(sent, target, c.STEP / c.SUB)
                arm.stream(sent, g, dt=0.01)
                if latched and time.time() - latched > R.AFTER_GRIP:
                    break
                time.sleep(max(0.0, 1.0 / (c.FPS * c.SUB) - (time.time() - tic)))

            if why:
                R.say(f'  ⚠ 멈춤: {why}')
                arm.hold_here(c.GRIP_FIRM if gripping else c.GRIP_OPEN)
                here = arm.follower()
                arm.go(here, c.GRIP_OPEN, tol=0.35)                       # 쥐고 있었으면 그 자리에서 놓기
                gripping = False
                arm.go(c.up_from(here, p3, p4), c.GRIP_OPEN)
                arm.go(p3, c.GRIP_OPEN)
                continue

            here = arm.follower()
            arm.go(c.up_from(here, p3, p4), c.GRIP_FIRM)                  # 쥔 채로 들어 올리기
            if a.hold_high:
                arm.go(p2, c.GRIP_FIRM, vel=R.SLOW)                       # 쥔 채 최고점으로 (천천히: 공구가 흔들려 빠지지 않게)
                R.say('  최고점에서 들고 기다림 (오픈암이 트레이 빼는 자리) — 잡혀 있나요? Enter = 트레이로 돌아가 제자리에 내려놓기')
                keys.clear()
                keys.wait()
                arm.go(p3, c.GRIP_FIRM, vel=R.SLOW)                       # 쥔 채 트레이 위로 돌아옴 → 아래는 예전과 같음
                arm.go(c.up_from(q_grasp, p3, p4), c.GRIP_FIRM)
            else:
                R.say('  들어 올림 — 잡혀 있나요? 보시고 Enter = 제자리에 내려놓기')
                keys.clear()
                keys.wait()
            arm.go(q_grasp, c.GRIP_FIRM, tol=0.35)
            arm.go(q_grasp, c.GRIP_OPEN, vel=R.SLOW, tol=0.35)
            gripping = False
            arm.go(c.up_from(q_grasp, p3, p4), c.GRIP_OPEN)
            arm.go(p3, c.GRIP_OPEN)

        R.say('\n  끝. 팔이 home 으로 갑니다...')
        arm.go(p2, c.GRIP_OPEN)
        arm.go(home, c.GRIP_OPEN)
        arm.torque_off_at_home(d)
        R.say('  이제 터미널 A 를 Ctrl+C 로 끄면 됩니다.')
    except (KeyboardInterrupt, R.Quit, RuntimeError) as e:
        R.say(f'\n  멈춤{f" ({e})" if isinstance(e, RuntimeError) else ""}. 팔은 그 자리에서 힘 유지 '
              f'→ home 으로: il_record_ros.py --go-home')
        try:
            arm.hold_here(c.GRIP_FIRM if gripping else None)
        except Exception:
            pass
    finally:
        cams.close()
        arm.close()


if __name__ == '__main__':
    main()
