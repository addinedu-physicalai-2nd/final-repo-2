#!/usr/bin/env python3
"""grip_teleop.py - 리더로 팔로워 조종, 그리퍼만 '쥠/열림' 두 가지 (12-18, 높이·잡기 가능성 확인용).
  [노트북, LeRobot venv]  arm_grip   (= python grip_teleop.py)
  1) 리더 그리퍼 활짝 연 채 Enter, 꽉 닫은 채 Enter → 기준
  2) 리더를 움직이면 팔로워가 따라감. 리더 그리퍼를 기준의 40% 안쪽으로 쥐면 → 팔로워는 최대 힘(GRIP_FIRM)으로 꽉 쥠.
     60% 바깥으로 다시 펴면 → 리더 그리퍼를 그대로 따라 열림 (사이 구간은 그대로 = 덜덜 떨지 않음)
  손목 맞추기: --leader-wrist 90 이면 리더 손목을 90° 더 돌린 것으로 읽음 = 팔로워 손목만 90° 더 돌아감 → 리더 손목은 그대로 두고 집게 방향만 맞춤.
     켤 때·바꿀 때 약 0.8초에 걸쳐 돌아감. 도는 중 w + Enter = 켜기/끄기 (0 ↔ --leader-wrist 값)
  3) q + Enter = 끝 (home 이면 힘 빼기, 아니면 그 자리 유지·쥐던 중이면 계속 쥠). 파일은 아무것도 저장 안 함.
녹화(il_record_ros)·찍기(tray_teach)와 같은 '쥐면 꽉' 규칙 (IL_PLAN). 팔 노드·teleoperate 는 꺼 둘 것 (같은 포트).
"""
import argparse
import os
import queue
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tray_teach as tt  # noqa: E402  (팔 연결·속도 상한·안전 끝내기·꽉 쥐기 값을 그대로)

CLOSE_FRAC, OPEN_FRAC = 0.40, 0.60      # 닫힘(0)~열림(1) 사이 비율: 이 안쪽이면 쥠, 이 바깥이면 열림


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--follower-port', default='/dev/omx_follower')
    ap.add_argument('--follower-id', default='omx_follower_arm')
    ap.add_argument('--leader-port', default='/dev/omx_leader')
    ap.add_argument('--leader-id', default='omx_leader_arm')
    ap.add_argument('--leader-wrist', type=float, default=0.0, help='리더 손목을 이 각도[°]만큼 더 돌린 것으로 읽음 (90 = 오픈암 트레이, 음수 = 반대)')
    ap.add_argument('--no-profile', action='store_true', help='모터 속도 상한(30 rpm)을 걸지 않음 (lerobot-teleoperate 와 같은 조건, 굼뜬지 비교용)')
    a = ap.parse_args()
    if abs(a.leader_wrist) > 110:
        sys.exit('--leader-wrist 는 ±110° 안')
    a.wrist = a.leader_wrist / 1.8                    # ° → LeRobot 단위
    from lerobot.teleoperators.omx_leader import OmxLeader, OmxLeaderConfig
    t = OmxLeader(OmxLeaderConfig(port=a.leader_port, id=a.leader_id))
    try:
        t.connect()                                   # 리더 먼저: 안 되면 팔로워는 건드리지 않음
    except Exception as e:
        sys.exit(f'리더 팔 연결 안 됨 ({a.leader_port}): USB·전원 확인. 팔로워는 건드리지 않았습니다.\n  {e}')
    keys = queue.Queue()
    threading.Thread(target=lambda: [keys.put(l.strip()) for l in sys.stdin], daemon=True).start()
    input_wait = lambda: keys.get()               # noqa: E731
    print('리더 그리퍼를 활짝 연 채로 Enter')
    input_wait()
    g_open = float(t.get_action()['gripper.pos'])
    print('리더 그리퍼를 꽉 닫은 채로 Enter')
    input_wait()
    g_close = float(t.get_action()['gripper.pos'])
    span = g_open - g_close
    if abs(span) < 5:
        t.disconnect()
        sys.exit(f'열림 {g_open:.1f}·닫힘 {g_close:.1f} 차이가 너무 작음 → 다시 실행')
    print(f'  기준: 열림 {g_open:.1f}, 닫힘 {g_close:.1f} → 쥠 {g_close + CLOSE_FRAC * span:.1f}, 열림 {g_close + OPEN_FRAC * span:.1f}')
    if a.no_profile:                                  # 12-18 '손목이 굼뜸' 비교: teleoperate 처럼 속도 상한 없이
        r = tt.OmxFollower(tt.OmxFollowerConfig(port=a.follower_port, id=a.follower_id, disable_torque_on_disconnect=False))
        r.connect()
        print('  모터 속도 상한 없음 (--no-profile)')
    else:
        r = tt.follower(a, skip=tt.FOLLOW_FREE)       # 속도 상한(손목 회전은 뺌)·끝나도 힘 유지
    gc = tt.GripCurrent(r)
    closed = False
    want = a.wrist                                    # 목표 손목 더하기 (w 로 켜고 끔)
    clipped = False
    off = 0.0                                         # 지금 더하는 양: 천천히 want 로
    WRATE, EDGE = 60.0, 95.0                          # 단위/초 (12-18: 20 은 90° 에 2.5초라 굼뜸 → 60 = 약 0.8초, 모터 속도 상한 30 rpm 안), 손목 끝 (±100 = ±180° 경계 앞에서 자름)
    if want:
        print(f'  손목 맞추기: 팔로워 손목 = 리더 {want:+.0f}단위 (≈{want * 1.8:+.0f}°), 천천히 돌아감. w + Enter = 켜기/끄기')
    print('\n리더로 움직이세요. 리더 그리퍼를 쥐면 팔로워가 꽉 쥡니다.  q + Enter = 끝\n')
    try:
        while True:
            act = t.get_action()
            frac = (float(act['gripper.pos']) - g_close) / span
            if not closed and frac < CLOSE_FRAC:
                closed = True
                gc.full()
                print(f'  ✊ 꽉 쥐기 (팔로워 그리퍼 {tt.GRIP_FIRM})')
            elif closed and frac > OPEN_FRAC:
                closed = False
                print('  ✋ 열기 (리더 따라감)')
            if closed:
                act['gripper.pos'] = tt.GRIP_FIRM
            step = WRATE / tt.HZ
            off += max(-step, min(step, want - off))
            if off:
                wr = float(act['wrist_roll.pos']) + off
                if abs(wr) > EDGE and not clipped:
                    print(f'  ⚠️ 손목이 끝({EDGE:.0f}단위)에 닿아 더 못 따라감 → 끝내고 --leader-wrist {-a.leader_wrist:.0f} 로 (반대 방향)')
                clipped = abs(wr) > EDGE
                act['wrist_roll.pos'] = max(-EDGE, min(EDGE, wr))
            r.send_action(act)
            try:
                k = keys.get_nowait()
                if k == 'q':
                    break
                if k == 'w' and a.wrist:
                    want = a.wrist if want == 0 else 0.0
                    print(f'  🔄 손목 맞추기 {"켬" if want else "끔"} (천천히)')
            except queue.Empty:
                pass
            time.sleep(1.0 / tt.HZ)
    except KeyboardInterrupt:
        print('\nCtrl+C')
    finally:
        t.disconnect()
        tt.safe_end(r, None, tt.GRIP_FIRM if closed else None)   # home 이면 힘 빼기, 아니면 그 자리에서 유지


if __name__ == '__main__':
    main()
