#!/usr/bin/env python3
"""motor_info.py - 팔 모터 설정을 **읽기만** 한다 (팔 경계 ±100 뒤집힘 조사, NEXT_SESSION 3-1 ①).

  # [노트북] robot 을 끄고(팔이 home 에서 힘 OFF), LeRobot venv 에서
  source ~/venv/il/bin/activate
  python ~/vicpinky_ws/src/vicpinky_voice/mobile_robot_arm/scripts/motor_info.py
  python motor_info.py --port /dev/omx_follower --baud 1000000     # 기본값

안전
  - 모터에 **읽기 명령만** 보낸다. 쓰기·힘 켜기/끄기·재부팅 없음 → 팔이 움직이지 않는다.
  - LeRobot 연결(OmxFollower.connect)은 쓰지 않는다: 연결할 때마다 힘을 빼고 동작 모드를 다시 쓰기 때문.
  - robot(팔 서버)이 켜져 있거나 다른 프로그램이 포트를 열어 두었으면 열지 않고 끝난다 (리눅스는 시리얼 포트를
    둘이 동시에 열 수 있어 섞이면 팔 서버 통신이 깨짐).

읽는 값 (X 시리즈 공통 주소, e-Manual)
  Model_Number(0) Drive_Mode(10) Operating_Mode(11) Homing_Offset(20) Current_Limit(38, XL330 만)
  Max/Min_Position_Limit(48/52) Torque_Enable(64) Present_Position(132)
  - 확장 위치 모드(4)에선 Min/Max_Position_Limit 을 쓰지 않는다.
  - 현재 위치 = 실제 위치 + Homing_Offset. 전원을 켤 때 한 바퀴(0~4095) 안 값으로 다시 잡힌다 → 그 '이음매'가
    LeRobot 단위 ±100 경계. 지금 자세가 이음매에서 얼마나 먼지 같이 보여 준다.
결과: 화면 표 + ~/robot_logs/motor_info-<시각>.json (LeRobot 캘리브레이션 파일 내용도 같이)
"""
import argparse
import glob
import json
import os
import sys
import time

MOTORS = [('shoulder_pan', 11), ('shoulder_lift', 12), ('elbow_flex', 13),
          ('wrist_flex', 14), ('wrist_roll', 15), ('gripper', 16)]
MODELS = {1060: 'XL430-W250', 1200: 'XL330-M288', 1190: 'XL330-M077', 1020: 'XM430-W350'}
MODES = {0: '전류', 1: '속도', 3: '위치', 4: '확장 위치', 5: '전류 기반 위치', 16: 'PWM'}
REGS = [  # 이름, 주소, 크기, 부호
    ('Model_Number', 0, 2, False), ('Drive_Mode', 10, 1, False), ('Operating_Mode', 11, 1, False),
    ('Homing_Offset', 20, 4, True), ('Current_Limit', 38, 2, False),
    ('Max_Position_Limit', 48, 4, False), ('Min_Position_Limit', 52, 4, False),
    ('Torque_Enable', 64, 1, False), ('Present_Position', 132, 4, True),
]
TICKS = 4096
CALIB_GLOB = '~/.cache/huggingface/lerobot/calibration/robots/omx_follower/*.json'


def to_signed(v, size):
    bits = 8 * size
    return v - (1 << bits) if v >= 1 << (bits - 1) else v


def lerobot_units(pos, cal):
    """LeRobot 이 보여 주는 값 (−100~100, 그리퍼는 0~100). cal 이 없으면 None."""
    if not cal:
        return None
    lo, hi = cal.get('range_min'), cal.get('range_max')
    if lo is None or hi is None or hi == lo:
        return None
    return round((pos - lo) / (hi - lo) * 200 - 100, 1)


def seam_margin(pos):
    """한 바퀴 안 위치에서 이음매(0 / 4095)까지 가장 가까운 거리 [°]. 이 값이 작은 자세가 ±100 경계 근처."""
    p = pos % TICKS
    return round(min(p, TICKS - 1 - p) * 360.0 / TICKS, 1)


def summarize(rows, calib):
    """rows = {이름: {레지스터: 값}} → 사람이 읽을 줄들 (테스트 가능, 모터 없이)."""
    out = []
    for name, _ in MOTORS:
        r = rows.get(name)
        if not r:
            out.append(f'{name:14s} 응답 없음')
            continue
        pos = r.get('Present_Position')
        cal = (calib or {}).get(name)
        lr = lerobot_units(pos, cal) if pos is not None else None
        mode = MODES.get(r.get('Operating_Mode'), r.get('Operating_Mode'))
        out.append(f'{name:14s} {MODELS.get(r.get("Model_Number"), r.get("Model_Number"))!s:11s} 모드 {mode!s:8s} '
                   f'오프셋 {r.get("Homing_Offset")!s:>6s} 한계 {r.get("Min_Position_Limit")}~{r.get("Max_Position_Limit")} '
                   f'힘 {"ON" if r.get("Torque_Enable") else "OFF"} 위치 {pos} '
                   f'(LeRobot {lr if lr is not None else "?"}, 이음매까지 {seam_margin(pos) if pos is not None else "?"}°)')
    return out


def load_calib():
    files = sorted(glob.glob(os.path.expanduser(CALIB_GLOB)))
    for f in files:
        try:
            with open(f) as fh:
                return f, json.load(fh)
        except (OSError, ValueError):
            continue
    return None, None


def port_users(port):
    """이 포트를 열어 둔 다른 프로세스 [(pid, 이름)]. 리눅스 시리얼 포트는 둘이 동시에 열 수 있어서,
    팔 서버가 쓰는 중에 읽으면 패킷이 섞여 팔 서버 통신이 깨질 수 있다 → 열기 전에 확인."""
    try:
        real = os.path.realpath(port)
    except OSError:
        return []
    users = []
    for fd_dir in glob.glob('/proc/[0-9]*/fd'):
        try:
            for fd in os.listdir(fd_dir):
                if os.path.realpath(os.path.join(fd_dir, fd)) == real:
                    pid = fd_dir.split('/')[2]
                    with open(f'/proc/{pid}/comm') as f:
                        users.append((int(pid), f.read().strip()))
                    break
        except OSError:
            continue
    return users


def arm_server_running(host='127.0.0.1', port=5577):
    import socket
    try:
        with socket.create_connection((host, port), timeout=0.3):
            return True
    except OSError:
        return False


def read_all(port, baud):
    from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler
    ph, pk = PortHandler(port), PacketHandler(2.0)
    if not ph.openPort():
        sys.exit(f'포트를 못 엶: {port} (robot·tray_teach·teleoperate 를 끄고 다시)')
    try:
        if not ph.setBaudRate(baud):
            sys.exit(f'통신 속도 설정 실패: {baud}')
        rows = {}
        for name, mid in MOTORS:
            r = {}
            for reg, addr, size, signed in REGS:
                fn = {1: pk.read1ByteTxRx, 2: pk.read2ByteTxRx, 4: pk.read4ByteTxRx}[size]
                val, res, err = fn(ph, mid, addr)
                if res != COMM_SUCCESS:
                    if reg == 'Model_Number':
                        break                          # 이 모터는 응답 없음
                    continue
                r[reg] = to_signed(val, size) if signed else val
            if r.get('Model_Number') != 1200:            # Current_Limit 은 XL330 만 (XL430 은 그 주소가 다른 값)
                r.pop('Current_Limit', None)
            rows[name] = r
            time.sleep(0.01)
        return rows
    finally:
        ph.closePort()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='/dev/omx_follower')
    ap.add_argument('--baud', type=int, default=1000000)
    a = ap.parse_args()
    if arm_server_running():
        sys.exit('팔 서버(robot)가 켜져 있음 → robot 을 Ctrl+C 로 끄고(팔 home) 다시 실행')
    users = [u for u in port_users(a.port) if u[0] != os.getpid()]
    if users:
        sys.exit(f'{a.port} 를 다른 프로그램이 쓰는 중: {users} → 끄고 다시 실행')
    cal_file, calib = load_calib()
    rows = read_all(a.port, a.baud)
    if not any(rows.values()):
        sys.exit(f'모터가 하나도 응답하지 않음 (통신 속도 {a.baud} 가 다를 수 있음: --baud 57600 으로 다시)')
    print(f'포트 {a.port}, 통신 속도 {a.baud}, 캘리브레이션 파일: {cal_file or "없음"}')
    for line in summarize(rows, calib):
        print(' ', line)
    os.makedirs(os.path.expanduser('~/robot_logs'), exist_ok=True)
    out = os.path.expanduser(time.strftime('~/robot_logs/motor_info-%Y%m%d-%H%M%S.json'))
    with open(out, 'w') as f:
        json.dump({'port': a.port, 'baud': a.baud, 'motors': rows, 'calib_file': cal_file, 'calib': calib},
                  f, ensure_ascii=False, indent=1)
    print('기록:', out, '(이 파일을 보내 주세요)')


if __name__ == '__main__':
    main()
