"""팔 모터 읽기 도구 (mobile_robot_arm/scripts/motor_info.py): 모터 없이 계산만. 쓰기 명령이 없는지도 확인."""
import importlib.util
import os
import re

PATH = os.path.join(os.path.dirname(__file__), '..', 'mobile_robot_arm', 'scripts', 'motor_info.py')
spec = importlib.util.spec_from_file_location('motor_info', PATH)
mi = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mi)


def test_signed_and_lerobot_units():
    assert mi.to_signed(0xFFFFFFFF, 4) == -1 and mi.to_signed(100, 4) == 100
    cal = {'range_min': 0, 'range_max': 4095}
    assert mi.lerobot_units(0, cal) == -100.0 and mi.lerobot_units(4095, cal) == 100.0
    assert mi.lerobot_units(2048, cal) == 0.0
    assert mi.lerobot_units(10, None) is None


def test_seam_margin_small_near_boundary():
    assert mi.seam_margin(20) < 2 and mi.seam_margin(4080) < 2      # ±100 경계 근처
    assert mi.seam_margin(2048) > 179                                # 가운데
    assert mi.seam_margin(4096 + 20) == mi.seam_margin(20)           # 확장 위치(한 바퀴 넘음)도 한 바퀴 안으로


def test_summary_marks_missing_motor():
    rows = {'shoulder_pan': {'Model_Number': 1060, 'Operating_Mode': 4, 'Homing_Offset': 0, 'Min_Position_Limit': 0,
                             'Max_Position_Limit': 4095, 'Torque_Enable': 0, 'Present_Position': 4060}}
    lines = mi.summarize(rows, {'shoulder_pan': {'range_min': 0, 'range_max': 4095}})
    assert 'XL430-W250' in lines[0] and '확장 위치' in lines[0] and 'LeRobot 98.3' in lines[0]
    assert '응답 없음' in lines[1]


def test_script_never_writes_to_motors():
    src = open(PATH).read()
    code = re.sub(r'""".*?"""', '', src, flags=re.S)
    assert not re.search(r'\bwrite\w*\(|reboot|factoryReset|clearMultiTurn', code)
