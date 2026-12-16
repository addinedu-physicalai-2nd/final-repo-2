"""바퀴 중재 정답 파일(mobile_robot_safety/test/mux_golden.json)이 지금 파이썬 mux_core 결과와 같은지 (12-10).
C++ gtest 가 이 파일로 파이썬과 같은지 보므로, 파이썬을 바꾸고 파일을 안 다시 만들면 여기서 걸림.
다시 만들기: python3 tests/mux_golden.py"""
import json
import os

import mux_golden


def test_golden_file_matches_python():
    with open(mux_golden.OUT, encoding='utf-8') as f:
        saved = json.load(f)
    assert saved == json.loads(json.dumps(mux_golden.make())), '정답이 낡음 → python3 tests/mux_golden.py'
    sel = [o for sc in saved['scenarios'] for o in sc if o['op'] == 'select']
    assert len(sel) > 1000 and sum(o['brake'] for o in sel) > 10   # 브레이크 경우도 충분히 들어 있음
    assert os.path.getsize(mux_golden.OUT) < 2_000_000
