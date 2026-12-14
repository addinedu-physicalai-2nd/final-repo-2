"""ACT 잡기 정답 파일(mobile_robot_policy_executor/test/grasp_golden.json)이 지금 파이썬 il_grasp 결과와 같은지 (12-10).
C++ gtest(test_grasp_core)가 이 파일로 파이썬과 같은지 보므로, 파이썬 잡기 규칙을 바꾸고 파일을 안 다시 만들면 여기서 걸림.
다시 만들기: python3 tests/grasp_golden.py"""
import json
from collections import Counter

import grasp_golden


def test_golden_file_matches_python():
    with open(grasp_golden.OUT, encoding='utf-8') as f:
        saved = json.load(f)
    assert saved == json.loads(grasp_golden.dump(grasp_golden.build())), '정답이 낡음 → python3 tests/grasp_golden.py'
    ends = Counter(s['end'] for s in saved['scenarios'])
    assert all(ends[k] >= 10 for k in ('held', 'too_deep', 'too_far', 'timeout', 'stopped'))   # 끝나는 길이 고루 들어 있음
