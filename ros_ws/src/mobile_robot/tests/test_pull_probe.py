"""당김 측정 요약: 당길 때 변화 ÷ 가만있을 때 흔들림."""
from mobile_robot_calibration import pull_probe as pp


def row(phase, elbow, cur):
    q = {m: 0.0 for m in pp.ARM}
    q['elbow_flex'] = elbow
    c = {m: 10 for m in pp.ARM + ['gripper']}
    c['shoulder_lift'] = cur
    return {'phase': phase, 'q': q, 'cur': c}


def test_summary_ratio():
    rows = [row('rest', 0.05 if i == 3 else 0.0, 100 + (i % 3)) for i in range(10)]
    rows += [row('pull', 0.5, 160) for _ in range(10)]
    s = pp.summarize(rows)
    assert s['q:elbow_flex']['peak'] == 0.5 and s['q:elbow_flex']['ratio'] == 10.0
    assert s['cur:shoulder_lift']['peak'] == 59 and s['cur:shoulder_lift']['ratio'] > 20
    assert pp.summarize(rows[:3]) is None
