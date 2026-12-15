"""도킹 마커 자세 흔들림 계산 (12-14)."""
import importlib.util
import math
import pathlib

spec = importlib.util.spec_from_file_location('dps', pathlib.Path(__file__).parents[1] / 'scripts/dock_pose_stats.py')
dps = importlib.util.module_from_spec(spec)
spec.loader.exec_module(dps)


def test_quat_identity_and_yaw():
    assert dps.quat_to_rpy(0, 0, 0, 1) == (0.0, 0.0, 0.0)
    r, p, y = dps.quat_to_rpy(0, 0, math.sin(math.pi / 8), math.cos(math.pi / 8))
    assert abs(y - math.pi / 4) < 1e-9


def test_summarize_mm_and_wrap_at_180():
    s = [(0.300, 0.010, 0.500, math.radians(179.9), 0, 0), (0.302, 0.010, 0.500, math.radians(-179.9), 0, 0)]
    out = '\n'.join(dps.summarize(s, 2.0))
    assert '받은 장수 2 (1.0/s' in out
    assert '최대-최소   2.00 mm' in out                  # x 2 mm
    assert 'roll' in out and '최대-최소   0.20 °' in out   # 179.9 ↔ −179.9 는 0.2° (360° 아님)
    assert '너무 적음' in '\n'.join(dps.summarize([], 5.0))


def test_record_mean_and_wrap():
    s = [(0.300, 0.0, 0.5, math.radians(179.9), 0, 0), (0.302, 0.0, 0.5, math.radians(-179.9), 0, 0)]
    r = dps.record(s, 2.0, '/detected_dock_pose', 'camera_optical_frame')
    assert r['n'] == 2 and abs(r['x'] - 0.301) < 1e-9 and r['frame'] == 'camera_optical_frame'
    assert abs(math.degrees(r['roll']) - 180.0) < 1e-6          # 179.9 와 −179.9 의 평균 = 180 (0 이 아님)
    assert 'x' not in dps.record(s[:1], 1.0, 't', 'f')
