"""카메라를 이름으로 찾기 (camera.py, 12-04): 가짜 /sys/class/video4linux 로 시험 (카메라 없이)."""
import os

import numpy as np
import pytest

from mobile_robot_perception import camera as cam


def make_sysfs(tmp_path, devices):
    """devices: [(videoN, name, index, vendor, serial, usb_dir)] → 실제와 같은 모양 (videoN/device → USB 인터페이스)."""
    root = tmp_path / 'video4linux'
    root.mkdir()
    for vid, name, index, vendor, serial, usb in devices:
        u = tmp_path / 'usb' / usb
        (u / f'{usb}:1.0').mkdir(parents=True, exist_ok=True)
        (u / 'idVendor').write_text(vendor + '\n')
        if serial:
            (u / 'serial').write_text(serial + '\n')
        d = root / vid
        d.mkdir()
        (d / 'name').write_text(name + '\n')
        (d / 'index').write_text(f'{index}\n')
        os.symlink(u / f'{usb}:1.0', d / 'device')
    return str(root)


LAPTOP = [  # 12-02 노트북: 내장 카메라(영상·메타), IR, Lenovo(영상·메타)
    ('video0', 'Integrated Camera: Integrated C', 0, '2b7e', 'S1F0009330LB620O04003992', '1-6'),
    ('video1', 'Integrated Camera: Integrated C', 1, '2b7e', 'S1F0009330LB620O04003992', '1-6'),
    ('video2', 'Integrated IR Camera: Integrate', 0, '2b7e', 'S1F0009330LB620O04003992', '1-7'),
    ('video4', 'Lenovo FHD Webcam: Lenovo FHD W', 0, '17ef', '', '3-2'),
    ('video5', 'Lenovo FHD Webcam: Lenovo FHD W', 1, '17ef', '', '3-2'),
]


def test_find_by_name_picks_video_node_not_metadata_or_ir(tmp_path):
    s = make_sysfs(tmp_path, LAPTOP)
    assert cam.find_cameras('Integrated Camera', sysfs=s) == ['/dev/video0']   # IR·메타데이터 노드 빼고
    assert cam.find_cameras('lenovo fhd webcam', sysfs=s) == ['/dev/video4']   # 대소문자 무시
    assert cam.find_cameras('Integrated Camera', serial='OTHER', sysfs=s) == []


def test_missing_camera_fails_loudly_with_list_and_never_substitutes(tmp_path):
    """12-02 실기: Lenovo 가 빠졌을 때 — 다른 카메라로 대신 열지 않고, 무엇이 보이는지 알려 준다."""
    s = make_sysfs(tmp_path, LAPTOP[:3])
    waited = []
    with pytest.raises(RuntimeError) as e:
        cam.resolve(name='Lenovo FHD Webcam', wait=1.0, sysfs=s, sleep=waited.append)
    msg = str(e.value)
    assert '못 찾음' in msg and '/dev/video0 "Integrated Camera' in msg and 'video1' not in msg
    assert waited                                   # USB 가 늦게 잡힐 수 있어 다시 봄


def test_explicit_device_wins_and_missing_path_is_explained(tmp_path):
    s = make_sysfs(tmp_path, LAPTOP)
    assert cam.resolve(video_device='/dev/null', name='x', sysfs=s) == ['/dev/null']
    with pytest.raises(RuntimeError, match='USB 가 빠졌거나'):
        cam.resolve(video_device='/dev/robot_cam_없음', sysfs=s)


def test_ir_name_detection():
    assert cam.is_ir('Integrated IR Camera: Integrate')
    assert cam.is_ir('IR Camera')
    assert not cam.is_ir('Integrated Camera: Integrated C')
    assert not cam.is_ir('Lenovo FHD Webcam: Lenovo FHD W')


def test_gray_frame_detection():
    color = np.zeros((48, 64, 3), np.uint8)
    color[:, :, 2] = 200                             # 빨간 영상
    gray = np.full((48, 64, 3), 90, np.uint8)        # IR 이 BGR 로 바뀐 것 = 세 채널 같음
    assert not cam.looks_gray(color)
    assert cam.looks_gray(gray) and cam.looks_gray(None)
