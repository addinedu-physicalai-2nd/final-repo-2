"""팀 맵 파일이 Nav2 map_server 가 읽을 수 있는 모양인지 (D124)."""
import os
import yaml

PKG = os.path.join(os.path.dirname(__file__), '..', 'mobile_robot_navigation')


def _pgm_size(path):
    with open(path, 'rb') as f:
        data = f.read(64)
    tok = [t for t in data.split() if not t.startswith(b'#')]
    assert tok[0] == b'P5'
    return int(tok[1]), int(tok[2]), int(tok[3])


def test_map_yaml_points_to_pgm_and_values_sane():
    m = yaml.safe_load(open(os.path.join(PKG, 'maps', 'finalproject_map.yaml')))
    assert m['image'] == 'finalproject_map.pgm'
    assert m['resolution'] == 0.05 and len(m['origin']) == 3
    assert 0 < m['free_thresh'] < m['occupied_thresh'] < 1
    w, h, mx = _pgm_size(os.path.join(PKG, 'maps', m['image']))
    assert (w, h, mx) == (353, 348, 255)


def test_start_nav_refuses_wrong_domain():
    s = open(os.path.join(PKG, 'scripts', 'start_nav.sh')).read()
    assert "WANT_DOMAIN:-53" in s
