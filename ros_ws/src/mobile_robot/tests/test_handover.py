"""손 따라 건네기 계산 (mobile_robot_mission/handover.py)."""
from mobile_robot_common import handover as ho


def person(lw, rw, box=(100, 50, 400, 470), pid=1, sh=((150, 150, .9), (260, 150, .9))):
    return {'id': pid, 'box': list(box), 'ls': list(sh[0]), 'rs': list(sh[1]), 'lw': list(lw), 'rw': list(rw)}


def Q(lift, wrist=21.0):
    return {'shoulder_pan': 97.7, 'shoulder_lift': lift, 'elbow_flex': -22.0, 'wrist_flex': wrist, 'wrist_roll': 0.5}


def test_offered_hand_picks_biggest_person_and_wrist_nearest_gripper():
    near = person((160, 300, .8), (330, 260, .9))
    far = person((520, 150, .9), (0, 0, .1), box=(500, 100, 560, 200), pid=2)
    h = ho.offered_hand({'people': [far, near]}, (320, 240))
    assert h['id'] == 1 and (h['u'], h['v']) == (330, 260)
    assert h['sh_w'] == 110


def test_offered_hand_ignores_low_confidence():
    assert ho.offered_hand({'people': [person((320, 240, .2), (330, 250, .3))]}, (320, 240)) is None
    assert ho.offered_hand({'people': []}, (320, 240)) is None


def test_filter_stable_only_when_still():
    f = ho.HandFilter(window=0.6, tol=20)
    for i in range(14):
        f.add(i * 0.05, 320 + i % 3, 250)
    assert f.stable() is not None
    f.clear()
    for i in range(3):                                  # 초당 3장: 0.33초 간격 3장 = 0.67초 덮음 → 판단 됨
        f.add(i * 0.33, 320, 250)
    assert f.stable() is not None
    f.clear()
    for i in range(8):                                  # 0.35초만 덮으면 아직 모름
        f.add(i * 0.05, 320, 250)
    assert f.stable() is None
    f.clear()
    for i in range(8):
        f.add(i * 0.05, 320 + (i % 2) * 80, 250)
    assert f.stable() is None


def test_filter_drops_old_samples():
    f = ho.HandFilter(window=0.5, min_n=1)
    f.add(0.0, 100, 100)
    f.add(1.0, 300, 300)
    assert f.median() == (300, 300)


def test_blend_height_interpolates_and_clamps():
    pairs = ho.grid_by_v({'u_ref': 320, 'points': [{'i': 1, 'v': 350}, {'i': 2, 'v': 250}, {'i': 3, 'v': 150}]},
                         [Q(-30), Q(-11), Q(5)])
    assert [p[0] for p in pairs] == [150, 250, 350]           # v 오름차순으로 정렬
    assert ho.blend_height(300, pairs)['shoulder_lift'] == -20.5
    assert ho.blend_height(50, pairs)['shoulder_lift'] == 5      # 범위 밖 → 끝 자세
    assert ho.blend_height(999, pairs)['shoulder_lift'] == -30


def test_blend_keeps_pitch_sum_when_grid_keeps_it():
    # 손목 반대 보정으로 만든 자세들 사이를 섞어도 lift+elbow+wrist 합(그리퍼 각도)이 유지
    pairs = [(100, Q(-21, 31)), (200, Q(-1, 11))]
    q = ho.blend_height(137, pairs)
    assert abs((q['shoulder_lift'] + q['elbow_flex'] + q['wrist_flex']) - (-21 - 22 + 31)) < 1e-9


def test_yaw_error_sign():
    assert ho.yaw_error_deg(400, 320, 640, 70) > 0             # 손이 오른쪽 → 양수
    assert ho.yaw_error_deg(240, 320, 640, 70) < 0


def test_side_lock_keeps_same_hand():
    # 두 손이 다 보임: 고르지 않으면 그리퍼에 가까운 손, 고정하면 다른 손이 더 가까워도 그 손만
    msg = {'people': [person((300, 250, .9), (340, 240, .9))]}
    assert ho.offered_hand(msg, (345, 240))['side'] == 'r'
    h = ho.offered_hand(msg, (345, 240), side='l')
    assert h['side'] == 'l' and h['u'] == 300
    msg2 = {'people': [person((300, 250, .2), (340, 240, .9))]}
    assert ho.offered_hand(msg2, (345, 240), side='l') is None   # 고른 손이 안 보이면 다른 손으로 안 바꿈


def arm_pose(wl, el, wr, er):
    """어깨는 고정, 팔꿈치·손목만 바꾼 한 사람."""
    return {'id': 1, 'box': [100, 50, 500, 480], 'ls': [200, 200, .9], 'rs': [400, 200, .9],
            'le': [*el, .9], 're': [*er, .9], 'lw': [*wl, .9], 'rw': [*wr, .9]}


def test_reaching_hand_beats_hanging_hand_near_gripper():
    # 2026-12-01 녹화: 내린 손(그리퍼 근처, 화면 아래)을 고르던 문제. 내린 손 = 손목이 팔꿈치 바로 아래
    p = arm_pose(wl=(330, 455), el=(320, 330),          # 왼손: 내림 (그리퍼 바로 옆)
                 wr=(380, 330), er=(420, 340))          # 오른손: 팔꿈치 높이로 로봇 쪽 내밂
    assert ho.reach_score(p, 'l') < ho.REACH_MIN < ho.reach_score(p, 'r')
    assert ho.reaching_side(p) == 'r'
    assert ho.offered_hand({'people': [p]}, (330, 450))['side'] == 'l'   # 예전 규칙(가까운 손)은 내린 손


def test_no_side_when_nobody_reaches_or_low_confidence():
    p = arm_pose(wl=(330, 455), el=(320, 330), wr=(470, 455), er=(460, 330))
    assert ho.reaching_side(p) is None                  # 두 손 다 내림 → 기다림
    p = arm_pose(wl=(330, 455), el=(320, 330), wr=(380, 330), er=(420, 340))
    p['re'][2] = 0.2                                    # 팔꿈치가 안 보이면 판단 안 함
    assert ho.reach_score(p, 'r') is None and ho.reaching_side(p) is None
