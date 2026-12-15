"""음성 명령 해석."""
import pytest

from mobile_robot_voice.command_rules import parse


@pytest.mark.parametrize('text,action', [
    ('핑키야 제자리로 가', 'home'), ('홈으로 가.', 'home'), ('원래 자리로 돌아가', 'home'),
    ('대기 위치로 가', 'go'), ('됐어. 다시 돌아가.', 'done'), ('멈춰 돌아가', 'stop'),
    ('드라이버 가져와줘', 'fetch'), ('스패너 가져다줘', 'fetch'), ('이리 와', 'come'), ('받쳐줘', 'support'),
])
def test_parse(text, action):
    assert parse(text)['action'] == action


def test_intent_text_for_terminal():
    from mobile_robot_voice.command_rules import intent_text
    assert intent_text({'action': 'fetch', 'target': 'driver'}) == '드라이버 가져오기'
    assert intent_text({'action': 'come'}) == '손 든 분께 가기'
    assert intent_text({'action': 'unknown'}) == '못 알아들음'


def test_fetch_variants_heard_on_site():
    from mobile_robot_voice.command_rules import parse
    for t in ('드라이버 달라고.', '드라이버죠.', '드라이버 가져다 달라고.', '드라이버 가져.'):   # 끝이 잘린 인식 (12-02)
        assert parse(t) == {'action': 'fetch', 'target': 'driver'}, t


def test_ga_joa_is_fetch_misrecognition():
    """12-09: '망치 가져와' → '망치가 좋아.' 로 6번 받아 적힘 (예시 문장을 넣어도). 공구 이름이 있을 때만 가져오기."""
    from mobile_robot_voice.command_rules import parse
    assert parse('망치가 좋아.') == {'action': 'fetch', 'target': 'hammer'}
    assert parse('드라이버가 좋아.') == {'action': 'fetch', 'target': 'driver'}
    assert parse('좋아.')['action'] == 'unknown'


def test_store_command_slot_or_tool():
    from mobile_robot_voice.command_rules import parse
    assert parse('이거 1번 칸에 넣어줘.') == {'action': 'store', 'slot': 1, 'target': None}
    assert parse('2번 칸에 갖다 놔.') == {'action': 'store', 'slot': 2, 'target': None}
    assert parse('드라이버 넣어 줘.') == {'action': 'store', 'slot': None, 'target': 'driver'}
    assert parse('드라이버 가져다 놔.')['action'] == 'store' and parse('드라이버 가져와.')['action'] == 'fetch'
    assert parse('넣어줘.')['action'] == 'unknown'                   # 어디에·무엇을 모르면 안 움직임


def test_receive_is_store_not_fetch():
    """12-14: '드라이버 받아줘' = 사람이 로봇에게 줌. 전에는 '줘' 때문에 가져오기(반대 방향)."""
    assert parse('드라이버 받아줘') == {'action': 'store', 'slot': None, 'target': 'driver'}
    assert parse('망치 받아') == {'action': 'store', 'slot': None, 'target': 'hammer'}
    assert parse('이거 2번 칸에 받아줘') == {'action': 'store', 'slot': 2, 'target': None}
    assert parse('이거 받아')['action'] == 'unknown'                 # 어디에·무엇을 모르면 안 움직임 (넣어줘와 같은 규칙)
    assert parse('받쳐줘')['action'] == 'support'                     # 받쳐 ≠ 받아


def test_return_to_place_is_go_but_home_words_stay_home():
    """12-14: '대기 위치로 돌아가' 가 팔 제자리(home)가 되던 것 → 구역 이동. 제자리·원위치·홈은 그대로 home."""
    assert parse('대기 위치로 돌아가') == {'action': 'go', 'target': '대기위치', 'area': None}
    assert parse('조립대로 돌아가') == {'action': 'go', 'target': '조립대', 'area': 'assembly'}
    for t in ('제자리로 돌아가', '그 자리로 돌아가', '원래 자리로 돌아와', '홈으로 돌아가', '원위치로 가', '핑키야 제자리로 가', '돌아와'):
        assert parse(t) == {'action': 'home'}, t


def test_area_names_match_team_go_area():
    assert parse('조립대로 가')['area'] == 'assembly'
    assert parse('어셈블리로 가')['area'] == 'assembly'
    assert parse('오픈암으로 가줘')['area'] == 'openarm'
    assert parse('A구역으로 가') == {'action': 'go', 'target': 'A구역', 'area': None}
    assert parse('충전하러 가') == {'action': 'go', 'target': '충전', 'area': None}


def test_mixed_sentences_keep_priority():
    assert parse('멈춰 조립대로 가')['action'] == 'stop'
    assert parse('드라이버 가져와줘')['action'] == 'fetch'
    assert parse('이리로 와')['action'] == 'come'


def test_workspace_is_the_spoken_area():
    """12-14 사용자: 말로 부르는 구역은 '작업장' (조립대·오픈암은 서버가 보냄)."""
    for t in ('작업장으로 와', '작업장으로 와줘', '작업장으로 가', '작업장 와', '작업장에 와', '작업장으로 와주세요'):
        assert parse(t) == {'action': 'go', 'target': '작업장', 'area': 'workspace'}, t
    for t in ('이리로 와', '여기로 와', '이쪽으로 와', '이리 와', '일로 와'):
        assert parse(t) == {'action': 'come'}, t           # 손 든 사람에게 (구역 아님)
    assert parse('제자리로 와') == {'action': 'home'}
    assert parse('드라이버 가져와줘')['action'] == 'fetch'
