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
