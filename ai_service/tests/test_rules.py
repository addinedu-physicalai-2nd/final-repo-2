"""규칙 해석 + 검증 + 파이프라인 (LLM 은 가짜). python -m pytest tests"""
import json
import os
import time

import pytest

from ai_service import rules
from ai_service.pipeline import Interpreter
from ai_service.schema import validate
from ai_service.wake import is_bare_stop, route, split_wake

HERE = os.path.dirname(__file__)


def cases():
    out = []
    for line in open(os.path.join(HERE, 'cases.tsv'), encoding='utf-8'):
        line = line.rstrip('\n')
        if line.strip() and not line.startswith('#'):
            text, want = line.split('\t', 1)
            w = json.loads(want)
            it = None if w.get('module') is None else \
                rules.intent(w['action'], w.get('tool'), w.get('slot'), w.get('area'), w.get('count'))
            out.append((text, w.get('module'), it))
    return out


@pytest.mark.parametrize('text,module,want', cases())
def test_rules_table(text, module, want):
    mod, rest = route(text)
    assert mod == module
    if mod:
        assert rules.parse_for(mod, rest) == want


def test_wake_split_keeps_rest():
    assert split_wake('핑키야, 드라이버 가져와') == ('mobile', '드라이버 가져와')
    assert split_wake('  핑 키 야 부품 두 개') == ('mobile', '부품 두 개')
    assert split_wake('Pinky. 멈춰') == ('mobile', '멈춰')
    assert split_wake('드라이버 핑키') == (None, '드라이버 핑키')
    assert split_wake('브라보 조립 시작') == (None, '브라보 조립 시작')      # 조립·오픈암은 음성으로 안 받음


def test_validate_drops_made_up_slot_and_count():
    assert validate({'action': 'store', 'tool': 'driver', 'slot': 1, 'area': None, 'count': None}, '드라이버 넣어 줘') \
        == rules.intent('store', tool='driver')
    assert validate({'action': 'assemble', 'tool': None, 'slot': None, 'area': None, 'count': 3}, '조립 시작') \
        == rules.intent('assemble')
    assert validate({'action': 'assemble', 'tool': None, 'slot': None, 'area': None, 'count': 2}, '세 개 조립해') \
        == rules.intent('assemble', count=3)
    assert validate({'action': 'fetch', 'tool': None, 'slot': None, 'area': None, 'count': None}, '가져와') \
        == rules.intent('unknown')
    assert validate({'action': 'fetch_product', 'tool': None, 'slot': None, 'area': None, 'count': 5}, '부품 가져와') \
        == rules.intent('fetch_product')
    assert validate({'action': 'fetch_product', 'tool': None, 'slot': None, 'area': None, 'count': 3}, '부품 두 개 가져와') \
        == rules.intent('fetch_product', count=2)
    assert validate({'action': 'fetch_product', 'tool': 'hammer', 'slot': None, 'area': None, 'count': 2},
                    '부품 두 개랑 망치 가져와') == rules.intent('fetch_product', tool='hammer', count=2)
    assert validate({'action': 'fetch_product', 'tool': 'hammer', 'slot': None, 'area': None, 'count': 2},
                    '부품 두 개 가져와') == rules.intent('fetch_product', count=2)          # 말에 없는 공구는 버림
    assert validate({'action': 'fly'}, 'x') is None
    assert validate({'action': 'fetch', 'tool': 'saw'}, '톱 가져와') is None


class FakeLLM:
    def __init__(self, out=None, delay=0.0, exc=None):
        self.out, self.delay, self.exc = out, delay, exc

    def parse(self, text, module, timeout=None):
        time.sleep(self.delay)
        if self.exc:
            raise self.exc
        return self.out, self.delay


def test_llm_used_when_valid():
    it = Interpreter(FakeLLM({'action': 'fetch', 'tool': 'hammer', 'slot': None, 'area': None, 'count': None}),
                     station_id='ws2', log=lambda *_: None)
    m = it.interpret('핑키야 쇠망치 하나 부탁해')          # 규칙이 모르는 말 → LLM
    assert (m['module'], m['action'], m['tool'], m['source'], m['station_id'], m['slot']) == \
        ('mobile', 'fetch', 'hammer', 'llm', 'ws2', -1)


def test_rule_wins_when_it_knows():
    it = Interpreter(FakeLLM({'action': 'go', 'tool': None, 'slot': None, 'area': '홈', 'count': None}),
                     log=lambda *_: None)
    m = it.interpret('핑키야 홈으로 가')
    assert (m['action'], m['source']) == ('home', 'rule')


def test_llm_action_not_allowed_for_robot_becomes_unknown():
    it = Interpreter(FakeLLM({'action': 'fetch', 'tool': 'hammer', 'slot': None, 'area': None, 'count': None}),
                     log=lambda *_: None)
    m = it.interpret('쇠망치 하나 부탁해', module='assembly')
    assert (m['module'], m['action']) == ('assembly', 'unknown')


def test_no_wake_word_not_sent():
    assert Interpreter(None, log=lambda *_: None).interpret('드라이버 가져와') is None


def test_timeout_falls_back_to_rule():
    it = Interpreter(FakeLLM({'action': 'fetch', 'tool': 'hammer'}, delay=0.5), timeout=0.1, log=lambda *_: None)
    m = it.interpret('핑키야 쇠망치 하나 부탁해')
    assert (m['action'], m['source']) == ('unknown', 'rule')
    assert '넘음' in m['llm_error']


def test_broken_llm_falls_back_to_rule():
    it = Interpreter(FakeLLM(exc=ValueError('json')), log=lambda *_: None)
    assert it.interpret('핑키야 부품 세 개 가져와')['count'] == 3


def test_stop_skips_llm():
    llm = FakeLLM({'action': 'fetch', 'tool': 'driver', 'slot': None, 'area': None, 'count': None}, delay=5)
    t0 = time.monotonic()
    m = Interpreter(llm, log=lambda *_: None).interpret('핑키야 멈춰 드라이버 가져와')
    assert m['action'] == 'stop' and m['source'] == 'rule' and time.monotonic() - t0 < 0.5


def test_fetch_product_to_workspace():
    assert rules.parse('부품 3개 작업장으로 갖다줘') == rules.intent('fetch_product', count=3, area='workspace')
    assert rules.parse('부품 세 개 가져와') == rules.intent('fetch_product', count=3)
    # LLM 이 작업장을 지어내면 버림, 말에 있으면 유지
    assert validate({'action': 'fetch_product', 'tool': None, 'slot': None, 'area': 'workspace', 'count': 2},
                    '부품 두 개 가져와') == rules.intent('fetch_product', count=2)
    assert validate({'action': 'fetch_product', 'tool': None, 'slot': None, 'area': 'workspace', 'count': 2},
                    '부품 두 개 작업장으로 가져와') == rules.intent('fetch_product', count=2, area='workspace')


def test_fetch_tool_to_workspace():
    assert rules.parse('핑키야, 작업장으로 망치 가져다줘.') == rules.intent('fetch', tool='hammer', area='workspace')
    assert rules.parse('망치 가져와') == rules.intent('fetch', tool='hammer')
    # LLM 이 작업장을 지어내면 버림, 말에 있으면 유지
    assert validate({'action': 'fetch', 'tool': 'hammer', 'slot': None, 'area': 'workspace', 'count': None},
                    '망치 가져와') == rules.intent('fetch', tool='hammer')
    assert validate({'action': 'fetch', 'tool': 'hammer', 'slot': None, 'area': 'workspace', 'count': None},
                    '망치 작업장으로 가져와') == rules.intent('fetch', tool='hammer', area='workspace')


def test_bare_stop():
    """호출어 없이는 '멈춰' 하나만 (모바일). 그만·정지·스톱·조립 멈춰는 호출어가 있어야 함"""
    p = Interpreter(llm=None, station_id='ws1', log=lambda m: None)
    for text in ['멈춰', '멈춰!', ' 멈춰. ', '멈춰 멈춰']:
        assert is_bare_stop(text), text
        m = p.interpret(text)
        assert m is not None and m['module'] == 'mobile' and m['action'] == 'stop', (text, m)
    for text in ['그만', '정지', '스톱', '조립 멈춰', '멈춰 가져와', '멈춰요', '그만큼 가져와', '부품 가져와']:
        assert not is_bare_stop(text), text
        assert p.interpret(text) is None, text
    for text in ['핑키야 그만', '핑키야 정지', '핑키야 스톱', '핑키야 멈춰']:
        m = p.interpret(text)
        assert m is not None and m['action'] == 'stop', (text, m)


def test_parse_product_and_tool_together():
    assert rules.parse('부품 두 개랑 망치 가져와') == rules.intent('fetch_product', tool='hammer', count=2)
    assert rules.parse('망치랑 부품 세 개 작업장으로 갖다줘') == \
        rules.intent('fetch_product', tool='hammer', count=3, area='workspace')
    assert rules.parse('망치 가져와') == rules.intent('fetch', tool='hammer')                 # 공구만은 그대로
    assert rules.parse('부품 두 개 가져와') == rules.intent('fetch_product', count=2)          # 부품만도 그대로
