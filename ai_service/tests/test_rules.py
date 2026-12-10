"""규칙 해석 + 검증 + 파이프라인 (LLM 은 가짜). python -m pytest tests"""
import json
import os
import time

import pytest

from ai_service import rules
from ai_service.pipeline import Interpreter
from ai_service.schema import validate
from ai_service.wake import split_wake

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
    mod, rest = split_wake(text)
    assert mod == module
    if mod:
        assert rules.parse_for(mod, rest) == want


def test_wake_split_keeps_rest():
    assert split_wake('찰리, 드라이버 가져와') == ('mobile', '드라이버 가져와')
    assert split_wake('  브라 보 세 개') == ('assembly', '세 개')
    assert split_wake('Alpha. 멈춰') == ('openarm', '멈춰')
    assert split_wake('드라이버 찰리') == (None, '드라이버 찰리')


def test_validate_drops_made_up_slot_and_count():
    assert validate({'action': 'store', 'tool': 'driver', 'slot': 1, 'area': None, 'count': None}, '드라이버 넣어 줘') \
        == rules.intent('store', tool='driver')
    assert validate({'action': 'assemble', 'tool': None, 'slot': None, 'area': None, 'count': 3}, '조립 시작') \
        == rules.intent('assemble')
    assert validate({'action': 'assemble', 'tool': None, 'slot': None, 'area': None, 'count': 2}, '세 개 조립해') \
        == rules.intent('assemble', count=3)
    assert validate({'action': 'fetch', 'tool': None, 'slot': None, 'area': None, 'count': None}, '가져와') \
        == rules.intent('unknown')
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
    m = it.interpret('찰리 쇠망치 하나 부탁해')          # 규칙이 모르는 말 → LLM
    assert (m['module'], m['action'], m['tool'], m['source'], m['station_id'], m['slot']) == \
        ('mobile', 'fetch', 'hammer', 'llm', 'ws2', -1)


def test_rule_wins_when_it_knows():
    it = Interpreter(FakeLLM({'action': 'go', 'tool': None, 'slot': None, 'area': '홈', 'count': None}),
                     log=lambda *_: None)
    m = it.interpret('찰리 홈으로 가')
    assert (m['action'], m['source']) == ('home', 'rule')


def test_llm_action_not_allowed_for_robot_becomes_unknown():
    it = Interpreter(FakeLLM({'action': 'fetch', 'tool': 'hammer', 'slot': None, 'area': None, 'count': None}),
                     log=lambda *_: None)
    m = it.interpret('브라보 쇠망치 하나 부탁해')
    assert (m['module'], m['action']) == ('assembly', 'unknown')


def test_no_wake_word_not_sent():
    assert Interpreter(None, log=lambda *_: None).interpret('드라이버 가져와') is None


def test_timeout_falls_back_to_rule():
    it = Interpreter(FakeLLM({'action': 'fetch', 'tool': 'hammer'}, delay=0.5), timeout=0.1, log=lambda *_: None)
    m = it.interpret('찰리 쇠망치 하나 부탁해')
    assert (m['action'], m['source']) == ('unknown', 'rule')
    assert '넘음' in m['llm_error']


def test_broken_llm_falls_back_to_rule():
    it = Interpreter(FakeLLM(exc=ValueError('json')), log=lambda *_: None)
    assert it.interpret('브라보 세 개 만들어')['count'] == 3


def test_stop_skips_llm():
    llm = FakeLLM({'action': 'fetch', 'tool': 'driver', 'slot': None, 'area': None, 'count': None}, delay=5)
    t0 = time.monotonic()
    m = Interpreter(llm, log=lambda *_: None).interpret('찰리 멈춰 드라이버 가져와')
    assert m['action'] == 'stop' and m['source'] == 'rule' and time.monotonic() - t0 < 0.5
