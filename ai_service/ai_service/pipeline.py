"""문장 → VoiceIntent (main_service 에 보낼 JSON).

0) 호출어로 대상 로봇 (mobile / assembly / openarm). 호출어가 없으면 보내지 않음
1) 규칙 해석을 먼저 해 둠 (바로 끝남)
2) "멈춰" 계열이면 LLM 안 부르고 바로
3) LLM 을 시간 제한(기본 1.5초) 안에서 부름 → 검증 통과하면 LLM 결과, 아니면 규칙 결과
"""
import concurrent.futures as cf
import itertools
import time

from . import rules
from .schema import validate
from .wake import split_wake

_seq = itertools.count(1)
_pool = cf.ThreadPoolExecutor(max_workers=2)


def new_utterance_id():
    return time.strftime('u-%Y%m%d-%H%M%S-') + f'{next(_seq):03d}'


def to_voice_intent(it, text, module, station_id, source, confidence, utterance_id=None, extra=None):
    """팀 VoiceIntent 형식 (VOICE_LLM_DESIGN 2-3 + module). 없는 값: 문자열 "", 수 -1 / count 0"""
    msg = {
        'utterance_id': utterance_id or new_utterance_id(),
        'stamp': time.time(),
        'station_id': station_id,
        'module': module,               # 호출어로 정한 로봇: mobile / assembly / openarm
        'text': text,
        'action': it['action'],
        'tool': it.get('tool') or '',
        'slot': it['slot'] if it.get('slot') else -1,
        'area': it.get('area') or '',
        'count': it['count'] if it.get('count') else 0,
        'source': source,               # "llm" | "rule"
        'confidence': confidence,
    }
    if extra:
        msg.update(extra)
    return msg


class Interpreter:
    def __init__(self, llm=None, timeout=1.5, station_id='', wake=None, log=print):
        self.llm = llm                  # None 이면 규칙만
        self.timeout = timeout
        self.station_id = station_id
        self.wake = wake                # {모듈: [호출어 …]}, None 이면 기본값
        self.log = log

    def interpret(self, text, utterance_id=None, module=None):
        """→ VoiceIntent dict, 호출어가 없으면 None (보내지 않음). module 을 주면 호출어 없이 그 로봇으로 (시험용)"""
        t0 = time.monotonic()
        full = text
        if module is None:
            module, text = split_wake(text, self.wake)
            if module is None:
                return None
        rule = rules.parse_for(module, text)
        extra = {'rule_action': rule['action']}
        if rule['action'] == 'stop' or self.llm is None:
            src = 'rule'
            out = rule
            conf = 1.0 if rule['action'] != 'unknown' else 0.0
        else:
            out, src, conf = rule, 'rule', (0.6 if rule['action'] != 'unknown' else 0.0)
            try:
                fut = _pool.submit(self.llm.parse, text, module)
                raw, _ = fut.result(timeout=self.timeout)
                checked = validate(raw, text, module)
                if checked is None:
                    extra['llm_error'] = f'검증 실패: {raw}'
                else:
                    out, src = checked, 'llm'
                    conf = 1.0 if checked['action'] == rule['action'] else 0.7
                    if checked['action'] == 'unknown':
                        conf = 0.0
                    if checked['action'] != rule['action']:
                        extra['disagree'] = True
            except cf.TimeoutError:
                extra['llm_error'] = f'{self.timeout:.1f}초 넘음'
            except Exception as e:      # 연결 실패·JSON 깨짐 등 → 규칙
                extra['llm_error'] = f'{type(e).__name__}: {e}'
        extra['latency_ms'] = round((time.monotonic() - t0) * 1000)
        msg = to_voice_intent(out, full, module, self.station_id, src, conf, utterance_id, extra)
        if 'llm_error' in extra:
            self.log(f'  LLM 못 씀 → 규칙 ({extra["llm_error"]})')
        return msg
