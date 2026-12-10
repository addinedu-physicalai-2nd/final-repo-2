"""호출어 → 어느 로봇에게 하는 말인지. 호출어 3개 (알파=오픈암, 브라보=조립, 찰리=모바일), 받아쓰기 변형은 같이 받음.

마이크 단계에서는 Whisper 로 받아 적은 문장이 호출어로 시작하는지 텍스트로 확인 (한국어 맞춤 호출어 엔진 대신).
호출어가 없는 문장은 보내지 않음 (평소 대화가 명령이 되지 않게).
"""
import re

# 기본값 — 팀이 정하면 config.yaml 의 wake_words 로 바꿈 (모듈 id: [호출어, 받아쓰기 변형 …])
DEFAULT_WAKE = {
    'openarm': ['알파', '알파야', '알바', 'alpha'],
    'assembly': ['브라보', '브라보야', '부라보', '브라버', 'bravo'],
    'mobile': ['찰리', '찰리야', '찰이', '촬리', 'charlie'],
}

_SKIP = re.compile(r'[\s\.,!?~·]')


def split_wake(text, table=None):
    """'찰리, 드라이버 가져와' → ('mobile', '드라이버 가져와'). 호출어가 맨 앞에 없으면 (None, text)"""
    table = table or DEFAULT_WAKE
    t = text or ''
    # 맨 앞 공백·문장부호를 뺀 글자들과 호출어를 비교 (띄어쓰기·쉼표가 달라도)
    chars = [(i, c) for i, c in enumerate(t) if not _SKIP.match(c)]
    flat = ''.join(c for _, c in chars).lower()      # Whisper 가 영어로 쓰는 경우 (Alpha / Bravo / Charlie)
    cands = sorted(((w, m) for m, ws in table.items() for w in ws), key=lambda x: len(_SKIP.sub('', x[0])),
                   reverse=True)
    for w, m in cands:
        wn = _SKIP.sub('', w).lower()
        if wn and flat.startswith(wn):
            end = chars[len(wn) - 1][0] + 1
            return m, t[end:].lstrip(' ,.!?~·')
    return None, t
