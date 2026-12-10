"""호출어 → 어느 로봇에게 하는 말인지. 음성은 모바일 로봇만 받음 (12-10 시나리오): 호출어 "핑키야" 하나, 받아쓰기 변형은 같이 받음.
오픈암·조립 셀은 main_service 가 모바일 작업 흐름 안에서 시킴 (호출어 없음). 표는 {모듈: [호출어 …]} 그대로라 나중에 늘릴 수 있음.

마이크 단계에서는 Whisper 로 받아 적은 문장이 호출어로 시작하는지 텍스트로 확인 (한국어 맞춤 호출어 엔진 대신).
호출어가 없는 문장은 보내지 않음 (평소 대화가 명령이 되지 않게).
"""
import re

# 기본값 — 팀이 정하면 config.yaml 의 wake_words 로 바꿈 (모듈 id: [호출어, 받아쓰기 변형 …])
DEFAULT_WAKE = {
    'mobile': ['핑키야', '핑키', '핑끼야', '핑기야', '빙키야', '핀키야', 'pinky'],
}

_SKIP = re.compile(r'[\s\.,!?~·]')


def split_wake(text, table=None):
    """'핑키야, 드라이버 가져와' → ('mobile', '드라이버 가져와'). 호출어가 맨 앞에 없으면 (None, text)"""
    table = table or DEFAULT_WAKE
    t = text or ''
    # 맨 앞 공백·문장부호를 뺀 글자들과 호출어를 비교 (띄어쓰기·쉼표가 달라도)
    chars = [(i, c) for i, c in enumerate(t) if not _SKIP.match(c)]
    flat = ''.join(c for _, c in chars).lower()      # Whisper 가 영어로 쓰는 경우 (Pinky)
    cands = sorted(((w, m) for m, ws in table.items() for w in ws), key=lambda x: len(_SKIP.sub('', x[0])),
                   reverse=True)
    for w, m in cands:
        wn = _SKIP.sub('', w).lower()
        if wn and flat.startswith(wn):
            end = chars[len(wn) - 1][0] + 1
            return m, t[end:].lstrip(' ,.!?~·')
    return None, t
