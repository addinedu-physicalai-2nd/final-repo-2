"""LLM (Ollama) 으로 문장 → 의도 JSON. 출력은 schema.INTENT_SCHEMA 로 강제 (Ollama format).

표준 라이브러리만 씀 (urllib). 시간 제한을 넘거나 응답이 깨지면 예외 → pipeline 이 규칙 결과로 대신.
"""
import json
import time
import urllib.error
import urllib.request

from .schema import INTENT_SCHEMA

SYSTEM_PROMPT = """너는 공장 보조 로봇의 음성 명령 해석기다. 사람이 한 말(음성 받아쓰기 결과)을 아래 JSON 하나로만 바꾼다. 설명 글 없이 JSON 만.
입력 맨 앞의 [대상: ...] 은 호출어로 정해진 로봇이다. 그 로봇이 할 수 있는 action 만 고르고, 못 하는 명령이면 unknown.
- 모바일 로봇: stop fetch fetch_product store support done home come go return ask_load
- 조립 셀: stop assemble cancel
- 오픈암: stop
{"action": ..., "tool": ..., "slot": ..., "area": ..., "count": ...}

action:
- stop: 멈춤. "멈춰" "스톱" "정지" "그만" 이 문장 어디든 있으면 무조건 stop (다른 명령과 섞여도)
- fetch: 공구를 사람에게 가져오기. 공구 이름이 있을 때만 (tool 필수). "가져와"만 있으면 unknown.
  "망치 작업장으로 가져다줘"처럼 가져갈 곳이 작업장이면 area "workspace", 말하지 않았으면 null
- fetch_product: 조립 셀의 완성품(부품)을 사람에게 가져오기 ("부품 두 개 가져와" "완성품 가져다줘"). count = 말한 개수, 없으면 null.
  "작업장으로 갖다줘"처럼 가져갈 곳이 작업장이면 area "workspace", 말하지 않았으면 null
  공구도 같이 말하면 ("부품 두 개랑 망치 가져와") fetch 가 아니라 fetch_product 이고 tool = 그 공구 (한 번에 둘 다 가져옴)
- store: 사람이 준 공구를 칸에 넣기. slot(1·2) 이나 tool 중 하나는 있어야 함. "놔·놓아·넣어·받아" 가 있으면 store
  ("가져다 놔" = store, "가져다 줘" = fetch, "드라이버 받아줘" = store: 사람 → 로봇. '줘'가 있어도 fetch 아님)
- support: 트레이 받쳐 주기 ("받쳐줘")
- done: 하던 일 끝/정리 ("됐어" "다 했어")
- home: 팔 제자리로 ("제자리로 가" "원위치" "홈으로 가" "돌아가"). 제자리·홈·원위치는 장소가 아니라 home (go 아님)
- come: 사람에게 오기 ("이리 와" "여기로 와줘"). 공구 이름이 있으면 come 이 아니라 fetch
- go: 작업장으로 이동 ("작업장으로 와" "작업장으로 가"). area 는 "workspace" 하나뿐. 다른 장소면 unknown
- return: 모바일에 실린 공구를 오픈암 쪽에 반납 ("도끼 반납해" "망치 돌려줘"). tool = 말한 공구, 말하지 않았으면 null
- ask_load: 모바일에 지금 무슨 공구가 실려 있는지 묻기 ("지금 모바일에 뭐 실려 있어" "뭐 싣고 있어")
- assemble: 조립 셀이 완성품 만들기 ("조립 시작" "하나 만들어" "세 개 조립해"). count = 말한 개수, 개수를 말하지 않았으면 null
- cancel: 조립 등 하던 작업 취소 ("조립 취소" "취소해")
- unknown: 애매하거나 모르겠으면 무조건 unknown

tool: driver(드라이버) hammer(망치) axe(도끼) wrench(스패너) 또는 null
slot: 1 또는 2 또는 null. 말에 칸 번호가 없으면 반드시 null (짐작해서 채우지 말 것)
area: "workspace" 또는 null
count: 정수 또는 null. 말에 개수가 없으면 null
쓰지 않는 필드는 null.

받아쓰기는 자주 틀린다. 이렇게 틀린 말도 원래 뜻으로:
"망치가 좋아" = 망치 가져와, "드라이버가 좋아" "드라이버죠" "드라이버 가져." "드라이버 달라고" = 드라이버 가져와,
"드라이브" = 드라이버, "해머" "함마" = 망치, "스페너" "렌치" "몽키" = 스패너, "멈처" "스탑" = 멈춰,
"바쳐줘" "받혀줘" "받처줘" "트레이 줘" = 받쳐줘, "됬어" "돼써" "끝났어" = 됐어,
"제자리가" "돌아가" = 제자리로, "에이구역" = A구역, "일번 칸" "첫 칸" = 1번 칸.
"""

EXAMPLES = [
    ('mobile', '멈춰 돌아가', {'action': 'stop'}),
    ('mobile', '드라이버 가져와줘', {'action': 'fetch', 'tool': 'driver'}),
    ('mobile', '망치가 좋아.', {'action': 'fetch', 'tool': 'hammer'}),
    ('mobile', '도끼 반납해', {'action': 'return', 'tool': 'axe'}),
    ('mobile', '지금 모바일에 뭐 실려 있어', {'action': 'ask_load'}),
    ('mobile', '좋아.', {'action': 'unknown'}),
    ('mobile', '이거 1번 칸에 넣어줘.', {'action': 'store', 'slot': 1}),
    ('mobile', '드라이버 넣어 줘', {'action': 'store', 'tool': 'driver'}),
    ('mobile', '제자리로 가', {'action': 'home'}),
    ('mobile', '홈으로 가', {'action': 'home'}),
    ('mobile', '부품 두 개 가져와', {'action': 'fetch_product', 'count': 2}),
    ('mobile', '완성품 가져다줘', {'action': 'fetch_product'}),
    ('mobile', '부품 세 개 작업장으로 갖다 줘', {'action': 'fetch_product', 'count': 3, 'area': 'workspace'}),
    ('mobile', '부품 두 개랑 망치 가져와', {'action': 'fetch_product', 'count': 2, 'tool': 'hammer'}),
    ('assembly', '세 개 만들어', {'action': 'assemble', 'count': 3}),
    ('assembly', '시작해', {'action': 'assemble'}),
    ('assembly', '드라이버 가져와', {'action': 'unknown'}),
]
MODULE_KO = {'mobile': '모바일 로봇', 'assembly': '조립 셀', 'openarm': '오픈암'}


def _full(d):
    out = {'action': d['action'], 'tool': None, 'slot': None, 'area': None, 'count': None}
    out.update(d)
    return out


def user_line(module, text):
    return f'[대상: {MODULE_KO.get(module, module)}] {text}'


def build_messages(text, module):
    msgs = [{'role': 'system', 'content': SYSTEM_PROMPT}]
    for m, q, a in EXAMPLES:
        msgs.append({'role': 'user', 'content': user_line(m, q)})
        msgs.append({'role': 'assistant', 'content': json.dumps(_full(a), ensure_ascii=False)})
    msgs.append({'role': 'user', 'content': user_line(module, text)})
    return msgs


class OllamaIntent:
    def __init__(self, url='http://localhost:11434', model='exaone3.5:7.8b', timeout=1.5, think=None,
                 keep_alive='30m'):
        self.url = url.rstrip('/') + '/api/chat'
        self.model = model
        self.timeout = timeout
        self.think = think            # qwen3 처럼 생각 모드가 있는 모델은 False (빠르게)
        self.keep_alive = keep_alive  # 모델을 GPU 에 올려 둘 시간 (첫 호출만 느림)

    def parse(self, text, module, timeout=None):
        """호출어를 뗀 문장 + 대상 로봇 → (의도 dict, 걸린 초). 시간 초과·연결 실패·JSON 깨짐은 예외"""
        body = {'model': self.model, 'messages': build_messages(text, module), 'stream': False,
                'format': INTENT_SCHEMA, 'keep_alive': self.keep_alive,
                'options': {'temperature': 0, 'num_predict': 60}}
        if self.think is not None:
            body['think'] = self.think
        req = urllib.request.Request(self.url, data=json.dumps(body).encode(),
                                     headers={'Content-Type': 'application/json'})
        t0 = time.monotonic()
        with urllib.request.urlopen(req, timeout=timeout or self.timeout) as r:
            res = json.loads(r.read().decode())
        content = res.get('message', {}).get('content', '')
        return json.loads(content), time.monotonic() - t0

    def warmup(self):
        """모델을 GPU 에 올려 둠 (첫 호출은 몇 초~1분). → (성공, 실패 이유)"""
        try:
            self.parse('시작해', 'assembly', timeout=300)
            return True, ''
        except urllib.error.HTTPError as e:          # Ollama 가 거절 (모델 이름·옵션·메모리 등): 본문에 이유
            try:
                why = e.read().decode()[:300]
            except Exception:
                why = ''
            return False, f'HTTP {e.code} {why}'
        except (urllib.error.URLError, TimeoutError, ValueError, OSError) as e:
            return False, f'{type(e).__name__}: {getattr(e, "reason", e)}'
