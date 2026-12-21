"""규칙 해석: 문장 → 의도 (LLM 이 늦거나 틀릴 때 대신, LLM 결과 검증 기준). ROS 없음.

모바일 command_rules.py (JunYeoby/gongubot_mobile_robot, feat/il-mission 2c91250) 를 가져와
출력 필드를 팀 VoiceIntent 형식(tool / slot / area / count)으로 맞추고 조립 명령을 더함.
현장 받아쓰기 오류 단어는 모바일 쪽과 같이 유지 (LLM_HANDOFF.md 5장).
"""
import re

STOP_WORDS = ('멈춰', '멈처', '멈춰요', '스톱', '스탑', '정지', '그만')
SUPPORT_WORDS = ('받쳐줘', '받쳐', '바쳐줘', '받혀줘', '받처줘', '바처줘', '트레이줘')
DONE_WORDS = ('됐어', '됬어', '됐다', '됐어요', '돼써', '됐음', '다했어', '끝났어', '끝났다')
HOME_WORDS = ('제자리로', '제자리가', '홈으로', '홈포즈', '홈자세', '홈위치', '원래자리', '원위치', '처음자세', '돌아가', '돌아와')
COME_WORDS = ('이리와', '이리오', '일로와', '이리로와', '여기로와', '여기와', '이쪽으로와', '와줘', '와주세요', '오세요')

# 공구 이름 → 공구 id. 긴 이름부터 검사
TOOLS = {'십자드라이버': 'driver', '일자드라이버': 'driver', '드라이버': 'driver', '드라이브': 'driver',
         '스패너': 'wrench', '스페너': 'wrench', '렌치': 'wrench', '랜치': 'wrench', '몽키': 'wrench',
         '망치': 'hammer', '해머': 'hammer', '함마': 'hammer', '도끼': 'axe'}
TOOL_IDS = ('driver', 'hammer', 'axe', 'wrench')
FETCH_WORDS = ('가져와', '가져다', '가져', '갖다', '가지고와', '줘', '주세요', '줄래', '달라', '주라', '죠', '가좋아')
STORE_WORDS = ('넣어', '갖다놔', '가져다놔', '가져다놓', '갖다놓', '놔줘', '놓아줘', '돌려놔', '정리해',
               '받아줘', '받아', '받아가')        # 받아줘 = 사람 → 로봇 (store). '줘'가 있어도 fetch 아님
SLOT_WORDS = {'1': 1, '2': 2, '일': 1, '이': 2, '하나': 1, '둘': 2, '첫': 1, '두': 2}
LETTERS = {'에이': 'A', '비': 'B', '씨': 'C', '시': 'C', '디': 'D'}

# go: 사람이 말로 부르는 구역은 작업장 하나 → area 'workspace'. (assembly·openarm 은 main_service 가 작업 순서로 보냄)
AREAS = {'작업장': 'workspace', '작업대': 'workspace', '작업공간': 'workspace'}
AREA_IDS = ('workspace',)
GO_VERBS = ('가', '가줘', '가요', '가자', '이동해', '이동', '와', '와줘', '와요', '와라', '오세요', '와주세요', '와줄래')

# 조립 셀: "조립 시작" · "하나 만들어" · "세 개 조립해" · "조립 취소"
ASSEMBLE_WORDS = ('조립', '만들어', '만들어줘', '만들기', '생산', '시작')
CANCEL_WORDS = ('취소', '그만만들', '만들지마', '조립하지마')
COUNT_WORDS = {'한': 1, '하나': 1, '두': 2, '둘': 2, '세': 3, '셋': 3, '네': 4, '넷': 4, '다섯': 5,
               '여섯': 6, '일곱': 7, '여덟': 8, '아홉': 9, '열': 10}
MAX_COUNT = 10

# 모바일: "부품 두 개 가져와" → 조립 셀 완성품을 실어 와서 사람에게 (main_service: 조립 셀 도킹 → 적재 → 사람에게)
#       "부품 세 개 작업장으로 갖다줘" → 마지막에 사람 대신 작업장(area workspace)으로
#       "부품 두 개랑 망치 가져와" → fetch_product + tool (main_service: 조립 셀 → 오픈암 → 사람, 한 작업)
RETURN_WORDS = ('반납', '돌려줘', '돌려보내', '갖다걸어', '걸어놔', '걸어줘')   # 오픈암 타공판에 다시 걸기 (공구 없으면 실린 것)
ASK_LOAD_WORDS = ('실려있', '실렸', '뭐실었', '뭐싣고', '뭐들고있', '뭐가있어', '뭐있어', '뭐가실', '뭐실')   # "지금 모바일에 뭐 실려 있어"
PRODUCT_WORDS = ('부품', '완성품', '조립품', '제품', '결합품')

ACTIONS = ('stop', 'fetch', 'fetch_product', 'store', 'support', 'done', 'home', 'come', 'go', 'assemble', 'cancel',
           'return', 'ask_load', 'unknown')

# 로봇(모듈)마다 받는 명령. 호출어로 정해진 로봇이 못 하는 명령이면 unknown (다른 로봇에게 잘못 가지 않게)
# openarm 명령은 오픈암 담당이 채움 (VOICE_LLM_DESIGN 5-2)
MODULE_ACTIONS = {
    'mobile': ('stop', 'fetch', 'fetch_product', 'store', 'support', 'done', 'home', 'come', 'go', 'return', 'ask_load'),
    'assembly': ('stop', 'assemble', 'cancel'),
    'openarm': ('stop',),
}
MODULE_KO = {'mobile': '모바일 로봇', 'assembly': '조립 셀', 'openarm': '오픈암'}


def norm(text):
    return re.sub(r'[\s\.,!?~·]', '', text or '')


def find_area(t):
    """'작업장으로 와' '작업장 가' → 'workspace'. 말로 부를 수 있는 구역이 아니면 None"""
    for k in sorted(AREAS, key=len, reverse=True):
        m = re.search(k + r'(으로|로|에|쪽으로)?(' + '|'.join(sorted(GO_VERBS, key=len, reverse=True)) + r')$', t)
        if m:
            return AREAS[k]
    return None


def find_dest(t):
    """가져갈 곳: '부품 세 개 작업장으로 갖다줘' → 'workspace'. 구역 이름 + 으로/로/에/까지 가 문장 어디든 있으면"""
    for k in sorted(AREAS, key=len, reverse=True):
        if re.search(k + r'(으로|로|에|까지)', t):
            return AREAS[k]
    return None


def intent(action, tool=None, slot=None, area=None, count=None):
    return {'action': action, 'tool': tool, 'slot': slot, 'area': area, 'count': count}


def find_tool(t):
    return next((TOOLS[k] for k in sorted(TOOLS, key=len, reverse=True) if k in t), None)


def find_slot(t):
    m = re.search(r'(1|2|일|이|하나|둘|첫|두)(번|째)?칸', t)
    return SLOT_WORDS[m.group(1)] if m else None


def find_count(t):
    """'세개' '3개' '두번' → 수. 말하지 않았으면 None"""
    m = re.search(r'(\d+)(개|번)', t)
    if m:
        return int(m.group(1))
    for w in sorted(COUNT_WORDS, key=len, reverse=True):
        if re.search(w + r'(개|번)', t):
            return COUNT_WORDS[w]
    if re.search(r'(하나|한개)', t):
        return 1
    return None


def parse(text):
    t = norm(text)
    if not t:
        return intent('unknown')
    if any(w in t for w in STOP_WORDS):            # 멈춰가 섞여 있으면 무조건 멈춤 우선
        return intent('stop')
    if any(w in t for w in CANCEL_WORDS):
        return intent('cancel')
    if any(w in t for w in SUPPORT_WORDS):
        return intent('support')
    if any(w in t for w in DONE_WORDS):
        return intent('done')
    if any(w in t for w in HOME_WORDS):
        return intent('home')
    tool = find_tool(t)
    if any(w in t for w in RETURN_WORDS):          # '돌려놔'(store) 보다 먼저. '반납해' = 실린 공구
        return intent('return', tool=tool)
    if any(w in t for w in ASK_LOAD_WORDS):        # 질문: main 이 장부로 답해 모바일 스피커로
        return intent('ask_load')
    if any(w in t for w in STORE_WORDS):
        slot = find_slot(t)
        if slot or tool:
            return intent('store', tool=tool, slot=slot)
    if tool and any(w in t for w in PRODUCT_WORDS) and any(w in t for w in FETCH_WORDS):   # '부품 두 개랑 망치 가져와' → 한 번에
        n = find_count(t)                          # main_service: 조립 셀 → 오픈암 → 사람(또는 작업장) 한 작업
        return intent('fetch_product', tool=tool, count=min(n, MAX_COUNT) if n else None, area=find_dest(t))
    if tool and any(w in t for w in FETCH_WORDS):  # '와줘' 겹침 → 이리 와 보다 먼저
        return intent('fetch', tool=tool, area=find_dest(t))   # '망치 작업장으로 가져다줘' → 사람 말고 작업장으로
    if not tool and any(w in t for w in PRODUCT_WORDS) and any(w in t for w in FETCH_WORDS):   # '조립품' → 조립보다 먼저
        n = find_count(t)                          # '부품 세 개 작업장으로 갖다줘' → 사람 말고 작업장으로 (area)
        return intent('fetch_product', count=min(n, MAX_COUNT) if n else None, area=find_dest(t))
    if not tool and any(w in t for w in ASSEMBLE_WORDS):
        n = find_count(t)
        return intent('assemble', count=min(n, MAX_COUNT) if n else None)
    area = find_area(t)                            # '작업장으로 와(줘)' = 이리 와가 아니라 go (구역 이름이 있으면 먼저)
    if area:
        return intent('go', area=area)
    if any(w in t for w in COME_WORDS):
        return intent('come')
    return intent('unknown')                       # 작업장 말고 다른 곳으로 가는 말은 모름 (assembly·openarm 은 서버가 정함)


def allowed(module, action):
    return action == 'unknown' or action in MODULE_ACTIONS.get(module, ())


def parse_for(module, text):
    """호출어 뒤 문장 → 그 로봇이 할 수 있는 의도 (못 하는 명령이면 unknown)"""
    it = parse(text)
    return it if allowed(module, it['action']) else intent('unknown')


def mentioned_slot(text):
    return find_slot(norm(text))


def mentioned_count(text):
    return find_count(norm(text))
