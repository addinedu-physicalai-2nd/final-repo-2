"""음성 명령 문장 → 의도(dict). ROS 없음, 단위 테스트 가능.

나중에 5090 서버 LLM 을 붙여도 출력 형식은 같게 둔다:
  {"action": "support" | "done" | "stop" | "home" | "come" | "go" | "fetch" | "unknown",
   "target": "A구역" (go 일 때) / "driver" (fetch 일 때 공구 id),
   "area": "workspace" | "assembly" | "openarm" | None (go 일 때. assembly·openarm = 팀 go_area 이름, workspace = 우리 구역. 12-14)}
"""
import re

STOP_WORDS = ('멈춰', '멈처', '멈춰요', '스톱', '스탑', '정지', '그만')
SUPPORT_WORDS = ('받쳐줘', '받쳐', '바쳐줘', '받혀줘', '받처줘', '바처줘', '트레이줘')
DONE_WORDS = ('됐어', '됬어', '됐다', '됐어요', '돼써', '됐음', '다했어', '끝났어', '끝났다')
# home 자세로 돌아가기. "대기 위치로 가"(go)와 안 겹치게 '제자리로·홈' 같은 말만
HOME_WORDS = ('제자리로', '제자리가', '홈으로', '홈포즈', '홈자세', '홈위치', '원래자리', '원위치', '처음자세', '돌아가', '돌아와')
COME_WORDS = ('이리와', '이리오', '일로와', '이리로와', '여기로와', '여기와', '이쪽으로와', '와줘', '와주세요', '오세요')

# "○○로 돌아가": ○○ 가 이 말들이면 팔 제자리(home), 아니면 그 구역으로 이동(go) (12-14: "대기 위치로 돌아가" 가 home 이 되던 것)
HOME_PLACES = ('제자리', '원래자리', '그자리', '원위치', '처음자리', '처음자세', '홈')
# 구역 이름 → 팀 go_area 이름 (factory_interfaces: assembly | openarm). 모르는 구역은 None (들은 이름은 target 에 그대로)
# 사람이 말로 부르는 구역은 '작업장' (12-14 사용자: 조립대·오픈암은 서버가 작업 순서로 보냄 → 말로는 거의 안 씀, 알아듣기만)
AREAS = {'작업장': 'workspace', '작업공간': 'workspace', '작업자리': 'workspace',
         '조립작업대': 'assembly', '조립대': 'assembly', '조립셀': 'assembly', '조립': 'assembly', '어셈블리': 'assembly',
         '오픈암': 'openarm', '오픈엠': 'openarm', '오픈알': 'openarm'}
# "○○로 와" 에서 ○○ 가 이 말이면 구역이 아니라 '이리 와' (손 든 사람에게)
HERE_WORDS = ('이리', '여기', '이쪽', '요기', '일', '저기', '저쪽')

# 공구 이름 → 공구 id (tray_teach 경로 이름 pick_<id> 와 맞춤). 긴 이름부터 검사
TOOLS = {'십자드라이버': 'driver', '일자드라이버': 'driver', '드라이버': 'driver', '드라이브': 'driver',
         '스패너': 'wrench', '스페너': 'wrench', '렌치': 'wrench', '랜치': 'wrench', '몽키': 'wrench',
         '망치': 'hammer', '해머': 'hammer', '함마': 'hammer', '도끼': 'axe'}   # 오픈암이 건네는 공구 (D33)
FETCH_WORDS = ('가져와', '가져다', '가져', '갖다', '가지고와', '줘', '주세요', '줄래', '달라', '주라', '죠', '가좋아')   # '가져' = '드라이버 가져.' 처럼 끝이 잘린 인식 (2026-12-02). '드라이버죠' = '드라이버 줘' 오인식 (2026-12-01). '망치가 좋아'·'드라이버가 좋아' = '가져와' 오인식, 예시 문장을 넣어도 계속 (12-09, 6번)

# "이거 1번 칸에 넣어줘" / "드라이버 넣어 줘" (D55): 사람 → 칸. '가져다 놔' 는 가져와(가져다)보다 먼저 봄
# '받아' (12-14): "드라이버 받아줘" = 사람이 로봇에게 줌 → 넣기. 전에는 '줘' 때문에 가져오기(반대 방향)로 해석됨
STORE_WORDS = ('넣어', '갖다놔', '가져다놔', '가져다놓', '갖다놓', '놔줘', '놓아줘', '돌려놔', '정리해', '받아')
GO_VERBS = r'(가|가줘|가요|가자|이동해|이동|돌아가|돌아가줘|돌아가자|돌아와|와|와줘|와요|오세요|와주세요)'
SLOT_WORDS = {'1': 1, '2': 2, '일': 1, '이': 2, '하나': 1, '둘': 2, '첫': 1, '두': 2}

# Whisper 가 알파벳을 한글로 쓰는 경우 (에이구역 → A구역)
LETTERS = {'에이': 'A', '비': 'B', '씨': 'C', '시': 'C', '디': 'D'}


def norm(text):
    return re.sub(r'[\s\.,!?~·]', '', text)


def fix_place(name):
    m = re.match(r'^(에이|비|씨|시|디)(구역)$', name)
    if m:
        return LETTERS[m.group(1)] + m.group(2)
    return name.upper() if re.fullmatch(r'[a-z]구역', name) else name


def area_of(name):
    """들은 구역 이름 → 팀 go_area 이름 또는 None. 긴 이름부터."""
    return next((AREAS[k] for k in sorted(AREAS, key=len, reverse=True) if k in name), None)


def go_intent(place):
    place = fix_place(place)
    return {'action': 'go', 'target': place, 'area': area_of(place)}


def parse(text):
    t = norm(text)
    if not t:
        return {'action': 'unknown'}
    if any(w in t for w in STOP_WORDS):            # 멈춰가 섞여 있으면 무조건 멈춤 우선
        return {'action': 'stop'}
    if any(w in t for w in SUPPORT_WORDS):
        return {'action': 'support'}
    if any(w in t for w in DONE_WORDS):
        return {'action': 'done'}
    m = re.match(r'^(.+?)(으로|로)' + GO_VERBS + '$', t) or re.match(
        r'^(' + '|'.join(sorted(AREAS, key=len, reverse=True)) + r')(에)?' + GO_VERBS + '$', t)   # "작업장 와"·"작업장에 와"
    if (m and m.group(1) not in HERE_WORDS and not any(h in m.group(1) for h in HOME_PLACES)
            and not any(w in m.group(1) for w in HOME_WORDS)):
        return go_intent(m.group(1))   # "작업장으로 와"·"대기 위치로 돌아가" = 구역 이동 (이리로 와 = come, 제자리로 돌아가 = home)
    if any(w in t for w in HOME_WORDS):
        return {'action': 'home'}
    tool = next((TOOLS[k] for k in sorted(TOOLS, key=len, reverse=True) if k in t), None)
    if any(w in t for w in STORE_WORDS):
        m = re.search(r'(1|2|일|이|하나|둘|첫|두)(번|째)?칸', t)
        slot = SLOT_WORDS[m.group(1)] if m else None
        if slot or tool:
            return {'action': 'store', 'slot': slot, 'target': tool}
    if tool and any(w in t for w in FETCH_WORDS):      # "드라이버 가져와줘" (이리 와 보다 먼저 봐야 함: '와줘' 겹침)
        return {'action': 'fetch', 'target': tool}
    if any(w in t for w in COME_WORDS):
        return {'action': 'come'}
    m = re.match(r'^(.+?)하러(가|가줘|가요|가자)$', t)    # "충전하러 가"
    if m:
        return go_intent(m.group(1))
    return {'action': 'unknown'}


TOOL_KO = {'driver': '드라이버', 'wrench': '스패너', 'hammer': '망치', 'axe': '도끼'}   # 키 = 명령 해석의 target (경로 이름 pick_<키>)


def intent_text(intent):
    """해석 결과 → 사람이 읽는 말 (테스트 가능)."""
    a = intent.get('action')
    return {'support': '트레이 받쳐 주기', 'done': '트레이 정리', 'come': '손 든 분께 가기', 'stop': '멈춤',
            'home': '팔 제자리로', 'fetch': f'{TOOL_KO.get(intent.get("target"), intent.get("target"))} 가져오기',
            'go': f'{intent.get("target", "")}(으)로 이동',
            'store': f'{TOOL_KO.get(intent.get("target"), "공구")} ' + (f'{intent["slot"]}번 칸에 ' if intent.get('slot') else '제자리에 ') + '넣기'
            }.get(a, '못 알아들음')
