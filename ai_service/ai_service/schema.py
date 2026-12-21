"""의도 형식: LLM 출력 스키마 (Ollama format 으로 강제) + 검증 (LLM 이 지어낸 값 걸러내기)"""
from . import rules

SLOTS = (1, 2)

# Ollama /api/chat 의 format 에 그대로 넣음 → 이 모양으로만 출력
INTENT_SCHEMA = {
    'type': 'object',
    'required': ['action', 'tool', 'slot', 'area', 'count'],
    'properties': {
        'action': {'enum': list(rules.ACTIONS)},
        'tool': {'enum': list(rules.TOOL_IDS) + [None]},
        'slot': {'enum': list(SLOTS) + [None]},
        'area': {'enum': list(rules.AREA_IDS) + [None]},
        'count': {'type': ['integer', 'null']},
    },
}


def validate(it, text, module=None):
    """LLM 결과 → 고친 의도 또는 None (못 씀 → 규칙 결과로). module 이 못 하는 명령이면 unknown.
    안전 규칙 (LLM_HANDOFF 4장): 애매하면 unknown, 들은 말에 없는 칸·수는 지어내지 않음"""
    if not isinstance(it, dict):
        return None
    a = it.get('action')
    if a not in rules.ACTIONS:
        return None
    tool = it.get('tool') or None
    slot = it.get('slot')
    area = it.get('area') or None
    count = it.get('count')
    if tool is not None and tool not in rules.TOOL_IDS:
        return None
    if slot is not None and (not isinstance(slot, int) or slot not in SLOTS):
        return None
    if slot is not None:                                          # 칸 번호는 말에서 직접 읽은 값만 (지어내기·잘못 읽기 방지)
        slot = rules.mentioned_slot(text)
    if count is not None:
        if not isinstance(count, int) or count < 1:
            count = None
        else:                                                     # 개수도 말에서 읽은 값 (없으면 지어낸 것 → 버림)
            n = rules.mentioned_count(text)
            count = min(n, rules.MAX_COUNT) if n else None
    if a == 'fetch' and not tool:                                 # 공구 이름 없이 가져와 → 모름
        return rules.intent('unknown')
    if a == 'store' and not (tool or slot):
        return rules.intent('unknown')
    if a == 'go' and area not in rules.AREA_IDS:                  # 말로 부를 수 있는 구역은 작업장(workspace) 뿐
        return rules.intent('unknown')
    if a in ('fetch', 'fetch_product') and area is not None:                 # 부품 가져갈 곳: 말에 작업장이 있을 때만 (지어내기 방지)
        area = area if area == rules.find_dest(rules.norm(text)) else None
    if a == 'fetch_product' and tool is not None:                 # 부품 + 공구: 말에 그 공구 이름이 있을 때만 (지어내기 방지)
        tool = tool if tool == rules.find_tool(rules.norm(text)) else None
    if module and not rules.allowed(module, a):
        return rules.intent('unknown')
    keep = {'fetch': ('tool', 'area'), 'return': ('tool',), 'store': ('tool', 'slot'), 'go': ('area',), 'assemble': ('count',),
            'fetch_product': ('count', 'area', 'tool')}.get(a, ())
    out = rules.intent(a)
    for k, v in (('tool', tool), ('slot', slot), ('area', area), ('count', count)):
        if k in keep:
            out[k] = v
    return out
