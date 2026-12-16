"""mission_node 의 이벤트·상태(JSON) → 사람에게 읽어 줄 문장. ROS 없이 시험할 수 있게 노드와 나눔.

/mission/event  {"task":"c1216-5/2","event":"started|done|failed|canceled","message":"..."}
/mission/state  {"state":"idle|running|waiting|paused|error", "queue":[...], "d_id":"..", "stopped":bool,
                 "occ":{"socket":[..],"plug":[..],"product":[..]}, "occ_known":bool, "message":"..."}

조립 작업 하나(서버 명령 count n)는 mission 에서 "<id>/1" … "<id>/n" 으로 나뉘어 옴 → 묶어서 시작·끝만 말함.
배달(deliver)은 d_id 가 같은 이벤트. 시작 메시지 "배달 N개", 끝 메시지 "k/N개 실음".
"""
import json
import re

# 읽을 문장 (여기만 고치면 말이 바뀜)
SAY = {
    'asm_start': '조립 시작할게요.',
    'asm_start_n': '조립 {n}개 시작할게요.',
    'asm_done': '조립 다 했어요.',
    'asm_done_n': '조립 {n}개 다 했어요.',
    'asm_done_mixed': '조립 끝났어요. {ok}개 성공, {bad}개 실패예요.',
    'asm_failed': '조립에 실패했어요. {why}',
    'asm_canceled': '조립을 취소했어요.',
    'dlv_start': '완성품 {n}개 실을게요.',
    'dlv_done': '완성품 {n}개 다 실었어요.',
    'dlv_failed': '완성품 싣기에 실패했어요. {why}',
    'dlv_canceled': '완성품 싣기를 취소했어요.',
    'stopped': '정지했어요. 재개하거나 취소해 주세요.',
    'need_check': '확인이 필요해요. {why}',
    'resumed': '다시 시작할게요.',
    'error': '오류가 났어요. {why}',
    'no_socket': '소켓이 없어요',
    'no_plug': '플러그가 없어요',
    'product_full': '완성품 칸이 다 찼어요',
    'wait_tail': '. 채워 주세요.',
    'socket_one': '소켓이 한 개 남았어요.',
    'plug_one': '플러그가 한 개 남았어요.',
}
WHY_MAX = 30
SHORT = (('no_socket', '소켓 없음'), ('no_plug', '플러그 없음'), ('product_full', '꽉 참'))   # 대기 메시지 속 낱말


def short(why):
    """이유를 짧게: 화살표·괄호 뒤 설명은 빼고 앞부분만"""
    w = (why or '').split('→')[0]
    w = re.sub(r'\(.*?\)', '', w).strip(' .')
    return (w[:WHY_MAX] + '…') if len(w) > WHY_MAX else w


def _parent(task):
    return task.split('/')[0]


class Announcer:
    def __init__(self):
        self.st = {}                 # 마지막 상태
        self.asm = {}                # parent → {'n','ok','bad','said_fail'}
        self.dlv = set()             # 배달 task id
        self.gone = set()            # 취소로 끝난 조립 (남은 하위 작업 취소 이벤트는 다시 말 안 함)
        self.dlv_n = {}
        self.said_short = set()      # 이미 말한 부족 (no_socket / no_plug / product_full) — 채워질 때까지 다시 말 안 함
        self.prev_state = None
        self.left = None             # (소켓 수, 플러그 수, 빈 완성품 칸 수)

    # ------------------------------------------------------------ 이벤트
    def on_event(self, raw):
        try:
            e = json.loads(raw)
        except (ValueError, TypeError):
            return []
        task, ev, msg = e.get('task', ''), e.get('event', ''), e.get('message', '') or ''
        if not task or not ev:
            return []
        if task in self.dlv or task == self.st.get('d_id') or msg.startswith('배달'):
            return self._deliver(task, ev, msg)
        return self._assemble(task, ev, msg)

    def _deliver(self, task, ev, msg):
        self.dlv.add(task)
        m = re.search(r'(\d+)\s*/\s*(\d+)', msg) or re.search(r'배달\s*(\d+)', msg)
        if ev == 'started':
            n = int(m.group(1)) if m else 1
            self.dlv_n[task] = n
            return [SAY['dlv_start'].format(n=n)]
        if ev == 'done':
            n = int(m.group(1)) if m else self.dlv_n.get(task, 1)
            return [SAY['dlv_done'].format(n=n)]
        if ev == 'failed':
            return [SAY['dlv_failed'].format(why=short(msg)).strip()]
        if ev == 'canceled':
            return [SAY['dlv_canceled']]
        return []

    def _assemble(self, task, ev, msg):
        p = _parent(task)
        if p in self.gone:
            return []
        a = self.asm.get(p)
        out = []
        if a is None:
            q = self.st.get('queue') or []
            n = max(1, sum(1 for t in q if _parent(t) == p))
            if '/' in task:
                n = max(n, int(task.rsplit('/', 1)[1]))
            a = self.asm[p] = {'n': n, 'ok': 0, 'bad': 0, 'said_fail': False, 'said_cancel': False, 'started': False}
        if ev == 'started' and not a['started']:
            a['started'] = True
            out.append(SAY['asm_start_n'].format(n=a['n']) if a['n'] > 1 else SAY['asm_start'])
        elif ev == 'done':
            a['ok'] += 1
        elif ev == 'failed':
            a['bad'] += 1
            if not a['said_fail']:
                a['said_fail'] = True
                out.append(SAY['asm_failed'].format(why=short(msg)).strip())
        elif ev == 'canceled':
            if not a['said_cancel']:
                a['said_cancel'] = True
                out.append(SAY['asm_canceled'])
            self.gone.add(p)                     # 취소 → 끝으로 봄 (완료 문장은 안 함)
            self.asm.pop(p, None)
            return out
        if ev in ('done', 'failed') and a['ok'] + a['bad'] >= a['n']:
            if a['bad'] == 0:
                out.append(SAY['asm_done_n'].format(n=a['ok']) if a['n'] > 1 else SAY['asm_done'])
            elif a['ok'] > 0:
                out.append(SAY['asm_done_mixed'].format(ok=a['ok'], bad=a['bad']))
            self.asm.pop(p, None)
        return out

    # ------------------------------------------------------------ 상태
    def on_state(self, raw):
        try:
            s = json.loads(raw)
        except (ValueError, TypeError):
            return []
        out = []
        prev, self.st = self.st, s
        state = s.get('state', '')
        msg = s.get('message', '') or ''
        if state != self.prev_state:
            if state == 'paused':
                out.append(SAY['stopped'] if s.get('stopped') else SAY['need_check'].format(why=short(msg)).strip())
            elif state == 'error':
                out.append(SAY['error'].format(why=short(msg)).strip())
            elif self.prev_state == 'paused' and state in ('running', 'waiting'):
                out.append(SAY['resumed'])
        self._clear_short(s, state, msg)
        if state == 'waiting':
            new = [k for k, w in SHORT if w in msg and k not in self.said_short]
            if new:
                out.append(', '.join(SAY[k] for k in new) + SAY['wait_tail'])
                self.said_short.update(new)
        out += self._stock(s, state)
        self.prev_state = state
        return out

    def _clear_short(self, s, state, msg):
        """부족이 풀렸으면 다시 말할 수 있게. 대기 ↔ 진행을 오가도(다시 확인할 때마다) 같은 부족은 한 번만 말함
        풀림: 칸 상태로 채워진 게 보임 (소켓·플러그 1개 이상, 완성품 빈 칸 1개 이상) 또는 대기 메시지에서 그 부족이 빠짐"""
        occ = s.get('occ') or {}
        have = {'no_socket': any(occ.get('socket', [])), 'no_plug': any(occ.get('plug', [])),
                'product_full': not all(occ.get('product', [True]))} if s.get('occ_known') else {}
        for k, w in SHORT:
            if k in self.said_short and (have.get(k) or (state == 'waiting' and w not in msg)):
                self.said_short.discard(k)

    def _stock(self, s, state):
        """칸 상태: 소켓·플러그가 한 개 남았을 때, 완성품 칸이 다 찼을 때 (줄어들 때만, 켤 때는 기준만 잡음)"""
        if not s.get('occ_known'):
            return []
        occ = s.get('occ') or {}
        now = (sum(1 for v in occ.get('socket', []) if v), sum(1 for v in occ.get('plug', []) if v),
               sum(1 for v in occ.get('product', []) if not v))
        before, self.left = self.left, now
        if before is None or state == 'waiting':          # 대기 중이면 위 '없어요' 문장이 대신함
            return []
        out = []
        if now[0] == 1 and before[0] > 1:
            out.append(SAY['socket_one'])
        if now[1] == 1 and before[1] > 1:
            out.append(SAY['plug_one'])
        if now[2] == 0 and before[2] > 0:
            out.append(SAY['product_full'] + '.')
        return out
