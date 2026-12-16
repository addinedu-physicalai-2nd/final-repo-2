import json

from assembly_robot_voice.announce import SAY, Announcer


def ev(task, e, msg=''):
    return json.dumps({'task': task, 'event': e, 'message': msg})


def st(**kw):
    s = {'state': 'idle', 'queue': [], 'd_id': '', 'stopped': False, 'occ_known': False, 'occ': {}, 'message': ''}
    s.update(kw)
    return json.dumps(s)


def test_assemble_three():
    a = Announcer()
    a.on_state(st(state='running', queue=['t1/1', 't1/2', 't1/3']))
    assert a.on_event(ev('t1/1', 'started')) == ['조립 3개 시작할게요.']
    assert a.on_event(ev('t1/1', 'done')) == []
    assert a.on_event(ev('t1/2', 'started')) == []
    assert a.on_event(ev('t1/2', 'done')) == []
    assert a.on_event(ev('t1/3', 'done')) == ['조립 3개 다 했어요.']


def test_assemble_one_and_fail():
    a = Announcer()
    assert a.on_event(ev('t2', 'started')) == ['조립 시작할게요.']
    assert a.on_event(ev('t2', 'done')) == ['조립 다 했어요.']
    a.on_state(st(queue=['t3/1', 't3/2']))
    a.on_event(ev('t3/1', 'started'))
    assert a.on_event(ev('t3/1', 'failed', '결합 실패 (E 초과) → 다시')) == ['조립에 실패했어요. 결합 실패']
    assert a.on_event(ev('t3/2', 'done')) == ['조립 끝났어요. 1개 성공, 1개 실패예요.']


def test_deliver():
    a = Announcer()
    a.on_state(st(d_id='d1'))
    assert a.on_event(ev('d1', 'started', '배달 3개')) == ['완성품 3개 실을게요.']
    assert a.on_event(ev('d1', 'done', '3/3개 실음')) == ['완성품 3개 다 실었어요.']
    assert a.on_event(ev('d2', 'started', '배달 2개')) == ['완성품 2개 실을게요.']
    assert a.on_event(ev('d2', 'canceled', '취소 (1/2개 실음)')) == [SAY['dlv_canceled']]


def test_cancel_assemble():
    a = Announcer()
    a.on_state(st(queue=['t4/1', 't4/2']))
    a.on_event(ev('t4/1', 'started'))
    assert a.on_event(ev('t4/1', 'canceled', 'cancel')) == ['조립을 취소했어요.']
    assert a.on_event(ev('t4/2', 'canceled', 'cancel')) == []


def test_pause_resume_wait():
    a = Announcer()
    a.on_state(st(state='running'))
    assert a.on_state(st(state='paused', stopped=True)) == [SAY['stopped']]
    assert a.on_state(st(state='paused', stopped=True)) == []
    assert a.on_state(st(state='running')) == [SAY['resumed']]
    assert a.on_state(st(state='paused', message='중단 뒤 부품 받기 → 확인 뒤 resume')) == ['확인이 필요해요. 중단 뒤 부품 받기']
    out = a.on_state(st(state='waiting', message='소켓 없음 플러그 없음  → 대기'))
    assert out == [SAY['resumed'], '소켓이 없어요, 플러그가 없어요. 채워 주세요.']
    assert a.on_state(st(state='waiting', message='소켓 없음 플러그 없음  → 대기')) == []
    assert a.on_state(st(state='waiting', message='소켓 없음 → 대기')) == []          # 플러그만 채워짐: 소켓은 이미 말함


def test_short_said_once():
    """부품 부족은 채워질 때까지 한 번만 (대기 → 다시 확인(진행) → 대기 를 반복해도)"""
    a = Announcer()
    occ = lambda s, p: {'socket': s, 'plug': p, 'product': [False] * 5}   # noqa: E731
    T, F = True, False
    empty = dict(occ_known=True, occ=occ([F] * 5, [T, F, F, F, F]))
    assert a.on_state(st(state='waiting', message='소켓 없음 → 대기', **empty)) == ['소켓이 없어요. 채워 주세요.']
    for _ in range(3):
        assert a.on_state(st(state='running', message='칸 확인', **empty)) == []
        assert a.on_state(st(state='waiting', message='소켓 없음 → 대기', **empty)) == []
    a.on_state(st(state='running', occ_known=True, occ=occ([T, F, F, F, F], [T, F, F, F, F])))   # 채움
    assert a.on_state(st(state='waiting', message='소켓 없음 → 대기', **empty)) == ['소켓이 없어요. 채워 주세요.']   # 다시 떨어지면 다시 말함


def test_stock():
    a = Announcer()
    occ = lambda s, p, prod: {'socket': s, 'plug': p, 'product': prod}   # noqa: E731
    T, F = True, False
    assert a.on_state(st(state='running', occ_known=True, occ=occ([T, T, F, F, F], [T, T, T, F, F], [T, F, F, F, F]))) == []
    assert a.on_state(st(state='running', occ_known=True, occ=occ([T, F, F, F, F], [T, T, F, F, F], [T, T, F, F, F]))) == [SAY['socket_one']]
    assert a.on_state(st(state='running', occ_known=True, occ=occ([T, F, F, F, F], [T, F, F, F, F], [T, T, T, T, T]))) == [SAY['plug_one'], SAY['product_full'] + '.']


def test_no_bare_stop_word():
    """5090 마이크가 들어도 명령이 되지 않게: '멈춰' 가 들어간 문장 없음"""
    assert not [k for k, v in SAY.items() if '멈춰' in v]
