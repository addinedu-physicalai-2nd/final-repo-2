"""팔 노드 파이썬 ↔ C++ 비교용 정답 (12-14, C++ 전환 ④).

파이썬 arm_core.py (경로·계획·범위·경계) + arm_node.py 의 판단 메서드 (begin·on_connect·send_traj 점 손보기)
+ arm_bridge (arm_event·SAY) 가 정답. 임의 tray_seq 와 상황을 돌려 →
mobile_robot_arm/test/arm_golden.json. C++ gtest(test_arm_core) 가 같은 입력으로 같은 값을 내는지 본다.
  python3 tests/arm_golden.py        (파이썬을 바꾸면 다시 만들기)
"""
import json
import math
import os
import random
import sys
import threading
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'mobile_robot_arm'))


def _stub(name, **attrs):
    m = sys.modules.get(name) or types.ModuleType(name)
    for k, v in attrs.items():
        setattr(m, k, v)
    sys.modules[name] = m
    return m


class _Any:
    def __init__(self, *a, **k):
        pass


# ROS 없이 arm_node 를 import 만 (판단 메서드를 가짜 self 로 부름)
for n in ('rclpy', 'rclpy.action', 'rclpy.callback_groups', 'rclpy.executors', 'rclpy.node', 'std_msgs', 'std_msgs.msg',
          'std_srvs', 'std_srvs.srv'):
    _stub(n)
_stub('rclpy.action', ActionClient=_Any, ActionServer=_Any, CancelResponse=_Any, GoalResponse=_Any)
_stub('rclpy.callback_groups', ReentrantCallbackGroup=_Any)
_stub('rclpy.executors', MultiThreadedExecutor=_Any)
_stub('rclpy.node', Node=_Any)
_stub('std_msgs.msg', String=_Any, Bool=_Any)
_stub('std_srvs.srv', SetBool=_Any, Trigger=_Any)

from mobile_robot_arm import arm_core as core  # noqa: E402
from mobile_robot_arm import arm_node as an  # noqa: E402
from mobile_robot_arm.arm_bridge import SAY, arm_event  # noqa: E402
from mobile_robot_arm.joint_units import lerobot_to_rad, rad_to_lerobot  # noqa: E402

OUT = os.path.join(ROOT, 'mobile_robot_arm', 'test', 'arm_golden.json')
ARM, MOTORS = core.ARM, core.MOTORS
STATES = ['idle', 'moving_support', 'supporting', 'moving_done', 'moving_run', 'holding', 'stopped', 'error',
          'offline', 'moving_policy', 'tracking']


def pose(rng, base=None, spread=30.0, wide=False):
    if base is None:
        q = {m: rng.uniform(-100, 100) if wide else rng.uniform(-60, 60) for m in ARM}
    else:
        q = {m: base[m] + rng.uniform(-spread, spread) for m in ARM}
    q['gripper'] = rng.choice([rng.uniform(5, 60), 10.0, 58.0, 47.0, rng.uniform(0, 100)])
    if rng.random() < 0.05:                                 # 경계 가까이 / 넘음
        m = rng.choice(ARM)
        q[m] = rng.choice([-1, 1]) * rng.uniform(95, 106)
    return {k: round(v, rng.choice([1, 2, 6])) for k, v in q.items()}   # 파일처럼 짧은 수 + 긴 수


def make_seq(rng):
    home = pose(rng, spread=0)
    home = {m: rng.uniform(-30, 30) for m in ARM}
    home['gripper'] = 58.0
    d = {}

    def path(n, grip_at=None, open_at=None, start=home, spread=25.0):
        pts, q = [], dict(start)
        for i in range(n):
            if i:
                q = pose(rng, q, spread)
            w = {'q': dict(q)}
            if grip_at is not None and i == grip_at:
                w['grip'] = 'close'
            if open_at is not None and i == open_at:
                w['grip'] = 'open'
            if rng.random() < 0.3:
                w['slow'] = rng.random() < 0.8
            pts.append(w)
        return pts

    keys = ['cycle', 'pick_slot1', 'pick_slot2', 'release', 'give', 'give_grid', 'give_limits', 'pick_driver']
    rng.shuffle(keys)
    for k in keys:
        if rng.random() < 0.15:
            continue
        if k == 'cycle':
            d[k] = path(rng.randint(4, 10), open_at=rng.choice([None, 3]))
        elif k.startswith('pick_'):
            d[k] = path(rng.randint(3, 8), grip_at=rng.choice([None, 2, 4]), open_at=rng.choice([None, None, 6]))
        elif k == 'release':
            d[k] = path(rng.randint(2, 5), open_at=0)
        elif k == 'give':
            d[k] = [{'q': pose(rng, home, 40)}]
        elif k == 'give_grid':
            g = pose(rng, home, 40)
            d[k] = [{'q': pose(rng, g, 8), 'slow': True} for _ in range(rng.randint(1, 6))]
        else:
            d[k] = [{'q': pose(rng, home, 40)} for _ in range(2)]
    if rng.random() < 0.1:
        d['empty_one'] = []
    return d


def P(path):
    return None if path is None else [[[q[m] for m in MOTORS], bool(s)] for q, s in path]


def Q(q):
    return None if q is None else [q[m] for m in MOTORS]


def plan_out(steps):
    out = []
    for s in steps:
        if s[0] == 'traj':
            out.append({'k': 'traj', 'seg': [[Q(q), t] for q, t in s[1]]})
        elif s[0] == 'grip':
            out.append({'k': 'grip', 'q': Q(s[1]), 'sec': s[2]})
        else:
            out.append({'k': 'wait', 'sec': s[1]})
    return out


def near(rng, d, cur_wide=False):
    """경로 점 근처 자세 (home_path·begin 이 길을 찾게) 또는 아무 데."""
    pts = [w['q'] for v in d.values() for w in v if 'q' in w]
    if pts and not cur_wide and rng.random() < 0.8:
        return pose(rng, rng.choice(pts), rng.choice([0.0, 3.0, 12.0, 40.0]))
    return pose(rng, wide=True)


class Rec:
    def __init__(self):
        self.calls = []


def fake_node(d, state, kind, grip_cmd, hold_q, cur, busy=False, seq_name='cycle', support_end=6, release=True):
    f = types.SimpleNamespace()
    f.state, f.kind, f.grip_cmd, f.hold_q = state, kind, grip_cmd, hold_q
    f.seq_name, f.support_end, f.release_at_home = seq_name, support_end, release
    f.reader = types.SimpleNamespace(pose=lambda: None if cur is None else dict(cur))
    f.busy = lambda: busy
    f.rec = []
    f.torque_set = lambda on, timeout=3.0: f.rec.append(['torque', on]) or True

    def set_(s, msg=''):
        f.rec.append(['set', s, msg])
        f.state = s
    f.set = set_
    f.holding_tool = lambda q: an.ArmNode.holding_tool(f, q)
    return f


def build():
    rng = random.Random(20261214)
    out = {'seqs': [], 'misc': {}}
    for si in range(30):
        d = make_seq(rng)
        text = json.dumps(d, ensure_ascii=False)
        d = json.loads(text)
        core.load = lambda path=None, _d=d: json.loads(json.dumps(_d))     # begin·on_connect 가 읽는 파일
        sc = {'text': text, 'home_pose': Q(core.home_pose(d)), 'cases': []}
        cur0 = near(rng, d)
        env = core.envelope(d, cur0)
        sc['env'] = {'cur': Q(cur0), 'env': None if env is None else [list(env[m]) for m in ARM],
                     'env0': None if core.envelope(d) is None else [list(core.envelope(d)[m]) for m in ARM],
                     'setup': None if core.setup_envelope(d, cur0) is None else [list(core.setup_envelope(d, cur0)[m]) for m in ARM]}
        names = list(d) + ['nope']
        sc['load_path'] = []
        for n in names:
            for rev in (False, True):
                for hold in (False, True):
                    sc['load_path'].append([n, rev, hold, P(core.load_path(d, n, rev, hold))])
        # home_path
        sc['home'] = []
        for _ in range(25):
            cur = near(rng, d)
            g = rng.choice([None, 10.0, 10.4, 58.0, 30.0])
            se = rng.choice([6, 2, 0, 20])
            sn = rng.choice(['cycle', 'cycle', 'nope'])
            path, err = core.home_path(d, cur, g, sn, se)
            sc['home'].append({'cur': Q(cur), 'g': g, 'se': se, 'sn': sn, 'path': P(path), 'err': err,
                               'at_home': core.at_home(cur, d)})
        # direct_path
        sc['direct'] = []
        for _ in range(20):
            cur = near(rng, d)
            base = rng.choice([w['q'] for w in d.get('give_grid', []) + d.get('give', [])] or [cur])
            wps = [({m: base[m] + rng.uniform(-6, 6) * rng.choice([0.2, 1, 3]) for m in ARM},
                    rng.choice([None, 47.0, 10.0]), rng.random() < 0.5) for _ in range(rng.randint(1, 4))]
            g = rng.choice([10.0, 58.0, 33.3])
            setup = rng.random() < 0.3
            path, err = core.direct_path(d, cur, wps, g, setup)
            sc['direct'].append({'cur': Q(cur), 'wps': [[[w[m] for m in ARM], gg, s] for w, gg, s in wps],
                                 'g': g, 'setup': setup, 'path': P(path), 'err': err})
        # plan (저장된 경로·home 길·임의 길)
        sc['plan'] = []
        cands = [core.load_path(d, n, r, h) for n in d for r in (False, True) for h in (False, True)]
        cands = [c for c in cands if c]
        for _ in range(15):
            if cands and rng.random() < 0.8:
                path = rng.choice(cands)
            else:
                path = [(pose(rng, wide=True), rng.random() < 0.5) for _ in range(rng.randint(0, 5))]
            cur = near(rng, d)
            g = rng.choice([None, 10.0, 58.0, 40.0])
            speed = rng.choice([1.0, 1.5, 0.5, 0.05, 2.7])
            sc['plan'].append({'cur': Q(cur), 'path': P(path), 'g': g, 'speed': speed,
                               'steps': plan_out(core.plan(cur, path, g, speed)), 'limits': core.check_limits(path)})
        # begin (가짜 self 로 실제 arm_node.begin)
        sc['begin'] = []
        for _ in range(60):
            cmd = rng.choice(['support', 'done', 'home', 'run', 'run', 'run'])
            state = rng.choice(STATES + ['idle', 'holding', 'stopped', 'supporting'] * 3)
            kind = rng.choice(['tray', 'run', 'policy'])
            grip_cmd = rng.choice([None, 10.0, 58.0, 47.0])
            cur = None if rng.random() < 0.03 else near(rng, d)
            hold_q = rng.choice([None, cur, {m: rng.uniform(-50, 50) for m in ARM}]) if cur else None
            busy = rng.random() < 0.05
            se = rng.choice([6, 6, 2, 0, 30])
            req = {}
            if cmd == 'run':
                r = rng.random()
                if r < 0.15:
                    req['open_here'] = True
                elif r < 0.4:
                    base = rng.choice([w['q'] for w in d.get('give_grid', []) + d.get('give', [])] or [cur or pose(rng)])
                    req['waypoints'] = [({m: base[m] + rng.uniform(-5, 5) for m in ARM}, rng.choice([None, 47.0]),
                                         rng.random() < 0.5) for _ in range(rng.randint(1, 3))]
                    req['setup'] = rng.random() < 0.3
                else:
                    req['seq'] = rng.choice(list(d) + ['nope'])
                    req['reverse'] = rng.random() < 0.4
                    req['start'] = rng.choice([1, 1, 0, 2, 3, -1])
                    req['end'] = rng.choice([0, 0, 3, 5, -2])
                req['after'] = rng.choice(['holding', 'idle', '', 'bad'])
            f = fake_node(d, state, kind, grip_cmd, hold_q, cur, busy, 'cycle', se, rng.random() < 0.9)
            try:
                job, why = an.ArmNode.begin(f, cmd, dict(req) if cmd == 'run' else None)
            except KeyError:                    # 받치는 중인데 cycle 경로가 없음 (실제로는 없는 상황, 파이썬은 예외)
                continue
            sc['begin'].append({
                'cmd': cmd, 'state': state, 'kind': kind, 'grip_cmd': grip_cmd,
                'hold_q': None if hold_q is None else [hold_q[m] for m in ARM] + [hold_q.get('gripper', 0.0)],
                'cur': Q(cur), 'busy': busy, 'se': se, 'release': f.release_at_home,
                'req': {'seq': req.get('seq', ''), 'reverse': req.get('reverse', False), 'start': req.get('start', 1),
                        'end': req.get('end', 0), 'after': req.get('after', 'holding'), 'open_here': req.get('open_here', False),
                        'setup': req.get('setup', False),
                        'waypoints': [[[w[m] for m in ARM], g, s] for w, g, s in req.get('waypoints', [])]},
                'ok': job is not None, 'path': P(job[0]) if job else None, 'moving': job[1] if job else '',
                'after': job[2] if job else '', 'why': why, 'rec': f.rec})
        out['seqs'].append(sc)

    # on_connect (처음·다시 연결)
    conn = []
    for sc in out['seqs']:
        d = json.loads(sc['text'])
        core.load = lambda path=None, _d=d: json.loads(json.dumps(_d))
        for _ in range(10):
            h = core.home_pose(d)
            if h and rng.random() < 0.6:
                q = {m: v + rng.uniform(-12, 12) for m, v in h.items()}
            else:
                q = near(rng, d)
            q['gripper'] = rng.choice([58.0, 20.0, 53.9, 54.0, q['gripper']])
            resume = rng.choice([None, 'idle', 'stopped'])
            g0 = rng.choice([None, 10.0, 58.0])
            f = fake_node(d, 'offline', 'tray', g0, None, q, False, 'cycle', 6, rng.random() < 0.9)
            f.resume, f.torque, f.torque_any = resume, rng.choice([True, False]), rng.choice([True, False, None])
            f.stop_evt, f.connecting = threading.Event(), True
            sent = []
            f.send_traj = lambda seg, gripper_only=False, hold_only=False, _s=sent: _s.append([[Q(x), t] for x, t in seg]) or (True, '')
            torque, torque_any = f.torque, f.torque_any
            an.ArmNode.on_connect(f)
            conn.append({'text_i': out['seqs'].index(sc), 'q': Q(q), 'resume': resume or '', 'g': g0,
                         'release': f.release_at_home, 'torque': torque, 'torque_any': torque_any,
                         'rec': f.rec, 'grip_cmd': f.grip_cmd, 'hold_q': Q(f.hold_q), 'sent': sent})
    out['connect'] = conn

    # send_traj 점 손보기 (컨트롤러에 보내기 직전)
    prep = []
    for _ in range(300):
        seg = [(pose(rng, wide=True), round(rng.uniform(0, 5), 3)) for _ in range(rng.randint(1, 4))]
        if rng.random() < 0.5:
            seg[0][0]['gripper'] = rng.choice([10.0, 10.5, 10.6, 3.0])
        go, ho = rng.choice([(False, False), (True, False), (False, True)])
        g = rng.choice([None, 10.0, 58.0, 10.5])
        cur = None if rng.random() < 0.1 else pose(rng, wide=True)
        f = types.SimpleNamespace(grip_cmd=g, reader=types.SimpleNamespace(pose=lambda c=cur: None if c is None else dict(c)))
        cap = []
        f._goal = lambda names, pts, index=None, _c=cap: _c.append(list(pts))
        f._send = lambda client, goal: None
        f.jtc_g = f.jtc = None
        an.ArmNode.send_traj(f, seg, gripper_only=go, hold_only=ho)
        prep.append({'seg': [[Q(q), t] for q, t in seg], 'go': go, 'ho': ho, 'g': g, 'cur': Q(cur),
                     'pts': [[Q(q), t] for q, t in cap[0]]})
    out['prepare'] = prep

    m = out['misc']
    m['wrap'] = []
    for _ in range(400):
        a, b = pose(rng, wide=True), pose(rng, wide=True)
        if rng.random() < 0.3:
            for k in ARM:
                a[k] = rng.choice([-1, 1]) * rng.uniform(60, 100)
                b[k] = -a[k] + rng.uniform(-30, 30)
        m['wrap'].append([Q(a), Q(b), core.wrap_risk(a, b)])
    m['slice'] = []
    for n in range(0, 8):
        path = [({k: float(i) for k in MOTORS}, False) for i in range(n)]
        for s in (-3, -1, 0, 1, 2, 5, 9):
            for e in (-4, -1, 0, 1, 3, 7, 12):
                m['slice'].append([n, s, e, [int(q['gripper']) for q, _ in core.slice_path(path, s, e)]])
    m['lend'] = [[st, b, k, core.lend_refusal(st, b, k)] for st in STATES for b in (False, True)
                 for k in ('', 'tray', 'run', 'policy')]
    m['held'] = [[st, k, g, core.held(st, k, g)] for st in STATES for k in ('tray', 'run', 'policy')
                 for g in (None, 10.0, 10.5, 10.6, 58.0)]
    m['grip'] = [[x, core.lend_grip_cmd(x)] for x in (0.0, 10.0, 53.9, 54.0, 54.1, 58.0, 99.0)]
    m['event'] = [[a or '', b, list(arm_event(a, b)) if arm_event(a, b) else None] for a in [None, ''] + STATES for b in STATES]
    m['say'] = [[s, SAY.get(s, '지금은 할 수 없어요.')] for s in STATES + ['x']]
    m['rad'] = []
    for _ in range(300):
        i = rng.randrange(6)
        u = rng.uniform(-110, 110) if i < 5 else rng.uniform(-5, 105)
        r = rng.uniform(-4, 4)
        m['rad'].append([i, u, lerobot_to_rad(MOTORS[i], u), r, rad_to_lerobot(MOTORS[i], r)])
    m['dur'] = []
    for _ in range(300):
        t = rng.choice([rng.uniform(0, 30), round(rng.uniform(0, 30), 3), round(rng.uniform(0, 30), 3) + 0.05, 0.05, 0.2])
        m['dur'].append([t, int(t), int((t % 1) * 1e9)])
    m['round'] = []
    for _ in range(2000):
        x = rng.choice([rng.uniform(0, 50), rng.randint(0, 50000) / 1000 + 0.0005, rng.uniform(0, 1) / 0.37])
        m['round'].append([x, round(x, 3)])
    m['holding_tool'] = []
    for _ in range(100):
        q = None if rng.random() < 0.2 else pose(rng)
        g = rng.choice([None, 10.0, 10.5, 10.6, 58.0])
        f = types.SimpleNamespace(grip_cmd=g)
        m['holding_tool'].append([Q(q), g, an.ArmNode.holding_tool(f, q)])

    return out


def dump(out):
    return json.dumps(out, ensure_ascii=False, separators=(',', ':'))


def main():
    out = build()
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, 'w') as fo:
        fo.write(dump(out))
    conn, prep = out['connect'], out['prepare']
    nb = sum(len(s['begin']) for s in out['seqs'])
    print(f'{OUT}: tray_seq {len(out["seqs"])}개, begin {nb}, connect {len(conn)}, prepare {len(prep)}, '
          f'ok begin {sum(b["ok"] for s in out["seqs"] for b in s["begin"])}')


if __name__ == '__main__':
    main()
