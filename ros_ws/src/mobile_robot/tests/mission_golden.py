"""임무 파이썬 ↔ C++ 비교용 정답 (12-14, C++ 전환 ⑤).

파이썬 fetch_mission.py (가져와줘·넣어줘·정리) 가 정답. 가짜 io 가 임의로(씨앗 고정) 답하며 **임무가 부른 순서·인자·받은 답**을
모두 적음 → mobile_robot_mission/test/mission_golden.json. C++ gtest 는 같은 설정으로 C++ 임무를 돌리며, 가짜 io 가
이 기록을 되돌려 주고 부른 순서·인자가 한 글자도 같은지 본다 (말·사건·로그·팔 명령·기록 모두).
  - now() 는 기록하지 않음: 양쪽 가짜가 같은 시계(sleep 으로만 감)를 씀
  - cancelled() 도 기록하지 않음: '몇 번째 호출 뒤에 멈춰' 규칙을 양쪽이 같게 씀
그 밖에 handover 계산·당김 판단(wait_take)·요청 처리·steer·Stall 정답도 같이.
  python3 tests/mission_golden.py        (파이썬을 바꾸면 다시 만들기)
"""
import json
import math
import os
import random
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for p in ('mobile_robot_mission', 'mobile_robot_common', 'mobile_robot_arm'):
    sys.path.insert(0, os.path.join(ROOT, p))

from mobile_robot_mission import fetch_mission as fm  # noqa: E402
from mobile_robot_common import handover as ho  # noqa: E402

FIXED_TIME = types.SimpleNamespace(strftime=lambda f: 'T')     # 기록 시각 고정 (C++ 가짜 io 도 'T'). build() 동안만

OUT = os.path.join(ROOT, 'mobile_robot_mission', 'test', 'mission_golden.json')
ARM5 = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
MOTORS = ARM5 + ['gripper']
HAND = {'hfov': 70.0, 'deadband': 4.0, 'max_turn': 20.0, 'turn_sign': 1.0, 'look_sec': 6.0, 'grace_sec': 2.0,
        'dir_tol': 20.0, 'search_offsets': [30.0, -30.0], 'settle_sec': 0.3, 'peek_sec': 1.0, 'react_sec': 1.5,
        'min_give_dist': 0.6}


def J(x):
    return json.loads(json.dumps(x, ensure_ascii=False))


def q6(rng, base=None, s=20.0):
    q = {m: round(rng.uniform(-60, 60) if base is None else base[m] + rng.uniform(-s, s), rng.choice([1, 3, 6]))
         for m in ARM5}
    q['gripper'] = rng.choice([58.0, 10.0, 47.0, round(rng.uniform(5, 60), 2)])
    return q


def make_tray(rng):
    home = q6(rng)
    t = {}
    for n in ('pick_slot1', 'pick_slot2'):
        k = rng.choice([7, 7, 7, 8, 3, 4])
        pts, q = [], dict(home)
        for i in range(k):
            if i:
                q = q6(rng, q, 15)
            pts.append({'q': dict(q), 'slow': rng.random() < 0.3})
        t[n] = pts
    t['give'] = [{'q': q6(rng, home, 30), 'slow': rng.random() < 0.5} for _ in range(rng.randint(1, 3))]
    t['release'] = [{'q': q6(rng, home, 30)} for _ in range(3)]
    g = q6(rng, home, 30)
    t['give_grid'] = [{'q': q6(rng, g, 8)} for _ in range(rng.choice([2, 2, 3]))]
    for k in list(t):
        if k != 'pick_slot1' and k != 'pick_slot2' and rng.random() < 0.08:
            t[k] = []
    return t


def person(rng, dx, reach, noise, w=640):
    """손 카메라 화면의 사람 한 명. reach = 'r'/'l'/'both'/'none'."""
    cx = w / 2 + dx
    n = lambda: rng.uniform(-noise, noise)   # noqa: E731
    conf = lambda: rng.choice([0.9, 0.9, 0.9, 0.3]) if rng.random() < 0.15 else 0.9   # noqa: E731
    p = {'id': rng.choice([1, 2, 7]), 'box': [cx - 90, 20, cx + 90, 470]}
    p['ls'], p['rs'] = [cx - 50 + n(), 150 + n(), conf()], [cx + 50 + n(), 150 + n(), conf()]
    p['lh'], p['rh'] = [cx - 40 + n(), 330 + n(), conf()], [cx + 40 + n(), 330 + n(), conf()]
    for sd, sx in (('l', -1), ('r', 1)):
        up = reach in (sd, 'both')
        p[sd + 'e'] = [cx + sx * 60 + n(), 230 + n(), conf()]
        p[sd + 'w'] = [cx + sx * 70 + n(), (200 if up else 310) + n(), conf()]
    if rng.random() < 0.1:
        p['ls'][2] = p['rs'][2] = 0.05               # 어깨가 화면 위로 잘림 (forearm_score 쪽). 키는 늘 다 있음 (raised_hand_node)
    return p


class FakeIO:
    def __init__(self, rng, tray, calib, mode, clean=False):
        self.rng, self.tray, self.calib, self.mode = rng, tray, calib, mode
        self.clean = clean                            # 대체로 정상인 판 (팔·경로·카메라 실패 드묾): 끝까지 가는 길을 충분히 보려고
        self.trace, self.t = [], 1000.0
        self.cancel_at = None if clean else rng.choice([None, None, None, rng.randint(3, 60)])
        self.cancel = False
        self.last_after = 'holding'
        self.use_pull = rng.random() < 0.7
        self.dist_tol, self.dist_max_move = 0.08, 0.40
        self.last_drive_yaw = 0.0
        self.last_said = ''
        self.dx = rng.choice([0.0, 30.0, -60.0]) if clean else rng.choice([0.0, 30.0, -60.0, 250.0, -250.0])
        self.reach = rng.choice(['r', 'l']) if clean else rng.choice(['r', 'r', 'l', 'both', 'none'])
        self.noise = 2.0 if clean else rng.choice([2.0, 2.0, 2.0, 8.0, 40.0])
        self.p_none = 0.0 if clean else rng.choice([0.0, 0.0, 0.0, 0.1, 0.5, 1.0])

    def ok(self, p):
        """정상 확률 p (clean 판은 거의 늘 정상)."""
        return self.rng.random() < (1 - (1 - p) / 10 if self.clean else p)

    def _rec(self, fn, args, ret=None, **more):
        e = {'fn': fn, 'args': J(args), 'ret': J(ret)}
        e.update(more)
        self.trace.append(e)
        if self.cancel_at is not None and len(self.trace) - 1 == self.cancel_at:
            self.cancel = True
        return ret

    def pick(self, opts, weights=None):
        return self.rng.choices(opts, weights=weights)[0]

    # ---- 기록하지 않는 것 ----
    def now(self):
        return self.t

    def cancelled(self):
        return self.cancel

    # ---- 기록하는 것 ----
    def set_state(self, s):
        self._rec('set_state', [s])

    def say(self, text):
        self.last_said = text
        self._rec('say', [text])

    def log(self, text):
        self._rec('log', [text])

    def event(self, icon, text):
        self._rec('event', [icon, text])

    def arm_state(self):
        return self._rec('arm_state', [], 'idle' if self.ok(0.83) else self.pick(['offline', 'holding']))

    def has_path(self, name):
        return self._rec('has_path', [name], self.ok(0.94))

    def arm_run(self, seq, after, reverse=False, **extra):
        self.last_after = after
        ok = self.ok(0.95)
        return tuple(self._rec('arm_run', dict(seq=seq, after=after, reverse=reverse, **extra),
                               [ok, '' if ok else '거절: 범위 밖']))

    def arm_wait(self):
        return self._rec('arm_wait', [], self.last_after if self.ok(0.88) else self.pick(['stopped', 'error', 'idle', 'holding']))

    def run_policy(self, name, tool, slot):
        if self.rng.random() < 0.05:
            return self._rec('run_policy', [name, tool, slot], None)
        reasons = {'grasp': (['ok', 'empty', 'timeout', 'too_deep', 'too_far', 'slow', 'no_model', 'busy', 'stopped',
                              'stopped_holding', 'lost', 'error'], [12, 3, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1]),
                   'receive': (['ok', 'timeout', 'no_model', 'stopped', 'lost'], [8, 2, 1, 1, 1]),
                   'check': (['ok', 'empty'], [3, 1])}.get(name, (['ok', 'error'], [8, 1]))
        r = self.pick(*reasons)
        return self._rec('run_policy', [name, tool, slot],
                         {'success': r == 'ok', 'reason': r, 'message': f'{name} {r} 메시지'})

    def wait_take(self, timeout, remind=None):
        got = self.pick(['pull', 'confirm', 'timeout', 'cancel', 'hot', 'slip', 'weird'], [6, 3, 2, 1, 1, 1, 1])
        call = remind is not None and self.rng.random() < 0.5
        self._rec('wait_take', [timeout, remind[0] if remind else None], got, remind=call)
        if call:
            remind[1]()
        return got

    def path_q(self, name):
        return self._rec('path_q', [name], [w['q'] for w in self.tray.get(name, [])])

    def path_slow(self, name):
        flags = [bool(w.get('slow', False)) for w in self.tray.get(name, [])]
        if self.rng.random() < 0.1:
            flags = flags[:-1]
        return self._rec('path_slow', [name], flags)

    def hand_calib(self):
        return self._rec('hand_calib', [], self.calib)

    def arm_pose(self):
        q = None if self.rng.random() < 0.05 else {m: round(self.rng.uniform(-50, 50), 3) for m in ARM5}
        return self._rec('arm_pose', [], q)

    def arm_sense(self):
        r = self.rng.random()
        s = {} if r < 0.1 else {'grip_pos': round(self.rng.uniform(46.0, 51.0), 2)}
        return self._rec('arm_sense', [], s)

    def hand_frame(self):
        r = self.rng.random()
        if r < self.p_none * 0.5:
            m = None
        elif r < self.p_none:
            m = {'w': 640, 'people': []}
        else:
            m = {'w': 640, 'people': [person(self.rng, self.dx, self.reach, self.noise)]}
            if self.rng.random() < 0.1:
                m['people'].append(person(self.rng, -self.dx, 'none', 5.0))
                m['people'][-1]['box'] = [0, 0, 50, 50]
        return self._rec('hand_frame', [], m)

    def sleep(self, sec):
        self.t += sec
        self._rec('sleep', [sec])

    def hand_camera_ok(self):
        return self._rec('hand_camera_ok', [], self.ok(0.9))

    def hand_camera_paused(self):
        return self._rec('hand_camera_paused', [], self.rng.random() < 0.5)

    def front_sees_person(self):
        return self._rec('front_sees_person', [], self.rng.random() < 0.2)

    def person_dist(self):
        return self._rec('person_dist', [], self.pick([1.0, 1.1, 0.7]) if self.clean else self.pick([None, 0.4, 0.7, 1.0, 1.1, 1.3, 2.5]))

    def drive_to(self, target):
        self.last_drive_yaw = self.pick([0.0, 3.5, -12.0])
        r = self.pick([[True, ''], [False, '멈춤'], [False, '사람을 놓침']], [5, 1, 1])
        return tuple(self._rec('drive_to', [target], r, yaw=self.last_drive_yaw))

    def turn(self, deg):
        return self._rec('turn', [deg], self.ok(0.9))

    def follow_off(self):
        return self._rec('follow_off', [], self.ok(0.95))

    def record(self, cmd):
        self._rec('record', [cmd])

    def mission_record(self, rec):
        self._rec('mission_record', [rec])

    def slot_put(self, slot):
        return self._rec('slot_put', [slot], self.pick([None, {'how': 'coord', 't': 'x'}]))

    def set_slot_put(self, slot, how):
        self._rec('set_slot_put', [slot, how])


def scenario(i):
    rng = random.Random(1000 + i)
    tray = make_tray(rng)
    calib = rng.choice([None, {'u_ref': 320.0 + rng.uniform(-40, 40), 'w': 640,
                                'points': [{'i': 1, 'v': 110.0}, {'i': 2, 'v': 290.0}] +
                                ([{'i': 3, 'v': 200.0}] if rng.random() < 0.3 else []),
                                'dist': rng.choice([1.0, 0.8, 2.0, None, 1.0])}])
    if calib and calib['dist'] is None:
        del calib['dist']
    kind = rng.choice(['fetch', 'fetch', 'fetch', 'store', 'store', 'recover'])
    clean = i % 4 == 0
    if clean and calib is None:
        calib = {'u_ref': 320.0, 'w': 640, 'points': [{'i': 1, 'v': 110.0}, {'i': 2, 'v': 290.0}], 'dist': 1.0}
    if clean:
        tray['give_grid'] = tray['give_grid'] or [{'q': q6(rng)} for _ in range(2)]
    io = FakeIO(rng, tray, calib, kind, clean)
    cfg = {'clean': clean, 'kind': kind, 'tray': tray, 'calib': calib, 'cancel_at': io.cancel_at, 'use_pull': io.use_pull}
    hand = dict(HAND) if clean or rng.random() < 0.6 else None
    cfg['hand'] = hand
    if kind == 'fetch':
        tool = rng.choice(['driver', 'hammer', 'axe', 'wrench'])
        slot = rng.choice([1, 2, None])
        pick = f'pick_slot{slot}' if slot else rng.choice(['pick_slot1', 'pick_hammer'])
        o = dict(take_timeout=30.0, grasp_min=48.2, hand=hand, pick=pick, slot=slot, policy=rng.random() < 0.6,
                 approach_up=rng.choice([0.3, 0.0]), start_up=rng.choice([0.1, 0.0]))
        cfg.update(tool=tool, opts={k: v for k, v in o.items() if k != 'hand'})
        m = fm.FetchMission(io, tool, **o)
        result = m.run()
    elif kind == 'store':
        tool = rng.choice(['driver', '', 'hammer', 'saw'])
        slot = rng.choice([1, 2])
        o = dict(take_timeout=30.0, grasp_min=48.2, hand=hand)
        cfg.update(tool=tool, slot=slot, pick=f'pick_slot{slot}', opts={'take_timeout': 30.0, 'grasp_min': 48.2})
        m = fm.StoreMission(io, tool, slot, f'pick_slot{slot}', **o)
        result = m.run()
    else:
        tool = rng.choice(['driver', 'hammer'])
        slot = rng.choice([1, 2, None])
        a = dict(gave=rng.choice([False, 'give', 'pose']), yaw=rng.choice([0.0, 0.5, 12.0, -25.0]),
                 pick=rng.choice(['pick_slot1', 'pick_slot2', None]), slot=slot,
                 by_policy=rng.random() < 0.4, policy_mid=rng.random() < 0.3, near_slot=rng.random() < 0.3)
        cfg.update(tool=tool, recover=a)
        result = fm.recover(io, tool, a['gave'], a['yaw'], a['pick'], slot=a['slot'], by_policy=a['by_policy'],
                            policy_mid=a['policy_mid'], near_slot=a['near_slot'])
        m = None
    out = {'cfg': cfg, 'trace': io.trace, 'result': result}
    if m is not None:
        out['after'] = {'gave': m.gave or '', 'hand_yaw': m.hand_yaw, 'by_policy': m.by_policy,
                        'policy_mid': m.policy_mid, 'near_slot': m.near_slot}
    return out


def handover_cases():
    rng = random.Random(77)
    out = []
    for _ in range(400):
        p = person(rng, rng.uniform(-200, 200), rng.choice(['r', 'l', 'both', 'none']), rng.choice([2.0, 30.0]))
        if rng.random() < 0.2:
            for k in ('ls', 'rs', 'lh', 'rh'):
                if k in p:
                    p[k][2] = 0.1
        msg = {'w': 640, 'people': [p]}
        ref = (rng.uniform(200, 440), rng.uniform(100, 300))
        side = rng.choice([None, 'l', 'r'])
        h = ho.offered_hand(msg, ref, side=side)
        out.append({'p': p, 'ref': list(ref), 'side': side,
                    'reach': [ho.reach_score(p, 'l'), ho.reach_score(p, 'r')],
                    'fore': [ho.forearm_score(p, 'l'), ho.forearm_score(p, 'r')],
                    'torso_u': ho.torso_u(p), 'reaching': ho.reaching_side(p),
                    'offered': None if h is None else {k: h[k] for k in ('u', 'v', 'v_raw', 'r', 'sh_w', 'side')}})
    filt = []
    for _ in range(100):
        f = ho.HandFilter()
        t, seq = 0.0, []
        for _ in range(rng.randint(1, 20)):
            t += rng.choice([0.05, 0.1, 0.3])
            u, v = 300 + rng.uniform(-30, 30), 200 + rng.uniform(-30, 30)
            f.add(t, u, v)
            st = f.stable()
            seq.append([t, u, v, None if st is None else list(st)])
        filt.append(seq)
    blend = []
    for _ in range(100):
        calib = {'points': [{'i': 1, 'v': rng.uniform(80, 200)}, {'i': 2, 'v': rng.uniform(150, 320)},
                            {'i': 5, 'v': 10.0}]}
        grid = [q6(rng) for _ in range(rng.randint(1, 3))]
        pairs = ho.grid_by_v(calib, grid)
        v = rng.uniform(50, 350)
        blend.append({'calib': calib, 'grid': grid, 'v': v, 'pairs': [[a, b] for a, b in pairs],
                      'out': ho.blend_height(v, pairs)})
    return {'cases': out, 'filter': filt, 'blend': blend}


def _mission_node():
    """ROS 없이 mission_node 를 import (메서드를 가짜 self 로 부름)."""
    class _Any:
        def __init__(self, *a, **k):
            pass
    for n, attrs in (('rclpy', {}), ('rclpy.node', {'Node': _Any}), ('rclpy.qos', {'QoSProfile': _Any, 'DurabilityPolicy': _Any}),
                     ('geometry_msgs', {}), ('geometry_msgs.msg', {'Twist': _Any}), ('nav_msgs', {}),
                     ('nav_msgs.msg', {'Odometry': _Any}), ('std_msgs', {}), ('std_msgs.msg', {'String': _Any})):
        m = sys.modules.get(n) or types.ModuleType(n)
        for k, v in attrs.items():
            setattr(m, k, v)
        sys.modules[n] = m
    from mobile_robot_mission import mission_node as mn
    return mn


class FakeClock:
    def __init__(self):
        self.t = 5000.0

    def time(self):
        return self.t


def wait_take_cases(mn):
    rng = random.Random(55)
    clock = FakeClock()
    mn.time = types.SimpleNamespace(time=clock.time, sleep=lambda s: None)
    out = []
    for i in range(200):
        clock.t = 5000.0
        it = {'n': 0}
        kind = rng.choice(['pull', 'grip', 'confirm', 'cancel', 'hot', 'slip', 'none', 'noisy', 'nocur', 'missing'])
        start = rng.randint(10, 60)
        conf_at = start if kind == 'confirm' else -1
        cancel_at = start if kind == 'cancel' else -1
        base = {m: rng.uniform(-40, 40) for m in ARM5}
        cbase = {m: rng.randint(-300, 300) for m in MOTORS}
        g0 = rng.choice([48.9, 49.5, 50.2])
        sense_log, logs = [], []

        def sense():
            k = it['n']
            if kind == 'missing' and k % 7 == 0:
                s_ = {'grip_pos': g0} if k % 2 else {}
            else:
                active = k >= start
                q = {m: base[m] + rng.uniform(-0.05, 0.05) + (rng.uniform(0.7, 3.0) if active and kind in ('pull', 'nocur') and m == 'elbow_flex' else 0)
                     + (rng.uniform(-1, 1) if kind == 'noisy' else 0) for m in ARM5}
                g = g0 + (rng.uniform(1.1, 2.0) if active and kind == 'grip' else 0) - (3.0 if active and kind == 'slip' else 0) + rng.uniform(-0.02, 0.02)
                s_ = {'grip_pos': g, 'q': q}
                if kind != 'nocur':
                    s_['cur'] = {m: cbase[m] + rng.randint(-3, 3) + (rng.randint(30, 120) if active and kind == 'pull' and m != 'gripper' else 0)
                                 for m in MOTORS}
                if kind == 'hot' or rng.random() < 0.3:
                    s_['grip_temp'] = (rng.choice([40, 56, 61, 66]) if active else 45) if kind == 'hot' else rng.choice([40, 50, 57])
            s_ = J(s_)
            sense_log.append(s_)
            return s_

        class Ev:
            def __init__(self, at):
                self.at = at

            def wait(self, sec):
                clock.t += sec
                hit = it['n'] == self.at
                it['n'] += 1
                return hit

            def is_set(self):
                return it['n'] == cancel_at

            def clear(self):
                pass

        f = types.SimpleNamespace(confirm=Ev(conf_at), cancel=Ev(-1), use_pull=rng.random() < 0.9, pull_delta=0.6, cur_delta=25,
                                  grip_delta=1.0, hot_temp=60, pull_hold=0.25, grasp_min=48.2, arm_sense=sense,
                                  log=lambda t: logs.append(['log', t]),
                                  get_logger=lambda: types.SimpleNamespace(info=lambda t: logs.append(['info', t])),
                                  diag=types.SimpleNamespace(info=lambda t: logs.append(['diag', t])))
        reminded = []
        timeout = rng.choice([4.0, 6.0])               # 당김 시작은 0.5~3초 (iteration 10~60) 안. 길게 하면 파일만 커짐
        got = mn.MissionNode.wait_take(f, timeout, remind=(timeout / 2, lambda: reminded.append(it['n'])))
        out.append({'kind': kind, 'use_pull': f.use_pull, 'timeout': timeout, 'confirm_at': conf_at, 'cancel_at': cancel_at,
                    'sense': sense_log, 'got': got, 'logs': logs, 'reminded': reminded})
    return out


def decide_cases(mn):
    rng = random.Random(66)
    out = []
    reqs = ['{"cmd": "fetch", "tool": "driver"}', '{"cmd": "fetch", "tool": "hammer", "slot": 2}', '{"cmd": "fetch", "tool": "saw"}',
            '{"cmd": "fetch", "tool": "wrench", "slot": 3}', '{"cmd": "store", "tool": "driver", "slot": 1}', '{"cmd": "store", "tool": "driver"}',
            '{"cmd": "store", "slot": 2}', '{"cmd": "store", "tool": "saw"}', '{"cmd": "store"}', '{"cmd": "confirm"}', '{"cmd": "cancel"}',
            '{"cmd": "home"}', '{"cmd": "dance"}', '{"tool": "x"}', 'not json']
    for _ in range(600):
        data = rng.choice(reqs)
        cur = rng.choice(['IDLE', 'STOPPED', 'WAIT_TAKE', 'PICK'])
        busy = rng.random() < 0.3
        slots = rng.choice([['driver', 'hammer'], ['driver', 'wrench'], ['hammer']])
        paths = {n for n in ('pick_slot1', 'pick_slot2') if rng.random() < 0.85}
        pslots = rng.choice([set(), {1}, {1, 2}])
        rec = []
        f = types.SimpleNamespace(cur=cur, slots=slots, policy_slots=pslots, take_timeout=30.0, grasp_min=48.2, hand_cfg=None,
                                  approach_up=0.3, start_up=0.1,
                                  get_logger=lambda: types.SimpleNamespace(info=lambda t: None),
                                  log=lambda t: rec.append(['log', t]), say=lambda t: rec.append(['say', t]),
                                  busy=lambda: busy, has_path=lambda n: n in paths,
                                  cancel=types.SimpleNamespace(set=lambda: rec.append(['cancel'])),
                                  confirm=types.SimpleNamespace(set=lambda: rec.append(['confirm'])),
                                  arm_stop_async=lambda: rec.append(['arm_stop']),
                                  start=lambda fn: rec.append(['start']), recover_last=None,
                                  go_home=lambda: rec.append(['home']))

        class FM:
            def __init__(self, io, tool, **k):
                rec.append(['fetch', tool, k.get('slot'), k.get('pick'), bool(k.get('policy'))])

        class SM:
            def __init__(self, io, tool, slot, pick, **k):
                rec.append(['store', tool, slot, pick])
        mn.FetchMission, mn.StoreMission = FM, SM
        mn.MissionNode.on_request(f, types.SimpleNamespace(data=data))
        out.append({'data': data, 'cur': cur, 'busy': busy, 'slots': slots, 'paths': sorted(paths), 'pslots': sorted(pslots),
                    'rec': rec})
    mn.FetchMission, mn.StoreMission = fm.FetchMission, fm.StoreMission
    return out


def node_cases():
    mn = _mission_node()
    rng = random.Random(88)
    steer = []
    for _ in range(300):
        pos = (rng.uniform(-1, 3), rng.uniform(-2, 2))
        sp = rng.choice([0.06, 0.2])
        steer.append([list(pos), sp, list(mn.steer(pos, sp))])
    stall = []
    for _ in range(50):
        st = mn.Stall(min_move=rng.choice([1.0, 0.01]))
        t, v, seq = 0.0, 0.0, []
        for _ in range(40):
            t += 0.05
            v += rng.choice([0.0, 0.0, 0.005, 0.5])
            if rng.random() < 0.05:
                st.pause(t)
                seq.append([t, v, None])
                continue
            seq.append([t, v, st.stuck(t, v)])
        stall.append({'min_move': st.min_move, 'seq': seq})
    return {'steer': steer, 'stall': stall, 'wait_take': wait_take_cases(mn), 'decide': decide_cases(mn)}


def build():
    """정답 전체. 모듈의 time 을 잠깐 가짜로 바꾸므로 끝나면 되돌림 (pytest 에서 다른 시험에 새지 않게)."""
    mn = _mission_node()
    saved = fm.time, mn.time
    fm.time = FIXED_TIME
    try:
        return {'scenarios': [scenario(i) for i in range(500)], 'handover': handover_cases(), 'node': node_cases()}
    finally:
        fm.time, mn.time = saved


def dump(out):
    return json.dumps(out, ensure_ascii=False, separators=(',', ':'))


def main():
    out = build()
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, 'w') as f:
        f.write(dump(out))
    sc = out['scenarios']
    from collections import Counter
    print(OUT, len(sc), '시나리오, 호출', sum(len(s['trace']) for s in sc),
          dict(Counter(s['cfg']['kind'] + ':' + s['result'] for s in sc)))
    print('wait_take', dict(Counter(w['kind'] + ':' + w['got'] for w in out['node']['wait_take'])))
    print('decide', dict(Counter(r[0] for d in out['node']['decide'] for r in d['rec'])))


if __name__ == '__main__':
    main()
