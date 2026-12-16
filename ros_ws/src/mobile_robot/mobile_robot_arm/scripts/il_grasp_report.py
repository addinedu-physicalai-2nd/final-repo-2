#!/usr/bin/env python3
"""정책 잡기 기록(il_grasp.jsonl) 한눈에 보기 (12-09). 읽기만 함, 로봇·ROS 필요 없음.

  python3 il_grasp_report.py              # 오늘
  python3 il_grasp_report.py 20261209     # 그날
  python3 il_grasp_report.py all          # 전부

칸·블렌딩별 묶음(📊)과 정책 중 '끊김' 숫자(🎞️, policy_trace 가 있는 판, 12-10)는 표 아래에.
열: 시각, 결과, 배속, start→grip(초), 추론 횟수·최대(ms), 멈춤 수,
    쥐는 순간 좌우(joint1)·회전(joint5) 각도 = 놓임새 짐작용,
    그리퍼 위치(held/lifted, LeRobot 단위), 그리퍼 전류(held/lifted, 원시값) = 빈손 기준용, 가장 깊이(칸 위 0 → 4번 점 1, 기준 넘으면 too_deep)
멈춤이 있었던 판은 아래에 멈춤마다 한 줄 (종류·시간·음성 인식·GC·GPU)
"""
import glob
import json
import math
import os
import sys
import time

ROOT = os.path.expanduser('~/robot_logs')


def files(arg):
    if arg == 'all':
        return sorted(glob.glob(os.path.join(ROOT, '*', 'il_grasp.jsonl')))
    return [os.path.join(ROOT, arg or time.strftime('%Y%m%d'), 'il_grasp.jsonl')]


def deg(rec, phase, j):
    q = (rec.get(phase) or {}).get('q', {})
    return f'{math.degrees(q[j]):6.1f}' if j in q else '     -'


def jump(r, p6):
    """들어 올린 자세 → 6번 점: 가장 많이 도는 관절과 각도 (미션이 이 한 구간에서 돌림 = '팍' 튀는 원인 후보)."""
    q, p = (r.get('lifted') or {}).get('q'), p6.get(r.get('slot'))
    if not q or not p:
        return '-'
    m = max((j for j in p if j in q and j.startswith('joint')), key=lambda j: abs(q[j] - p[j]))
    names = {'joint1': '좌우', 'joint2': '어깨', 'joint3': '팔꿈치', 'joint4': '손목', 'joint5': '회전'}
    return f'{names.get(m, m)} {math.degrees(p[m] - q[m]):+.0f}°'


def lift(r):
    """들어 올리는 동안 관절별 가장 빠른 속도 [°/s] (20 Hz 기록). 위 둘 = '팍' 튄 관절 후보."""
    tr = r.get('lift_trace')
    if not tr or len(tr.get('rows', [])) < 3:
        return '기록 없음'
    names = {'joint1': '좌우', 'joint2': '어깨', 'joint3': '팔꿈치', 'joint4': '손목', 'joint5': '회전'}
    rows, js = tr['rows'], tr['joints']
    best = {}
    for a, b in zip(rows, rows[1:]):
        dt = b[0] - a[0]
        if dt <= 0:
            continue
        for k, j in enumerate(js):
            v = math.degrees(abs(b[k + 1] - a[k + 1])) / dt
            if v > best.get(j, (0, 0))[0]:
                best[j] = (v, b[0])
    top = sorted(best.items(), key=lambda kv: -kv[1][0])[:2]
    return ', '.join(f'{names.get(j, j)} 최대 {v:.0f}°/s ({t:.1f}초)' for j, (v, t) in top)


def smooth(r):
    """정책이 움직이는 동안 '끊김' 숫자 (policy_trace, 15 Hz, 12-10). 없으면 None.
    속도 튐 = 이웃한 두 정책 결과 사이 관절 속도가 얼마나 갑자기 바뀌나 [°/s], 관절 가운데 가장 큰 것.
    ACT 가 1초마다 새 묶음(chunk)으로 넘어갈 때 앞 계획과 어긋나면 여기서 크게 나옴 → 블렌딩이 줄이는 값.
    멈춤(정책 비움) 바로 뒤는 뺌 (일부러 끊은 것). 돌려줌: {'cmd': (최대, 가운데), 'real': (최대, 가운데), 'n': 줄 수}"""
    tr = r.get('policy_trace')
    if not tr or len(tr.get('rows', [])) < 4:
        return None
    rows, k = tr['rows'], len(tr['joints'])

    def jumps(off):
        out, prev = [], None
        for a, b in zip(rows, rows[1:]):
            dt = b[0] - a[0]
            if dt <= 0 or a[1 + 2 * k] != b[1 + 2 * k]:         # 멈춤 수가 바뀜 = 정책을 비운 자리
                prev = None
                continue
            v = [math.degrees(b[off + i] - a[off + i]) / dt for i in range(k)]
            if prev is not None:
                out.append(max(abs(x - y) for x, y in zip(v, prev)))
            prev = v
        return out

    res = {'n': len(rows)}
    gaps = [(b[0] - a[0], b) for a, b in zip(rows, rows[1:])]
    if gaps:                                                    # 가장 긴 간격 (정상 = 1/(15×배속) ≈ 0.056초) + 그 줄의 카메라·추론·틱 (12-10 뒤 기록만)
        gap, row = max(gaps, key=lambda x: x[0])
        res['gap'] = (gap, row[2 + 2 * k:6 + 2 * k] if len(row) >= 5 + 2 * k else [])   # 카메라·추론·틱 (+ 늦게 깬 sleep, 12-10 오후부터)
    for name, off in (('real', 1), ('cmd', 1 + k)):
        j = sorted(jumps(off))
        res[name] = (j[-1], j[len(j) // 2]) if j else (0.0, 0.0)
    return res


def num(v, f='{:5.1f}'):
    return f.format(v) if isinstance(v, (int, float)) else '    -'


def to_p6():
    """칸별 경로 6번 점(정책 뒤 미션이 이어 가는 점) 자세 [rad]. 못 읽으면 {} (PYTHONPATH 에 mobile_robot_arm 필요)."""
    try:
        from mobile_robot_arm import arm_core as core
        from mobile_robot_arm import il_core as c
        d = core.load()
        return {s: c.to_rad(d[f'pick_slot{s}'][5]['q']) for s in (1, 2) if len(d.get(f'pick_slot{s}', [])) >= 6}
    except Exception:
        return {}


def main():
    p6 = to_p6()
    arg = sys.argv[1] if len(sys.argv) > 1 else ''
    rows = []
    for p in files(arg):
        if not os.path.exists(p):
            print(f'기록 없음: {p}')
            continue
        for line in open(p, encoding='utf-8'):
            try:
                rows.append(json.loads(line))
            except ValueError:
                pass
    if not rows:
        return
    print('시각      결과       배속 start→grip 추론(번/최대ms) 멈춤 | 쥘때 좌우°  회전° | 그리퍼위치 held lifted | 그리퍼전류 held lifted | 깊이 | 들어올린 뒤→6번 점 가장 큰 차이')
    for r in rows:
        t = lambda k: (r.get(k) or {}).get('t')
        sg = t('grip') - t('start') if t('grip') and t('start') else None
        inf = r.get('infer', {})
        cur = lambda k: (r.get(k) or {}).get('cur', {}).get('gripper')
        gp = lambda k: (r.get(k) or {}).get('grip_pos')
        print(f'{r.get("time", "")[-8:]}  {r.get("reason", "?"):10s} {num(r.get("speed"), "{:4.2f}")} '
              f'{num(sg, "{:8.1f}s")}   {inf.get("n", 0):3d}/{inf.get("max_ms", 0):5.0f}   {len(r.get("stalls", [])):3d}  |'
              f'   {deg(r, "grip", "joint1")} {deg(r, "grip", "joint5")} |'
              f'           {num(gp("held"))} {num(gp("lifted"))} |'
              f'          {num(cur("held"), "{:5}")} {num(cur("lifted"), "{:5}")} | '
              f'{num(inf.get("depth_stop", inf.get("depth_max")), "{:4.2f}")} | {jump(r, p6)}')
        sm = smooth(r)
        if sm:
            print(f'    🎞️ {r.get("slot", "?")}번 칸 블렌딩 {r.get("blend", 0)} | 속도 튐 (°/s) 정책 목표 최대 {sm["cmd"][0]:.0f}·가운데 {sm["cmd"][1]:.0f}'
                  f' | 실제 팔 최대 {sm["real"][0]:.0f}·가운데 {sm["real"][1]:.0f} ({sm["n"]}줄)')
            gap, parts = sm.get('gap', (0, []))
            if gap:
                why = (f' ← 카메라 {parts[0]:.0f}ms·추론 {parts[1]:.0f}ms·가장 긴 틱 {parts[2]:.0f}ms'
                       + (f'·늦게 깬 sleep {parts[3]:.0f}ms' if len(parts) > 3 else '')) if parts else ''
                print(f'    ⏳ 정책 결과 사이 가장 긴 간격 {gap:.2f}초{why}')
        ex = inf.get('exec')
        if ex:                                              # C++ 실행 (12-10, C++ 전환 ②)
            print(f'    ⚙️ C++ 실행 {ex.get("reason")} | 동작 {ex.get("n_actions")} (묶음 {ex.get("chunks")}, 앞당겨 씀 {ex.get("future_used")})'
                  f' | 가장 긴 틱 {ex.get("tick_max_ms")}ms · 늦게 깸 {ex.get("late_max_ms")}ms')
        if r.get('top_shift'):
            ts = r['top_shift']
            print(f'    📐 위 카메라 정답 사진과 어긋남 {ts.get("dist")}px (dx {ts.get("dx")}, dy {ts.get("dy")}, 믿음 {ts.get("resp")})')
        es = inf.get('empty_score')
        if es is not None or r.get('lift_trace'):
            print(f'    👀 손목 카메라 빈손 닮음 {es if es is not None else "-"} | 들기 {lift(r)}')
        for x in r.get('stalls', []):
            print(f'    ⏸️ {x.get("kind")} {x.get("sec", 0) * 1000:.0f}ms {x.get("detail", "")} | 음성 {"중" if x.get("voice_busy") else "-"} '
                  f'GC {x.get("gc_ms_2s")}ms 부하 {" ".join(x.get("loadavg", []))} | GPU {x.get("gpu", "?")} {x.get("gpu_apps", "")}')
    ok = [r for r in rows if r.get('reason') == 'ok']
    sgs = sorted(r['grip']['t'] - r['start']['t'] for r in ok if 't' in (r.get('grip') or {}) and 't' in (r.get('start') or {}))
    if sgs:
        print(f'\n성공 {len(ok)}/{len(rows)}번, start→grip 가장 짧음 {sgs[0]:.1f}s · 가운데 {sgs[len(sgs) // 2]:.1f}s · 가장 김 {sgs[-1]:.1f}s')
    for line in by_slot(rows):
        print(line)
    ms = missions(sys.argv[1] if len(sys.argv) > 1 else '')
    if ms:
        print('')
        for line in ms:
            print(line)


PUT_KO = {'coord': '좌표로 넣음', 'policy_place': '쥐었던 자리로 넣음', 'given_out': '사람이 가져감(→손으로 놓음)',
          'policy_retreat': '잡다 멈춰 놓음'}
PICK_KO = {'policy': 'ACT 로 잡음', 'coord': '좌표로 잡음', 'coord_after_policy': 'ACT 실패 → 좌표', 'failed': '못 잡음'}


def missions(arg):
    """임무 기록(mission.jsonl, 12-10): 임무마다 한 줄. 잡기 전 그 칸이 어떻게 놓여 있었나 → ACT 로 잡았나."""
    out = []
    for p in [f.replace('il_grasp.jsonl', 'mission.jsonl') for f in files(arg)]:
        if not os.path.exists(p):
            continue
        for line in open(p, encoding='utf-8'):
            try:
                m = json.loads(line)
            except ValueError:
                continue
            before = (m.get('slot_before') or {}).get('how')
            out.append(f'🗂️ {m.get("t0", "")[-8:]} {m.get("kind")} {m.get("tool")} {m.get("slot")}번 칸 | 그 전: {PUT_KO.get(before, before or "모름")}'
                       f' | {PICK_KO.get(m.get("pick"), m.get("pick") or "-")}'
                       + (f' (정책 {"·".join(m["policy"])})' if m.get('policy') else '')
                       + f' | 넣기: {PUT_KO.get(m.get("put"), m.get("put") or "-")} | {m.get("result")}')
    return out


def by_slot(rows):
    """칸·블렌딩별 묶음: 판 수, start→grip 가운데, 속도 튐 가운데 (정책 목표·실제 팔). 블렌딩 값 고르기용 (12-10)."""
    groups = {}
    for r in rows:
        groups.setdefault((r.get('slot'), r.get('blend', 0.0)), []).append(r)
    out = []
    for (slot, blend), rs in sorted(groups.items(), key=lambda kv: (str(kv[0][0]), kv[0][1] or 0)):
        sg = sorted(r['grip']['t'] - r['start']['t'] for r in rs
                    if r.get('reason') == 'ok' and 't' in (r.get('grip') or {}) and 't' in (r.get('start') or {}))
        sm = [x for x in (smooth(r) for r in rs) if x]
        mid = lambda xs: sorted(xs)[len(xs) // 2] if xs else None
        cmd, real = mid([x['cmd'][0] for x in sm]), mid([x['real'][0] for x in sm])
        out.append(f'📊 {slot}번 칸 블렌딩 {blend}: {len(rs)}판 (성공 {len(sg)}) | start→grip 가운데 {num(mid(sg), "{:.1f}s")} | '
                   f'속도 튐 최대의 가운데 정책 목표 {num(cmd, "{:.0f}")}°/s · 실제 팔 {num(real, "{:.0f}")}°/s (기록 {len(sm)}판)')
    if out:
        out.insert(0, '')
    return out


if __name__ == '__main__':
    main()
