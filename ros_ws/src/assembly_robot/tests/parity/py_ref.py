"""Python 원본으로 기준값 뽑기: omx_cell_infer.main() 안의 설정·집기 코드를 그대로 실행 (로봇 대신 DryArm)
사용: python3 py_ref.py <python 원본 폴더> <teach_left> <teach_right> <out.json>"""
import json
import math
import sys
import textwrap

src_dir, tl, tr, out = sys.argv[1:5]
sys.path.insert(0, src_dir)
import numpy as np                       # noqa: E402
import omx_bi_record as B                # noqa: E402

L, R = B.L, B.R
lines = open(f'{src_dir}/omx_cell_infer.py').read().split('\n')
i_parse_end = next(i for i, s in enumerate(lines) if s.strip() == 'a = ap.parse_args()')
i_la = next(i for i, s in enumerate(lines) if s.strip() == 'import argparse as _ap')
i_pb = next(i for i, s in enumerate(lines) if s.strip().startswith('def pick_both'))
i_main = next(i for i, s in enumerate(lines) if s.startswith('def main'))
parser_src = textwrap.dedent('\n'.join(lines[i_main + 1:i_parse_end + 1]))
setup_src = textwrap.dedent('\n'.join(lines[i_la:i_pb]))

import omx_cell_infer as C               # noqa: E402
ns = dict(vars(C))
sys.argv = ['x', '--teach-left', tl, '--teach-right', tr]
exec(parser_src, ns)
a = ns['a']
a.jitter = 0.0
ns['rp'] = rp = B.ready_poses(a)
ns['left'] = None
ns['right'] = None
ns['cams'] = {}
zs_ = rp['right_P']['zones']
for z in zs_:
    z.occ = [True] * len(z.occ)
ns['zones'] = [z for z in zs_ if a.product_zone or z.name != '완성품 트레이']
ns['qLM'] = np.array([__import__('yaml').safe_load(open(tl))['M_hold']['joints_rad'][j] for j in L.ARM])
exec(setup_src, ns)

res = {'qL': rp['qL'].tolist(), 'qR_raw': rp['qR_raw'].tolist(), 'pR': rp['pR'].tolist(),
       'stand': [L.STAND_R0, L.STAND_R1, L.STAND_TOP, L.STAND_TH0, L.STAND_TH1],
       'lim5': L.LIMITS[4].tolist(),
       'slots_G': [s.G.tolist() for s in ns['l_slots']],
       'plugs_G': [p.G.tolist() for p in rp['right_P']['plugs']],
       'plug_up': [None if u is None else [u[0].tolist(), u[1].tolist()] for u in rp['right_P']['plug_up']],
       'prod_up': [None if u is None else [u[0].tolist(), u[1].tolist()] for u in rp['right_P']['prod_up']],
       'm_above': rp['right_P']['m_above'][1].tolist(), 'm_lift': rp['right_P']['m_lift'][1].tolist(),
       'left_pick': {}, 'right_pick': {}, 'dmin': {}}
DryArm = ns['DryArm']
home = np.array(a.home_l, float)
for i in range(5):
    for name, q0 in (('ready', rp['qL']), ('home', home)):
        d = DryArm(q0)
        try:
            ns['left_pick'](i, d)
            res['left_pick'][f'{i}_{name}'] = [q.tolist() for q in d.pts]
        except RuntimeError as e:
            res['left_pick'][f'{i}_{name}'] = str(e)
    for name, q0 in (('ready', rp['qR_raw']), ('home', home)):
        d = DryArm(q0)
        try:
            ns['right_pick'](i, d)
            res['right_pick'][f'{i}_{name}'] = [q.tolist() for q in d.pts]
        except RuntimeError as e:
            res['right_pick'][f'{i}_{name}'] = str(e)
    # 두 팔 동시 집기 거리 (ready 에서 출발)
    dl, dr = DryArm(rp['qL']), DryArm(rp['qR_raw'])
    try:
        ns['left_pick'](i, dl)
        ns['right_pick'](i, dr)
        res['dmin'][str(i)] = min(C.arm_distance(ql, qr) for ql in dl.pts[::2] for qr in dr.pts[::2])
    except RuntimeError as e:
        res['dmin'][str(i)] = str(e)
json.dump(res, open(out, 'w'))
print('python 기준값 저장:', out, '/', sum(isinstance(v, list) for v in res['left_pick'].values()), '왼팔 경로,',
      sum(isinstance(v, list) for v in res['right_pick'].values()), '오른팔 경로')
