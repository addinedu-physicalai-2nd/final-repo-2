import json, math, sys
import numpy as np
sys.path.insert(0, '/home/claude/repo/mobile_robot_navigation')
from mobile_robot_navigation import openarm_route as orr
from mobile_robot_navigation import map_icp as mi
from mcap_ros2.reader import read_ros2_messages
R = json.load(open('/home/claude/openarm_route_v11.json'))
od, sc = [], []
for m in read_ros2_messages(sys.argv[1], topics=['/odom', '/scan_filtered']):
    msg = m.ros_msg; t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    if m.channel.topic == '/odom':
        q = msg.pose.pose.orientation
        od.append((t, msg.pose.pose.position.x, msg.pose.pose.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
    else:
        sc.append((t, orr.scan_pts(msg.angle_min, msg.angle_increment, list(msg.ranges))))
kf = orr.keyframes(od, sc)
corr, bad = orr.chain(kf, say=lambda i, s: None)
print('새 keyframe', len(kf), '실패', bad)
M = mi.MapRef(np.asarray(R['map']))
S = R['start']
# 끝 keyframe 스캔(몇 장)을 기존 지도에: START 앞뒤 여러 짐작으로 coarse
end = np.vstack([orr.apply(orr.compose(orr.inverse(corr[-1]), corr[k]), kf[k][2]) for k in range(max(0, len(kf) - 4), len(kf))])
best = None
for d in np.arange(-0.4, 1.21, 0.2):
    g = orr.compose(S, (d, 0, 0))
    c = mi.coarse(end, M, g, xy=0.3, th=math.radians(15))
    gg, score = c if isinstance(c, tuple) else (c, 0)
    r = mi.locate(end, M, gg)
    if r is not None and (best is None or r['inlier'] > best[1]['inlier']):
        best = (d, r)
d, r = best
print('끝 자리 짐작 START 앞 %.1f → 지도 (%.3f, %.3f, %.1f°) 겹침 %.0f%% rms %.1f mm' % (d, r['pose'][0], r['pose'][1], math.degrees(r['pose'][2]), r['inlier'] * 100, r['rms'] * 1000))
T = orr.compose(r['pose'], orr.inverse(corr[-1]))
cm = [orr.compose(T, c) for c in corr]
st = cm[0]
rel_end = orr.compose(orr.inverse(S), cm[-1])
print('새 시작 (%.3f, %.3f, %.1f°)' % (st[0], st[1], math.degrees(st[2])), '| 옛 START 기준 새 시작:', np.round(orr.compose(orr.inverse(S), st), 3), '| 끝:', np.round(rel_end, 3))
json.dump({'cm': cm, 'T': T, 'inlier': r['inlier'], 'rms': r['rms']}, open('/home/claude/ext/reg.json', 'w'))
# 새 스캔 지도
Pn = np.vstack([orr.apply(cm[k], kf[k][2]) for k in range(len(kf))])
stat_n = orr.carve(kf, cm, say=lambda i, s: None)
np.save('/home/claude/ext/new_map.npy', mi.vox(Pn, 0.02)); np.save('/home/claude/ext/new_static.npy', mi.vox(stat_n, 0.02))
print('새 지도 점', len(mi.vox(Pn, 0.02)), 'static', len(mi.vox(stat_n, 0.02)))
import json, math, sys
import numpy as np
sys.path.insert(0, '/home/claude/repo/mobile_robot_navigation')
from mobile_robot_navigation import openarm_route as orr
from mobile_robot_navigation import map_icp as mi
R = json.load(open('/home/claude/openarm_route_v11.json'))
g = json.load(open('/home/claude/ext/reg.json'))
cm = [tuple(c) for c in g['cm']]
S = R['start']
# 앞쪽(새 녹화)이 옛 START 에 닿기 전까지
pre = [c for c in cm if orr.compose(orr.inverse(S), c)[0] < -0.02]
P = np.array([cm[0][:2], S[:2]])  # 사람이 곧게 민 구간 → 새 시작에서 옛 START 까지 직선 (사람 길과 2 cm 안)
P = orr.resample(orr.smooth(orr.resample(P)))
P[-1] = S[:2]
old = np.asarray(R['legs'][0]['path'])
L1 = np.vstack([P[:-1], old])
R['legs'][0]['path'] = L1.round(4).tolist()
vc = np.asarray(R['legs'][0].get('vcap', np.zeros(len(old))))
R['legs'][0]['vcap'] = np.r_[np.zeros(len(P) - 1), vc].round(3).tolist()
R['start'] = list(cm[0])
def off_path(Q):  # 로봇이 실제로 지나간 몸 자리(+5 cm) 안 점 = 녹화 때 잠깐 있던 것 (사람 발 등) → 뺌
    keep = np.ones(len(Q), bool)
    for c in cm:
        d = Q - c[:2]; ct, st_ = math.cos(c[2]), math.sin(c[2])
        lx = d[:, 0] * ct + d[:, 1] * st_; ly = -d[:, 0] * st_ + d[:, 1] * ct
        keep &= ~((np.abs(lx) < 0.40) & (np.abs(ly) < 0.35))
    print('지나간 자리 점 뺌', (~keep).sum())
    return Q[keep]
def near_new(Q, r=2.0):  # 새 녹화 점 다 보탬 — 단 칸 둘레 1 m 는 뺌 (멀리서 본 칸이 최종 30장과 두 겹, 12-17)
    # (대기 자리 둘레 1.5 m 만 보탰더니 대기 자리 스캔 겹침 33~41% → 시작 못 함. 다 보태면 62%, 14:50 실기 스캔으로 확인)
    Fp = R['final']['pose']
    return Q[np.hypot(Q[:, 0] - Fp[0], Q[:, 1] - Fp[1]) > r]
NS = off_path(np.load('/home/claude/ext/new_static.npy'))
# 옛 static 중 옛 START 둘레 0.8 m 는 새 녹화(그곳을 다시 본 것)에 같은 점이 있을 때만 남김 (옛 녹화 때 입구 옆 사람, 12-17 14:38 녹화엔 없음)
OS = np.asarray(R['static'])
near_old = np.hypot(OS[:, 0] - S[0], OS[:, 1] - S[1]) < 0.8
conf = np.array([np.min(np.hypot(*(NS - q).T)) < 0.05 if n else True for q, n in zip(OS, near_old)])
print('옛 START 둘레 static 뺌', (~conf).sum(), '/', near_old.sum())
R['map'] = mi.vox(np.vstack([np.asarray(R['map']), near_new(off_path(np.load('/home/claude/ext/new_map.npy')))]), 0.02).round(4).tolist()
def near_stage(Q, r=1.5):  # static(몸 검사·가짜 세상) 은 대기 자리 둘레만 (지도 겹치기용 map 은 위에서 다 보탬)
    keep = np.zeros(len(Q), bool)
    for c in pre:
        keep |= np.hypot(*(Q - c[:2]).T) < r
    return Q[keep]
R['static'] = mi.vox(np.vstack([OS[conf], near_stage(NS)]), 0.02).round(4).tolist()
R['path'] = [list(c) for c in pre] + R['path']
R['source'] = dict(R.get('source', {}), start_ext='openarm_route_143807 (12-17 14:38, 통로 밖 대기 자리 → 옛 START 앞까지 직진)')
print('앞 붙인 길 %.2f m, 점 %d → L1 %.2f m' % (np.hypot(*np.diff(P, axis=0).T).sum(), len(P), np.hypot(*np.diff(L1, axis=0).T).sum()))
print('앞 길 방향', [round(math.degrees(math.atan2(*(P[i+1]-P[i])[::-1])),1) for i in range(0, len(P)-1, 5)])
json.dump(R, open('/home/claude/openarm_route_v12.json', 'w'))
orr.write_txt(R, '/home/claude/openarm_route_v12.txt')
