"""OMX-F 기구학 (omx_left_pickplace 와 같은 값). 정책 노드의 거리 감시·결합 판정용 (IK 는 arm_node 가 함)"""
import math

import numpy as np

CHAIN = [((-0.01125, 0.0, 0.034), 'z'), ((0.0, 0.0, 0.0635), 'y'), ((0.0415, 0.0, 0.11315), 'y'),
         ((0.162, 0.0, 0.0), 'y'), ((0.0287, 0.0, 0.0), 'x')]
TIP = np.array([0.088, -0.0016, 0.0])
T_RIGHT = np.array([0.0, -0.226, 0.0])            # 오른팔 베이스 (왼팔 기준)
ARM = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
JOINTS = ARM + ['gripper_joint_1']


def _rot(axis, a):
    c, s = math.cos(a), math.sin(a)
    if axis == 'x':
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if axis == 'y':
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def fk(q):
    R, p = np.eye(3), np.zeros(3)
    for (xyz, axis), a in zip(CHAIN, q):
        p = p + R @ np.array(xyz)
        R = R @ _rot(axis, a)
    return p + R @ TIP, R[:, 0]


class RightModel:
    """오른팔 raw ↔ model (joint4 0점 보정)"""
    def __init__(self, j4_offset=0.0):
        self.off = np.array([0.0, 0.0, 0.0, j4_offset, 0.0])

    def to_model(self, q_raw):
        return np.asarray(q_raw, float)[:5] + self.off


def chain_points(q, base=np.zeros(3)):
    pts, Rm, p, prev = [], np.eye(3), np.zeros(3), np.zeros(3)
    for (xyz, ax), aa in zip(CHAIN, q):
        p = p + Rm @ np.array(xyz)
        Rm = Rm @ _rot(ax, aa)
        for u in np.linspace(0, 1, 6):
            pts.append(prev + (p - prev) * u + base)
        prev = p.copy()
    return np.array(pts)


def arm_distance(q_left, q_right_model):
    A = chain_points(np.asarray(q_left, float)[:5])
    B = chain_points(np.asarray(q_right_model, float)[:5], T_RIGHT)
    return float(np.linalg.norm(A[:, None, :] - B[None, :, :], axis=2).min())


def minjerk(u):
    return 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5


def insert_ref_from_episodes(ep_dir, rm):
    """녹화 에피소드에서 '왼팔이 놓기 시작한 순간'의 (오른팔 손끝 - 왼팔 손끝) (omx_cell_infer 와 같음)"""
    import json
    import os
    out = []
    for d in sorted(os.listdir(ep_dir)):
        f, mf = os.path.join(ep_dir, d, 'data.npz'), os.path.join(ep_dir, d, 'meta.json')
        if not (os.path.exists(f) and os.path.exists(mf)):
            continue
        if not json.load(open(mf)).get('success'):
            continue
        z = np.load(f)
        S, A = z['state'], z['action']
        if S.shape[1] != 12:
            continue
        idx = np.where(A[:, 5] > A[0, 5] + 0.05)[0]
        if len(idx) == 0:
            continue
        i = max(0, int(idx[0]) - 2)
        out.append(fk(rm.to_model(S[i, 6:11]))[0] + T_RIGHT - fk(S[i, :5])[0])
    return np.array(out)
