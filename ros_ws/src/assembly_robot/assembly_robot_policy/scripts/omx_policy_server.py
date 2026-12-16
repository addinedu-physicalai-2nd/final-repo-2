#!/usr/bin/env python3
"""ACT 정책 서버 (lerobot venv: il_venv, Python 3.10, lerobot 0.4.4)

ROS(파이썬 3.12) 쪽 omx_cell_infer.py 가 관측을 보내면 행동을 돌려줌. 같은 노트북 안에서 소켓으로 통신.

  venv il_venv
  python omx_policy_server.py \
      --bi ~/ckpt/bi_100000 --place ~/ckpt/place_100000          # 로컬 체크포인트
  python omx_policy_server.py --bi nuntasha/omx_act_bi_insert --place nuntasha/omx_act_place   # Hub 에서 받기

옵션
  --n-action-steps 1 --temporal-ensemble 0.01 (기본): 매 프레임 추론 + 겹치는 예측 평균 → 부드럽고 반응 빠름
  --n-action-steps 30 --temporal-ensemble -1          : 30 프레임마다 한 번 추론 (GPU 가 느릴 때)

통신: multiprocessing.connection (pickle 안 씀 — 파이썬·numpy 버전이 달라도 됨)
  요청: JSON 헤더(bytes) 다음에 배열 원시 데이터(bytes)들
"""
import argparse
import json
import time
from multiprocessing.connection import Listener

import numpy as np
import torch


def load(path, device, n_action_steps, temporal):
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.factory import make_pre_post_processors
    cfg = PreTrainedConfig.from_pretrained(path)
    cfg.device = device
    if temporal is not None and temporal >= 0:
        cfg.temporal_ensemble_coeff = temporal
        cfg.n_action_steps = 1
    else:
        cfg.temporal_ensemble_coeff = None
        if n_action_steps:
            cfg.n_action_steps = n_action_steps
    policy = ACTPolicy.from_pretrained(path, config=cfg)
    policy.to(device)
    policy.eval()
    pre, post = make_pre_post_processors(policy.config, pretrained_path=path,
                                         preprocessor_overrides={'device_processor': {'device': device}})
    feats = {k: list(v.shape) for k, v in policy.config.input_features.items()}
    act_dim = list(policy.config.output_features.values())[0].shape[0]
    print(f'  {path}: 입력 {feats}, 행동 {act_dim}차원, n_action_steps {cfg.n_action_steps}, '
          f'temporal_ensemble {cfg.temporal_ensemble_coeff}')
    return {'policy': policy, 'pre': pre, 'post': post, 'features': feats, 'act_dim': act_dim}


def load_insert(path, device):
    """꽂힘 분류기 (omx_insert_train.py 결과): insert_clf.pt + insert_clf.json"""
    import os
    import sys
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from omx_insert_train import make_model, to_tensor
    meta = json.load(open(path.replace('.pt', '') + '.json'))
    m = make_model(6 if meta['cams'] == 'both' else 3)
    m.load_state_dict(torch.load(path if path.endswith('.pt') else path + '.pt', map_location=device))
    m.to(device).eval()
    print(f"  꽂힘 분류기: 카메라 {meta['cams']}, 크기 {meta['size_wh']}, 임계값 {meta['thr']:.2f} "
          f"(검증 정밀도 {meta['precision'] * 100:.1f}%, 재현율 {meta['recall'] * 100:.1f}%)")
    return {'model': m, 'meta': meta, 'to_tensor': to_tensor}


def insert_prob(clf, left_rgb, right_rgb, device):
    import cv2
    w, h = clf['meta']['size_wh']
    L = cv2.resize(left_rgb, (w, h), interpolation=cv2.INTER_AREA)[None]
    R = cv2.resize(right_rgb, (w, h), interpolation=cv2.INTER_AREA)[None]
    with torch.no_grad():
        x = clf['to_tensor'](L, R, clf['meta']['cams'], device)
        return float(torch.sigmoid(clf['model'](x)).item())


def unpack(raw):
    n = int.from_bytes(raw[:4], 'little')
    head = json.loads(raw[4:4 + n].decode())
    off = 4 + n
    arrays = {}
    for k, (shape, dtype) in head.get('arrays', {}).items():
        size = int(np.prod(shape)) * np.dtype(dtype).itemsize
        arrays[k] = np.frombuffer(raw[off:off + size], dtype=dtype).reshape(shape).copy()
        off += size
    return head, arrays


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bi', default=None, help='양팔 결합 정책 (체크포인트 폴더 또는 Hub repo)')
    ap.add_argument('--place', default=None, help='완성품 꽂기 정책')
    ap.add_argument('--port', type=int, default=6000)
    ap.add_argument('--device', default='cuda' if torch.cuda.is_available() else 'cpu')
    ap.add_argument('--n-action-steps', type=int, default=None)
    ap.add_argument('--temporal-ensemble', type=float, default=0.01, help='-1 이면 끔')
    ap.add_argument('--amp', action='store_true')
    ap.add_argument('--insert-model', default=None, help='꽂힘 분류기 insert_clf.pt (있으면 bi 추론 때 꽂힘 확률도 돌려줌)')
    a = ap.parse_args()

    from lerobot.utils.control_utils import predict_action
    models = {}
    print('정책 불러오는 중...')
    for name, path in (('bi', a.bi), ('place', a.place)):
        if path:
            models[name] = load(path, a.device, a.n_action_steps, a.temporal_ensemble)
    if not models:
        raise SystemExit('--bi 또는 --place 를 주세요')
    dev = torch.device(a.device)
    clf = load_insert(a.insert_model, a.device) if a.insert_model else None

    with Listener(('127.0.0.1', a.port), authkey=b'omx') as listener:
        print(f'대기 중: 127.0.0.1:{a.port}  (Ctrl+C 종료)')
        while True:
            conn = listener.accept()
            print('  클라이언트 연결됨')
            try:
                while True:
                    head, arrs = unpack(conn.recv_bytes())
                    cmd, name = head.get('cmd'), head.get('policy')
                    if cmd == 'info':
                        out = {k: {'features': m['features'], 'act_dim': m['act_dim']} for k, m in models.items()}
                        if clf:
                            out['_insert'] = {'thr': clf['meta']['thr'], 'cams': clf['meta']['cams']}
                        conn.send_bytes(json.dumps(out).encode())
                    elif cmd == 'reset':
                        models[name]['policy'].reset()
                        conn.send_bytes(b'{"ok": true}')
                    elif cmd == 'act':
                        m = models[name]
                        t0 = time.time()
                        obs = {k: v for k, v in arrs.items()}
                        act = predict_action(obs, m['policy'], dev, m['pre'], m['post'], a.amp,
                                             task=head.get('task'), robot_type=head.get('robot_type'))
                        act = act.squeeze(0).float().cpu().numpy().astype(np.float32) if hasattr(act, 'cpu') else np.asarray(act, np.float32)
                        res = {'action': act.tolist(), 'ms': (time.time() - t0) * 1000}
                        lw, rw = arrs.get('observation.images.left_wrist'), arrs.get('observation.images.right_wrist')
                        if clf and head.get('insert') and lw is not None and rw is not None:
                            res['insert_p'] = insert_prob(clf, lw, rw, a.device)
                        conn.send_bytes(json.dumps(res).encode())
                    else:
                        conn.send_bytes(json.dumps({'error': f'알 수 없는 명령 {cmd}'}).encode())
            except (EOFError, ConnectionResetError):
                print('  클라이언트 끊김 → 다음 연결 대기')


if __name__ == '__main__':
    main()
