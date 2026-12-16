"""가짜 정책 서버 (omx_policy_server.py 와 같은 소켓 프로토콜, torch 없음). policy_node 흐름 확인용
bi: 지금 자세 유지, 40 스텝 뒤 왼팔 그리퍼 열기 / place: 30 스텝 뒤 오른팔 그리퍼 열기
사용: python3 fake_policy_server.py [--port 6000]"""
import argparse
import json
from multiprocessing.connection import Listener

import numpy as np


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


FEATS = {
    'bi': {'observation.state': [12], 'observation.images.top': [3, 296, 610],
           'observation.images.left_wrist': [3, 240, 320], 'observation.images.right_wrist': [3, 240, 320]},
    'place': {'observation.state': [6], 'observation.images.top': [3, 320, 348],
              'observation.images.right_wrist': [3, 240, 320]},
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=6000)
    a = ap.parse_args()
    step = {}
    with Listener(('127.0.0.1', a.port), authkey=b'omx') as lis:
        print(f'가짜 정책 서버 127.0.0.1:{a.port}', flush=True)
        while True:
            conn = lis.accept()
            try:
                while True:
                    head, arrs = unpack(conn.recv_bytes())
                    cmd, name = head.get('cmd'), head.get('policy')
                    if cmd == 'info':
                        conn.send_bytes(json.dumps({k: {'features': v, 'act_dim': v['observation.state'][0]}
                                                    for k, v in FEATS.items()}).encode())
                    elif cmd == 'reset':
                        step[name] = 0
                        conn.send_bytes(b'{"ok": true}')
                    elif cmd == 'act':
                        st = arrs['observation.state'].astype(float)
                        for k, shp in FEATS[name].items():
                            assert list(arrs[k].shape) == ([shp[1], shp[2], 3] if 'images' in k else shp), (k, arrs[k].shape)
                        act = st.copy()
                        step[name] += 1
                        if name == 'bi':
                            act[5] = 0.6 if step[name] > 120 else 0.0
                            act[11] = 0.0
                        else:
                            act[5] = 0.9 if step[name] > 30 else 0.0
                        conn.send_bytes(json.dumps({'action': act.tolist(), 'ms': 1.0}).encode())
            except (EOFError, ConnectionResetError):
                pass


if __name__ == '__main__':
    main()
