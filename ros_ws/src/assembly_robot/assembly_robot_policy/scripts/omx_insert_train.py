#!/usr/bin/env python3
"""꽂힘 분류기 학습 (il_venv: torch + torchvision)

  python omx_insert_train.py --data insert_data.npz                  # 왼쪽만 / 오른쪽만 / 둘 다 비교 후 제일 좋은 것 저장
  python omx_insert_train.py --data insert_data.npz --cams both      # 하나만

에피소드 단위로 나눠서 검증 (마지막 20% 에피소드는 학습에 안 씀 → 처음 보는 에피소드에서의 성능)
출력: insert_clf.pt (+ insert_clf.json: 카메라, 크기, 임계값)
평가 지표
  정확도 / 꽂힘 정밀도(꽂힘이라 했을 때 진짜 꽂힘) / 꽂힘 재현율
  ★ 정밀도가 제일 중요: '안 꽂혔는데 꽂힘' 이라고 하면 왼팔이 놓아서 떨어짐. 임계값을 정밀도 99% 되게 고름
"""
import argparse
import json

import numpy as np
import torch
import torch.nn as nn


def make_model(in_ch):
    import torchvision
    try:
        m = torchvision.models.resnet18(weights=torchvision.models.ResNet18_Weights.DEFAULT)
    except Exception:
        print('  (참고) 사전학습 가중치를 못 받아서 처음부터 학습')
        m = torchvision.models.resnet18(weights=None)
    if in_ch != 3:                                           # 두 카메라를 채널로 이어 붙임 (6채널)
        w = m.conv1.weight.data
        m.conv1 = nn.Conv2d(in_ch, 64, 7, 2, 3, bias=False)
        m.conv1.weight.data = torch.cat([w] * (in_ch // 3), 1) / (in_ch // 3)
    m.fc = nn.Linear(m.fc.in_features, 1)
    return m


MEAN = torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1)
STD = torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1)


def to_tensor(L, R, cams, device):
    def one(x):
        t = torch.from_numpy(x).to(device).permute(0, 3, 1, 2).float() / 255
        return (t - MEAN.to(device)) / STD.to(device)
    if cams == 'left':
        return one(L)
    if cams == 'right':
        return one(R)
    return torch.cat([one(L), one(R)], 1)


def augment(x):
    # 밝기·대비 흔들기 + 몇 픽셀 이동 (조명·카메라 흔들림에 버티게)
    b = (torch.rand(x.shape[0], 1, 1, 1, device=x.device) - 0.5) * 0.4
    c = 1 + (torch.rand(x.shape[0], 1, 1, 1, device=x.device) - 0.5) * 0.4
    x = x * c + b
    dx, dy = np.random.randint(-6, 7), np.random.randint(-5, 6)
    return torch.roll(x, shifts=(dy, dx), dims=(2, 3))


def train_one(d, cams, a, device):
    ep = d['episode']
    eps = np.unique(ep)
    rng = np.random.default_rng(a.seed)
    val_eps = set(rng.choice(eps, size=max(1, int(len(eps) * a.val_frac)), replace=False))
    tr = np.array([e not in val_eps for e in ep])
    va = ~tr
    L, R, Y = d['left'], d['right'], d['label'].astype(np.float32)
    model = make_model(6 if cams == 'both' else 3).to(device)
    opt = torch.optim.AdamW(model.parameters(), lr=a.lr, weight_decay=1e-4)
    pos_w = torch.tensor([(Y[tr] == 0).sum() / max(1, (Y[tr] == 1).sum())], device=device)
    lossf = nn.BCEWithLogitsLoss(pos_weight=pos_w)
    idx_tr = np.where(tr)[0]
    for epoch in range(a.epochs):
        model.train()
        rng.shuffle(idx_tr)
        tot = 0.0
        for s in range(0, len(idx_tr), a.batch):
            b = idx_tr[s:s + a.batch]
            x = augment(to_tensor(L[b], R[b], cams, device))
            y = torch.from_numpy(Y[b]).to(device)
            loss = lossf(model(x).squeeze(1), y)
            opt.zero_grad(); loss.backward(); opt.step()
            tot += loss.item() * len(b)
        print(f'    [{cams}] epoch {epoch + 1}/{a.epochs} loss {tot / len(idx_tr):.4f}')
    # 검증
    model.eval()
    probs = []
    with torch.no_grad():
        for s in range(0, int(va.sum()), 256):
            b = np.where(va)[0][s:s + 256]
            probs.append(torch.sigmoid(model(to_tensor(L[b], R[b], cams, device)).squeeze(1)).cpu().numpy())
    p = np.concatenate(probs) if probs else np.zeros(0)
    y = Y[va]
    # 정밀도 99% 이상이 되는 가장 낮은 임계값
    thr = 0.5
    for t in np.linspace(0.5, 0.99, 50):
        pred = p >= t
        prec = (y[pred] == 1).mean() if pred.any() else 1.0
        if prec >= a.min_precision:
            thr = float(t)
            break
    pred = p >= thr
    acc = float((pred == (y == 1)).mean()) if len(y) else 0.0
    prec = float((y[pred] == 1).mean()) if pred.any() else 0.0
    rec = float(pred[y == 1].mean()) if (y == 1).any() else 0.0
    return model, {'cams': cams, 'thr': thr, 'acc': acc, 'precision': prec, 'recall': rec,
                   'val_episodes': sorted(int(e) for e in val_eps), 'n_val': int(va.sum())}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', default='insert_data.npz')
    ap.add_argument('--cams', choices=['left', 'right', 'both', 'all'], default='all')
    ap.add_argument('--epochs', type=int, default=8)
    ap.add_argument('--batch', type=int, default=64)
    ap.add_argument('--lr', type=float, default=3e-4)
    ap.add_argument('--val-frac', type=float, default=0.2)
    ap.add_argument('--min-precision', type=float, default=0.99)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--out', default='insert_clf')
    a = ap.parse_args()
    device = 'cuda' if torch.cuda.is_available() else 'cpu'
    d = dict(np.load(a.data))
    h, w = d['left'].shape[1:3]
    print(f'데이터 {len(d["label"])} 장 (꽂힘 {int(d["label"].sum())}), 이미지 {w}x{h}, {device}')
    best = None
    for cams in (['left', 'right', 'both'] if a.cams == 'all' else [a.cams]):
        model, r = train_one(d, cams, a, device)
        print(f'  ▶ {cams:5s}: 정확도 {r["acc"] * 100:.1f}%  꽂힘 정밀도 {r["precision"] * 100:.1f}%  '
              f'재현율 {r["recall"] * 100:.1f}%  (임계값 {r["thr"]:.2f}, 검증 {r["n_val"]} 장)')
        score = (r['precision'] >= a.min_precision, r['recall'], r['acc'])
        if best is None or score > best[0]:
            best = (score, model, r)
    _, model, r = best
    torch.save(model.state_dict(), f'{a.out}.pt')
    json.dump({**r, 'size_wh': [int(w), int(h)], 'arch': 'resnet18'}, open(f'{a.out}.json', 'w'), indent=1)
    print(f'저장: {a.out}.pt / {a.out}.json  → 카메라 {r["cams"]}, 임계값 {r["thr"]:.2f}')
    if r['recall'] < 0.5:
        print('  (주의) 재현율이 낮음: 꽂혀도 판정이 늦게 나올 수 있음. 에피소드를 늘리거나 --min-precision 0.97 로')


if __name__ == '__main__':
    main()
