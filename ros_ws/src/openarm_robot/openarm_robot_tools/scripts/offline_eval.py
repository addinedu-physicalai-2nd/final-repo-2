"""
학습된 ACT 모델을 데이터셋 프레임에 넣어 '모델이 시연과 같은 action 을 예측하는지' 오프라인으로 확인 (로봇 불필요).

  - 학습에 쓴 에피소드(0~29)에서 예측이 시연을 잘 따라가면 → 학습은 됐음 (추론 실패 원인은 실제 환경 입력 차이 쪽)
  - 학습 에피소드에서도 예측이 시연과 다르면 → 학습/데이터 문제
  - 학습에서 뺀 에피소드(30, 31)에서만 크게 틀리면 → 일반화 부족 (데이터 부족·시연 방식 섞임)

사용 (5090, lerobot 0.7.0 가상환경):
  python offline_eval.py \
    --model ~/openarm/outputs/train/act_pick_tool3/checkpoints/last/pretrained_model \
    --repo-id local/pick_tool3 --root ~/openarm/datasets/pick_tool3 \
    --episodes 0 5 10 20 29 30 31 --out eval_tool3
결과: eval_tool3/summary.txt, eval_tool3/ep<N>.png  → 이 폴더를 압축해서 보내기
"""
import argparse
import os
from pathlib import Path

import numpy as np
import torch

from lerobot.datasets.lerobot_dataset import LeRobotDataset
from lerobot.policies import make_pre_post_processors
from lerobot.policies.act.modeling_act import ACTPolicy

p = argparse.ArgumentParser()
p.add_argument("--model", required=True)
p.add_argument("--repo-id", required=True)
p.add_argument("--root", required=True)
p.add_argument("--episodes", type=int, nargs="+", default=[0, 10, 20, 29, 30, 31])
p.add_argument("--train-episodes", type=int, default=30, help="학습에 쓴 에피소드 수 (0..N-1)")
p.add_argument("--stride", type=int, default=3, help="몇 프레임마다 예측할지")
p.add_argument("--out", default="eval_out")
args = p.parse_args()

dev = "cuda" if torch.cuda.is_available() else "cpu"
model_path = os.path.expanduser(args.model)
policy = ACTPolicy.from_pretrained(model_path).to(dev).eval()
pre, post = make_pre_post_processors(
    policy.config, pretrained_path=model_path,
    preprocessor_overrides={"device_processor": {"device": dev}},
)
cam_keys = list(policy.config.image_features)
print("device", dev, "| cameras", cam_keys, "| chunk", policy.config.chunk_size)

out = Path(args.out)
out.mkdir(parents=True, exist_ok=True)
lines = []
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

for ep in args.episodes:
    ds = LeRobotDataset(args.repo_id, root=os.path.expanduser(args.root), episodes=[ep])
    names = ds.meta.features["action"]["names"]
    idx = list(range(0, len(ds), args.stride))
    gt, pred = [], []
    for i in idx:
        item = ds[i]
        batch = {}
        for k, v in item.items():
            if torch.is_tensor(v):
                v = v.unsqueeze(0)
                if k in cam_keys and v.dtype == torch.uint8:
                    v = v.float() / 255.0
            elif isinstance(v, str):
                v = [v]                                     # 학습 때 DataLoader 가 묶은 형태와 맞춤
            batch[k] = v
        gt.append(item["action"].numpy())
        with torch.no_grad():
            b = pre(dict(batch))
            chunk = policy.predict_action_chunk(b)          # (1, chunk, dim), 정규화된 값
            a0 = post(chunk[:, 0])                          # 첫 action 을 원래 단위로
        pred.append(a0.squeeze(0).detach().cpu().numpy())
    gt, pred = np.array(gt), np.array(pred)
    err = np.abs(gt - pred)
    tag = "train" if ep < args.train_episodes else "HELD-OUT"
    line = f"ep{ep:3d} [{tag:8s}] frames={len(ds):4d}  MAE(rad) per joint: " + \
           " ".join(f"{n.split('.')[0][-6:]}={e:.3f}" for n, e in zip(names, err.mean(0))) + \
           f"  | mean={err[:, :7].mean():.3f}"
    print(line); lines.append(line)

    fig, axs = plt.subplots(2, 4, figsize=(18, 7))
    t = np.array(idx) / ds.fps
    for k, ax in enumerate(axs.flat):
        ax.plot(t, gt[:, k], "k-", lw=1.4, label="demo action")
        ax.plot(t, pred[:, k], "r--", lw=1.2, label="model pred")
        ax.set_title(names[k]); ax.grid(alpha=.3)
    axs[0, 0].legend()
    fig.suptitle(f"episode {ep} ({tag})"); fig.tight_layout()
    fig.savefig(out / f"ep{ep}.png", dpi=70); plt.close(fig)

(out / "summary.txt").write_text("\n".join(lines) + "\n")
print("saved to", out)
