#!/usr/bin/env bash
# ACT 학습 (5090 서버 ~/venv/il 또는 노트북 il_ros venv). 잡기 데이터 → ~/il_outputs/<이름>
#   12-10: LeRobot 기본 방식 — 데이터는 Hub 이름(leeswallow/gongubot_grasp)으로 받고, 본 학습이 끝나면 모델을 Hub 에 올림
#          (leeswallow/act_grasp[_TAG]). 예전처럼 로컬 폴더로: DATA_SRC=local bash il_train.sh ...  (먼저 한 번: hf auth login)
#   시험(1~2분):  bash il_train.sh smoke   (칸별: bash il_train.sh smoke 0 75-149)
#   본 학습:      bash il_train.sh [full 스텝수]   (기본 6만, 터미널을 닫아도 계속, 노트북 절전 막음)
#   칸별 학습:    bash il_train.sh full 60000 75-149 slot1   (에피소드 75~149번만, 이름에 slot1, D39)
#   진행 보기:    tail -f ~/il_outputs/train.log   (마지막으로 시작한 학습. 학습마다 <이름>.log 따로 남음)
set -e
MODE=${1:-full}
STEPS=${2:-60000}                                # 12-09: 첫 학습에서 6만이 가장 좋았음
EPS=${3:-}                                       # 에피소드 범위 '시작-끝' (비우면 전체)
TAG=${4:-}                                       # 이름에 붙일 말 (예: slot1)
HF_USER=${HF_USER:-leeswallow}
DATASET=${DATASET:-$HF_USER/gongubot_grasp}
DATA=~/il_data/grasp_ros                         # DATA_SRC=local 일 때만
OUT=~/il_outputs
mkdir -p "$OUT"

ARGS=(
  --dataset.repo_id="$DATASET"
  --dataset.image_transforms.enable=true        # 밝기·색 흔들기 → 조명 바뀌어도 덜 흔들림
  --policy.type=act
  --policy.chunk_size=30                         # 2초 앞까지 계획
  --policy.n_action_steps=15                     # 1초마다 다시 계획
  --policy.device=cuda
  --batch_size=8
  --num_workers=4
  --wandb.enable=false
)
if [ "${DATA_SRC:-hub}" = local ]; then
  ARGS+=(--dataset.root="$DATA")                 # 예전 방식 (로컬 폴더, 이름은 그대로)
  echo "데이터: 로컬 $DATA"
else
  echo "데이터: Hub $DATASET (처음 한 번 받으면 ~/.cache/huggingface 에 캐시)"
fi
if [ -n "$EPS" ]; then
  LIST=$(seq -s, "${EPS%-*}" "${EPS#*-}")
  ARGS+=(--dataset.episodes="[$LIST]")
  echo "에피소드 ${EPS} 만 학습 ($(echo "$LIST" | tr ',' '\n' | wc -l)개)"
fi

if [ "$MODE" = smoke ]; then
  rm -rf "$OUT/smoke"
  lerobot-train "${ARGS[@]}" --policy.push_to_hub=false --steps=200 --save_freq=200 --log_freq=50 \
    --output_dir="$OUT/smoke" --job_name=smoke
  echo "시험 학습 OK → 본 학습: bash $0"
else
  NAME=act_grasp${TAG:+_$TAG}_$(date +%m%d_%H%M)
  PUSH=(--policy.push_to_hub=true --policy.repo_id="$HF_USER/act_grasp${TAG:+_$TAG}")   # 끝나면 마지막 체크포인트를 Hub 에 (같은 이름이면 새 버전으로 덮음, 예전 것은 Hub 기록에 남음)
  [ "${PUSH_HUB:-1}" = 0 ] && PUSH=(--policy.push_to_hub=false)
  INH=()                                         # 노트북이면 절전 막기 (서버처럼 권한이 없으면 그냥 실행)
  if systemd-inhibit --what=sleep:idle --why=test true 2>/dev/null; then
    INH=(systemd-inhibit --what=sleep:idle:handle-lid-switch --why="ACT 학습")
  fi
  nohup "${INH[@]}" \
    lerobot-train "${ARGS[@]}" "${PUSH[@]}" --steps=$STEPS --save_freq=10000 --log_freq=200 \
    --output_dir="$OUT/$NAME" --job_name="$NAME" > "$OUT/$NAME.log" 2>&1 &
  if [ -f "$OUT/train.log" ] && [ ! -L "$OUT/train.log" ]; then
    mv "$OUT/train.log" "$OUT/train_old_$(date +%m%d_%H%M).log"   # 예전 방식 로그는 지우지 않고 이름만 바꿈
  fi
  ln -sf "$OUT/$NAME.log" "$OUT/train.log"     # 예전처럼 train.log 로도 봄 (덮어쓰지 않고 가리키기만)
  echo "학습 시작: $OUT/$NAME  (진행: tail -f $OUT/train.log)"
fi
