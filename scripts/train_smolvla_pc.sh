#!/usr/bin/env bash
# Fine-tune SmolVLA on the paper-ball demos on a desktop with an NVIDIA GPU (written for an RTX 2080, 8 GB,
# Omarchy/Arch). Self-contained: copy this one file to the desktop and run it. Safe to re-run: it resumes.
#   bash train_smolvla_pc.sh                # batch 8, falls back to 4 if the GPU runs out of memory
#   BATCH=4 bash train_smolvla_pc.sh        # force a batch size
# Result: nathantandrews/smolvla_so101_paperball on the Hugging Face Hub (private).
set -e
WORK=${WORK:-$HOME/so101-train}
DATASET=nathantandrews/so101_paperball
POLICY_REPO=nathantandrews/smolvla_so101_paperball
STEPS=${STEPS:-10000}
OUT=$WORK/outputs/smolvla_paperball

say() { echo -e "\n== $*"; }

say "GPU"
command -v nvidia-smi >/dev/null || { echo "nvidia-smi not found: the NVIDIA driver isn't installed (Omarchy normally sets it up when it detects an NVIDIA card); install it and reboot"; exit 1; }
nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv

say "Python environment in $WORK"
command -v uv >/dev/null || { echo "uv not found: sudo pacman -S uv"; exit 1; }
mkdir -p "$WORK" && cd "$WORK"
[ -x .venv/bin/python ] || uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python 'lerobot[dataset,training,smolvla]==0.7.0'
.venv/bin/python -c "import torch; assert torch.cuda.is_available(), 'PyTorch cannot see the GPU'; print('torch', torch.__version__, 'on', torch.cuda.get_device_name(0))"

say "Hugging Face login"
if ! .venv/bin/hf auth whoami >/dev/null 2>&1; then
  echo "Paste a Hugging Face token with WRITE access (huggingface.co -> Settings -> Access Tokens):"
  .venv/bin/hf auth login
fi
.venv/bin/hf auth whoami | head -1

train() {   # $1 = batch size
  .venv/bin/lerobot-train \
    --policy.path=lerobot/smolvla_base \
    --dataset.repo_id=$DATASET \
    --rename_map='{"observation.images.front": "observation.images.camera1"}' \
    --policy.empty_cameras=2 \
    --policy.device=cuda \
    --policy.repo_id=$POLICY_REPO --policy.push_to_hub=true \
    --policy.scheduler_decay_steps=$STEPS \
    --output_dir="$OUT" --job_name=smolvla_paperball \
    --steps=$STEPS --batch_size=$1 --num_workers=4 \
    --save_freq=1000 --log_freq=100 --trackio.enable=false 2>&1 | tee -a "$WORK/train.log"
  return "${PIPESTATUS[0]}"
}

if [ -f "$OUT/checkpoints/last/pretrained_model/train_config.json" ]; then
  say "Resuming from $(readlink -f "$OUT/checkpoints/last")"
  .venv/bin/lerobot-train --resume=true \
    --config_path="$OUT/checkpoints/last/pretrained_model/train_config.json" 2>&1 | tee -a "$WORK/train.log"
  exit "${PIPESTATUS[0]}"
fi

say "Training SmolVLA: $STEPS steps (log: $WORK/train.log; step_s in the log x $STEPS = total time)"
b=${BATCH:-8}
: > "$WORK/train.log"
if ! train "$b"; then
  if [ -z "$BATCH" ] && grep -q "out of memory" "$WORK/train.log" && [ ! -d "$OUT/checkpoints" ]; then
    say "Out of GPU memory at batch $b: retrying at batch 4"
    rm -rf "$OUT"
    train 4
  else
    echo "Training stopped; see $WORK/train.log. Re-run this script to resume from the last checkpoint."
    exit 1
  fi
fi
say "Done. Policy uploaded to $POLICY_REPO"
