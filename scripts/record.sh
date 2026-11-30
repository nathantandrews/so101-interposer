#!/usr/bin/env bash
# Record teleoperated demos for policy training, through the monitor. Uploads to the Hugging Face Hub (private).
#   scripts/record.sh                 # up to 50 episodes into nathantandrews/so101_paperball
# Run it again after a break: it resumes automatically when demos already exist.
# Task: crumple a sheet of white paper into a ball, pick it up, drop it into the box.
# Per episode: 20 s to do the task, then 10 s to put the ball back and the arm at rest.
# Keys, typed in this terminal (keep it focused): n = end this demo now, r = redo this demo, q = stop and save.
# (Right / Left / Esc work too.) Ctrl-C also stops and saves; press it once and wait for the upload.
set -e; source "$(dirname "$0")/env.sh"
need "$FOLLOWER" "$LEADER" "$CAMERA"
root="$HOME/.cache/huggingface/lerobot/$DATASET"
resume=(); [ -f "$root/meta/info.json" ] && resume=(--resume=true)
[ ${#resume[@]} -gt 0 ] && echo "Adding to the existing dataset in $root"
log="$ROOT/results/record-$(date +%Y%m%d-%H%M%S).log"
trap 'true' INT          # Ctrl-C stops lerobot-record (which saves and uploads), not this script
echo "Pico before: $(pico_status)" | tee "$log"
"$BIN/lerobot-record" "${FOLLOWER_ARGS[@]}" "${CAMERA_ARGS[@]}" "${LEADER_ARGS[@]}" \
  --dataset.repo_id="$DATASET" --dataset.single_task="Pick up the paper ball and drop it into the box" \
  --dataset.num_episodes=50 --dataset.episode_time_s=20 --dataset.reset_time_s=10 --dataset.fps=30 \
  --dataset.private=true --dataset.push_to_hub=true --dataset.no_stamp=true --dataset.root="$root" "${resume[@]}" "$@" 2>&1 | tee -i -a "$log" || true
echo "Pico after:  $(pico_status)" | tee -a "$log"
echo "Holds, slews and drops above = false positives during recording. Log: $log"
