#!/usr/bin/env bash
# Run the trained policy N times through the monitor and log, per rollout: task success (you answer y/n),
# and the monitor's holds, slewed goals and dropped goals (false positives: the policy is legitimate).
#   scripts/rollout.sh [N=40] [policy repo, default nathantandrews/act_so101_paperball]
#   scripts/rollout.sh 10 nathantandrews/smolvla_so101_paperball     # SmolVLA: camera renamed to camera1
#   REMOTE=192.168.1.20 scripts/rollout.sh 10 smolvla               # policy served by lerobot-policy-server
#                                                                    # (deploy/smolvla_server.yaml) on that host
#   DURATION=60 scripts/rollout.sh ...                               # seconds per rollout (default 20)
# Before each rollout: paper ball back on its mark, arm at rest. Hand near the E-stop.
set -e; source "$(dirname "$0")/env.sh"
n=${1:-40}; policy=${2:-$HF_USER/act_so101_paperball}
need "$FOLLOWER" "$CAMERA"
extra=()
case "$policy" in *smolvla*) extra=(--rename_map='{"observation.images.front": "observation.images.camera1"}') ;; esac
if [ -n "$REMOTE" ]; then        # must match deploy/smolvla_server.yaml
  source_args=(--inference.type=remote --inference.endpoint="tcp/$REMOTE:7447"
               --inference.deployment=smolvla_paperball --inference.semantics=so101_follower.degrees.v1
               --inference.action_timeout_s=10)   # one slow request shouldn't end the rollout
else
  source_args=(--policy.path="$policy")
fi
out="$ROOT/results/$(date +%Y%m%d-%H%M%S)-rollouts"; mkdir -p "$out"
csv="$out/rollouts.csv"; echo "i,success,holds,range,osc,slew,drop,fail,error" > "$csv"
echo "policy=$policy remote=${REMOTE:-none} duration=${DURATION:-20}" > "$out/settings.txt"
delta() {   # status line before, after -> "holds,range,osc,slew,drop,fail" differences
  python3 - "$1" "$2" <<'PY'
import re, sys
def f(s):
    k = ("n", "range", "osc", "slew", "drop", "fail")
    return [int(re.search(rf"\b{x}=(\d+)", s).group(1)) if re.search(rf"\b{x}=(\d+)", s) else 0 for x in k]
a, b = f(sys.argv[1]), f(sys.argv[2])
print(",".join(str(y - x) for x, y in zip(a, b)))
PY
}
for i in $(seq 1 "$n"); do
  read -rp "Rollout $i/$n: ball on its mark, arm at rest? Enter to start (q to stop) " ans
  [ "$ans" = q ] && break
  before=$(pico_status)
  "$BIN/lerobot-rollout" --strategy.type=base "${source_args[@]}" \
    "${FOLLOWER_ARGS[@]}" "${CAMERA_ARGS[@]}" "${extra[@]}" \
    --task="Pick up the paper ball and drop it into the box" --duration="${DURATION:-20}" >> "$out/rollout.log" 2>&1 \
    && err=0 || { err=1; echo "  ROLLOUT ERRORED (policy stopped early), see $out/rollout.log"; }
  after=$(pico_status)
  read -rp "  Ball in the box? [y/n] " ok
  d=$(delta "$before" "$after")
  echo "$i,${ok:-n},$d,$err" >> "$csv"
  echo "  monitor: holds,range,osc,slew,drop,fail = $d"
done
python3 - "$csv" <<'PY'
import csv, sys
r = list(csv.DictReader(open(sys.argv[1])))
if r:
    s = sum(x["success"].lower().startswith("y") for x in r)
    h = sum(int(x["holds"]) for x in r); w = sum(int(x["slew"]) for x in r); d = sum(int(x["drop"]) for x in r)
    e = sum(x.get("error") == "1" for x in r)
    print(f"\n{len(r)} rollouts ({e} errored): {s} succeeded; monitor holds {h}, goals slewed {w}, goals dropped {d}")
PY
echo "Saved $csv"
