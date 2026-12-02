#!/usr/bin/env bash
# Serve the SmolVLA policy from the desktop GPU to the laptop that drives the robot (LeRobot remote inference,
# Zenoh on TCP 7447). Uses the environment train_smolvla_pc.sh built in ~/so101-train. Ctrl-C stops it.
#   bash scripts/serve_smolvla_pc.sh
# On the laptop:  REMOTE=<this PC's IP> DURATION=30 scripts/rollout.sh 10 smolvla
# The server accepts one robot session at a time and only on your local network: it has no authentication,
# so don't expose port 7447 to the internet.
set -e
WORK=${WORK:-$HOME/so101-train}
CONFIG="$(cd "$(dirname "$0")/.." && pwd)/deploy/smolvla_server.yaml"
[ -f "$CONFIG" ] || { echo "missing $CONFIG (git pull the repo)"; exit 1; }
[ -x "$WORK/.venv/bin/python" ] || { echo "no environment in $WORK: run scripts/train_smolvla_pc.sh first"; exit 1; }
uv pip install --python "$WORK/.venv/bin/python" -q 'lerobot[dataset,training,smolvla,remote]==0.7.0'

if command -v ufw >/dev/null && sudo -n true 2>/dev/null; then
  sudo ufw status | grep -q "7447/tcp" || { echo "Opening TCP 7447 in ufw (local network only)"; sudo ufw allow from 192.168.0.0/16 to any port 7447 proto tcp; }
elif command -v ufw >/dev/null; then
  echo "If the laptop can't connect, open the port:  sudo ufw allow from 192.168.0.0/16 to any port 7447 proto tcp"
fi
echo "This PC's addresses (give one to the laptop as REMOTE=...):"
ip -4 -o addr show scope global | awk '{print "  " $2 ": " $4}' | sed 's|/[0-9]*||'
echo
exec "$WORK/.venv/bin/lerobot-policy-server" --config_path="$CONFIG"
