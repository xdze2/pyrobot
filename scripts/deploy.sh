#!/usr/bin/env bash
# Copy the code to the robot and (re)start the service.
#   scripts/deploy.sh            # default host robot.local
#   ROBOT=robot@192.168.1.20 scripts/deploy.sh
set -euo pipefail

ROBOT="${ROBOT:-robot@robot.local}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"

rsync -az --delete \
  --exclude='__pycache__' \
  --include='/pyrobot/***' --include='/config/***' --include='/deploy/***' \
  --exclude='*' \
  "$ROOT/" "$ROBOT:pyrobot/"

ssh "$ROBOT" '
  set -e
  if ! cmp -s ~/pyrobot/deploy/pyrobot.service /etc/systemd/system/pyrobot.service; then
    sudo cp ~/pyrobot/deploy/pyrobot.service /etc/systemd/system/pyrobot.service
    sudo systemctl daemon-reload
    sudo systemctl enable pyrobot
  fi
  sudo systemctl restart pyrobot
  sleep 2
  systemctl --no-pager --lines=8 status pyrobot
'
echo "Open http://${ROBOT#*@}:8000"
