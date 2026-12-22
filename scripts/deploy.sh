#!/usr/bin/env bash
# Copy my_ws/src/my_rosorin to the robot and build it there.
# Usage: scripts/deploy.sh [user@host]   (default ubuntu@192.168.4.30 = home Wi-Fi; USB is ubuntu@192.168.55.1, hotspot ubuntu@192.168.149.1)
set -euo pipefail
TARGET="${1:-ubuntu@192.168.4.30}"
HERE="$(cd "$(dirname "$0")/.." && pwd)"
rsync -av --delete --exclude __pycache__ --exclude build --exclude install --exclude log \
  "$HERE/my_ws/src/my_rosorin/" "$TARGET:~/ros2_ws/src/my_rosorin/"
${RSYNC_RSH:-ssh} "$TARGET" "zsh -ic 'cd ~/ros2_ws && colcon build --symlink-install --packages-select my_rosorin'"
echo "Built. On the robot run: source ~/ros2_ws/install/setup.zsh"
# Robot helper scripts (stopall.sh, savemap.sh, st.py ...) go to ~/my_tools (survives reboots, unlike /tmp).
rsync -av "$HERE/scripts/robot/" "$TARGET:~/my_tools/"
