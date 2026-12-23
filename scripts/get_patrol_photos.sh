#!/usr/bin/env bash
# Copy security-patrol photos from the robot to patrol_photos/ on this laptop.
# Usage: scripts/get_patrol_photos.sh [user@host]   (default ubuntu@192.168.4.30)
# patrol_photos/ is git-ignored: photos of your home stay on this laptop.
set -euo pipefail
TARGET="${1:-ubuntu@192.168.4.30}"
HERE="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p "$HERE/patrol_photos"
rsync -av ${RSYNC_RSH:+-e "$RSYNC_RSH"} "$TARGET:~/patrol_photos/" "$HERE/patrol_photos/"
echo "Photos are in $HERE/patrol_photos/"
