#!/usr/bin/env bash
set -euo pipefail

out="${1:?usage: $0 <output.mp4> [seconds]}"
seconds="${2:-24}"
display="${DISPLAY:-:1145}"

ffmpeg -y \
  -f x11grab \
  -video_size 1920x1080 \
  -framerate 30 \
  -i "$display" \
  -t "$seconds" \
  -c:v libx264 \
  -preset ultrafast \
  -pix_fmt yuv420p \
  "$out"
