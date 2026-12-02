#!/usr/bin/env bash
set -eo pipefail
WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
BAGS="$WORKSPACE/bags"
query="${1:-}"
rate="${2:-1.0}"
show_camera=false
case "${3:-}" in
  --camera) show_camera=true ;;
  '') ;;
  *) echo "Usage: $0 [bag] [rate] [--camera]" >&2; exit 2 ;;
esac
target=""
if [[ -n "$query" && -d "$BAGS/$query" ]]; then
  target="$BAGS/$query"
elif [[ -n "$query" && -d "$query" ]]; then
  target="$(realpath "$query")"
else
  mapfile -t matches < <(find "$BAGS" -mindepth 1 -maxdepth 1 -type d -name "*${query// /_}*" -printf '%T@ %p\n' | sort -rn | cut -d' ' -f2-)
  if [[ -n "$query" && ${#matches[@]} -gt 0 ]]; then target="${matches[0]}"; fi
fi
if [[ -n "$query" && -z "$target" ]]; then
  echo "[ERROR] No bag matches '$query' in $BAGS" >&2
  exit 1
fi
if [[ -z "$target" ]]; then
  mapfile -t matches < <(find "$BAGS" -mindepth 1 -maxdepth 1 -type d \( -name '*superlio*' -o -name '*superlivo*' \) -printf '%T@ %p\n' | sort -rn | cut -d' ' -f2-)
  ((${#matches[@]})) || { echo "[ERROR] No SUPER-LIO bags in $BAGS" >&2; exit 1; }
  echo 'Available SUPER-LIO / SUPER-LIO + Camera bags:'
  for i in "${!matches[@]}"; do printf '  [%d] %s\n' "$((i+1))" "$(basename "${matches[i]}")"; done
  read -r -t 10 -p "Select bag [1-${#matches[@]}] (default: 1): " selection || selection=1
  echo
  selection="${selection:-1}"
  [[ "$selection" =~ ^[0-9]+$ ]] && ((selection >= 1 && selection <= ${#matches[@]})) || { echo '[ERROR] Invalid selection' >&2; exit 1; }
  target="${matches[selection-1]}"
fi
# zplay also accepts an absolute path from the Zenith bag list.
if [[ "$target" == /home/radxa/zenith_ws/bags/* && -d "$BAGS/$(basename "$target")" ]]; then
  target="$BAGS/$(basename "$target")"
fi
case "$target" in "$BAGS"/*) ;; *) echo "[ERROR] Bag must be inside $BAGS" >&2; exit 1;; esac
[[ -f "$target/metadata.yaml" ]] || { echo "[ERROR] Missing metadata.yaml: $target" >&2; exit 1; }
if ! docker inspect argo_dev >/dev/null 2>&1; then echo '[ERROR] argo_dev container does not exist. Create it with docker/run_container.sh.' >&2; exit 1; fi
docker start argo_dev >/dev/null
command -v xhost >/dev/null 2>&1 && xhost +local:root >/dev/null 2>&1 || true
flags=(-i); [[ -t 0 && -t 1 ]] && flags=(-it)
echo "[SUPER-LIO] Bag: $target (rate: ${rate}x)"
echo "[SUPER-LIO] Recorded camera display: $show_camera"
docker exec "${flags[@]}" -e DISPLAY="${DISPLAY:-:0}" -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-119}" -e BAG_PATH="/root/argo_ws/bags/$(basename "$target")" -e BAG_RATE="$rate" -e SHOW_CAMERA="$show_camera" argo_dev bash -c '
  set -eo pipefail
  source /opt/ros/humble/setup.bash
  source /root/argo_ws/install/setup.bash
  rviz_args=()
  preview_pid=""
  if [[ "$SHOW_CAMERA" == true ]]; then
    rviz_args=(rviz_config:=/root/argo_ws/scripts/rviz/superlivo_bag.rviz)
    python3 - <<"PY_CAMERA"
import os
from pathlib import Path
import yaml
info = yaml.safe_load((Path(os.environ["BAG_PATH"]) / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
n = sum(t["message_count"] for t in info["topics_with_message_count"] if t["topic_metadata"]["name"] in ("/camera/image_raw", "/camera/full/image_raw/compressed"))
print("[CAMERA] Recorded images:", n)
if n == 0:
    print("[WARNING] No camera images recorded in this bag")
PY_CAMERA
    python3 /root/argo_ws/scripts/bag_camera_preview.py "$BAG_PATH" & preview_pid=$!
  fi
  ros2 launch zav_real_control sensors_super_lio.launch.py start_driver:=false camera:=false adapt_odometry:=false rviz:=true "${rviz_args[@]}" </dev/null &
  launch_pid=$!
  cleanup() { trap - EXIT INT TERM; kill -TERM "$launch_pid" ${preview_pid:+"$preview_pid"} 2>/dev/null || true; wait "$launch_pid" 2>/dev/null || true; }
  trap cleanup EXIT
  trap "exit 130" INT
  trap "exit 143" TERM
  sleep 4
  kill -0 "$launch_pid" 2>/dev/null || { echo "[ERROR] SUPER-LIO launch failed" >&2; exit 1; }
  ros2 bag play "$BAG_PATH" --rate "$BAG_RATE" --disable-keyboard-controls
  echo "[INFO] Playback complete. Close RViz or press Ctrl+C to exit."
  wait "$launch_pid"
'
