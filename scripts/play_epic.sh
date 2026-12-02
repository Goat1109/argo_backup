#!/usr/bin/env bash
# Recorded diagnostics only, in a private network/PID namespace without devices.
set -eo pipefail
workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
query=${1:-}
rate=${2:-1.0}
case ${3:-} in '') check_only=false;; --check) check_only=true;; *) echo 'Usage: play_epic.sh [bag directory or keyword] [rate] [--check]' >&2;exit 2;; esac
[[ "$rate" =~ ^[0-9]+([.][0-9]+)?$ && "${rate//[.0]/}" != '' ]] || { echo 'Rate must be positive' >&2;exit 2; }
if [[ -n "$query" && -f "$query/metadata.yaml" ]];then
 bag=$(realpath -- "$query")
else
 mapfile -d '' -t bags < <(python3 - "$workspace/bags" /home/radxa/super_bags_and_ulogs "$query" <<'PY'
import pathlib,sys
found=[];seen=set();query=sys.argv[3].casefold()
for root in sys.argv[1:3]:
 for p in pathlib.Path(root).rglob('metadata.yaml'):
  if not p.parent.name.startswith('epic'):continue
  if query and query not in str(p.parent).casefold():continue
  key=p.stat().st_ino,p.stat().st_dev
  if key in seen:continue
  seen.add(key);found.append(p)
for p in sorted(found,key=lambda p:p.stat().st_mtime,reverse=True):sys.stdout.buffer.write(str(p.parent).encode()+b'\0')
PY
 )
 ((${#bags[@]})) || { echo 'No EPIC bags found' >&2;exit 1; }
 if [[ -n "$query" ]];then bag=${bags[0]};else
  echo 'Available recorded EPIC bags:'
  for i in "${!bags[@]}";do printf '  [%d] %s\n' "$((i+1))" "${bags[i]}";done
  read -r -p "Select EPIC bag [1-${#bags[@]}] (default 1): " selection || selection=1
  selection=${selection:-1}
  [[ "$selection" =~ ^[0-9]+$ ]] && ((selection>=1 && selection<=${#bags[@]})) || exit 2
  bag=${bags[selection-1]}
 fi
fi
echo "[EPIC recorded view] $bag (${rate}x)"
echo 'Green: recorded flight / Cyan: EPIC guide / Orange: published SUPER polynomial, including rejected candidates.'
echo 'LiDAR display is reconstructed from recorded IMU poses; no EPIC/SUPER/controller or sensor driver is started.'
if [[ "$check_only" == true ]];then exit 0;fi
if ! docker image inspect argo_epic_replay:local >/dev/null 2>&1;then
 docker build -t argo_epic_replay:local -f "$workspace/scripts/epic_replay.Dockerfile" "$workspace/scripts"
fi
auth_args=()
auth_source=${XAUTHORITY:-}
if [[ ! -f "$auth_source" && -f /home/radxa/zenith_ws/.docker_xauth ]];then auth_source=/home/radxa/zenith_ws/.docker_xauth;fi
if [[ -f "$auth_source" ]];then
 auth_dir=$(mktemp -d /tmp/epic-replay-auth.XXXXXX)
 trap 'rm -rf -- "$auth_dir"' EXIT
 touch "$auth_dir/authority"
 xauth -f "$auth_source" nlist | sed 's/^..../ffff/' | xauth -f "$auth_dir/authority" nmerge -
 chmod 644 "$auth_dir/authority"
 auth_args=(-v "$auth_dir/authority:/tmp/replay.xauth:ro" -e XAUTHORITY=/tmp/replay.xauth)
else xhost +si:localuser:root >/dev/null;fi
flags=(-i);[[ -t 0 && -t 1 ]] && flags=(-it)
docker run --rm "${flags[@]}" --network none --cap-drop ALL --group-add "$(id -g)" --security-opt no-new-privileges \
 -e ROS_DOMAIN_ID=219 -e ROS_LOCALHOST_ONLY=1 -e DISPLAY="${DISPLAY:-:0}" -e ROS_LOG_DIR=/tmp/epic_replay_logs \
 -e LIBGL_ALWAYS_SOFTWARE=1 -e QT_X11_NO_MITSHM=1 \
 -e BAG_RATE="$rate" "${auth_args[@]}" -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
 -v "$workspace:/root/argo_ws:ro" -v "$bag:/input:ro" argo_epic_replay:local bash -c '
 set -eo pipefail
 source /opt/ros/humble/setup.bash
 source /root/argo_ws/install/setup.bash
 pids=()
 cleanup(){ trap - EXIT INT TERM;for pid in "${pids[@]}";do kill -TERM "$pid" 2>/dev/null || true;done;wait || true; }
 trap cleanup EXIT;trap "exit 130" INT;trap "exit 143" TERM
 python3 /root/argo_ws/scripts/epic_bag_viewer.py --bag /input --calibration /root/argo_ws/src/zav_real_control/config/super_lio_mid360s.yaml --ros-args -p use_sim_time:=true & pids+=("$!")
 ros2 run rviz2 rviz2 -d /root/argo_ws/scripts/rviz/epic_bag.rviz --ros-args -p use_sim_time:=true & pids+=("$!")
 sleep 4
 for pid in "${pids[@]}";do kill -0 "$pid";done
 python3 /root/argo_ws/scripts/bag_camera_preview.py /input & pids+=("$!")
 ros2 bag play /input --rate "$BAG_RATE" --clock 100 --disable-keyboard-controls --topics /livox/lidar /camera/image_raw /camera/full/image_raw/compressed /argo/super/odom /mission/exploration_path /zav/super/goal /planning_cmd/poly_traj /zav/epic/status /zav/super/controller_status
 echo "[EPIC] Playback complete. Close RViz or press Ctrl+C to exit."
 wait "${pids[1]}"
 '
