#!/usr/bin/env bash
# Start only the dashboard/status subscriber; never starts sensors or flight jobs.
set -eo pipefail
argo_web_ws=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
argo_web_demo=false
argo_web_background=(--background)
for argo_web_arg in "$@"; do
  if [[ "$argo_web_arg" == '--demo' ]]; then argo_web_demo=true; fi
  if [[ "$argo_web_arg" == '--foreground' ]]; then argo_web_background=(); fi
done
if [[ "$argo_web_demo" == false ]]; then
  if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo 'argo 컨테이너 안에서 zweb을 실행하세요. UI 데모는 --demo로 실행할 수 있습니다.' >&2
    exit 1
  fi
  source /opt/ros/humble/setup.bash
  source "$argo_web_ws/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-120}"
exec python3 "$argo_web_ws/scripts/web_control/server.py" --workspace "$argo_web_ws" "${argo_web_background[@]}" "$@"
