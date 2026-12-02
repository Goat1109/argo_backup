#!/usr/bin/env bash
# Host user service: supervise the web server only. No ROS flight jobs here.
set -eo pipefail
for argo_boot_attempt in {1..30}; do
  if docker info --format '{{.ServerVersion}}' >/dev/null 2>&1; then break; fi
  sleep 2
done
docker start argo_dev >/dev/null
exec docker exec \
  -e ROS_DOMAIN_ID=120 \
  -e ARGO_WEB_PUBLIC_URL=http://argo.local:8088 \
  argo_dev /root/argo_ws/scripts/run_web_remote.sh --foreground
