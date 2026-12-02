#!/usr/bin/env bash
# Records sensors, or sensors + EPIC/SUPER diagnostics. Does not launch flight nodes.
set -eo pipefail

case "${1:-}" in
  livo|fastlivo) BAG_MODE=fastlivo ;;
  lio|fastlio) BAG_MODE=fastlio ;;
  superlivo) BAG_MODE=superlivo ;;
  superlio) BAG_MODE=superlio ;;
  epic) BAG_MODE=epic ;;
  *)
    echo "Usage: $0 {livo|lio|superlivo|superlio|epic}" >&2
    echo 'Start the estimator/camera separately before recording.' >&2
    exit 2
    ;;
esac
if [ "$#" -ne 1 ]; then
  echo "Usage: $0 {livo|lio|superlivo|superlio|epic}" >&2
  exit 2
fi

BAG_WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if ! command -v ros2 >/dev/null 2>&1; then
  if [ ! -f /opt/ros/humble/setup.bash ]; then
    echo 'ROS 2 Humble is unavailable. Run this script inside argo_dev.' >&2
    exit 1
  fi
  source /opt/ros/humble/setup.bash
fi
if [ -f "$BAG_WORKSPACE/install/setup.bash" ]; then
  source "$BAG_WORKSPACE/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-119}"
mkdir -p "$BAG_WORKSPACE/bags"
# Use Korean local time consistently, including inside a UTC-configured container.
BAG_TIMESTAMP="$(TZ=Asia/Seoul date +%y%m%d_%H%M%S)"
BAG_OUTPUT="$BAG_WORKSPACE/bags/${BAG_TIMESTAMP}_${BAG_MODE}"
if [ "$BAG_MODE" = epic ]; then
  BAG_OUTPUT="$BAG_WORKSPACE/bags/epic_debug_${BAG_TIMESTAMP}"
fi
if [ -e "$BAG_OUTPUT" ]; then
  echo "Bag path already exists: $BAG_OUTPUT. Retry after one second." >&2
  exit 1
fi

BAG_TOPICS=(/livox/lidar /livox/imu /camera/full/image_raw/compressed /camera/rear/image_raw/compressed /camera/front/diagnostics)
# Visual odometry replays consume the calibrated, timestamped navigation stream.
if [[ "$BAG_MODE" == fastlivo || "$BAG_MODE" == superlivo ]]; then
  BAG_TOPICS+=(/camera/image_raw)
fi
BAG_EXTRA_ARGS=()
if [ "$BAG_MODE" = epic ]; then
  BAG_TOPICS+=(
    /zav/epic/status /epic/state /epic/trigger
    /mission/st10_manual /mission/exploration_complete
    /epic/profile_path /epic/upstream_viewpoint /mission/exploration_path /zav/epic/profile_transform
    /epic/profile_cloud /viewpoint_centers
    /zav/super/goal /zav/super/entry_goal /planning_cmd/poly_traj
    /zav/super/controller_status /zav/super/rates /zav_real/status /zav_real/fc_rate_samples /zav_real/pilot_sticks
    /super_lio/odom /super_lio/imu/odom /zav/lio/odometry /zav/lio/odometry_raw_time
    /argo/super/odom /epic/profile_odom /time_cost /rosout
    /epic/decision /epic/heartbeat /zav/super/planner_cancel /zav/super/planner_status /planning/pos_cmd
    /zav/super/trajectory_feedback
    /super_lio/processing_time /tf /tf_static /parameter_events
  )
  BAG_EXTRA_ARGS+=(--qos-profile-overrides-path "$BAG_WORKSPACE/scripts/bag_epic_qos.yaml")
fi

echo "Saving: $BAG_OUTPUT"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "Topics: ${BAG_TOPICS[*]}"
echo 'Press Ctrl+C to stop recording and save the bag.'
exec ros2 bag record --max-cache-size 104857600 "${BAG_EXTRA_ARGS[@]}" -o "$BAG_OUTPUT" "${BAG_TOPICS[@]}"
