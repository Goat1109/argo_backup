#!/usr/bin/env bash
# Offline viewer only. Does not source ROS, start containers or connect to the FC.
set -euo pipefail

ARGO_PLOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
case "${1:-}" in
  -h|--help) exec python3 "$ARGO_PLOT_DIR/plot_log60.py" "$@" ;;
esac
ARGO_PLOT_TAG="$(python3 -c 'import platform,sys; print("python%d.%d-%s" % (sys.version_info.major,sys.version_info.minor,platform.machine()))')"
ARGO_PLOT_CACHE="${XDG_CACHE_HOME:-$HOME/.cache}/argo-flight-plot"
ARGO_PLOT_DEPS="$ARGO_PLOT_CACHE/$ARGO_PLOT_TAG"
export PYTHONPATH="$ARGO_PLOT_DEPS${PYTHONPATH:+:$PYTHONPATH}"
export MPLCONFIGDIR="$ARGO_PLOT_CACHE/matplotlib"
if ! python3 -c 'import numpy, matplotlib, tornado' >/dev/null 2>&1; then
  echo '[INFO] Installing plot dependencies in the user cache (first run only).'
  mkdir -p "$ARGO_PLOT_DEPS"
  python3 -m pip install --target "$ARGO_PLOT_DEPS" 'numpy>=1.23,<3' 'matplotlib>=3.6,<4' 'tornado>=6,<7'
fi
exec python3 "$ARGO_PLOT_DIR/plot_log60.py" "$@"
