#!/usr/bin/env bash
# ==============================================================================
# Runtime Gazebo GUI Toggle Controller (Phase 7.6 P0/P1)
# Attaches or detaches `gz sim -g` against the ALREADY RUNNING Gazebo Harmonic
# physics server inside `warehouse_amr_ros` WITHOUT restarting physics, robots,
# Open-RMF, or active warehouse tasks!
#
# Usage:
#   bash scripts/gazebo_gui.sh start [balanced|high]
#   bash scripts/gazebo_gui.sh stop
#   bash scripts/gazebo_gui.sh status
# ==============================================================================
set -euo pipefail

ACTION="${1:-status}"
QUALITY="${2:-balanced}"
CONTAINER="${AMR_RESOURCE_PREFIX:-warehouse_amr}_ros"

if ! docker ps --format '{{.Names}}' | grep -qx "${CONTAINER}"; then
  echo "[ERROR] Container ${CONTAINER} is not running. Start simulation first (e.g. 'make demo-5-gpu')." >&2
  exit 1
fi

is_server_running() {
  docker exec "${CONTAINER}" pgrep -f "gz sim.*-s" >/dev/null 2>&1
}

is_gui_running() {
  docker exec "${CONTAINER}" pgrep -f "gz sim.*-g" >/dev/null 2>&1
}

case "${ACTION}" in
  start)
    if ! is_server_running; then
      echo "[ERROR] No running Gazebo physics server ('gz sim -r -s') found in ${CONTAINER}." >&2
      echo "        Start simulation first with 'make demo-5-gpu' or 'make demo-1-gpu'." >&2
      exit 1
    fi
    if is_gui_running; then
      echo "[INFO] Gazebo GUI is already attached and running in ${CONTAINER} (no duplicate GUI spawned)."
      exit 0
    fi

    if [ "${QUALITY}" = "high" ]; then
      GUI_CFG="/workspace/config/gazebo/gui_high.config"
    else
      GUI_CFG="/workspace/config/gazebo/gui_balanced.config"
    fi

    # Allow local Docker container X11 connection cleanly if xhost is available
    if command -v xhost >/dev/null 2>&1 && [ -n "${DISPLAY:-}" ]; then
      xhost +local:docker >/dev/null 2>&1 || true
    fi

    docker exec -d "${CONTAINER}" bash -lc "
      source /opt/ros/jazzy/setup.bash
      export DISPLAY='${DISPLAY:-:1}'
      export XAUTHORITY=/tmp/.docker.xauth
      export QT_X11_NO_MITSHM=1
      export LIBGL_ALWAYS_SOFTWARE=0
      export __NV_PRIME_RENDER_OFFLOAD=1
      export __GLX_VENDOR_LIBRARY_NAME=nvidia
      export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
      export OGRE_RTT_MODE=Copy
      export GZ_SIM_RENDER_ENGINE_GUI=ogre2
      mkdir -p /workspace/benchmarks/logs
      nohup gz sim -g --gui-config '${GUI_CFG}' > /workspace/benchmarks/logs/gazebo_gui.log 2>&1 &
    "
    sleep 1.5
    if is_gui_running; then
      echo "[OK] Gazebo GUI attached to running simulation (profile=${QUALITY}, config=${GUI_CFG})."
      echo "     Closing GUI or running 'make gazebo-gui-stop' will NOT stop Gazebo physics or active tasks."
    else
      echo "[ERROR] Gazebo GUI exited unexpectedly. Check benchmarks/logs/gazebo_gui.log." >&2
      exit 1
    fi
    ;;

  stop)
    if ! is_gui_running; then
      echo "[INFO] Gazebo GUI is not running. Physics server untouched."
      exit 0
    fi
    docker exec "${CONTAINER}" bash -lc "pkill -INT -f 'gz sim.*-g' || true"
    sleep 1.0
    if is_gui_running; then
      docker exec "${CONTAINER}" bash -lc "pkill -TERM -f 'gz sim.*-g' || true"
      sleep 0.5
    fi
    if is_server_running; then
      echo "[OK] Gazebo GUI closed cleanly. Gazebo physics server & active tasks remain RUNNING."
    else
      echo "[WARN] Gazebo GUI closed; no Gazebo physics server currently running."
    fi
    ;;

  status)
    S_STAT="STOPPED"; is_server_running && S_STAT="RUNNING"
    G_STAT="DETACHED"; is_gui_running && G_STAT="ATTACHED"
    echo "Gazebo Server (${CONTAINER}): ${S_STAT} | Gazebo GUI: ${G_STAT}"
    ;;

  *)
    echo "Usage: $0 {start [balanced|high]|stop|status}" >&2
    exit 2
    ;;
esac
