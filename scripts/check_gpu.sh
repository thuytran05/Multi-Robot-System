#!/usr/bin/env bash
# Read-only NVIDIA GPU, Docker GPU runtime, OpenGL/EGL, and X11 readiness check
set -euo pipefail

echo "=== 1. Host Hardware & NVIDIA Driver ==="
if command -v nvidia-smi >/dev/null 2>&1; then
  nvidia-smi --query-gpu=name,driver_version,memory.total,memory.used,utilization.gpu --format=csv
else
  echo "[WARN] nvidia-smi not found on host -> GPU acceleration unavailable (use CPU headless fallback)."
  exit 1
fi

echo ""
echo "=== 2. Docker NVIDIA Runtime & CDI ==="
if docker info --format '{{json .Runtimes}}' 2>/dev/null | grep -qi nvidia; then
  echo "[OK] Docker nvidia runtime registered."
else
  echo "[WARN] Docker nvidia runtime not detected in docker info."
fi

echo ""
echo "=== 3. X11 Display & Xauthority (for Gazebo GUI) ==="
echo "DISPLAY=${DISPLAY:-<unset>}"
echo "XAUTHORITY=${XAUTHORITY:-<unset>}"
if [ -n "${XAUTHORITY:-}" ] && [ -r "${XAUTHORITY}" ]; then
  echo "[OK] XAUTHORITY file readable."
else
  echo "[WARN] XAUTHORITY not set or unreadable; GUI may need 'export XAUTHORITY=/run/user/$(id -u)/gdm/Xauthority'."
fi

echo ""
echo "=== 4. Container GPU Passthrough Check (warehouse_amr_ros) ==="
if docker ps --format '{{.Names}}' | grep -qx "warehouse_amr_ros"; then
  if docker exec warehouse_amr_ros nvidia-smi --query-gpu=name,memory.used,utilization.gpu --format=csv 2>/dev/null; then
    echo "[OK] NVIDIA GPU visible inside warehouse_amr_ros!"
  else
    echo "[INFO] warehouse_amr_ros is currently running in CPU headless mode (run 'make up-gpu' or 'make up-gui' to attach GPU)."
  fi
  echo "--- OpenGL / EGL inside container ---"
  docker exec warehouse_amr_ros bash -c 'echo "LIBGL_ALWAYS_SOFTWARE=$LIBGL_ALWAYS_SOFTWARE __GLX_VENDOR_LIBRARY_NAME=${__GLX_VENDOR_LIBRARY_NAME:-unset}"; glxinfo -B 2>/dev/null | grep -E "OpenGL vendor|OpenGL renderer|direct rendering" || true'
else
  echo "[INFO] warehouse_amr_ros container not running yet. Run 'make up-gpu' or 'make up-gui'."
fi
