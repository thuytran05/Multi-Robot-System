#!/usr/bin/env bash
# Read-only host environment & isolation verification for warehouse_amr_system
set -euo pipefail

echo "================================================================"
echo " warehouse_amr_system - Read-Only Host Environment Check"
echo "================================================================"

echo "[1/6] OS & Kernel:"
uname -srm
grep -E '^(PRETTY_NAME|VERSION_ID)=' /etc/os-release || true

echo ""
echo "[2/6] CPU, RAM, Disk:"
lscpu | grep -E 'Model name|CPU\(s\):|Core\(s\)|Thread\(s\)' || true
free -h
df -h /

echo ""
echo "[3/6] GPU:"
if command -v nvidia-smi >/dev/null 2>&1; then
  nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader
else
  echo "No NVIDIA GPU detected (software rendering / headless mode supported)."
fi

echo ""
echo "[4/6] Docker & Compose:"
docker --version
docker compose version

echo ""
echo "[5/6] Existing Containers & Port Conflict Check (18080, 15173):"
docker ps -a --format "table {{.Names}}\t{{.Image}}\t{{.Status}}"
for port in 18080 15173; do
  if ss -tln 2>/dev/null | grep -q ":${port} "; then
    echo "WARNING: Port ${port} is currently in use! Override BACKEND_PORT / FRONTEND_PORT in .env."
  else
    echo "OK: Port ${port} is free."
  fi
done

echo ""
echo "[6/6] ROS_DOMAIN_ID Check:"
echo "Host shell ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-<unset/default 0>}"
for cid in $(docker ps -q 2>/dev/null); do
  cname=$(docker inspect --format '{{.Name}}' "$cid")
  did=$(docker inspect --format '{{range .Config.Env}}{{println .}}{{end}}' "$cid" | grep '^ROS_DOMAIN_ID=' || true)
  if [ -n "$did" ]; then
    echo "Running container ${cname}: ${did}"
  fi
done
echo "Default warehouse_amr_system ROS_DOMAIN_ID=77 (configurable in .env)."
echo "================================================================"
