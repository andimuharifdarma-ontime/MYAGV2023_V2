#!/usr/bin/env bash
# Deploy workspace myAGV V.2.0 dari MacBook ke Raspberry Pi 4 via SSH
# Penggunaan:
#   ./tools/deploy_to_pi.sh                                # pakai alias ssh `myagv`
#   ./tools/deploy_to_pi.sh myagv2023@10.185.145.136       # pakai IP langsung
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
REMOTE_HOST="${1:-myagv}"
REMOTE_DIR="${2:-~/myagv_v2_ws}"
SSH_KEY="${SSH_KEY:-$HOME/.ssh/id_ed25519_utm}"
SSH_OPTS="-i ${SSH_KEY} -o BatchMode=yes -o ConnectTimeout=8 -o StrictHostKeyChecking=accept-new"

echo "Syncing ${REPO_ROOT} -> ${REMOTE_HOST}:${REMOTE_DIR} ..."
ssh ${SSH_OPTS} "${REMOTE_HOST}" "mkdir -p ${REMOTE_DIR}"

rsync -avz --delete \
  -e "ssh ${SSH_OPTS}" \
  --exclude '.DS_Store' \
  --exclude '.venv/' \
  --exclude '__pycache__/' \
  --exclude '*.pyc' \
  --exclude 'build/' \
  --exclude 'install/' \
  --exclude 'log/' \
  "${REPO_ROOT}/src" \
  "${REPO_ROOT}/tools" \
  "${REPO_ROOT}/prd" \
  "${REPO_ROOT}/plans" \
  "${REMOTE_HOST}:${REMOTE_DIR}/"

echo ""
echo "Deploy selesai! Jalankan build & test di Raspberry Pi 4:"
echo "  ssh ${SSH_OPTS} ${REMOTE_HOST}"
echo "  cd ${REMOTE_DIR} && source /opt/ros/humble/setup.bash"
echo "  colcon build --symlink-install --packages-select myagv_interfaces myagv_line_vision"
echo "  colcon test --packages-select myagv_line_vision && colcon test-result --verbose"
