#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "$0")" && pwd)"
if [[ ! -x "$ROOT/.pixi/envs/default/bin/python" || ! -f "$ROOT/visualgrip/prefix/.visualgrip-initialized" ]]; then
    echo '请先在此目录运行：bash 部署安装.sh'
    exit 2
fi
unset VISUALGRIP_BRIDGE_PORT
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-47}"
exec /usr/bin/python3 "$ROOT/integrated_grasp/run.py" "$@"
