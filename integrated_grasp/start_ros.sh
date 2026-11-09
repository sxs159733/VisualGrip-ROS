#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd -- "$(dirname -- "$0")" && pwd)"
ROOT="$(dirname "$HERE")"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-47}"
export ROS_LOG_DIR="$HERE/logs/ros"
export QT_QPA_PLATFORM_PLUGIN_PATH="$ROOT/.pixi/envs/default/plugins/platforms"
export QT_PLUGIN_PATH="$ROOT/.pixi/envs/default/plugins"
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
mkdir -p "$ROS_LOG_DIR" "$HERE/runtime"
# Invoke the existing locked ROS runtime, then override pixi's default domain inside it.
exec bash "$ROOT/scripts/ros" env ROS_DOMAIN_ID="$ROS_DOMAIN_ID" ROS_LOG_DIR="$HERE/logs/ros" ros2 launch "$HERE/integration.launch.py" "$@"
