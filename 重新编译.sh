#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "$0")" && pwd)"
SDK="$ROOT/.tools/mecheye-sdk-2.6.0/opt/mech-mind/mech-eye-sdk"
if ! command -v g++ >/dev/null; then
    echo '重建 Linux 相机助手需要系统 g++（Ubuntu 可安装 build-essential）。预编译程序运行不需要重建。'
    exit 2
fi
mkdir -p "$ROOT/visualgrip/build"
g++ -std=c++17 -O2 -DVISUALGRIP_MECHEYE \
    "$ROOT/integrated_grasp/source/camera_native.cpp" \
    "$ROOT/integrated_grasp/source/src/camera_device.cpp" \
    -I"$ROOT/integrated_grasp/source" -I"$SDK/include" -L"$SDK/lib" \
    -lMechEyeApi '-Wl,-rpath,$ORIGIN/../../.tools/mecheye-sdk-2.6.0/opt/mech-mind/mech-eye-sdk/lib' \
    -o "$ROOT/visualgrip/build/camera_native"
bash "$ROOT/integrated_grasp/build.sh"
echo '源码重建完成。'
