#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd -- "$(dirname -- "$0")" && pwd)"
ROOT="$(dirname "$HERE")"
export PATH="$ROOT/.tools/mingw64/usr/bin:$PATH"
CXX="$ROOT/.tools/mingw64/usr/bin/x86_64-w64-mingw32-g++-posix"
cd "$HERE"
mkdir -p app runtime logs
"$CXX" -std=c++17 -O2 -static -DUNICODE -D_UNICODE -municode -mwindows -Isource \
 source/src/main.cpp source/src/core.cpp source/src/robot_device.cpp source/camera_client.cpp \
 source/vendor/doosan/DRFLWin64.lib -lcomdlg32 -luser32 -lgdi32 -lshell32 -lws2_32 -o app/VisualGripIntegrated.exe
