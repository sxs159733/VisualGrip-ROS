#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd -- "$(dirname -- "$0")/.." && pwd)"
ROOT="$(dirname "$HERE")"
export PATH="$ROOT/.tools/mingw64/usr/bin:$PATH"
"$ROOT/.tools/mingw64/usr/bin/x86_64-w64-mingw32-g++-posix" -std=c++17 -O2 -static -I"$HERE/source" \
 "$HERE/tests/virtual_api_test.cpp" "$HERE/source/src/robot_device.cpp" \
 "$HERE/source/vendor/doosan/DRFLWin64.lib" -lws2_32 -o "$HERE/tests/virtual_api_test.exe"
