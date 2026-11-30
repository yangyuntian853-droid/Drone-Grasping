#!/bin/bash
# 编译摆动目标驱动插件（不需要 colcon），产物直接落进包的 plugins/ 目录。
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
OUT="${1:-$HERE}"

CXXFLAGS="$(pkg-config --cflags gz-sim8 gz-plugin2 2>/dev/null || true)"
LIBS="$(pkg-config --libs gz-sim8 gz-plugin2 2>/dev/null || true)"

if [ -z "$CXXFLAGS" ]; then
  echo "找不到 gz-sim8 的 pkg-config，先 source /opt/ros/jazzy/setup.bash" >&2
  exit 1
fi

echo "编译 libswing_pose_driver.so -> $OUT"
g++ -O2 -shared -fPIC -std=c++17 $CXXFLAGS \
    "$HERE/swing_pose_driver.cc" \
    -o "$OUT/libswing_pose_driver.so" \
    $LIBS
echo "OK: $OUT/libswing_pose_driver.so"
