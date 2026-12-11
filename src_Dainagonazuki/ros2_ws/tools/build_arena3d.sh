#!/usr/bin/env bash
# Build the headless arenas (2D musashi_arena and 3D musashi_arena3d) without ROS.
# Needs g++ and MuJoCo (pip install mujoco: the wheel ships the headers and libmujoco).
#   tools/build_arena3d.sh [out_dir]    -> out_dir/musashi_arena, out_dir/musashi_arena3d
set -euo pipefail
WS="$(cd "$(dirname "$0")/.." && pwd)"
OUT="${1:-$WS/build_arena}"
B="$WS/src/player/musashi_behavior"
G="$WS/src/shared/musashi_geometry/include"
MJ="${MUJOCO_DIR:-$(python3 -c 'import mujoco,os;print(os.path.dirname(mujoco.__file__))')}"
MJLIB="$(ls "$MJ"/libmujoco.so* | head -1)"
mkdir -p "$OUT/obj"
FLAGS="-std=c++17 -O2 -g -fPIC -I$B/include -I$B/src -I$G"
SRCS=$(find "$B/src/core" -name '*.cpp'; echo "$B/src/world_io.cpp")
# newest header: any header change rebuilds everything (struct layouts are shared)
HDR=$(find "$B/src" "$B/include" -name '*.h' -o -name '*.hpp' | xargs ls -t | head -1)
for f in $SRCS; do
  o="$OUT/obj/$(echo "${f#$B/}" | tr / _).o"
  if [ ! -f "$o" ] || [ "$f" -nt "$o" ] || [ "$HDR" -nt "$o" ]; then
    echo "g++ $FLAGS -w -DMUSASHI_BEHAVIOR_CORE -c $f -o $o"
  fi
done | xargs -r -P"$(nproc)" -I{} sh -c '{}'
rm -f "$OUT/libbehavior_core.a"
ar rcs "$OUT/libbehavior_core.a" "$OUT"/obj/*.o
g++ $FLAGS -Wall -Wextra "$B/src/arena/arena.cpp" "$OUT/libbehavior_core.a" -o "$OUT/musashi_arena"
g++ $FLAGS -Wall -Wextra -I"$MJ/include" "$B/src/arena3d/arena3d.cpp" "$OUT/libbehavior_core.a" \
  "$MJLIB" -Wl,-rpath,"$(dirname "$MJLIB")" -rdynamic -o "$OUT/musashi_arena3d"
echo "built $OUT/musashi_arena $OUT/musashi_arena3d"
