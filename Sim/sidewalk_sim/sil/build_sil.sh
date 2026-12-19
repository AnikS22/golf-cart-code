#!/usr/bin/env bash
# Compile the REAL Teensy firmwares (Software/firmware/*/src/main.cpp, unmodified)
# against the host HAL in sil/hal/ into shared libraries the system sim loads.
#   sil/build/libmotion.so   sil/build/libpedals.so
# Re-run after any firmware edit (gemsys does this automatically when sources change).
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
FW="$(cd "$HERE/../../../Software/firmware" && pwd)"
OUT="$HERE/build"
mkdir -p "$OUT"
CXX="${CXX:-clang++}"
FLAGS=(-std=gnu++17 -O2 -g -shared -fPIC -DSIL_BUILD -I"$HERE/hal" -I"$FW/common/include"
       -Wno-unused-variable -Wno-unused-function -Wno-misleading-indentation)

"$CXX" "${FLAGS[@]}" -DMOTION_FW_VERSION='"sil"' \
    "$FW/motion_teensy/src/main.cpp" "$HERE/hal/sil_hal.cpp" -o "$OUT/libmotion.so"
"$CXX" "${FLAGS[@]}" -DPEDALS_FW_VERSION='"sil"' \
    "$FW/pedals_teensy/src/main.cpp" "$HERE/hal/sil_hal.cpp" -o "$OUT/libpedals.so"
echo "built: $OUT/libmotion.so $OUT/libpedals.so"
