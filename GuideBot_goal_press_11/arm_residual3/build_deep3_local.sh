#!/usr/bin/env bash
# Repo-relative rebuild of build/target_press_quick_deep3 (used by run_forward_soft_r3z03.py).
# Same as deep2 except the faster forward-reach source.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd -- "$ROOT/../.." && pwd)"
SDK=/opt/unitree_robotics/unitree_sdk2
mkdir -p "$ROOT/build"
g++ -std=c++14 -O2 "$ROOT/target_press_quick_deep3.cpp" \
  -I"$REPO/GuideBot_arm_preset_01/native" \
  -I"$REPO/GuideBot_wall_target_reach_01" \
  -I"$REPO/GuideBot_arm_geometry_01" \
  -I"$SDK/include" -I"$SDK/thirdparty/include" -I"$SDK/thirdparty/include/ddscxx" \
  -L"$SDK/lib/aarch64" -L"$SDK/thirdparty/lib/aarch64" \
  -Wl,-rpath,"$SDK/thirdparty/lib/aarch64" \
  -lunitree_sdk2 -lddscxx -lddsc -lpthread \
  -o "$ROOT/build/target_press_quick_deep3"
"$ROOT/build/target_press_quick_deep3" --check
