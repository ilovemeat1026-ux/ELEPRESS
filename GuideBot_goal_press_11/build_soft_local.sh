#!/usr/bin/env bash
# Repo-relative rebuild of build/base_adjust_soft (base avoidance/approach controller).
# The original build.sh targets base_adjust.cpp with hardcoded /home/lxy include paths;
# this one builds base_adjust_soft.cpp using only this repo's sibling dirs.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd -- "$ROOT/.." && pwd)"
SDK=/opt/unitree_robotics/unitree_sdk2
mkdir -p "$ROOT/build"
g++ -std=c++17 -O2 "$ROOT/base_adjust_soft.cpp" \
  -I"$REPO/GuideBot_arm_preset_01/native" \
  -I"$SDK/include" -I"$SDK/thirdparty/include" -I"$SDK/thirdparty/include/ddscxx" \
  -L"$SDK/lib/aarch64" -L"$SDK/thirdparty/lib/aarch64" \
  -Wl,-rpath,"$SDK/thirdparty/lib/aarch64" \
  -lunitree_sdk2 -lddscxx -lddsc -lpthread \
  -o "$ROOT/build/base_adjust_soft"
"$ROOT/build/base_adjust_soft" --check
