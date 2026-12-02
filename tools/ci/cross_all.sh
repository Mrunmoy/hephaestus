#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
set -euo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$root"
for preset in cross-stm32f207 cross-stm32f407 cross-stm32h743 cross-zynq7000; do
  echo "=== $preset ==="
  cmake --preset "$preset"
  cmake --build --preset "$preset"
done
echo ALL_CROSS_OK
