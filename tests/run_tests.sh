#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="/tmp/h562_host_tests"

gcc -std=c11 -O2 -Wall -Wextra -Wshadow \
    -I"$ROOT/include" \
    "$ROOT/tests/test_ahrs.c" \
    "$ROOT/src/quaternion.c" \
    "$ROOT/src/biquadfilter.c" \
    "$ROOT/src/mahony.c" \
    -lm -o "$OUT"

"$OUT"
