#!/usr/bin/env bash
# Host benchmark of the Plus full-frame quantization (bench_quant.c):
# wall time (-O2) and PSRAM traffic through an S31 data cache model.
# Usage: test_host/bench_quant.sh [iterations]
set -eu
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="${EPD_TEST_OUT:-$ROOT/build_host}"
mkdir -p "$OUT"
INC=(-I "$ROOT/include" -I "$ROOT/src" -I "$ROOT/test_host")
SRC=("$ROOT/src/epd_quant.c" "$ROOT/test_host/bench_quant.c")
cc -std=c11 -O2 -Wall -Wextra -Werror -D_DEFAULT_SOURCE "${INC[@]}" "${SRC[@]}" -o "$OUT/bench_quant" -lpthread
"$OUT/bench_quant" "${1:-200}"
cc -std=c11 -O2 -Wall -Wextra -Werror -D_DEFAULT_SOURCE "${INC[@]}" -include "$ROOT/test_host/quant_trace.h" \
    "${SRC[@]}" -o "$OUT/bench_quant_cache"
"$OUT/bench_quant_cache"
