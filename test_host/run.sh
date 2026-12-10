#!/usr/bin/env bash
# Host unit tests for the panel-independent esp_epaper v3 modules.
# Usage: test_host/run.sh [name-filter]. Exit code != 0 when a test fails.
set -u
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="${EPD_TEST_OUT:-$ROOT/build_host}"
mkdir -p "$OUT"
CFLAGS=(-std=c11 -Wall -Wextra -Werror -g -fsanitize=address,undefined -D_DEFAULT_SOURCE)
INC=(-I "$ROOT/include" -I "$ROOT/src" -I "$ROOT/src/controllers" -I "$ROOT/test_host")
STATUS=0
FILTER="${1:-}"

# run_test <name> <sources...>   (paths relative to the repo root)
run_test() {
    local name="$1"; shift
    [ -n "$FILTER" ] && [[ "$name" != *"$FILTER"* ]] && return
    local srcs=()
    for s in "$@"; do srcs+=("$ROOT/$s"); done
    if cc "${CFLAGS[@]}" "${INC[@]}" "${srcs[@]}" -o "$OUT/$name" -lm; then
        "$OUT/$name" || STATUS=1
    else
        echo "BUILD FAIL $name"; STATUS=1
    fi
}

# One line per test binary
run_test test_smoke test_host/test_smoke.c
run_test test_sched test_host/test_sched.c src/epd_sched.c
run_test test_quant src/epd_quant.c test_host/test_quant.c
run_test test_quant_block src/epd_quant.c test_host/quant_ref.c test_host/test_quant_block.c
run_test test_dirty src/epd_dirty.c test_host/test_dirty.c
run_test test_bus_rec test_host/epd_bus_rec.c test_host/test_bus_rec.c
run_test test_ssd1677 src/controllers/ssd1677.c src/controllers/ssd1677_lut.c test_host/epd_bus_rec.c test_host/test_ssd1677.c
run_test test_round src/epd_round.c test_host/test_round.c
run_test test_tps65185 src/controllers/tps65185.c test_host/tps_fake.c test_host/test_tps65185.c
run_test test_par_timing src/epd_par_timing.c test_host/test_par_timing.c
run_test test_wf_data src/epd_wf.c src/panels/e0470_wf_data.c test_host/test_wf_data.c
run_test test_wf src/epd_wf.c src/panels/e0470_wf_data.c test_host/test_wf.c
run_test test_wf_repeat src/epd_quant.c src/epd_wf.c src/panels/e0470_wf_data.c test_host/test_wf_repeat.c
run_test test_bus_bytes src/epd_wf.c src/panels/e0470_wf_data.c test_host/test_bus_bytes.c
run_test test_prep src/epd_quant.c src/epd_wf.c src/panels/e0470_wf_data.c test_host/test_prep.c
run_test test_par_run src/epd_par_run.c test_host/test_par_run.c
run_test test_ghost src/epd_ghost.c test_host/test_ghost.c
run_test test_plane src/epd_plane.c test_host/test_plane.c

# Plus full-frame quantization through a cache model: PSRAM traffic bound
# (bench_quant.c; test_host/bench_quant.sh also times it at -O2)
if [ -z "$FILTER" ] || [[ test_quant_cache == *"$FILTER"* ]]; then
    if cc "${CFLAGS[@]}" "${INC[@]}" -include "$ROOT/test_host/quant_trace.h" "$ROOT/src/epd_quant.c" \
        "$ROOT/test_host/bench_quant.c" -o "$OUT/test_quant_cache"; then
        "$OUT/test_quant_cache" || STATUS=1
    else
        echo "BUILD FAIL test_quant_cache"; STATUS=1
    fi
fi

exit $STATUS
