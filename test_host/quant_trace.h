#pragma once
// Force-included by the cache-model build of bench_quant.c: routes the
// EPD_QUANT_TRACE hook of epd_quant.c into the model.
#include <stddef.h>

void quant_trace(const void *p, size_t n, int wr);
#define EPD_QUANT_TRACE(p, n, wr) quant_trace((p), (size_t)(n), (wr))
