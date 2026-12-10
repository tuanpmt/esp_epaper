// Host benchmark of the Plus quantizer (recab #3440): a full 684x1216 L8 UI
// frame to the 4 bpp 1216x684 panel plane, 90 degree rotation, as
// epd_backend_plus.c does it on every full-screen refresh.
//
// Two builds of this file (test_host/bench_quant.sh):
//  - bench_quant: -O2, no sanitizers. Wall time per frame for the whole rect
//    on one thread and for the two parts of epd_quant_split on two threads.
//    Host times only rank variants; the device runs at 80-320 MHz from PSRAM.
//  - bench_quant_cache (EPD_QUANT_TRACE defined): every L8 read and plane
//    write goes through a model of the ESP32-S31 L1 data cache (64 KB, 64 B
//    lines, 4-way LRU, write-back with write allocate; the way count is an
//    assumption, IDF does not state it). It counts the PSRAM line fills and
//    write-backs, the cost that dominates on the device: the quantizer was
//    only 2x faster at 320 MHz than at 80 MHz (r226b). The counts are
//    deterministic, so this build is also a test: it fails when a full frame
//    needs more PSRAM traffic than the bound below.

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#ifndef EPD_QUANT_TRACE
#include <pthread.h>
#endif

#include "epd_quant.h"

enum { LOG_W = 684, LOG_H = 1216, PAN_W = 1216, PAN_H = 684, PSTRIDE = PAN_W / 2 };

// A settings-like screen: white paper, black text strokes on rows of 44 px,
// gray dividers and a gray-filled header. GRAY4 is content-independent; the
// content only matters to the 1 bpp word path, kept realistic anyway.
static void make_frame(uint8_t *l8, size_t stride)
{
    uint32_t rng = 7;
    memset(l8, 0xFF, stride * LOG_H);
    for (int y = 0; y < 96; y++) {
        memset(l8 + (size_t)y * stride, 0xC0, LOG_W);
    }
    for (int row = 0; row < (LOG_H - 120) / 88; row++) {
        const int y0 = 120 + row * 88;
        for (int y = y0 + 24; y < y0 + 60; y++) {
            for (int x = 24; x < LOG_W - 24; x++) {
                rng = rng * 1103515245u + 12345u;
                if ((rng >> 16) % 5 == 0) {
                    l8[(size_t)y * stride + (size_t)x] = (uint8_t)((rng >> 8) & 1 ? 0x00 : 0x60);
                }
            }
        }
        memset(l8 + (size_t)(y0 + 86) * stride + 24, 0x80, LOG_W - 48);
    }
}

#ifdef EPD_QUANT_TRACE

enum { LINE = 64, WAYS = 4, SETS = 65536 / LINE / WAYS };

typedef struct {
    uintptr_t tag[SETS][WAYS];      // line address + 1, 0 = empty
    uint32_t age[SETS][WAYS];
    uint8_t dirty[SETS][WAYS];
    uint32_t clock;
    uint64_t fills, writebacks, l8_fills, plane_fills;
} dcache_t;

static dcache_t s_dc;
static const uint8_t *s_l8_lo, *s_l8_hi, *s_pl_lo, *s_pl_hi;

static void touch_line(uintptr_t line, int wr, int is_l8)
{
    const size_t set = (size_t)(line % SETS);
    int victim = 0;
    s_dc.clock++;
    for (int w = 0; w < WAYS; w++) {
        if (s_dc.tag[set][w] == line + 1) {
            s_dc.age[set][w] = s_dc.clock;
            s_dc.dirty[set][w] |= (uint8_t)wr;
            return;
        }
        if (s_dc.age[set][w] < s_dc.age[set][victim]) {
            victim = w;
        }
    }
    if (s_dc.tag[set][victim] && s_dc.dirty[set][victim]) {
        s_dc.writebacks++;
    }
    s_dc.fills++;   // write allocate: a written line is fetched too
    if (is_l8) {
        s_dc.l8_fills++;
    } else {
        s_dc.plane_fills++;
    }
    s_dc.tag[set][victim] = line + 1;
    s_dc.age[set][victim] = s_dc.clock;
    s_dc.dirty[set][victim] = (uint8_t)wr;
}

// Called by epd_quant.c (EPD_QUANT_TRACE); only the PSRAM buffers count
void quant_trace(const void *p, size_t n, int wr)
{
    const uint8_t *b = p;
    if (!b || !n) {
        return;
    }
    const int is_l8 = b >= s_l8_lo && b < s_l8_hi;
    if (!is_l8 && !(b >= s_pl_lo && b < s_pl_hi)) {
        return;     // the internal-RAM block buffer
    }
    for (uintptr_t l = (uintptr_t)b / LINE; l <= ((uintptr_t)b + n - 1) / LINE; l++) {
        touch_line(l, wr, is_l8);
    }
}

static void cache_flush(void)
{
    for (int s = 0; s < SETS; s++) {
        for (int w = 0; w < WAYS; w++) {
            s_dc.writebacks += s_dc.tag[s][w] && s_dc.dirty[s][w];
        }
    }
}

// PSRAM bytes moved for one rect quantization from a cold cache
static uint64_t traffic(const epd_quant_t *q, const uint8_t *l8, size_t stride, const epd_rect_t *parts, int n,
                        uint8_t *plane, const char *what)
{
    memset(&s_dc, 0, sizeof(s_dc));
    for (int i = 0; i < n; i++) {
        epd_quant_rect(q, l8, stride, parts[i], plane, NULL, PSTRIDE);
    }
    cache_flush();
    const uint64_t bytes = (s_dc.fills + s_dc.writebacks) * LINE;
    printf("  %-34s L8 fills %7llu  plane fills %6llu  write-backs %6llu  PSRAM %5llu KB\n", what,
           (unsigned long long)s_dc.l8_fills, (unsigned long long)s_dc.plane_fills,
           (unsigned long long)s_dc.writebacks, (unsigned long long)(bytes / 1024));
    return bytes;
}

// One stride: the traffic of the whole rect and of the two split parts
static void run_stride(size_t stride, uint64_t *one, uint64_t *two, uint64_t *floor_b)
{
    uint8_t *l8 = aligned_alloc(64, (stride * LOG_H + 63) / 64 * 64);
    uint8_t *plane = aligned_alloc(64, (size_t)PSTRIDE * PAN_H);
    make_frame(l8, stride);
    s_l8_lo = l8;
    s_l8_hi = l8 + stride * LOG_H;
    s_pl_lo = plane;
    s_pl_hi = plane + (size_t)PSTRIDE * PAN_H;
    epd_quant_t q;
    epd_quant_init(&q, LOG_W, LOG_H, PAN_W, PAN_H, EPD_ROT_90);
    epd_quant_set_mode(&q, EPD_Q_GRAY4, false);
    const epd_rect_t full = {0, 0, LOG_W, LOG_H};
    epd_rect_t part[2];
    epd_quant_split(&q, full, part);
    // The minimum: every L8 line read once, every plane line filled and written back once
    *floor_b = ((stride * LOG_H + 63) / 64 + 2 * ((size_t)PSTRIDE * PAN_H / 64)) * 64;
    printf("  L8 stride %zu: floor (each line once)  PSRAM %5llu KB\n", stride,
           (unsigned long long)(*floor_b / 1024));
    *one = traffic(&q, l8, stride, &full, 1, plane, "full frame, one core");
    *two = traffic(&q, l8, stride, &part[0], 1, plane, "part 0 of the split");
    *two += traffic(&q, l8, stride, &part[1], 1, plane, "part 1 of the split");
    free(l8);
    free(plane);
}

int main(void)
{
    printf("bench_quant_cache: Plus GRAY4 684x1216 rot 90, L1 D 64 KB / 64 B / %d-way model\n", WAYS);
    uint64_t one, two, floor_b;
    // LVGL's own stride (684, LV_DRAW_BUF_STRIDE_ALIGN 1): rows start at 16
    // different offsets in a cache line, so a tile of whole lines does not
    // exist; shown for comparison only
    run_stride(LOG_W, &one, &two, &floor_b);
    // The Plus stride (epd_lvgl_cfg_t.l8_line = 64): 704
    run_stride((LOG_W + 63) / 64 * 64, &one, &two, &floor_b);
    // Bound: within 10 % of the floor. Before #3440 a full frame read every
    // L8 line twice (2.5 MB for 1.6 MB of floor); a change that loses the
    // line reuse again fails here.
    int fail = 0;
    if (one > floor_b * 110 / 100 || two > floor_b * 110 / 100) {
        printf("FAIL full frame PSRAM traffic above floor + 10 %%\n");
        fail = 1;
    }
    printf("%s test_quant_cache (%d failure(s))\n", fail ? "FAILED" : "PASS", fail);
    return fail;
}

#else   // timing build

static double now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1e3 + ts.tv_nsec / 1e6;
}

typedef struct {
    const epd_quant_t *q;
    const uint8_t *l8;
    size_t stride;
    epd_rect_t r;
    uint8_t *plane, *blk;
} half_t;

static void *half_run(void *arg)
{
    const half_t *h = arg;
    epd_quant_rect_buf(h->q, h->l8, h->stride, h->r, h->plane, NULL, PSTRIDE, h->blk);
    return NULL;
}

int main(int argc, char **argv)
{
    const int iters = argc > 1 ? atoi(argv[1]) : 200;
    const size_t stride = (LOG_W + 63) / 64 * 64;   // the Plus L8 stride (l8_line = 64)
    uint8_t *l8 = aligned_alloc(64, (stride * LOG_H + 63) / 64 * 64);
    uint8_t *plane = aligned_alloc(64, (size_t)PSTRIDE * PAN_H);
    static uint8_t blk[2][EPD_QUANT_BLOCK_BYTES] __attribute__((aligned(4)));
    make_frame(l8, stride);
    epd_quant_t q;
    epd_quant_init(&q, LOG_W, LOG_H, PAN_W, PAN_H, EPD_ROT_90);
    epd_quant_set_mode(&q, EPD_Q_GRAY4, false);
    const epd_rect_t full = {0, 0, LOG_W, LOG_H};
    epd_rect_t part[2];
    epd_quant_split(&q, full, part);
    double best1 = 1e9, best2 = 1e9;
    for (int i = 0; i < iters; i++) {
        double t0 = now_ms();
        epd_quant_rect(&q, l8, stride, full, plane, NULL, PSTRIDE);
        double t1 = now_ms();
        best1 = t1 - t0 < best1 ? t1 - t0 : best1;
        half_t h[2] = {{&q, l8, stride, part[0], plane, blk[0]}, {&q, l8, stride, part[1], plane, blk[1]}};
        pthread_t th;
        t0 = now_ms();
        pthread_create(&th, NULL, half_run, &h[1]);
        half_run(&h[0]);
        pthread_join(th, NULL);
        t1 = now_ms();
        best2 = t1 - t0 < best2 ? t1 - t0 : best2;
    }
    const double px = (double)LOG_W * LOG_H;
    printf("bench_quant: Plus GRAY4 684x1216 rot 90, best of %d\n", iters);
    printf("  one thread   %.3f ms  %.2f ns/px\n", best1, best1 * 1e6 / px);
    printf("  two threads  %.3f ms  %.2f ns/px (thread start included)\n", best2, best2 * 1e6 / px);
    free(l8);
    free(plane);
    return 0;
}

#endif
