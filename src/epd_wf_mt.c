// Two-core waveform work (see epd_wf_mt.h). One worker per core: the bottom
// half of the rows always goes to the worker of the core the caller is NOT
// on, so the halves really run side by side whatever core the caller uses
// (an unpinned console task on the worker's core serialised them before).

#include "sdkconfig.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "epd_wf_mt.h"
#include "epd_quant.h"

typedef enum { J_PHASE, J_PHASE2, J_PHASE_PP, J_PHASE2_PP, J_PHASE_TP, J_PAIR_PLANE, J_PAIR_PLANE_BIN, J_TRANS_PLANE,
               J_PP_SCAN, J_SAME_HIST, J_QUANT } kind_t;

typedef struct {
    kind_t kind;
    const uint8_t *lut_a, *lut_b, *cur, *next;
    const uint8_t (*tabs)[256];
    const uint16_t *pp_in;
    const uint8_t *tp_in;
    uint16_t *pp_out;
    uint8_t *tp_out, *out_a, *out_b;
    size_t ps, os;
    epd_rect_t band;
    bool bin;
    epd_wf_span_t *span;
    uint16_t (*rowhist)[EPD_WF_LEVELS];
    uint32_t *hist_a, *hist_b;      // J_SAME_HIST: caller half, other half
    const epd_quant_t *q;
    uint8_t *blk;                   // J_QUANT: block buffer of the half (NULL: the shared one)
    epd_rect_t part_b;              // J_QUANT: the other half's logical rect
} job_t;

#define CORES 2

static TaskHandle_t s_worker[CORES];
static job_t s_job[CORES];
static SemaphoreHandle_t s_done, s_mx;
static uint8_t *s_qblk;     // the worker half's quantizer block buffer (internal RAM)
static uint32_t s_own_max, s_wait_max;     // caller half / waiting for the other half, us

static void run_job(const job_t *j)
{
    switch (j->kind) {
    case J_PHASE:
        epd_wf_phase(j->lut_a, j->cur, j->next, j->ps, j->out_a, j->os, j->band);
        break;
    case J_PHASE2:
        epd_wf_phase2(j->lut_a, j->lut_b, j->cur, j->next, j->ps, j->out_a, j->out_b, j->os, j->band);
        break;
    case J_PHASE_PP:
        epd_wf_phase_pp(j->lut_a, j->pp_in, j->ps, j->out_a, j->os, j->band);
        break;
    case J_PHASE2_PP:
        epd_wf_phase2_pp(j->lut_a, j->lut_b, j->pp_in, j->ps, j->out_a, j->out_b, j->os, j->band);
        break;
    case J_PHASE_TP:
        epd_wf_phase_tp(j->tabs, j->tp_in, j->ps, j->out_a, j->os, j->band);
        break;
    case J_PAIR_PLANE:
        epd_wf_pair_plane(j->cur, j->next, j->ps, j->pp_out, j->band);
        break;
    case J_PAIR_PLANE_BIN:
        epd_wf_pair_plane_bin(j->cur, j->next, j->ps, j->pp_out, j->band);
        break;
    case J_TRANS_PLANE:
        epd_wf_trans_plane(j->cur, j->next, j->ps, j->tp_out, j->band);
        break;
    case J_PP_SCAN:
        epd_wf_pair_plane_scan(j->cur, j->next, j->ps, j->pp_out, j->band, j->bin, j->span, j->rowhist);
        break;
    case J_SAME_HIST:
        epd_wf_same_hist(j->pp_in, j->ps, j->band, j->hist_a);
        break;
    case J_QUANT:
        if (j->blk) {
            epd_quant_rect_buf(j->q, j->cur, j->ps, j->band, j->out_a, NULL, j->os, j->blk);
        } else {
            epd_quant_rect(j->q, j->cur, j->ps, j->band, j->out_a, NULL, j->os);
        }
        break;
    }
}

static void worker(void *arg)
{
    const int core = (int)(intptr_t)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        run_job(&s_job[core]);
        xSemaphoreGive(s_done);
    }
}

esp_err_t epd_wf_mt_init(int priority)
{
    if (s_mx) {
        return ESP_OK;
    }
    s_done = xSemaphoreCreateBinary();
    SemaphoreHandle_t mx = xSemaphoreCreateMutex();
    if (!s_done || !mx) {
        return ESP_ERR_NO_MEM;
    }
    for (int c = 0; c < CORES; c++) {
#if CONFIG_SPIRAM && CONFIG_FREERTOS_TASK_CREATE_ALLOW_EXT_MEM
        // Stack in PSRAM (save internal RAM): the workers only compute, no flash access
        const UBaseType_t caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
#else
        const UBaseType_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
#endif
        if (xTaskCreatePinnedToCoreWithCaps(worker, c ? "epd_wf1" : "epd_wf0", 2048, (void *)(intptr_t)c, priority,
                                            &s_worker[c], c, caps) != pdPASS) {
            return ESP_ERR_NO_MEM;
        }
    }
    s_qblk = heap_caps_aligned_alloc(4, EPD_QUANT_BLOCK_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);    // NULL: one core
    s_mx = mx;
    return ESP_OK;
}

// The halves: the bottom rows go to the other core (J_QUANT: part_b, a
// J_SAME_HIST half counts into hist_b)
static void halve(job_t *j, job_t *o)
{
    *o = *j;
    if (j->kind == J_QUANT) {
        o->band = j->part_b;
        o->blk = s_qblk;
        return;
    }
    const int16_t top = (int16_t)(j->band.h / 2);
    o->band.y = (int16_t)(j->band.y + top);
    o->band.h = (int16_t)(j->band.h - top);
    o->hist_a = j->hist_b;
    j->band.h = top;
}

// The whole job on the calling core
static void run_alone(job_t j)
{
    run_job(&j);
    if (j.kind == J_QUANT && j.part_b.w > 0) {
        j.band = j.part_b;
        run_job(&j);
    }
}

static void split_wait(job_t j, TickType_t max_wait)
{
    const bool two = j.kind == J_QUANT ? j.part_b.w > 0 && s_qblk : j.band.h >= 2 && j.band.w > 0;
    if (!s_mx || !two || xSemaphoreTake(s_mx, max_wait) != pdTRUE) {
        run_alone(j);    // taken only by J_QUANT: another caller (a run) holds the workers
        return;
    }
    // An unpinned caller that migrates right after this read only makes the
    // halves run one after the other: slower, still correct
    const int other = xPortGetCoreID() ^ 1;
    halve(&j, &s_job[other]);
    xTaskNotifyGive(s_worker[other]);
    const int64_t t0 = esp_timer_get_time();
    run_job(&j);
    const int64_t t1 = esp_timer_get_time();
    xSemaphoreTake(s_done, portMAX_DELAY);
    const uint32_t own = (uint32_t)(t1 - t0), wait = (uint32_t)(esp_timer_get_time() - t1);
    if (j.kind != J_QUANT) {     // the stats are the run's
        s_own_max = own > s_own_max ? own : s_own_max;
        s_wait_max = wait > s_wait_max ? wait : s_wait_max;
    }
    xSemaphoreGive(s_mx);
}

static void split(job_t j)
{
    split_wait(j, portMAX_DELAY);
}

void epd_wf_mt_phase(const uint8_t *lut, const uint8_t *cur, const uint8_t *next, size_t plane_stride,
                     uint8_t *out, size_t out_stride, epd_rect_t band)
{
    split((job_t){.kind = J_PHASE, .lut_a = lut, .cur = cur, .next = next, .out_a = out, .ps = plane_stride,
                  .os = out_stride, .band = band});
}

void epd_wf_mt_phase2(const uint8_t *lut_a, const uint8_t *lut_b, const uint8_t *cur, const uint8_t *next,
                      size_t plane_stride, uint8_t *out_a, uint8_t *out_b, size_t out_stride, epd_rect_t band)
{
    split((job_t){.kind = J_PHASE2, .lut_a = lut_a, .lut_b = lut_b, .cur = cur, .next = next, .out_a = out_a,
                  .out_b = out_b, .ps = plane_stride, .os = out_stride, .band = band});
}

void epd_wf_mt_phase_pp(const uint8_t *lut, const uint16_t *pp, size_t pp_stride, uint8_t *out, size_t out_stride,
                        epd_rect_t band)
{
    split((job_t){.kind = J_PHASE_PP, .lut_a = lut, .pp_in = pp, .out_a = out, .ps = pp_stride, .os = out_stride,
                  .band = band});
}

void epd_wf_mt_phase2_pp(const uint8_t *lut_a, const uint8_t *lut_b, const uint16_t *pp, size_t pp_stride,
                         uint8_t *out_a, uint8_t *out_b, size_t out_stride, epd_rect_t band)
{
    split((job_t){.kind = J_PHASE2_PP, .lut_a = lut_a, .lut_b = lut_b, .pp_in = pp, .out_a = out_a, .out_b = out_b,
                  .ps = pp_stride, .os = out_stride, .band = band});
}

void epd_wf_mt_phase_tp(const uint8_t t[4][256], const uint8_t *tp, size_t tp_stride, uint8_t *out,
                        size_t out_stride, epd_rect_t band)
{
    split((job_t){.kind = J_PHASE_TP, .tabs = t, .tp_in = tp, .out_a = out, .ps = tp_stride, .os = out_stride,
                  .band = band});
}

void epd_wf_mt_pair_plane(const uint8_t *cur, const uint8_t *next, size_t plane_stride, uint16_t *pp,
                          epd_rect_t band)
{
    split((job_t){.kind = J_PAIR_PLANE, .cur = cur, .next = next, .pp_out = pp, .ps = plane_stride, .band = band});
}

void epd_wf_mt_pair_plane_bin(const uint8_t *cur, const uint8_t *next, size_t plane_stride, uint16_t *pp,
                              epd_rect_t band)
{
    split((job_t){.kind = J_PAIR_PLANE_BIN, .cur = cur, .next = next, .pp_out = pp, .ps = plane_stride,
                  .band = band});
}

void epd_wf_mt_trans_plane(const uint8_t *cur, const uint8_t *next, size_t plane_stride, uint8_t *tp,
                           epd_rect_t band)
{
    split((job_t){.kind = J_TRANS_PLANE, .cur = cur, .next = next, .tp_out = tp, .ps = plane_stride, .band = band});
}

void epd_wf_mt_pair_plane_scan(const uint8_t *cur, const uint8_t *next, size_t plane_stride, uint16_t *pp,
                               epd_rect_t band, bool bin, epd_wf_span_t *span,
                               uint16_t (*rowhist)[EPD_WF_LEVELS])
{
    split((job_t){.kind = J_PP_SCAN, .cur = cur, .next = next, .pp_out = pp, .ps = plane_stride, .band = band,
                  .bin = bin, .span = span, .rowhist = rowhist});
}

void epd_wf_mt_same_hist(const uint16_t *pp, size_t pp_stride, epd_rect_t band, uint32_t hist[EPD_WF_LEVELS])
{
    uint32_t other[EPD_WF_LEVELS] = {0};    // stays 0 when one core does the whole band
    split((job_t){.kind = J_SAME_HIST, .pp_in = pp, .ps = pp_stride, .band = band, .hist_a = hist,
                  .hist_b = other});
    if (band.w <= 0 || band.h <= 0) {
        return;     // epd_wf_same_hist zeroed hist
    }
    for (int g = 0; g < EPD_WF_LEVELS; g++) {
        hist[g] += other[g];
    }
}

void epd_wf_mt_quant_rect(const epd_quant_t *q, const uint8_t *l8, size_t l8_stride, epd_rect_t logical,
                          uint8_t *plane0, size_t pan_stride)
{
    epd_rect_t part[2];
    epd_quant_split(q, logical, part);
    // Never waits for the workers: a run that holds them keeps its timeline,
    // the frame is then quantized on this core alone
    split_wait((job_t){.kind = J_QUANT, .q = q, .cur = l8, .ps = l8_stride, .band = part[0], .part_b = part[1],
                       .out_a = plane0, .os = pan_stride},
               0);
}

void epd_wf_mt_set_priority(int priority)
{
    for (int c = 0; c < CORES; c++) {
        if (s_worker[c]) {
            vTaskPrioritySet(s_worker[c], (UBaseType_t)priority);
        }
    }
}

void epd_wf_mt_take_stats(uint32_t *own_max_us, uint32_t *wait_max_us)
{
    *own_max_us = s_own_max;
    *wait_max_us = s_wait_max;
    s_own_max = s_wait_max = 0;
}
