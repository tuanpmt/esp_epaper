// The per-run prep of the Plus backend, old against new (recab #3324):
//  - old: pair plane, then epd_wf_changed_box, then epd_wf_job_begin
//    (epd_wf_same_hist over the aligned box), every one a pass of its own;
//  - new: epd_wf_pair_plane_scan in two halves (as epd_wf_mt_pair_plane_scan
//    on two cores, in either order), epd_wf_scan_box, epd_wf_scan_hist and
//    epd_wf_job_begin_hist.
// Every phase must put the same bytes on the bus, the box, the histogram,
// the pair plane and the drive counts must match, on full, partial,
// one-row, empty and panel-edge frames. Then the quantizer split
// (epd_quant_split + epd_quant_rect_buf, as epd_wf_mt_quant_rect): the two
// parts write disjoint panel rows and together the bytes of the whole rect.
#include <stdlib.h>
#include <string.h>
#include "check.h"
#include "epd_quant.h"
#include "epd_wf.h"

static uint32_t s_rng = 0x3324u;

static uint32_t rnd(void)
{
    s_rng ^= s_rng << 13;
    s_rng ^= s_rng >> 17;
    s_rng ^= s_rng << 5;
    return s_rng;
}

// ---- prep ----

typedef struct {
    int w, h;
    size_t ps, os;
    uint8_t *cur, *next;
    uint16_t *pp_old, *pp_new;
    uint8_t *out_old, *out_new;
    uint8_t *lut;
    epd_wf_span_t *span;
    uint16_t (*rowhist)[EPD_WF_LEVELS];
} panel_t;

static void panel_init(panel_t *p, int w, int h)
{
    p->w = w;
    p->h = h;
    p->ps = (size_t)w / 2;
    p->os = (size_t)w / 4;
    p->cur = aligned_alloc(64, p->ps * (size_t)h);
    p->next = aligned_alloc(64, p->ps * (size_t)h);
    p->pp_old = aligned_alloc(64, p->ps * (size_t)h * 2);
    p->pp_new = aligned_alloc(64, p->ps * (size_t)h * 2);
    p->out_old = aligned_alloc(64, p->os * (size_t)h);
    p->out_new = aligned_alloc(64, p->os * (size_t)h);
    p->lut = aligned_alloc(64, EPD_WF_PAIR_LUT_SIZE);
    p->span = malloc(sizeof(*p->span) * (size_t)h);
    p->rowhist = malloc(sizeof(*p->rowhist) * (size_t)h);
}

static void panel_free(panel_t *p)
{
    free(p->cur);
    free(p->next);
    free(p->pp_old);
    free(p->pp_new);
    free(p->out_old);
    free(p->out_new);
    free(p->lut);
    free(p->span);
    free(p->rowhist);
}

static void set_px(const panel_t *p, uint8_t *plane, int x, int y, int v)
{
    uint8_t *b = &plane[(size_t)y * p->ps + (size_t)x / 2];
    *b = (uint8_t)(x & 1 ? (*b & 0xF0) | v : (*b & 0x0F) | (v << 4));
}

// cur: a gray page (levels 0..15, mostly white); next = cur with the pixels
// of r changed with probability pct %
static void frame(panel_t *p, epd_rect_t r, int pct)
{
    for (size_t i = 0; i < p->ps * (size_t)p->h; i++) {
        const uint32_t v = rnd();
        p->cur[i] = (v & 3) ? 0xFF : (uint8_t)(v >> 8);
    }
    memcpy(p->next, p->cur, p->ps * (size_t)p->h);
    for (int y = r.y; y < r.y + r.h; y++) {
        for (int x = r.x; x < r.x + r.w; x++) {
            if ((int)(rnd() % 100) < pct) {
                set_px(p, p->next, x, y, (int)(rnd() & 15));
            }
        }
    }
}

static void split_hist(const uint16_t *pp, size_t pp_stride, epd_rect_t band, uint32_t hist[EPD_WF_LEVELS])
{
    // As epd_wf_mt_same_hist: two halves of the rows, the counts summed
    const int16_t top = (int16_t)(band.h / 2);
    epd_rect_t a = band, b = band;
    a.h = top;
    b.y = (int16_t)(band.y + top);
    b.h = (int16_t)(band.h - top);
    uint32_t hb[EPD_WF_LEVELS];
    epd_wf_same_hist(pp, pp_stride, a, hist);
    epd_wf_same_hist(pp, pp_stride, b, hb);
    for (int g = 0; g < EPD_WF_LEVELS; g++) {
        hist[g] += hb[g];
    }
}

typedef struct {
    epd_wf_kind_t kind;
    epd_wf_rule_t rule;
} wf_case_t;

static const wf_case_t WF_CASES[] = {
    {EPD_WF_DU, EPD_WF_SKIP_SAME_KEEP_BLACK},
    {EPD_WF_DU_SHORT, EPD_WF_SKIP_SAME_KEEP_BLACK},
    {EPD_WF_GL16, EPD_WF_SKIP_SAME_GL16},
    {EPD_WF_GL16, EPD_WF_DRIVE_ALL},
    {EPD_WF_GC16, EPD_WF_DRIVE_ALL},
};

static int s_runs, s_phases_cmp;

// One run of the backend's prep and phases, old and new; every_phase: else
// only the first, a middle and the last phases are compared (full panel)
static void run_case(panel_t *p, epd_rect_t band, const wf_case_t *c, bool bottom_first, bool every_phase)
{
    const epd_wf_phases_t *w = epd_wf_pick(&EPD_WF_E0470, c->kind, EPD_WF_TEMP_DEFAULT);
    const bool bin = epd_wf_kind_binary(c->kind);
    const size_t pp_bytes = p->ps * (size_t)p->h * 2;
    memset(p->pp_old, 0xA5, pp_bytes);     // rows outside the band: stale, the same on both sides
    memset(p->pp_new, 0xA5, pp_bytes);

    // old
    if (bin) {
        epd_wf_pair_plane_bin(p->cur, p->next, p->ps, p->pp_old, band);
    } else {
        epd_wf_pair_plane(p->cur, p->next, p->ps, p->pp_old, band);
    }
    epd_rect_t a_old = band, box_old = {0, 0, 0, 0};
    if (c->rule != EPD_WF_DRIVE_ALL && band.w > 0) {
        box_old = epd_wf_changed_box(p->pp_old, p->ps, band);
        a_old = box_old.w > 0 ? epd_wf_band_align(box_old, (uint16_t)p->w, (uint16_t)p->h) : (epd_rect_t){0, 0, 0, 0};
    }

    // new: two halves as the two cores
    const int16_t top = (int16_t)(band.h / 2);
    epd_rect_t ha = band, hb = band;
    ha.h = top;
    hb.y = (int16_t)(band.y + top);
    hb.h = (int16_t)(band.h - top);
    for (int i = 0; i < 2; i++) {
        const epd_rect_t half = (i == 0) == bottom_first ? hb : ha;
        epd_wf_pair_plane_scan(p->cur, p->next, p->ps, p->pp_new, half, bin, p->span, p->rowhist);
    }
    epd_rect_t a_new = band;
    if (c->rule != EPD_WF_DRIVE_ALL && band.w > 0) {
        const epd_rect_t box = epd_wf_scan_box(p->span, band);
        CHECK(memcmp(&box, &box_old, sizeof(box)) == 0);
        a_new = box.w > 0 ? epd_wf_band_align(box, (uint16_t)p->w, (uint16_t)p->h) : (epd_rect_t){0, 0, 0, 0};
    }
    CHECK(memcmp(&a_new, &a_old, sizeof(a_new)) == 0);
    CHECK(memcmp(p->pp_new, p->pp_old, pp_bytes) == 0);
    uint32_t hist[EPD_WF_LEVELS], hist2[EPD_WF_LEVELS];
    epd_wf_scan_hist((const uint16_t (*)[EPD_WF_LEVELS])p->rowhist, band, a_new, p->pp_new, p->ps, hist, split_hist);
    epd_wf_scan_hist((const uint16_t (*)[EPD_WF_LEVELS])p->rowhist, band, a_new, p->pp_new, p->ps, hist2,
                     epd_wf_same_hist);
    CHECK(memcmp(hist, hist2, sizeof(hist)) == 0);

    epd_wf_job_t jo, jn;
    epd_wf_job_begin(&jo, w, c->rule, p->lut, p->pp_old, p->ps, a_old, epd_wf_phase_pp);
    CHECK(memcmp(jo.hist, hist, sizeof(hist)) == 0);
    // one LUT for both jobs: each job rebuilds it when its phase needs another
    static uint8_t lut2[EPD_WF_PAIR_LUT_SIZE] __attribute__((aligned(64)));
    epd_wf_job_begin_hist(&jn, w, c->rule, lut2, p->pp_new, p->ps, a_new, epd_wf_phase_pp, hist);
    const size_t ob = p->os * (size_t)p->h;
    memset(p->out_old, 0, ob);
    memset(p->out_new, 0, ob);
    for (int ph = 0; ph < w->phases; ph++) {
        const bool ro = epd_wf_job_phase(&jo, ph, p->out_old, p->os);
        const bool rn = epd_wf_job_phase(&jn, ph, p->out_new, p->os);
        CHECK(ro == rn);
        if (every_phase || ph == 0 || ph == w->phases / 2 || ph == w->phases - 1) {
            CHECK(memcmp(p->out_old, p->out_new, ob) == 0);
            s_phases_cmp++;
        }
    }
    CHECK(memcmp(p->out_old, p->out_new, ob) == 0);
    CHECK(jo.idle_drive == jn.idle_drive);
    CHECK(jo.black_hold == jn.black_hold);
    s_runs++;
}

static void run_all(panel_t *p, epd_rect_t band, bool every_phase)
{
    for (size_t i = 0; i < sizeof(WF_CASES) / sizeof(WF_CASES[0]); i++) {
        run_case(p, band, &WF_CASES[i], false, every_phase);
        run_case(p, band, &WF_CASES[i], true, every_phase);
    }
}

static void test_prep_small(void)
{
    panel_t p;
    panel_init(&p, 256, 96);
    const epd_rect_t all = {0, 0, 256, 96};
    // full frame: every pixel may change
    frame(&p, all, 60);
    run_all(&p, all, true);
    // a page with margins: box inside the band, the strips path of scan_hist
    frame(&p, (epd_rect_t){24, 8, 200, 80}, 30);
    run_all(&p, all, true);
    // a key: small change in a full-width band (scan_hist counts the box itself)
    frame(&p, (epd_rect_t){101, 40, 7, 9}, 100);
    run_all(&p, all, true);
    run_all(&p, (epd_rect_t){96, 32, 16, 24}, true);
    // partial band in the middle, changes in part of it
    frame(&p, (epd_rect_t){60, 20, 90, 30}, 50);
    run_all(&p, (epd_rect_t){48, 16, 128, 48}, true);
    // one row, and one changed pixel
    frame(&p, (epd_rect_t){0, 50, 256, 1}, 80);
    run_all(&p, (epd_rect_t){0, 50, 256, 1}, true);
    run_all(&p, all, true);
    frame(&p, (epd_rect_t){133, 77, 1, 1}, 100);
    if (memcmp(p.cur, p.next, p.ps * 96) == 0) {
        set_px(&p, p.next, 133, 77, (p.cur[77 * p.ps + 66] & 15) ^ 8);
    }
    run_all(&p, all, true);
    // empty: nothing changes
    frame(&p, all, 0);
    run_all(&p, all, true);
    run_all(&p, (epd_rect_t){0, 0, 0, 0}, true);
    // panel edges: first and last columns and rows
    frame(&p, (epd_rect_t){0, 0, 1, 96}, 100);
    run_all(&p, all, true);
    frame(&p, (epd_rect_t){255, 0, 1, 96}, 100);
    run_all(&p, all, true);
    run_all(&p, (epd_rect_t){252, 0, 4, 96}, true);
    frame(&p, (epd_rect_t){0, 95, 256, 1}, 100);
    run_all(&p, all, true);
    frame(&p, (epd_rect_t){0, 0, 256, 1}, 100);
    run_all(&p, (epd_rect_t){0, 0, 256, 2}, true);
    // corner: bottom right
    frame(&p, (epd_rect_t){250, 90, 6, 6}, 100);
    run_all(&p, (epd_rect_t){192, 64, 64, 32}, true);
    // random partial frames and bands
    for (int k = 0; k < 20; k++) {
        const int x = (int)(rnd() % 256), y = (int)(rnd() % 96);
        const int w = 1 + (int)(rnd() % (256 - x)), h = 1 + (int)(rnd() % (96 - y));
        frame(&p, (epd_rect_t){(int16_t)x, (int16_t)y, (int16_t)w, (int16_t)h}, 1 + (int)(rnd() % 100));
        const epd_rect_t b = epd_wf_band_align((epd_rect_t){(int16_t)(x - (int)(rnd() % 9)),
                                                            (int16_t)(y - (int)(rnd() % 5)), (int16_t)(w + 16),
                                                            (int16_t)(h + 8)},
                                               256, 96);
        run_all(&p, b, true);
    }
    panel_free(&p);
}

static void test_prep_panel(void)
{
    // The Plus panel itself, 1216 x 684: a page turn, a page with margins, a key
    panel_t p;
    panel_init(&p, 1216, 684);
    const epd_rect_t all = {0, 0, 1216, 684};
    frame(&p, all, 50);
    run_all(&p, all, false);
    frame(&p, (epd_rect_t){40, 30, 1100, 620}, 20);
    run_all(&p, all, false);
    frame(&p, (epd_rect_t){600, 300, 60, 40}, 100);
    run_all(&p, all, false);
    run_all(&p, (epd_rect_t){592, 296, 80, 48}, false);
    panel_free(&p);
}

// scan_hist on bands it cannot use: a outside the scanned band, odd columns
static void test_scan_hist_fallback(void)
{
    panel_t p;
    panel_init(&p, 64, 8);
    frame(&p, (epd_rect_t){0, 0, 64, 8}, 40);
    const epd_rect_t band = {8, 2, 48, 4};
    epd_wf_pair_plane(p.cur, p.next, p.ps, p.pp_old, (epd_rect_t){0, 0, 64, 8});
    epd_wf_pair_plane_scan(p.cur, p.next, p.ps, p.pp_new, band, false, p.span, p.rowhist);
    epd_wf_pair_plane(p.cur, p.next, p.ps, p.pp_new, (epd_rect_t){0, 0, 64, 8});
    const epd_rect_t as[] = {{0, 0, 64, 8}, {8, 1, 48, 4}, {4, 2, 48, 4}, {8, 2, 48, 4}, {12, 3, 8, 2}, {8, 2, 4, 4},
                             {0, 0, 0, 0}};
    for (size_t i = 0; i < sizeof(as) / sizeof(as[0]); i++) {
        uint32_t want[EPD_WF_LEVELS], got[EPD_WF_LEVELS];
        epd_wf_same_hist(p.pp_old, p.ps, as[i], want);
        epd_wf_scan_hist((const uint16_t (*)[EPD_WF_LEVELS])p.rowhist, band, as[i], p.pp_new, p.ps, got,
                         epd_wf_same_hist);
        CHECK(memcmp(want, got, sizeof(want)) == 0);
    }
    panel_free(&p);
}

// ---- quantizer split ----

static void quant_case(const epd_quant_t *q, const uint8_t *l8, size_t stride, epd_rect_t r, uint8_t *blk)
{
    const size_t pst = (size_t)q->pan_w, bytes = pst * q->pan_h;
    uint8_t *w0 = malloc(bytes), *w1 = malloc(bytes), *s0 = malloc(bytes), *s1 = malloc(bytes);
    memset(w0, 0x5A, bytes);
    memset(w1, 0x5A, bytes);
    memset(s0, 0x5A, bytes);
    memset(s1, 0x5A, bytes);
    epd_quant_rect(q, l8, stride, r, w0, w1, pst);
    epd_rect_t part[2];
    epd_quant_split(q, r, part);
    // disjoint panel rows (plane bytes), and together the clipped rect
    const epd_rect_t pa = epd_quant_map_rect(q, part[0]), pb = epd_quant_map_rect(q, part[1]);
    const epd_rect_t pw = epd_quant_map_rect(q, r);
    if (pb.w > 0) {
        CHECK(pa.y + pa.h <= pb.y || pb.y + pb.h <= pa.y);
        CHECK(pa.x == pb.x && pa.w == pb.w);
        CHECK(pa.h + pb.h == pw.h);
    } else {
        CHECK(memcmp(&pa, &pw, sizeof(pa)) == 0);
    }
    // the worker part with its own buffer first, then the caller's
    epd_quant_rect_buf(q, l8, stride, part[1], s0, s1, pst, blk);
    epd_quant_rect(q, l8, stride, part[0], s0, s1, pst);
    CHECK(memcmp(w0, s0, bytes) == 0);
    CHECK(memcmp(w1, s1, bytes) == 0);
    free(w0);
    free(w1);
    free(s0);
    free(s1);
}

static void test_quant_split(void)
{
    static uint8_t blk[EPD_QUANT_BLOCK_BYTES] __attribute__((aligned(4)));
    const struct {
        uint16_t lw, lh;
    } sizes[] = {{684, 1216}, {40, 24}, {37, 29}};
    const epd_qmode_t modes[] = {EPD_Q_BW, EPD_Q_BW_DITHER, EPD_Q_GRAY2, EPD_Q_GRAY4};
    int n = 0;
    for (size_t s = 0; s < sizeof(sizes) / sizeof(sizes[0]); s++) {
        const uint16_t lw = sizes[s].lw, lh = sizes[s].lh;
        const size_t stride = ((size_t)lw + 3) & ~(size_t)3;
        uint8_t *l8 = aligned_alloc(4, stride * lh + 4);
        for (size_t i = 0; i < stride * lh + 4; i++) {
            l8[i] = (uint8_t)rnd();
        }
        for (int rot = EPD_ROT_0; rot <= EPD_ROT_270; rot++) {
            if (s == 0 && rot != EPD_ROT_90) {
                continue;   // the Plus: 90 only
            }
            const bool turn = rot == EPD_ROT_90 || rot == EPD_ROT_270;
            epd_quant_t q;
            epd_quant_init(&q, lw, lh, turn ? lh : lw, turn ? lw : lh, (epd_rot_t)rot);
            for (size_t m = 0; m < sizeof(modes) / sizeof(modes[0]); m++) {
                if (s == 0 && modes[m] != EPD_Q_GRAY4) {
                    continue;
                }
                for (int inv = 0; inv < 2; inv++) {
                    epd_quant_set_mode(&q, modes[m], inv);
                    const epd_rect_t rs[] = {
                        {0, 0, (int16_t)lw, (int16_t)lh},                 // full
                        {3, 5, (int16_t)(lw / 2), (int16_t)(lh / 3)},     // partial, odd edges
                        {0, (int16_t)(lh / 2), (int16_t)lw, 1},           // one row
                        {(int16_t)(lw / 2), 0, 1, (int16_t)lh},           // one column
                        {(int16_t)(lw - 5), (int16_t)(lh - 3), 5, 3},     // corner
                        {-7, -2, 20, 9},                                  // clipped
                        {(int16_t)(lw - 3), 2, 40, 6},                    // clipped right
                        {5, 5, 0, 4},                                     // empty
                        {4, 4, 4, 4},
                    };
                    for (size_t i = 0; i < sizeof(rs) / sizeof(rs[0]); i++) {
                        quant_case(&q, l8, stride, rs[i], blk);
                        n++;
                    }
                    if (s != 0) {
                        // and through an unaligned buffer (no word path)
                        quant_case(&q, l8 + 1, stride, (epd_rect_t){1, 1, (int16_t)(lw - 2), (int16_t)(lh - 2)},
                                   blk);
                        n++;
                    }
                }
            }
        }
        free(l8);
    }
    printf("quant split: %d rects\n", n);
}

int main(void)
{
    test_prep_small();
    test_prep_panel();
    test_scan_hist_fallback();
    printf("prep: %d runs, %d phase buffers compared\n", s_runs, s_phases_cmp);
    test_quant_split();
    TEST_DONE("test_prep");
}
