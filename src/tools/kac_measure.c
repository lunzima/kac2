/* kac_measure.c -- offline closed-loop measurement of KAC1 V2 predictor
 * candidates.
 *
 *   kac_measure sim --wav T.wav --tier 4 --var full [--beam N] [--csv F] [--blocks]
 *   kac_measure cmp A.wav B.wav [--blocks]
 *   kac_measure bench
 *
 * Closed loop means one sample loop does both ends: every residual is
 * quantized with a dequantization row of the tier, added to the prediction and
 * fed back as history, exactly as kac_step()/kac_decode.c do it. The coder runs
 * the shipping encoder's two stages: the best of the 16 scalefactor rows by
 * greedy coding, then a bounded path search of the residual within that row
 * (refine_slice's shape), including a runner-up row when it is close. A slice
 * costs 8 bytes at every tier and a block one tier byte, so a variant that
 * keeps the tier cannot change the byte count; this file counts bytes instead
 * of assuming them.
 *
 * The fixed 4-tap, unnormalized, no-transient, no-cross, left/right case
 * reproduces v1's sample loop; cmp against the shipping codec is the check.
 *
 * Cross-channel prediction follows the plan's wording: the right channel keeps
 * its own predictor and the cross predictor adds a term that predicts the
 * right's residual from the left channel's reconstructed residual history. The
 * left residual history is what the decoder has after coding the left sample
 * of the same frame, so no lookahead is needed.
 *
 * Missing on purpose: the mid/side form. The plan's mechanisms act in the
 * left/right domain (cross-channel prediction has no meaning in mid/side), so
 * every simulated number here is a left/right number. Mid/side is measured
 * only through the shipping codec, as a reference.
 *
 * This file only measures. It encodes no stream and is not part of the codec
 * build.
 */
#include "wav_io.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include "kac_internal.h"

#if defined(_WIN32)
#include <windows.h>
#else
#include <time.h>
#endif

#define MC_TAPS 8
#define MC_SLICE_MAX 64
#define MC_WIDTH_MAX 12
#define MC_NODES (MC_SLICE_MAX * MC_WIDTH_MAX * 2u + 1u)
/* A block whose largest sample step is this many times its own RMS is a
 * transient. Tuned on the two parameter tracks only. */
#define MC_TRANS_SCORE 6.0

/* Tap 0 is the oldest history sample, tap 7 the newest, matching the plan's
 * mapping: order 2 uses taps 6-7, order 4 uses taps 4-7. */
typedef struct {
    int16_t w[MC_TAPS];
    int16_t h[MC_TAPS];
} mc_pred;

/* Cross-channel state: the history is the left channel's reconstructed
 * residual, h[3] being the frame being coded. */
typedef struct {
    int16_t w[4];
    int16_t h[4];
} mc_cross;

/* The right channel's state when cross prediction is on: its own predictor
 * plus the cross term. */
typedef struct {
    mc_pred  p;
    mc_cross c;
} mc_xst;

typedef struct {
    mc_pred  st;
    int64_t  sse;
    uint16_t parent;
    int16_t  lvl;
    int16_t  rec;
} mc_node;

typedef struct {
    mc_xst   st;
    int64_t  sse;
    uint16_t parent;
    int16_t  lvl;
    int16_t  rec;
} mc_xnode;

typedef struct {
    int        tier;
    int        fixed;     /* 0 = select an order per block from 2/4/6/8 */
    int        norm;      /* step normalized by the history scale */
    int        transient; /* chunk-level transient mode */
    int        cross;     /* cross-channel prediction of the right residual */
    int        beam;      /* path width inside the chosen row; 0 = greedy */
    int        ord_open;  /* order chosen from open-loop residual energy */
    double     trans_at;  /* block transient score threshold */
    int        blocks;    /* emit per-block CSV rows */
    const char *track;
    const char *tag;
    const char *csv;
} mc_cfg;

typedef struct {
    unsigned nblk, ntrans;
    unsigned ord_hist[MC_TAPS + 1];
    double   sse, samples;
    int32_t  peak;
    uint64_t bytes;
    double  *psnr;
    uint8_t *trans;
} mc_tot;

static double mc_now_ms(void)
{
#if defined(_WIN32)
    static double  hz;
    LARGE_INTEGER f, t;

    if (hz == 0.0) {
        QueryPerformanceFrequency(&f);
        hz = (double)f.QuadPart;
    }
    QueryPerformanceCounter(&t);
    return (double)t.QuadPart * 1000.0 / hz;
#else
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1000.0 + (double)ts.tv_nsec / 1.0e6;
#endif
}

static void mc_pred_init(mc_pred *p)
{
    int i;

    for (i = 0; i < MC_TAPS; i++) {
        p->w[i] = 0;
        p->h[i] = 0;
    }
    p->w[MC_TAPS - 2] = -8192;
    p->w[MC_TAPS - 1] = 16383;
}

/* Transient mode restarts from the short predictor's weights and keeps the
 * history, which is real reconstructed output. */
static void mc_pred_reset(mc_pred *p)
{
    int i;

    for (i = 0; i < MC_TAPS; i++)
        p->w[i] = 0;
    p->w[MC_TAPS - 2] = -8192;
    p->w[MC_TAPS - 1] = 16383;
}

/* The cross term starts inert: with zero weights it adds nothing until the
 * closed loop finds a left-to-right relation to exploit. */
static void mc_cross_init(mc_cross *c)
{
    int i;

    for (i = 0; i < 4; i++) {
        c->w[i] = 0;
        c->h[i] = 0;
    }
}

static int32_t mc_predict(const mc_pred *p, unsigned order)
{
    int64_t  acc = 0;
    unsigned k;

    for (k = MC_TAPS - order; k < MC_TAPS; k++)
        acc += (int64_t)p->w[k] * (int64_t)p->h[k];
    return (int32_t)(acc >> 13);
}

/* v1's step, with two optional changes: normalization by the history scale,
 * and a per-order scale that keeps the total step a block spends equal as the
 * tap count changes, so order alone cannot read as a gain change. */
static int g_step_scale = 1;

static void mc_update(mc_pred *p, unsigned order, int32_t residual, int32_t s, int norm)
{
    int32_t  d = residual >> 4;
    unsigned k, first = MC_TAPS - order;

    d += ((unsigned)residual - 1u < 15u); /* v1's one-sided dead-zone fix */
    if (norm) {
        int32_t e = (int32_t)(((int32_t)(p->h[7] < 0 ? -p->h[7] : p->h[7]) +
                               (int32_t)(p->h[6] < 0 ? -p->h[6] : p->h[6]) +
                               (int32_t)(p->h[5] < 0 ? -p->h[5] : p->h[5]) +
                               (int32_t)(p->h[4] < 0 ? -p->h[4] : p->h[4]) + 4) >>
                              2);
        int64_t dn;

        if (e < 1)
            e = 1;
        /* residual/16 at a history scale of 2048: quieter histories step more,
         * louder ones less. The cap keeps a loud residual on a near silent
         * history from saturating the weights in one sample. */
        dn = ((int64_t)residual * 128) / e;
        if (dn > 4096)
            dn = 4096;
        if (dn < -4096)
            dn = -4096;
        d = (int32_t)dn;
    } else if (order != 4u && g_step_scale) {
        d = (int32_t)(((int64_t)d * 4) / (int64_t)order);
    }
    for (k = first; k < MC_TAPS; k++) {
        int32_t st = (p->h[k] < 0) ? -d : d;

        p->w[k] = (int16_t)kac_sat_w((int32_t)p->w[k] + st);
    }
    for (k = 0; k + 1 < MC_TAPS; k++)
        p->h[k] = p->h[k + 1];
    p->h[MC_TAPS - 1] = (int16_t)s;
}

static int32_t mc_cross_predict(const mc_cross *c)
{
    int64_t acc = (int64_t)c->w[0] * c->h[0] + (int64_t)c->w[1] * c->h[1] +
                  (int64_t)c->w[2] * c->h[2] + (int64_t)c->w[3] * c->h[3];

    return (int32_t)(acc >> 13);
}

static void mc_cross_step(mc_cross *c, int32_t lvl, int32_t lres)
{
    int32_t d = lvl >> 4;
    int     k;

    d += ((unsigned)lvl - 1u < 15u);
    for (k = 0; k < 4; k++) {
        int32_t st = (c->h[k] < 0) ? -d : d;

        c->w[k] = (int16_t)kac_sat_w((int32_t)c->w[k] + st);
    }
    c->h[0] = c->h[1];
    c->h[1] = c->h[2];
    c->h[2] = c->h[3];
    c->h[3] = (int16_t)lres;
}

/* Nearest magnitude index of a dequantization row; ties go to the lower index,
 * the rule nearest_level() states. */
static unsigned mc_nearest_mag(const int16_t *dq, unsigned np, int32_t a)
{
    unsigned lo = 0, hi = np - 1u;

    if (np == 1u || a <= dq[0])
        return 0;
    if (a >= dq[2u * (np - 1u)])
        return np - 1u;
    while (hi - lo > 1u) {
        unsigned mid = (lo + hi) >> 1;

        if (dq[2u * mid] <= a)
            lo = mid;
        else
            hi = mid;
    }
    return (a - dq[2u * lo] <= dq[2u * hi] - a) ? lo : hi;
}

/* The two levels nearest the residual, which is what refine_slice extends each
 * path into. */
static void mc_two_levels(const int16_t *dq, unsigned np, int32_t ev, int32_t *l1, int32_t *l2,
                          int *two)
{
    unsigned nq = np * 2u, j = mc_nearest_mag(dq, np, ev < 0 ? -ev : ev);
    unsigned code[4], nc = 0, k;
    int32_t  d1 = INT32_MAX, d2 = INT32_MAX;

    code[nc++] = 2u * j;
    code[nc++] = 2u * j + 1u;
    if (j > 0u)
        code[nc++] = 2u * j - 1u;
    if (2u * j + 2u < nq)
        code[nc++] = 2u * j + 2u;
    *l1 = dq[code[0]];
    *l2 = *l1;
    for (k = 0; k < nc; k++) {
        int32_t v = dq[code[k]];
        int32_t e = ev - v;

        if (e < 0)
            e = -e;
        if (e < d1) {
            d2  = d1;
            *l2 = *l1;
            d1  = e;
            *l1 = v;
        } else if (e < d2) {
            d2  = e;
            *l2 = v;
        }
    }
    /* an exact nearest level has nothing for the second to improve on */
    *two = (d1 > 0 && d2 < INT32_MAX);
}

/* Greedy walk of one slice through one row, self prediction. Writes the
 * reconstruction and, when asked for, the dequantized residual. */
static int64_t mc_slice_greedy(mc_pred *t, unsigned order, int norm, const int16_t *x, unsigned len,
                               const int16_t *dq, unsigned np, int64_t cap, int16_t *rec,
                               int16_t *res)
{
    int64_t  sse = 0;
    unsigned i;

    for (i = 0; i < len; i++) {
        int32_t  pred = mc_predict(t, order);
        int32_t  ev   = (int32_t)x[i] - pred;
        unsigned j    = mc_nearest_mag(dq, np, ev < 0 ? -ev : ev);
        int32_t  lvl  = dq[2u * j + (ev < 0 ? 1u : 0u)];
        int32_t  s    = kac_clamp16(pred + lvl);
        int32_t  de   = (int32_t)x[i] - s;

        sse += (int64_t)de * de;
        mc_update(t, order, lvl, s, norm);
        if (rec)
            rec[i] = (int16_t)s;
        if (res)
            res[i] = (int16_t)lvl;
        if (sse > cap)
            return sse;
    }
    return sse;
}

/* The bounded path search of one slice within one row, refine_slice's shape:
 * each surviving path extends into the two nearest levels and the best
 * `width` survive. Returns -1 when nothing survived. */
static int64_t mc_slice_beam(mc_pred *start, unsigned order, int norm, const int16_t *x,
                             unsigned len, const int16_t *dq, unsigned np, int64_t cap,
                             unsigned width, int16_t *rec, int16_t *res, mc_pred *end_out)
{
    static mc_node node[MC_NODES];
    unsigned         alive[MC_WIDTH_MAX], nalive = 1u, nnode = 1u, i, p;

    node[0].st     = *start;
    node[0].sse    = 0;
    node[0].parent = 0u;
    node[0].lvl    = 0;
    node[0].rec    = 0;
    alive[0]       = 0u;
    for (i = 0; i < len; i++) {
        unsigned cand[MC_WIDTH_MAX], nc = 0u;

        for (p = 0; p < nalive; p++) {
            mc_node *pn = &node[alive[p]];
            int32_t  pred, ev, l1, l2;
            int      two, w2;

            /* alive is ascending and future error is nonnegative: a path whose
             * own error reaches the cap or the worst kept one cannot enter */
            if (pn->sse >= cap || (nc == width && pn->sse >= node[cand[nc - 1u]].sse))
                break;
            pred = mc_predict(&pn->st, order);
            ev   = (int32_t)x[i] - pred;
            mc_two_levels(dq, np, ev, &l1, &l2, &two);
            for (w2 = 0; w2 <= two; w2++) {
                int32_t   lvl  = w2 ? l2 : l1;
                int32_t   s    = kac_clamp16(pred + lvl);
                int32_t   de   = (int32_t)x[i] - s;
                int64_t   nsse = pn->sse + (int64_t)de * de;
                unsigned  c;

                if (nsse >= cap || (nc == width && nsse >= node[cand[nc - 1u]].sse))
                    continue;
                if (nnode >= MC_NODES)
                    return -1;
                node[nnode].st     = pn->st;
                mc_update(&node[nnode].st, order, lvl, s, norm);
                node[nnode].sse    = nsse;
                node[nnode].parent = (uint16_t)alive[p];
                node[nnode].lvl    = (int16_t)lvl;
                node[nnode].rec    = (int16_t)s;
                c = (nc < width) ? nc : width - 1u;
                while (c > 0u && node[cand[c - 1u]].sse > nsse) {
                    cand[c] = cand[c - 1u];
                    c--;
                }
                cand[c] = nnode;
                if (nc < width)
                    nc++;
                nnode++;
            }
        }
        if (nc == 0u)
            return -1;
        nalive = nc;
        for (p = 0; p < nc; p++)
            alive[p] = cand[p];
    }
    {
        unsigned nd = alive[0];

        *end_out = node[nd].st;
        for (i = len; i > 0u; i--) {
            if (rec)
                rec[i - 1u] = node[nd].rec;
            if (res)
                res[i - 1u] = node[nd].lvl;
            nd = node[nd].parent;
        }
        return node[alive[0]].sse;
    }
}

/* Greedy walk with the cross term: the right channel keeps its own predictor
 * and the cross term predicts the leftover from the left residual history. */
static int64_t mc_slice_greedy_x(mc_xst *t, unsigned order, int norm, const int16_t *x,
                                 const int16_t *lres, unsigned len, const int16_t *dq, unsigned np,
                                 int64_t cap, int16_t *rec)
{
    int64_t  sse = 0;
    unsigned i;

    for (i = 0; i < len; i++) {
        int32_t  pred = mc_predict(&t->p, order) + mc_cross_predict(&t->c);
        int32_t  ev   = (int32_t)x[i] - pred;
        unsigned j    = mc_nearest_mag(dq, np, ev < 0 ? -ev : ev);
        int32_t  lvl  = dq[2u * j + (ev < 0 ? 1u : 0u)];
        int32_t  s    = kac_clamp16(pred + lvl);
        int32_t  de   = (int32_t)x[i] - s;

        sse += (int64_t)de * de;
        mc_update(&t->p, order, lvl, s, norm);
        mc_cross_step(&t->c, lvl, lres[i]);
        if (rec)
            rec[i] = (int16_t)s;
        if (sse > cap)
            return sse;
    }
    return sse;
}

static int64_t mc_slice_beam_x(mc_xst *start, unsigned order, int norm, const int16_t *x,
                               const int16_t *lres, unsigned len, const int16_t *dq, unsigned np,
                               int64_t cap, unsigned width, int16_t *rec, mc_xst *end_out)
{
    static mc_xnode node[MC_NODES];
    unsigned        alive[MC_WIDTH_MAX], nalive = 1u, nnode = 1u, i, p;

    node[0].st     = *start;
    node[0].sse    = 0;
    node[0].parent = 0u;
    node[0].lvl    = 0;
    node[0].rec    = 0;
    alive[0]       = 0u;
    for (i = 0; i < len; i++) {
        unsigned cand[MC_WIDTH_MAX], nc = 0u;

        for (p = 0; p < nalive; p++) {
            mc_xnode *pn = &node[alive[p]];
            int32_t   pred, ev, l1, l2;
            int       two, w2;

            if (pn->sse >= cap || (nc == width && pn->sse >= node[cand[nc - 1u]].sse))
                break;
            pred = mc_predict(&pn->st.p, order) + mc_cross_predict(&pn->st.c);
            ev   = (int32_t)x[i] - pred;
            mc_two_levels(dq, np, ev, &l1, &l2, &two);
            for (w2 = 0; w2 <= two; w2++) {
                int32_t   lvl  = w2 ? l2 : l1;
                int32_t   s    = kac_clamp16(pred + lvl);
                int32_t   de   = (int32_t)x[i] - s;
                int64_t   nsse = pn->sse + (int64_t)de * de;
                unsigned  c;

                if (nsse >= cap || (nc == width && nsse >= node[cand[nc - 1u]].sse))
                    continue;
                if (nnode >= MC_NODES)
                    return -1;
                node[nnode].st = pn->st;
                mc_update(&node[nnode].st.p, order, lvl, s, norm);
                mc_cross_step(&node[nnode].st.c, lvl, lres[i]);
                node[nnode].sse    = nsse;
                node[nnode].parent = (uint16_t)alive[p];
                node[nnode].lvl    = (int16_t)lvl;
                node[nnode].rec    = (int16_t)s;
                c = (nc < width) ? nc : width - 1u;
                while (c > 0u && node[cand[c - 1u]].sse > nsse) {
                    cand[c] = cand[c - 1u];
                    c--;
                }
                cand[c] = nnode;
                if (nc < width)
                    nc++;
                nnode++;
            }
        }
        if (nc == 0u)
            return -1;
        nalive = nc;
        for (p = 0; p < nc; p++)
            alive[p] = cand[p];
    }
    {
        unsigned nd = alive[0];

        *end_out = node[nd].st;
        for (i = len; i > 0u; i--) {
            if (rec)
                rec[i - 1u] = node[nd].rec;
            nd = node[nd].parent;
        }
        return node[alive[0]].sse;
    }
}

/* A slice: the best of the 16 scalefactor rows by greedy coding, then the path
 * search inside that row, with the runner-up row tried too when it is close.
 * The row costs four bits the format already spends, so this is the quantizer
 * oracle at the tier as it stands. */
static int64_t mc_code_slice(mc_pred *p, const mc_cfg *c, unsigned order, const int16_t *x,
                             unsigned len, const int16_t *dqt, unsigned wq, int16_t *rec,
                             int16_t *res)
{
    unsigned nq = 1u << wq, np = nq >> 1u, row, best_row = 0, second_row = 0;
    int64_t  best = INT64_MAX, second = INT64_MAX, bs1, bs2 = -1;
    mc_pred  start = *p;
    mc_pred  end2;
    int16_t  rec2[MC_SLICE_MAX];
    int16_t  res2[MC_SLICE_MAX];

    for (row = 0; row < 16u; row++) {
        mc_pred t   = start;
        int64_t sse = mc_slice_greedy(&t, order, c->norm, x, len, dqt + (size_t)row * nq, np, best,
                                      NULL, NULL);

        if (sse < best) {
            second     = best;
            second_row = best_row;
            best       = sse;
            best_row   = row;
        } else if (sse < second) {
            second     = sse;
            second_row = row;
        }
    }
    if (c->beam > 0) {
        bs1 = mc_slice_beam(&start, order, c->norm, x, len, dqt + (size_t)best_row * nq, np, best,
                            (unsigned)c->beam, rec, res, p);
        if (second < INT64_MAX && second <= best * 2) {
            int64_t cap = (bs1 >= 0) ? bs1 : best;

            bs2 = mc_slice_beam(&start, order, c->norm, x, len, dqt + (size_t)second_row * nq, np,
                                cap, (unsigned)c->beam, rec2, res2, &end2);
            if (bs2 >= 0 && bs2 < cap) {
                *p = end2;
                memcpy(rec, rec2, sizeof(int16_t) * len);
                if (res)
                    memcpy(res, res2, sizeof(int16_t) * len);
                return bs2;
            }
        }
        if (bs1 >= 0)
            return bs1;
    }
    *p   = start;
    best = mc_slice_greedy(p, order, c->norm, x, len, dqt + (size_t)best_row * nq, np, INT64_MAX,
                           rec, res);
    return best;
}

static int64_t mc_code_slice_x(mc_xst *st, const mc_cfg *c, unsigned order, const int16_t *x,
                               const int16_t *lres, unsigned len, const int16_t *dqt, unsigned wq,
                               int16_t *rec)
{
    unsigned nq = 1u << wq, np = nq >> 1u, row, best_row = 0, second_row = 0;
    int64_t  best = INT64_MAX, second = INT64_MAX, bs1, bs2 = -1;
    mc_xst   start = *st;
    mc_xst   end2;
    int16_t  rec2[MC_SLICE_MAX];

    for (row = 0; row < 16u; row++) {
        mc_xst  t   = start;
        int64_t sse = mc_slice_greedy_x(&t, order, c->norm, x, lres, len, dqt + (size_t)row * nq,
                                        np, best, NULL);

        if (sse < best) {
            second     = best;
            second_row = best_row;
            best       = sse;
            best_row   = row;
        } else if (sse < second) {
            second     = sse;
            second_row = row;
        }
    }
    if (c->beam > 0) {
        bs1 = mc_slice_beam_x(&start, order, c->norm, x, lres, len, dqt + (size_t)best_row * nq, np,
                              best, (unsigned)c->beam, rec, st);
        if (second < INT64_MAX && second <= best * 2) {
            int64_t cap = (bs1 >= 0) ? bs1 : best;

            bs2 = mc_slice_beam_x(&start, order, c->norm, x, lres, len, dqt + (size_t)second_row * nq,
                                  np, cap, (unsigned)c->beam, rec2, &end2);
            if (bs2 >= 0 && bs2 < cap) {
                *st = end2;
                memcpy(rec, rec2, sizeof(int16_t) * len);
                return bs2;
            }
        }
        if (bs1 >= 0)
            return bs1;
    }
    *st  = start;
    best = mc_slice_greedy_x(st, order, c->norm, x, lres, len, dqt + (size_t)best_row * nq, np,
                             INT64_MAX, rec);
    return best;
}

/* Prediction only, no quantizer feedback: the CSV's residual-energy reading.
 * Never used as a quality substitute. */
static int64_t mc_open_residual(const mc_pred *p, unsigned order, const int16_t *x, unsigned len)
{
    mc_pred  t = *p;
    int64_t  e = 0;
    unsigned i;

    for (i = 0; i < len; i++) {
        int32_t pred = mc_predict(&t, order);
        int32_t ev   = (int32_t)x[i] - pred;

        e += (int64_t)ev * ev;
        t.h[0] = t.h[1];
        t.h[1] = t.h[2];
        t.h[2] = t.h[3];
        t.h[3] = t.h[4];
        t.h[4] = t.h[5];
        t.h[5] = t.h[6];
        t.h[6] = t.h[7];
        t.h[7] = (int16_t)x[i];
    }
    return e;
}

/* The largest sample step in a block against the block's own RMS. Steady
 * musical blocks sit near 1 to 4; a hard attack is far above. */
static double mc_transient_score(const int16_t *a, const int16_t *b, unsigned len)
{
    int64_t  e = 0;
    int32_t  pk = 0;
    unsigned i;

    for (i = 0; i < len; i++) {
        int32_t d0 = (i > 0) ? (int32_t)a[i] - (int32_t)a[i - 1] : (int32_t)a[i];
        int32_t d1 = (i > 0) ? (int32_t)b[i] - (int32_t)b[i - 1] : (int32_t)b[i];

        if (d0 < 0)
            d0 = -d0;
        if (d1 < 0)
            d1 = -d1;
        if (d0 > pk)
            pk = d0;
        if (d1 > pk)
            pk = d1;
        e += (int64_t)a[i] * a[i] + (int64_t)b[i] * b[i];
    }
    return (double)pk / (sqrt((double)e / (double)(len ? len : 1u)) + 1.0);
}

static double mc_lr_corr(const int16_t *a, const int16_t *b, unsigned len)
{
    double   sa = 0, sb = 0, saa = 0, sbb = 0, sab = 0;
    unsigned i;

    for (i = 0; i < len; i++) {
        double x = a[i], y = b[i];

        sa += x;
        sb += y;
        saa += x * x;
        sbb += y * y;
        sab += x * y;
    }
    {
        double n = (double)(len ? len : 1u);
        double va = saa - sa * sa / n, vb = sbb - sb * sb / n;
        double cv = sab - sa * sb / n;

        if (va <= 0.0 || vb <= 0.0)
            return 0.0;
        return cv / sqrt(va * vb);
    }
}

static int mc_double_cmp(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;

    return (x < y) ? -1 : (x > y) ? 1 : 0;
}

static double mc_median(double *v, unsigned n)
{
    if (n == 0u)
        return 0.0;
    qsort(v, n, sizeof v[0], mc_double_cmp);
    return (n & 1u) ? v[n / 2u] : 0.5 * (v[n / 2u - 1u] + v[n / 2u]);
}

static double mc_psnr(double peak, double samples, double sse)
{
    if (sse <= 0.0 || peak <= 0.0 || samples <= 0.0)
        return 99.0;
    return 10.0 * log10(peak * peak * samples / sse);
}

static int64_t mc_code_channel(mc_pred *p, const mc_cfg *c, unsigned order, const int16_t *x,
                               unsigned len, unsigned n, const int16_t *dqt, unsigned w,
                               int16_t *rec, int16_t *res)
{
    int64_t  sse = 0;
    unsigned off = 0;

    while (off < len) {
        unsigned sl = (len - off < n) ? len - off : n;

        sse += mc_code_slice(p, c, order, x + off, sl, dqt, w, rec ? rec + off : NULL,
                             res ? res + off : NULL);
        off += sl;
    }
    return sse;
}

static int64_t mc_code_channel_x(mc_xst *st, const mc_cfg *c, unsigned order, const int16_t *x,
                                 const int16_t *lres, unsigned len, unsigned n,
                                 const int16_t *dqt, unsigned w, int16_t *rec)
{
    int64_t  sse = 0;
    unsigned off = 0;

    while (off < len) {
        unsigned sl = (len - off < n) ? len - off : n;

        sse += mc_code_slice_x(st, c, order, x + off, lres + off, sl, dqt, w,
                               rec ? rec + off : NULL);
        off += sl;
    }
    return sse;
}

/* One whole block through the configured mechanisms; states and buffers
 * belong to the caller. */
static int64_t mc_run_block(const mc_cfg *c, unsigned order, unsigned n, unsigned w,
                            const int16_t *dqt, const int16_t *xl, const int16_t *xr, unsigned len,
                            mc_pred *pl, mc_pred *pr, mc_xst *xr_st, int16_t *rl, int16_t *rr,
                            int16_t *lres, int trans)
{
    int64_t sse;

    if (trans) {
        mc_pred_reset(pl);
        mc_pred_reset(pr);
        mc_cross_init(&xr_st->c);
    }
    sse = mc_code_channel(pl, c, order, xl, len, n, dqt, w, rl, c->cross ? lres : NULL);
    if (c->cross) {
        xr_st->p = *pr;
        sse += mc_code_channel_x(xr_st, c, order, xr, lres, len, n, dqt, w, rr);
        *pr = xr_st->p;
    } else {
        sse += mc_code_channel(pr, c, order, xr, len, n, dqt, w, rr, NULL);
    }
    return sse;
}

static int mc_measure(const mc_cfg *c, const kac_wav *w, mc_tot *t, FILE *csv)
{
    unsigned       n   = kac_tiers[c->tier - 1].n;
    unsigned       wq  = kac_tiers[c->tier - 1].w;
    const int16_t *dqt = kac_pick_dqt((unsigned)c->tier);
    unsigned       blk = kac_block_for_rate(w->rate);
    unsigned       nb  = (w->frames + blk - 1u) / blk;
    mc_pred        pl, pr;
    mc_xst         xs;
    int16_t       *xl = (int16_t *)malloc(sizeof(int16_t) * KAC_CHUNK_SAMPLES);
    int16_t       *xr = (int16_t *)malloc(sizeof(int16_t) * KAC_CHUNK_SAMPLES);
    int16_t       *rl = (int16_t *)malloc(sizeof(int16_t) * KAC_CHUNK_SAMPLES);
    int16_t       *rr = (int16_t *)malloc(sizeof(int16_t) * KAC_CHUNK_SAMPLES);
    int16_t       *lres = (int16_t *)malloc(sizeof(int16_t) * KAC_CHUNK_SAMPLES);
    uint32_t       base;

    t->psnr  = (double *)calloc(nb ? nb : 1u, sizeof(double));
    t->trans = (uint8_t *)calloc(nb ? nb : 1u, sizeof(uint8_t));
    mc_pred_init(&pl);
    mc_pred_init(&pr);
    mc_cross_init(&xs.c);
    xs.p = pr;

    for (base = 0; base < w->frames; base += blk) {
        unsigned len = (w->frames - base < blk) ? (w->frames - base) : blk;
        unsigned bi  = base / blk;
        unsigned i, cand[4], nc = 0, k, best_ord = 4;
        int64_t  best = INT64_MAX;
        double   score;
        int      trans = 0, flag = 0;

        for (i = 0; i < len; i++) {
            xl[i] = w->pcm[(size_t)(base + i) * w->channels];
            xr[i] = (w->channels == 2) ? w->pcm[(size_t)(base + i) * 2 + 1] : (int16_t)0;
        }
        score = mc_transient_score(xl, xr, len);
        /* the detector runs for every variant so that the transient segment is
         * the same set of blocks everywhere and a variant cannot define its own
         * comparison set; only the transient mode acts on the flag */
        flag  = (score >= c->trans_at);
        trans = c->transient && flag;
        if (trans) {
            cand[nc++] = 2u;
        } else if (c->fixed) {
            cand[nc++] = (unsigned)c->fixed;
        } else {
            cand[nc++] = 2u;
            cand[nc++] = 4u;
            cand[nc++] = 6u;
            cand[nc++] = 8u;
        }
        /* the order is chosen by coding the block without the path search and
         * comparing total error; the winner is then coded for real below */
        if (nc == 1u) {
            best_ord = cand[0];
        } else if (c->ord_open) {
            /* the order is chosen by prediction only over the block, which is
             * what a chunk-buffering encoder can afford; the winner is coded
             * for real below */
            for (k = 0; k < nc; k++) {
                int64_t sse = mc_open_residual(&pl, cand[k], xl, len) +
                              mc_open_residual(&pr, cand[k], xr, len);

                if (sse < best) {
                    best     = sse;
                    best_ord = cand[k];
                }
            }
        } else {
            for (k = 0; k < nc; k++) {
                mc_pred  pl_t = pl, pr_t = pr;
                mc_xst   xs_t = xs;
                mc_cfg   probe = *c;
                int64_t  sse;

                probe.beam = 0;
                sse = mc_run_block(&probe, cand[k], n, wq, dqt, xl, xr, len, &pl_t, &pr_t, &xs_t,
                                   rl, rr, lres, trans);
                if (sse < best) {
                    best     = sse;
                    best_ord = cand[k];
                }
            }
        }
        {
            mc_pred pl_t = pl, pr_t = pr;
            mc_xst  xs_t = xs;

            best = mc_run_block(c, best_ord, n, wq, dqt, xl, xr, len, &pl_t, &pr_t, &xs_t, rl, rr,
                                lres, trans);
            pl = pl_t;
            pr = pr_t;
            xs = xs_t;
        }

        t->nblk++;
        t->ord_hist[best_ord]++;
        if (flag)
            t->ntrans++;
        t->sse += (double)best;
        t->samples += (double)len * (double)w->channels;
        t->bytes += 1u + (uint64_t)((len + n - 1u) / n) * 8u * (uint64_t)w->channels;
        t->psnr[bi]  = mc_psnr((double)t->peak, (double)len * (double)w->channels, (double)best);
        t->trans[bi] = (uint8_t)flag;
        if (csv && c->blocks &&
            (bi % 4u == 0u || trans || (bi > 0u && t->trans[bi - 1u]))) {
            int64_t  oe = mc_open_residual(&pl, best_ord, xl, len);
            double   ce = 0.0, corr;
            unsigned j;

            for (j = 0; j < len; j++) {
                double d = (double)xr[j] - (double)xl[j];

                ce += d * d;
            }
            corr = mc_lr_corr(xl, xr, len);
            fprintf(csv, "block,%s,%s,%d,lr,%u,0,%u,%.4f,-1,-1,-1,%lld,%.0f,%.5f,%.3f,1,%d,%llu,"
                         "-1,%s\n",
                    c->tag, c->track, c->tier, bi, best_ord, t->psnr[bi], (long long)oe, ce, corr,
                    score, flag ? 1 : 0,
                    (unsigned long long)(1u + (uint64_t)((len + n - 1u) / n) * 8u * w->channels),
                    flag ? "transient" : (bi > 0u && t->trans[bi - 1u] ? "recovery" : "steady"));
        }
    }
    free(xl);
    free(xr);
    free(rl);
    free(rr);
    free(lres);
    return 0;
}

static void mc_report(const mc_cfg *c, const mc_tot *t, FILE *csv, double ms)
{
    unsigned nb = t->nblk, i;
    double  *all = (double *)malloc(sizeof(double) * (nb ? nb : 1u));
    double  *tr = (double *)malloc(sizeof(double) * (nb ? nb : 1u));
    double  *st = (double *)malloc(sizeof(double) * (nb ? nb : 1u));
    double  *rc = (double *)malloc(sizeof(double) * (nb ? nb : 1u));
    unsigned nt = 0, ns = 0, nr = 0;
    char     hist[80];
    int      hn = 0, o;

    for (i = 0; i < nb; i++) {
        all[i] = t->psnr[i];
        if (t->trans[i]) {
            tr[nt++] = t->psnr[i];
            if (i + 1u < nb)
                rc[nr++] = t->psnr[i + 1u];
        } else {
            st[ns++] = t->psnr[i];
        }
    }
    hist[0] = 0;
    for (o = 2; o <= MC_TAPS; o += 2) {
        if (t->ord_hist[o]) {
            char b[24];

            snprintf(b, sizeof b, "o%d:%u ", o, t->ord_hist[o]);
            strncat(hist, b, sizeof hist - strlen(hist) - 1u);
            hn = 1;
        }
    }
    if (!hn)
        snprintf(hist, sizeof hist, "none");
    fprintf(csv, "summary,%s,%s,%d,lr,-1,-1,-1,%.4f,%.4f,%.4f,%.4f,0,0,0,0,%u,%u,%llu,%.1f,"
                 "ord[%s]recov=%.4f\n",
            c->tag, c->track, c->tier, mc_psnr((double)t->peak, t->samples, t->sse),
            mc_median(all, nb), mc_median(tr, nt), mc_median(st, ns), nb, t->ntrans,
            (unsigned long long)t->bytes, ms, hist, mc_median(rc, nr));
    free(all);
    free(tr);
    free(st);
    free(rc);
}

static void mc_csv_head(FILE *f)
{
    fprintf(f,
            "kind,var,track,tier,form,chunk,ch,order,psnr,psnr_med,psnr_trans,psnr_steady,res_e,"
            "cross_e,lr_corr,trans_score,nblk,ntrans,bytes,ms,note\n");
}

static int mc_cmp(const char *pa, const char *pb, int blocks)
{
    kac_wav  a, b;
    uint32_t i, n, blk;
    double   sse = 0;
    int32_t  peak = 0;

    if (wav_read(pa, &a, KAC_MAX_TOTAL) || wav_read(pb, &b, KAC_MAX_TOTAL)) {
        fprintf(stderr, "kac_measure: cannot read both inputs\n");
        return 1;
    }
    if (a.frames != b.frames || a.channels != b.channels) {
        fprintf(stderr, "kac_measure: length or channel count differs (%u vs %u frames)\n", a.frames,
                b.frames);
        return 1;
    }
    n = a.frames * a.channels;
    for (i = 0; i < n; i++) {
        int32_t d = (int32_t)a.pcm[i] - (int32_t)b.pcm[i];

        if (a.pcm[i] > peak)
            peak = a.pcm[i];
        if (-a.pcm[i] > peak)
            peak = -a.pcm[i];
        sse += (double)d * (double)d;
    }
    printf("psnr=%.4f peak=%d samples=%u sse=%.0f\n", mc_psnr((double)peak, (double)n, sse), peak,
           n, sse);
    if (blocks) {
        blk = kac_block_for_rate(a.rate ? a.rate : 44100u);
        for (i = 0; i < a.frames; i += blk) {
            uint32_t len = (a.frames - i < blk) ? (a.frames - i) : blk;
            uint32_t j;
            double   bs = 0;

            for (j = 0; j < len * a.channels; j++) {
                int32_t d = (int32_t)a.pcm[(size_t)i * a.channels + j] -
                            (int32_t)b.pcm[(size_t)i * a.channels + j];

                bs += (double)d * (double)d;
            }
            printf("cmp_block chunk=%u psnr=%.4f\n", i / blk,
                   mc_psnr((double)peak, (double)len * (double)a.channels, bs));
        }
    }
    wav_free(&a);
    wav_free(&b);
    return 0;
}

/* Predictor cost in the decoder's loop shape: prediction plus the weight
 * update, then prediction alone. */
static int mc_bench(void)
{
    enum { N = 1 << 22 };
    mc_pred  p;
    int16_t *x = (int16_t *)malloc(sizeof(int16_t) * N);
    unsigned i;
    int      ord;

    srand(12345);
    for (i = 0; i < N; i++)
        x[i] = (int16_t)((rand() & 0x3FFF) - 0x2000);

    for (ord = 2; ord <= 8; ord += 2) {
        volatile int64_t sink = 0;
        double           t0, ms;

        mc_pred_init(&p);
        t0 = mc_now_ms();
        for (i = 0; i < N; i++) {
            int32_t pred = mc_predict(&p, (unsigned)ord);
            int32_t ev   = (int32_t)x[i] - pred;
            int32_t lvl  = (ev > 700) ? 700 : (ev < -700) ? -700 : ev;

            mc_update(&p, (unsigned)ord, lvl, kac_clamp16(pred + lvl), 0);
            sink += pred;
        }
        ms = mc_now_ms() - t0;
        (void)sink;
        printf("bench-step order=%d ns_per_sample=%.2f\n", ord, ms * 1.0e6 / (double)N);
    }
    for (ord = 2; ord <= 8; ord += 2) {
        volatile int64_t sink = 0;
        double           t0, ms;

        mc_pred_init(&p);
        t0 = mc_now_ms();
        for (i = 0; i < N; i++) {
            int32_t pred = mc_predict(&p, (unsigned)ord);

            p.h[0] = p.h[1];
            p.h[1] = p.h[2];
            p.h[2] = p.h[3];
            p.h[3] = p.h[4];
            p.h[4] = p.h[5];
            p.h[5] = p.h[6];
            p.h[6] = p.h[7];
            p.h[7] = x[i];
            sink += pred;
        }
        ms = mc_now_ms() - t0;
        (void)sink;
        printf("bench-pred order=%d ns_per_sample=%.2f\n", ord, ms * 1.0e6 / (double)N);
    }
    {
        volatile int64_t sink = 0;
        double           t0, ms;

        mc_pred_init(&p);
        t0 = mc_now_ms();
        for (i = 0; i < N; i++) {
            int32_t pred = mc_predict(&p, 8);
            int32_t ev   = (int32_t)x[i] - pred;
            int32_t lvl  = (ev > 700) ? 700 : (ev < -700) ? -700 : ev;

            mc_update(&p, 8, lvl, kac_clamp16(pred + lvl), 0);
            sink += pred;
        }
        ms = mc_now_ms() - t0;
        (void)sink;
        printf("bench-step8const order=8 ns_per_sample=%.2f\n", ms * 1.0e6 / (double)N);
    }
    {
        mc_pred  p;
        mc_cross cr;
        int16_t  lres[16];
        volatile int64_t sink = 0;
        double   t0, ms;

        for (i = 0; i < 16; i++)
            lres[i] = (int16_t)((i * 977) & 0x1FFF);
        mc_pred_init(&p);
        mc_cross_init(&cr);
        t0 = mc_now_ms();
        for (i = 0; i < N; i++) {
            int32_t pred = mc_predict(&p, 8) + mc_cross_predict(&cr);
            int32_t ev   = (int32_t)x[i] - pred;
            int32_t lvl  = (ev > 700) ? 700 : (ev < -700) ? -700 : ev;
            int32_t s    = kac_clamp16(pred + lvl);

            mc_update(&p, 8, lvl, s, 0);
            mc_cross_step(&cr, lvl, lres[i & 15]);
            sink += pred;
        }
        ms = mc_now_ms() - t0;
        (void)sink;
        printf("bench-step8x order=8 ns_per_sample=%.2f\n", ms * 1.0e6 / (double)N);
    }
    free(x);
    return 0;
}

/* The variant table is the report's vocabulary: one name, one set of
 * mechanisms. */
static int mc_variant(mc_cfg *c, const char *name)
{
    c->fixed     = 4;
    c->norm      = 0;
    c->transient = 0;
    c->cross     = 0;
    c->tag       = name;
    if (!strcmp(name, "b4"))
        return 0;
    if (!strcmp(name, "b4norm")) {
        c->norm = 1;
        return 0;
    }
    if (!strcmp(name, "f6")) {
        c->fixed = 6;
        return 0;
    }
    if (!strcmp(name, "f8")) {
        c->fixed = 8;
        return 0;
    }
    if (!strcmp(name, "ord")) {
        c->fixed = 0;
        return 0;
    }
    if (!strcmp(name, "ordtr")) {
        c->fixed     = 0;
        c->transient = 1;
        return 0;
    }
    if (!strcmp(name, "cross")) {
        c->cross = 1;
        return 0;
    }
    if (!strcmp(name, "f8x")) {
        c->fixed = 8;
        c->cross = 1;
        return 0;
    }
    if (!strcmp(name, "ordcx")) {
        c->fixed = 0;
        c->cross = 1;
        return 0;
    }
    if (!strcmp(name, "full")) {
        c->fixed     = 0;
        c->transient = 1;
        c->cross     = 1;
        return 0;
    }
    return -1;
}

static void mc_usage(void)
{
    fprintf(stderr,
            "usage: kac_measure sim --wav T.wav --tier N [--var NAME] [--beam N] [--trans-score X]\n"
            "                     [--csv F] [--blocks]\n"
            "                     variants: b4 b4norm f6 f8 f8x ord ordtr cross ordcx full\n"
            "       kac_measure cmp A.wav B.wav [--blocks]\n"
            "       kac_measure bench\n");
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        mc_usage();
        return 2;
    }
    if (!strcmp(argv[1], "cmp")) {
        if (argc < 4) {
            mc_usage();
            return 2;
        }
        return mc_cmp(argv[2], argv[3], argc > 4 && !strcmp(argv[4], "--blocks"));
    }
    if (!strcmp(argv[1], "bench"))
        return mc_bench();
    if (!strcmp(argv[1], "sim")) {
        mc_cfg c;
        kac_wav w;
        mc_tot  t;
        FILE   *csv = NULL;
        double  t0;
        int     i;
        const char *tag_override = NULL;

        memset(&c, 0, sizeof c);
        c.tier     = 4;
        c.fixed    = 4;
        c.beam     = 8;
        c.trans_at = MC_TRANS_SCORE;
        c.ord_open = 0;
        c.tag      = "b4";
        for (i = 2; i < argc; i++) {
            if (!strcmp(argv[i], "--blocks"))
                c.blocks = 1;
            else if (!strcmp(argv[i], "--wav") && i + 1 < argc)
                c.track = argv[++i];
            else if (!strcmp(argv[i], "--tier") && i + 1 < argc)
                c.tier = atoi(argv[++i]);
            else if (!strcmp(argv[i], "--beam") && i + 1 < argc)
                c.beam = atoi(argv[++i]);
            else if (!strcmp(argv[i], "--trans-score") && i + 1 < argc)
                c.trans_at = atof(argv[++i]);
            else if (!strcmp(argv[i], "--ord-probe") && i + 1 < argc)
                c.ord_open = strcmp(argv[++i], "closed") != 0;
            else if (!strcmp(argv[i], "--step-scale") && i + 1 < argc)
                g_step_scale = atoi(argv[++i]);
            else if (!strcmp(argv[i], "--tag") && i + 1 < argc)
                tag_override = argv[++i];
            else if (!strcmp(argv[i], "--csv") && i + 1 < argc)
                c.csv = argv[++i];
            else if (!strcmp(argv[i], "--var") && i + 1 < argc) {
                if (mc_variant(&c, argv[++i])) {
                    fprintf(stderr, "kac_measure: unknown variant\n");
                    return 2;
                }
            } else {
                mc_usage();
                return 2;
            }
        }
        if (!c.track || c.tier < KAC_TIER_MIN || c.tier > KAC_TIER_MAX) {
            mc_usage();
            return 2;
        }
        if (tag_override)
            c.tag = tag_override;
        if (wav_read(c.track, &w, KAC_MAX_TOTAL)) {
            fprintf(stderr, "kac_measure: cannot read %s\n", c.track);
            return 1;
        }
        {
            /* the CSV names the track, not the path it was read from */
            const char *b  = strrchr(c.track, '/');
            const char *b2 = strrchr(c.track, '\\');

            if (b2 && (!b || b2 > b))
                b = b2;
            if (b)
                c.track = b + 1;
        }
        memset(&t, 0, sizeof t);
        {
            uint32_t j, k = w.frames * w.channels;

            for (j = 0; j < k; j++) {
                int32_t v = w.pcm[j];

                if (v > t.peak)
                    t.peak = v;
                if (-v > t.peak)
                    t.peak = -v;
            }
        }
        if (c.csv) {
            struct stat st;

            csv = fopen(c.csv, "a");
            if (!csv) {
                fprintf(stderr, "kac_measure: cannot append %s\n", c.csv);
                return 1;
            }
            if (stat(c.csv, &st) == 0 && st.st_size == 0)
                mc_csv_head(csv);
        }
        t0 = mc_now_ms();
        if (mc_measure(&c, &w, &t, csv))
            return 1;
        mc_report(&c, &t, csv ? csv : stdout, mc_now_ms() - t0);
        if (csv)
            fclose(csv);
        free(t.psnr);
        free(t.trans);
        wav_free(&w);
        return 0;
    }
    mc_usage();
    return 2;
}
