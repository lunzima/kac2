/* kac_encode.c -- KAC encoder.
 * Input is buffered until a chunk fills, then emitted; tier and channel form
 * are measured over that whole chunk unless both are pinned. Quantiser choices
 * use error against the unclamped reconstruction; kac_step clamps for output. */
#include "kac.h"

#include <string.h>

/* KAC_THREADS=1 compiles the optional block-parallel path in. The default
 * build carries no thread code, and it needs none: the channel loop is serial
 * and unchanged. */
#if defined(KAC_THREADS) && KAC_THREADS
#include <pthread.h>
#include <stdlib.h>
#endif

#define KAC_PROBE_POINTS 16u /* positions the scalefactor estimate is read at */
/* Widest scalefactor walk: how many of the sixteen are compared around the
 * estimate. Levels 0 to 2 use it and lower levels step down. Width changes which
 * local optimum the greedy search enters, not how much of the space is seen. */
#define KAC_PROBE_CAND 9u
/* Most slices a block can hold: the shortest slice at the chunk ceiling. One
 * block's per-slice errors are kept in rows of this height. */
#define KAC_SLICE_MAX (KAC_CHUNK_SAMPLES / 8u)
#define KAC_STATE_FRESH 0
#define KAC_STATE_READY 1
#define KAC_STATE_FLUSHED 2
/* A candidate whose partial error already reached the running best cannot
 * win it. */
#define KAC_TRIAL_PRUNED 1

/* The -V quality ladder: rung n aims at kac_v_rung_mdb[n], with a terminus
 * entry after rung 9 for indices 9.000..9.999. The targets are the listening
 * ladder's anchors and stay unchanged for V2. On the V2 six-track real corpus
 * (-q 3 default, decoded and measured with kac_measure) the delivered median
 * sits above them at every integer level: +1.00 dB at rung 0 (range
 * -0.06..+16.85 dB around 63.0) and +1.69..+6.64 dB at rungs 1..9, because
 * the cheapest passing tier already exceeds the target; other material need
 * not land on the rung. */
#define KAC_V_P5_MDB 63000
/* ABR aim deadband and minimum byte deadband, in thousandths. The aim loop
 * allocates quality from the bytes its own tiers would write; the budget servo
 * separately keeps actual cumulative data bytes within this band of the goal. */
#define KAC_ABR_TOL_PERMILLE 2
#define KAC_ABR_BUDGET_PERMILLE 2
#define KAC_ABR_BUDGET_MIN 128
/* Largest measured loss, in milli-dB, accepted when reclaiming one tier step of
 * bytes the budget servo added earlier. */
#define KAC_ABR_UNWIND_GAIN_MDB 4000
/* The smallest spread between measured tier readings that makes a block usable
 * as the ABR start. A block whose quietest reading is already at the no-error
 * sentinel is silence, and a flatter ladder names no tier. */
#define KAC_ABR_SEED_SPREAD 1000
/* Internal ABR startup rungs beyond the CLI -V ladder, as (rate, target):
 * rate_md is milli-bit per channel-sample (the unit of vbr_target), target_mdb
 * milli-dB PSNR (the unit of vbr_psnr). They only choose the initial aim when
 * the goal is outside the visible nominal rate span; the outer loop measures
 * the rest. Each target is the average over the six V2 -q 3 ABR tracks of
 * that track's decoded PSNR less its offset at the matching end of the -V
 * ladder: the bottom terminus (-V 9.999, 33.75 dB) below the ladder and the
 * top rung (-V 0, 63.0 dB) above it. Rates are rounded to 25 md and targets
 * to 250 mdB. PSNR is measured from the decoder's WAV against the source;
 * rate is the encoded file's total bytes over the input samples. */
typedef struct {
    int32_t rate_md, target_mdb;
} kac_abr_rung;
static const kac_abr_rung kac_abr_low[] = {
    {1075, 27750}, {1175, 30000}, {1275, 31000}, {1450, 32750}};
static const kac_abr_rung kac_abr_high[] = {
    {5800, 64000}, {6525, 66500}, {7250, 68000}, {8000, 69250}};

/* The -V outer loop moves a level, so no slope is needed: a hundredth of the
 * shortfall per block, slower than ABR because a level is tracked rather than
 * integrated. Below its rung a file is corrected at once; a level lifted past
 * what the file delivers is pulled back a quarter as fast, so a passing rung
 * keeps its over-delivery but a persistent miss cannot ratchet the aim away.
 * Rungs below 1.0 keep the top log's over-delivery as its maximum-quality end. */
#define KAC_V_STEP 100
/* Deadband around the rung level on both sides of the correction. */
#define KAC_V_TOL_UP 100
/* Narrowest aim window for a block with no measured band spread. */
#define KAC_V_SLACK_MIN 300

/* Last integer rung; KAC_V_NTERM is the end of the ladder in thousandths and
 * sits below the next integer so that no eleventh rung is needed. */
#define KAC_V_NMAX 9
#define KAC_V_NTERM 9999

/* Rung targets in milli-dB, not evenly spaced: each is anchored on a measured
 * listening ladder whose steps are linear in listening while distortion is not.
 * Only anchors that keep the input sample rate are usable. Rung 0 is the top;
 * the terminus repeats the bottom anchor at a more optimistic percentile. */
static const int32_t kac_v_rung_mdb[KAC_V_NMAX + 2] = {
    KAC_V_P5_MDB, 58750, 55250, 51500, 49000, 45000, 42750, 40750, 37750, 36000, 33750};

/* Position of each entry above on the -V index, in thousandths. */
static const int16_t kac_v_rung_pos[KAC_V_NMAX + 2] = {0,    1000, 2000, 3000, 4000,       5000,
                                                       6000, 7000, 8000, 9000, KAC_V_NTERM};

/* Nominal rate of each rung, in milli-bit per channel-sample, in whole
 * fifties: the median of what the V2 encoder actually delivers at that rung on
 * six real 44.1 kHz stereo tracks (66527, 66611, 67925, 71340, 71346, 71617),
 * rounded to the nearest 50, halves up; the terminus is the last step continued
 * one more time. Measured through the decoder, not the encoder's own report,
 * after the V2 estimate-fix recalibration. They replace the v1 eight-track
 * values: V2 reaches a rung at 11..30 % fewer bits. Achieved rate depends on
 * material. */
static const int32_t kac_v_rate_mb[KAC_V_NMAX + 2] = {5300, 4600, 3600, 3050, 2750, 2300,
                                                      2100, 1950, 1750, 1600, 1500};

const char *kac_version(void)
{
    return "KAC 2.0";
}

void kac_init(kac_t *restrict g)
{
    uint8_t *p = (uint8_t *)g;
    size_t   i;
    for (i = 0; i < sizeof *g; i++)
        p[i] = 0;
    g->channels      = 2;
    g->samplerate    = 44100;
    g->tier          = KAC_TIER_AUTO;
    g->chunk_samples = KAC_CHUNK_SAMPLES;
    /* The searches the run gives up (KAC_QUALITY_DEFAULT, kac_internal.h) and the
     * form every block is sent in (KAC_MS_AUTO). */
    g->quality = KAC_QUALITY_DEFAULT;
    g->ms_mode = KAC_MS_AUTO;
    g->report  = 1;
    /* Default: per-block VBR at rung KAC_DEFAULT_V over the whole ladder. Any
     * selector clears it: a pinned tier or rate sets KAC_VBR_OFF, kac_set_vbr()
     * overwrites the rung and opens the window. */
    g->vbr_mode   = KAC_VBR_V;
    g->vbr_n      = KAC_DEFAULT_V * 1000;
    g->ladder     = 1;
    g->vbr_target = kac_v_rung_mdb[KAC_DEFAULT_V];
    g->tier_lo    = KAC_TIER_MIN;
    g->tier_hi    = KAC_TIER_MAX;
}

void kac_close(kac_t *restrict g)
{
    kac_init(g);
}

int kac_set_num_channels(kac_t *restrict g, int channels)
{
    if (!g || g->state != KAC_STATE_FRESH)
        return KAC_E_ARG;
    if (channels < 1 || channels > KAC_MAX_CHANNELS)
        return KAC_E_ARG;
    g->channels = channels;
    return 0;
}

int kac_set_in_samplerate(kac_t *restrict g, int hz)
{
    if (!g || g->state != KAC_STATE_FRESH || hz <= 0)
        return KAC_E_ARG;
    g->samplerate = hz;
    return 0;
}

/* A rate or level in thousandths, saturated before the cast. The public API
 * takes a double, and a value outside int32 would make the cast undefined. */
static int32_t kac_milli_from_double(double v)
{
    double x = v * 1000.0 + 0.5;

    if (x >= 2147483647.0)
        return INT32_MAX;
    if (x <= -2147483648.0)
        return INT32_MIN;
    return (int32_t)x;
}

int kac_set_brate(kac_t *restrict g, double bits_per_sample)
{
    if (!g || g->state != KAC_STATE_FRESH || bits_per_sample <= 0.0)
        return KAC_E_ARG;
    g->brate    = bits_per_sample;
    g->tier     = kac_tier_for_brate(bits_per_sample);
    g->tier_lo  = g->tier;
    g->tier_hi  = g->tier;
    g->vbr_mode = KAC_VBR_OFF; /* last selector wins, as with -t below */
    return 0;
}

int kac_set_tier(kac_t *restrict g, int tier)
{
    if (!g || g->state != KAC_STATE_FRESH)
        return KAC_E_ARG;
    if (tier < KAC_TIER_MIN || tier > KAC_TIER_MAX)
        return KAC_E_ARG;
    g->tier     = tier;
    g->tier_lo  = tier;
    g->tier_hi  = tier;
    g->brate    = 0.0;
    g->vbr_mode = KAC_VBR_OFF;
    return 0;
}

int kac_set_tier_limits(kac_t *restrict g, int lo, int hi)
{
    if (!g || g->state != KAC_STATE_FRESH)
        return KAC_E_ARG;
    if (lo < KAC_TIER_MIN || hi > KAC_TIER_MAX || lo > hi)
        return KAC_E_ARG;
    g->tier_lo = lo;
    g->tier_hi = hi;
    return 0;
}

int kac_set_init_state(kac_t *restrict g, const kac_snap *snaps)
{
    unsigned c;
    if (!g || !snaps || g->state != KAC_STATE_FRESH)
        return KAC_E_ARG;
    for (c = 0; c < (unsigned)KAC_MAX_CHANNELS; c++)
        g->init_snap[c] = snaps[c];
    g->init_snap_valid = 1;
    return 0;
}

int kac_set_init_xstate(kac_t *restrict g, const kac_xstate *xs)
{
    unsigned k;

    if (!g || !xs || g->state != KAC_STATE_FRESH)
        return KAC_E_ARG;
    for (k = 0; k < KAC_XTAPS; k++) {
        g->init_xsnap.h[k] = xs->h[k];
        g->init_xsnap.w[k] = xs->w[k];
    }
    if (!g->init_snap_valid) {
        /* A split file states its whole state: with no channel records given,
         * the normative default ones go with the cross record. */
        unsigned c, i;

        for (c = 0; c < (unsigned)KAC_MAX_CHANNELS; c++) {
            for (i = 0; i < KAC_TAPS; i++) {
                g->init_snap[c].h[i] = 0;
                g->init_snap[c].w[i] = 0;
            }
            g->init_snap[c].w[KAC_TAPS - 2u] = (int16_t)-8192;
            g->init_snap[c].w[KAC_TAPS - 1u] = (int16_t)16383;
            g->init_snap[c].mode = 0;
        }
        g->init_snap_valid = 1;
    }
    g->init_xvalid = 1;
    return 0;
}

int kac_get_xstate(const kac_t *restrict g, kac_xstate *xs)
{
    unsigned k;

    if (!g || !xs)
        return KAC_E_ARG;
    for (k = 0; k < KAC_XTAPS; k++) {
        xs->h[k] = g->x.h[k];
        xs->w[k] = g->x.w[k];
    }
    return 0;
}

int kac_get_state(const kac_t *restrict g, kac_snap *snaps)
{
    unsigned c, i;
    if (!g || !snaps)
        return KAC_E_ARG;
    for (c = 0; c < (unsigned)g->channels; c++) {
        for (i = 0; i < KAC_TAPS; i++) {
            snaps[c].h[i] = g->ch[c].h[i];
            snaps[c].w[i] = g->ch[c].w[i];
        }
        snaps[c].mode = (uint8_t)kac_mode_pack(g->order, g->xmode, g->blk_ms);
    }
    return 0;
}

int kac_set_loop(kac_t *restrict g, uint32_t start, uint32_t end)
{
    if (!g || g->state != KAC_STATE_FRESH)
        return KAC_E_ARG;
    if (end <= start)
        return KAC_E_ARG;
    g->loop_start = start;
    g->loop_end   = end;
    return 0;
}

int kac_set_index(kac_t *restrict g, uint32_t stride, uint8_t *store, size_t bytes)
{
    if (!g || g->state != KAC_STATE_FRESH)
        return KAC_E_ARG;
    if (stride == 0 || !store || bytes == 0)
        return KAC_E_ARG;
    g->stride            = stride;
    g->index_store       = store;
    g->index_store_bytes = bytes;
    g->snap_on           = 1;
    return 0;
}

int kac_set_index_offsets(kac_t *restrict g, uint32_t *store, size_t entries)
{
    if (!g || g->state != KAC_STATE_FRESH)
        return KAC_E_ARG;
    g->index_off         = store;
    g->index_off_entries = store ? entries : 0u;
    return 0;
}

/* The chunk quantum: a pinned tier uses its slice, a per-block run the least
 * count that is whole slices at every tier. */
static unsigned chunk_quantum(const kac_t *restrict g)
{
    return (g->vbr_mode == KAC_VBR_OFF && g->tier_lo == g->tier_hi) ? g->n : KAC_CHUNK_LCM;
}

/* The chunk nearest ms in whole quanta, at most half a millisecond past it.
 * Returns 0 when one quantum alone is already past the cap. */
static unsigned chunk_for_ms(const kac_t *restrict g, unsigned ms)
{
    const unsigned quantum = chunk_quantum(g);
    uint64_t       target  = (uint64_t)ms * (uint64_t)g->samplerate / 1000u;
    uint64_t       cap     = target + (uint64_t)g->samplerate / 2000u;
    uint64_t       k       = (target + quantum / 2u) / quantum;
    uint64_t       kmax    = KAC_CHUNK_SAMPLES / quantum;

    if (k < 1u)
        k = 1u;
    if (k > kmax)
        k = kmax;
    while (k > 1u && k * quantum > cap)
        k--;
    if (k * quantum > cap)
        return 0u;
    return (unsigned)(k * quantum);
}

int kac_set_stream(kac_t *restrict g, int enable)
{
    if (!g || g->state != KAC_STATE_READY)
        return KAC_E_ARG;
    /* Once anything has been emitted the handle has committed to one form and
     * cannot switch: a stream has no placeholder to remove and a file's
     * placeholder has already been spent or deliberately skipped. */
    if (g->prefix_done || g->total_in != 0u)
        return KAC_E_ARG;
    if (!enable) {
        g->stream        = 0;
        g->chunk_samples = kac_block_for_rate((unsigned)g->samplerate);
        return 0;
    }
    /* A stream is blocks with no length in front, so the two file-only things
     * are refused: a loop region needs the reader to hold the block it wraps
     * to, and the seek index is a trailer. */
    if (g->loop_end > g->loop_start || g->stride != 0)
        return KAC_E_ARG;
    g->stream = 1;
    return 0;
}

int kac_set_chunk_ms(kac_t *restrict g, unsigned ms)
{
    unsigned c;

    if (!g || g->state != KAC_STATE_READY)
        return KAC_E_ARG;
    if (!g->stream)
        return KAC_E_ARG;
    if (g->samplerate <= 0 || g->n == 0u)
        return KAC_E_ARG;
    if (g->total_in != 0u || g->blk_count != 0u || g->data_bytes != 0u)
        return KAC_E_ARG;
    c = chunk_for_ms(g, ms);
    if (c == 0u)
        return KAC_E_ARG;
    g->chunk_samples = c;
    return 0;
}

unsigned kac_get_chunk_samples(const kac_t *restrict g)
{
    return g ? g->chunk_samples : 0u;
}

/* Piecewise-linear read of an eleven-entry column at an index in thousandths.
 * Every step is one rung wide except the last, which is 0.999, so the terminal
 * entry is reached exactly at KAC_V_NTERM. Clamping is the caller's job. */
static int32_t kac_v_col_at(const int32_t *col, int n1000)
{
    int i;

    for (i = 0; i <= KAC_V_NMAX; i++) {
        int32_t a = kac_v_rung_pos[i];
        int32_t b = kac_v_rung_pos[i + 1];

        if (n1000 <= b) {
            if (n1000 <= a)
                return col[i];
            return col[i] + (col[i + 1] - col[i]) * (n1000 - a) / (b - a);
        }
    }
    return col[KAC_V_NMAX + 1];
}

static int32_t kac_v_tier_mdb1000(int n1000)
{
    return kac_v_col_at(kac_v_rung_mdb, n1000);
}

static int32_t kac_v_tier_mdb(int n)
{
    if (n < 0)
        n = 0;
    if (n > KAC_V_NMAX)
        n = KAC_V_NMAX;
    return kac_v_rung_mdb[n];
}

double kac_v_tier_psnr(int n)
{
    return (double)kac_v_tier_mdb(n) / 1000.0;
}

/* What a tier costs, in milli-bit per sample: its slice spends 64 bits over n
 * samples. */
static int32_t kac_tier_rate_mb(int t)
{
    return (int32_t)(64u * 1000u / kac_tiers[t - 1].n);
}

/* The two rate lookups over a span of tiers: the fixed-tier pin uses T2..T6,
 * and a per-block window uses the whole ladder. */
static int kac_tier_for_brate_span_mb(int32_t mbps, int lo, int hi)
{
    int t;

    for (t = hi; t > lo; t--) {
        if (mbps >= kac_tier_rate_mb(t))
            return t;
    }
    return lo;
}

static int kac_tier_ceil_brate_span_mb(int32_t mbps, int lo, int hi)
{
    int t;

    for (t = lo; t < hi; t++) {
        if (mbps <= kac_tier_rate_mb(t))
            return t;
    }
    return hi;
}

/* Highest pinnable tier whose rate is at most mbps; clamps to T2..T6. T1 and
 * T7 are block choices, not pinned ones. */
static int kac_tier_for_brate_mb(int32_t mbps)
{
    return kac_tier_for_brate_span_mb(mbps, KAC_TIER_FIXED_MIN, KAC_TIER_FIXED_MAX);
}

/* Mirror lookup: the lowest pinnable tier whose rate is at least mbps. The two
 * bounds can cross between tiers, which kac_set_tier_limits() refuses. */
static int kac_tier_ceil_brate_mb(int32_t mbps)
{
    return kac_tier_ceil_brate_span_mb(mbps, KAC_TIER_FIXED_MIN, KAC_TIER_FIXED_MAX);
}

/* The nominal rate of a rung, in milli-bit per sample. What reads it is the
 * tier a run starts on. */
static int32_t kac_v_nominal_rate_mb(int n1000)
{
    return kac_v_col_at(kac_v_rate_mb, n1000);
}

static unsigned kac_v_nominal_tier1000(int n1000)
{
    return (unsigned)kac_tier_for_brate_mb(kac_v_nominal_rate_mb(n1000));
}

unsigned kac_v_nominal_tier(int n)
{
    if (n < 0)
        n = 0;
    if (n > KAC_V_NMAX)
        n = KAC_V_NMAX;
    return kac_v_nominal_tier1000(n * 1000);
}

/* Which rung's nominal rate is the nearest fit for this goal rate: the first
 * rung from the top whose nominal rate the goal reaches, so a goal between two
 * rungs opens on the cheaper one. Answers in thousandths. */
static int kac_vbr_rung_for_rate_mb(int32_t mbps)
{
    int i;

    for (i = 0; i <= KAC_V_NMAX; i++) {
        if (mbps >= kac_v_rate_mb[i])
            return i * 1000;
    }
    return KAC_V_NTERM;
}

/* The ABR startup target for a goal rate: the visible ladder inside its span,
 * and the internal rungs beyond it. A goal past an end clamps to that end. */
static int32_t kac_abr_start_mdb(int32_t mbps)
{
    /* The visible ladder's bottom terminus and top rung nominal endpoints. */
    static const kac_abr_rung join_lo = {1500, 33750};
    static const kac_abr_rung join_hi = {5300, 63000};
    const kac_abr_rung       *a, *b;
    unsigned                  n, i;

    if (mbps <= kac_abr_low[0].rate_md)
        return kac_abr_low[0].target_mdb;
    if (mbps >= kac_abr_high[(sizeof kac_abr_high / sizeof kac_abr_high[0]) - 1].rate_md)
        return kac_abr_high[(sizeof kac_abr_high / sizeof kac_abr_high[0]) - 1].target_mdb;
    if (mbps < join_lo.rate_md) {
        a = kac_abr_low;
        n = (unsigned)(sizeof kac_abr_low / sizeof kac_abr_low[0]);
        b = &join_lo;
    } else if (mbps > join_hi.rate_md) {
        a = &join_hi;
        n = (unsigned)(sizeof kac_abr_high / sizeof kac_abr_high[0]);
        b = kac_abr_high;
    } else {
        return kac_v_tier_mdb1000(kac_vbr_rung_for_rate_mb(mbps));
    }

    if (mbps > join_hi.rate_md) {
        for (i = 0; i < n; i++) {
            if (mbps <= kac_abr_high[i].rate_md) {
                a = (i == 0) ? &join_hi : &kac_abr_high[i - 1];
                b = &kac_abr_high[i];
                break;
            }
        }
    } else {
        for (i = 0; i < n; i++) {
            if (mbps <= ((i + 1 < n) ? kac_abr_low[i + 1].rate_md : join_lo.rate_md)) {
                a = &kac_abr_low[i];
                b = (i + 1 < n) ? &kac_abr_low[i + 1] : &join_lo;
                break;
            }
        }
    }
    return a->target_mdb +
           (int32_t)(((int64_t)(mbps - a->rate_md) * (b->target_mdb - a->target_mdb)) /
                     (b->rate_md - a->rate_md));
}

int kac_set_vbr(kac_t *restrict g, int mode, double target)
{
    if (!g || g->state != KAC_STATE_FRESH)
        return KAC_E_ARG;
    if (mode != KAC_VBR_ABR && mode != KAC_VBR_V)
        return KAC_E_ARG;
    if (mode == KAC_VBR_ABR) {
        int32_t mbps;

        if (!(target > 0.0))
            return KAC_E_ARG;
        /* A goal outside the ladder is held at the nearest end rather than
         * refused; kac_get_vbr_target() reports the held value. */
        mbps = kac_milli_from_double(target);
        if (mbps > kac_tier_rate_mb(KAC_TIER_MAX))
            mbps = kac_tier_rate_mb(KAC_TIER_MAX);
        if (mbps < kac_tier_rate_mb(KAC_TIER_MIN))
            mbps = kac_tier_rate_mb(KAC_TIER_MIN);
        /* Seed the inner rule at the rung whose nominal rate matches the goal,
         * so the first block is aimed somewhere sensible before the outer loop
         * has anything to correct. */
        g->vbr_n = kac_vbr_rung_for_rate_mb(mbps);
        /* Inside the visible ladder the start is its rung; beyond it the
         * internal rungs carry the measured rate-to-level curve. */
        if (mbps > kac_v_rate_mb[0] || mbps < kac_v_rate_mb[KAC_V_NMAX + 1])
            g->vbr_psnr = kac_abr_start_mdb(mbps);
        else
            g->vbr_psnr = kac_v_tier_mdb1000(g->vbr_n);
        if (g->vbr_psnr > KAC_AIM_MAX_MDB)
            g->vbr_psnr = KAC_AIM_MAX_MDB;
        g->vbr_target = mbps; /* milli-bit/sample */
        g->ladder     = 0;
    } else {
        /* -V n: the index runs to KAC_V_NTERM thousandths with three decimals,
         * so -V 3.5 sits between rung 3 and rung 4 and -V 9.999 is the last
         * rung. Outside 0..9.999 is an argument error, not a clamp. */
        int n;

        /* Keep the upper bound in memory as a double: 32-bit x87 otherwise
         * compares against the unrounded decimal literal and rejects 9.999. */
        const volatile double vmax = (double)KAC_V_NTERM / 1000.0;

        if (target < 0.0 || target > vmax)
            return KAC_E_ARG;
        n             = kac_milli_from_double(target);
        g->vbr_n      = n;
        g->vbr_target = kac_v_tier_mdb1000(n);
        g->vbr_psnr   = g->vbr_target;
        g->ladder     = 1;
    }
    g->vbr_mode = mode;
    g->tier     = KAC_TIER_AUTO;
    g->brate    = 0.0;
    g->tier_lo  = KAC_TIER_MIN; /* a per-block selector opens the window again */
    g->tier_hi  = KAC_TIER_MAX;
    return 0;
}

int kac_set_vbr_target_psnr(kac_t *restrict g, double target_psnr)
{
    int32_t mdb;
    int     n, i;

    if (!g || g->state != KAC_STATE_FRESH)
        return KAC_E_ARG;
    if (!(target_psnr > 0.0) || target_psnr > (double)KAC_AIM_MAX_MDB / 1000.0)
        return KAC_E_ARG;

    /* Which rung this target stands for, so the nominal tier reads exactly as
     * it would for -V n. The rung saturates at the ends of the ladder, where
     * the target has no rung of its own; the target itself stays as given,
     * since it is what the outer loop steers on. */
    mdb = kac_milli_from_double(target_psnr);
    n   = KAC_V_NMAX + 1;
    for (i = 0; i <= KAC_V_NMAX + 1; i++) {
        if (mdb >= kac_v_rung_mdb[i]) {
            n = i;
            break;
        }
    }

    g->vbr_mode   = KAC_VBR_V;
    g->vbr_n      = (n <= KAC_V_NMAX) ? n * 1000 : KAC_V_NTERM;
    g->vbr_target = mdb;
    g->vbr_psnr   = mdb;
    g->ladder     = 0; /* an explicit level, not a rung */
    g->tier       = KAC_TIER_AUTO;
    g->brate      = 0.0;
    g->tier_lo    = KAC_TIER_MIN; /* a per-block selector opens the window again */
    g->tier_hi    = KAC_TIER_MAX;
    return 0;
}

/* Tier from bit rate: the rate is a pure function of the tier, so this is a
 * table lookup with no trial encoding. */
int kac_tier_for_brate(double bits_per_sample)
{
    return kac_tier_for_brate_mb(kac_milli_from_double(bits_per_sample));
}

int kac_tier_ceil_brate(double bits_per_sample)
{
    return kac_tier_ceil_brate_mb(kac_milli_from_double(bits_per_sample));
}

int kac_tier_for_brate_vbr(double bits_per_sample)
{
    return kac_tier_for_brate_span_mb(kac_milli_from_double(bits_per_sample), KAC_TIER_MIN,
                                      KAC_TIER_MAX);
}

int kac_tier_ceil_brate_vbr(double bits_per_sample)
{
    return kac_tier_ceil_brate_span_mb(kac_milli_from_double(bits_per_sample), KAC_TIER_MIN,
                                       KAC_TIER_MAX);
}

/* Row maxima of one tier's table. Every tier's row is filled once from
 * kac_init_params and never rebuilt: a block searches several tiers' rows, and
 * the handle copies used for measurement share them unchanged. */
static void rowmax_fill(kac_t *restrict g, unsigned ti)
{
    const int16_t *dqt = kac_pick_dqt(ti + 1u);
    unsigned       w   = kac_tiers[ti].w;
    int            s, k;

    for (s = 0; s < 16; s++) {
        int32_t mx = 0;
        for (k = 0; k < (1 << (int)w); k++) {
            int32_t v = dqt[((unsigned)s << w) + (unsigned)k];
            if (v < 0)
                v = -v;
            if (v > mx)
                mx = v;
        }
        g->rowmax[ti][s] = mx;
    }
}

/* Point the slice tables at one tier. Every block boundary calls this;
 * kac_init_params() calls it once so that the handle has tables to report
 * through before the first block. */
static int kac_use_tier(kac_t *restrict g, int tier)
{
    unsigned ti;

    if (tier < KAC_TIER_MIN || tier > KAC_TIER_MAX)
        return KAC_E_ARG;
    /* The tables always move and cur_tier records their tier: this runs on
     * handle copies whose tables may belong to another tier. */
    ti          = (unsigned)tier - 1u;
    g->w        = kac_tiers[ti].w;
    g->n        = kac_tiers[ti].n;
    g->dqt      = kac_pick_dqt((unsigned)tier);
    g->cur_tier = tier;
    return 0;
}

/* This chunk's tier byte: tier in bits 0-2, form in bit 3, order code in bits
 * 4-5, cross in bit 7. Bit 6 stays zero. */
static uint8_t kac_tier_byte_pack(int tier, int ms, unsigned order, int xmode)
{
    return (uint8_t)((unsigned)tier | (ms ? KAC_BLOCK_MS : 0u) |
                     (kac_code_of_order(order) << KAC_BLOCK_ORD_SHIFT) |
                     (xmode ? KAC_BLOCK_XCROSS : 0u));
}

/* Enter a chunk on this handle: set each chain's ctx, zero the taps below the
 * order, and keep or zero the cross state (Section 3.2). The snapshots are
 * written after this, so an index point records the state the chunk starts in. */
static void chunk_begin(kac_t *restrict g, int ms, unsigned order, int xmode)
{
    unsigned c, mode = kac_mode_pack(order, xmode, ms);

    g->order = order;
    g->xmode = xmode ? 1 : 0;
    g->blk_ms = ms ? 1 : 0;
    for (c = 0; c < KAC_MAX_CHANNELS; c++) {
        g->ctx[c].order = order;
        g->ctx[c].mode  = mode;
        g->ctx[c].xon   = xmode ? 1 : 0;
        g->ctx[c].xpush = (c == 1u && g->channels == KAC_MAX_CHANNELS && !ms) ? 1 : 0;
        kac_ch_trim(&g->ch[c], order);
    }
    if (ms)
        kac_xch_init(&g->x);
    else if (!g->xmode)
        g->x.w[0] = g->x.w[1] = g->x.w[2] = g->x.w[3] = 0;
}

int kac_init_params(kac_t *restrict g)
{
    uint32_t k;
    unsigned ti;

    if (!g)
        return KAC_E_ARG;
    if (g->state != KAC_STATE_FRESH)
        return KAC_E_ARG;
    if (g->channels < 1 || g->channels > KAC_MAX_CHANNELS)
        return KAC_E_ARG;
    if (g->samplerate <= 0)
        return KAC_E_ARG;
    if (g->tier == KAC_TIER_AUTO) {
        if (g->vbr_mode != KAC_VBR_OFF) {
            /* A per-block run picks its tier per block; this is only the legal
             * tier kac_use_tier below needs to point the tables at. The header
             * takes block 0's own choice instead. */
            g->tier = (int)kac_v_nominal_tier1000(g->vbr_n);
        } else if (g->brate > 0.0) {
            g->tier    = kac_tier_for_brate(g->brate);
            g->tier_lo = g->tier;
            g->tier_hi = g->tier;
        } else {
            /* Nothing was selected at all: only a handle zeroed instead of
             * kac_init() reaches this arm, so it adopts the same default rather
             * than a second hard-coded tier. */
            g->vbr_mode   = KAC_VBR_V;
            g->vbr_n      = KAC_DEFAULT_V * 1000;
            g->vbr_target = kac_v_rung_mdb[KAC_DEFAULT_V];
            g->tier       = (int)kac_v_nominal_tier(KAC_DEFAULT_V);
            g->tier_lo    = KAC_TIER_MIN;
            g->tier_hi    = KAC_TIER_MAX;
        }
    }
    if (g->tier < KAC_TIER_MIN || g->tier > KAC_TIER_MAX)
        return KAC_E_ARG;
    if (g->tier_lo < KAC_TIER_MIN || g->tier_hi > KAC_TIER_MAX || g->tier_lo > g->tier_hi)
        return KAC_E_ARG;
    if (kac_use_tier(g, g->tier) != 0)
        return KAC_E_ARG;
    for (ti = 0; ti < KAC_TIER_MAX; ti++)
        rowmax_fill(g, ti);

    if (g->stride != 0) {
        /* KAC_SPEC.md Section 3.1, the IndexStride row: an index point is a
         * block boundary, so the stride is a multiple of the block length. */
        if (g->stride % kac_block_for_rate((unsigned)g->samplerate) != 0u)
            return KAC_E_ARG;
        if (!g->index_off)
            return KAC_E_ARG; /* it cannot be derived: KAC_SPEC.md Section 3.4 */
    }
    g->order     = 4u;
    g->blk_ms    = 0;
    g->xmode     = 0;
    kac_xch_init(&g->x);
    for (k = 0; k < KAC_MAX_CHANNELS; k++) {
        unsigned i;
        kac_ch_init(&g->ch[k]);
        g->ctx[k].order = 4u;
        g->ctx[k].mode  = kac_mode_pack(4u, 0, 0);
        g->ctx[k].xon   = 0;
        g->ctx[k].xpush = 0;
        /* A caller-supplied initial state replaces the default one, so the
         * encoder and a decoder reading INIT_STATE start from the same place.
         * Weights are saturated the same way kac_snap_load() saturates them. */
        if (g->init_snap_valid) {
            for (i = 0; i < KAC_TAPS; i++) {
                g->ch[k].h[i] = g->init_snap[k].h[i];
                g->ch[k].w[i] = (int16_t)kac_sat_w((int32_t)g->init_snap[k].w[i]);
            }
        }
    }
    if (g->init_xvalid) {
        unsigned i;

        for (i = 0; i < KAC_XTAPS; i++) {
            g->x.h[i] = g->init_xsnap.h[i];
            g->x.w[i] = (int16_t)kac_sat_w((int32_t)g->init_xsnap.w[i]);
        }
    }
    g->loop_snap_valid = 0;
    g->fill            = 0;
    /* The file block at this rate; a stream keeps it as its default chunk. */
    g->chunk_samples = kac_block_for_rate((unsigned)g->samplerate);
    g->pos           = 0;
    g->total_in      = 0;
    g->prefix_done   = 0;
    g->data_bytes    = 0;
    g->blk_count     = 0;
    g->peak          = 0;
    g->sse           = 0;
    g->clip          = 0;
    g->pred_over     = 0;
    g->w_limit       = 0;
    {
        /* Resolve the quality level into search settings. The handle is public,
         * so an out-of-range level reads as the widest one. Levels 1 to 10 read
         * their tiers from one approximate pass; level 0 and the brute settings
         * code a block per tier, and every level corrects its reading with its
         * own row of kac_est_fix_mdb. The two brute settings are rows past the
         * last level, so one assignment covers them. */
        static const struct {
            unsigned w;
            int      est;
            int      form;
            unsigned lag;
            unsigned cand;
            int      plain;
            unsigned neighbor;
        } lv[KAC_QUALITY_MAX + 3] = {
            {8u, 0, KAC_FORM_SEP, KAC_LAG_WHOLE, KAC_PROBE_CAND, 0, KAC_SF_NEIGHBOR_PCT},
            {7u, 1, KAC_FORM_SEP, KAC_LAG_WHOLE, KAC_PROBE_CAND, 0, KAC_SF_NEIGHBOR_PCT},
            {6u, 1, KAC_FORM_SEP, KAC_LAG_WHOLE, KAC_PROBE_CAND, 0, KAC_SF_NEIGHBOR_PCT},
            {5u, 1, 8, KAC_LAG_WHOLE, 8u, 0, KAC_SF_NEIGHBOR_PCT},
            {4u, 1, 4, 4u, 8u, 0, KAC_SF_NEIGHBOR_PCT},
            {3u, 1, 2, 2u, 7u, 0, KAC_SF_NEIGHBOR_PCT},
            {2u, 1, 1, 1u, 6u, 0, KAC_SF_NEIGHBOR_PCT},
            {0u, 1, KAC_FORM_NONE, KAC_LAG_NONE, 6u, 0, KAC_SF_NEIGHBOR_PCT},
            {0u, 1, KAC_FORM_NONE, KAC_LAG_NONE, 5u, 0, KAC_SF_NEIGHBOR_PCT},
            {0u, 1, KAC_FORM_NONE, KAC_LAG_NONE, 4u, 0, KAC_SF_NEIGHBOR_PCT},
            {0u, 1, KAC_FORM_NONE, KAC_LAG_NONE, 0u, 1, KAC_SF_NEIGHBOR_PCT},
            {10u, 0, KAC_FORM_SEP, KAC_LAG_WHOLE, 12u, 0, 50u},
            {12u, 0, KAC_FORM_SEP, KAC_LAG_WHOLE, 16u, 0, 100u},
        };
        unsigned s;

        if (g->brute_level == 1u)
            s = KAC_QUALITY_MAX + 1u;
        else if (g->brute_level == 2u)
            s = KAC_QUALITY_MAX + 2u;
        else
            s = (g->quality >= 0 && g->quality <= KAC_QUALITY_MAX) ? (unsigned)g->quality : 0u;

        g->beam_w       = lv[s].w;
        g->probe_cand   = lv[s].cand;
        g->est_measure  = lv[s].est;
        g->form         = lv[s].form;
        g->beam_lag     = lv[s].lag;
        g->plain        = lv[s].plain;
        g->neighbor_pct = lv[s].neighbor;
    }
    if (g->vbr_mode == KAC_VBR_ABR)
        g->vbr_n = 0; /* ABR: bytes added above aim-selected tiers, held as credit */
    g->state = KAC_STATE_READY;
    return 0;
}

static size_t preamble_bytes(const kac_t *g)
{
    size_t n = KAC_HDR_SIZE;
    if (g->init_snap_valid)
        n += kac_snapset_bytes(g->channels);
    if (g->loop_end > g->loop_start)
        n += kac_snapset_bytes(g->channels);
    return n;
}

/* Seek index entries a file of the samples fed so far carries: one per
 * IndexStride samples, a final partial stride still counted. */
static uint32_t index_entries(const kac_t *restrict g)
{
    if (g->stride == 0u || g->total_in == 0u)
        return 0u;
    return (g->total_in - 1u) / g->stride + 1u;
}

size_t kac_encode_bufsize(const kac_t *restrict g, uint32_t frames)
{
    size_t bound, span, blocks, nsl, chunk;

    if (!g || g->n == 0)
        return 0; /* not configured yet: there is no slice size to bound */
    /* One call carries over at most one chunk minus a sample. A chunk of L
     * samples costs one tier byte plus ceil(L/n) slices at the narrowest tier,
     * and a stream chunk may be shorter than the file grid. */
    chunk  = g->chunk_samples ? g->chunk_samples : kac_block_for_rate((unsigned)g->samplerate);
    span   = (size_t)frames + chunk;
    blocks = (span + chunk - 1u) / chunk + 1u;
    nsl    = span / kac_narrowest_n() + blocks;
    bound  = blocks + nsl * KAC_SLICE_SIZE * (size_t)g->channels +
            (size_t)KAC_SLICE_SIZE * (size_t)g->channels;
    if (!g->stream)
        bound += preamble_bytes(g);
    /* The flush emits the seek index as well as the tail block, so one bound
     * covers both. IndexStride >= the file block (Section 3.1), which keeps the
     * sum inside size_t for any accepted file. */
    if (g->stride != 0 && frames > 0) {
        uint64_t entries = ((uint64_t)frames - 1u) / g->stride + 1u;
        bound += (size_t)(entries * 4u);
        bound += (size_t)(entries * (uint64_t)kac_snapset_bytes(g->channels));
    }
    return bound;
}

static inline unsigned nearest_level(const int16_t *restrict dq, unsigned np, int32_t a,
                                     int32_t base, int32_t step, uint32_t recip, int32_t half);

/* The two levels nearest to `ev`, their indices, and the nearest distance.
 * Once the nearest magnitude is known, the second is either the other sign of
 * that magnitude or a same-sign neighbour; the candidates run in index order,
 * so a tie still goes to the smaller index. */
static void nearest_two(const int16_t *restrict dq, unsigned nq, int32_t ev, int32_t base,
                        int32_t step, uint32_t recip, int32_t half, unsigned *restrict n1,
                        unsigned *restrict n2, int32_t *restrict d1)
{
    int32_t  e1 = -1, e2 = -1;
    int32_t  ae = ev < 0 ? -ev : ev;
    unsigned b1 = 0, b2 = 0, np = nq >> 1u, q;

    if (np <= 2u) {
        for (q = 0; q < nq; q++) {
            int32_t er = ev - dq[q];

            if (er < 0)
                er = -er;
            if (e1 < 0 || er < e1) {
                e2 = e1;
                b2 = b1;
                e1 = er;
                b1 = q;
            } else if (e2 < 0 || er < e2) {
                e2 = er;
                b2 = q;
            }
        }
    } else {
        unsigned j = nearest_level(dq, np, ae, base, step, recip, half);
        unsigned sign = ev < 0 ? 1u : 0u;
        int32_t  mj = dq[2u * j];
        int32_t  ecur = ae - mj;

        if (ecur < 0)
            ecur = -ecur;
        b1 = 2u * j + sign;
        e1 = ecur;
        e2 = -1;
        if (j == 0u) {
            /* No previous magnitude: the other sign competes with the next
             * magnitude for second place. */
            int32_t eop = ae + mj;
            int32_t enx = (int32_t)dq[2] - ae;

            if (enx < 0)
                enx = -enx;
            if (eop <= enx) {
                b2 = b1 ^ 1u;
                e2 = eop;
            } else {
                b2 = 2u + sign;
                e2 = enx;
            }
        } else {
            int32_t epr = ae - (int32_t)dq[2u * (j - 1u)];

            if (epr < 0)
                epr = -epr;
            b2 = 2u * (j - 1u) + sign;
            e2 = epr;
            if (j + 1u < np) {
                int32_t enx = (int32_t)dq[2u * (j + 1u)] - ae;

                if (enx < 0)
                    enx = -enx;
                /* The previous neighbour was evaluated first, so it wins a
                 * tie with the next one. The opposite sign cannot beat it. */
                if (enx < epr) {
                    b2 = 2u * (j + 1u) + sign;
                    e2 = enx;
                }
            }
        }
    }
    *n1 = b1;
    *n2 = b2;
    *d1 = e1 < 0 ? 0 : e1;
}

/* What one slice pass measured: error, reported counters, and the loop-point
 * snapshots (the cross one only on a chain that carries it). count_slice leaves
 * sse zero because the search already summed it. */
typedef struct {
    int64_t  sse;
    uint32_t clip;
    uint64_t wlim;
    uint64_t pred_over;
    kac_snap snap;
    kac_xsnap xsnap;
    int      got_snap;
    int      got_x;
    int      report;
} kac_slice_stat;

/* How a chain's step runs and one chain's state live in kac_internal.h:
 * kac_ctx and kac_est. */

/* The prediction the decoder's kernels compute: own and cross taps in one
 * accumulator, one shift. Two separate shifts would differ in the last bit and
 * make the encoder's reconstruction drift from the decoder's. */
static inline int32_t kac_est_pred(const kac_est *restrict s, const kac_ctx *restrict x)
{
    int64_t  acc = 0;
    unsigned k, first = KAC_TAPS - x->order;

    for (k = first; k < KAC_TAPS; k++)
        acc += (int64_t)s->c.w[k] * (int64_t)s->c.h[k];
    if (x->xon)
        for (k = 0; k < KAC_XTAPS; k++)
            acc += (int64_t)s->x.w[k] * (int64_t)s->x.h[k];
    return (int32_t)(acc >> KAC_PRED_SHIFT);
}

/* One sample of a search chain: prediction in, reconstruction out. The cross
 * history takes the left level of this sample when the chain carries one. */
static inline int32_t kac_est_step(kac_est *restrict s, const kac_ctx *restrict x, int32_t pred,
                                   int32_t residual, int32_t llevel)
{
    int32_t out = kac_clamp16(pred + residual);

    kac_own_adapt(&s->c, x->order, residual);
    if (x->xpush) {
        if (x->xon)
            kac_x_adapt(&s->x, residual);
        kac_xch_push(&s->x, llevel);
    }
    kac_ch_push(&s->c, out);
    return out;
}

/* The per sample part of the counters, so the greedy coder and the replay
 * after the search count the same things the same way. */
static inline void kac_stat_step(const kac_est *restrict s, int32_t out,
                                 kac_slice_stat *restrict st)
{
    unsigned k;

    if (!st->report)
        return;
    if (out == 32767 || out == -32768)
        st->clip++;
    for (k = 0; k < KAC_TAPS; k++)
        if (s->c.w[k] == KAC_W_LIM || s->c.w[k] == -KAC_W_LIM) {
            st->wlim++;
            break;
        }
}

/* The snapshot at one sample: the loop point is a sample and not a slice
 * boundary, so it is taken here rather than once per slice. */
static inline void kac_stat_snap(const kac_est *restrict s, unsigned mode, int with_x,
                                 kac_slice_stat *restrict st)
{
    unsigned k;

    for (k = 0; k < KAC_TAPS; k++) {
        st->snap.h[k] = s->c.h[k];
        st->snap.w[k] = s->c.w[k];
    }
    st->snap.mode = (uint8_t)mode;
    st->got_snap  = 1;
    if (with_x) {
        for (k = 0; k < KAC_XTAPS; k++) {
            st->xsnap.h[k] = s->x.h[k];
            st->xsnap.w[k] = s->x.w[k];
        }
        st->got_x = 1;
    }
}

/* Replay kept symbols through the decoder step to count counters and take the
 * loop-point snapshot. The beam does not count while searching; the attempt
 * that wins replays once, in search_beam(). */
static void count_slice(const kac_est *restrict e0, const kac_ctx *restrict cx,
                        const int16_t *restrict dq, const int16_t *restrict llev,
                        const unsigned char *restrict qrs, unsigned len, int cap_rel,
                        kac_slice_stat *restrict st)
{
    kac_est  e = *e0;
    unsigned i;
    int      with_x = cx->xpush;

    st->sse       = 0;
    st->clip      = 0;
    st->wlim      = 0;
    st->pred_over = 0;
    st->got_snap  = 0;
    st->got_x     = 0;
    for (i = 0; i < len; i++) {
        int32_t pred;
        int32_t s;
        int32_t ll = (llev != NULL) ? llev[i] : 0;

        if ((int)i == cap_rel)
            kac_stat_snap(&e, cx->mode, with_x, st);
        pred = kac_est_pred(&e, cx);
        if (st->report && (pred > 32767 || pred < -32768))
            st->pred_over++;
        s = kac_est_step(&e, cx, pred, dq[qrs[i]], ll);
        kac_stat_step(&e, s, st);
    }
}

/* The interior of a scalefactor row: magnitudes form an arithmetic progression
 * from `base` in steps of `step`, and `recip` divides by that step. A row with
 * two interior levels or fewer is compared endpoint by endpoint and needs none
 * of it. Four passes read rows this way, so the arithmetic lives in one place. */
static void row_params(const int16_t *restrict dq, unsigned nq, int32_t *restrict step,
                       int32_t *restrict base, int32_t *restrict half, uint32_t *restrict recip)
{
    if (nq <= 4u) {
        *step  = 0;
        *base  = 0;
        *half  = 0;
        *recip = 0u;
        return;
    }
    *step  = (int32_t)dq[4] - dq[2];
    *base  = (int32_t)dq[2] - *step;
    *half  = (*step - 1) / 2;
    *recip = 0xFFFFFFFFu / (uint32_t)*step + 1u;
}

/* Weight saturation, unchanged in shape: the encoder's searches and the
 * decoder's kernels both call kac_own_adapt/kac_est_step now, so there is no
 * separate step helper here. */

/* Bounded search along the residual path of one slice at the scalefactor the
 * greedy pass chose. Each sample extends every path into its two nearest levels;
 * the `width` least-error paths survive. Codes come from the trace, `end_out` is
 * the best path's state, and the caller keeps its greedy result unless this
 * returns less error. */
static int64_t refine_slice(const kac_est *restrict e0, const kac_ctx *restrict cx,
                            const int16_t *restrict llev, const int16_t *restrict x, unsigned len,
                            unsigned width, unsigned lag, const int16_t *restrict dq, unsigned w,
                            int64_t sse_cap, unsigned char *restrict qrs, kac_est *restrict end_out)
{
    const unsigned nq = 1u << w;
    int32_t        step, base, half;
    uint32_t       recip;
    kac_est        bp[KAC_BEAM_WIDTH], np[KAC_BEAM_WIDTH];
    int64_t        bs[KAC_BEAM_WIDTH], ns[KAC_BEAM_WIDTH];
    unsigned       bn[KAC_BEAM_WIDTH], nn[KAC_BEAM_WIDTH];
    unsigned char  cp[KAC_BEAM_WIDTH], cs[KAC_BEAM_WIDTH];
    int16_t        cr[KAC_BEAM_WIDTH];
    int32_t        pp[KAC_BEAM_WIDTH];
    /* Parent indices stay below KAC_BEAM_NODES (1441), so 16 bits hold them. */
    uint16_t      trp[KAC_BEAM_NODES];
    unsigned char trs[KAC_BEAM_NODES];
    unsigned      npath = 1u, tn = 1u, p, w2, i;

    row_params(dq, nq, &step, &base, &half, &recip);
    bp[0]  = *e0;
    bs[0]  = 0;
    bn[0]  = 0;
    trp[0] = 0u;
    trs[0] = 0u;
    for (i = 0; i < len; i++) {
        unsigned ncand = 0u;
        int32_t  ll    = (llev != NULL) ? llev[i] : 0;

        for (p = 0; p < npath; p++) {
            int32_t  pred;
            int32_t  ev;
            int32_t  e1   = 0;
            unsigned n1 = 0u, n2 = 0u, nbr = 2u, c;

            /* bs is ascending and future error is nonnegative. Once width
             * candidates are kept, a parent whose own error already reaches
             * the worst kept one cannot enter the next frontier, and neither
             * can any later parent. */
            if (bs[p] >= sse_cap || (ncand == width && bs[p] >= ns[width - 1u]))
                break;
            pred = kac_est_pred(&bp[p], cx);
            pp[p] = pred;
            ev    = (int32_t)x[i] - pred;
            nearest_two(dq, nq, ev, base, step, recip, half, &n1, &n2, &e1);
            /* Both levels are carried unless the nearest one is exact: there is
             * nothing for the second to improve on then. */
            if (e1 == 0)
                nbr = 1u;
            for (w2 = 0u; w2 < nbr; w2++) {
                unsigned sym = w2 ? n2 : n1;
                int32_t  rec = kac_clamp16(pred + dq[sym]);
                int32_t  de  = (int32_t)x[i] - rec;
                int64_t  nsse = bs[p] + (int64_t)de * de;

                if (nsse >= sse_cap || (ncand == width && nsse >= ns[width - 1u]))
                    continue;
                c = (ncand < width) ? ncand : width - 1u;
                while (c > 0u && ns[c - 1u] > nsse) {
                    ns[c] = ns[c - 1u];
                    cp[c] = cp[c - 1u];
                    cs[c] = cs[c - 1u];
                    cr[c] = cr[c - 1u];
                    c--;
                }
                ns[c] = nsse;
                cp[c] = (unsigned char)p;
                cs[c] = (unsigned char)sym;
                cr[c] = (int16_t)dq[sym];
                if (ncand < width)
                    ncand++;
            }
        }
        if (ncand == 0u)
            return -1;
        npath = ncand;
        /* A lag drops every path but the best, so the ones after it re-widen
         * from one: less lookahead, and fewer states to carry. */
        if (lag != 0u && (i + 1u) % lag == 0u)
            npath = 1u;
        /* Only the states that reach the frontier pay for the weight update. */
        for (p = 0u; p < npath; p++) {
            kac_est nx = bp[cp[p]];

            kac_est_step(&nx, cx, pp[cp[p]], cr[p], ll);
            np[p]   = nx;
            nn[p]   = tn;
            trp[tn] = bn[cp[p]];
            trs[tn] = cs[p];
            tn++;
        }
        memcpy(bp, np, (size_t)npath * sizeof bp[0]);
        memcpy(bs, ns, (size_t)npath * sizeof bs[0]);
        memcpy(bn, nn, (size_t)npath * sizeof bn[0]);
    }
    {
        unsigned nd = bn[0];

        for (i = len; i > 0u; i--) {
            qrs[i - 1u] = trs[nd];
            nd          = trp[nd];
        }
    }
    *end_out = bp[0];
    return bs[0];
}

/* Nearest magnitude index in one scalefactor row. Interior magnitudes form an
 * arithmetic progression, so rounding (a - base) / step with a 32-bit
 * reciprocal lands on the nearest interior index; the two endpoints are
 * compared separately. Ties go to the lower index. */
static inline unsigned nearest_level(const int16_t *restrict dq, unsigned np, int32_t a,
                                     int32_t base, int32_t step, uint32_t recip, int32_t half)
{
    int32_t  j, d, bd;
    unsigned best;

    if (a <= dq[0])
        return 0u;
    if (a >= dq[2u * (np - 1u)])
        return np - 1u;
    if (np <= 2u)
        return (a - dq[0] <= dq[2] - a) ? 0u : 1u;
    j = (int32_t)(((int64_t)(a - base + half) * recip) >> 32);
    if (j < 1)
        j = 1;
    else if (j > (int32_t)np - 2)
        j = (int32_t)np - 2;
    best = 0u;
    bd   = a - dq[0];
    d    = a - (base + step * j);
    if (d < 0)
        d = -d;
    if (d < bd) {
        bd   = d;
        best = (unsigned)j;
    }
    d = dq[2u * (np - 1u)] - a;
    if (d < bd)
        best = np - 1u;
    return best;
}

/* One scalefactor candidate over a whole slice. Returns 1 when the running
 * error exceeds sse_cap, in which case the candidate cannot win. */
static int trial_slice(kac_est *restrict e, const kac_ctx *restrict cx, const int16_t *restrict llev,
                       const int16_t *restrict x, unsigned len, const int16_t *restrict dq, unsigned w,
                       int cap_rel, int64_t sse_cap, unsigned char *restrict qrs,
                       kac_slice_stat *restrict st)
{
    const unsigned nq = 1u << w;
    const unsigned np = nq >> 1u;
    int32_t        step, base, half;
    uint32_t       recip = 0u;
    unsigned       i;
    int            with_x = cx->xpush;

    row_params(dq, nq, &step, &base, &half, &recip);

    st->sse       = 0;
    st->clip      = 0;
    st->wlim      = 0;
    st->pred_over = 0;
    st->got_snap  = 0;
    st->got_x     = 0;
    for (i = 0; i < len; i++) {
        int32_t  pred, s;
        int64_t  ev;
        int32_t  a;
        unsigned j, best;
        int32_t  ll = (llev != NULL) ? llev[i] : 0;

        if ((int)i == cap_rel)
            kac_stat_snap(e, cx->mode, with_x, st);
        pred = kac_est_pred(e, cx);
        if (st->report && (pred > 32767 || pred < -32768))
            st->pred_over++;
        ev   = (int64_t)x[i] - (int64_t)pred;
        a    = (int32_t)(ev < 0 ? -ev : ev);
        j    = nearest_level(dq, np, a, base, step, recip, half);
        best = 2u * j + (ev < 0 ? 1u : 0u);

        {
            int32_t rv = dq[best];
            int64_t de;

            s  = kac_clamp16(pred + rv);
            de = (int64_t)x[i] - s;
            st->sse += de * de;
            if (st->sse > sse_cap)
                break;
            kac_est_step(e, cx, pred, rv, ll);
            kac_stat_step(e, s, st);
        }
        qrs[i] = (unsigned char)best;
    }
    return (i < len);
}

/* Envelope of |x - pred| read at `points` evenly spread positions. The whole
 * slice is walked because filter state depends on earlier samples. The probe
 * feeds back the unquantised residual, so it does not depend on earlier
 * candidates; the envelope starts at 1 because an exact match needs one level. */
static int32_t probe_slice(const kac_est *restrict e0, const kac_ctx *restrict cx,
                           const int16_t *restrict llev, const int16_t *restrict x, unsigned len,
                           unsigned points)
{
    kac_est  t = *e0;
    int32_t  m = 1;
    unsigned i;

    if (points > len)
        points = len;
    for (i = 0; i < len; i++) {
        int32_t pred = kac_est_pred(&t, cx);
        int32_t d    = (int32_t)x[i] - pred;
        int32_t a    = d < 0 ? -d : d;
        int32_t ll   = (llev != NULL) ? llev[i] : 0;

        if ((i * points) % len < points && a > m)
            m = a;
        kac_est_step(&t, cx, pred, d, ll);
    }
    return m;
}

/* Both channels have the same length and probe positions, and their predictor
 * chains are independent, so one walk advances both. Only the left/right form
 * probes two chains; the coded form is measured after the split. */
static void probe_slice2(const kac_est *restrict e0a, const kac_est *restrict e0b
,
                         const kac_ctx *restrict cx, const int16_t *restrict xa,
                         const int16_t *restrict xb, unsigned len, unsigned points,
                         int32_t *restrict ma, int32_t *restrict mb)
{
    kac_est  ta = *e0a, tb = *e0b;
    int32_t  a0 = 1, b0 = 1;
    unsigned i;

    if (points > len)
        points = len;
    for (i = 0; i < len; i++) {
        int32_t pa = kac_est_pred(&ta, cx);
        int32_t pb = kac_est_pred(&tb, cx);
        int32_t da = (int32_t)xa[i] - pa;
        int32_t db = (int32_t)xb[i] - pb;
        int32_t aa = da < 0 ? -da : da;
        int32_t ab = db < 0 ? -db : db;

        if ((i * points) % len < points) {
            if (aa > a0)
                a0 = aa;
            if (ab > b0)
                b0 = ab;
        }
        kac_est_step(&ta, cx, pa, da, 0);
        kac_est_step(&tb, cx, pb, db, 0);
    }
    *ma = a0;
    *mb = b0;
}

static unsigned make_sf_order(const kac_t *g, int32_t probe_m, unsigned char *order)
{
    int s0 = 0, k, cnt = 0;
    while (s0 < 15 && g->rowmax[(unsigned)g->cur_tier - 1u][s0] < probe_m)
        s0++;
    order[cnt++] = (unsigned char)s0;
    if (g->probe_cand == 4u) {
        /* Four-shot: the two one-row neighbours follow in frequency order, and
         * the two-row slot goes to the side low tiers use: below T3 nearly all
         * of the few +-2 winners are on the low side. */
        int      side = (g->cur_tier <= KAC_TIER_MIN + 1) ? -2 : 2;
        int      extra[3];
        unsigned a;

        extra[0] = s0 - 1;
        extra[1] = s0 + 1;
        extra[2] = s0 + side;
        for (a = 0; a < 3u; a++) {
            int v = extra[a];

            if (v < 0)
                v = 0;
            if (v > 15)
                v = 15;
            for (k = 0; k < cnt; k++)
                if ((int)order[k] == v)
                    break;
            if (k == cnt && cnt < (int)g->probe_cand)
                order[cnt++] = (unsigned char)v;
        }
    }
    /* Walk outward from the estimate. The count is fixed so every slice costs
     * the same search, even when one side runs out. */
    for (k = 1; cnt < (int)g->probe_cand; k++) {
        int added = 0;
        int v;

        /* The lower row wins far more often than the higher one, so it is
         * tried first; a winner tightens the cap for everything after it. */
        v = s0 - k;
        if (v >= 0) {
            unsigned q;

            added = 1;
            for (q = 0; q < (unsigned)cnt; q++)
                if ((int)order[q] == v)
                    break;
            if (q == (unsigned)cnt && cnt < (int)g->probe_cand)
                order[cnt++] = (unsigned char)v;
        }
        v = s0 + k;
        if (v <= 15) {
            unsigned q;

            added = 1;
            for (q = 0; q < (unsigned)cnt; q++)
                if ((int)order[q] == v)
                    break;
            if (q == (unsigned)cnt && cnt < (int)g->probe_cand)
                order[cnt++] = (unsigned char)v;
        }
        if (!added)
            break;
    }
    return (unsigned)cnt;
}

/* scalefactor occupies bits 63..60, then n residuals of w bits, high first:
 * 4 + n*w <= 64, so residual i sits at 60 - w*(i+1) and the bits below the last
 * index, if the tier has any, are left zero here. */
static void pack_slice(uint8_t *restrict p, unsigned sf, const unsigned char *restrict qrs,
                       unsigned w, unsigned n)
{
    uint64_t v = (uint64_t)sf << 60;
    unsigned i;
    for (i = 0; i < n; i++)
        v |= (uint64_t)qrs[i] << (60u - w * (i + 1u));
    kac_put64(p, v);
}

/* The index point at this position, if any. Its offset and snapshot are written
 * by different functions, so the position derivation lives here once. */
static int index_point_at(const kac_t *restrict g, uint32_t pos, uint32_t *restrict k)
{
    if (g->stride == 0 || pos % g->stride != 0)
        return 0;
    *k = pos / g->stride;
    return 1;
}

/* Write the snapshot record set for an index point: every channel's record,
 * then the pair's cross record. An index point is a chunk boundary, so the
 * state here already carries that chunk's boundary rules. */
static int index_snap_block(kac_t *restrict g)
{
    uint32_t k;
    size_t   rec, need, ssz = kac_snapset_bytes(g->channels);
    unsigned c, mode = kac_mode_pack(g->order, g->xmode, g->blk_ms);

    if (!index_point_at(g, g->pos, &k))
        return 0;
    need = ((size_t)k + 1u) * ssz;
    if (!g->index_store || need > g->index_store_bytes)
        return KAC_E_INDEX;
    rec = (size_t)k * ssz;
    for (c = 0; c < (unsigned)g->channels; c++)
        kac_snap_store(g->index_store + rec + (size_t)c * KAC_SNAP_SIZE, &g->ch[c], mode);
    if (g->channels == KAC_MAX_CHANNELS)
        kac_xsnap_store(g->index_store + rec + (size_t)g->channels * KAC_SNAP_SIZE, g->x.h, g->x.w,
                        !g->blk_ms, g->xmode && !g->blk_ms);
    return 0;
}

/* What one channel's searches settled on for a slice. Both searches fill it, so
 * the commit writes back one result. The exit state carries the cross state
 * too, because both chains adapt. */
typedef struct {
    int64_t       sse;
    unsigned      sf;
    uint32_t      clip;
    uint64_t      wlim;
    uint64_t      pred_over;
    kac_est       end;
    kac_snap      snap;
    kac_xsnap     xsnap;
    int           got_snap;
    int           got_x;
    unsigned char qrs[64];
} kac_slice_best;

/* Counters and the loop snapshot belong to the emitted slice only. The trial
 * passes carry error alone; the winner replays once, after the last candidate
 * is known. */
static void replay_best(kac_t *restrict g, unsigned c, unsigned len, int cap_rel,
                        const kac_est *restrict e0, const int16_t *restrict llev,
                        kac_slice_best *restrict best)
{
    kac_slice_stat st;

    if (best->sse < 0 || (!g->report && cap_rel < 0))
        return;
    st.report = g->report;
    count_slice(e0, &g->ctx[c], g->dqt + ((size_t)best->sf << g->w), llev, best->qrs, len, cap_rel, &st);
    best->clip      = st.clip;
    best->wlim      = st.wlim;
    best->pred_over = st.pred_over;
    if (st.got_snap) {
        best->snap     = st.snap;
        best->got_snap = 1;
    }
    if (st.got_x) {
        best->xsnap = st.xsnap;
        best->got_x = 1;
    }
}

/* Try each proposed scalefactor over the whole slice, pruning candidates that
 * cannot beat the running winner. A pruned candidate leaves -1 in cand_sse. The
 * local qrs keeps a partial candidate from overwriting the winner's symbols. */
static void search_sf_order(kac_t *restrict g, unsigned c, const kac_est *restrict e0,
                            const int16_t *restrict llev, const int16_t *restrict x, unsigned len,
                            int cap_rel, const unsigned char *restrict order, unsigned cnt,
                            int64_t *restrict cand_sse, kac_slice_best *restrict best)
{
    unsigned char qrs[64];
    unsigned      i;
    int           defer_stats = cnt > 1u;

    best->sse = -1;
    for (i = 0; i < sizeof qrs; i++)
        qrs[i] = 0;
    for (i = 0; i < cnt; i++) {
        unsigned       sf = order[i];
        kac_est        t  = *e0;
        kac_slice_stat cand;
        int64_t        cap_sse = (best->sse < 0) ? ((int64_t)1 << 62) : best->sse;
        const int16_t *dqt     = g->dqt + ((size_t)sf << g->w);
        unsigned       j;

        cand.report = defer_stats ? 0 : g->report;
        if (trial_slice(&t, &g->ctx[c], llev, x, len, dqt, g->w, cap_rel, cap_sse, qrs, &cand))
            continue;
        cand_sse[i] = cand.sse;
        if (best->sse < 0 || cand.sse < best->sse) {
            best->sse       = cand.sse;
            best->sf        = sf;
            best->end       = t;
            if (!defer_stats) {
                best->clip      = cand.clip;
                best->wlim      = cand.wlim;
                best->pred_over = cand.pred_over;
                if (cand.got_snap) {
                    best->snap     = cand.snap;
                    best->got_snap = 1;
                }
                if (cand.got_x) {
                    best->xsnap = cand.xsnap;
                    best->got_x = 1;
                }
            }
            for (j = 0; j < sizeof best->qrs; j++)
                best->qrs[j] = qrs[j];
        }
    }
    if (defer_stats)
        replay_best(g, c, len, cap_rel, e0, llev, best);
}

/* Refine the winning scalefactor and, if one is within neighbor_pct, a runner-up
 * that could overturn it. Only candidates that ran are considered. A result can
 * only replace the greedy symbols with less error; if every path is pruned, the
 * greedy symbols stand. */
static void search_beam(kac_t *restrict g, unsigned c, const kac_est *restrict e0,
                        const int16_t *restrict llev, const int16_t *restrict x, unsigned len,
                        int cap_rel, const unsigned char *restrict order, unsigned cnt,
                        const int64_t *restrict cand_sse, kac_slice_best *restrict best)
{
    unsigned char qrs[64];
    unsigned      try_sf[2];
    unsigned      ntry = 1, q2, t2;

    if (g->beam_w == 0u)
        return;
    try_sf[0] = best->sf;
    for (q2 = 0; q2 < cnt; q2++) {
        if (order[q2] == best->sf || cand_sse[q2] < 0)
            continue;
        if (cand_sse[q2] * 100 <= best->sse * (100 + (int64_t)g->neighbor_pct)) {
            try_sf[1] = order[q2];
            ntry      = 2;
            break;
        }
    }
    for (t2 = 0; t2 < ntry; t2++) {
        kac_est        rend;
        kac_slice_stat r;
        int64_t        rsse;
        unsigned       j;

        for (j = 0; j < sizeof qrs; j++)
            qrs[j] = 0; /* a padded tail slice stays byte stable */
        rsse = refine_slice(e0, &g->ctx[c], llev, x, len, g->beam_w, g->beam_lag,
                            g->dqt + ((size_t)try_sf[t2] << g->w), g->w, best->sse, qrs, &rend);
        if (rsse >= 0 && rsse < best->sse) {
            /* The counters and the loop snapshot belong to the attempt that
             * wins, so only it replays the slice. */
            r.report = g->report;
            count_slice(e0, &g->ctx[c], g->dqt + ((size_t)try_sf[t2] << g->w), llev, qrs, len, cap_rel,
                        &r);
            best->sse       = rsse;
            best->sf        = try_sf[t2];
            best->end       = rend;
            best->clip      = r.clip;
            best->wlim      = r.wlim;
            best->pred_over = r.pred_over;
            if (r.got_snap) {
                best->snap     = r.snap;
                best->got_snap = 1;
            }
            if (r.got_x) {
                best->xsnap = r.xsnap;
                best->got_x = 1;
            }
            for (j = 0; j < sizeof best->qrs; j++)
                best->qrs[j] = qrs[j];
        }
    }
}

static void best_reset(kac_slice_best *restrict b)
{
    unsigned i;

    b->sse       = -1;
    b->sf        = 0;
    b->end       = (kac_est){{{0}, {0}}, {{0}, {0}}}; /* defined even if no candidate wins */
    b->clip      = 0;
    b->wlim      = 0;
    b->pred_over = 0;
    b->got_snap  = 0;
    b->got_x     = 0;
    for (i = 0; i < sizeof b->qrs; i++)
        b->qrs[i] = 0;
}

/* One channel's share of a slice: its exit state, the counters it contributed,
 * and its loop snapshots. The channels are independent chains, so a slice can be
 * coded on two threads and the shares merged afterwards; the merge is the only
 * step that touches the handle's shared counters, and it runs in channel order. */
typedef struct {
    kac_est  end;
    int64_t  sse;
    uint32_t clip;
    uint64_t wlim;
    uint64_t pred_over;
    kac_snap snap;
    kac_xsnap xsnap;
    int      got_snap;
    int      got_x;
} kac_chan_share;

/* One channel's running totals over a coded chunk, without its state. */
typedef struct {
    int64_t  sse;
    uint32_t clip;
    uint64_t wlim, pred_over;
} kac_chan_tot;

/* Commit one channel's search result: the share the caller merges into the
 * handle, the left levels the right channel's cross term reads, the
 * reconstruction a mid/side measurement needs, and the packed slice. Nothing
 * shared is written here, so two channels can run at once. */
static void channel_commit(kac_t *restrict g, unsigned c, const kac_slice_best *restrict best,
                           const kac_est *restrict e0, const int16_t *restrict llev, unsigned base,
                           unsigned len, int recon, uint8_t *restrict out,
                           kac_chan_share *restrict sh)
{
    unsigned j;

    sh->end       = best->end;
    sh->sse       = best->sse;
    sh->clip      = best->clip;
    sh->wlim      = best->wlim;
    sh->pred_over = best->pred_over;
    sh->got_snap  = best->got_snap;
    sh->got_x     = best->got_x;
    if (best->got_snap)
        sh->snap = best->snap;
    if (best->got_x)
        sh->xsnap = best->xsnap;
    if (c == 0 && g->channels == KAC_MAX_CHANNELS && !g->blk_ms) {
        /* The right channel's cross term predicts from these levels. */
        const int16_t *dq = g->dqt + ((size_t)best->sf << g->w);

        for (j = 0; j < len; j++)
            g->xlev[base + j] = dq[best->qrs[j]];
    }
    if (recon) {
        const int16_t *dq = g->dqt + ((size_t)best->sf << g->w);
        kac_est        e  = *e0;

        for (j = 0; j < len; j++) {
            int32_t ll = (llev != NULL) ? llev[j] : 0;
            int32_t pr = kac_est_pred(&e, &g->ctx[c]);

            g->sbuf[c][base + j] = (int16_t)kac_est_step(&e, &g->ctx[c], pr, dq[best->qrs[j]], ll);
        }
    }
    pack_slice(out, best->sf, best->qrs, g->w, g->n);
}

/* Merge one channel's share into the handle. Called in channel order, so the
 * totals and the loop snapshots are those of the serial channel loop. */
static void channel_merge(kac_t *restrict g, unsigned c, const kac_chan_share *restrict sh)
{
    g->ch[c] = sh->end.c;
    if (c == 1u && g->channels == KAC_MAX_CHANNELS)
        g->x = sh->end.x;
    g->sse += sh->sse;
    g->clip += sh->clip;
    g->w_limit += sh->wlim;
    g->pred_over += sh->pred_over;
    if (sh->got_snap) {
        g->loop_snap[c] = sh->snap;
        if (c + 1u == (unsigned)g->channels)
            g->loop_snap_valid = 1;
    }
    if (sh->got_x) {
        g->loop_xsnap = sh->xsnap;
        g->loop_xvalid = 1;
    }
}

/* One channel of a slice: the two searches, the state they leave behind, the
 * reconstruction the decoder will produce where the block's form is mid and
 * side, and the symbols packed into the channel's 8 bytes. `st` is the chain's
 * entry state and is left holding its exit state. */
static void code_channel(kac_t *restrict g, unsigned c, kac_est *restrict st,
                         const int16_t *restrict llev, unsigned base, unsigned len, int cap_rel,
                         int recon, uint8_t *restrict out, kac_chan_share *restrict sh)
{
    const int16_t *x = g->sbuf[c] + base;
    /* The ordering holds the level's own candidate count, at most
     * KAC_PROBE_CAND, and a slice at most 60 samples; both arrays below are
     * sized past what they take. */
    unsigned char  order[16];
    int64_t        cand_sse[16];
    kac_est        e0 = *st; /* the slice's entry state, for the write-back */
    kac_slice_best best;
    unsigned       i, cnt;

    best_reset(&best);
    for (i = 0; i < sizeof cand_sse / sizeof cand_sse[0]; i++)
        cand_sse[i] = -1;

    cnt = make_sf_order(g, probe_slice(&e0, &g->ctx[c], llev, x, len, KAC_PROBE_POINTS), order);
    search_sf_order(g, c, &e0, llev, x, len, cap_rel, order, cnt, cand_sse, &best);
    search_beam(g, c, &e0, llev, x, len, cap_rel, order, cnt, cand_sse, &best);
    channel_commit(g, c, &best, &e0, llev, base, len, recon, out, sh);
    *st = sh->end;
}

/* One channel of a slice with no search: the row the residual envelope names,
 * then the nearest level at every sample through the decoder's own step. This
 * is the encoder reduced to the shape a differential coder has -- predict,
 * quantise the residual, carry the reconstruction -- with the row standing in
 * for the step size. The row is signalled rather than adapted, so unlike a
 * classic coder's step it need not follow from the previous sample. */
static void code_channel_plain(kac_t *restrict g, unsigned c, kac_est *restrict st,
                               const int16_t *restrict llev, unsigned base, unsigned len,
                               int cap_rel, int recon, uint8_t *restrict out,
                               kac_chan_share *restrict sh)
{
    const int16_t *x  = g->sbuf[c] + base;
    kac_est        e0 = *st;
    kac_est        t  = e0;
    kac_slice_stat stt;
    kac_slice_best best;
    unsigned char  qrs[64];
    unsigned       sf, i;
    int32_t        env = probe_slice(&e0, &g->ctx[c], llev, x, len, KAC_PROBE_POINTS);
    const int16_t *dq;

    sf = 0;
    while (sf < 15 && g->rowmax[(unsigned)g->cur_tier - 1u][sf] < env)
        sf++;
    /* A padded tail slice stays byte stable. */
    for (i = 0; i < sizeof qrs; i++)
        qrs[i] = 0;
    dq        = g->dqt + ((size_t)sf << g->w);
    stt.report = g->report;
    trial_slice(&t, &g->ctx[c], llev, x, len, dq, g->w, cap_rel, (int64_t)1 << 62, qrs, &stt);

    best_reset(&best);
    best.sse       = stt.sse;
    best.sf        = sf;
    best.end       = t;
    best.clip      = stt.clip;
    best.wlim      = stt.wlim;
    best.pred_over = stt.pred_over;
    if (stt.got_snap) {
        best.snap     = stt.snap;
        best.got_snap = 1;
    }
    if (stt.got_x) {
        best.xsnap = stt.xsnap;
        best.got_x = 1;
    }
    for (i = 0; i < sizeof best.qrs; i++)
        best.qrs[i] = qrs[i];
    channel_commit(g, c, &best, &e0, llev, base, len, recon, out, sh);
    *st = sh->end;
}

/* One channel of a slice at a level that refines nothing: the rows the envelope
 * names are tried in order, each capped by the running best, and the winner is
 * committed. The search is search_sf_order's; what is gone is the candidate
 * array the beam reads and the beam call itself, both unreachable once the
 * width is zero. */
static void code_channel_rows(kac_t *restrict g, unsigned c, kac_est *restrict st,
                              const int16_t *restrict llev, unsigned base, unsigned len,
                              int cap_rel, int recon, uint8_t *restrict out,
                              kac_chan_share *restrict sh)
{
    const int16_t *x  = g->sbuf[c] + base;
    kac_est        e0 = *st;
    unsigned char  order[16], qrs[64];
    kac_slice_stat cand;
    kac_slice_best best;
    unsigned       cnt, i, j;

    cnt = make_sf_order(g, probe_slice(&e0, &g->ctx[c], llev, x, len, KAC_PROBE_POINTS), order);
    best_reset(&best);
    for (i = 0; i < sizeof qrs; i++)
        qrs[i] = 0;
    for (i = 0; i < cnt; i++) {
        unsigned sf  = order[i];
        kac_est  t   = e0;
        int64_t  cap = (best.sse < 0) ? ((int64_t)1 << 62) : best.sse;

        cand.report = cnt > 1u ? 0 : g->report;
        if (trial_slice(&t, &g->ctx[c], llev, x, len, g->dqt + ((size_t)sf << g->w), g->w, cap_rel, cap,
                        qrs, &cand))
            continue;
        if (best.sse < 0 || cand.sse < best.sse) {
            best.sse       = cand.sse;
            best.sf        = sf;
            best.end       = t;
            if (cnt == 1u) {
                best.clip      = cand.clip;
                best.wlim      = cand.wlim;
                best.pred_over = cand.pred_over;
                if (cand.got_snap) {
                    best.snap     = cand.snap;
                    best.got_snap = 1;
                }
                if (cand.got_x) {
                    best.xsnap = cand.xsnap;
                    best.got_x = 1;
                }
            }
            for (j = 0; j < sizeof best.qrs; j++)
                best.qrs[j] = qrs[j];
        }
    }
    if (cnt > 1u)
        replay_best(g, c, len, cap_rel, &e0, llev, &best);
    channel_commit(g, c, &best, &e0, llev, base, len, recon, out, sh);
    *st = sh->end;
}

/* One channel of a slice by the search this handle runs. */
static void code_channel_any(kac_t *restrict g, unsigned c, kac_est *restrict st,
                             const int16_t *restrict llev, unsigned base, unsigned len, int cap_rel,
                             int recon, uint8_t *restrict out, kac_chan_share *restrict sh)
{
    if (g->plain)
        code_channel_plain(g, c, st, llev, base, len, cap_rel, recon, out, sh);
    else if (g->beam_w == 0u)
        code_channel_rows(g, c, st, llev, base, len, cap_rel, recon, out, sh);
    else
        code_channel(g, c, st, llev, base, len, cap_rel, recon, out, sh);
}

/* Code one channel's slices of a chunk from `base` into `out`. The chain
 * carries its state from slice to slice, so this is the serial per-slice loop;
 * the counters accumulate into the share, and the slice errors go to the arrays
 * when the caller wants them per slice. */
static int code_channel_slices(kac_t *restrict g, unsigned c, uint8_t *restrict out, uint32_t pos0,
                               unsigned base, unsigned len, int recon, kac_chan_share *restrict sh,
                               int64_t *restrict slice_sse, uint32_t *restrict slice_clip)
{
    const unsigned n = g->n;
    kac_est        st;
    unsigned       i;

    st.c = g->ch[c];
    kac_xch_init(&st.x);
    if (c == 1u && g->channels == KAC_MAX_CHANNELS)
        st.x = g->x;
    sh->sse       = 0;
    sh->clip      = 0;
    sh->wlim      = 0;
    sh->pred_over = 0;
    sh->got_snap  = 0;
    sh->got_x     = 0;
    sh->snap      = (kac_snap){{0}, {0}, 0};
    sh->xsnap     = (kac_xsnap){{0}, {0}};
    sh->end       = st;
    for (i = 0; i < len; i += n) {
        unsigned       at   = base + i;
        unsigned       take = len - i;
        uint32_t       pos  = pos0 + at;
        unsigned       slot = at / n;
        const int16_t *llev = NULL;
        kac_chan_share one;
        int            cap_rel = -1;

        if (take > n)
            take = n;
        if (c == 1u && g->channels == KAC_MAX_CHANNELS && !g->blk_ms)
            llev = g->xlev + at;
        if (g->loop_end > g->loop_start && g->loop_start >= pos && g->loop_start < pos + take)
            cap_rel = (int)(g->loop_start - pos);
        code_channel_any(g, c, &st, llev, at, take, cap_rel, recon,
                         out + ((size_t)slot * (size_t)g->channels + c) * KAC_SLICE_SIZE, &one);
        sh->sse += one.sse;
        sh->clip += one.clip;
        sh->wlim += one.wlim;
        sh->pred_over += one.pred_over;
        if (one.got_snap) {
            sh->snap     = one.snap;
            sh->got_snap = 1;
        }
        if (one.got_x) {
            sh->xsnap = one.xsnap;
            sh->got_x = 1;
        }
        sh->end = st;
        if (slice_sse != NULL)
            slice_sse[slot] = one.sse;
        if (slice_clip != NULL)
            slice_clip[slot] = one.clip;
    }
    return 0;
}

#if defined(KAC_THREADS) && KAC_THREADS
/* One helper thread per encoding thread, made on first use and joined when the
 * encoding thread ends. A slice is far too short for a handoff of its own, so
 * the unit is a block: the helper codes channel 1 for every slice of the block
 * while the caller codes channel 0, and one join ends it. The job slot belongs
 * to one caller at a time, so two encoding threads never share one.
 *
 * Both ends spin briefly before they park: a waking thread costs more than a
 * handoff that would have followed at once. The volatile flags are hints only;
 * every value that decides anything is read under the mutex, which is where the
 * job slot is published. */
#define PAR_SPIN (1u << 15)

typedef struct {
    pthread_t       tid;
    pthread_mutex_t mu;
    pthread_cond_t  job;
    pthread_cond_t  done;
    int             busy;  /* a job is queued or running */
    int             ready; /* the helper's share is published */
    int             quit;
    kac_t          *g;
    uint8_t        *out;
    uint32_t        pos0;
    unsigned        len;
    int             recon;
    int             rc;
    int64_t        *slice_sse;
    uint32_t       *slice_clip;
    kac_chan_share  share;
} par_pool;

/* The handoff flags are read without the lock while spinning, so they are read
 * and written through the atomic builtins; a plain load there would be a data
 * race. Every value that decides anything is still re-read under the mutex. */
static int par_flag(const int *f)
{
    return __atomic_load_n(f, __ATOMIC_ACQUIRE);
}

static void par_flag_set(int *f, int v)
{
    __atomic_store_n(f, v, __ATOMIC_RELEASE);
}

static pthread_key_t  par_key;
static pthread_once_t par_once = PTHREAD_ONCE_INIT;
static int            par_on   = 1; /* KAC_THREADS=0 in the environment turns it off */

static void *par_worker(void *arg)
{
    par_pool *p = (par_pool *)arg;

    for (;;) {
        unsigned spin;

        for (spin = 0; spin < PAR_SPIN && !par_flag(&p->busy) && !par_flag(&p->quit); spin++)
            ;
        pthread_mutex_lock(&p->mu);
        while (!par_flag(&p->busy) && !par_flag(&p->quit))
            pthread_cond_wait(&p->job, &p->mu);
        if (par_flag(&p->quit)) {
            pthread_mutex_unlock(&p->mu);
            return NULL;
        }
        pthread_mutex_unlock(&p->mu);

        p->rc = code_channel_slices(p->g, 1u, p->out, p->pos0, 0u, p->len, p->recon, &p->share,
                                    p->slice_sse, p->slice_clip);

        pthread_mutex_lock(&p->mu);
        par_flag_set(&p->ready, 1);
        par_flag_set(&p->busy, 0);
        pthread_cond_signal(&p->done);
        pthread_mutex_unlock(&p->mu);
    }
}

static void par_pool_free(void *arg)
{
    par_pool *p = (par_pool *)arg;

    pthread_mutex_lock(&p->mu);
    par_flag_set(&p->quit, 1);
    pthread_cond_signal(&p->job);
    pthread_mutex_unlock(&p->mu);
    pthread_join(p->tid, NULL);
    pthread_cond_destroy(&p->done);
    pthread_cond_destroy(&p->job);
    pthread_mutex_destroy(&p->mu);
    free(p);
}

static void par_key_init(void)
{
    const char *s = getenv("KAC_THREADS");

    if (s != NULL && s[0] == '0' && s[1] == '\0')
        par_on = 0;
    if (pthread_key_create(&par_key, par_pool_free) != 0)
        par_on = 0;
}

/* The calling thread's helper, or NULL when no helper can be made: the caller
 * then codes both channels itself. */
static par_pool *par_get(void)
{
    par_pool *p;

    pthread_once(&par_once, par_key_init);
    if (!par_on)
        return NULL;
    p = (par_pool *)pthread_getspecific(par_key);
    if (p != NULL)
        return p;
    p = (par_pool *)calloc(1u, sizeof *p);
    if (p == NULL)
        return NULL;
    if (pthread_mutex_init(&p->mu, NULL) != 0) {
        free(p);
        return NULL;
    }
    if (pthread_cond_init(&p->job, NULL) != 0) {
        pthread_mutex_destroy(&p->mu);
        free(p);
        return NULL;
    }
    if (pthread_cond_init(&p->done, NULL) != 0) {
        pthread_cond_destroy(&p->job);
        pthread_mutex_destroy(&p->mu);
        free(p);
        return NULL;
    }
    if (pthread_create(&p->tid, NULL, par_worker, p) != 0) {
        pthread_cond_destroy(&p->done);
        pthread_cond_destroy(&p->job);
        pthread_mutex_destroy(&p->mu);
        free(p);
        return NULL;
    }
    if (pthread_setspecific(par_key, p) != 0) {
        par_pool_free(p);
        return NULL;
    }
    return p;
}

static void par_submit(par_pool *p, kac_t *g, uint8_t *out, uint32_t pos0, unsigned len, int recon,
                       int64_t *slice_sse, uint32_t *slice_clip)
{
    pthread_mutex_lock(&p->mu);
    par_flag_set(&p->ready, 0);
    p->g          = g;
    p->out        = out;
    p->pos0       = pos0;
    p->len        = len;
    p->recon      = recon;
    p->slice_sse  = slice_sse;
    p->slice_clip = slice_clip;
    par_flag_set(&p->busy, 1);
    pthread_cond_signal(&p->job);
    pthread_mutex_unlock(&p->mu);
}

static void par_wait(par_pool *p)
{
    unsigned spin;

    for (spin = 0; spin < PAR_SPIN && !par_flag(&p->ready); spin++)
        ;
    /* The lock orders the helper's share against the read below even when the
     * spin already saw it. */
    pthread_mutex_lock(&p->mu);
    while (!par_flag(&p->ready))
        pthread_cond_wait(&p->done, &p->mu);
    pthread_mutex_unlock(&p->mu);
}
#endif

/* Code both channels of a block. With a helper the second channel runs there
 * while the first runs here, and one join ends the block; the two shares then
 * merge in channel order, so the totals and the loop snapshot are the serial
 * channel loop's. */
static int code_slice_pair(kac_t *restrict g, uint8_t *restrict out, uint32_t pos0, unsigned len,
                           int recon, int64_t *restrict slice_sse, uint32_t *restrict slice_clip)
{
    const unsigned n   = g->n;
    const unsigned nsl = (len + n - 1u) / n;
    kac_chan_share sh[KAC_MAX_CHANNELS];
    unsigned       c;
    int            rc;

#if defined(KAC_THREADS) && KAC_THREADS
    /* A left/right chunk keeps the chunk serial: the right channel's cross
     * history reads the left channel's levels, which the left pass fills. */
    if (g->channels == 2u && g->blk_ms) {
        par_pool *p = par_get();

        if (p != NULL) {
            par_submit(p, g, out, pos0, len, recon,
                       slice_sse == NULL ? NULL : slice_sse + KAC_SLICE_MAX,
                       slice_clip == NULL ? NULL : slice_clip + KAC_SLICE_MAX);
            rc = code_channel_slices(g, 0u, out, pos0, 0u, len, recon, &sh[0], slice_sse, slice_clip);
            par_wait(p);
            if (rc == 0)
                rc = p->rc;
            sh[1] = p->share;
            if (rc != 0)
                return rc;
            channel_merge(g, 0u, &sh[0]);
            channel_merge(g, 1u, &sh[1]);
            g->pos  = pos0 + nsl * n;
            g->fill = 0;
            return 0;
        }
    }
#endif
    for (c = 0; c < (unsigned)g->channels; c++) {
        rc = code_channel_slices(g, c, out, pos0, 0u, len, recon, &sh[c],
                                 slice_sse == NULL ? NULL : slice_sse + (size_t)c * KAC_SLICE_MAX,
                                 slice_clip == NULL ? NULL : slice_clip + (size_t)c * KAC_SLICE_MAX);
        if (rc != 0)
            return rc;
    }
    for (c = 0; c < (unsigned)g->channels; c++)
        channel_merge(g, c, &sh[c]);
    g->pos  = pos0 + nsl * n;
    g->fill = 0;
    return 0;
}

/* Level in milli-dB from an error sum and sample count, matching
 * kac_get_psnr: 10*log10(peak^2 * samples / sse), built from integer logs so no
 * product can overflow. A file whose peak is still zero has no finite level;
 * KAC_MDB_MAX keeps it from tying every tier or producing a NaN slope. */
static int32_t vbr_level(const kac_t *restrict g, uint64_t sse, unsigned samples)
{
    if (sse == 0 || g->peak <= 0)
        return KAC_MDB_MAX;
    return 2 * kac_log10_mdb((uint64_t)g->peak) +
           kac_log10_mdb((uint64_t)samples * (uint64_t)g->channels) - kac_log10_mdb(sse);
}

/* Keep the `cap` smallest errors seen, each with the sample count it covers, in
 * ascending order. The error and its count travel together because what the
 * reading drops is both of them. */
static void keep_cut(int64_t *restrict sse, unsigned *restrict cnt, unsigned *restrict n,
                     unsigned cap, int64_t v, unsigned samples)
{
    unsigned i;

    if (*n < cap) {
        for (i = *n; i > 0u && sse[i - 1u] > v; i--) {
            sse[i] = sse[i - 1u];
            cnt[i] = cnt[i - 1u];
        }
        sse[i] = v;
        cnt[i] = samples;
        (*n)++;
    } else if (v < sse[cap - 1u]) {
        for (i = cap - 1u; i > 0u && sse[i - 1u] > v; i--) {
            sse[i] = sse[i - 1u];
            cnt[i] = cnt[i - 1u];
        }
        sse[i] = v;
        cnt[i] = samples;
    }
}

/* The mirror of keep_cut: the `cap` largest errors, descending, each with the
 * sample count it covers. */
static void keep_top(int64_t *restrict sse, unsigned *restrict cnt, unsigned *restrict n,
                     unsigned cap, int64_t v, unsigned samples)
{
    unsigned i;

    if (*n < cap) {
        for (i = *n; i > 0u && sse[i - 1u] < v; i--) {
            sse[i] = sse[i - 1u];
            cnt[i] = cnt[i - 1u];
        }
        sse[i] = v;
        cnt[i] = samples;
        (*n)++;
    } else if (v > sse[cap - 1u]) {
        for (i = cap - 1u; i > 0u && sse[i - 1u] < v; i--) {
            sse[i] = sse[i - 1u];
            cnt[i] = cnt[i - 1u];
        }
        sse[i] = v;
        cnt[i] = samples;
    }
}

/* The level a tier is judged on: the median of its weak 20 % band, middle band
 * and strong 20 % band. Both modes and the measurement window use it. */
static int32_t tier_level(const kac_t *restrict g, int t)
{
    return g->tier_psnr_mid[t];
}

/* How far the aim may rise, in milli-dB: from the middle band to the weak band.
 * This is also the cap on one upward block move. */
static int32_t aim_slack(const kac_t *restrict g, int tier)
{
    int32_t slack = 0;

    if (g->tier_band_lo[tier] != KAC_UNMEASURED && g->tier_psnr_mid[tier] != KAC_UNMEASURED)
        slack = g->tier_psnr_mid[tier] - g->tier_band_lo[tier];
    if (slack < KAC_V_SLACK_MIN)
        slack = KAC_V_SLACK_MIN;
    return slack;
}

/* How far the aim may fall, in milli-dB: from the middle band to the strong
 * band. This is also the cap on one downward block move. */
static int32_t aim_fall(const kac_t *restrict g, int tier)
{
    int32_t fall = 0;

    if (g->tier_band_hi[tier] != KAC_UNMEASURED && g->tier_psnr_mid[tier] != KAC_UNMEASURED)
        fall = g->tier_band_hi[tier] - g->tier_psnr_mid[tier];
    if (fall < KAC_V_SLACK_MIN)
        fall = KAC_V_SLACK_MIN;
    return fall;
}

/* Bytes a block sends at a tier: its tier byte plus one 8-byte slice per channel. */
static size_t abr_tier_cost(const kac_t *restrict g, int tier, unsigned len)
{
    unsigned n = (unsigned)kac_tiers[tier - 1].n;
    return 1u + ((len + n - 1u) / n) * (unsigned)g->channels * KAC_SLICE_SIZE;
}

/* Cumulative data bytes the goal asks for through sample position pos. */
static int64_t abr_want_bytes(const kac_t *restrict g, uint32_t pos)
{
    return (int64_t)(((uint64_t)g->vbr_target * (uint64_t)pos * (uint64_t)g->channels +
                      7999u) / 8000u);
}

/* Adjust the aim-selected tier to the cumulative data-byte budget. Inside the
 * deadband the preferred tier stands. Below it, choose the closest higher tier
 * up to the first tier covering this block's byte goal. Above it, reclaim
 * bytes added earlier one tier at a time, only when the older tier costs at
 * most KAC_ABR_UNWIND_GAIN_MDB; the preferred trajectory is never undercut.
 * Fully silent blocks have no measured gain and stay on their tier. */
static int abr_budget_pick(const kac_t *restrict g, uint32_t pos0, unsigned len, int prefer)
{
    int64_t best, want, block_want, dead, err;
    int     bt = prefer, floor = 0, cap = 0, lo, hi, t;

    if (g->tier_psnr[prefer] > KAC_MDB_MAX)
        return prefer;
    want = abr_want_bytes(g, pos0 + len);
    block_want = want - abr_want_bytes(g, pos0);
    for (t = g->tier_lo; t <= g->tier_hi; t++) {
        int64_t c = (int64_t)abr_tier_cost(g, t, len);
        if (c <= block_want)
            floor = t;
        if (cap == 0 && c >= block_want)
            cap = t;
    }
    if (floor == 0)
        floor = g->tier_lo;
    if (cap == 0)
        cap = g->tier_hi;
    dead = want * KAC_ABR_BUDGET_PERMILLE / 1000;
    if (dead < KAC_ABR_BUDGET_MIN)
        dead = KAC_ABR_BUDGET_MIN;
    err = (int64_t)g->data_bytes + (int64_t)abr_tier_cost(g, prefer, len) - want;
    if (err >= -dead && err <= dead)
        return prefer;
    if (err < -dead) {
        lo = prefer + 1;
        hi = cap;
        best = -err;
    } else if (g->vbr_n > 0 && prefer > g->tier_lo) {
        if (g->tier_psnr[prefer] != KAC_UNMEASURED &&
            g->tier_psnr[prefer - 1] != KAC_UNMEASURED &&
            g->tier_psnr[prefer] - g->tier_psnr[prefer - 1] > KAC_ABR_UNWIND_GAIN_MDB)
            return prefer;
        lo = prefer - 1;
        hi = lo;
        best = err;
    } else {
        return prefer;
    }
    if (lo < floor)
        lo = floor;
    if (lo < g->tier_lo)
        lo = g->tier_lo;
    if (hi > g->tier_hi)
        hi = g->tier_hi;
    for (t = lo; t <= hi; t++) {
        int64_t d;

        if (err > dead && (int64_t)abr_tier_cost(g, prefer, len) - (int64_t)abr_tier_cost(g, t, len) >
                              (int64_t)g->vbr_n)
            continue;
        d = (int64_t)g->data_bytes + (int64_t)abr_tier_cost(g, t, len) - want;
        if (d < 0)
            d = -d;
        if (d < best) {
            best = d;
            bt = t;
        }
    }
    return bt;
}

/* Lowest tier in the window that may carry the block. T2..T6 are judged on
 * tier_level(); T1 only if its weakest gate share reaches the aim with extra
 * slack, because a bare pass at the T1 floor makes neighbouring -V rungs pick
 * different sides of the weakest gate on the same block. T7 only if T6's
 * strongest gate share misses it. A tier outside the window or unmeasured is
 * skipped, and the window floor is never crossed. */
static int vbr_pick(const kac_t *restrict g, int32_t aim)
{
    int t, hi = g->tier_hi;
    int32_t t1_aim = g->ladder ? aim + KAC_V_SLACK_MIN * 4 : aim;

    for (t = g->tier_lo; t < hi; t++) {
        int32_t level;

        if (g->tier_psnr[t] == KAC_UNMEASURED)
            continue;
        level = (t == KAC_TIER_MIN) ? g->tier_low[t] : tier_level(g, t);
        if (level >= (t == KAC_TIER_MIN ? t1_aim : aim))
            return t;
    }
    if (hi < KAC_TIER_MAX || g->tier_high[KAC_TIER_MAX - 1] < aim)
        return hi;
    return hi - 1;
}

/* Set the first ABR aim from the block's own ladder: the goal rate lies
 * between two nominal tiers, and the level at the same fractional position
 * between their readings is the aim. A flat ladder is silence and names no
 * tier, so the next block is tried. */
static void abr_seed(kac_t *restrict g)
{
    int32_t lo = KAC_MDB_MAX, hi = -KAC_MDB_MAX, aim;
    int     t, a = 0, b = 0, seen = 0;

    if (g->vbr_mode != KAC_VBR_ABR || g->abr_seeded)
        return;
    for (t = KAC_TIER_MIN; t <= KAC_TIER_MAX; t++) {
        int32_t p = g->tier_psnr[t];
        if (p == KAC_UNMEASURED)
            continue;
        if (p < lo)
            lo = p;
        if (p > hi)
            hi = p;
        seen++;
    }
    /* A block whose weakest reading is above every target names no useful aim. */
    if (seen < 2 || lo > KAC_AIM_MAX_MDB || hi - lo < KAC_ABR_SEED_SPREAD)
        return;
    for (t = KAC_TIER_MIN; t <= KAC_TIER_MAX; t++) {
        if (kac_tier_rate_mb(t) <= g->vbr_target)
            a = t;
        else {
            b = t;
            break;
        }
    }
    if (a == 0)
        a = b;
    if (b == 0)
        b = a;
    if (g->tier_psnr[a] == KAC_UNMEASURED || g->tier_psnr[b] == KAC_UNMEASURED)
        return;
    {
        int32_t ra = kac_tier_rate_mb(a), rb = kac_tier_rate_mb(b);
        int32_t la = (a == KAC_TIER_MIN) ? g->tier_low[a] : tier_level(g, a);
        int32_t lb = (b == KAC_TIER_MIN) ? g->tier_low[b] : tier_level(g, b);

        if (la == KAC_UNMEASURED || lb == KAC_UNMEASURED)
            return;
        aim = la;
        if (rb > ra)
            aim += (lb - la) * (g->vbr_target - ra) / (rb - ra);
    }
    g->vbr_psnr   = aim;
    g->abr_seeded = 1;
}

/* dB per bit/sample on this block: the secant across the permitted window,
 * from both endpoints' readings. ABR integrates, so scale error changes the
 * convergence speed, not the fixed point. */
static int32_t vbr_slope(const kac_t *restrict g)
{
    int     slow = g->tier_lo;
    int     fast = g->tier_hi;
    int32_t lv_s = (slow == KAC_TIER_MIN) ? g->tier_low[slow] : tier_level(g, slow);
    int32_t lv_f = (fast == KAC_TIER_MIN) ? g->tier_low[fast] : tier_level(g, fast);
    int32_t db   = lv_f - lv_s; /* milli-dB */
    /* the rate span in milli-bit/sample, so the quotient lands in milli-dB per
     * bit/sample and the outer loop can stay in integers */
    int32_t br =
        (int32_t)((64u * 1000u / kac_tiers[fast - 1].n) - (64u * 1000u / kac_tiers[slow - 1].n));

    if (db <= 0 || br <= 0)
        return 0; /* a block whose ladder does not rise has no slope to give */
    return db * 1000 / br;
}

/* Error between the caller's samples and the reconstructed output over a range,
 * plus rail-clipped output samples when `clip` is requested. Mid/side blocks are
 * merged back before comparison. */
static int64_t block_error(const kac_t *restrict orig, const kac_t *restrict rec, unsigned from,
                           unsigned len, uint32_t *restrict clip)
{
    int64_t  e = 0;
    unsigned c, k;

    if (clip)
        *clip = 0;
    for (c = 0; c < (unsigned)rec->channels; c++) {
        for (k = 0; k < len; k++) {
            int32_t d = (int32_t)orig->sbuf[c][from + k] - (int32_t)rec->sbuf[c][from + k];
            e += (int64_t)d * d;
            if (clip && (rec->sbuf[c][from + k] == 32767 || rec->sbuf[c][from + k] == -32768))
                (*clip)++;
        }
    }
    return e;
}

/* One measurement of a block: whole-block level, the middle band, the 20 %
 * outer bands, and the 5 % gates, all in milli-dB. An approximate pass reports
 * zero bytes. */
typedef struct {
    int32_t psnr;
    int32_t mid;
    int32_t band_lo, band_hi; /* the weakest and strongest KAC_BAND_PCT */
    int32_t low, high;        /* the weakest and strongest KAC_GATE_PCT */
    /* The coding behind the reading: its total error and clipping count, and
     * the slice bytes it wrote to the scratch buffer. A reading taken from an
     * approximate pass has no coding and reports zero bytes. */
    int64_t  sse;
    uint32_t clip;
    size_t   bytes;
} kac_reading;

/* Slice errors and sample counts for one ranking, with one entry past the band
 * so a band and its following boundary come from the same pass. */
typedef struct {
    int64_t  sse[KAC_BAND_KMAX + 1u];
    unsigned cnt[KAC_BAND_KMAX + 1u];
    unsigned n;
} kac_rank;

/* Candidate rule by quality: 1-2 walk the whole list everywhere, 3-4 at
 * T1/T2 (their long slices make probe ranking least reliable), 5-7 walk three,
 * 8 and above take the first. Zero means no cap. Level 0 codes blocks and
 * skips this. A negative `force` keeps this rule; a value at or above zero
 * replaces it, which is how a form measurement states its own effort. */
static unsigned est_cand_limit(const kac_t *restrict g, int tier, int force)
{
    if (force >= 0)
        return (unsigned)force;
    if (g->quality <= 2)
        return 0u;
    if (g->quality <= 4)
        return (tier <= KAC_TIER_MIN + 1) ? 0u : 3u;
    if (g->quality <= 7)
        return 3u;
    return 1u;
}

/* The estimate's step: own taps only, at the chunk's order. The estimate does
 * not model the cross term; its readings carry a per-tier correction anyway. */
static inline int32_t kac_ord_step(kac_ch *restrict c, unsigned order, int32_t residual,
                                   int32_t pred)
{
    int32_t s = kac_clamp16(pred + residual);

    kac_own_adapt(c, order, residual);
    kac_ch_push(c, s);
    return s;
}

/* The same pass for two channels at once: the two LMS chains are independent,
 * so one loop can advance both and hide the recurrence latency. */
static void est_slice2(kac_t *restrict pr, unsigned at, unsigned len, int form_cand,
                       int64_t *restrict out0, int64_t *restrict out1)
{
    unsigned char order[2][64];
    unsigned      n = 1u << (pr->w - 1u);
    unsigned      cnt[2], limit, i, k, kmax, c;
    int64_t       best[2] = {INT64_MAX, INT64_MAX};
    kac_ch        e[2], end[2];
    kac_est       pe[2];
    int32_t       env0, env1;

    kac_xch_init(&pe[0].x);
    kac_xch_init(&pe[1].x);
    pe[0].c = pr->ch[0];
    pe[1].c = pr->ch[1];
    probe_slice2(&pe[0], &pe[1], &pr->ctx[0], pr->sbuf[0] + at, pr->sbuf[1] + at, len,
                 KAC_PROBE_POINTS, &env0, &env1);
    cnt[0] = make_sf_order(pr, env0, order[0]);
    cnt[1] = make_sf_order(pr, env1, order[1]);
    limit  = est_cand_limit(pr, pr->cur_tier, form_cand);
    kmax   = cnt[0] > cnt[1] ? cnt[0] : cnt[1];
    end[0] = pr->ch[0];
    end[1] = pr->ch[1];
    for (k = 0; k < kmax && (limit == 0u || k < limit); k++) {
        const int16_t *dqt[2]   = {NULL, NULL};
        int32_t        step[2]  = {0, 0};
        int32_t        base[2]  = {0, 0};
        int32_t        half[2]  = {0, 0};
        uint32_t       recip[2] = {0u, 0u};
        int64_t        sse[2]   = {0, 0};
        int            act[2]   = {0, 0};
        int            full[2]  = {0, 0};

        for (c = 0; c < 2u; c++) {
            if (k >= cnt[c])
                continue;
            dqt[c] = pr->dqt + ((size_t)order[c][k] << pr->w);
            e[c]   = pr->ch[c];
            act[c] = 1;
            row_params(dqt[c], 2u * n, &step[c], &base[c], &half[c], &recip[c]);
        }
        for (i = 0; i < len && (act[0] || act[1]); i++) {
            for (c = 0; c < 2u; c++) {
                int32_t  pred, r, a, dq, s, err;
                unsigned lo;

                if (!act[c])
                    continue;
                pred = kac_predict_ord(&e[c], pr->ctx[c].order);
                r    = (int32_t)pr->sbuf[c][at + i] - pred;
                a    = r < 0 ? -r : r;
                lo   = nearest_level(dqt[c], n, a, base[c], step[c], recip[c], half[c]);
                dq   = r < 0 ? -(int32_t)dqt[c][2u * lo] : (int32_t)dqt[c][2u * lo];
                s    = kac_clamp16(pred + dq);
                err  = (int32_t)pr->sbuf[c][at + i] - s;

                sse[c] += (int64_t)err * err;
                if (sse[c] > best[c]) {
                    act[c] = 0;
                } else {
                    kac_ord_step(&e[c], pr->ctx[c].order, dq, pred);
                    if (i + 1u == len)
                        full[c] = 1;
                }
            }
        }
        for (c = 0; c < 2u; c++)
            if (full[c] && sse[c] < best[c]) {
                best[c] = sse[c];
                end[c]  = e[c];
            }
    }
    /* The pass carries the winning candidate's state into the next slice. */
    pr->ch[0] = end[0];
    pr->ch[1] = end[1];
    *out0     = best[0];
    *out1     = best[1];
}

/* The approximate slice pass: the same predictor loop and scalefactor
 * candidates as a coding, without the beam, grid walk or packing. */
static int64_t est_slice(kac_t *restrict pr, unsigned c, unsigned at, unsigned len, int form_cand)
{
    unsigned char order[64];
    unsigned      n = 1u << (pr->w - 1u);
    kac_ch        e, best_end;
    kac_est       pe;
    unsigned      i, k, cnt, limit;
    int64_t       best = INT64_MAX;

    kac_xch_init(&pe.x);
    pe.c = pr->ch[c];
    cnt  = make_sf_order(pr,
                        probe_slice(&pe, &pr->ctx[c], NULL, pr->sbuf[c] + at, len,
                                    KAC_PROBE_POINTS),
                        order);
    best_end = pr->ch[c];
    limit    = est_cand_limit(pr, pr->cur_tier, form_cand);
    for (k = 0; k < cnt && (limit == 0u || k < limit); k++) {
        const int16_t *dqt = pr->dqt + ((size_t)order[k] << pr->w);
        int64_t        sse = 0;
        int32_t        step, base, half;
        uint32_t       recip = 0u;

        row_params(dqt, 2u * n, &step, &base, &half, &recip);

        e = pr->ch[c];
        for (i = 0; i < len; i++) {
            int32_t  pred = kac_predict_ord(&e, pr->ctx[c].order);
            int32_t  r    = (int32_t)pr->sbuf[c][at + i] - pred;
            int32_t  a    = r < 0 ? -r : r;
            unsigned lo   = nearest_level(dqt, n, a, base, step, recip, half);
            int32_t  dq, s, err;

            dq  = r < 0 ? -(int32_t)dqt[2u * lo] : (int32_t)dqt[2u * lo];
            s   = kac_clamp16(pred + dq);
            err = (int32_t)pr->sbuf[c][at + i] - s;
            sse += (int64_t)err * err;
            if (sse > best)
                break; /* a candidate that cannot win costs no more of the slice */
            kac_ord_step(&e, pr->ctx[c].order, dq, pred);
        }
        if (i == len && sse < best) {
            best     = sse;
            best_end = e;
        }
    }
    pr->ch[c] = best_end; /* the pass carries the state the next slice starts from */
    return best;
}
/* Whether tiers come from the approximate pass rather than real coding. */
static int est_reading(const kac_t *restrict g)
{
    return g->est_measure;
}

static const int32_t *est_fix_table(const kac_t *restrict g)
{
    int q = g->quality;

    if (g->brute_level != 0u)
        return kac_est_fix_mdb[KAC_QUALITY_MAX + 1];
    if (q < 0 || q > KAC_QUALITY_MAX)
        q = 0;
    return kac_est_fix_mdb[q];
}

/* Milli-dB this setting aims below the run's target; negative aims above. Zero
 * off the -V ladder, where the target is a promise and not a rung. */
static int32_t ladder_drop_mdb(const kac_t *restrict g)
{
    int q = g->quality;

    if (!g->ladder)
        return 0;
    if (g->brute_level != 0u)
        return -KAC_BRUTE_AIM_MDB;
    if (q < 0)
        q = 0;
    if (q > KAC_QUALITY_MAX)
        q = KAC_QUALITY_MAX;
    return kac_level_aim_mdb[q];
}

/* Column of kac_est_fix_mdb for a tier; a tier outside the format reads its
 * nearest end. */
static int fix_index(int tier)
{
    int ti = tier - KAC_TIER_MIN;

    if (ti < 0)
        ti = 0;
    if (ti > KAC_TIER_MAX - KAC_TIER_MIN)
        ti = KAC_TIER_MAX - KAC_TIER_MIN;
    return ti;
}

/* Add the level's per-tier correction to a reading, so it predicts what a block
 * actually delivers. Level 0 and the brute settings read by real coding, and the
 * gap to their own emission is per tier there too, so every level takes the
 * table. */
static int32_t measure_fix(const kac_t *restrict g, int tier)
{
    return est_fix_table(g)[fix_index(tier)];
}

/* Fold the weakest and strongest slice rankings into band and gate readings.
 * `fix` is added to every level; the middle takes the remaining slices. */
static void reading_fold(const kac_t *restrict g, const kac_rank *restrict weak,
                         const kac_rank *restrict strong, unsigned kband, unsigned kgate,
                         int64_t tot, unsigned len, int32_t fix, kac_reading *restrict rd)
{
    uint64_t wsse = 0, ssse = 0;
    unsigned wcnt = 0, scnt = 0, i;
    uint64_t gws = 0, gss = 0;
    unsigned gwc = 0, gsc = 0;
    int32_t  whole;

    for (i = 0; i < kband && i < weak->n; i++) {
        wsse += (uint64_t)weak->sse[i];
        wcnt += weak->cnt[i];
        if (i < kgate) {
            gws += (uint64_t)weak->sse[i];
            gwc += weak->cnt[i];
        }
    }
    for (i = 0; i < kband && i < strong->n; i++) {
        ssse += (uint64_t)strong->sse[i];
        scnt += strong->cnt[i];
        if (i < kgate) {
            gss += (uint64_t)strong->sse[i];
            gsc += strong->cnt[i];
        }
    }
    whole       = vbr_level(g, (uint64_t)tot, len);
    rd->low     = ((gwc == 0u) ? whole : vbr_level(g, gws, gwc)) + fix;
    rd->high    = ((gsc == 0u) ? whole : vbr_level(g, gss, gsc)) + fix;
    rd->band_lo = ((wcnt == 0u) ? whole : vbr_level(g, wsse, wcnt)) + fix;
    rd->band_hi = ((scnt == 0u) ? whole : vbr_level(g, ssse, scnt)) + fix;
    rd->psnr    = whole + fix;
    /* The middle band is the slices in neither of the other two: what is left
     * of the block once both ends are taken out. */
    rd->mid = (wcnt == 0u || scnt == 0u)
                  ? whole
                  : vbr_level(g, (uint64_t)tot - wsse - ssse, len - wcnt - scnt);
    rd->mid += fix;
}

/* Copy the handle for a probe, skipping alt_out: emission state is written
 * whole before it is read. */
static void probe_copy(kac_t *restrict pr, const kac_t *restrict g)
{
    memcpy(pr, g, offsetof(kac_t, alt_out));
}

/* Measure `tier` on this block and write its readings to `rd`. With `ms`, code
 * the pair as mid/side, merge each slice, and measure the decoder's output.
 * With `est_ms`, a forced mid/side run estimates the split form instead of
 * coding it, so no left/right data is consulted. The nominal ladder is not
 * used to predict the step: T2 to T1 varies with how quiet the material is,
 * and a single assumed step can oscillate between tiers. */
/* The order the tier readings are taken at: the tier ladder is calibrated at
 * the version 1 tap count, and the chunk's own order is chosen after the tier. */
#define KAC_MEASURE_ORDER 4u

static int tier_measure(kac_t *restrict g, kac_t *restrict pr, int tier, int ms, int est_ms,
                        int form_cand, uint8_t *restrict scratch, unsigned len,
                        kac_reading *restrict rd)
{
    kac_rank weak, strong;
    size_t   at = 0;
    unsigned j, ns, kband, kgate;
    int      rc      = 0;
    int64_t  tot     = 0;
    uint32_t totclip = 0;

    probe_copy(pr, g);
    weak.n   = 0;
    strong.n = 0;
    if (kac_use_tier(pr, tier) != 0)
        return KAC_E_ARG;
    /* A reading is taken at the reference order, left/right, whichever order
     * the chunk itself ends up carrying: the tier is chosen before the order
     * trial, and measure_fix() corrects the reading per tier. */
    chunk_begin(pr, ms, KAC_MEASURE_ORDER, 0);
    /* Measurements use the cheapest search; measure_fix() corrects them. */
    pr->beam_w = 0u;
    if (ms)
        kac_ms_split(pr->sbuf[0], pr->sbuf[1], len);
    /* Rank one entry past each band so the band and its boundary share a pass. */
    ns    = (len + pr->n - 1u) / pr->n;
    kband = (ns * KAC_BAND_PCT + 50u) / 100u;
    kgate = (ns * KAC_GATE_PCT + 50u) / 100u;
    if (kband > KAC_BAND_KMAX)
        kband = KAC_BAND_KMAX;
    if (kgate > kband)
        kgate = kband;

    /* The reading path is the same at every slice of the block, so it is chosen
     * once. Estimated tiers need no coding; the coded form is always measured
     * for real because it decides the block's bytes. A forced mid/side run
     * estimates after the split, so left/right samples never enter. */
    if (est_reading(g) && (!ms || est_ms)) {
        for (j = 0; j < len && rc == 0; j += pr->n) {
            unsigned take = len - j;
            int64_t  e;

            if (take > pr->n)
                take = pr->n;
            /* The two channels are independent chains, so one loop advances
             * both and hides the recurrence latency. */
            if (pr->channels == 2) {
                int64_t e0, e1;

                est_slice2(pr, j, take, form_cand, &e0, &e1);
                e = e0 + e1;
            } else {
                e = est_slice(pr, 0u, j, take, form_cand);
            }
            /* Merge turns (eM, eS) into (eM+eS, eM-eS): the squared errors add
             * to twice the split-domain sum. Merge clipping is not counted,
             * exactly as the left/right estimate does not count coding clip. */
            if (ms)
                e *= 2;
            tot += e;
            keep_cut(strong.sse, strong.cnt, &strong.n, kband + 1u, e, take);
            keep_top(weak.sse, weak.cnt, &weak.n, kband + 1u, e, take);
        }
    } else {
        /* What the serial loop read from the run's running totals, slice by
         * slice: the two channels' errors and clipping for every slice. */
        int64_t  slice_sse[KAC_MAX_CHANNELS][KAC_SLICE_MAX];
        uint32_t slice_clip[KAC_MAX_CHANNELS][KAC_SLICE_MAX];

        rc = code_slice_pair(pr, scratch + at, pr->pos, len, ms, &slice_sse[0][0],
                             &slice_clip[0][0]);
        if (rc == 0) {
            at += (size_t)ns * (size_t)pr->channels * KAC_SLICE_SIZE;
            for (j = 0; j < len; j += pr->n) {
                unsigned take = len - j;
                unsigned slot = j / pr->n;
                int64_t  e;

                if (take > pr->n)
                    take = pr->n;
                if (ms) {
                    uint32_t c;

                    kac_ms_merge(pr->sbuf[0] + j, pr->sbuf[1] + j, take);
                    e = block_error(g, pr, j, take, &c);
                    totclip += c;
                } else {
                    unsigned c;

                    e = 0;
                    for (c = 0; c < (unsigned)pr->channels; c++) {
                        e += slice_sse[c][slot];
                        totclip += slice_clip[c][slot];
                    }
                }
                tot += e;
                keep_cut(strong.sse, strong.cnt, &strong.n, kband + 1u, e, take);
                keep_top(weak.sse, weak.cnt, &weak.n, kband + 1u, e, take);
            }
        }
    }
    if (rc != 0)
        return rc;
    reading_fold(pr, &weak, &strong, kband, kgate, tot, len, measure_fix(g, tier), rd);
    rd->sse   = tot;
    rd->clip  = totclip;
    rd->bytes = at;
    return 0;
}

/* Measure `t` in left/right form and store the six readings. The channel form is
 * decided later, at the chosen tier, because measuring both forms everywhere is
 * too expensive. */
static int tier_measure_block(kac_t *restrict g, kac_t *restrict pr, int t, uint8_t *restrict out,
                              unsigned len)
{
    kac_reading rd;
    int         msm = (g->ms_mode == KAC_MS_MS && g->channels == 2);
    int         rc  = tier_measure(g, pr, t, msm, msm, -1, out, len, &rd);

    if (rc != 0)
        return rc;
    g->tier_psnr[t]     = rd.psnr;
    g->tier_psnr_mid[t] = rd.mid;
    g->tier_band_lo[t]  = rd.band_lo;
    g->tier_band_hi[t]  = rd.band_hi;
    g->tier_low[t]      = rd.low;
    g->tier_high[t]     = rd.high;
    return 0;
}

/* Code all slices at the current tier into `dst`, advancing `*bytes`, slice by
 * slice. With a non-negative `sse_cap` the trial stops as soon as the error
 * accumulated so far reaches that absolute bound and returns KAC_TRIAL_PRUNED:
 * remaining error is non-negative, so the finished candidate could not beat a
 * winner already at the bound. For mid/side, each slice is merged and measured
 * before the next one; a trial that finishes leaves the same state and totals
 * as coding the whole chunk at once. */
static int encode_slices(kac_t *restrict g, const kac_t *restrict orig, uint8_t *restrict dst,
                         unsigned len, int ms, size_t *restrict bytes, int64_t *restrict sse,
                         uint32_t *restrict clip, int64_t sse_cap, kac_chan_tot *restrict right_tot)
{
    const unsigned n    = g->n;
    const unsigned nsl  = (len + n - 1u) / n;
    const uint32_t pos0 = g->pos;
    uint8_t *restrict out = dst + *bytes;
    unsigned at;
    int      c;

    if (right_tot != NULL) {
        right_tot->sse       = 0;
        right_tot->clip      = 0;
        right_tot->wlim      = 0;
        right_tot->pred_over = 0;
    }
    for (at = 0; at < len; at += n) {
        unsigned take = len - at;

        if (take > n)
            take = n;
        for (c = 0; c < (int)g->channels; c++) {
            kac_chan_share one = {0};
            int            rc;

            rc = code_channel_slices(g, (unsigned)c, out, pos0, at, take, ms, &one, NULL, NULL);
            if (rc != 0)
                return rc;
            channel_merge(g, (unsigned)c, &one);
            if (right_tot != NULL && c == 1) {
                right_tot->sse += one.sse;
                right_tot->clip += one.clip;
                right_tot->wlim += one.wlim;
                right_tot->pred_over += one.pred_over;
            }
            if (!ms && sse_cap >= 0 && g->sse >= sse_cap)
                return KAC_TRIAL_PRUNED;
        }
        if (ms) {
            uint32_t c;

            kac_ms_merge(g->sbuf[0] + at, g->sbuf[1] + at, take);
            *sse += block_error(orig, g, at, take, &c);
            *clip += c;
            if (sse_cap >= 0 && orig->sse + *sse >= sse_cap)
                return KAC_TRIAL_PRUNED;
        }
    }
    *bytes += (size_t)nsl * (size_t)g->channels * KAC_SLICE_SIZE;
    g->pos  = pos0 + nsl * n;
    g->fill = 0;
    return 0;
}

/* The one outer loop. Both modes move the same aim: -V lifts it when the file is
 * more than KAC_V_TOL_UP below its rung, pulls back a level lifted past the
 * delivered cumulative level once the rung is met, and ABR turns the rate error
 * into a level step. ABR feeds the loop the virtual bytes of its aim-selected
 * tiers, so budget corrections do not drive future aim down. A step is capped in
 * its own direction by the block's bands; a zero step and a zero peak move
 * nothing. */
static void vbr_loop(kac_t *restrict g, uint64_t bytes, uint32_t pos0, unsigned len, int tier,
                     size_t aim_bytes)
{
    int32_t step = 0;

    if (g->vbr_mode == KAC_VBR_ABR) {
        uint64_t den       = (uint64_t)len * (uint64_t)g->channels;
        uint64_t aim_total = (uint64_t)((int64_t)(g->data_bytes + bytes) - (int64_t)g->vbr_n);
        int32_t  inst      = (int32_t)((uint64_t)aim_bytes * 8000u / den);
        int32_t  cum       = (int32_t)(aim_total * 8000u /
                                  ((uint64_t)(pos0 + len) * (uint64_t)g->channels));
        int32_t  ierr = g->vbr_target - inst;
        int32_t  cerr = g->vbr_target - cum;
        int32_t  tol  = g->vbr_target * KAC_ABR_TOL_PERMILLE / 1000;
        /* Out of tolerance the cumulative error dominates: one block's
         * instantaneous error sits on top of a tenfold weight on the running
         * shortfall, so a burst of cheap or expensive blocks cannot hold the
         * file away from its target for long. */
        int32_t want = ((cerr > tol || cerr < -tol) ? ierr + 10 * cerr : ierr / 6 + cerr);

        if (want > tol || want < -tol || cerr > tol || cerr < -tol)
            step = (int32_t)((int64_t)want * vbr_slope(g) / 10000);
    } else {
        int32_t cum  = vbr_level(g, (uint64_t)g->sse, pos0 + len);
        int32_t tgt  = g->vbr_target - ladder_drop_mdb(g);
        int32_t over = cum - tgt;

        if (over < -KAC_V_TOL_UP)
            step = (tgt - cum) / KAC_V_STEP;
        else if (g->vbr_n >= 1000 && over > KAC_V_TOL_UP &&
                 cum < g->vbr_psnr - ladder_drop_mdb(g))
            step = (cum - (g->vbr_psnr - ladder_drop_mdb(g))) / (KAC_V_STEP * 4);
    }

    if (step != 0) {
        int32_t cap = (step >= 0) ? aim_slack(g, tier) : aim_fall(g, tier);

        if (step > cap)
            step = cap;
        else if (step < -cap)
            step = -cap;
        g->vbr_psnr += step;
        if (g->vbr_psnr > KAC_AIM_MAX_MDB)
            g->vbr_psnr = KAC_AIM_MAX_MDB;
        else if (g->vbr_psnr < 0)
            g->vbr_psnr = 0;
    }
}

/* Measure tiers around the previous block's tier, widening until one reading is
 * below the aim and one at or above it. At least two tiers are measured because
 * readings can invert, and the window stays inside tier_limits. */
static int measure_window(kac_t *restrict g, kac_t *restrict probe, uint8_t *restrict out,
                          unsigned len)
{
    int32_t aim = g->vbr_psnr - ladder_drop_mdb(g);
    int     t, lo, hi;

    for (t = KAC_TIER_MIN; t <= KAC_TIER_MAX; t++) {
        g->tier_psnr[t]     = KAC_UNMEASURED;
        g->tier_psnr_mid[t] = KAC_UNMEASURED;
        g->tier_band_lo[t]  = KAC_UNMEASURED;
        g->tier_band_hi[t]  = KAC_UNMEASURED;
        g->tier_low[t]      = KAC_UNMEASURED;
        g->tier_high[t]     = KAC_UNMEASURED;
    }

    /* The previous block's tier, or the seeded nominal tier on block 0, brought
     * inside the permitted span: a run whose limits moved under it, or whose
     * opening tier came from the nominal column, can leave it outside. */
    lo = g->cur_tier;
    if (lo < g->tier_lo)
        lo = g->tier_lo;
    if (lo > g->tier_hi)
        lo = g->tier_hi;
    if (lo < g->tier_hi) {
        hi = lo + 1;
    } else if (lo > g->tier_lo) {
        hi = lo;
        lo = lo - 1;
    } else {
        hi = lo;
    }

    for (;;) {
        for (t = lo; t <= hi; t++) {
            int rc;
            if (g->tier_psnr[t] != KAC_UNMEASURED)
                continue;
            rc = tier_measure_block(g, probe, t, out, len);
            if (rc != 0)
                return rc;
        }
        if ((lo == g->tier_lo || tier_level(g, lo) < aim) &&
            (hi == g->tier_hi || tier_level(g, hi) >= aim))
            break;
        if (lo > g->tier_lo && tier_level(g, lo) >= aim)
            lo--;
        if (hi < g->tier_hi && tier_level(g, hi) < aim)
            hi++;
    }

    /* vbr_slope() reads the two ends of the permitted span, so ABR measures
     * them however narrow the window turned out to be. A -V aim is a level and
     * needs only the window. */
    if (g->vbr_mode == KAC_VBR_ABR) {
        const int ends[2] = {g->tier_lo, g->tier_hi};
        int       j;
        for (j = 0; j < 2; j++) {
            int rc;
            if (g->tier_psnr[ends[j]] != KAC_UNMEASURED)
                continue;
            rc = tier_measure_block(g, probe, ends[j], out, len);
            if (rc != 0)
                return rc;
        }
    }
    return 0;
}

/* Measure every allowed tier so a correction outside the aim window has a
 * reading, and the chosen form is compared at its own tier's level. */
static int abr_measure_missing(kac_t *restrict g, kac_t *restrict probe, uint8_t *restrict out,
                               unsigned len)
{
    int t;
    for (t = g->tier_lo; t <= g->tier_hi; t++) {
        int rc;
        if (g->tier_psnr[t] != KAC_UNMEASURED)
            continue;
        rc = tier_measure_block(g, probe, t, out, len);
        if (rc != 0)
            return rc;
    }
    return 0;
}

/* Choose left/right (0) or mid/side (1). `lr` is the block's reading in the
 * form it arrived in; mid/side is measured only at the chosen tier and must
 * beat that reading by kac_ms_margin_mdb[tier]. Mono has no second form. */
static int pick_form(kac_t *restrict g, kac_t *restrict probe, int tier, uint8_t *restrict out,
                     unsigned len, int32_t lr, int *restrict ms)
{
    *ms = 0;
    if (g->channels != 2)
        return 0;
    if (g->ms_mode == KAC_MS_MS) {
        /* Forced: the block is sent in the coded form, and there is nothing to
         * measure, because the measurement is what would have decided. */
        *ms = 1;
        return 0;
    }
    if (g->ms_mode == KAC_MS_AUTO && g->form != KAC_FORM_NONE) {
        kac_reading rd;
        int         est = est_reading(g);
        /* The level's form column states what this measurement costs: a
         * positive value is the candidate rows the estimate walks, and
         * KAC_FORM_SEP is a real coding. An estimate is only usable when the
         * run measures by estimate at all. */
        int est_form  = (g->form >= 1 && g->form <= KAC_FORM_MAX_ROWS) && est;
        int form_cand = (g->form >= 1 && g->form <= KAC_FORM_MAX_ROWS) ? g->form : -1;
        /* The measurement writes its slices past the tier byte. The block is
         * coded again in the chosen form, so these bytes are scratch. */
        int rc = tier_measure(g, probe, tier, 1, est_form, form_cand, out + 1, len, &rd);

        if (rc != 0)
            return rc;
        /* Both readings carry the same per-tier offset, because reading_fold()
         * adds it to every level it produces. The comparison adds none of its
         * own; the margin alone decides. */
        if (rd.psnr > lr + kac_ms_margin_mdb[tier])
            *ms = 1;
    }
    return 0;
}

/* Code one candidate chunk on a copy of the handle. The copy is left holding
 * the candidate's end state, so the winning trial can be adopted without coding
 * the chunk again. `sse_cap` is the running winner's total error, or -1 for the
 * first candidate; a candidate pruned against it returns KAC_TRIAL_PRUNED. */
static int trial_chunk(kac_t *restrict g, kac_t *restrict tr, unsigned len, int tier, int ms,
                       unsigned order, int xmode, int64_t *restrict sse, uint32_t *restrict clip,
                       size_t *restrict bytes, int64_t sse_cap, kac_chan_tot *restrict right_tot)
{
    int64_t  sse_ms = 0;
    uint32_t clip_ms = 0;
    size_t   got     = 1u;
    int      rc;

    probe_copy(tr, g);
    if (kac_use_tier(tr, tier) != 0)
        return KAC_E_ARG;
    chunk_begin(tr, ms, order, xmode);
    tr->alt_out[0] = kac_tier_byte_pack(tier, ms, order, xmode);
    if (ms)
        kac_ms_split(tr->sbuf[0], tr->sbuf[1], len);
    rc = encode_slices(tr, g, tr->alt_out, len, ms, &got, &sse_ms, &clip_ms, sse_cap, right_tot);
    if (rc != 0)
        return rc;
    *bytes = got;
    if (ms) {
        /* Mid/side totals are the merged residual energy, measured against the
         * original samples rather than the split ones. */
        *sse  = g->sse + sse_ms;
        *clip = g->clip + clip_ms;
    } else {
        *sse  = tr->sse;
        *clip = tr->clip;
    }
    return 0;
}

/* Code the cross candidate in left/right form by reusing the left channel of
 * the winning order trial: the cross state only changes the right channel, so
 * the left state, bytes and levels are the winner's. The right channel starts
 * from the chunk's entry state and replaces its non-cross totals. */
static int trial_chunk_cross(kac_t *restrict g, const kac_t *restrict win, unsigned len, int tier,
                             unsigned order, const kac_chan_tot *restrict right,
                             int64_t *restrict sse, uint32_t *restrict clip, size_t *restrict bytes,
                             int64_t sse_cap, kac_t *restrict tr)
{
    const unsigned n    = g->n;
    const unsigned nsl  = (len + n - 1u) / n;
    const uint32_t pos0 = g->pos;
    const unsigned mode = kac_mode_pack(order, 1, 0);
    unsigned at, c;

    *tr = *win;
    tr->alt_out[0] = kac_tier_byte_pack(tier, 0, order, 1);
    tr->order      = order;
    tr->xmode      = 1;
    tr->blk_ms     = 0;
    for (c = 0; c < (unsigned)g->channels; c++) {
        tr->ctx[c].order = order;
        tr->ctx[c].mode  = mode;
        tr->ctx[c].xon   = 1;
        tr->ctx[c].xpush = (c == 1u && g->channels == KAC_MAX_CHANNELS) ? 1 : 0;
    }
    tr->ch[1] = g->ch[1];
    kac_ch_trim(&tr->ch[1], order);
    tr->x = g->x;
    tr->sse -= right->sse;
    tr->clip -= right->clip;
    tr->w_limit -= right->wlim;
    tr->pred_over -= right->pred_over;
    if (g->loop_end > g->loop_start && g->loop_start >= pos0 && g->loop_start < pos0 + len)
        tr->loop_snap[0].mode = mode;
    for (at = 0; at < len; at += n) {
        unsigned       take = len - at;
        kac_chan_share one = {0};
        int            rc;

        if (take > n)
            take = n;
        rc = code_channel_slices(tr, 1u, tr->alt_out + 1u, pos0, at, take, 0, &one, NULL, NULL);
        if (rc != 0)
            return rc;
        channel_merge(tr, 1u, &one);
        if (sse_cap >= 0 && tr->sse >= sse_cap)
            return KAC_TRIAL_PRUNED;
    }
    *sse   = tr->sse;
    *clip  = tr->clip;
    *bytes = 1u + (size_t)nsl * (size_t)g->channels * KAC_SLICE_SIZE;
    return 0;
}

/* Closed-loop order and cross trial at the chosen tier and form: the chunk is
 * coded once per order on a copy, and the least error wins. The cross flag is
 * tried on the winning order, and only in the left/right form. The winner is
 * returned as a handle state, so the caller adopts it instead of coding again.
 * Each later trial is bounded by the best error so far and may stop early. */
static int pick_chunk_modes(kac_t *restrict g, unsigned len, int tier, int ms,
                            kac_t *restrict win, int64_t *restrict win_sse,
                            uint32_t *restrict win_clip, size_t *restrict win_bytes)
{
    static const unsigned cand[4] = {2u, 4u, 6u, 8u};
    int64_t    best       = -1;
    unsigned   best_order = KAC_MEASURE_ORDER;
    kac_chan_tot best_right = {0, 0u, 0u, 0u};
    unsigned   i;
    int        rc;
    kac_t      tmp;

    *win_bytes = 1u;
    for (i = 0; i < 4u; i++) {
        int64_t      sse;
        uint32_t     clip;
        size_t       bytes;
        kac_chan_tot right;

        rc = trial_chunk(g, &tmp, len, tier, ms, cand[i], 0, &sse, &clip, &bytes, best, &right);
        if (rc == KAC_TRIAL_PRUNED)
            continue;
        if (rc != 0)
            return rc;
        if (best < 0 || sse < best) {
            best       = sse;
            best_order = cand[i];
            *win       = tmp;
            *win_sse   = sse;
            *win_clip  = clip;
            *win_bytes = bytes;
            best_right = right;
        }
    }
    if (!ms && g->channels == KAC_MAX_CHANNELS) {
        int64_t  sse;
        uint32_t clip;
        size_t   bytes;

        rc = trial_chunk_cross(g, win, len, tier, best_order, &best_right, &sse, &clip, &bytes,
                               best, &tmp);
        if (rc == KAC_TRIAL_PRUNED)
            return 0;
        if (rc != 0)
            return rc;
        if (sse < best) {
            *win       = tmp;
            *win_sse   = sse;
            *win_clip  = clip;
            *win_bytes = bytes;
        }
    }
    return 0;
}

/* Emit [tier byte][slices] of the chunk the trials settled on, and adopt its end
 * state. An index point records the state the chunk starts in, which is the
 * handle before the adoption with this chunk's modes applied. */
static int emit_block(kac_t *restrict g, kac_t *restrict scratch, const kac_t *restrict win,
                      uint8_t *restrict out, unsigned len, int ms, uint32_t pos0,
                      size_t bytes, int64_t win_sse, uint32_t win_clip)
{
    unsigned i;

    if (g->snap_on) {
        int rc;

        probe_copy(scratch, g);
        chunk_begin(scratch, ms, win->order, win->xmode);
        rc = index_snap_block(scratch);
        if (rc != 0)
            return rc;
    }
    *g = *win;
    if (ms) {
        /* Mid/side totals are the merged residual energy the trial measured
         * against the original samples; the copy's own sum is in the split
         * domain and means nothing for them. */
        g->sse  = win_sse;
        g->clip = win_clip;
    }
    g->pos = pos0 + len;
    for (i = 0; i < bytes; i++)
        out[i] = g->alt_out[i];
    return 0;
}

/* Encode one chunk: measure, pick tier and form, trial order and cross, code,
 * then run the outer loop. Pinned tier with no form search skips measurement.
 * Tier changes swap tables; LMS state is continuous, so no signalling is
 * needed beyond the tier byte. */
static int encode_block(kac_t *restrict g, uint8_t *restrict out, unsigned len,
                        size_t *restrict outbytes)
{
    int      tier, prefer = 0;
    size_t   aim_bytes;
    int      ms = 0;
    int      rc;
    uint32_t pos0;
    uint32_t k     = 0;
    size_t   bytes = 0;
    int64_t  win_sse  = 0;
    uint32_t win_clip = 0;
    kac_t    probe; /* the trials' working copy */
    kac_t    win;   /* the chunk state the winning trial leaves */

    if (len == 0 || len > KAC_CHUNK_SAMPLES)
        return KAC_E_ARG;

    pos0 = g->pos;
    if (index_point_at(g, pos0, &k)) {
        /* The tier byte precedes its slices, at a known data offset. */
        if (!g->index_off || (size_t)k >= g->index_off_entries)
            return KAC_E_INDEX;
        g->index_off[k] = (uint32_t)g->data_bytes + 1u; /* first slice, past the tier byte */
    }

    if (g->vbr_mode == KAC_VBR_OFF && (g->ms_mode != KAC_MS_AUTO || g->form == KAC_FORM_NONE)) {
        /* Pinned tier with neither tier nor form left to measure: the form is
         * forced by -m, or the level's form column is none. This is the
         * low-delay path. */
        tier = g->tier;
        ms   = (g->channels == 2 && g->ms_mode == KAC_MS_MS) ? 1 : 0;
        if (kac_use_tier(g, tier) != 0)
            return KAC_E_ARG;
    } else {
        rc = measure_window(g, &probe, out, len);
        if (rc != 0)
            return rc;
        abr_seed(g);
        tier = vbr_pick(g, g->vbr_psnr - ladder_drop_mdb(g));
        prefer = tier;
        if (g->vbr_mode == KAC_VBR_ABR) {
            rc = abr_measure_missing(g, &probe, out, len);
            if (rc != 0)
                return rc;
            tier = abr_budget_pick(g, pos0, len, prefer);
        }
        if (kac_use_tier(g, tier) != 0)
            return KAC_E_ARG;
        rc = pick_form(g, &probe, tier, out, len, g->tier_psnr[tier], &ms);
        if (rc != 0)
            return rc;
    }
    rc = pick_chunk_modes(g, len, tier, ms, &win, &win_sse, &win_clip, &bytes);
    if (rc != 0)
        return rc;
    rc = emit_block(g, &probe, &win, out, len, ms, pos0, bytes, win_sse, win_clip);
    if (rc != 0)
        return rc;

    /* Run the mode's outer loop after the per-block engine. */
    aim_bytes = bytes;
    if (g->vbr_mode == KAC_VBR_ABR) {
        int delta = (int)abr_tier_cost(g, tier, len) - (int)abr_tier_cost(g, prefer, len);

        /* Aim keeps steering on the tier it chose; only the difference is budget credit. */
        g->vbr_n += delta;
        aim_bytes -= (size_t)delta;
    }
    if (g->vbr_mode == KAC_VBR_V || g->vbr_mode == KAC_VBR_ABR)
        vbr_loop(g, bytes, pos0, len, tier, aim_bytes);

    g->blk_count++;
    g->data_bytes += bytes;
    if (pos0 == 0u) {
        /* Header Tier is block 0's whole tier byte. */
        g->tier    = tier;
        g->blk0_byte = out[0];
    }
    *outbytes = bytes;
    return 0;
}

static size_t emit_preamble_placeholder(kac_t *restrict g, uint8_t *restrict out)
{
    size_t p = preamble_bytes(g);
    size_t i;
    for (i = 0; i < p; i++)
        out[i] = 0;
    g->prefix_done = 1;
    return p;
}

/* Leading bytes: a file gets a placeholder the caller patches, a stream gets
 * none because kac_write_stream_preamble() supplies them. */
static size_t emit_prefix(kac_t *restrict g, uint8_t *restrict out)
{
    if (g->prefix_done)
        return 0;
    if (g->stream) {
        g->prefix_done = 1;
        return 0;
    }
    return emit_preamble_placeholder(g, out);
}

/* Take `take` interleaved samples into the block buffer at `fill`, and fold
 * them into the peak the reported PSNR is measured against. */
static void collect(kac_t *restrict g, const int16_t *restrict pcm, uint32_t take)
{
    const unsigned chn    = (unsigned)g->channels;
    const int      stereo = (chn == 2);
    uint32_t       i;

    for (i = 0; i < take; i++) {
        int32_t l               = pcm[(size_t)i * chn];
        int32_t r               = stereo ? pcm[(size_t)i * chn + 1] : 0;
        g->sbuf[0][g->fill + i] = (int16_t)l;
        if (stereo)
            g->sbuf[1][g->fill + i] = (int16_t)r;
        if (l < 0)
            l = -l;
        if (r < 0)
            r = -r;
        if (l > g->peak)
            g->peak = (int32_t)l;
        if (r > g->peak)
            g->peak = (int32_t)r;
    }
}

static int feed(kac_t *restrict g, const int16_t *restrict pcm, uint32_t frames,
                uint8_t *restrict out, size_t *restrict outlen)
{
    size_t written = 0;

    if (!g || !out || !outlen || !pcm)
        return KAC_E_ARG;
    if (g->state != KAC_STATE_READY)
        return KAC_E_ARG;
    written = emit_prefix(g, out);

    while (frames > 0) {
        unsigned space = g->chunk_samples - g->fill;
        uint32_t take  = (frames < space) ? frames : space;

        collect(g, pcm, take);
        pcm += (size_t)take * g->channels;
        frames -= take;
        g->fill += take;
        g->total_in += take;
        if (g->total_in > KAC_MAX_TOTAL)
            return KAC_E_TOTAL;
        if (g->fill == g->chunk_samples) {
            size_t got = 0;
            int    rc  = encode_block(g, out + written, g->chunk_samples, &got);

            if (rc != 0)
                return rc;
            written += got;
        }
    }
    *outlen = written;
    return (int)written;
}

int kac_encode_buffer_interleaved(kac_t *restrict g, const int16_t *restrict pcm, uint32_t frames,
                                  uint8_t *restrict out, size_t *restrict outlen)
{
    return feed(g, pcm, frames, out, outlen);
}

int kac_encode_flush(kac_t *restrict g, uint8_t *restrict out, size_t *restrict outlen)
{
    size_t written = 0;

    if (!g || !out || !outlen)
        return KAC_E_ARG;
    if (g->state != KAC_STATE_READY)
        return KAC_E_ARG;
    written = emit_prefix(g, out);
    if (g->total_in == 0)
        return KAC_E_TOTAL;
    if (g->loop_end > g->loop_start && (g->loop_start >= g->total_in || g->loop_end > g->total_in))
        return KAC_E_LOOP;

    if (g->fill > 0) {
        /* Only real samples are coded; zero residual fills the rest. A file's
         * reader never reaches it, a stream decodes it as tail padding. */
        size_t got = 0;
        int    rc  = encode_block(g, out + written, g->fill, &got);
        if (rc != 0)
            return rc;
        written += got;
        g->fill = 0;
    }

    /* A loop snapshot can only be validated after the block containing
     * LoopStart has been coded, which is past the trailing block. */
    if (g->loop_end > g->loop_start && !g->loop_snap_valid)
        return KAC_E_LOOP;

    if (g->stride != 0) {
        uint32_t entries = index_entries(g);
        uint32_t k;
        size_t   snap_bytes = (size_t)entries * kac_snapset_bytes(g->channels);
        if (!g->index_store || snap_bytes > g->index_store_bytes)
            return KAC_E_INDEX;
        for (k = 0; k < entries; k++) {
            /* KAC_SPEC.md Section 3.4: the tier byte in front of each block fixes the
             * offsets, so they were recorded block by block while encoding. */
            if (!g->index_off || (size_t)k >= g->index_off_entries)
                return KAC_E_INDEX;
            kac_put32(out + written + (size_t)k * 4u, g->index_off[k]);
        }
        written += (size_t)entries * 4u;
        {
            size_t i;
            for (i = 0; i < snap_bytes; i++)
                out[written + i] = g->index_store[i];
        }
        written += snap_bytes;
    }
    g->state = KAC_STATE_FLUSHED;
    *outlen  = written;
    return (int)written;
}

/* 36-byte header shared by file and stream. A stream zeroes lengths, clears
 * SEEK/LOOP, puts its chunk length in IndexStride, and carries only INIT. */
static void write_header(const kac_t *restrict g, uint8_t *restrict buf, int stream)
{
    int looping = (!stream && g->loop_end > g->loop_start);
    /* The flag says the file may carry mid/side somewhere, so a decoder that
     * cannot decode it refuses the file. Block 0's actual form is in its byte. */
    int coded = (g->channels == 2 && g->ms_mode != KAC_MS_LR);
    buf[0]    = 'K';
    buf[1]    = 'A';
    buf[2]    = 'C';
    buf[3]    = 0;
    buf[4]    = (uint8_t)KAC_VERSION;
    buf[5] =
        (uint8_t)((g->init_snap_valid ? KAC_FLAG_INIT : 0u) | (looping ? KAC_FLAG_LOOP : 0u) |
                  ((!stream && g->stride != 0) ? KAC_FLAG_SEEK : 0u) | (coded ? KAC_FLAG_MS : 0u));
    buf[6] = (uint8_t)g->channels;
    buf[7] = g->blk0_byte; /* block 0's whole tier byte */
    kac_put32(buf + 8, (uint32_t)g->samplerate);
    kac_put32(buf + 12, stream ? 0u : g->total_in);
    kac_put32(buf + 16, looping ? g->loop_start : 0u);
    kac_put32(buf + 20, looping ? g->loop_end : 0u);
    /* DataBytes is the sum of the block walk, not a closed form. */
    kac_put32(buf + 24, stream ? 0u : (uint32_t)g->data_bytes);
    /* A stream states its chunk length here; a file states its seek stride. */
    kac_put32(buf + 28, stream ? g->chunk_samples : g->stride);
    kac_put32(buf + 32, stream ? 0u : index_entries(g));
}

/* Snapshot order follows the flags: INIT, then LOOP. A stream never has LOOP.
 * Each state set is one record per channel plus the pair's cross record. */
static void write_snaps(const kac_t *restrict g, uint8_t *restrict buf, int stream)
{
    size_t   off = KAC_HDR_SIZE;
    unsigned c;
    /* An empty file still states the state it starts from; it has no block 0
     * byte to quote, so the record says order 4, left/right, mono. */
    unsigned mode = g->blk0_byte ? kac_mode_of_tier_byte(g->blk0_byte) : kac_mode_pack(4u, 0, 0);

    if (g->init_snap_valid) {
        for (c = 0; c < (unsigned)g->channels; c++) {
            kac_snap s = g->init_snap[c];

            s.mode = (uint8_t)mode;
            kac_snap_write(buf + off + (size_t)c * KAC_SNAP_SIZE, &s);
        }
        if (g->channels == KAC_MAX_CHANNELS) {
            int16_t zw[KAC_XTAPS] = {0};
            int     ms           = (int)((mode >> 3) & 1u);

            if (g->init_xvalid && !ms)
                kac_xsnap_store(buf + off + (size_t)g->channels * KAC_SNAP_SIZE, g->init_xsnap.h,
                                g->init_xsnap.w, 1, ((mode >> 2) & 1u) != 0u);
            else
                kac_xsnap_store(buf + off + (size_t)g->channels * KAC_SNAP_SIZE, zw, zw, 0, 0);
        }
        off += kac_snapset_bytes(g->channels);
    }
    if (!stream && g->loop_end > g->loop_start) {
        unsigned lm   = (unsigned)g->loop_snap[0].mode;
        int      cross = ((lm >> 2) & 1u) != 0u;

        for (c = 0; c < (unsigned)g->channels; c++)
            kac_snap_write(buf + off + (size_t)c * KAC_SNAP_SIZE, &g->loop_snap[c]);
        if (g->channels == KAC_MAX_CHANNELS)
            kac_xsnap_store(buf + off + (size_t)g->channels * KAC_SNAP_SIZE, g->loop_xsnap.h,
                            g->loop_xsnap.w, ((lm >> 3) & 1u) == 0u, cross && ((lm >> 3) & 1u) == 0u);
    }
}

int kac_write_preamble(const kac_t *restrict g, uint8_t *restrict buf, size_t *restrict len)
{
    if (!g || !buf || !len)
        return KAC_E_ARG;
    if (g->state != KAC_STATE_FLUSHED)
        return KAC_E_ARG;
    write_header(g, buf, 0);
    write_snaps(g, buf, 0);
    *len = preamble_bytes(g);
    return 0;
}

int kac_write_stream_preamble(const kac_t *restrict g, uint8_t *restrict buf, size_t *restrict len)
{
    if (!g || !buf || !len)
        return KAC_E_ARG;
    if (!g->stream || (g->state != KAC_STATE_READY && g->state != KAC_STATE_FLUSHED))
        return KAC_E_ARG;
    /* The header's Tier field is block 0's tier and form, and those are settled
     * only when block 0 has been coded. */
    if (g->blk_count == 0u)
        return KAC_E_ARG;
    write_header(g, buf, 1);
    write_snaps(g, buf, 1);
    *len = preamble_bytes(g);
    return 0;
}

unsigned kac_get_tier(const kac_t *restrict g)
{
    return (unsigned)g->tier;
}

int kac_set_quality(kac_t *restrict g, int level)
{
    if (!g || g->state != KAC_STATE_FRESH)
        return KAC_E_ARG;
    if (level < 0 || level > KAC_QUALITY_MAX)
        return KAC_E_ARG;
    g->quality = level;
    return 0;
}

int kac_set_report(kac_t *restrict g, int enable)
{
    if (!g || g->state != KAC_STATE_FRESH)
        return KAC_E_ARG;
    g->report = enable ? 1 : 0;
    return 0;
}

int kac_set_brute(kac_t *restrict g, unsigned level)
{
    if (!g || g->state != KAC_STATE_FRESH)
        return KAC_E_ARG;
    if (level > 2u)
        return KAC_E_ARG;
    g->brute_level = level;
    return 0;
}

int kac_set_ms_mode(kac_t *restrict g, int mode)
{
    if (!g || g->state != KAC_STATE_FRESH)
        return KAC_E_ARG;
    if (mode != KAC_MS_AUTO && mode != KAC_MS_LR && mode != KAC_MS_MS)
        return KAC_E_ARG;
    g->ms_mode = mode;
    return KAC_OK;
}

unsigned kac_get_quality(const kac_t *restrict g)
{
    return (unsigned)g->quality;
}
uint32_t kac_get_total(const kac_t *restrict g)
{
    return g->total_in;
}
double kac_get_brate(const kac_t *restrict g)
{
    if (!g || g->tier < KAC_TIER_MIN || g->tier > KAC_TIER_MAX)
        return 0.0; /* the tier is not fixed before kac_init_params */
    return 64.0 / (double)kac_tiers[(unsigned)g->tier - 1u].n;
}
double kac_get_psnr(const kac_t *restrict g)
{
    int32_t mdb;

    if (g->sse <= 0 || g->peak <= 0 || g->total_in == 0)
        return 99.0;
    mdb = 2 * kac_log10_mdb((uint64_t)g->peak) +
          kac_log10_mdb((uint64_t)g->total_in * (uint64_t)g->channels) -
          kac_log10_mdb((uint64_t)g->sse);
    if (mdb >= KAC_MDB_MAX)
        return 99.0;
    return (double)mdb / 1000.0;
}
double kac_get_clip_rate(const kac_t *restrict g)
{
    double n = (double)g->total_in * g->channels;
    return (n > 0.0) ? (double)g->clip / n : 0.0;
}
double kac_get_pred_over_rate(const kac_t *restrict g)
{
    double n = (double)g->total_in * g->channels;
    return (n > 0.0) ? (double)g->pred_over / n : 0.0;
}
double kac_get_w_limit_rate(const kac_t *restrict g)
{
    double n = (double)g->total_in * g->channels;
    return (n > 0.0) ? (double)g->w_limit / n : 0.0;
}

/* First report item: what the file actually cost. */
double kac_get_brate_achieved(const kac_t *restrict g)
{
    double ns;
    if (!g || g->n == 0 || g->total_in == 0)
        return 0.0;
    ns = (double)g->total_in * (double)g->channels;
    return (ns > 0.0) ? (double)g->data_bytes * 8.0 / ns : 0.0;
}

/* Second report item: how far the file sits from its nominal point, in the
 * mode's own unit (dB for -V, bit/sample for --abr). A quality target that
 * saturates at either end of the ladder shows up here and nowhere else. */
double kac_get_vbr_offset(const kac_t *restrict g)
{
    if (!g || g->vbr_mode == KAC_VBR_OFF)
        return 0.0;
    if (g->vbr_mode == KAC_VBR_V)
        return kac_get_psnr(g) - (double)g->vbr_target / 1000.0;
    return kac_get_brate_achieved(g) - (double)g->vbr_target / 1000.0;
}

int kac_get_vbr_mode(const kac_t *restrict g)
{
    return g ? g->vbr_mode : KAC_VBR_OFF;
}

double kac_get_vbr_target(const kac_t *restrict g)
{
    /* the field is milli-scaled; the caller's unit is not */
    return g ? (double)g->vbr_target / 1000.0 : 0.0;
}

unsigned kac_get_vbr_nominal_tier(const kac_t *restrict g)
{
    if (!g || g->vbr_mode == KAC_VBR_OFF)
        return 0u;
    if (g->vbr_mode == KAC_VBR_V)
        return kac_v_nominal_tier1000(g->vbr_n);
    /* vbr_target is in milli-bit per sample, the unit kac_tier_for_brate_mb
     * takes; kac_tier_for_brate() is the double-valued wrapper and would read
     * it as bit per sample. */
    return (unsigned)kac_tier_for_brate_mb(g->vbr_target);
}

uint32_t kac_get_data_bytes(const kac_t *restrict g)
{
    if (!g || g->n == 0)
        return 0u;
    return (uint32_t)g->data_bytes;
}
