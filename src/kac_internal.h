/* kac_internal.h -- definitions shared by the encoder and the decoder: tables,
 * prediction, step, saturation and the little endian byte helpers. */
#ifndef KAC_INTERNAL_H
#define KAC_INTERNAL_H

#include <stddef.h>
#include <stdint.h>

/* Arithmetic right shift of negative values is implementation-defined in C99,
 * not undefined: the prediction and the weight update rely on it. */
typedef char kac_assert_arith_shift[((-1 >> 1) == -1) ? 1 : -1];
typedef char kac_assert_i32[(sizeof(int32_t) == 4) ? 1 : -1];

/* The per-sample kernels are always inlined: a call on the sample path would
 * break the rule that the sample loop executes no call (Section 4.6). */
#if defined(__GNUC__)
#define KAC_INLINE static inline __attribute__((always_inline))
/* A single-call helper GCC would otherwise fold into its caller's frame. */
#define KAC_NOINLINE __attribute__((noinline))
#else
#define KAC_INLINE static inline
#define KAC_NOINLINE
#endif

#include "kac_dqt.h"

/* One tier: amplitude width w and slice length n. The array index is the tier
 * identity; the stream carries tier number i + 1. */
typedef struct {
    unsigned w, n;
} kac_tier;

/* Format tiers T1..T7. For every full slice, 64 bits over n samples make the
 * rate (64/60)*w. T7 leaves four spare bits and is the top of the ladder. */
#define KAC_TIER_MIN 1
#define KAC_TIER_MAX 7

/* Tiers a run may pin: T1 and T7 exist for the format and harnesses, but each
 * is only useful where a block's own level chooses it. */
#define KAC_TIER_FIXED_MIN 2
#define KAC_TIER_FIXED_MAX 6

/* Slice rankings split a block into the weakest KAC_BAND_PCT, the middle, and
 * the strongest share. The middle is the choice reading; T1 and T7 are gated on
 * the weak and strong ends. A file block is at most 960 samples and a slice is
 * at least 8, so KAC_BAND_KMAX covers 20 % of 120 slices. */
#define KAC_BAND_PCT 20u

/* Share at each end used by the floor and top-tier gates. */
#define KAC_GATE_PCT 5u

#define KAC_BAND_KMAX 24u

/* The widest the residual path search ever runs: paths kept per sample and the
 * longest trace walked back. A handle uses its quality level, or the brute
 * level when one is asked for. */
#define KAC_BEAM_WIDTH 12u
#define KAC_MAX_SLICE 60u
#define KAC_BEAM_NODES (KAC_MAX_SLICE * KAC_BEAM_WIDTH * 2u + 1u)

/* Encoder search effort: level 0 is hardest. The table in kac_init_params()
 * states every setting a level uses, and the two brute settings are rows of the
 * same table. Level 0 reads every tier by real coding; the levels above it read
 * tiers from the approximate pass. */
#define KAC_QUALITY_MAX 10

/* Default effort: estimated tier readings, and a channel form estimated over
 * eight candidate rows. */
#define KAC_QUALITY_DEFAULT 3

/* Per-tier correction for a reading, in milli-dB, in whole hundreds: the
 * offset that makes the reading equal the level a block actually delivers at
 * that tier. One row per quality level, because the emission search differs by
 * level and the offset is a property of that search. Measured block by block
 * for V2 on six real tracks (66527, 66611, 67925, 71340, 71346, 71617), 655360
 * frames each, 781 blocks per track: for every emitted block the reading of the
 * tier it was emitted at and the level a decoder actually delivers, gap =
 * delivered minus reading, cell = mean gap rounded to the nearest 100, halves
 * up. Blocks whose reading or delivery is the exact sentinel 99000, or with a
 * gap beyond 20000, are left out. Rows 0..6 and the brute row were measured
 * with the tier pinned (every block emitted at every tier); the emission trial
 * now searches order and cross channel use, so these gaps are larger than
 * v1's. Level 10's plain estimate is no longer the same coding as its emission
 * search, so its row is no longer zero. Levels 7..10 have no form search and a
 * pinned tier takes the low-delay path without readings, so those rows were
 * sampled with -V 0..9, which reads the tier each block is actually chosen at. The last row is the
 * brute search: brute 1 and brute 2 gaps differ by at most 100 mdB per tier,
 * and the row is the mean of both settings' gaps. */
static const int32_t kac_est_fix_mdb[KAC_QUALITY_MAX + 2][KAC_TIER_MAX] = {
    {2500, 2600, 2200, 1900, 1600, 1600, 1500}, /* 0: real coding, cheapest search */
    {2500, 2500, 2100, 1800, 1700, 1600, 1500}, /* 1 */
    {2500, 2500, 2200, 1800, 1600, 1600, 1500}, /* 2 */
    {2400, 2500, 2100, 1800, 1700, 1600, 1500}, /* 3 */
    {1800, 2000, 1800, 1500, 1400, 1300, 1300}, /* 4 */
    {3700, 2300, 1500, 1200, 1100, 1200, 1100}, /* 5 */
    {3100, 1400, 1000, 900, 900, 900, 800},     /* 6 */
    {2600, 1300, 1000, 1100, 1200, 1000, 500},  /* 7 */
    {7800, 4600, 2200, 1800, 1600, 1600, 600},  /* 8 */
    {7900, 4600, 2200, 1800, 1600, 1600, 500},  /* 9 */
    {1500, 1200, 800, 1000, 1100, 1300, 500},   /* 10 */
    {2500, 2600, 2300, 1900, 1700, 1600, 1500}, /* brute 1 and brute 2 */
};

/* Milli-dB a -V level aims below the rung. A weaker search would otherwise spend
 * more bits to hold the same level; the ladder trades a little quality for speed
 * and bits instead. The values are not a straight ramp: a level's delivered
 * level at zero concession wobbles by 0.2 dB, so each entry compensates its own
 * level to keep the delivered ladder descending. */
static const int32_t kac_level_aim_mdb[KAC_QUALITY_MAX + 1] = {0,    500,  650, 350,  550, 650,
                                                               1000, 1000, 950, 1300, 1400};

/* Milli-dB the brute settings aim above the rung, the same knob turned the other
 * way. A brute that met the rung exactly would spend its search on a fraction of
 * a per cent of rate instead of on level, and its search is worth under a tenth
 * of a dB at a pinned tier. A -V rung is a quality target and not a promise, so
 * the overshoot is legitimate; --psnr names the level outright and brute leaves
 * that alone. Measured on the eight-track set at -V 5, this puts both settings
 * 0.27 dB over level 0 for 1.1 % more rate. */
#define KAC_BRUTE_AIM_MDB 300

/* Required mid/side advantage over left/right, in milli-dB, per tier (index 0
 * is unused). The margin grows with tier because the available advantage
 * shrinks; it stays well below a tier step, so it cannot choose the tier. */
static const int32_t kac_ms_margin_mdb[KAC_TIER_MAX + 1] = {0, 0, 0, 250, 500, 750, 1000, 1250};

/* Form-measurement cost, and the value is the axis: a positive value up to
 * KAC_FORM_MAX_ROWS is the number of candidate rows the estimate walks, so
 * adjacent levels are spaced as finely as the table likes. The sentinels sit
 * outside that range, at either end of the cost order. Nothing here changes how
 * the estimator runs, so a level's cost falls whenever its count does. */
#define KAC_FORM_NONE (-2) /* no form search */
#define KAC_FORM_MAX_ROWS 16
#define KAC_FORM_SEP 1000 /* measured for real, then the block is coded again */

/* Beam lag in samples: KAC_LAG_WHOLE keeps every path to the end of the slice,
 * a positive value collapses to the best path that often, and KAC_LAG_NONE
 * marks a level whose width is zero, so no beam runs. */
#define KAC_LAG_WHOLE 0u
#define KAC_LAG_NONE 0xFFFFFFFFu

/* Try a second scalefactor when it is within this percentage of the winner's
 * error; the residual search can change which one wins. */
#define KAC_SF_NEIGHBOR_PCT 25u

/* Sentinel for a tier the window did not measure. No finite reading reaches it. */
#define KAC_UNMEASURED INT32_MIN

static const kac_tier kac_tiers[KAC_TIER_MAX] = {{1, 60}, {2, 30}, {3, 20}, {4, 15},
                                                 {5, 12}, {6, 10}, {7, 8}};

#define KAC_HDR_SIZE 36u
#define KAC_SLICE_SIZE 8u
#define KAC_FLAG_LOOP 0x01u
#define KAC_FLAG_INIT 0x02u
#define KAC_FLAG_SEEK 0x04u
/* The file may carry mid/side chunks. A decoder that cannot decode them must
 * reject the file; a chunk's form is bit 3 of its tier byte, and the header
 * Tier field repeats chunk 0's whole byte. */
#define KAC_FLAG_MS 0x08u
#define KAC_TIER_MASK 0x07u
#define KAC_BLOCK_MS 0x08u       /* bit 3: this chunk carries mid/side */
#define KAC_BLOCK_ORDER 0x30u    /* bits 4-5: order code 0..3 = 2/4/6/8 taps */
#define KAC_BLOCK_ORD_SHIFT 4u
#define KAC_BLOCK_RESERVED 0x40u /* bit 6: reserved, must be zero */
#define KAC_BLOCK_XCROSS 0x80u   /* bit 7: cross-channel prediction */
#define KAC_FLAG_RESERVED 0xF0u
#define KAC_VERSION 2u

/* Predictor shape. Eight taps are the state; a chunk's effective order is 2, 4,
 * 6 or 8 and the live taps are always the newest `order` of the eight. */
#define KAC_TAPS 8u
#define KAC_XTAPS 4u
/* Samples one pass of the decoder's delay line carries. The scratch window
 * holds the history taps plus this many new samples (Section 4.1); it is one
 * slice, so every segment is a single pass. */
#define KACDEC_WIN KAC_MAX_SLICE
#define KAC_PRED_SHIFT 13
#define KAC_ORDER_MIN 2u
#define KAC_ORDER_MAX 8u

/* One channel record, then one cross record for a stereo pair (Section 3.3). */
#define KAC_SNAP_SIZE 33u
#define KAC_XSNAP_SIZE 16u
#define KAC_MODE_RESERVED 0xF0u
/* The largest state set: every channel's record plus the cross record. */
#define KAC_SNAPSET_MAX (KAC_MAX_CHANNELS * KAC_SNAP_SIZE + KAC_XSNAP_SIZE)
#define kac_snapset_bytes(ch) \
    ((size_t)(ch) * KAC_SNAP_SIZE + ((ch) == 2 ? (size_t)KAC_XSNAP_SIZE : (size_t)0))
/* Maximum block or stream-chunk samples; also the shared buffer length. */
#define KAC_CHUNK_SAMPLES 960u

/* Least sample count divisible by every tier's slice length; per-block runs use
 * multiples of this. */
#define KAC_CHUNK_LCM 120u

/* Samples in a file block: 20 ms rounded to KAC_CHUNK_LCM, capped at 20.5 ms and
 * KAC_CHUNK_SAMPLES; 120 is the floor below about 5.9 kHz. */
static inline unsigned kac_block_for_rate(unsigned rate)
{
    uint64_t target = (uint64_t)rate * 20u / 1000u;
    uint64_t cap    = target + (uint64_t)rate / 2000u;
    uint64_t k      = (target + KAC_CHUNK_LCM / 2u) / KAC_CHUNK_LCM;
    uint64_t kmax   = KAC_CHUNK_SAMPLES / KAC_CHUNK_LCM;

    if (k < 1u)
        k = 1u;
    if (k > kmax)
        k = kmax;
    while (k > 1u && k * KAC_CHUNK_LCM > cap)
        k--;
    if (k * KAC_CHUNK_LCM > cap)
        return KAC_CHUNK_LCM;
    return (unsigned)(k * KAC_CHUNK_LCM);
}

/* Worst-case bytes for one block: tier byte plus a slice per 8 samples per
 * channel (T7 is the narrowest slice). */
#define KAC_BLOCK_BYTES (1u + (KAC_CHUNK_SAMPLES / 8u) * KAC_MAX_CHANNELS * KAC_SLICE_SIZE)

/* Default initial state: a linear extrapolator at the newest two taps, the
 * same prediction version 1's default pair gave. 16383, not 16384: the ratio
 * 16383/8192 is 2 - 2^-13, the scale the tiers were calibrated with. */
#define KAC_INIT_W6 (-8192)
#define KAC_INIT_W7 16383
#define KAC_W_LIM 16383

/* Order code <-> tap count: 0/1/2/3 -> 2/4/6/8. */
static inline unsigned kac_order_of_code(unsigned code)
{
    return 2u * (code & 3u) + 2u;
}

static inline unsigned kac_code_of_order(unsigned order)
{
    return (order - KAC_ORDER_MIN) / 2u;
}

/* A chunk's mode, packed into a snapshot's mode byte: order code in bits 0-1,
 * cross in bit 2, form in bit 3 (Section 3.3). */
static inline unsigned kac_mode_pack(unsigned order, int xcross, int form)
{
    return kac_code_of_order(order) | ((xcross ? 1u : 0u) << 2) | ((form ? 1u : 0u) << 3);
}

/* The same fields taken from a tier byte: bits 4-5, bit 7, bit 3. */
static inline unsigned kac_mode_of_tier_byte(unsigned b)
{
    return ((b & KAC_BLOCK_ORDER) >> KAC_BLOCK_ORD_SHIFT) | (((b >> 7) & 1u) << 2) |
           (((b >> 3) & 1u) << 3);
}

static inline unsigned kac_order_of_mode(unsigned mode)
{
    return kac_order_of_code(mode & 3u);
}

#define KAC_MAX_CHANNELS 2

/* TotalSamples ceiling: keeps DataBytes, the index and the whole file inside
 * signed 32-bit. Encoders must not exceed it; decoders must reject it. */
#define KAC_MAX_TOTAL (1u << 28)

/* A full stereo frame count at that ceiling: its int16 byte size stays inside
 * 32 bits, so (size_t)frames * channels never overflows on any target. */
typedef char kac_assert_frames_ch[(KAC_MAX_TOTAL * KAC_MAX_CHANNELS * 2u <= 0xffffffffu) ? 1 : -1];

/* Negative return codes shared by both ends. */
enum {
    KAC_OK        = 0,
    KAC_E_ARG     = -1,
    KAC_E_MAGIC   = -2,
    KAC_E_VERSION = -3,
    KAC_E_FLAGS   = -4,
    KAC_E_CHANNEL = -5,
    KAC_E_TIER    = -6,
    KAC_E_TOTAL   = -7,
    KAC_E_LOOP    = -8,
    KAC_E_DATA    = -9,
    KAC_E_SIZE    = -10,
    KAC_E_INDEX   = -11,
    KAC_E_RANGE   = -12,
    KAC_E_SNAP    = -13,
    KAC_E_NOLOOP  = -14
};

/* One channel of predictor state: eight weights and the eight newest
 * reconstruction samples, tap 0 the oldest and tap 7 the newest (32 B). */
typedef struct {
    int16_t w[KAC_TAPS];
    int16_t h[KAC_TAPS];
} kac_ch;

/* The pair's cross-channel state: the left channel's dequantized residual
 * levels, newest at h[3], and four weights from lag 1 to lag 4 (16 B). */
typedef struct {
    int16_t h[KAC_XTAPS];
    int16_t w[KAC_XTAPS];
} kac_xch;

/* A snapshot record as the encoder holds it: the two arrays plus the mode byte
 * they belong to. The file layout is 33 bytes with no padding (Section 3.3). */
typedef struct {
    int16_t h[KAC_TAPS];
    int16_t w[KAC_TAPS];
    uint8_t mode;
} kac_snap;

/* The pair's cross record: four taps each way. It has no mode byte; the chunk
 * byte says whether this record is live. */
typedef struct {
    int16_t h[KAC_XTAPS];
    int16_t w[KAC_XTAPS];
} kac_xsnap;

/* How a chain's step runs in a chunk: its order and the snapshot mode byte,
 * whether the cross term joins the prediction, and whether this chain carries
 * the left levels into the cross history (the right channel does). */
typedef struct {
    unsigned order;
    unsigned mode;
    int      xon;
    int      xpush;
} kac_ctx;

/* One chain's state: the own predictor and, on the right channel, the pair's
 * cross state. Both travel through a search together because both adapt. */
typedef struct {
    kac_ch  c;
    kac_xch x;
} kac_est;

/* The "this reading has no level" sentinel, in milli-dB. */
#define KAC_MDB_MAX 99000

/* The highest meaningful target: 14-bit PCM's audio-band signal-to-noise
 * ratio, about 85 dB. Readings can sit above this, up to the no-error sentinel;
 * targets and the aim stop here. */
#define KAC_AIM_MAX_MDB 85000

/* 10*log10(1 + i/256) in milli-dB. Linear interpolation is within 0.5
 * milli-dB; the encoder uses it so its measurements match the decoder bit for
 * bit without a math library. */
static const int16_t kac_log_tab[257] = {
    0,    17,   34,   51,   67,   84,   101,  117,  134,  150,  166,  183,  199,  215,  231,  247,
    263,  279,  295,  311,  327,  342,  358,  374,  389,  405,  420,  435,  451,  466,  481,  496,
    512,  527,  542,  557,  571,  586,  601,  616,  631,  645,  660,  674,  689,  703,  718,  732,
    746,  761,  775,  789,  803,  817,  831,  845,  859,  873,  887,  901,  914,  928,  942,  956,
    969,  983,  996,  1010, 1023, 1036, 1050, 1063, 1076, 1090, 1103, 1116, 1129, 1142, 1155, 1168,
    1181, 1194, 1207, 1220, 1232, 1245, 1258, 1271, 1283, 1296, 1308, 1321, 1333, 1346, 1358, 1371,
    1383, 1395, 1408, 1420, 1432, 1444, 1456, 1469, 1481, 1493, 1505, 1517, 1529, 1541, 1552, 1564,
    1576, 1588, 1600, 1611, 1623, 1635, 1646, 1658, 1669, 1681, 1693, 1704, 1715, 1727, 1738, 1750,
    1761, 1772, 1783, 1795, 1806, 1817, 1828, 1839, 1850, 1862, 1873, 1884, 1895, 1906, 1916, 1927,
    1938, 1949, 1960, 1971, 1981, 1992, 2003, 2014, 2024, 2035, 2045, 2056, 2067, 2077, 2088, 2098,
    2109, 2119, 2129, 2140, 2150, 2160, 2171, 2181, 2191, 2201, 2212, 2222, 2232, 2242, 2252, 2262,
    2272, 2282, 2292, 2302, 2312, 2322, 2332, 2342, 2352, 2362, 2372, 2382, 2391, 2401, 2411, 2421,
    2430, 2440, 2450, 2459, 2469, 2479, 2488, 2498, 2507, 2517, 2526, 2536, 2545, 2555, 2564, 2573,
    2583, 2592, 2601, 2611, 2620, 2629, 2639, 2648, 2657, 2666, 2675, 2685, 2694, 2703, 2712, 2721,
    2730, 2739, 2748, 2757, 2766, 2775, 2784, 2793, 2802, 2811, 2820, 2828, 2837, 2846, 2855, 2864,
    2872, 2881, 2890, 2899, 2907, 2916, 2925, 2933, 2942, 2951, 2959, 2968, 2976, 2985, 2993, 3002,
    3010};

/* 10*log10(v) in milli-dB, for any v up to 2^63. A caller needing 20*log10(v)
 * doubles the result; a quotient is a difference of logs, so no overflow-prone
 * multiply happens. Returns KAC_MDB_MAX for v == 0. */
static inline int32_t kac_log10_mdb(uint64_t v)
{
    int32_t r;
    int     e = 0;
    if (v == 0)
        return KAC_MDB_MAX;
    while (v >= ((uint64_t)1 << 32)) {
        v >>= 1;
        e++;
    }
    while (v < ((uint64_t)1 << 31)) {
        v <<= 1;
        e--;
    }
    {
        uint32_t off = (uint32_t)(v - ((uint64_t)1 << 31)); /* [0, 2^31) */
        int      i   = (int)(off >> 23);                    /* [0, 256) */
        uint32_t f   = off & ((1u << 23) - 1u);
        int32_t  d   = (int32_t)kac_log_tab[i + 1] - (int32_t)kac_log_tab[i];
        r            = (int32_t)kac_log_tab[i] + (int32_t)(((int64_t)d * f) >> 23);
    }
    /* v was scaled into [2^31, 2^32), so v == m * 2^(e + 31) with m in [1, 2)
     * and kac_log_tab holds 10*log10(m). The 31 belongs to the exponent. */
    e += 31;
    /* e*10*log10(2) in milli-dB, to the nearest unit: 30103/10 == 3010.3 */
    return r + (e * 30103 + (e < 0 ? -5 : 5)) / 10;
}

/* One unsigned range check keeps the in-range path to one compare. */
static inline int32_t kac_sat_w(int32_t v)
{
    if ((uint32_t)v + (uint32_t)KAC_W_LIM > (uint32_t)(2 * KAC_W_LIM))
        v = (v > 0) ? KAC_W_LIM : -KAC_W_LIM;
    return v;
}

/* Narrowest slice length: buffer bounds must use it, not the current tier. */
static inline unsigned kac_narrowest_n(void)
{
    unsigned t, n = (unsigned)kac_tiers[0].n;
    for (t = 1u; t < (unsigned)KAC_TIER_MAX; t++)
        if ((unsigned)kac_tiers[t].n < n)
            n = (unsigned)kac_tiers[t].n;
    return n;
}

static inline int32_t kac_clamp16(int32_t s)
{
    if ((uint32_t)s + 32768u > 65535u)
        s = (s > 0) ? 32767 : -32768;
    return s;
}

/* Mid/side pair conversion, in place. Both channels are halved in 16-bit range;
 * merging can exceed the range by one count, so it clamps. */
static inline void kac_ms_split(int16_t *restrict a, int16_t *restrict b, unsigned len)
{
    unsigned i;
    for (i = 0; i < len; i++) {
        int32_t l = a[i], r = b[i];
        a[i] = (int16_t)((l + r) >> 1);
        b[i] = (int16_t)((l - r) >> 1);
    }
}

static inline void kac_ms_merge(int16_t *restrict a, int16_t *restrict b, unsigned len)
{
    unsigned i;
    for (i = 0; i < len; i++) {
        int32_t m = a[i], s = b[i];
        a[i] = (int16_t)kac_clamp16(m + s);
        b[i] = (int16_t)kac_clamp16(m - s);
    }
}

/* One-sided dead zone closure on the residual, before the step scale: the >>4
 * shift floors, so a residual of 1..15 must still move the weights by one. */
static inline int32_t kac_step_dz(int32_t residual)
{
    int32_t d = residual >> 4;
    d += ((unsigned)residual - 1u < 15u);
    return d;
}

/* The 4/N step scale: the total weight change per sample stays comparable as
 * the tap count changes. Each order has its own constant scale; the division
 * truncates toward zero, as C99 `/` does. */
static inline int32_t kac_step_scale(int32_t d, unsigned order)
{
    switch (order) {
    case 2u:
        return d * 2;
    case 4u:
        return d;
    case 6u:
        return (int32_t)(((int64_t)d * 4) / 6);
    case 8u:
        return d / 2;
    default:
        return (int32_t)(((int64_t)d * 4) / (int64_t)order);
    }
}

/* Own prediction at any order. The encoder's searches run this form, where the
 * trip count may follow the order; the decoder uses the four kernels below,
 * whose tap count and divisor are compile-time constants. */
static inline int32_t kac_predict_ord(const kac_ch *restrict c, unsigned order)
{
    int64_t  acc = 0;
    unsigned k, first = KAC_TAPS - order;

    for (k = first; k < KAC_TAPS; k++)
        acc += (int64_t)c->w[k] * (int64_t)c->h[k];
    return (int32_t)(acc >> KAC_PRED_SHIFT);
}

/* Own prediction sum before the shift, for the search paths.
 * The live taps are the newest order; orders 2, 4, 6 and 8 are fixed tap
 * sets, and every product is widened before it is added. */
static inline int64_t kac_own_dot(const kac_ch *restrict c, unsigned order)
{
    switch (order) {
    case 2u:
        return (int64_t)c->w[6] * c->h[6] + (int64_t)c->w[7] * c->h[7];
    case 4u:
        return (int64_t)c->w[4] * c->h[4] + (int64_t)c->w[5] * c->h[5] +
               (int64_t)c->w[6] * c->h[6] + (int64_t)c->w[7] * c->h[7];
    case 6u:
        return (int64_t)c->w[2] * c->h[2] + (int64_t)c->w[3] * c->h[3] +
               (int64_t)c->w[4] * c->h[4] + (int64_t)c->w[5] * c->h[5] +
               (int64_t)c->w[6] * c->h[6] + (int64_t)c->w[7] * c->h[7];
    case 8u:
        return (int64_t)c->w[0] * c->h[0] + (int64_t)c->w[1] * c->h[1] +
               (int64_t)c->w[2] * c->h[2] + (int64_t)c->w[3] * c->h[3] +
               (int64_t)c->w[4] * c->h[4] + (int64_t)c->w[5] * c->h[5] +
               (int64_t)c->w[6] * c->h[6] + (int64_t)c->w[7] * c->h[7];
    default:
        return 0;
    }
}

/* The cross term: four taps over the left channel's dequantized residual
 * levels, lags 1 to 4. */
static inline int32_t kac_xpredict(const kac_xch *restrict x)
{
    int64_t acc = (int64_t)x->w[0] * x->h[0] + (int64_t)x->w[1] * x->h[1] +
                  (int64_t)x->w[2] * x->h[2] + (int64_t)x->w[3] * x->h[3];

    return (int32_t)(acc >> KAC_PRED_SHIFT);
}

static inline void kac_ch_push(kac_ch *restrict c, int32_t s)
{
    unsigned k;

    for (k = 0; k + 1u < KAC_TAPS; k++)
        c->h[k] = c->h[k + 1u];
    c->h[KAC_TAPS - 1u] = (int16_t)s;
}

static inline void kac_xch_push(kac_xch *restrict x, int32_t level)
{
    unsigned k;

    for (k = 0; k + 1u < KAC_XTAPS; k++)
        x->h[k] = x->h[k + 1u];
    x->h[KAC_XTAPS - 1u] = (int16_t)level;
}

/* Own weights of a live tap set adapt from the residual. Orders 2, 4, 6 and 8
 * each name a fixed tap suffix, so every tap is updated without a trip count
 * that follows the order. */
static inline void kac_own_adapt(kac_ch *restrict c, unsigned order, int32_t residual)
{
    int32_t dz = kac_step_dz(residual);

    switch (order) {
    case 2u: {
        int32_t d  = kac_step_scale(dz, 2u);
        int32_t d6 = (c->h[6] < 0) ? -d : d;
        int32_t d7 = (c->h[7] < 0) ? -d : d;

        c->w[6] = (int16_t)kac_sat_w((int32_t)c->w[6] + d6);
        c->w[7] = (int16_t)kac_sat_w((int32_t)c->w[7] + d7);
        break;
    }
    case 4u: {
        int32_t d  = kac_step_scale(dz, 4u);
        int32_t d4 = (c->h[4] < 0) ? -d : d;
        int32_t d5 = (c->h[5] < 0) ? -d : d;
        int32_t d6 = (c->h[6] < 0) ? -d : d;
        int32_t d7 = (c->h[7] < 0) ? -d : d;

        c->w[4] = (int16_t)kac_sat_w((int32_t)c->w[4] + d4);
        c->w[5] = (int16_t)kac_sat_w((int32_t)c->w[5] + d5);
        c->w[6] = (int16_t)kac_sat_w((int32_t)c->w[6] + d6);
        c->w[7] = (int16_t)kac_sat_w((int32_t)c->w[7] + d7);
        break;
    }
    case 6u: {
        int32_t d  = kac_step_scale(dz, 6u);
        int32_t d2 = (c->h[2] < 0) ? -d : d;
        int32_t d3 = (c->h[3] < 0) ? -d : d;
        int32_t d4 = (c->h[4] < 0) ? -d : d;
        int32_t d5 = (c->h[5] < 0) ? -d : d;
        int32_t d6 = (c->h[6] < 0) ? -d : d;
        int32_t d7 = (c->h[7] < 0) ? -d : d;

        c->w[2] = (int16_t)kac_sat_w((int32_t)c->w[2] + d2);
        c->w[3] = (int16_t)kac_sat_w((int32_t)c->w[3] + d3);
        c->w[4] = (int16_t)kac_sat_w((int32_t)c->w[4] + d4);
        c->w[5] = (int16_t)kac_sat_w((int32_t)c->w[5] + d5);
        c->w[6] = (int16_t)kac_sat_w((int32_t)c->w[6] + d6);
        c->w[7] = (int16_t)kac_sat_w((int32_t)c->w[7] + d7);
        break;
    }
    case 8u: {
        int32_t d  = kac_step_scale(dz, 8u);
        int32_t d0 = (c->h[0] < 0) ? -d : d;
        int32_t d1 = (c->h[1] < 0) ? -d : d;
        int32_t d2 = (c->h[2] < 0) ? -d : d;
        int32_t d3 = (c->h[3] < 0) ? -d : d;
        int32_t d4 = (c->h[4] < 0) ? -d : d;
        int32_t d5 = (c->h[5] < 0) ? -d : d;
        int32_t d6 = (c->h[6] < 0) ? -d : d;
        int32_t d7 = (c->h[7] < 0) ? -d : d;

        c->w[0] = (int16_t)kac_sat_w((int32_t)c->w[0] + d0);
        c->w[1] = (int16_t)kac_sat_w((int32_t)c->w[1] + d1);
        c->w[2] = (int16_t)kac_sat_w((int32_t)c->w[2] + d2);
        c->w[3] = (int16_t)kac_sat_w((int32_t)c->w[3] + d3);
        c->w[4] = (int16_t)kac_sat_w((int32_t)c->w[4] + d4);
        c->w[5] = (int16_t)kac_sat_w((int32_t)c->w[5] + d5);
        c->w[6] = (int16_t)kac_sat_w((int32_t)c->w[6] + d6);
        c->w[7] = (int16_t)kac_sat_w((int32_t)c->w[7] + d7);
        break;
    }
    default:
        break;
    }
}

/* The cross weights adapt from the right channel's residual, without the order
 * scale: the cross filter has four taps of its own. */
static inline void kac_x_adapt(kac_xch *restrict x, int32_t residual)
{
    int32_t  d = kac_step_dz(residual);
    unsigned k;

    for (k = 0; k < KAC_XTAPS; k++) {
        int32_t st = (x->h[k] < 0) ? -d : d;

        x->w[k] = (int16_t)kac_sat_w((int32_t)x->w[k] + st);
    }
}

/* The decoder's order kernels run over a sample window instead of shifting the
 * history on every sample: h points at the current oldest entry, h[0..7] are
 * the eight newest samples with h[7] the newest, and the caller stores the new
 * sample at h[8] and advances h by one. Only the live suffix is read. The tap
 * count and the 4/N divisor are constants of each kernel, and every product is
 * widened before it is added: eight taps alone reach 4 294 705 152, past
 * INT32_MAX. The step dz * 4 / N stays in 32-bit arithmetic: a residual is a
 * dequantized int16 level, so |dz| <= 2048 and the product cannot overflow;
 * the division is by a constant of the kernel. */
KAC_INLINE int32_t kac_step_o2(kac_ch *restrict c, const int16_t *restrict h, int32_t residual)
{
    int64_t acc  = (int64_t)c->w[6] * h[6] + (int64_t)c->w[7] * h[7];
    int32_t pred = (int32_t)(acc >> KAC_PRED_SHIFT);
    int32_t s    = kac_clamp16(pred + residual);
    int32_t d    = (kac_step_dz(residual) * 4) / 2;
    int32_t d6   = (h[6] < 0) ? -d : d;
    int32_t d7   = (h[7] < 0) ? -d : d;

    c->w[6] = (int16_t)kac_sat_w((int32_t)c->w[6] + d6);
    c->w[7] = (int16_t)kac_sat_w((int32_t)c->w[7] + d7);
    return s;
}

KAC_INLINE int32_t kac_step_o4(kac_ch *restrict c, const int16_t *restrict h, int32_t residual)
{
    int64_t acc  = (int64_t)c->w[4] * h[4] + (int64_t)c->w[5] * h[5] +
                  (int64_t)c->w[6] * h[6] + (int64_t)c->w[7] * h[7];
    int32_t pred = (int32_t)(acc >> KAC_PRED_SHIFT);
    int32_t s    = kac_clamp16(pred + residual);
    int32_t d    = kac_step_dz(residual);
    int32_t d4   = (h[4] < 0) ? -d : d;
    int32_t d5   = (h[5] < 0) ? -d : d;
    int32_t d6   = (h[6] < 0) ? -d : d;
    int32_t d7   = (h[7] < 0) ? -d : d;

    c->w[4] = (int16_t)kac_sat_w((int32_t)c->w[4] + d4);
    c->w[5] = (int16_t)kac_sat_w((int32_t)c->w[5] + d5);
    c->w[6] = (int16_t)kac_sat_w((int32_t)c->w[6] + d6);
    c->w[7] = (int16_t)kac_sat_w((int32_t)c->w[7] + d7);
    return s;
}

KAC_INLINE int32_t kac_step_o6(kac_ch *restrict c, const int16_t *restrict h, int32_t residual)
{
    int64_t acc  = (int64_t)c->w[2] * h[2] + (int64_t)c->w[3] * h[3] +
                  (int64_t)c->w[4] * h[4] + (int64_t)c->w[5] * h[5] +
                  (int64_t)c->w[6] * h[6] + (int64_t)c->w[7] * h[7];
    int32_t pred = (int32_t)(acc >> KAC_PRED_SHIFT);
    int32_t s    = kac_clamp16(pred + residual);
    int32_t d    = (kac_step_dz(residual) * 4) / 6;
    int32_t d2   = (h[2] < 0) ? -d : d;
    int32_t d3   = (h[3] < 0) ? -d : d;
    int32_t d4   = (h[4] < 0) ? -d : d;
    int32_t d5   = (h[5] < 0) ? -d : d;
    int32_t d6   = (h[6] < 0) ? -d : d;
    int32_t d7   = (h[7] < 0) ? -d : d;

    c->w[2] = (int16_t)kac_sat_w((int32_t)c->w[2] + d2);
    c->w[3] = (int16_t)kac_sat_w((int32_t)c->w[3] + d3);
    c->w[4] = (int16_t)kac_sat_w((int32_t)c->w[4] + d4);
    c->w[5] = (int16_t)kac_sat_w((int32_t)c->w[5] + d5);
    c->w[6] = (int16_t)kac_sat_w((int32_t)c->w[6] + d6);
    c->w[7] = (int16_t)kac_sat_w((int32_t)c->w[7] + d7);
    return s;
}

KAC_INLINE int32_t kac_step_o8(kac_ch *restrict c, const int16_t *restrict h, int32_t residual)
{
    int64_t acc  = (int64_t)c->w[0] * h[0] + (int64_t)c->w[1] * h[1] +
                  (int64_t)c->w[2] * h[2] + (int64_t)c->w[3] * h[3] +
                  (int64_t)c->w[4] * h[4] + (int64_t)c->w[5] * h[5] +
                  (int64_t)c->w[6] * h[6] + (int64_t)c->w[7] * h[7];
    int32_t pred = (int32_t)(acc >> KAC_PRED_SHIFT);
    int32_t s    = kac_clamp16(pred + residual);
    int32_t d    = (kac_step_dz(residual) * 4) / 8;
    int32_t d0   = (h[0] < 0) ? -d : d;
    int32_t d1   = (h[1] < 0) ? -d : d;
    int32_t d2   = (h[2] < 0) ? -d : d;
    int32_t d3   = (h[3] < 0) ? -d : d;
    int32_t d4   = (h[4] < 0) ? -d : d;
    int32_t d5   = (h[5] < 0) ? -d : d;
    int32_t d6   = (h[6] < 0) ? -d : d;
    int32_t d7   = (h[7] < 0) ? -d : d;

    c->w[0] = (int16_t)kac_sat_w((int32_t)c->w[0] + d0);
    c->w[1] = (int16_t)kac_sat_w((int32_t)c->w[1] + d1);
    c->w[2] = (int16_t)kac_sat_w((int32_t)c->w[2] + d2);
    c->w[3] = (int16_t)kac_sat_w((int32_t)c->w[3] + d3);
    c->w[4] = (int16_t)kac_sat_w((int32_t)c->w[4] + d4);
    c->w[5] = (int16_t)kac_sat_w((int32_t)c->w[5] + d5);
    c->w[6] = (int16_t)kac_sat_w((int32_t)c->w[6] + d6);
    c->w[7] = (int16_t)kac_sat_w((int32_t)c->w[7] + d7);
    return s;
}

/* The right channel of a cross chunk: the cross term joins the own sum before
 * the shift, the pair is saturated against the same bound, and the caller
 * stores the left level of this sample at xh[4] afterwards (lags 1 to 4). The
 * own weights take the 4/N step from the right residual; the four cross
 * weights take the raw dead-zone step over xh[0..3], with no order scale. */
KAC_INLINE int32_t kac_xstep_o2(kac_ch *restrict c, kac_xch *restrict x,
                                   const int16_t *restrict h, const int16_t *restrict xh,
                                   int32_t residual)
{
    int64_t acc  = (int64_t)c->w[6] * h[6] + (int64_t)c->w[7] * h[7] +
                  (int64_t)x->w[0] * xh[0] + (int64_t)x->w[1] * xh[1] +
                  (int64_t)x->w[2] * xh[2] + (int64_t)x->w[3] * xh[3];
    int32_t pred = (int32_t)(acc >> KAC_PRED_SHIFT);
    int32_t s    = kac_clamp16(pred + residual);
    int32_t d    = (kac_step_dz(residual) * 4) / 2;
    int32_t dx   = kac_step_dz(residual);
    int32_t d6   = (h[6] < 0) ? -d : d;
    int32_t d7   = (h[7] < 0) ? -d : d;
    int32_t x0   = (xh[0] < 0) ? -dx : dx;
    int32_t x1   = (xh[1] < 0) ? -dx : dx;
    int32_t x2   = (xh[2] < 0) ? -dx : dx;
    int32_t x3   = (xh[3] < 0) ? -dx : dx;

    c->w[6] = (int16_t)kac_sat_w((int32_t)c->w[6] + d6);
    c->w[7] = (int16_t)kac_sat_w((int32_t)c->w[7] + d7);
    x->w[0] = (int16_t)kac_sat_w((int32_t)x->w[0] + x0);
    x->w[1] = (int16_t)kac_sat_w((int32_t)x->w[1] + x1);
    x->w[2] = (int16_t)kac_sat_w((int32_t)x->w[2] + x2);
    x->w[3] = (int16_t)kac_sat_w((int32_t)x->w[3] + x3);
    return s;
}

KAC_INLINE int32_t kac_xstep_o4(kac_ch *restrict c, kac_xch *restrict x,
                                   const int16_t *restrict h, const int16_t *restrict xh,
                                   int32_t residual)
{
    int64_t acc  = (int64_t)c->w[4] * h[4] + (int64_t)c->w[5] * h[5] +
                  (int64_t)c->w[6] * h[6] + (int64_t)c->w[7] * h[7] +
                  (int64_t)x->w[0] * xh[0] + (int64_t)x->w[1] * xh[1] +
                  (int64_t)x->w[2] * xh[2] + (int64_t)x->w[3] * xh[3];
    int32_t pred = (int32_t)(acc >> KAC_PRED_SHIFT);
    int32_t s    = kac_clamp16(pred + residual);
    int32_t d    = kac_step_dz(residual);
    int32_t dx   = kac_step_dz(residual);
    int32_t d4   = (h[4] < 0) ? -d : d;
    int32_t d5   = (h[5] < 0) ? -d : d;
    int32_t d6   = (h[6] < 0) ? -d : d;
    int32_t d7   = (h[7] < 0) ? -d : d;
    int32_t x0   = (xh[0] < 0) ? -dx : dx;
    int32_t x1   = (xh[1] < 0) ? -dx : dx;
    int32_t x2   = (xh[2] < 0) ? -dx : dx;
    int32_t x3   = (xh[3] < 0) ? -dx : dx;

    c->w[4] = (int16_t)kac_sat_w((int32_t)c->w[4] + d4);
    c->w[5] = (int16_t)kac_sat_w((int32_t)c->w[5] + d5);
    c->w[6] = (int16_t)kac_sat_w((int32_t)c->w[6] + d6);
    c->w[7] = (int16_t)kac_sat_w((int32_t)c->w[7] + d7);
    x->w[0] = (int16_t)kac_sat_w((int32_t)x->w[0] + x0);
    x->w[1] = (int16_t)kac_sat_w((int32_t)x->w[1] + x1);
    x->w[2] = (int16_t)kac_sat_w((int32_t)x->w[2] + x2);
    x->w[3] = (int16_t)kac_sat_w((int32_t)x->w[3] + x3);
    return s;
}

KAC_INLINE int32_t kac_xstep_o6(kac_ch *restrict c, kac_xch *restrict x,
                                   const int16_t *restrict h, const int16_t *restrict xh,
                                   int32_t residual)
{
    int64_t acc  = (int64_t)c->w[2] * h[2] + (int64_t)c->w[3] * h[3] +
                  (int64_t)c->w[4] * h[4] + (int64_t)c->w[5] * h[5] +
                  (int64_t)c->w[6] * h[6] + (int64_t)c->w[7] * h[7] +
                  (int64_t)x->w[0] * xh[0] + (int64_t)x->w[1] * xh[1] +
                  (int64_t)x->w[2] * xh[2] + (int64_t)x->w[3] * xh[3];
    int32_t pred = (int32_t)(acc >> KAC_PRED_SHIFT);
    int32_t s    = kac_clamp16(pred + residual);
    int32_t d    = (kac_step_dz(residual) * 4) / 6;
    int32_t dx   = kac_step_dz(residual);
    int32_t d2   = (h[2] < 0) ? -d : d;
    int32_t d3   = (h[3] < 0) ? -d : d;
    int32_t d4   = (h[4] < 0) ? -d : d;
    int32_t d5   = (h[5] < 0) ? -d : d;
    int32_t d6   = (h[6] < 0) ? -d : d;
    int32_t d7   = (h[7] < 0) ? -d : d;
    int32_t x0   = (xh[0] < 0) ? -dx : dx;
    int32_t x1   = (xh[1] < 0) ? -dx : dx;
    int32_t x2   = (xh[2] < 0) ? -dx : dx;
    int32_t x3   = (xh[3] < 0) ? -dx : dx;

    c->w[2] = (int16_t)kac_sat_w((int32_t)c->w[2] + d2);
    c->w[3] = (int16_t)kac_sat_w((int32_t)c->w[3] + d3);
    c->w[4] = (int16_t)kac_sat_w((int32_t)c->w[4] + d4);
    c->w[5] = (int16_t)kac_sat_w((int32_t)c->w[5] + d5);
    c->w[6] = (int16_t)kac_sat_w((int32_t)c->w[6] + d6);
    c->w[7] = (int16_t)kac_sat_w((int32_t)c->w[7] + d7);
    x->w[0] = (int16_t)kac_sat_w((int32_t)x->w[0] + x0);
    x->w[1] = (int16_t)kac_sat_w((int32_t)x->w[1] + x1);
    x->w[2] = (int16_t)kac_sat_w((int32_t)x->w[2] + x2);
    x->w[3] = (int16_t)kac_sat_w((int32_t)x->w[3] + x3);
    return s;
}

KAC_INLINE int32_t kac_xstep_o8(kac_ch *restrict c, kac_xch *restrict x,
                                   const int16_t *restrict h, const int16_t *restrict xh,
                                   int32_t residual)
{
    int64_t acc  = (int64_t)c->w[0] * h[0] + (int64_t)c->w[1] * h[1] +
                  (int64_t)c->w[2] * h[2] + (int64_t)c->w[3] * h[3] +
                  (int64_t)c->w[4] * h[4] + (int64_t)c->w[5] * h[5] +
                  (int64_t)c->w[6] * h[6] + (int64_t)c->w[7] * h[7] +
                  (int64_t)x->w[0] * xh[0] + (int64_t)x->w[1] * xh[1] +
                  (int64_t)x->w[2] * xh[2] + (int64_t)x->w[3] * xh[3];
    int32_t pred = (int32_t)(acc >> KAC_PRED_SHIFT);
    int32_t s    = kac_clamp16(pred + residual);
    int32_t d    = (kac_step_dz(residual) * 4) / 8;
    int32_t dx   = kac_step_dz(residual);
    int32_t d0   = (h[0] < 0) ? -d : d;
    int32_t d1   = (h[1] < 0) ? -d : d;
    int32_t d2   = (h[2] < 0) ? -d : d;
    int32_t d3   = (h[3] < 0) ? -d : d;
    int32_t d4   = (h[4] < 0) ? -d : d;
    int32_t d5   = (h[5] < 0) ? -d : d;
    int32_t d6   = (h[6] < 0) ? -d : d;
    int32_t d7   = (h[7] < 0) ? -d : d;
    int32_t x0   = (xh[0] < 0) ? -dx : dx;
    int32_t x1   = (xh[1] < 0) ? -dx : dx;
    int32_t x2   = (xh[2] < 0) ? -dx : dx;
    int32_t x3   = (xh[3] < 0) ? -dx : dx;

    c->w[0] = (int16_t)kac_sat_w((int32_t)c->w[0] + d0);
    c->w[1] = (int16_t)kac_sat_w((int32_t)c->w[1] + d1);
    c->w[2] = (int16_t)kac_sat_w((int32_t)c->w[2] + d2);
    c->w[3] = (int16_t)kac_sat_w((int32_t)c->w[3] + d3);
    c->w[4] = (int16_t)kac_sat_w((int32_t)c->w[4] + d4);
    c->w[5] = (int16_t)kac_sat_w((int32_t)c->w[5] + d5);
    c->w[6] = (int16_t)kac_sat_w((int32_t)c->w[6] + d6);
    c->w[7] = (int16_t)kac_sat_w((int32_t)c->w[7] + d7);
    x->w[0] = (int16_t)kac_sat_w((int32_t)x->w[0] + x0);
    x->w[1] = (int16_t)kac_sat_w((int32_t)x->w[1] + x1);
    x->w[2] = (int16_t)kac_sat_w((int32_t)x->w[2] + x2);
    x->w[3] = (int16_t)kac_sat_w((int32_t)x->w[3] + x3);
    return s;
}

static inline void kac_ch_init(kac_ch *restrict c)
{
    unsigned k;

    for (k = 0; k < KAC_TAPS; k++) {
        c->w[k] = 0;
        c->h[k] = 0;
    }
    c->w[KAC_TAPS - 2u] = KAC_INIT_W6;
    c->w[KAC_TAPS - 1u] = KAC_INIT_W7;
}

static inline void kac_xch_init(kac_xch *restrict x)
{
    unsigned k;

    for (k = 0; k < KAC_XTAPS; k++) {
        x->h[k] = 0;
        x->w[k] = 0;
    }
}

/* Zero the taps below a chunk's order: raising the order starts the new taps
 * from zero, lowering it keeps the surviving suffix. */
static inline void kac_ch_trim(kac_ch *restrict c, unsigned order)
{
    unsigned k, first = KAC_TAPS - order;

    for (k = 0; k < first; k++)
        c->w[k] = 0;
}

static inline const int16_t *kac_pick_dqt(unsigned tier)
{
    switch (tier) {
    case 1u:
        return &kac_dq_t1[0][0];
    case 2u:
        return &kac_dq_t2[0][0];
    case 3u:
        return &kac_dq_t3[0][0];
    case 4u:
        return &kac_dq_t4[0][0];
    case 5u:
        return &kac_dq_t5[0][0];
    case 6u:
        return &kac_dq_t6[0][0];
    default:
        return &kac_dq_t7[0][0];
    }
}

static inline uint16_t kac_get16(const uint8_t *restrict p)
{
    return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8));
}

static inline uint32_t kac_get32(const uint8_t *restrict p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void kac_put16(uint8_t *restrict p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline void kac_put32(uint8_t *restrict p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static inline uint64_t kac_get64(const uint8_t *restrict p)
{
    return (uint64_t)p[0] | ((uint64_t)p[1] << 8) | ((uint64_t)p[2] << 16) |
           ((uint64_t)p[3] << 24) | ((uint64_t)p[4] << 32) | ((uint64_t)p[5] << 40) |
           ((uint64_t)p[6] << 48) | ((uint64_t)p[7] << 56);
}

static inline void kac_put64(uint8_t *restrict p, uint64_t v)
{
    int i;
    for (i = 0; i < 8; i++)
        p[i] = (uint8_t)((v >> (8 * i)) & 0xFFu);
}

/* One channel record, 33 bytes in memory order: history[8] old to new,
 * weights[8] tap 0 to tap 7, then the mode byte (Section 3.3). Taps below the
 * record's order are stored as zero; the reader zeroes them whatever it reads. */
static inline void kac_snap_write(uint8_t *restrict p, const kac_snap *restrict s)
{
    unsigned k, first = KAC_TAPS - kac_order_of_mode(s->mode);

    for (k = 0; k < KAC_TAPS; k++)
        kac_put16(p + 2u * k, (uint16_t)s->h[k]);
    for (k = 0; k < KAC_TAPS; k++)
        kac_put16(p + 16u + 2u * k, (k < first) ? 0u : (uint16_t)s->w[k]);
    p[32] = (uint8_t)(s->mode & (uint8_t)~KAC_MODE_RESERVED);
}

static inline void kac_snap_store(uint8_t *restrict p, const kac_ch *restrict c, unsigned mode)
{
    kac_snap s;
    unsigned k;

    for (k = 0; k < KAC_TAPS; k++) {
        s.h[k] = c->h[k];
        s.w[k] = c->w[k];
    }
    s.mode = (uint8_t)mode;
    kac_snap_write(p, &s);
}

/* The cross record: the pair's history and weights. A left/right chunk keeps
 * filling the history in every chunk, cross or not, so the history is state at
 * every left/right sample point; in the coded form the history and the weights
 * are both zero. The weights are carried only by a chunk that uses them. */
static inline void kac_xsnap_store(uint8_t *restrict p, const int16_t *restrict h,
                                   const int16_t *restrict w, int hist, int weights)
{
    unsigned k;

    for (k = 0; k < KAC_XTAPS; k++) {
        kac_put16(p + 2u * k, hist ? (uint16_t)h[k] : 0u);
        kac_put16(p + 8u + 2u * k, weights ? (uint16_t)w[k] : 0u);
    }
}

/* Weights from a snapshot are file data and may be out of range, so each one is
 * saturated on load; the history is used as stored. The record's mode must be
 * the chunk's mode: a mismatch is state no continuous decode produces. Returns
 * 0 on success and -1 on a reserved or mismatched mode byte. */
static inline int kac_snap_load(kac_ch *restrict c, const uint8_t *restrict p, unsigned mode)
{
    unsigned k, m = (unsigned)p[32];

    if ((m & KAC_MODE_RESERVED) != 0u || m != (mode & (unsigned)~KAC_MODE_RESERVED))
        return -1;
    for (k = 0; k < KAC_TAPS; k++)
        c->h[k] = (int16_t)kac_get16(p + 2u * k);
    for (k = 0; k < KAC_TAPS; k++)
        c->w[k] = (int16_t)kac_sat_w((int32_t)(int16_t)kac_get16(p + 16u + 2u * k));
    kac_ch_trim(c, kac_order_of_mode(m));
    return 0;
}

static inline void kac_xsnap_load(kac_xch *restrict x, const uint8_t *restrict p, int live)
{
    unsigned k;

    for (k = 0; k < KAC_XTAPS; k++) {
        x->h[k] = live ? (int16_t)kac_get16(p + 2u * k) : 0;
        x->w[k] = live ? (int16_t)kac_sat_w((int32_t)(int16_t)kac_get16(p + 8u + 2u * k)) : 0;
    }
}

#endif /* KAC_INTERNAL_H */
