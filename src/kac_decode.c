/* kac_decode.c -- KAC decoder. Files and streams share one engine; the entry
 * points only supply a view. kacdec_open() adds file-length validation.
 *
 * The sample loop is one kernel per order: the switch runs once per segment,
 * outside it, so the tap count and the 4/N divisor are constants of every
 * reached loop. A left/right chunk fills the cross history from the left
 * channel, a cross chunk adds the four-tap term to the right channel, and a
 * coded (mid/side) chunk zeroes the cross state.
 */
#include "kac.h"

/* A pass of a delay line carries at most KACDEC_WIN = KAC_MAX_SLICE samples:
 * the scratch windows in kacdec_t hold the history taps plus those new
 * samples, so a segment copies the history in and back once instead of
 * shifting it on every sample. Every segment is at most one slice, so it is a
 * single pass.
 *
 * All four kernels are inlined into kacdec_decode: they work on the windows in
 * the handle, no decoder frame holds an array, and the audit finds every
 * sample loop in kacdec_decode. The call chain read -> decode is two frames. */

/* Bytes of slice data for `samples` at slice length n. Slices are 8 bytes at
 * every tier, so this is the whole byte extent used by every walk and bound. */
static uint32_t kacdec_slice_bytes(uint32_t samples, unsigned n, unsigned channels)
{
    return ((samples + n - 1u) / n) * KAC_SLICE_SIZE * channels;
}

/* Switch the slice tables to one tier. */
static void kacdec_use_tier(kacdec_t *restrict d, unsigned tier)
{
    unsigned ti = tier - 1u;
    d->n        = kac_tiers[ti].n;
    d->w        = kac_tiers[ti].w;
    d->shift    = 64u - d->w;
    d->tier     = (uint8_t)tier;
    d->dqt      = kac_pick_dqt(tier);
}

/* The chunk boundary rules of Section 3.2: zero the taps below the order, and
 * zero the cross weights, or the whole cross state in the coded form. The
 * cross history keeps filling in a left/right chunk, cross or not. Both steps
 * are idempotent, which is what lets a snapshot load repeat them. */
static void kacdec_chunk_modes(kacdec_t *restrict d)
{
    unsigned c;

    for (c = 0; c < KAC_MAX_CHANNELS; c++)
        kac_ch_trim(&d->ch[c], d->order);
    if (d->form)
        kac_xch_init(&d->x);
    else if (!d->xmode)
        d->x.w[0] = d->x.w[1] = d->x.w[2] = d->x.w[3] = 0;
}

/* Point the decoder at one chunk. Its tier byte was already validated. A file
 * chunk is the rate's block or the tail; a stream chunk is whatever the feed
 * framed in its header's IndexStride, up to KAC_CHUNK_SAMPLES samples. */
static void kacdec_set_block(kacdec_t *restrict d, uint32_t start, uint32_t slice_off)
{
    uint32_t left = d->total - start;
    uint32_t blk  = d->stream ? left : kac_block_for_rate(d->sample_rate);
    unsigned b    = (unsigned)d->data[slice_off - 1u];

    kacdec_use_tier(d, b & KAC_TIER_MASK);
    d->form      = (b & KAC_BLOCK_MS) ? 1u : 0u;
    d->xmode     = (b & KAC_BLOCK_XCROSS) ? 1u : 0u;
    d->order     = kac_order_of_code((b & KAC_BLOCK_ORDER) >> KAC_BLOCK_ORD_SHIFT);
    d->blk_start = start;
    d->blk_len   = (left > blk) ? blk : left;
    d->blk_off   = slice_off;
    kacdec_chunk_modes(d);
}

/* Leave a rejected handle inert, so a failed open cannot be half-used. */
static void kacdec_inert(kacdec_t *restrict d)
{
    d->stream    = 0;
    d->data      = NULL;
    d->total     = 0u;
    d->pos       = 0u;
    d->loop_en   = 0;
    d->blk_start = 0u;
    d->blk_len   = 0u;
    d->blk_off   = 0u;
    d->init_snap = NULL;
    d->loop_snap = NULL;
    d->idx_off   = NULL;
    d->idx_snap  = NULL;
}

/* The state-and-mode record set of Section 3.3, loaded at one sample point:
 * every channel record, then the pair's cross record. A record whose mode is
 * not the chunk's mode is rejected (KAC_E_SNAP).
 *
 * The cross weights belong to a cross chunk only: they are zero at the start
 * of any other chunk, so a non-cross record's weights are dropped whatever the
 * bytes hold. The cross history is state in every left/right chunk, cross or
 * not, because it fills from the left channel whatever the chunk's flag is;
 * a snapshot in a left/right chunk therefore keeps it, and only the coded form
 * has no cross state at all. */
KAC_INLINE int kacdec_snapset_load(kacdec_t *restrict d, const uint8_t *restrict p, unsigned mode)
{
    unsigned c;

    if (!p)
        return KAC_OK;
    for (c = 0; c < d->channels; c++)
        if (kac_snap_load(&d->ch[c], p + (size_t)c * KAC_SNAP_SIZE, mode) != 0)
            return KAC_E_SNAP;
    if (d->channels != KAC_MAX_CHANNELS || d->form) {
        kac_xch_init(&d->x);
    } else {
        kac_xsnap_load(&d->x, p + (size_t)d->channels * KAC_SNAP_SIZE, 1);
        if (!d->xmode)
            d->x.w[0] = d->x.w[1] = d->x.w[2] = d->x.w[3] = 0;
    }
    return KAC_OK;
}

/* Start from INIT_STATE, or the normative default of Section 3.3. */
static int kacdec_start(kacdec_t *restrict d)
{
    unsigned mode = kac_mode_pack(d->order, (int)d->xmode, (int)d->form);

    if (d->init_snap)
        return kacdec_snapset_load(d, d->init_snap, mode);
    kac_ch_init(&d->ch[0]);
    kac_ch_init(&d->ch[1]);
    kac_xch_init(&d->x);
    kacdec_chunk_modes(d);
    return KAC_OK;
}

/* One segment of a mono chunk. `pad` collects the bits below the last residual
 * index (T7 leaves four) so the loop stays branch free. The history is a delay
 * line: win[0..7] starts as the channel's history, each sample is stored at
 * win[8] and the window advances, and the newest eight samples go back to the
 * channel once the pass ends. */
KAC_INLINE void kacdec_seg_mono(kacdec_t *restrict d, const uint8_t *restrict sp, unsigned off,
                                unsigned seg, int16_t *restrict op, uint32_t stride,
                                uint64_t padmask, uint64_t *restrict pad)
{
    const unsigned w     = d->w;
    const unsigned shift = d->shift;
    uint64_t       v     = kac_get64(sp);
    const int16_t *restrict row = d->dqt + ((size_t)(unsigned)(v >> 60) << w);
    kac_ch *restrict ch         = &d->ch[0];
    int16_t *win                = d->win0;
    unsigned i, k, left = seg;

    for (i = 0; i < KAC_TAPS; i++)
        win[i] = ch->h[i];
    *pad |= v & padmask;
    v <<= 4u + off * w;
    while (left) {
        unsigned m = left > KACDEC_WIN ? KACDEC_WIN : left;

        switch (d->order) {
        case 2u:
            for (k = 0; k < m; k++) {
                int16_t s = (int16_t)kac_step_o2(ch, win + k, row[(unsigned)(v >> shift)]);

                win[k + KAC_TAPS] = s;
                op[0] = s;
                v <<= w;
                op += stride;
            }
            break;
        case 4u:
            for (k = 0; k < m; k++) {
                int16_t s = (int16_t)kac_step_o4(ch, win + k, row[(unsigned)(v >> shift)]);

                win[k + KAC_TAPS] = s;
                op[0] = s;
                v <<= w;
                op += stride;
            }
            break;
        case 6u:
            for (k = 0; k < m; k++) {
                int16_t s = (int16_t)kac_step_o6(ch, win + k, row[(unsigned)(v >> shift)]);

                win[k + KAC_TAPS] = s;
                op[0] = s;
                v <<= w;
                op += stride;
            }
            break;
        default:
            for (k = 0; k < m; k++) {
                int16_t s = (int16_t)kac_step_o8(ch, win + k, row[(unsigned)(v >> shift)]);

                win[k + KAC_TAPS] = s;
                op[0] = s;
                v <<= w;
                op += stride;
            }
            break;
        }
        left -= m;
        for (i = 0; i < KAC_TAPS; i++) {
            int16_t hv = win[m + i];

            ch->h[i] = hv;
            win[i]   = hv;
        }
    }
}

/* One segment of a left/right chunk: both channels are independent, and the
 * left channel's level enters the cross window after the right channel's step.
 * Each channel runs on its own delay line; the cross history runs on a third
 * and is carried forward in every left/right chunk, cross or not. */
KAC_INLINE void kacdec_seg_lr(kacdec_t *restrict d, const uint8_t *restrict sp,
                                       unsigned off, unsigned seg, int16_t *restrict op,
                                       uint32_t stride, uint64_t padmask, uint64_t *restrict pad)
{
    const unsigned w     = d->w;
    const unsigned shift = d->shift;
    uint64_t       vl    = kac_get64(sp);
    uint64_t       vr    = kac_get64(sp + KAC_SLICE_SIZE);
    const int16_t *restrict rowl = d->dqt + ((size_t)(unsigned)(vl >> 60) << w);
    const int16_t *restrict rowr = d->dqt + ((size_t)(unsigned)(vr >> 60) << w);
    kac_ch *restrict cl          = &d->ch[0];
    kac_ch *restrict cr          = &d->ch[1];
    kac_xch *restrict x          = &d->x;
    int16_t *wl                  = d->win0;
    int16_t *wr                  = d->win1;
    int16_t *wx                  = d->winx;
    unsigned i, k, left = seg;

    for (i = 0; i < KAC_TAPS; i++) {
        wl[i] = cl->h[i];
        wr[i] = cr->h[i];
    }
    for (i = 0; i < KAC_XTAPS; i++)
        wx[i] = x->h[i];
    *pad |= (vl | vr) & padmask;
    vl <<= 4u + off * w;
    vr <<= 4u + off * w;
    while (left) {
        unsigned m = left > KACDEC_WIN ? KACDEC_WIN : left;

        switch (d->order) {
        case 2u:
            for (k = 0; k < m; k++) {
                int32_t lv = rowl[(unsigned)(vl >> shift)];
                int16_t sl = (int16_t)kac_step_o2(cl, wl + k, lv);
                int16_t sr;

                vl <<= w;
                wl[k + KAC_TAPS] = sl;
                sr = (int16_t)kac_step_o2(cr, wr + k, rowr[(unsigned)(vr >> shift)]);
                wr[k + KAC_TAPS] = sr;
                vr <<= w;
                wx[k + KAC_XTAPS] = (int16_t)lv;
                op[0] = sl;
                op[1] = sr;
                op += stride;
            }
            break;
        case 4u:
            for (k = 0; k < m; k++) {
                int32_t lv = rowl[(unsigned)(vl >> shift)];
                int16_t sl = (int16_t)kac_step_o4(cl, wl + k, lv);
                int16_t sr;

                vl <<= w;
                wl[k + KAC_TAPS] = sl;
                sr = (int16_t)kac_step_o4(cr, wr + k, rowr[(unsigned)(vr >> shift)]);
                wr[k + KAC_TAPS] = sr;
                vr <<= w;
                wx[k + KAC_XTAPS] = (int16_t)lv;
                op[0] = sl;
                op[1] = sr;
                op += stride;
            }
            break;
        case 6u:
            for (k = 0; k < m; k++) {
                int32_t lv = rowl[(unsigned)(vl >> shift)];
                int16_t sl = (int16_t)kac_step_o6(cl, wl + k, lv);
                int16_t sr;

                vl <<= w;
                wl[k + KAC_TAPS] = sl;
                sr = (int16_t)kac_step_o6(cr, wr + k, rowr[(unsigned)(vr >> shift)]);
                wr[k + KAC_TAPS] = sr;
                vr <<= w;
                wx[k + KAC_XTAPS] = (int16_t)lv;
                op[0] = sl;
                op[1] = sr;
                op += stride;
            }
            break;
        default:
            for (k = 0; k < m; k++) {
                int32_t lv = rowl[(unsigned)(vl >> shift)];
                int16_t sl = (int16_t)kac_step_o8(cl, wl + k, lv);
                int16_t sr;

                vl <<= w;
                wl[k + KAC_TAPS] = sl;
                sr = (int16_t)kac_step_o8(cr, wr + k, rowr[(unsigned)(vr >> shift)]);
                wr[k + KAC_TAPS] = sr;
                vr <<= w;
                wx[k + KAC_XTAPS] = (int16_t)lv;
                op[0] = sl;
                op[1] = sr;
                op += stride;
            }
            break;
        }
        left -= m;
        for (i = 0; i < KAC_TAPS; i++) {
            int16_t lv = wl[m + i];
            int16_t rv = wr[m + i];

            cl->h[i] = lv;
            cr->h[i] = rv;
            wl[i]    = lv;
            wr[i]    = rv;
        }
        for (i = 0; i < KAC_XTAPS; i++) {
            int16_t xv = wx[m + i];

            x->h[i] = xv;
            wx[i]   = xv;
        }
    }
}

/* One segment of a coded (mid/side) chunk: the two coded channels decode as
 * ordinary chains on their own delay lines and merge in the same iteration.
 * The cross state stays zero: a coded chunk produces no left residual levels to
 * predict from. */
KAC_INLINE void kacdec_seg_ms(kacdec_t *restrict d, const uint8_t *restrict sp,
                                       unsigned off, unsigned seg, int16_t *restrict op,
                                       uint32_t stride, uint64_t padmask, uint64_t *restrict pad)
{
    const unsigned w     = d->w;
    const unsigned shift = d->shift;
    uint64_t       vm    = kac_get64(sp);
    uint64_t       vs    = kac_get64(sp + KAC_SLICE_SIZE);
    const int16_t *restrict rowm = d->dqt + ((size_t)(unsigned)(vm >> 60) << w);
    const int16_t *restrict rows = d->dqt + ((size_t)(unsigned)(vs >> 60) << w);
    kac_ch *restrict cm          = &d->ch[0];
    kac_ch *restrict cs          = &d->ch[1];
    int16_t *wm                  = d->win0;
    int16_t *ws                  = d->win1;
    unsigned i, k, left = seg;

    for (i = 0; i < KAC_TAPS; i++) {
        wm[i] = cm->h[i];
        ws[i] = cs->h[i];
    }
    *pad |= (vm | vs) & padmask;
    vm <<= 4u + off * w;
    vs <<= 4u + off * w;
    while (left) {
        unsigned m = left > KACDEC_WIN ? KACDEC_WIN : left;

        switch (d->order) {
        case 2u:
            for (k = 0; k < m; k++) {
                int16_t mv = (int16_t)kac_step_o2(cm, wm + k, rowm[(unsigned)(vm >> shift)]);
                int16_t sv;

                vm <<= w;
                wm[k + KAC_TAPS] = mv;
                sv = (int16_t)kac_step_o2(cs, ws + k, rows[(unsigned)(vs >> shift)]);
                vs <<= w;
                ws[k + KAC_TAPS] = sv;
                op[0] = (int16_t)kac_clamp16((int32_t)mv + sv);
                op[1] = (int16_t)kac_clamp16((int32_t)mv - sv);
                op += stride;
            }
            break;
        case 4u:
            for (k = 0; k < m; k++) {
                int16_t mv = (int16_t)kac_step_o4(cm, wm + k, rowm[(unsigned)(vm >> shift)]);
                int16_t sv;

                vm <<= w;
                wm[k + KAC_TAPS] = mv;
                sv = (int16_t)kac_step_o4(cs, ws + k, rows[(unsigned)(vs >> shift)]);
                vs <<= w;
                ws[k + KAC_TAPS] = sv;
                op[0] = (int16_t)kac_clamp16((int32_t)mv + sv);
                op[1] = (int16_t)kac_clamp16((int32_t)mv - sv);
                op += stride;
            }
            break;
        case 6u:
            for (k = 0; k < m; k++) {
                int16_t mv = (int16_t)kac_step_o6(cm, wm + k, rowm[(unsigned)(vm >> shift)]);
                int16_t sv;

                vm <<= w;
                wm[k + KAC_TAPS] = mv;
                sv = (int16_t)kac_step_o6(cs, ws + k, rows[(unsigned)(vs >> shift)]);
                vs <<= w;
                ws[k + KAC_TAPS] = sv;
                op[0] = (int16_t)kac_clamp16((int32_t)mv + sv);
                op[1] = (int16_t)kac_clamp16((int32_t)mv - sv);
                op += stride;
            }
            break;
        default:
            for (k = 0; k < m; k++) {
                int16_t mv = (int16_t)kac_step_o8(cm, wm + k, rowm[(unsigned)(vm >> shift)]);
                int16_t sv;

                vm <<= w;
                wm[k + KAC_TAPS] = mv;
                sv = (int16_t)kac_step_o8(cs, ws + k, rows[(unsigned)(vs >> shift)]);
                vs <<= w;
                ws[k + KAC_TAPS] = sv;
                op[0] = (int16_t)kac_clamp16((int32_t)mv + sv);
                op[1] = (int16_t)kac_clamp16((int32_t)mv - sv);
                op += stride;
            }
            break;
        }
        left -= m;
        for (i = 0; i < KAC_TAPS; i++) {
            int16_t mv = wm[m + i];
            int16_t sv = ws[m + i];

            cm->h[i] = mv;
            cs->h[i] = sv;
            wm[i]    = mv;
            ws[i]    = sv;
        }
    }
}

/* One segment of a cross chunk: the left channel decodes as an ordinary
 * left/right chunk, then the right channel's kernel adds the four cross taps
 * over the left levels on the cross window, and this sample's left level is
 * stored as the window's newest entry after the right channel's step. */
KAC_INLINE void kacdec_seg_cross(kacdec_t *restrict d, const uint8_t *restrict sp,
                                          unsigned off, unsigned seg, int16_t *restrict op,
                                          uint32_t stride, uint64_t padmask, uint64_t *restrict pad)
{
    const unsigned w     = d->w;
    const unsigned shift = d->shift;
    uint64_t       vl    = kac_get64(sp);
    uint64_t       vr    = kac_get64(sp + KAC_SLICE_SIZE);
    const int16_t *restrict rowl = d->dqt + ((size_t)(unsigned)(vl >> 60) << w);
    const int16_t *restrict rowr = d->dqt + ((size_t)(unsigned)(vr >> 60) << w);
    kac_ch *restrict cl          = &d->ch[0];
    kac_ch *restrict cr          = &d->ch[1];
    kac_xch *restrict x          = &d->x;
    int16_t *wl                  = d->win0;
    int16_t *wr                  = d->win1;
    int16_t *wx                  = d->winx;
    unsigned i, k, left = seg;

    for (i = 0; i < KAC_TAPS; i++) {
        wl[i] = cl->h[i];
        wr[i] = cr->h[i];
    }
    for (i = 0; i < KAC_XTAPS; i++)
        wx[i] = x->h[i];
    *pad |= (vl | vr) & padmask;
    vl <<= 4u + off * w;
    vr <<= 4u + off * w;
    while (left) {
        unsigned m = left > KACDEC_WIN ? KACDEC_WIN : left;

        switch (d->order) {
        case 2u:
            for (k = 0; k < m; k++) {
                int32_t lv = rowl[(unsigned)(vl >> shift)];
                int16_t sl = (int16_t)kac_step_o2(cl, wl + k, lv);
                int16_t sr;

                vl <<= w;
                wl[k + KAC_TAPS] = sl;
                sr = (int16_t)kac_xstep_o2(cr, x, wr + k, wx + k, rowr[(unsigned)(vr >> shift)]);
                wr[k + KAC_TAPS] = sr;
                vr <<= w;
                wx[k + KAC_XTAPS] = (int16_t)lv;
                op[0] = sl;
                op[1] = sr;
                op += stride;
            }
            break;
        case 4u:
            for (k = 0; k < m; k++) {
                int32_t lv = rowl[(unsigned)(vl >> shift)];
                int16_t sl = (int16_t)kac_step_o4(cl, wl + k, lv);
                int16_t sr;

                vl <<= w;
                wl[k + KAC_TAPS] = sl;
                sr = (int16_t)kac_xstep_o4(cr, x, wr + k, wx + k, rowr[(unsigned)(vr >> shift)]);
                wr[k + KAC_TAPS] = sr;
                vr <<= w;
                wx[k + KAC_XTAPS] = (int16_t)lv;
                op[0] = sl;
                op[1] = sr;
                op += stride;
            }
            break;
        case 6u:
            for (k = 0; k < m; k++) {
                int32_t lv = rowl[(unsigned)(vl >> shift)];
                int16_t sl = (int16_t)kac_step_o6(cl, wl + k, lv);
                int16_t sr;

                vl <<= w;
                wl[k + KAC_TAPS] = sl;
                sr = (int16_t)kac_xstep_o6(cr, x, wr + k, wx + k, rowr[(unsigned)(vr >> shift)]);
                wr[k + KAC_TAPS] = sr;
                vr <<= w;
                wx[k + KAC_XTAPS] = (int16_t)lv;
                op[0] = sl;
                op[1] = sr;
                op += stride;
            }
            break;
        default:
            for (k = 0; k < m; k++) {
                int32_t lv = rowl[(unsigned)(vl >> shift)];
                int16_t sl = (int16_t)kac_step_o8(cl, wl + k, lv);
                int16_t sr;

                vl <<= w;
                wl[k + KAC_TAPS] = sl;
                sr = (int16_t)kac_xstep_o8(cr, x, wr + k, wx + k, rowr[(unsigned)(vr >> shift)]);
                wr[k + KAC_TAPS] = sr;
                vr <<= w;
                wx[k + KAC_XTAPS] = (int16_t)lv;
                op[0] = sl;
                op[1] = sr;
                op += stride;
            }
            break;
        }
        left -= m;
        for (i = 0; i < KAC_TAPS; i++) {
            int16_t lv = wl[m + i];
            int16_t rv = wr[m + i];

            cl->h[i] = lv;
            cr->h[i] = rv;
            wl[i]    = lv;
            wr[i]    = rv;
        }
        for (i = 0; i < KAC_XTAPS; i++) {
            int16_t xv = wx[m + i];

            x->h[i] = xv;
            wx[i]   = xv;
        }
    }
}

/* Enter a loop period: the chunk position and the state-and-mode record set
 * are both restored, from the snapshot rather than from a running bit pointer. */
static int kacdec_loop_entry(kacdec_t *restrict d)
{
    unsigned b;

    if (!d->loop_snap)
        return KAC_E_NOLOOP;
    d->pos = d->loop_start;
    kacdec_set_block(d, d->loop_blk_start, d->loop_blk_off);
    b = (unsigned)d->data[d->loop_blk_off - 1u];
    return kacdec_snapset_load(d, d->loop_snap, kac_mode_of_tier_byte(b));
}

/* The delay-line windows live in the handle; this function holds scalars
 * only. */
static int32_t kacdec_decode(kacdec_t *restrict d, int16_t *restrict out, uint32_t cnt,
                             int loop_en)
{
    int16_t        sink[KAC_MAX_CHANNELS];
    const uint8_t *base;
    uint32_t       stride;
    uint32_t       done = 0u;
    uint32_t       slice, seg, rem, n;
    unsigned       off, w;
    int            reload = 0;
    /* T7 leaves four non-payload bits. Reject any set bit, like a reserved
     * bit. Accumulate instead of testing here so the loop stays branch-free. */
    uint64_t pad = 0u;
    uint64_t padmask;

    if (!d)
        return KAC_E_ARG;
    if (!out) {
        out    = sink;
        stride = 0u;
    } else {
        stride = d->channels;
    }
    if (loop_en && !(d->flags & KAC_FLAG_LOOP))
        return KAC_E_NOLOOP;

    /* Segment invariants, reloaded only at a chunk boundary. */
    w       = d->w;
    n       = d->n;
    base    = d->data + d->blk_off;
    slice   = (d->pos - d->blk_start) / n;
    off     = (d->pos - d->blk_start) % n;
    padmask = (((uint64_t)1u) << (60u - n * w)) - 1u;

    while (done < cnt) {
        uint32_t stop = loop_en ? d->loop_end : d->total;

        if (d->pos >= stop) {
            int rc;
            if (!loop_en)
                return pad ? KAC_E_DATA : (int32_t)done; /* defensive: deliver what exists */
            rc = kacdec_loop_entry(d);
            if (rc != KAC_OK)
                return rc;
            stop   = d->loop_end;
            reload = 1;
        } else if (d->pos >= d->blk_start + d->blk_len) {
            /* Next chunk starts after this one's slices; its tier byte is
             * immediately before them. */
            uint32_t next = d->blk_off + kacdec_slice_bytes(d->blk_len, n, d->channels) + 1u;
            if (next >= d->data_bytes)
                return KAC_E_DATA;
            kacdec_set_block(d, d->blk_start + d->blk_len, next);
            reload = 1;
        }
        if (reload) {
            reload  = 0;
            w       = d->w;
            n       = d->n;
            base    = d->data + d->blk_off;
            slice   = (d->pos - d->blk_start) / n;
            off     = (d->pos - d->blk_start) % n;
            padmask = (((uint64_t)1u) << (60u - n * w)) - 1u;
        }
        seg = n - off;
        rem = stop - d->pos;
        if (seg > rem)
            seg = rem;
        rem = d->blk_start + d->blk_len - d->pos; /* never cross a chunk: N changes there */
        if (seg > rem)
            seg = rem;
        rem = cnt - done;
        if (seg > rem)
            seg = rem;

        {
            const uint8_t *restrict sp = base + (size_t)slice * d->channels * KAC_SLICE_SIZE;
            int16_t *restrict op       = out + (size_t)done * stride;

            if (d->channels == 1u)
                kacdec_seg_mono(d, sp, off, seg, op, stride, padmask, &pad);
            else if (d->form)
                kacdec_seg_ms(d, sp, off, seg, op, stride, padmask, &pad);
            else if (d->xmode)
                kacdec_seg_cross(d, sp, off, seg, op, stride, padmask, &pad);
            else
                kacdec_seg_lr(d, sp, off, seg, op, stride, padmask, &pad);
        }
        d->pos += seg;
        done += seg;
        off += seg;
        if (off >= n) {
            off = 0u;
            slice++;
        }
    }
    return pad ? KAC_E_DATA : (int32_t)done;
}

void kacdec_init(kacdec_t *restrict d)
{
    uint8_t *p = (uint8_t *)d;
    size_t   i;
    for (i = 0; i < sizeof *d; i++)
        p[i] = 0;
}

void kacdec_close(kacdec_t *restrict d)
{
    kacdec_init(d);
}

uint32_t kacdec_sample_rate(const kacdec_t *d)
{
    return d->sample_rate;
}
uint32_t kacdec_total(const kacdec_t *d)
{
    return d->total;
}
unsigned kacdec_channels(const kacdec_t *d)
{
    return (unsigned)d->channels;
}
unsigned kacdec_tier(const kacdec_t *d)
{
    return (unsigned)d->tier;
}

void kacdec_set_loop(kacdec_t *restrict d, int enable)
{
    d->loop_en = enable ? 1 : 0;
}

/* Whether the file may carry the coded form at all: two channels to make a pair
 * of, and a file that declares it (Section 3.1). */
static int kacdec_form_ok(const kacdec_t *restrict d)
{
    return d->channels == KAC_MAX_CHANNELS && (d->flags & KAC_FLAG_MS) != 0u;
}

/* Validate a chunk's tier byte and return its slice length. Callers decide how
 * to report failure. `is_chunk0` also requires agreement with the header, in
 * the tier and in every mode bit (Section 3.1). */
static int kacdec_tier_byte(const kacdec_t *restrict d, unsigned b, int is_chunk0,
                            unsigned *restrict n)
{
    unsigned tier = b & KAC_TIER_MASK;

    if ((b & KAC_BLOCK_RESERVED) != 0u || tier < (unsigned)KAC_TIER_MIN)
        return KAC_E_TIER;
    if ((b & KAC_BLOCK_MS) != 0u) {
        if (!kacdec_form_ok(d) || (b & KAC_BLOCK_XCROSS) != 0u)
            return KAC_E_TIER;
    }
    if ((b & KAC_BLOCK_XCROSS) != 0u && d->channels != KAC_MAX_CHANNELS)
        return KAC_E_TIER;
    if (is_chunk0 && b != (unsigned)d->tier_byte)
        return KAC_E_TIER;
    *n = kac_tiers[tier - 1u].n;
    return KAC_OK;
}

/* Decode the common header fields. Length and loop validation belongs to the
 * caller because file and stream rules differ. */
static int kacdec_head(kacdec_t *restrict d, const uint8_t *restrict buf, size_t len,
                       size_t *restrict off)
{
    unsigned ti;

    if (!d || !buf)
        return KAC_E_ARG;
    if (len < KAC_HDR_SIZE)
        return KAC_E_SIZE;
    if (buf[0] != 'K' || buf[1] != 'A' || buf[2] != 'C' || buf[3] != 0)
        return KAC_E_MAGIC;

    d->version       = buf[4];
    d->flags         = buf[5];
    d->channels      = buf[6];
    d->tier_byte     = buf[7];
    d->tier          = (uint8_t)(buf[7] & KAC_TIER_MASK);
    d->sample_rate   = kac_get32(buf + 8);
    d->total         = kac_get32(buf + 12);
    d->loop_start    = kac_get32(buf + 16);
    d->loop_end      = kac_get32(buf + 20);
    d->data_bytes    = kac_get32(buf + 24);
    d->index_stride  = kac_get32(buf + 28);
    d->index_entries = kac_get32(buf + 32);

    if (d->version != KAC_VERSION)
        return KAC_E_VERSION;
    if (d->flags & KAC_FLAG_RESERVED)
        return KAC_E_FLAGS;
    if (d->channels < 1 || d->channels > KAC_MAX_CHANNELS)
        return KAC_E_CHANNEL;
    /* The header Tier field is chunk 0's whole byte and is held to the same
     * combination rules, so an illegal one is refused before any sample. */
    if ((buf[7] & KAC_BLOCK_RESERVED) != 0u || d->tier < (unsigned)KAC_TIER_MIN)
        return KAC_E_TIER;
    if ((buf[7] & KAC_BLOCK_XCROSS) != 0u && d->channels != KAC_MAX_CHANNELS)
        return KAC_E_TIER;
    if ((buf[7] & KAC_BLOCK_MS) != 0u && (buf[7] & KAC_BLOCK_XCROSS) != 0u)
        return KAC_E_TIER;
    if ((buf[7] & KAC_BLOCK_MS) != 0u && !kacdec_form_ok(d))
        return KAC_E_TIER; /* a bad tier byte: the coded form is not declared */

    ti        = (unsigned)d->tier - 1u;
    d->w      = kac_tiers[ti].w;
    d->n      = kac_tiers[ti].n;
    d->shift  = 64u - d->w;
    d->dqt    = kac_pick_dqt(d->tier);
    d->form   = (buf[7] & KAC_BLOCK_MS) ? 1u : 0u;
    d->xmode  = (buf[7] & KAC_BLOCK_XCROSS) ? 1u : 0u;
    d->order  = kac_order_of_code((buf[7] & KAC_BLOCK_ORDER) >> KAC_BLOCK_ORD_SHIFT);
    d->pos    = 0u;
    d->blk_start = 0u;
    d->blk_len   = 0u;
    d->blk_off   = 0u;
    *off      = KAC_HDR_SIZE;
    return KAC_OK;
}

/* Validate and open a complete file image. The chunk walk checks that the tier
 * bytes and slice lengths land exactly on TotalSamples and DataBytes. */
static int open_file(kacdec_t *restrict d, const uint8_t *restrict buf, size_t len)
{
    uint64_t need;
    size_t   off, snap_off, ssz;
    int      rc;

    d->stream = 0; /* a handle reused as a file must not still claim a feed */
    rc        = kacdec_head(d, buf, len, &off);
    if (rc != KAC_OK)
        return rc;

    if (d->total == 0 || d->total > KAC_MAX_TOTAL)
        return KAC_E_TOTAL;

    if (d->flags & KAC_FLAG_LOOP) {
        if (d->loop_start >= d->loop_end)
            return KAC_E_LOOP;
        if (d->loop_start >= d->total)
            return KAC_E_LOOP;
        if (d->loop_end > d->total)
            return KAC_E_LOOP;
    }

    if (d->flags & KAC_FLAG_SEEK) {
        if (d->index_stride == 0)
            return KAC_E_INDEX;
        /* KAC_SPEC.md Section 3.1, the IndexStride row: an index point is a chunk
         * boundary, so the stride is a multiple of the chunk length. */
        if (d->index_stride % kac_block_for_rate(d->sample_rate) != 0u)
            return KAC_E_INDEX;
        if (d->index_entries != (d->total - 1u) / d->index_stride + 1u)
            return KAC_E_INDEX;
    } else if (d->index_stride != 0 || d->index_entries != 0) {
        return KAC_E_INDEX;
    }

    /* Compute offsets as numbers and form pointers only after the length check;
     * forming a pointer past the buffer is undefined even if never read. */
    ssz = kac_snapset_bytes(d->channels);
    off += (d->flags & KAC_FLAG_INIT) ? ssz : 0u;
    snap_off = off;
    off += (d->flags & KAC_FLAG_LOOP) ? ssz : 0u;
    need = (uint64_t)off + d->data_bytes;
    if (d->flags & KAC_FLAG_SEEK)
        need += (uint64_t)d->index_entries * (4u + (uint64_t)ssz);
    if ((uint64_t)len < need)
        return KAC_E_SIZE;

    d->init_snap = (d->flags & KAC_FLAG_INIT) ? buf + KAC_HDR_SIZE : NULL;
    d->loop_snap = (d->flags & KAC_FLAG_LOOP) ? buf + snap_off : NULL;
    d->data      = buf + off;
    off += d->data_bytes;
    d->idx_off = (d->flags & KAC_FLAG_SEEK) ? buf + off : NULL;
    off += (size_t)d->index_entries * 4u;
    d->idx_snap = (d->flags & KAC_FLAG_SEEK) ? buf + off : NULL;

    /* Walk the chunk chain: the tier byte fixes each chunk's length. The walk
     * must land exactly on TotalSamples and DataBytes; this also rejects data
     * with no tier bytes, unless coincidental bytes make both counts agree. */
    {
        uint32_t cov   = 0u; /* samples covered */
        uint32_t tb    = 0u; /* offset of the current chunk's tier byte */
        int      first = 1;
        while (cov < d->total) {
            uint32_t blk = d->total - cov;
            uint32_t slice_off;
            unsigned nn;
            if (blk > kac_block_for_rate(d->sample_rate))
                blk = kac_block_for_rate(d->sample_rate);
            if (tb >= d->data_bytes)
                return KAC_E_DATA;
            if (kacdec_tier_byte(d, (unsigned)d->data[tb], first, &nn) != KAC_OK)
                return KAC_E_TIER; /* Section 3.1: Tier is chunk 0's tier */
            first     = 0;
            slice_off = tb + 1u;
            tb        = slice_off + kacdec_slice_bytes(blk, nn, d->channels);
            if (d->flags & KAC_FLAG_LOOP) {
                if (cov <= d->loop_start && d->loop_start < cov + blk) {
                    d->loop_blk_start = cov;
                    d->loop_blk_off   = slice_off;
                }
            }
            cov += blk;
        }
        if (tb != d->data_bytes)
            return KAC_E_DATA;
        kacdec_set_block(d, 0u, 1u); /* chunk 0's tier byte is at data[0] */
    }

    rc = kacdec_start(d);
    if (rc != KAC_OK)
        return rc;
    d->pos     = 0;
    d->loop_en = 0;
    return KAC_OK;
}

int kacdec_open(kacdec_t *restrict d, const uint8_t *restrict buf, size_t len)
{
    int rc;
    if (!d)
        return KAC_E_ARG;
    rc = open_file(d, buf, len);
    if (rc != KAC_OK)
        kacdec_inert(d);
    return rc;
}

/* Validate and open a stream preamble. */
static int open_stream(kacdec_t *restrict d, const uint8_t *restrict head, size_t len)
{
    size_t off, ssz;
    int    rc;

    rc = kacdec_head(d, head, len, &off);
    if (rc != KAC_OK)
        return rc;
    if (d->total != 0u)
        return KAC_E_TOTAL;
    if (d->data_bytes != 0u)
        return KAC_E_SIZE;
    if (d->flags & KAC_FLAG_SEEK)
        return KAC_E_FLAGS; /* the index trails the data a stream never reaches */
    if (d->flags & KAC_FLAG_LOOP)
        return KAC_E_LOOP; /* wrapping needs a chunk the decoder has given back */
    /* A stream states its chunk's sample count in IndexStride and carries no
     * index entries: that count is what lets a receiver frame the bytes. */
    if (d->index_stride == 0u || d->index_stride > KAC_CHUNK_SAMPLES)
        return KAC_E_INDEX;
    if (d->index_entries != 0u)
        return KAC_E_INDEX;
    ssz = kac_snapset_bytes(d->channels);
    if ((d->flags & KAC_FLAG_INIT) != 0u && (uint64_t)len < (uint64_t)off + (uint64_t)ssz)
        return KAC_E_SIZE;

    /* The length fields were checked zero above; IndexStride was validated as
     * the chunk length and is dropped after framing. TotalSamples becomes the
     * running fed-sample count. */
    d->total         = 0u;
    d->data_bytes    = 0u;
    d->index_stride  = 0u;
    d->index_entries = 0u;
    d->loop_snap     = NULL;
    d->idx_off       = NULL;
    d->idx_snap      = NULL;
    d->init_snap     = ((d->flags & KAC_FLAG_INIT) != 0u) ? head + off : NULL;
    d->data          = NULL; /* the first feed supplies it */
    d->pos           = 0u;
    d->loop_en       = 0;
    d->stream        = 1;

    rc = kacdec_start(d);
    if (rc != KAC_OK)
        return rc;
    /* The preamble is consumed here; INIT_STATE was loaded into the handle. */
    d->init_snap = NULL;
    d->blk_start = 0u;
    d->blk_len   = 0u;
    d->blk_off   = 0u;
    return KAC_OK;
}

int kacdec_stream_open(kacdec_t *restrict d, const uint8_t *restrict head, size_t len)
{
    int rc;
    if (!d)
        return KAC_E_ARG;
    rc = open_stream(d, head, len);
    if (rc != KAC_OK)
        kacdec_inert(d);
    return rc;
}

int kacdec_stream_feed(kacdec_t *restrict d, const uint8_t *restrict blk, size_t len)
{
    uint32_t start, samples, nbytes, limit;
    unsigned nch, n, nsl, slbytes;

    if (!d || !blk)
        return KAC_E_ARG;
    if (!d->stream)
        return KAC_E_ARG; /* a file is handed over whole, at open */
    if (d->pos != d->total)
        return KAC_E_ARG; /* the previous feed is not decoded yet */
    nch     = (unsigned)d->channels;
    slbytes = KAC_SLICE_SIZE * nch; /* one slice, every tier, every channel count */

    /* Bound before computing slice count so 32-bit arithmetic is safe. */
    limit = 1u + (KAC_CHUNK_SAMPLES / kac_narrowest_n()) * slbytes;
    if (len == 0u || len > (size_t)limit)
        return KAC_E_SIZE;
    nbytes = (uint32_t)len;
    start  = d->total;

    /* Section 3.1 holds here too: the header's Tier is chunk 0's byte. */
    if (kacdec_tier_byte(d, (unsigned)blk[0], start == 0u, &n) != KAC_OK)
        return KAC_E_TIER;
    if ((nbytes - 1u) % slbytes != 0u)
        return KAC_E_SIZE;
    nsl = (nbytes - 1u) / slbytes;
    /* Every tier's n divides KAC_CHUNK_SAMPLES, so the bound on the slice count
     * is also the bound on the chunk length. */
    if (nsl == 0u || nsl > KAC_CHUNK_SAMPLES / n)
        return KAC_E_SIZE;
    samples = nsl * n;
    if (samples > KAC_CHUNK_SAMPLES)
        return KAC_E_SIZE;
    if (samples > KAC_MAX_TOTAL - start)
        return KAC_E_TOTAL;
    d->data  = blk;
    d->total = start + samples;
    /* The same entry the file path takes into chunk 0: the tier byte at
     * slice_off - 1 is the one this feed was validated against. */
    kacdec_set_block(d, start, 1u);
    /* The chunk guard cannot fire here: a feed ends exactly at its own end. */
    return KAC_OK;
}

int32_t kacdec_read(kacdec_t *restrict d, int16_t *restrict out, uint32_t frames)
{
    if (!d)
        return KAC_E_ARG;
    if (frames == 0u)
        return 0; /* a zero-frame read touches nothing and needs no buffer */
    if (!out)
        return KAC_E_ARG;
    if (d->loop_en)
        return kacdec_decode(d, out, frames, 1);
    if (d->pos >= d->total)
        return 0; /* clean end of stream */
    if (frames > d->total - d->pos)
        frames = d->total - d->pos; /* clamp: the caller reads in fixed blocks */
    return kacdec_decode(d, out, frames, 0);
}

/* Whether every slice the forward skip would read has zero padding bits.
 * Tiers 1..6 fill the slice; T7 leaves its low four bits unused. Read-only,
 * so a seek that fails here has not touched the handle. */
static int kacdec_seek_pad_ok(const kacdec_t *restrict d, uint32_t pos, uint32_t ent,
                              uint32_t end)
{
    uint32_t cur = pos, tb = ent - 1u;

    while (cur < end) {
        uint32_t blk = d->total - cur;
        uint32_t upto, nsl, sl;
        unsigned b, n, w, c;
        uint64_t padmask;

        if (blk > kac_block_for_rate(d->sample_rate))
            blk = kac_block_for_rate(d->sample_rate);
        if (tb >= d->data_bytes)
            return 0;
        b = (unsigned)d->data[tb];
        if (kacdec_tier_byte(d, b, 0, &n) != KAC_OK)
            return 0;
        if ((uint64_t)tb + 1u + (uint64_t)kacdec_slice_bytes(blk, n, d->channels) >
            (uint64_t)d->data_bytes)
            return 0;
        w       = kac_tiers[(b & KAC_TIER_MASK) - 1u].w;
        padmask = (((uint64_t)1u) << (60u - n * w)) - 1u;
        upto    = cur + blk;
        if (upto > end)
            upto = end;
        if (padmask != 0u) {
            nsl = (upto - cur + n - 1u) / n;
            for (sl = 0; sl < nsl; sl++) {
                for (c = 0; c < d->channels; c++) {
                    const uint8_t *sp = d->data + tb + 1u +
                                        ((size_t)sl * d->channels + c) * KAC_SLICE_SIZE;
                    if ((kac_get64(sp) & padmask) != 0u)
                        return 0;
                }
            }
        }
        cur += blk;
        if (cur >= end)
            break;
        {
            uint64_t next = (uint64_t)tb + 1u + kacdec_slice_bytes(blk, n, d->channels);
            if (next >= d->data_bytes)
                return 0;
            tb = (uint32_t)next;
        }
    }
    return 1;
}

/* Validate an index entry and put the handle at the chunk it names. Returns
 * the number of samples still to decode to reach `sample`, or a negative
 * error. Nothing is written to the handle until every check has passed. Kept
 * out of kacdec_seek so its locals are dead before kacdec_decode is called. */
static KAC_NOINLINE int32_t kacdec_seek_point(kacdec_t *restrict d, uint32_t sample)
{
    uint32_t k, ent, pos, len, nn;
    size_t   ssz;

    if (!(d->flags & KAC_FLAG_SEEK) || d->index_stride == 0)
        return KAC_E_INDEX;
    if (sample >= d->total)
        return KAC_E_RANGE;
    k = sample / d->index_stride;
    if (k >= d->index_entries)
        return KAC_E_INDEX;
    /* Offsets cannot be derived from sample position (the tier sequence decides
     * bytes), so validate that the entry points at a real chunk of matching size. */
    ent = kac_get32(d->idx_off + (size_t)k * 4u);
    pos = k * d->index_stride;
    if (ent < 1u || ent >= d->data_bytes)
        return KAC_E_INDEX;
    /* The entry's byte is a tier byte; this also keeps kac_tiers indexed inside
     * its bounds, since kacdec_set_block trusts the validated tier. */
    if (kacdec_tier_byte(d, (unsigned)d->data[ent - 1u], 0, &nn) != KAC_OK)
        return KAC_E_INDEX;
    len = d->total - pos;
    if (len > kac_block_for_rate(d->sample_rate))
        len = kac_block_for_rate(d->sample_rate);
    if ((uint64_t)ent + (uint64_t)kacdec_slice_bytes(len, nn, d->channels) >
        (uint64_t)d->data_bytes)
        return KAC_E_INDEX;

    ssz = kac_snapset_bytes(d->channels);
    {
        unsigned       mode = kac_mode_of_tier_byte((unsigned)d->data[ent - 1u]);
        const uint8_t *snap = d->idx_snap + (size_t)k * ssz;
        unsigned       c;
        int            rc;

        /* kac_snap_load rejects exactly a reserved or mismatched mode byte;
         * check it over every record before changing the handle. */
        for (c = 0; c < d->channels; c++) {
            unsigned m = snap[(size_t)c * KAC_SNAP_SIZE + 32u];
            if ((m & KAC_MODE_RESERVED) != 0u || m != (mode & (unsigned)~KAC_MODE_RESERVED))
                return KAC_E_SNAP;
        }
        if (sample > pos && !kacdec_seek_pad_ok(d, pos, ent, sample))
            return KAC_E_DATA;
        /* All checks are done; commit the new state. The mode loop above
         * mirrors every rejecting condition in kac_snap_load(), so the load
         * cannot fail here; keep the handle inert only as a defensive fallback
         * for a future mismatch, since set_block has already touched d. */
        kacdec_set_block(d, pos, ent);
        rc = kacdec_snapset_load(d, snap, mode);
        if (rc != KAC_OK) {
            kacdec_inert(d);
            return rc;
        }
    }
    d->pos = pos;
    return (int32_t)(sample - pos);
}

int kacdec_seek(kacdec_t *restrict d, uint32_t sample)
{
    int32_t skip;

    if (!d)
        return KAC_E_ARG;
    skip = kacdec_seek_point(d, sample);
    if (skip < 0)
        return (int)skip;
    if (skip > 0) {
        int32_t got = kacdec_decode(d, NULL, (uint32_t)skip, 0);

        /* kacdec_seek_point() pre-checked the chunk walk and T7 padding for
         * every slice this skip reads, so a handle that passed it cannot fail
         * here; decode() already advanced d bit by bit, and there is no small
         * rollback for a late decode error. Treat any short result as data
         * corruption too rather than report a partial seek as KAC_OK. */
        if (got != skip) {
            if (got >= 0)
                got = KAC_E_DATA;
            kacdec_inert(d);
            return (int)got;
        }
    }
    return KAC_OK;
}
