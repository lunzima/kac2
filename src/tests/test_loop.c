/* test_loop.c -- seamless looping: for every combination of an unaligned loop
 * start and a loop end that may fall inside a slice, three loop passes must
 * equal the linear decode of the same region, sample for sample. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "kac.h"
#include "kac.h"
#include "kac_test_util.h"

static void gen(int16_t *pcm, uint32_t frames, unsigned ch)
{
    uint32_t i;
    unsigned c;
    uint32_t seed = 777u;
    for (i = 0; i < frames; i++) {
        double t = (double)i / 44100.0;
        for (c = 0; c < ch; c++) {
            double v = sin(2.0 * 3.14159265358979 * 330.0 * t) * 18000.0 +
                       sin(2.0 * 3.14159265358979 * 990.0 * t) * 4000.0;
            seed = seed * 1103515245u + 12345u;
            v += (double)((int)((seed >> 16) & 0x3FF) - 512) * 0.5;
            if (v > 32767.0)
                v = 32767.0;
            if (v < -32768.0)
                v = -32768.0;
            pcm[i * ch + c] = (int16_t)v;
        }
    }
}

/* Read and drop n frames; used to reach the loop start without buffering. */
static int discard_frames(kacdec_t *d, uint32_t n)
{
    int16_t scratch[128 * KAC_MAX_CHANNELS];
    while (n > 0) {
        uint32_t take = (n > 128u) ? 128u : n;
        int32_t  got  = kacdec_read(d, scratch, take);
        if (got <= 0)
            return -1;
        n -= (uint32_t)got;
    }
    return 0;
}

/* The byte offset of the data area in a file image that carries only the
 * optional leading snapshots this test sets up. */
static size_t data_offset(const uint8_t *image, unsigned ch)
{
    size_t ssz = kac_snapset_bytes(ch);
    return KAC_HDR_SIZE + ((image[5] & KAC_FLAG_INIT) ? ssz : 0u) +
           ((image[5] & KAC_FLAG_LOOP) ? ssz : 0u);
}

static uint32_t rnd_next(uint32_t *s)
{
    *s = *s * 1664525u + 1013904223u;
    return *s;
}

/* A left/right file whose first block does not benefit from the cross term and
 * whose later blocks do. The loop point sits on the last sample of the first
 * block, so the wrapped decode enters a cross chunk after one sample: the cross
 * history the loop snapshot restores is the four left levels before the wrap.
 * The same file carries a seek index at every block, and every index point must
 * decode as the linear decode does. */
static void run_cross_loop_case(void)
{
    const uint32_t frames = 840u * 3u;
    const uint32_t stride = 840u;
    const uint32_t ls     = 839u;
    const uint32_t le     = frames;
    const unsigned ch     = 2u;
    const unsigned tier   = 4u;
    const int      npass  = 3;
    const uint32_t seg    = le - ls;
    int16_t       *pcm    = (int16_t *)malloc((size_t)frames * ch * sizeof(int16_t));
    int16_t       *ref    = (int16_t *)malloc((size_t)frames * ch * sizeof(int16_t));
    int16_t       *out    = (int16_t *)malloc((size_t)seg * npass * ch * sizeof(int16_t));
    int16_t       *sout   = (int16_t *)malloc((size_t)frames * ch * sizeof(int16_t));
    enc_opts       o;
    kac_t          g;
    kacdec_t       d;
    uint8_t       *image;
    size_t         len = 0;
    uint32_t       seed = 12345u, i;
    int            mism = 0, smism = 0, saw_plain = 0, saw_cross = 0, badmode = 0;
    int32_t        got;

    kac_tu_cases++;
    if (!pcm || !ref || !out || !sout) {
        kac_tu_fail++;
        goto done;
    }
    for (i = 0; i < frames; i++) {
        int32_t l;
        if (i < 840u) {
            pcm[2u * i]      = (int16_t)((int32_t)(rnd_next(&seed) >> 8 & 0xFFFF) - 32768);
            pcm[2u * i + 1u] = (int16_t)((int32_t)(rnd_next(&seed) >> 8 & 0xFFFF) - 32768);
        } else {
            l = (int32_t)((pcm[2u * (i - 1u)] * 3 + (int32_t)(rnd_next(&seed) >> 8 & 0xFFFF) / 16 -
                           1000) /
                          4);
            pcm[2u * i]      = (int16_t)l;
            pcm[2u * i + 1u] = (int16_t)((pcm[2u * (i - 1u)] + pcm[2u * (i - 2u)]) / 2 +
                                         (int32_t)(rnd_next(&seed) >> 8 & 0xFFFF) / 64 - 500);
        }
    }

    enc_opts_default(&o);
    o.tier       = (int)tier;
    o.ms_mode    = KAC_MS_LR;
    o.loop_start = ls;
    o.loop_end   = le;
    o.stride     = stride;
    image        = enc_image(pcm, frames, ch, 44100u, &o, &len, &g);
    if (!image) {
        fprintf(stderr, "FAIL: cross loop encode\n");
        kac_tu_fail++;
        goto done;
    }
    { /* The fixture must really hold a plain block followed by a cross block. */
        const uint8_t *data = image + data_offset(image, ch);
        uint32_t       cov = 0, tb = 0;

        while (cov < frames) {
            unsigned b  = data[tb];
            unsigned n  = kac_tiers[(b & KAC_TIER_MASK) - 1u].n;
            uint32_t blk = frames - cov;
            if (blk > kac_block_for_rate(44100u))
                blk = kac_block_for_rate(44100u);
            if ((b & KAC_BLOCK_XCROSS) != 0u && (b & KAC_BLOCK_MS) == 0u)
                saw_cross++;
            else if ((b & KAC_BLOCK_XCROSS) == 0u && (b & KAC_BLOCK_MS) == 0u)
                saw_plain++;
            else
                badmode++;
            tb += 1u + ((blk + n - 1u) / n) * KAC_SLICE_SIZE * ch;
            cov += blk;
        }
        if (!saw_plain || !saw_cross || badmode) {
            fprintf(stderr, "FAIL: cross loop fixture has plain=%d cross=%d other=%d\n",
                    saw_plain, saw_cross, badmode);
            kac_tu_fail++;
        }
    }

    kacdec_init(&d);
    if (kacdec_open(&d, image, len) != KAC_OK || kacdec_read(&d, ref, frames) != (int32_t)frames) {
        fprintf(stderr, "FAIL: cross loop linear decode\n");
        kac_tu_fail++;
        free(image);
        goto done;
    }
    kacdec_close(&d);

    kacdec_init(&d);
    if (kacdec_open(&d, image, len) != KAC_OK) {
        kac_tu_fail++;
    } else {
        if (discard_frames(&d, ls) != 0) {
            fprintf(stderr, "FAIL: cross loop read to loop start\n");
            kac_tu_fail++;
        } else {
            kacdec_set_loop(&d, 1);
            got = kacdec_read(&d, out, seg * (uint32_t)npass);
            if (got != (int32_t)(seg * (uint32_t)npass)) {
                fprintf(stderr, "FAIL: cross loop read %d want %u\n", got, seg * (uint32_t)npass);
                kac_tu_fail++;
            } else {
                uint32_t pass, j, c;
                for (pass = 0; pass < (uint32_t)npass; pass++)
                    for (j = 0; j < seg; j++)
                        for (c = 0; c < ch; c++)
                            if (out[(pass * seg + j) * ch + c] != ref[(ls + j) * ch + c])
                                mism++;
                if (mism) {
                    fprintf(stderr, "FAIL: cross loop after a plain chunk: %d values differ\n",
                            mism);
                    kac_tu_fail++;
                }
            }
            kacdec_set_loop(&d, 0);
        }
        kacdec_close(&d);
    }

    for (i = 0; i <= (frames - 1u) / stride; i++) {
        uint32_t s = i * stride, j;
        kacdec_init(&d);
        if (kacdec_open(&d, image, len) != KAC_OK || kacdec_seek(&d, s) != KAC_OK ||
            kacdec_read(&d, sout, frames - s) != (int32_t)(frames - s)) {
            fprintf(stderr, "FAIL: cross seek %u\n", s);
            kac_tu_fail++;
            kacdec_close(&d);
            continue;
        }
        for (j = 0; j < (frames - s) * ch; j++)
            if (sout[j] != ref[s * ch + j])
                smism++;
        if (smism) {
            fprintf(stderr, "FAIL: cross seek %u: %d values differ\n", s, smism);
            kac_tu_fail++;
            smism = 0;
        }
        kacdec_close(&d);
    }
    if (mism == 0 && kac_tu_fail == 0)
        printf("  ok  cross history survives a loop wrap and every seek (%d plain, %d cross blocks)\n",
               saw_plain, saw_cross);
    free(image);
done:
    free(pcm);
    free(ref);
    free(out);
    free(sout);
}

static void run_loop_case(const int16_t *pcm, uint32_t frames, unsigned ch, unsigned tier,
                          uint32_t ls, uint32_t le, uint32_t chunk)
{
    enc_opts  o;
    kac_t     g;
    uint8_t  *image;
    size_t    len = 0;
    kacdec_t  d;
    int16_t  *ref, *out;
    uint32_t  seg = le - ls, pass, i;
    int32_t   got;
    int       mism  = 0;
    const int npass = 3;

    enc_opts_default(&o);
    o.tier       = (int)tier;
    o.loop_start = ls;
    o.loop_end   = le;
    o.chunk      = chunk;
    kac_tu_cases++;

    image = enc_image(pcm, frames, ch, 44100, &o, &len, &g);
    if (!image) {
        fprintf(stderr, "FAIL: encode T%u ls=%u le=%u\n", tier, ls, le);
        kac_tu_fail++;
        return;
    }
    ref = (int16_t *)malloc((size_t)frames * ch * sizeof(int16_t));
    out = (int16_t *)malloc((size_t)seg * npass * ch * sizeof(int16_t));
    if (!ref || !out) {
        free(image);
        free(ref);
        free(out);
        return;
    }

    kacdec_init(&d);
    got = kacdec_open(&d, image, len);
    if (got != KAC_OK) {
        fprintf(stderr, "FAIL: open %d\n", got);
        kac_tu_fail++;
        goto done;
    }
    if (!(d.flags & KAC_FLAG_LOOP)) {
        fprintf(stderr, "FAIL: no loop flag\n");
        kac_tu_fail++;
        goto done;
    }
    if (kacdec_read(&d, ref, frames) != (int32_t)frames) {
        fprintf(stderr, "FAIL: linear read\n");
        kac_tu_fail++;
        goto done;
    }

    kacdec_init(&d);
    if (kacdec_open(&d, image, len) != KAC_OK) {
        kac_tu_fail++;
        goto done;
    }
    if (discard_frames(&d, ls) != 0) {
        fprintf(stderr, "FAIL: read to loop start T%u ls=%u\n", tier, ls);
        kac_tu_fail++;
        goto done;
    }
    kacdec_set_loop(&d, 1);
    got = kacdec_read(&d, out, seg * (uint32_t)npass);
    if (got != (int32_t)(seg * (uint32_t)npass)) {
        fprintf(stderr, "FAIL: loop read %d want %u (T%u ls=%u le=%u)\n", got,
                seg * (uint32_t)npass, tier, ls, le);
        kac_tu_fail++;
        goto done;
    }
    for (pass = 0; pass < (uint32_t)npass; pass++)
        for (i = 0; i < seg; i++)
            for (unsigned c = 0; c < ch; c++) {
                int16_t gv = out[(pass * seg + i) * ch + c];
                int16_t ev = ref[(ls + i) * ch + c];
                if (gv != ev && mism < 5)
                    fprintf(stderr, "  pass=%u i=%u c=%u got=%d want=%d\n", pass, i, c, gv, ev);
                if (gv != ev)
                    mism++;
            }
    if (mism) {
        fprintf(stderr, "FAIL: T%u ls=%u le=%u mismatches %d\n", tier, ls, le, mism);
        kac_tu_fail++;
    }
done:
    kacdec_close(&d);
    free(ref);
    free(out);
    free(image);
}

int main(void)
{
    const uint32_t frames = 6000;
    int16_t       *pcm;
    unsigned       tier, ci, li, ki, ci2;
    unsigned       chs[2]    = {1, 2};
    uint32_t       chunks[2] = {7, 512};

    pcm = (int16_t *)malloc((size_t)frames * 2 * sizeof(int16_t));
    if (!pcm)
        return 1;
    gen(pcm, frames, 2);

    printf("== loop boundaries, unaligned start and end ==\n");
    for (ci = 0; ci < 2; ci++)
        for (tier = 1; tier <= 5; tier++) {
            unsigned n = kac_tiers[tier - 1].n;
            uint32_t ls_set[7], len_set[6];
            unsigned nls = 0, nlen = 0;

            ls_set[nls++]   = 0;
            ls_set[nls++]   = 1;
            ls_set[nls++]   = n - 1;
            ls_set[nls++]   = n;
            ls_set[nls++]   = n + 3;
            ls_set[nls++]   = 2 * n + 1;
            ls_set[nls++]   = 10u * n + (n > 4 ? 2u : 1u);
            len_set[nlen++] = 1;
            len_set[nlen++] = 3;
            len_set[nlen++] = n - 1;
            len_set[nlen++] = n;
            len_set[nlen++] = n + 1;
            len_set[nlen++] = 2 * n + 5;

            for (li = 0; li < nls; li++)
                for (ki = 0; ki < nlen; ki++) {
                    uint32_t ls = ls_set[li], le = ls + len_set[ki];
                    if (le > frames)
                        continue;
                    for (ci2 = 0; ci2 < 2u; ci2++)
                        run_loop_case(pcm, frames, chs[ci], tier, ls, le, chunks[ci2]);
                }
        }
    printf("loop combinations %d\n", kac_tu_cases);
    printf("== cross chunks across the loop point ==\n");
    run_cross_loop_case();
    free(pcm);
    return kac_tu_report("test_loop", "cases");
}
