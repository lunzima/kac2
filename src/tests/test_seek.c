/* test_seek.c -- decoding after a seek must match the linear decode of the
 * same region; out of range seeks must be refused. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include "kac.h"
#include "kac_test_util.h"

static void expect(int ok, const char *fmt, ...)
{
    va_list ap;
    kac_tu_cases++;
    if (ok)
        return;
    kac_tu_fail++;
    va_start(ap, fmt);
    fprintf(stderr, "FAIL: ");
    vfprintf(stderr, fmt, ap);
    fprintf(stderr, "\n");
    va_end(ap);
}

static uint32_t seek_get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

int main(void)
{
    const uint32_t frames = 5000;
    const unsigned ch     = 2;
    int16_t       *pcm, *ref, *tail;
    enc_opts       o;
    kac_t          g;
    uint8_t       *image = NULL;
    size_t         len   = 0;
    kacdec_t       d;
    uint32_t       i, stride;
    unsigned       tier;
    int            rc;

    pcm  = (int16_t *)malloc((size_t)frames * ch * sizeof(int16_t));
    ref  = (int16_t *)malloc((size_t)frames * ch * sizeof(int16_t));
    tail = (int16_t *)malloc((size_t)frames * ch * sizeof(int16_t));
    if (!pcm || !ref || !tail)
        return 1;
    for (i = 0; i < frames * ch; i++)
        pcm[i] = (int16_t)((((i / 2u) * 6151u) % 65000u) - 32500);

    printf("== seek index ==\n");
    for (tier = 1; tier <= KAC_TIER_MAX; tier++) {
        /* Densest legal index: one point per file block, where the index can
         * exceed the slice data and expose buffer-bound mistakes. */
        unsigned n = kac_tiers[tier - 1].n;
        stride     = kac_block_for_rate(44100);
        enc_opts_default(&o);
        o.tier       = (int)tier;
        o.stride     = stride;
        o.loop_start = 111;
        o.loop_end   = 4000;
        free(image);
        image = enc_image(pcm, frames, ch, 44100, &o, &len, &g);
        expect(image != NULL, "T%u encode", tier);
        if (!image)
            continue;
        {   /* Section 3.4 accounting: 33 bytes per channel plus the 16-byte cross
             * record is 82 bytes of state; with the 4-byte offset an index item
             * is 86 bytes in stereo and 37 bytes in mono. */
            const size_t ssz = kac_snapset_bytes(ch);
            size_t       pre = KAC_HDR_SIZE + ((image[5] & KAC_FLAG_INIT) ? ssz : 0u) +
                               ((image[5] & KAC_FLAG_LOOP) ? ssz : 0u);
            uint32_t     db  = (uint32_t)image[24] | ((uint32_t)image[25] << 8) |
                              ((uint32_t)image[26] << 16) | ((uint32_t)image[27] << 24);
            uint32_t     ent = (uint32_t)image[32] | ((uint32_t)image[33] << 8) |
                               ((uint32_t)image[34] << 16) | ((uint32_t)image[35] << 24);

            expect(ssz == 82u && 4u + ssz == 86u,
                   "stereo state set is 82 B and an index item 86 B (%zu)", ssz);
            expect(kac_snapset_bytes(1) == 33u && 4u + kac_snapset_bytes(1) == 37u,
                   "mono state set is 33 B and an index item 37 B");
            expect(len == pre + db + (size_t)ent * (4u + ssz),
                   "T%u image length = header + states + data + %u x 86 B index (%zu)", tier,
                   ent, len);
        }

        kacdec_init(&d);
        rc = kacdec_open(&d, image, len);
        expect(rc == KAC_OK, "T%u open rc=%d", tier, rc);
        expect(kacdec_read(&d, ref, frames) == (int32_t)frames, "T%u full decode", tier);

        {
            uint32_t pts[8];
            unsigned np = 0, k;
            pts[np++]   = 0;
            pts[np++]   = 1;
            pts[np++]   = n;
            pts[np++]   = n + 3;
            pts[np++]   = 2u * stride + 1;
            pts[np++]   = 2u * stride + n - 1;
            pts[np++]   = frames / 2u;
            pts[np++]   = frames - 1;
            for (k = 0; k < np; k++) {
                uint32_t s   = pts[k];
                uint32_t rem = frames - s;
                uint32_t j;
                int      mism = 0;

                kacdec_init(&d);
                expect(kacdec_open(&d, image, len) == KAC_OK, "T%u reopen", tier);
                rc = kacdec_seek(&d, s);
                expect(rc == KAC_OK, "T%u seek(%u) rc=%d", tier, s, rc);
                if (rc != KAC_OK)
                    continue;
                expect(d.pos == s, "T%u seek(%u) left pos=%u", tier, s, d.pos);
                rc = kacdec_read(&d, tail, rem);
                expect(rc == (int)rem, "T%u read after seek(%u) rc=%d", tier, s, rc);
                if (rc != (int)rem)
                    continue;
                for (j = 0; j < rem * ch; j++)
                    if (tail[j] != ref[s * ch + j])
                        mism++;
                expect(mism == 0, "T%u seek(%u): %d/%u samples differ", tier, s, mism, rem * ch);
            }
        }

        kacdec_init(&d);
        kacdec_open(&d, image, len);
        rc = kacdec_seek(&d, frames);
        expect(rc == KAC_E_RANGE, "T%u seek(total) rc=%d", tier, rc);
        printf("  ok  T%u stride=%u\n", tier, stride);
    }

    { /* A seek whose snapshot mode cannot be loaded fails before committing:
       * the handle stays exactly where it was and still decodes the old tail. */
        uint8_t *m    = (uint8_t *)malloc(len);
        size_t   ssz  = kac_snapset_bytes(ch);
        uint32_t db   = seek_get32(image + 24);
        uint32_t ent  = seek_get32(image + 32);
        size_t   snap = KAC_HDR_SIZE + ((image[5] & KAC_FLAG_INIT) ? ssz : 0u) +
                      ((image[5] & KAC_FLAG_LOOP) ? ssz : 0u) + db + (size_t)ent * 4u;
        uint32_t oldpos = stride + 13u, k = 2u;
        kacdec_t before;

        expect(m != NULL, "snap fixture buffer");
        if (m) {
            memcpy(m, image, len);
            m[snap + (size_t)k * ssz + KAC_SNAP_SIZE + 32u] |= KAC_MODE_RESERVED;
            kacdec_init(&d);
            expect(kacdec_open(&d, m, len) == KAC_OK, "bad snapshot mode still opens");
            expect(kacdec_seek(&d, oldpos) == KAC_OK, "seek before the bad entry");
            before = d;
            rc     = kacdec_seek(&d, k * stride + 5u);
            expect(rc == KAC_E_SNAP, "seek to a bad snapshot mode rc=%d", rc);
            expect(memcmp(&before, &d, sizeof d) == 0,
                   "a failed snapshot seek leaves the handle untouched");
            rc = kacdec_read(&d, tail, 16u);
            expect(rc == 16, "read after a failed snapshot seek rc=%d", rc);
            if (rc == 16) {
                uint32_t j;
                int      mism = 0;
                for (j = 0; j < 16u * ch; j++)
                    if (tail[j] != ref[oldpos * ch + j])
                        mism++;
                expect(mism == 0, "failed snapshot seek: %d samples differ", mism);
            }
            free(m);
        }
    }

    { /* A forward skip that would decode non-zero T7 padding is refused before
       * the handle is moved. */
        uint8_t *m     = (uint8_t *)malloc(len);
        size_t   ssz   = kac_snapset_bytes(ch);
        uint32_t db    = seek_get32(image + 24);
        size_t   data0 = KAC_HDR_SIZE + ((image[5] & KAC_FLAG_INIT) ? ssz : 0u) +
                       ((image[5] & KAC_FLAG_LOOP) ? ssz : 0u);
        uint32_t ent1   = seek_get32(image + data0 + db + 4u);
        uint32_t oldpos = 5u;
        kacdec_t before;

        expect(m != NULL, "padding fixture buffer");
        if (m) {
            memcpy(m, image, len);
            m[data0 + ent1] |= 0x01u;
            kacdec_init(&d);
            expect(kacdec_open(&d, m, len) == KAC_OK, "bad T7 padding file opens");
            expect(kacdec_read(&d, tail, oldpos) == (int32_t)oldpos, "read before bad padding");
            before = d;
            rc     = kacdec_seek(&d, stride + 3u);
            expect(rc == KAC_E_DATA, "seek over non-zero T7 padding rc=%d", rc);
            expect(memcmp(&before, &d, sizeof d) == 0,
                   "a failed padding seek leaves the handle untouched");
            rc = kacdec_read(&d, tail, 10u);
            expect(rc == 10, "read after a failed padding seek rc=%d", rc);
            if (rc == 10) {
                uint32_t j;
                int      mism = 0;
                for (j = 0; j < 10u * ch; j++)
                    if (tail[j] != ref[oldpos * ch + j])
                        mism++;
                expect(mism == 0, "failed padding seek: %d samples differ", mism);
            }
            free(m);
        }
    }

    free(pcm);
    free(ref);
    free(tail);
    free(image);
    printf("seek checks %d\n", kac_tu_cases);
    return kac_tu_report("test_seek", "checks");
}
