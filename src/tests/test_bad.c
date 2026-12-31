/* test_bad.c -- malformed files must be rejected, without undefined behaviour.
 * Every case runs under the sanitizers as well (see tests/run.sh). */
#include "wav_io.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "kac.h"
#include "kac_test_util.h"

static size_t g_open_len = 0; /* lets a case shorten the image */

static void expect_rc(int got, int want, const char *name)
{
    kac_tu_cases++;
    if (got != want) {
        fprintf(stderr, "FAIL: %s -> rc=%d, want %d\n", name, got, want);
        kac_tu_fail++;
    }
}

static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

struct wav_case {
    uint32_t frames;
    unsigned ch;
    uint32_t rate;
    int      layout;
};

static void wav_fill_pcm(int16_t *pcm, uint32_t frames, unsigned ch)
{
    size_t i, n = (size_t)frames * ch;

    for (i = 0; i < n; i++) {
        uint32_t raw = (uint32_t)((i * 2654435761u) >> 16);
        int32_t  s   = (int32_t)raw - 32768;
        pcm[i]       = (int16_t)s;
    }
    if (n > 0u)
        pcm[0] = (int16_t)-32768;
    if (n > 1u)
        pcm[1] = (int16_t)32767;
    if (n > 2u)
        pcm[2] = 0;
    if (n > 3u)
        pcm[3] = -1;
    if (n > 4u)
        pcm[4] = 1;
    if (n > 5u)
        pcm[n - 1u] = (int16_t)-32768;
}

static uint8_t *wav_emit_chunk(uint8_t *p, const char *tag, const void *body, uint32_t csz)
{
    memcpy(p, tag, 4);
    wav_p32(p + 4, csz);
    if (body && csz)
        memcpy(p + 8, body, csz);
    p += 8u + (size_t)csz;
    if (csz & 1u)
        p++;
    return p;
}

static uint8_t *wav_build(const int16_t *pcm, uint32_t frames, unsigned ch, uint32_t rate,
                          int layout, size_t *out_len)
{
    uint32_t samples = frames * ch;
    size_t   n       = (size_t)samples * 2u;
    uint8_t *b       = (uint8_t *)malloc(n + 1024u);
    uint8_t  fmt[18], small[16];
    uint8_t *p, *data_at;
    uint32_t i;

    if (!b)
        return NULL;
    memset(b, 0, n + 1024u);
    memset(fmt, 0, sizeof fmt);
    wav_p16(fmt, 1u);
    wav_p16(fmt + 2, (uint16_t)ch);
    wav_p32(fmt + 4, rate);
    wav_p32(fmt + 8, rate * ch * 2u);
    wav_p16(fmt + 12, (uint16_t)(ch * 2u));
    wav_p16(fmt + 14, 16u);
    memcpy(b, "RIFF", 4);
    memcpy(b + 8, "WAVE", 4);
    p = b + 12;
    if (layout == 4) {
        small[0] = 0x7fu;
        p        = wav_emit_chunk(p, "JUNK", small, 1u);
    }
    if (layout == 6) {
        small[0] = 'o';
        small[1] = 'k';
        p        = wav_emit_chunk(p, "LIST", small, 2u);
    }
    if (layout != 2 && layout != 6)
        p = wav_emit_chunk(p, "fmt ", fmt, layout == 3 ? 18u : 16u);
    if (layout == 1) {
        small[0] = 0xde;
        small[1] = 0xad;
        small[2] = 0xbe;
        p        = wav_emit_chunk(p, "JUNK", small, 3u);
    }
    if (layout == 4) {
        memcpy(small, "JUNKJUNK", 8);
        p = wav_emit_chunk(p, "JUNK", small, 6u);
        memcpy(small, "12345678", 8);
        p = wav_emit_chunk(p, "LIST", small, 8u);
    }
    memcpy(p, "data", 4);
    wav_p32(p + 4, (uint32_t)n);
    data_at = p + 8;
    p       = data_at + n;
    if (layout == 3) {
        memcpy(small, "abcd", 4);
        p = wav_emit_chunk(p, "LIST", small, 4u);
    }
    if (layout == 5) {
        memcpy(small, "xyz", 3);
        p = wav_emit_chunk(p, "LIST", small, 3u);
    }
    if (layout == 4) {
        memcpy(small, "abcde", 5);
        p = wav_emit_chunk(p, "JUNK", small, 5u);
    }
    if (layout == 2 || layout == 6)
        p = wav_emit_chunk(p, "fmt ", fmt, 16u);
    for (i = 0; i < samples; i++)
        wav_p16(data_at + 2u * i, (uint16_t)pcm[i]);
    wav_p32(b + 4, (uint32_t)((size_t)(p - b) - 8u));
    *out_len = (size_t)(p - b);
    return b;
}

static FILE *wav_open_bytes(const uint8_t *bytes, size_t len)
{
    FILE *f = tmpfile();
    if (!f)
        return NULL;
    if (fwrite(bytes, 1, len, f) != len) {
        fclose(f);
        return NULL;
    }
    return f;
}

static void run_wav_cases(void)
{
    static const struct wav_case cases[16] = {
        {1u, 1u, 44100u, 0},   {2u, 1u, 8000u, 0},    {256u, 1u, 48000u, 0},
        {257u, 1u, 44100u, 1}, {15u, 1u, 22050u, 2},  {37u, 1u, 16000u, 3},
        {64u, 1u, 11025u, 6},  {3u, 1u, 96000u, 4},   {1u, 2u, 44100u, 0},
        {127u, 2u, 48000u, 0}, {128u, 2u, 44100u, 0}, {129u, 2u, 44100u, 1},
        {500u, 2u, 8000u, 2},  {255u, 2u, 32000u, 3}, {1000u, 2u, 44100u, 4},
        {17u, 2u, 192000u, 6}
    };
    uint32_t ci;

    printf("== wav reader/writer ==\n");

    { /* SampleRate == 0 is refused before any PCM allocation. */
        int16_t  pcm[16];
        uint8_t *b;
        size_t   len;
        FILE    *f;
        kac_wav  w;
        unsigned chs[2] = {1u, 2u};
        unsigned c;

        for (c = 0; c < 2u; c++) {
            wav_fill_pcm(pcm, 4u, chs[c]);
            b = wav_build(pcm, 4u, chs[c], 44100u, 0, &len);
            expect_rc(b != NULL, 1, "rate-zero fixture");
            if (!b)
                continue;
            wav_p32(b + 24, 0u);
            f = wav_open_bytes(b, len);
            expect_rc(f != NULL, 1, "tmpfile for rate-zero fixture");
            if (f) {
                expect_rc(wav_read_file(f, &w, KAC_MAX_TOTAL), -1,
                          "wav_read refuses SampleRate == 0");
                expect_rc(w.pcm == NULL && w.frames == 0u && w.channels == 0u, 1,
                          "rate zero leaves the WAV untouched");
                fclose(f);
            }
            free(b);
        }
    }

    { /* A data chunk that is not a whole number of 2*ch frames is refused, not
       * truncated to its whole-frame prefix. */
        int16_t  pcm[16];
        uint8_t *b;
        size_t   len;
        FILE    *f;
        kac_wav  w;
        unsigned chs[2]   = {1u, 2u};
        unsigned tails[2] = {1u, 2u};
        unsigned c;

        for (c = 0; c < 2u; c++) {
            wav_fill_pcm(pcm, 2u, chs[c]);
            b = wav_build(pcm, 2u, chs[c], 44100u, 0, &len);
            expect_rc(b != NULL, 1, "partial-frame fixture");
            if (!b)
                continue;
            b[len] = 0x5au;
            len++;
            wav_p32(b + 4, (uint32_t)(len - 8u));
            wav_p32(b + 40, (uint32_t)((size_t)2u * chs[c] * 2u + tails[c]));
            f = wav_open_bytes(b, len);
            expect_rc(f != NULL, 1, "tmpfile for partial-frame fixture");
            if (f) {
                expect_rc(wav_read_file(f, &w, KAC_MAX_TOTAL), -1,
                          "wav_read refuses a partial frame");
                expect_rc(w.pcm == NULL && w.frames == 0u && w.channels == 0u, 1,
                          "partial frame leaves the WAV untouched");
                fclose(f);
            }
            free(b);
        }
    }

    { /* max_frames boundary: the exact limit is accepted, one less is refused
       * before the PCM buffer is allocated. */
        int16_t  pcm[16];
        uint8_t *b;
        size_t   len;
        FILE    *f;
        kac_wav  w;

        wav_fill_pcm(pcm, 4u, 1u);
        b = wav_build(pcm, 4u, 1u, 44100u, 0, &len);
        expect_rc(b != NULL, 1, "max_frames fixture");
        if (b) {
            f = wav_open_bytes(b, len);
            expect_rc(f != NULL, 1, "tmpfile for max_frames fixture");
            if (f) {
                expect_rc(wav_read_file(f, &w, 4u), 0, "max_frames == frames accepted");
                expect_rc(w.frames == 4u && w.pcm != NULL &&
                              memcmp(w.pcm, pcm, 4u * sizeof(int16_t)) == 0,
                          1, "max_frames boundary PCM is bit exact");
                wav_free(&w);
                expect_rc(wav_read_file(f, &w, 3u), -1, "max_frames == frames-1 refused");
                expect_rc(w.pcm == NULL && w.frames == 0u, 1,
                          "max_frames refusal leaves the WAV untouched");
                fclose(f);
            }
            free(b);
        }
    }

    { /* WAV size fields stay inside 32 bits; an overflowing header is refused
       * before anything is written. */
        FILE    *wf     = tmpfile();
        uint8_t  wh[44];
        uint32_t dbytes = (uint32_t)((uint64_t)KAC_MAX_TOTAL * 2u * 2u);

        expect_rc(wf != NULL, 1, "tmpfile for wav header");
        if (wf) {
            expect_rc(wav_write_header(wf, KAC_MAX_TOTAL, 2u, 44100u), 0,
                      "largest KAC frames fit a WAV header");
            expect_rc(wav_seek(wf, 0u, SEEK_SET) == 0 && fread(wh, 1, 44u, wf) == 44u, 1,
                      "read back the largest WAV header");
            expect_rc(wav_g32(wh + 40) == dbytes, 1, "largest WAV header data size");
            expect_rc(wav_g32(wh + 4) == 36u + dbytes, 1, "largest WAV header RIFF size");
            expect_rc(wav_g32(wh + 28) == 44100u * 2u * 2u, 1,
                      "largest WAV header byte rate");
            expect_rc(wh[36] == 'd' && wh[37] == 'a' && wh[38] == 't' && wh[39] == 'a', 1,
                      "largest WAV header data tag");
            expect_rc(wav_write_header(wf, 0x80000000u, 1u, 44100u), -1,
                      "overflowing WAV data bytes refused");
            expect_rc(wav_write_header(wf, 128u, 1u, 0x80000001u), -1,
                      "overflowing WAV byte rate refused");
            expect_rc(wav_write_header(wf, 128u, 3u, 44100u), -1,
                      "WAV channel count outside 1..2 refused");
            fclose(wf);
        }
    }

    { /* The encoder's buffer bound at the largest accepted frame count is
       * computed without allocating a PCM file. */
        kac_t  g;
        size_t bound;

        kac_init(&g);
        expect_rc(kac_set_num_channels(&g, 2) == 0 && kac_set_in_samplerate(&g, 44100) == 0, 1,
                  "max-frame encoder setup");
        expect_rc(kac_init_params(&g) == 0, 1, "max-frame encoder init_params");
        bound = kac_encode_bufsize(&g, KAC_MAX_TOTAL);
        expect_rc(bound > 0u && (uint64_t)bound <= 0xffffffffu, 1,
                  "encode bound at KAC_MAX_TOTAL fits in 32 bits");
    }

    /* Sixteen valid WAV layouts: read PCM bit-exact, write it back through
     * wav_write_header/wav_write_frames and check every header and payload
     * byte, then read the written WAV back bit-exact. */
    for (ci = 0; ci < 16u; ci++) {
        const struct wav_case *c = &cases[ci];
        size_t                  samples = (size_t)c->frames * c->ch;
        size_t                  n       = samples * sizeof(int16_t);
        int16_t                *pcm     = (int16_t *)malloc(n);
        uint8_t                *b       = NULL;
        size_t                  len = 0, wlen, i;
        FILE                   *f, *of;
        kac_wav                 w, w2;
        char                    nm[64];

        snprintf(nm, sizeof nm, "wav valid case %u (%ux%u@%u layout %d)", ci + 1u, c->frames,
                 c->ch, c->rate, c->layout);
        expect_rc(pcm != NULL, 1, nm);
        if (!pcm)
            continue;
        wav_fill_pcm(pcm, c->frames, c->ch);
        b = wav_build(pcm, c->frames, c->ch, c->rate, c->layout, &len);
        expect_rc(b != NULL, 1, nm);
        if (!b) {
            free(pcm);
            continue;
        }
        f = wav_open_bytes(b, len);
        expect_rc(f != NULL, 1, nm);
        if (!f) {
            free(b);
            free(pcm);
            continue;
        }
        expect_rc(wav_read_file(f, &w, KAC_MAX_TOTAL), 0, nm);
        expect_rc(w.frames == c->frames && w.channels == c->ch && w.rate == c->rate, 1, nm);
        expect_rc(w.pcm != NULL && memcmp(w.pcm, pcm, n) == 0, 1, nm);
        wav_free(&w);
        fclose(f);

        of = tmpfile();
        expect_rc(of != NULL, 1, nm);
        if (of) {
            uint8_t *wb;

            expect_rc(wav_write_header(of, c->frames, c->ch, c->rate), 0, nm);
            expect_rc(wav_write_frames(of, pcm, c->frames, c->ch), 0, nm);
            wav_seek(of, 0u, SEEK_END);
            wlen = (size_t)wav_tell(of);
            expect_rc(wlen == 44u + n, 1, nm);
            wb = (uint8_t *)malloc(wlen ? wlen : 1u);
            expect_rc(wb != NULL, 1, nm);
            if (wb) {
                expect_rc(wav_seek(of, 0u, SEEK_SET) == 0 && fread(wb, 1, wlen, of) == wlen,
                          1, nm);
                expect_rc(memcmp(wb, "RIFF", 4) == 0 && memcmp(wb + 8, "WAVE", 4) == 0 &&
                              memcmp(wb + 12, "fmt ", 4) == 0 && memcmp(wb + 36, "data", 4) == 0,
                          1, nm);
                expect_rc(wav_g32(wb + 4) == 36u + (uint32_t)n && wav_g32(wb + 16) == 16u &&
                              wav_g16(wb + 20) == 1u && wav_g16(wb + 22) == c->ch &&
                              wav_g32(wb + 24) == c->rate &&
                              wav_g32(wb + 28) == c->rate * c->ch * 2u &&
                              wav_g16(wb + 32) == (uint16_t)(c->ch * 2u) &&
                              wav_g16(wb + 34) == 16u && wav_g32(wb + 40) == (uint32_t)n,
                          1, nm);
                {
                    int bytes_ok = 1;
                    for (i = 0; i < samples; i++) {
                        uint16_t u = (uint16_t)pcm[i];
                        if (wb[44u + 2u * i] != (uint8_t)(u & 0xffu) ||
                            wb[45u + 2u * i] != (uint8_t)(u >> 8))
                            bytes_ok = 0;
                    }
                    expect_rc(bytes_ok, 1, nm);
                }
                expect_rc(wav_read_file(of, &w2, KAC_MAX_TOTAL), 0, nm);
                expect_rc(w2.frames == c->frames && w2.channels == c->ch && w2.rate == c->rate &&
                              w2.pcm != NULL && memcmp(w2.pcm, pcm, n) == 0,
                          1, nm);
                wav_free(&w2);
                free(wb);
            }
            fclose(of);
        }
        free(b);
        free(pcm);
    }
    printf("  ok  wav bit-exact valid cases: 16\n");
}

int main(void)
{
    const uint32_t frames = 500;
    const unsigned ch     = 2;
    int16_t       *pcm, *out;
    enc_opts       o;
    kac_t          g;
    uint8_t       *base;
    size_t         len = 0;
    kacdec_t       d;
    uint32_t       i, data_bytes;
    int            rc;

    pcm = (int16_t *)malloc((size_t)frames * ch * sizeof(int16_t));
    out = (int16_t *)malloc((size_t)frames * ch * sizeof(int16_t));
    if (!pcm || !out)
        return 1;
    for (i = 0; i < frames * ch; i++)
        pcm[i] = (int16_t)(((i * 7919u) % 60000u) - 30000);

    enc_opts_default(&o);
    o.tier       = 3;
    o.loop_start = 77;
    o.loop_end   = 377;
    o.stride     = kac_block_for_rate(44100); /* the densest index there is */
    base         = enc_image(pcm, frames, ch, 44100, &o, &len, &g);
    if (!base) {
        fprintf(stderr, "base encode failed\n");
        return 1;
    }
    data_bytes = get32(base + 24);
    kacdec_init(&d);
    rc = kacdec_open(&d, base, len);
    if (rc != KAC_OK) {
        fprintf(stderr, "base file rejected rc=%d\n", rc);
        return 1;
    }

    printf("== malformed input (DataBytes=%u, entries=%u) ==\n", data_bytes, get32(base + 32));

#define MUTATE(name, want, ...)                                                                    \
    do {                                                                                           \
        uint8_t *m = (uint8_t *)malloc(len);                                                       \
        memcpy(m, base, len);                                                                      \
        g_open_len = len;                                                                          \
        __VA_ARGS__;                                                                               \
        expect_rc(kacdec_open(&d, m, g_open_len), want, name);                                     \
        free(m);                                                                                   \
    } while (0)

    MUTATE("bad magic", KAC_E_MAGIC, m[0] = 'X');
    MUTATE("magic not NUL padded", KAC_E_MAGIC, m[3] = 1);
    MUTATE("version 1 (KAC1 v1 format)", KAC_E_VERSION, m[4] = 1);
    MUTATE("version 3 (V3 format)", KAC_E_VERSION, m[4] = 3);
    /* bit3 is the M/S declaration (KAC_SPEC.md Section 3.1); bits 4-7 are reserved. */
    MUTATE("reserved flag bit5", KAC_E_FLAGS, m[5] |= 0x20);
    MUTATE("reserved flag bit7", KAC_E_FLAGS, m[5] |= 0x80);
    MUTATE("channels 3", KAC_E_CHANNEL, m[6] = 3);
    MUTATE("channels 0", KAC_E_CHANNEL, m[6] = 0);
    /* bit3 of the Tier field is the file's channel form, and the form has to be
     * declared in Flags before a file may carry it. The header Tier byte is chunk
     * 0's tier byte, so an undeclared form is a bad tier byte (KAC_E_TIER), the
     * same code a later chunk with bit3 set and Flags.MS=0 gets. */
    /* The base file is stereo and its form is its own, so the contradiction has to
     * be built here rather than assumed: clear the declaration and set the bit. */
    MUTATE("coded form without the Flags bit", KAC_E_TIER, m[5] &= (uint8_t)~KAC_FLAG_MS;
           m[7] |= KAC_BLOCK_MS);
    MUTATE("coded form bit4 in the Tier field", KAC_E_TIER, m[7] |= 0x10);
    MUTATE("reserved Tier bit6", KAC_E_TIER, m[7] |= KAC_BLOCK_RESERVED);
    /* T7 is the widest tier and is admitted, so the out-of-range fixture uses
     * 8; 0 and 255 still cover the other side of the rule. */
    MUTATE("tier 8", KAC_E_TIER, m[7] = KAC_TIER_MAX + 1);
    MUTATE("tier 0", KAC_E_TIER, m[7] = 0);
    MUTATE("tier 255", KAC_E_TIER, m[7] = 255);
    MUTATE("total samples 0", KAC_E_TOTAL, put32(m + 12, 0));
    MUTATE("total samples above the 2^28 bound", KAC_E_TOTAL, put32(m + 12, KAC_MAX_TOTAL + 1u));
    MUTATE("total samples at u32 max", KAC_E_TOTAL, put32(m + 12, 0xffffffffu));
    /* One byte more than the walk would need is also one byte more than the image
     * holds: a file states its own size, so the length rule sees it before the
     * block chain is read at all. */
    MUTATE("data bytes + 1", KAC_E_SIZE, put32(m + 24, data_bytes + 1));
    MUTATE("data bytes 0", KAC_E_DATA, put32(m + 24, 0));
    MUTATE("data bytes one slice short", KAC_E_DATA,
           put32(m + 24, data_bytes - KAC_SLICE_SIZE * KAC_MAX_CHANNELS));
    MUTATE("truncated by 1", KAC_E_SIZE, g_open_len = len - 1);
    MUTATE("header only, 35 bytes", KAC_E_SIZE, g_open_len = KAC_HDR_SIZE - 1u);
    MUTATE("truncated index", KAC_E_SIZE, g_open_len = len - 40);
    MUTATE("truncated loop snapshot", KAC_E_SIZE,
           g_open_len = len - kac_snapset_bytes(KAC_MAX_CHANNELS));
    MUTATE("loop start == loop end", KAC_E_LOOP, put32(m + 16, 100); put32(m + 20, 100));
    MUTATE("loop start > loop end", KAC_E_LOOP, put32(m + 16, 300); put32(m + 20, 100));
    MUTATE("loop start >= total", KAC_E_LOOP, put32(m + 16, 500); put32(m + 20, 501));
    MUTATE("loop end > total", KAC_E_LOOP, put32(m + 20, 501));
    MUTATE("stride not a multiple of the block", KAC_E_INDEX, put32(m + 28, 61));
    MUTATE("stride 0 with SEEK flag", KAC_E_INDEX, put32(m + 28, 0));
    MUTATE("index entries + 1", KAC_E_INDEX, put32(m + 32, get32(m + 32) + 1));
    MUTATE("index entries - 1", KAC_E_INDEX, put32(m + 32, get32(m + 32) - 1));
    MUTATE("stride out of range", KAC_E_INDEX, put32(m + 28, 65535));
    MUTATE("no SEEK flag, stride set", KAC_E_INDEX, m[5] &= (uint8_t)~KAC_FLAG_SEEK);
    MUTATE("no SEEK flag, entries set", KAC_E_INDEX, m[5] &= (uint8_t)~KAC_FLAG_SEEK;
           put32(m + 28, 0));
#undef MUTATE

    { /* One channel has no pair, so the coded form cannot mean anything in a
       * mono file: a tier byte that carries it is refused however that file's
       * Flags read. The header Tier byte is chunk 0's tier byte, so the bad
       * combination is KAC_E_TIER, exactly as it is on any later chunk. */
        enc_opts om;
        uint8_t *mono;
        size_t   mlen = 0;

        enc_opts_default(&om);
        om.tier = 3;
        mono    = enc_image(pcm, frames, 1, 44100, &om, &mlen, &g);
        expect_rc(mono != NULL, 1, "mono file encodes");
        if (mono) {
            kacdec_init(&d);
            expect_rc(kacdec_open(&d, mono, mlen), KAC_OK, "mono file opens");
            mono[7] |= KAC_BLOCK_MS;
            kacdec_init(&d);
            expect_rc(kacdec_open(&d, mono, mlen), KAC_E_TIER,
                      "mono file carrying the coded form");
            free(mono);
        }
    }

    { /* T7 is the one tier that does not fill the slice -- 4 + 8*7 is 60 --
       * so four bits below the last index are padding. They are not payload,
       * and a byte string that decodes is one byte string, so a non-zero bit
       * there must be rejected rather than ignored. The base file is T3 and
       * fills its slices, so this encodes its own. */
        enc_opts o7;
        uint8_t *t7;
        size_t   l7  = 0;
        uint32_t off = (uint32_t)KAC_HDR_SIZE;

        enc_opts_default(&o7);
        o7.tier = KAC_TIER_MAX;
        t7      = enc_image(pcm, frames, ch, 44100, &o7, &l7, &g);
        expect_rc(t7 != NULL, 1, "T7 file encodes");
        if (t7) {
            if (t7[5] & KAC_FLAG_INIT)
                off += (uint32_t)kac_snapset_bytes(ch);
            if (t7[5] & KAC_FLAG_LOOP)
                off += (uint32_t)kac_snapset_bytes(ch);
            off += 1u; /* past block 0's tier byte, to its first slice */

            kacdec_init(&d);
            expect_rc(kacdec_open(&d, t7, l7), KAC_OK, "T7 file opens");
            expect_rc(kacdec_read(&d, out, frames), (int)frames, "T7 file decodes");

            t7[off] |= 0x01u; /* the lowest padding bit of slice 0, channel 0 */
            kacdec_init(&d);
            expect_rc(kacdec_open(&d, t7, l7), KAC_OK, "T7 file with padding opens");
            expect_rc(kacdec_read(&d, out, frames), KAC_E_DATA, "non-zero padding is rejected");
            free(t7);
        }
    }

    rc = kacdec_open(&d, base, len);
    expect_rc(rc, KAC_OK, "base file still opens");
    rc = kacdec_seek(&d, frames);
    expect_rc(rc, KAC_E_RANGE, "seek to total");
    kacdec_init(&d);
    kacdec_open(&d, base, len);
    rc = kacdec_read(&d, out, frames);
    expect_rc(rc, (int)frames, "read whole stream");
    rc = kacdec_read(&d, out, 1);
    expect_rc(rc, 0, "read at the end returns 0");
    kacdec_set_loop(&d, 1);
    rc = kacdec_read(&d, out, 1);
    expect_rc(rc, 1, "loop read wraps at the end");
    kacdec_init(&d);
    kacdec_open(&d, base, len);
    rc = kacdec_read(&d, out, frames + 1); /* a fixed block that overruns the end */
    expect_rc(rc, (int)frames, "an overrunning read is clamped to the stream");
    rc = kacdec_read(&d, out, frames + 1);
    expect_rc(rc, 0, "the next read reports the end of stream");

    { /* corrupt offset table */
        uint8_t *m   = (uint8_t *)malloc(len);
        size_t   tab = KAC_HDR_SIZE + kac_snapset_bytes(ch) + data_bytes;
        memcpy(m, base, len);
        m[tab] = (uint8_t)(m[tab] + 8u);
        rc     = kacdec_open(&d, m, len);
        expect_rc(rc, KAC_OK, "corrupt offset table opens");
        if (rc == KAC_OK)
            expect_rc(kacdec_seek(&d, 0), KAC_E_INDEX, "corrupt offset table seek");
        free(m);
    }

    { /* files without index or loop */
        enc_opts o2;
        uint8_t *img;
        size_t   l2 = 0;

        enc_opts_default(&o2);
        o2.tier = 2;
        img     = enc_image(pcm, frames, ch, 44100, &o2, &l2, &g);
        kacdec_init(&d);
        expect_rc(kacdec_open(&d, img, l2), KAC_OK, "plain file opens");
        kacdec_set_loop(&d, 1);
        expect_rc(kacdec_read(&d, out, 1), KAC_E_NOLOOP, "loop read without LOOP flag");
        expect_rc(kacdec_seek(&d, 10), KAC_E_INDEX, "seek without SEEK flag");
        free(img);

        o2.loop_start = 10;
        o2.loop_end   = 100;
        img           = enc_image(pcm, frames, ch, 44100, &o2, &l2, &g);
        kacdec_init(&d);
        expect_rc(kacdec_open(&d, img, l2), KAC_OK, "loop without index opens");
        expect_rc(kacdec_seek(&d, 10), KAC_E_INDEX, "seek without index");
        free(img);
    }

    { /* Stripped layout: slices with no tier byte. The block walk refuses it
       * because one byte per block cannot land on the closed-form byte count.
       * A legal first byte isolates that failure from the tier range check. */
        enc_opts lr;
        uint8_t *full;
        size_t   flen = 0;

        enc_opts_default(&lr);
        lr.tier    = 3;
        lr.ms_mode = KAC_MS_LR; /* no block declares the coded form: the data bytes
                                 * are then readable as plain slices */
        full = enc_image(pcm, frames, ch, 44100, &lr, &flen, &g);
        expect_rc(full != NULL, 1, "left/right file for the stripped fixture");
        if (full) {
            uint32_t total = get32(full + 12);
            uint32_t db    = get32(full + 24);
            uint32_t cov = 0, tb = 0, ob = 0;
            uint8_t *plain = (uint8_t *)malloc(flen + 1u);
            size_t   plen  = 0;

            expect_rc(plain != NULL, 1, "stripped fixture buffer");
            if (plain) {
                memcpy(plain, full, KAC_HDR_SIZE);
                while (cov < total) {
                    uint32_t blk = total - cov;
                    unsigned nn;
                    uint32_t bytes;
                    if (blk > kac_block_for_rate(44100))
                        blk = kac_block_for_rate(44100);
                    nn    = kac_tiers[(full[KAC_HDR_SIZE + tb] & KAC_TIER_MASK) - 1u].n;
                    bytes = ((blk + nn - 1u) / nn) * KAC_SLICE_SIZE * ch;
                    memcpy(plain + KAC_HDR_SIZE + ob, full + KAC_HDR_SIZE + tb + 1u, bytes);
                    tb += 1u + bytes;
                    ob += bytes;
                    cov += blk;
                }
                expect_rc((tb == db) ? 1 : 0, 1, "the fixture's own walk closes");
                put32(plain + 24, ob); /* the closed form: no tier bytes to count */
                plain[KAC_HDR_SIZE] = (uint8_t)lr.tier;
                plen                = KAC_HDR_SIZE + ob;

                kacdec_init(&d);
                expect_rc(kacdec_open(&d, plain, plen), KAC_E_DATA,
                          "a data area with no tier bytes is refused by the block walk");
                free(plain);
            }
            free(full);
        }
    }

    kacdec_init(&d);
    expect_rc(kacdec_open(&d, base, 0), KAC_E_SIZE, "zero length");
    expect_rc(kacdec_open(&d, NULL, len), KAC_E_ARG, "NULL buffer");
    expect_rc(kacdec_open(NULL, base, len), KAC_E_ARG, "NULL handle");

    run_wav_cases();

    free(base);
    free(out);
    free(pcm);
    printf("malformed cases %d\n", kac_tu_cases);
    return kac_tu_report("test_bad", "cases");
}
