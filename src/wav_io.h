/* wav_io.h -- minimal WAV reader and writer (16 bit PCM, mono or stereo). */
#ifndef KAC_WAV_IO_H
#define KAC_WAV_IO_H

#if defined(_WIN32) && !defined(__CYGWIN__)
/* The Windows CRT exposes 64-bit file positions through <stdio.h>. */
#else
#if !defined(_POSIX_C_SOURCE) || (_POSIX_C_SOURCE < 200112L)
#undef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif
#ifndef _FILE_OFFSET_BITS
#define _FILE_OFFSET_BITS 64
#endif
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#if !defined(_WIN32) || defined(__CYGWIN__)
#include <sys/types.h>
#endif

#if defined(__GNUC__)
#define KAC_WAV_UNUSED __attribute__((unused))
#else
#define KAC_WAV_UNUSED
#endif

typedef struct {
    int16_t *pcm; /* interleaved */
    uint32_t frames;
    unsigned channels;
    uint32_t rate;
} kac_wav;

static KAC_WAV_UNUSED uint16_t wav_g16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8));
}

static KAC_WAV_UNUSED uint32_t wav_g32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static KAC_WAV_UNUSED void wav_p16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static KAC_WAV_UNUSED void wav_p32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static KAC_WAV_UNUSED void wav_free(kac_wav *w)
{
    if (w) {
        free(w->pcm);
        w->pcm = NULL;
    }
}

/* 64-bit stdio positions: _fseeki64/_ftelli64 on Windows, fseeko/ftello elsewhere. */
static KAC_WAV_UNUSED int wav_seek(FILE *f, uint64_t off, int whence)
{
    if (off > (uint64_t)INT64_MAX)
        return -1;
#if defined(_WIN32) && !defined(__CYGWIN__)
    return _fseeki64(f, (int64_t)off, whence) == 0 ? 0 : -1;
#else
    return fseeko(f, (off_t)off, whence) == 0 ? 0 : -1;
#endif
}

static KAC_WAV_UNUSED int64_t wav_tell(FILE *f)
{
#if defined(_WIN32) && !defined(__CYGWIN__)
    return (int64_t)_ftelli64(f);
#else
    return (int64_t)ftello(f);
#endif
}

/* Parse a RIFF/WAVE stream positioned at its start without closing f. Returns
 * 0, or -1 for anything that is not 16 bit PCM in a RIFF/WAVE file, when the
 * data chunk is not a whole number of 16-bit frames, or when it holds more
 * than max_frames frames. */
static KAC_WAV_UNUSED int wav_read_file(FILE *f, kac_wav *w, uint32_t max_frames)
{
    int64_t  end;
    uint64_t sz, data_off = 0, q;
    uint32_t dlen = 0, rate = 0, frames;
    unsigned ch   = 0;
    int      bits = 0, tag = 0, have_data = 0;
    uint8_t  hdr[12], ck[8], fmt[16];

    if (!f || !w)
        return -1;
    memset(w, 0, sizeof *w);
    if (wav_seek(f, 0u, SEEK_END) != 0)
        return -1;
    end = wav_tell(f);
    if (end < 44)
        return -1;
    sz = (uint64_t)end;
    if (wav_seek(f, 0u, SEEK_SET) != 0 || fread(hdr, 1, 12, f) != 12 || memcmp(hdr, "RIFF", 4) ||
        memcmp(hdr + 8, "WAVE", 4))
        return -1;
    for (q = 12; q + 8u <= sz;) {
        uint32_t csz;
        if (wav_seek(f, q, SEEK_SET) != 0 || fread(ck, 1, 8, f) != 8)
            break;
        csz = wav_g32(ck + 4);
        if (q + 8u + (uint64_t)csz > sz)
            break;
        if (!memcmp(ck, "fmt ", 4) && csz >= 16) {
            if (fread(fmt, 1, 16, f) != 16)
                break;
            tag  = wav_g16(fmt);
            ch   = wav_g16(fmt + 2);
            rate = wav_g32(fmt + 4);
            bits = wav_g16(fmt + 14);
        } else if (!memcmp(ck, "data", 4)) {
            data_off  = q + 8u;
            dlen      = csz;
            have_data = 1;
        }
        q += 8u + (uint64_t)csz + (uint64_t)(csz & 1u);
    }
    if (!have_data || tag != 1 || bits != 16 || ch < 1 || ch > 2 || rate == 0u ||
        dlen % (2u * ch) != 0u)
        return -1;
    frames = dlen / (2u * ch);
    if (frames > max_frames)
        return -1;
    w->frames   = frames;
    w->channels = ch;
    w->rate     = rate;
    w->pcm      = (int16_t *)malloc((size_t)w->frames * ch * sizeof(int16_t));
    if (!w->pcm)
        goto fail;
    if (wav_seek(f, data_off, SEEK_SET) != 0)
        goto fail;
    {
        size_t  i, n = (size_t)w->frames * ch, k;
        uint8_t buf[512];

        for (i = 0; i < n;) {
            size_t take = n - i;

            if (take > 256u)
                take = 256u;
            if (fread(buf, 2, take, f) != take)
                goto fail;
            for (k = 0; k < take; k++)
                w->pcm[i + k] = (int16_t)wav_g16(buf + 2u * k);
            i += take;
        }
    }
    return 0;
fail:
    wav_free(w);
    memset(w, 0, sizeof *w);
    return -1;
}

/* Returns 0, or -1 for anything that is not 16 bit PCM in a RIFF/WAVE file,
 * when the data chunk is not a whole number of frames, when the sample rate is
 * zero, or when it holds more than max_frames frames. */
static KAC_WAV_UNUSED int wav_read(const char *path, kac_wav *w, uint32_t max_frames)
{
    FILE *f;
    int   rc;

    if (!w)
        return -1;
    memset(w, 0, sizeof *w);
    if (!path)
        return -1;
    f = fopen(path, "rb");
    if (!f)
        return -1;
    rc = wav_read_file(f, w, max_frames);
    fclose(f);
    return rc;
}

static KAC_WAV_UNUSED int wav_write_header(FILE *f, uint32_t frames, unsigned ch, uint32_t rate)
{
    uint8_t  h[44];
    uint64_t dbytes, byterate;

    if (ch < 1u || ch > 2u)
        return -1;
    dbytes   = (uint64_t)frames * ch * 2u;
    byterate = (uint64_t)rate * ch * 2u;
    if (dbytes + 36u > 0xffffffffu || byterate > 0xffffffffu)
        return -1;
    memcpy(h, "RIFF", 4);
    wav_p32(h + 4, (uint32_t)(36u + dbytes));
    memcpy(h + 8, "WAVE", 4);
    memcpy(h + 12, "fmt ", 4);
    wav_p32(h + 16, 16);
    wav_p16(h + 20, 1);
    wav_p16(h + 22, (uint16_t)ch);
    wav_p32(h + 24, rate);
    wav_p32(h + 28, (uint32_t)byterate);
    wav_p16(h + 32, (uint16_t)(ch * 2));
    wav_p16(h + 34, 16);
    memcpy(h + 36, "data", 4);
    wav_p32(h + 40, (uint32_t)dbytes);
    return (fwrite(h, 1, 44, f) == 44) ? 0 : -1;
}

static KAC_WAV_UNUSED int wav_write_frames(FILE *f, const int16_t *pcm, uint32_t frames,
                                           unsigned ch)
{
    size_t  i, n = (size_t)frames * ch, k = 0;
    uint8_t buf[512];

    for (i = 0; i < n; i++) {
        wav_p16(buf + 2 * k, (uint16_t)pcm[i]);
        k++;
        if (k == 256u || i + 1u == n) {
            if (fwrite(buf, 2, k, f) != k)
                return -1;
            k = 0;
        }
    }
    return 0;
}

#endif /* KAC_WAV_IO_H */
