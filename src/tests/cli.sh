#!/bin/bash
# cli.sh -- command line smoke tests: options, config line, header fields and
# help/README. Prints nothing on success.
set -u
BIN=${BIN:-build/kac}
TMP=$(mktemp -d) || exit 1
trap 'rm -rf "$TMP"' EXIT
WAV=$TMP/in.wav
FAILS=0

fail() {
    echo "FAIL: $*" >&2
    FAILS=$((FAILS + 1))
}

# A deterministic 0.2 s, 16-bit stereo WAV and its mono twin, so the script
# carries its material.
python3 - "$WAV" "$TMP/mono.wav" "$TMP/r2k.wav" <<'PY' || { echo "FAIL: could not write the test WAV" >&2; exit 1; }
import math
import struct
import sys
import wave
n = 8820
frames = bytearray()
for i in range(n):
    a = int(12000 * math.sin(2 * math.pi * 440 * i / 44100))
    b = int(9000 * math.sin(2 * math.pi * 660 * i / 44100))
    frames += struct.pack('<hh', a, b)
w = wave.open(sys.argv[1], 'wb')
w.setnchannels(2)
w.setsampwidth(2)
w.setframerate(44100)
w.writeframes(bytes(frames))
w.close()
mono = bytearray()
for i in range(n):
    v = int(12000 * math.sin(2 * math.pi * 440 * i / 44100))
    mono += struct.pack('<h', v)
w = wave.open(sys.argv[2], 'wb')
w.setnchannels(1)
w.setsampwidth(2)
w.setframerate(44100)
w.writeframes(bytes(mono))
w.close()
low = bytearray()
for i in range(1000):
    v = int(10000 * math.sin(2 * math.pi * 200 * i / 2000))
    low += struct.pack('<hh', v, v)
w = wave.open(sys.argv[3], 'wb')
w.setnchannels(2)
w.setsampwidth(2)
w.setframerate(2000)
w.writeframes(bytes(low))
w.close()
PY

# Config line of one run: the "Encoding as ..." line the encoder writes to stderr.
config_line() {
    "$BIN" "$@" "$WAV" "$TMP/o.kac" 2>&1 >/dev/null | grep -m1 '^Encoding as'
}

expect_config() {
    want=$1
    shift
    got=$(config_line "$@")
    case "$want" in
    !*)
        case "$got" in
        *"${want#!}"*) fail "config line must not contain '${want#!}': expected no match, actual '$got'" ;;
        esac
        ;;
    *)
        case "$got" in
        *"$want"*) ;;
        *) fail "config line: expected to contain '$want', actual '$got'" ;;
        esac
        ;;
    esac
}

# Section 1: what the config line says about the tier window.
expect_config '!tiers' -V 5
expect_config 'tiers T4..T7' -b 4.0 -V 5
expect_config 'tiers T1..T4' -B 4.3
expect_config 'tiers T1..T7' -b 1.0 -V 5
expect_config 'T2, 2.1333 bit/sample' -b 1.0
expect_config 'T4, 4.2667 bit/sample' -b 4.267 -B 6.4
expect_config '-B ignored: the tier is fixed' -b 4.267 -B 6.4
expect_config 'tiers T4..T4 (held: -B is under -b)' -V 5 -b 4.0 -B 4.1
expect_config '-q 3' -V 5
expect_config 'form measured' -V 5
expect_config 'left/right' -m s
expect_config 'mid/side' -m f
expect_config 'form as it arrives' -V 5 -q 9
expect_config '!left/right' --mono

# Header fields: Flags (byte 5), Channels (byte 6), Tier (byte 7).
header() {
    python3 - "$1" <<'PY'
import sys
b = open(sys.argv[1], 'rb').read(36)
print('%d %d %d %d' % (b[5], b[6], b[7], int.from_bytes(b[12:16], 'little')))
PY
}

encode() {
    "$BIN" -S "$@" "$WAV" "$TMP/h.kac" || fail "encode failed: $*"
}

encode -m f
read -r flags ch tier total <<<"$(header "$TMP/h.kac")"
if [ $((flags & 8)) -eq 0 ] || [ $((tier & 8)) -eq 0 ]; then
    fail "-m f: expected Flags.MS and the Tier form bit set, actual flags=$flags tier=$tier"
fi

encode -m s
read -r flags ch tier total <<<"$(header "$TMP/h.kac")"
if [ $((flags & 8)) -ne 0 ] || [ $((tier & 8)) -ne 0 ]; then
    fail "-m s: expected both form bits clear, actual flags=$flags tier=$tier"
fi

# Flags.MS means the file may carry mid/side somewhere; chunk 0 need not.
encode
read -r flags ch tier total <<<"$(header "$TMP/h.kac")"
if [ "$ch" -ne 2 ]; then
    fail "default: expected Channels 2, actual $ch"
fi
if [ $((flags & 8)) -eq 0 ]; then
    fail "default: expected Flags.MS for a measured stereo run, actual flags=$flags"
fi

encode --mono
read -r flags ch tier total <<<"$(header "$TMP/h.kac")"
if [ "$ch" -ne 1 ]; then
    fail "--mono: expected Channels 1, actual $ch"
fi

encode --tier 3
read -r flags ch tier total <<<"$(header "$TMP/h.kac")"
if [ $((tier & 7)) -ne 3 ]; then
    fail "--tier 3: expected the Tier field to name 3, actual $tier"
fi

# Section 3: option combinations that must be refused.
reject() {
    "$BIN" "$@" "$WAV" "$TMP/r.kac" >/dev/null 2>&1
    rc=$?
    if [ "$rc" -eq 0 ]; then
        fail "expected a non-zero exit, actual 0: kac $*"
    fi
}

reject --tier 3 -V 5
reject -V 5 --tier 3
reject --mono --decode
reject -V 12
reject --tier 1
reject --tier 7
reject --stride 5120
reject --stride 0
reject -B 0

# Section 4: encode then decode, and hold the sample count to the header.
frames_of() {
    python3 - "$1" <<'PY'
import sys
import wave
w = wave.open(sys.argv[1], 'rb')
print('%d %d' % (w.getnframes(), w.getnchannels()))
w.close()
PY
}

IFS=' ' read -r in_frames in_ch <<<"$(frames_of "$WAV")"

roundtrip() {
    "$BIN" -S "$@" "$WAV" "$TMP/rt.kac" || { fail "roundtrip encode failed: $*"; return; }
    "$BIN" -S --decode "$TMP/rt.kac" "$TMP/rt.wav" || { fail "roundtrip decode failed: $*"; return; }
    read -r flags ch tier total <<<"$(header "$TMP/rt.kac")"
    IFS=' ' read -r out_frames out_ch <<<"$(frames_of "$TMP/rt.wav")"
    if [ "$total" -ne "$in_frames" ]; then
        fail "roundtrip $*: TotalSamples $total, expected $in_frames"
    fi
    if [ "$out_frames" -ne "$in_frames" ]; then
        fail "roundtrip $*: decoded $out_frames samples, expected $in_frames"
    fi
    if [ "$out_ch" -ne "$ch" ]; then
        fail "roundtrip $*: decoded $out_ch channels, header says $ch"
    fi
}

roundtrip -V 5
roundtrip -b 4.0 -V 5
roundtrip --tier 3
roundtrip -m s
roundtrip --mono

# With only an input named, the output takes the input's name and the other
# extension.
cp "$WAV" "$TMP/der.wav"
"$BIN" -S "$TMP/der.wav" || fail "derived encode failed"
[ -f "$TMP/der.kac" ] || fail "derived encode did not write der.kac"
"$BIN" -S --decode "$TMP/der.kac" || fail "derived decode failed"
[ -f "$TMP/der.wav" ] || fail "derived decode did not write der.wav"

# The encoder is deterministic: the same valid command writes the same bytes.
"$BIN" -S -q 2 "$WAV" "$TMP/d1.kac" 2>/dev/null
"$BIN" -S -q 2 "$WAV" "$TMP/d2.kac" 2>/dev/null
cmp -s "$TMP/d1.kac" "$TMP/d2.kac" || fail "the same command wrote two different files"

# A short option takes its value attached or as the next word.
"$BIN" -S -q2 "$WAV" "$TMP/s1.kac"
"$BIN" -S -q 2 "$WAV" "$TMP/s2.kac"
cmp -s "$TMP/s1.kac" "$TMP/s2.kac" || fail "-q2 and -q 2 differ"
"$BIN" -S -V5 "$WAV" "$TMP/s1.kac"
"$BIN" -S -V 5 "$WAV" "$TMP/s2.kac"
cmp -s "$TMP/s1.kac" "$TMP/s2.kac" || fail "-V5 and -V 5 differ"
"$BIN" -S -b4.0 -V5 "$WAV" "$TMP/s1.kac"
"$BIN" -S -b 4.0 -V 5 "$WAV" "$TMP/s2.kac"
cmp -s "$TMP/s1.kac" "$TMP/s2.kac" || fail "-b4.0 -V5 and the spaced form differ"
"$BIN" -S -ms "$WAV" "$TMP/s1.kac"
"$BIN" -S -m s "$WAV" "$TMP/s2.kac"
cmp -s "$TMP/s1.kac" "$TMP/s2.kac" || fail "-ms and -m s differ"

# Section 5: invalid configurations exit 2 and start no encode.
refuse() {
    "$BIN" "$@" "$WAV" "$TMP/r.kac" >/dev/null 2>"$TMP/r.err"
    rc=$?
    if [ "$rc" -ne 2 ]; then
        fail "expected exit 2, actual $rc: kac $*"
    fi
    if grep -q "Encoding" "$TMP/r.err"; then
        fail "a refused run printed the encode banner: kac $*"
    fi
}

# Direction: every encoding option is refused with --decode, in either order.
refuse --decode -b 4
# The input is not overwritten by naming it as the output.
"$BIN" -S "$WAV" "$WAV" >/dev/null 2>"$TMP/e"
if [ $? -ne 2 ] || ! grep -q "same file" "$TMP/e"; then
    fail "input and output being the same file should be refused"
fi
# "-" is a conventional stdin/stdout spelling; this tool requires files.
"$BIN" -S - "$TMP/x.kac" >/dev/null 2>"$TMP/e"
if [ $? -ne 2 ] || ! grep -q "not supported" "$TMP/e"; then
    fail "stdin/stdout should be refused with a clear message"
fi
refuse --decode -B 5
refuse --decode -V 5
refuse -V 5 --decode
refuse --decode --preset low
refuse --decode --psnr 45
refuse --decode --abr 128
refuse --decode --abr-bps 3.0
refuse --decode --tier 3
refuse --decode -q 3
refuse --decode -f
refuse --decode -h
refuse --decode -m s
refuse --decode --stride 5760
refuse --decode --limit 100
refuse --decode --loop 10,20
refuse --loop-count 2

# The loop region: order, range, sign, wrap, and the encoded length.
refuse --loop 5,5
refuse --loop 6,3
refuse --loop -1,3
refuse --loop 0,4294967296
refuse --loop 3,
refuse --loop 100,999999

# A refusal names the option it refused, rather than only printing usage.
"$BIN" --bogus "$WAV" "$TMP/x.kac" >/dev/null 2>"$TMP/e"
if [ $? -ne 2 ] || ! grep -q "unknown option --bogus" "$TMP/e"; then
    fail "an unknown option should be named in the refusal"
fi
"$BIN" --lowdelay 8 "$WAV" "$TMP/x.kac" >/dev/null 2>"$TMP/e"
if [ $? -ne 2 ] || ! grep -q "tier from 1 to 7" "$TMP/e"; then
    fail "an out-of-range --lowdelay tier should be named in the refusal"
fi
"$BIN" --stride 5120 "$WAV" "$TMP/x.kac" >/dev/null 2>"$TMP/e"
if [ $? -ne 2 ] || ! grep -q "multiple of the .*block" "$TMP/e"; then
    fail "--stride should say what it requires"
fi

# Numbers: no trailing rubbish, no infinities or NaN, no sign, no wrap.
refuse --stride -1
refuse --limit -1
refuse --loop-count -1
refuse --limit 4294967296
refuse -b 50x
refuse -b inf
refuse -b nan
refuse -B 50x
refuse -B inf
refuse --psnr inf
refuse --psnr 50x

# Section 6: legal but surprising configurations warn and still run.
warned() {
    "$BIN" -S "$@" "$WAV" "$TMP/w.kac" >/dev/null 2>"$TMP/w.err"
    rc=$?
    if [ "$rc" -ne 0 ]; then
        fail "expected exit 0, actual $rc: kac $*"
    fi
    grep -q "warning:" "$TMP/w.err" || fail "expected a warning: kac $*"
}

warned -b 1.0
warned -b 8
warned -b 1.0 -V 5
warned -B 9 -V 5
warned -b 5 -B 4 -V 5
warned --tier 3 -B 5
warned -b 4 -B 5
warned --abr 50
warned --psnr 70
warned --psnr 20
warned -b 1e300
warned -B 1e300
refuse --psnr 1e300
refuse --psnr 86
warned --abr 4294967295
warned -q 3 -f
warned --preset low -V 5
warned -m s -a
warned --limit 0
warned --limit 9999999

# A mono input with -m f: the form has nothing to do.
"$BIN" -S -m f "$TMP/mono.wav" "$TMP/m.kac" >/dev/null 2>"$TMP/w.err"
if [ $? -ne 0 ] || ! grep -q "warning:" "$TMP/w.err"; then
    fail "mono input with -m f: expected exit 0 and a warning"
fi

# --loop-count 0 on a decode.
"$BIN" -S --loop 100,200 "$WAV" "$TMP/loop.kac" 2>/dev/null ||
    fail "could not build a loop region"
"$BIN" -S --decode --loop-count 0 "$TMP/loop.kac" "$TMP/loop.wav" >/dev/null 2>"$TMP/w.err"
if [ $? -ne 0 ] || ! grep -q "warning:" "$TMP/w.err"; then
    fail "--loop-count 0: expected exit 0 and a warning"
fi

# An ordinary run says nothing of the kind.
quiet() {
    "$BIN" -S "$@" "$WAV" "$TMP/q.kac" >/dev/null 2>"$TMP/q.err"
    if [ $? -ne 0 ] || grep -q "warning:" "$TMP/q.err"; then
        fail "expected a quiet valid run: kac $*"
    fi
}

quiet
quiet -V 5
quiet --tier 3
quiet -b 4 -V 5
quiet --abr 200
quiet --psnr 45
"$BIN" --psnr 45 "$WAV" "$TMP/ps.kac" >/dev/null 2>"$TMP/ps.err"
grep -q "^VBR --psnr 45.000 dB" "$TMP/ps.err" ||
    fail "the --psnr summary line should name --psnr and its dB target"
if grep -q "^VBR --abr" "$TMP/ps.err"; then
    fail "the --psnr summary line says --abr"
fi
quiet --limit 4000
quiet --loop 100,200
"$BIN" --quiet "$WAV" "$TMP/qq.kac" >/dev/null 2>"$TMP/qq.err" ||
    fail "--quiet should encode"
[ -s "$TMP/qq.err" ] && fail "--quiet should print nothing"

# Section 7: the low-delay stream.
"$BIN" --lowdelay "$WAV" "$TMP/ld.kac" >"$TMP/ld.out" 2>"$TMP/ld.err" ||
    fail "low-delay encode failed"
grep -q "T3, mid/side, chunk 220 samples" "$TMP/ld.err" ||
    fail "the config line should name T3, mid/side and the 220-sample chunk"
grep -q "chunk 220 samples, -q 7" "$TMP/ld.err" ||
    fail "the config line should name the low-delay quality level"
python3 - "$TMP/ld.kac" <<'PY' || fail "the output is not a stream"
import sys
b = open(sys.argv[1], 'rb').read(36)
assert b[:4] == b'KAC\0', 'magic'
assert int.from_bytes(b[12:16], 'little') == 0, 'TotalSamples'
assert int.from_bytes(b[24:28], 'little') == 0, 'DataBytes'
assert int.from_bytes(b[28:32], 'little') == 220, 'chunk samples in IndexStride'
assert int.from_bytes(b[32:36], 'little') == 0, 'IndexEntries'
PY
"$BIN" -S --decode "$TMP/ld.kac" "$TMP/ld.wav" ||
    fail "stream decode failed"
IFS=' ' read -r ld_frames _ <<<"$(frames_of "$TMP/ld.wav")"
if [ "$ld_frames" -ne "$in_frames" ]; then
    fail "stream decode returned $ld_frames frames, expected $in_frames"
fi
psnr=$(python3 - "$WAV" "$TMP/ld.wav" <<'PY'
import math
import struct
import sys
import wave

def read(path):
    w = wave.open(path, 'rb')
    n, ch = w.getnframes(), w.getnchannels()
    data = struct.unpack('<%dh' % (n * ch), w.readframes(n))
    w.close()
    return n, ch, data

n, ch, a = read(sys.argv[1])
m, ch2, b = read(sys.argv[2])
assert n == m and ch == ch2
sse = sum((x - y) * (x - y) for x, y in zip(a, b))
peak = max(abs(x) for x in a)
print('%.2f' % (10 * math.log10((peak * peak) / (sse / len(a)))))
PY
)
awk -v p="$psnr" 'BEGIN { exit !(p > 20) }' ||
    fail "low-delay roundtrip PSNR $psnr dB is below 20"

"$BIN" --lowdelay -m s "$WAV" "$TMP/ld_lr.kac" >/dev/null 2>"$TMP/ld.err" ||
    fail "low-delay -m s failed"
grep -q "left/right" "$TMP/ld.err" || fail "low-delay -m s should report left/right"

"$BIN" --lowdelay -m f "$TMP/mono.wav" "$TMP/ldmono.kac" >/dev/null 2>"$TMP/w.err"
if [ $? -ne 0 ] || ! grep -q "mono; -m f has no effect" "$TMP/w.err"; then
    fail "--lowdelay -m f on a mono input should warn"
fi

# A stream can carry every encoder setting the file form can, except a loop
# region and a seek index, which are file-only.
lowdelay_ok() {
    "$BIN" -S --lowdelay "$@" "$WAV" "$TMP/ldm.kac" ||
        { fail "--lowdelay $* should encode"; return; }
    "$BIN" -S --decode "$TMP/ldm.kac" "$TMP/ldm.wav" ||
        fail "--lowdelay $* should decode without a chunk option"
}
lowdelay_ok -V 5
"$BIN" --lowdelay -V 5 "$WAV" "$TMP/ldv.kac" >/dev/null 2>"$TMP/ldv.err" ||
    fail "--lowdelay -V 5 did not report its chunk"
grep -q "chunk 240 samples" "$TMP/ldv.err" ||
    fail "a per-block stream at 5 ms should use 240-sample chunks at 44.1 kHz"
lowdelay_ok --preset low
lowdelay_ok --psnr 45
lowdelay_ok --abr 128
lowdelay_ok --abr-bps 3
lowdelay_ok --tier 3
lowdelay_ok -b 4
lowdelay_ok -B 5
lowdelay_ok -m j
lowdelay_ok --brute 1
lowdelay_ok --brute 2
"$BIN" -S --lowdelay -q 0 "$WAV" "$TMP/ldq.kac" ||
    fail "--lowdelay -q 0 should encode"
refuse --lowdelay 3 -V 5
refuse --lowdelay 3 --tier 4
refuse --chunk-ms 5
refuse --lowdelay --loop 100,200
refuse --lowdelay --stride 5760

# A stream states its chunk count; a count that is not a whole number of the
# chunk's slices is an error.
python3 - "$TMP/ld.kac" "$TMP/bad.kac" <<'PY'
import sys
b = bytearray(open(sys.argv[1], 'rb').read())
b[28:32] = (210).to_bytes(4, 'little')
open(sys.argv[2], 'wb').write(b)
PY
"$BIN" -S --decode "$TMP/bad.kac" "$TMP/x.wav" >/dev/null 2>"$TMP/e"
if [ $? -ne 2 ] || ! grep -q "slices" "$TMP/e"; then
    fail "a chunk count that is not whole slices should exit 2"
fi

# --chunk-ms changes the chunk length the stream states.
"$BIN" --lowdelay --chunk-ms 10 "$WAV" "$TMP/ld10.kac" >/dev/null 2>"$TMP/ld.err" ||
    fail "--lowdelay --chunk-ms 10 failed"
grep -q "chunk 440 samples" "$TMP/ld.err" ||
    fail "--chunk-ms 10 should give a 440-sample chunk at 44.1 kHz"
"$BIN" -S --decode "$TMP/ld10.kac" "$TMP/ld10.wav" || fail "10 ms stream decode failed"

# Chunks longer than the file block B(rate) decode whole: 960 > 840 at 44.1 kHz
# and 960 > 120 at 8 kHz.
"$BIN" -S --lowdelay --chunk-ms 1000 "$WAV" "$TMP/ld960.kac" ||
    fail "--lowdelay --chunk-ms 1000 encode failed"
"$BIN" -S --decode "$TMP/ld960.kac" "$TMP/ld960.wav" || fail "960-sample chunk decode failed"
IFS=' ' read -r ld960_frames _ <<<"$(frames_of "$TMP/ld960.wav")"
[ "$ld960_frames" -eq "$in_frames" ] ||
    fail "960-sample chunk decoded $ld960_frames frames, expected $in_frames"
python3 - "$TMP/w8k.wav" <<'PY' || fail "could not write 8 kHz WAV"
import math, struct, sys, wave
n = 1600
frames = bytearray()
for i in range(n):
    v = int(12000 * math.sin(2 * math.pi * 440 * i / 8000))
    frames += struct.pack('<hh', v, -(v // 2))
w = wave.open(sys.argv[1], 'wb')
w.setnchannels(2)
w.setsampwidth(2)
w.setframerate(8000)
w.writeframes(bytes(frames))
w.close()
PY
"$BIN" -S --lowdelay 3 --chunk-ms 1000 "$TMP/w8k.wav" "$TMP/w8k.kac" ||
    fail "8 kHz 960-sample chunk encode failed"
"$BIN" -S --decode "$TMP/w8k.kac" "$TMP/w8k.wav" || fail "8 kHz 960-sample chunk decode failed"
IFS=' ' read -r w8k_frames _ <<<"$(frames_of "$TMP/w8k.wav")"
[ "$w8k_frames" -eq 1600 ] || fail "8 kHz stream decoded $w8k_frames frames, expected 1600"

# T7 streams leave four padding bits per slice; a set bit is a decode error.
"$BIN" -S --lowdelay 7 --chunk-ms 10 "$WAV" "$TMP/ld7.kac" || fail "T7 stream encode failed"
"$BIN" -S --decode "$TMP/ld7.kac" "$TMP/ld7.wav" || fail "T7 stream decode failed"

# Stream pre-scan and dry-run validation: bad tier bytes and T7 padding must be
# reported with the decoder's own code and leave no output WAV behind.
python3 - "$TMP/ld_lr.kac" "$TMP/ld7.kac" "$TMP/bad_spare.kac" "$TMP/bad_ms.kac" \
    "$TMP/bad_chunk0.kac" "$TMP/bad_pad.kac" <<'PY' || fail "could not build malformed streams"
import sys
NS = [60, 30, 20, 15, 12, 10, 8]
def chunks(b):
    flags = b[5]
    ch = b[6]
    stride = int.from_bytes(b[28:32], 'little')
    hlen = 36 + (ch * 33 + (16 if ch == 2 else 0) if flags & 2 else 0)
    out = []
    pos = hlen
    sl = ch * 8
    while pos < len(b):
        t = b[pos] & 7
        n = NS[t - 1]
        full = stride // n
        avail = len(b) - pos
        if avail >= 1 + full * sl:
            out.append((pos, 1 + full * sl))
            pos += 1 + full * sl
        else:
            out.append((pos, avail))
            break
    return out
def save(src, dst, fn):
    b = bytearray(open(src, 'rb').read())
    fn(b, chunks(b))
    open(dst, 'wb').write(b)
lr, seven, spare, ms, chunk0, pad = sys.argv[1:]
save(lr, spare, lambda b, c: b.__setitem__(c[1][0], b[c[1][0]] | 0x40))
save(lr, ms, lambda b, c: b.__setitem__(c[1][0], b[c[1][0]] | 0x08))
save(lr, chunk0, lambda b, c: b.__setitem__(c[0][0], (b[c[0][0]] & ~7) | 6))
save(seven, pad, lambda b, c: b.__setitem__(c[1][0] + 1, b[c[1][0] + 1] | 0x01))
PY
for spec in 'bad_spare|error -6' 'bad_ms|error -6' 'bad_chunk0|error -6' 'bad_pad|decode failed (-9)'; do
    name=${spec%%|*}
    want=${spec#*|}
    rm -f "$TMP/bad_out.wav"
    "$BIN" -S --decode "$TMP/$name.kac" "$TMP/bad_out.wav" >/dev/null 2>"$TMP/bad.err"
    st=$?
    if [ "$st" -eq 0 ]; then
        fail "$name should be rejected"
    fi
    if [ -e "$TMP/bad_out.wav" ]; then
        fail "$name left an output WAV behind"
    fi
    grep -Fq -- "$want" "$TMP/bad.err" ||
        fail "$name did not report '$want': $(cat "$TMP/bad.err")"
done

# A malformed zero-sample file has no stream shape and must be rejected as a
# file (TotalSamples zero), not routed through the stream decoder.
"$BIN" -S "$WAV" "$TMP/zero.kac" || fail "zero-sample fixture encode failed"
python3 - "$TMP/zero.kac" <<'PY' || fail "could not build zero-sample file"
import sys
b = bytearray(open(sys.argv[1], 'rb').read())
b[12:16] = (0).to_bytes(4, 'little')
b[24:28] = (0).to_bytes(4, 'little')
b[28:32] = (0).to_bytes(4, 'little')
b[32:36] = (0).to_bytes(4, 'little')
b[5] &= 0xF2
open(sys.argv[1], 'wb').write(b)
PY
rm -f "$TMP/zero.wav"
"$BIN" -S --decode "$TMP/zero.kac" "$TMP/zero.wav" >/dev/null 2>"$TMP/zero.err"
st=$?
if [ "$st" -eq 0 ] || [ -e "$TMP/zero.wav" ] || ! grep -Fq "rejected (error -7)" "$TMP/zero.err"; then
    fail "a malformed zero-sample file should be rejected as a file with KAC_E_TOTAL (exit $st)"
fi

# WAV sample rate above INT_MAX must be refused, not silently encoded at 44100.
python3 - "$WAV" "$TMP/rate.wav" <<'PY' || fail "could not build oversized-rate WAV"
import sys
b = bytearray(open(sys.argv[1], 'rb').read())
b[24:28] = (0x80000000).to_bytes(4, 'little')
open(sys.argv[2], 'wb').write(b)
PY
rm -f "$TMP/rate.kac" "$TMP/rate_ld.kac"
"$BIN" -S "$TMP/rate.wav" "$TMP/rate.kac" >/dev/null 2>"$TMP/rate.err"
st=$?
if [ "$st" -ne 2 ] || [ -e "$TMP/rate.kac" ] || ! grep -q "too large" "$TMP/rate.err"; then
    fail "oversized WAV sample rate should exit 2 and write nothing (exit $st)"
fi
"$BIN" -S --lowdelay "$TMP/rate.wav" "$TMP/rate_ld.kac" >/dev/null 2>"$TMP/rate.err"
st=$?
if [ "$st" -ne 2 ] || [ -e "$TMP/rate_ld.kac" ]; then
    fail "oversized WAV sample rate with --lowdelay should exit 2 and write nothing (exit $st)"
fi

# A WAV with SampleRate 0 or a data chunk that is not a whole number of
# 16-bit frames is not a readable WAV: the encoder must refuse it and write
# nothing, not truncate an odd tail to its whole-frame prefix.
python3 - "$WAV" "$TMP/mono.wav" "$TMP/rate0.wav" "$TMP/odd_mono.wav" "$TMP/odd_stereo.wav" <<'PY' || fail "could not build WAV edge fixtures"
import struct, sys
src, mono, rate0, odd_mono, odd_stereo = sys.argv[1:]
def odd_tail(src_path, dst_path, extra):
    b = bytearray(open(src_path, 'rb').read())
    assert b[12:16] == b'fmt ' and b[36:40] == b'data', src_path
    b += bytes([0x5a]) * extra
    b[4:8] = struct.pack('<I', len(b) - 8)
    b[40:44] = struct.pack('<I', len(b) - 44)
    open(dst_path, 'wb').write(bytes(b))
b = bytearray(open(src, 'rb').read())
b[24:28] = struct.pack('<I', 0)
open(rate0, 'wb').write(bytes(b))
odd_tail(mono, odd_mono, 1)
odd_tail(src, odd_stereo, 2)
PY
for spec in rate0 odd_mono odd_stereo; do
    rm -f "$TMP/$spec.kac"
    "$BIN" -S "$TMP/$spec.wav" "$TMP/$spec.kac" >/dev/null 2>"$TMP/$spec.err"
    st=$?
    if [ "$st" -eq 0 ] || [ -e "$TMP/$spec.kac" ] || ! grep -q "cannot read" "$TMP/$spec.err"; then
        fail "$spec should be refused as unreadable WAV (exit $st)"
    fi
done

# A data chunk above 2 GiB must parse with a 64-bit offset. The file is
# sparse: only its headers and eight PCM bytes exist on disk. Encode it and
# the same two stereo frames in a 44-byte WAV; the KAC bytes must be identical.
python3 - "$TMP/bigoff.wav" "$TMP/small4.wav" <<'PY' || fail "could not build >2GB data-offset WAV"
import struct, sys
big, small = sys.argv[1:]
junk = 0x90000000
pcm = struct.pack('<hhhh', 1, -2, 3, -4)
def riff(chunks):
    body = b'WAVE' + chunks
    return b'RIFF' + struct.pack('<I', len(body)) + body
fmt = b'fmt ' + struct.pack('<IHHIIHH', 16, 1, 2, 44100, 176400, 4, 16)
with open(small, 'wb') as f:
    f.write(riff(fmt + b'data' + struct.pack('<I', len(pcm)) + pcm))
with open(big, 'wb') as f:
    f.write(b'RIFF' + struct.pack('<I', 36 + junk + 8 + 8) + b'WAVE' + fmt + b'JUNK' +
            struct.pack('<I', junk))
    f.seek(36 + 8 + junk)
    f.write(b'data' + struct.pack('<I', len(pcm)) + pcm)
PY
rm -f "$TMP/bigoff.kac" "$TMP/small4.kac"
"$BIN" -S "$TMP/bigoff.wav" "$TMP/bigoff.kac" || fail ">2GB data-offset WAV should encode"
"$BIN" -S "$TMP/small4.wav" "$TMP/small4.kac" || fail "small 44-byte WAV should encode"
cmp -s "$TMP/bigoff.kac" "$TMP/small4.kac" ||
    fail "a >2GB data offset changed the encoded bytes"
rm -f "$TMP/bigoff.wav" "$TMP/small4.wav"

# A WAV declaring more than KAC_MAX_TOTAL frames is refused before a PCM
# buffer is allocated. The file is sparse: only its headers are read.
python3 - "$TMP/huge.wav" <<'PY' || fail "could not build oversized-frame WAV"
import struct, sys
frames = (1 << 28) + 1
dlen = frames * 2
with open(sys.argv[1], 'wb') as f:
    f.write(b'RIFF' + struct.pack('<I', 36 + dlen) + b'WAVEfmt ' +
            struct.pack('<IHHIIHH', 16, 1, 1, 44100, 88200, 2, 16) +
            b'data' + struct.pack('<I', dlen))
    f.truncate(44 + dlen)
PY
rm -f "$TMP/huge.kac"
"$BIN" -S "$TMP/huge.wav" "$TMP/huge.kac" >/dev/null 2>"$TMP/huge.err"
st=$?
if [ "$st" -eq 0 ] || [ -e "$TMP/huge.kac" ] || ! grep -q "cannot read" "$TMP/huge.err"; then
    fail "WAV above KAC_MAX_TOTAL frames should be refused (exit $st)"
fi
rm -f "$TMP/huge.wav"

# A tier whose slice does not fit 5 ms at the input's rate.
"$BIN" --lowdelay 1 "$TMP/r2k.wav" "$TMP/x.kac" >/dev/null 2>"$TMP/e"
if [ $? -ne 2 ] || ! grep -q "5 ms chunk" "$TMP/e"; then
    fail "T1 at 2 kHz should exit 2"
fi

# Section 8: the brute search levels.
"$BIN" --tier 4 "$WAV" "$TMP/b0.kac" >/dev/null 2>"$TMP/b.err" || fail "brute: base encode failed"
"$BIN" --tier 4 --brute 1 "$WAV" "$TMP/b1.kac" >/dev/null 2>"$TMP/b.err" ||
    fail "brute 1: encode failed"
"$BIN" --tier 4 --brute 2 "$WAV" "$TMP/b2.kac" >/dev/null 2>"$TMP/b.err" ||
    fail "brute 2: encode failed"
grep -q "brute 2" "$TMP/b.err" || fail "the config line should name brute 2"
cmp -s "$TMP/b0.kac" "$TMP/b1.kac" && fail "brute 1 codes what the default does"
cmp -s "$TMP/b1.kac" "$TMP/b2.kac" && fail "brute 2 codes what brute 1 does"
# A brute setting is a level of its own: -q must not change any part of it.
"$BIN" -S -q 0 --brute 1 "$WAV" "$TMP/bq0.kac" || fail "brute 1 -q 0: encode failed"
"$BIN" -S -q 9 --brute 1 "$WAV" "$TMP/bq9.kac" || fail "brute 1 -q 9: encode failed"
cmp -s "$TMP/bq0.kac" "$TMP/bq9.kac" || fail "--brute 1 still changes with -q"
"$BIN" -S -q 0 --brute 2 "$WAV" "$TMP/bq0.kac" || fail "brute 2 -q 0: encode failed"
"$BIN" -S -q 9 --brute 2 "$WAV" "$TMP/bq9.kac" || fail "brute 2 -q 9: encode failed"
cmp -s "$TMP/bq0.kac" "$TMP/bq9.kac" || fail "--brute 2 still changes with -q"
"$BIN" -S --decode "$TMP/b2.kac" "$TMP/b2.wav" || fail "brute 2: decode failed"
IFS=' ' read -r b2_frames b2_ch <<<"$(frames_of "$TMP/b2.wav")"
if [ "$b2_frames" -ne "$in_frames" ]; then
    fail "brute 2: decoded $b2_frames frames, expected $in_frames"
fi
refuse --brute 0
refuse --brute 3
refuse --brute 99999999999
refuse --decode --brute 1

# Section 9: help exits cleanly, and --longhelp is the README block verbatim.
for opt in --help --usage --longhelp -? --version; do
    "$BIN" "$opt" >/dev/null 2>&1 || fail "$opt: expected exit 0"
done

README=README.md
[ -f "$README" ] || README=../README.md
awk '{ sub(/\r$/, "") }
     /prints the following/ { wait = 1; next }
     wait && /^```$/     { inside = 1; wait = 0; next }
     inside && /^```$/   { exit }
     inside              { print }' "$README" > "$TMP/readme_help"
"$BIN" --longhelp 2> "$TMP/kac_help" >/dev/null
if ! cmp -s "$TMP/readme_help" "$TMP/kac_help"; then
    fail "--longhelp differs from the README block:"
    diff -u "$TMP/readme_help" "$TMP/kac_help" >&2
fi

[ "$FAILS" -eq 0 ] || exit 1
exit 0
