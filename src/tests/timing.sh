#!/bin/bash
# timing.sh -- encode time per tier.
#
#   bash tests/timing.sh        full length (20 s tracks)
#   bash tests/timing.sh 10     first 10 s only: the number to compare with the
#                               10 s budget
#
# These tracks are the measurement basis of the timing figures and are not
# part of the delivered tree: point KAC_MATERIAL at the directory holding them.
# Missing material is an error, never a silent skip.
# KAC_TRACKS names the stems to measure (default: beatit20 croatian20).
# KAC_TRACKS=all measures every .wav and .mp3 in KAC_MATERIAL; an .mp3 is
# decoded to a temporary WAV with ffmpeg. Temporary files land in $TMPDIR/tmp.
cd "$(dirname "$0")/.." || exit 1
if [ -z "${KAC_MATERIAL:-}" ]; then
    echo "timing.sh: set KAC_MATERIAL to the directory holding the tracks" >&2
    exit 1
fi
W="$KAC_MATERIAL"
if [ ! -d "$W" ]; then
    echo "timing.sh: KAC_MATERIAL is not a directory: $W" >&2
    exit 1
fi
SECS="$1"

TMP="${TMPDIR:-/tmp}"
WORK=$(mktemp -d "$TMP/kac-timing.XXXXXX") || exit 1
cleanup() { if [ -n "$WORK" ]; then rm -rf "$WORK"; fi; }
trap cleanup EXIT
KAC_OUT="$WORK/timing.kac"

PATHS=()
LABELS=()
if [ "${KAC_TRACKS:-}" = "all" ]; then
    W=$(cd "$W" && pwd) || exit 1
    for f in "$W"/*.wav "$W"/*.mp3; do
        [ -f "$f" ] || continue
        case "$f" in
        *.mp3)
            if ! command -v ffmpeg >/dev/null 2>&1; then
                echo "timing.sh: ffmpeg is needed to decode $f" >&2
                exit 1
            fi
            label=$(basename "$f" .mp3)
            ffmpeg -v error -y -i "$f" -map_metadata -1 -acodec pcm_s16le "$WORK/$label.wav" || {
                echo "timing.sh: cannot decode $f" >&2
                exit 1
            }
            PATHS+=("$WORK/$label.wav")
            LABELS+=("$label")
            ;;
        *.wav)
            PATHS+=("$f")
            LABELS+=("$(basename "$f" .wav)")
            ;;
        esac
    done
    if [ "${#PATHS[@]}" -eq 0 ]; then
        echo "timing.sh: no .wav or .mp3 material in $W" >&2
        exit 1
    fi
else
    TRACKS="${KAC_TRACKS:-beatit20 croatian20}"
    missing=""
    for f in $TRACKS; do
        [ -f "$W/$f.wav" ] || missing="$missing $f.wav"
    done
    if [ -n "$missing" ]; then
        echo "timing.sh: missing material in $W:$missing" >&2
        echo "           set KAC_MATERIAL to the directory holding them" >&2
        exit 1
    fi
    for f in $TRACKS; do
        PATHS+=("$W/$f.wav")
        LABELS+=("$f")
    done
fi

if [ -n "$SECS" ]; then
    LIMIT="--limit $((44100 * SECS))"
    echo "== first $SECS s (--limit $((44100 * SECS)) samples per channel) =="
else
    LIMIT=""
    if [ "${KAC_TRACKS:-}" = "all" ]; then
        echo "== full length =="
    else
        echo "== full length (beatit20/croatian20 = 20 s) =="
    fi
fi
for i in "${!PATHS[@]}"; do
  f=${LABELS[$i]}
  src=${PATHS[$i]}
  echo "-- $f"
  for t in 2 3 4 5 6; do
    start=$(date +%s.%N)
    ./build/kac -S --tier "$t" $LIMIT "$src" "$KAC_OUT"
    end=$(date +%s.%N)
    printf "  T%s  %s s\n" "$t" "$(echo "$end $start" | awk '{printf "%.3f", $1 - $2}')"
  done
done
