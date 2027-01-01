#!/bin/bash
# bench.sh -- CBR table for the README: PSNR, sentinels, encode time, size.
# Optional argument truncates each track to that many seconds. Material is
# supplied through KAC_MATERIAL; missing material is an error.
# KAC_TRACKS names the stems to measure (default: the four benchmark tracks).
# KAC_TRACKS=all measures every .wav and .mp3 in KAC_MATERIAL; an .mp3 is
# decoded to a temporary WAV with ffmpeg. Temporary files land in $TMPDIR/tmp.
cd "$(dirname "$0")/.." || exit 1
if [ -z "${KAC_MATERIAL:-}" ]; then
  echo "bench.sh: set KAC_MATERIAL to the directory holding the tracks" >&2
  exit 1
fi
W="$KAC_MATERIAL"
if [ ! -d "$W" ]; then
  echo "bench.sh: KAC_MATERIAL is not a directory: $W" >&2
  exit 1
fi
OUT=tests/bench.out
SECS="$1"
if [ -n "$SECS" ]; then LIMIT="--limit $((44100 * SECS))"; else LIMIT=""; fi

TMP="${TMPDIR:-/tmp}"
WORK=$(mktemp -d "$TMP/kac-bench.XXXXXX") || exit 1
cleanup() { if [ -n "$WORK" ]; then rm -rf "$WORK"; fi; }
trap cleanup EXIT
KAC_OUT="$WORK/bench.kac"

PATHS=()
LABELS=()
if [ "${KAC_TRACKS:-}" = "all" ]; then
  W=$(cd "$W" && pwd) || exit 1
  for f in "$W"/*.wav "$W"/*.mp3; do
    [ -f "$f" ] || continue
    case "$f" in
    *.mp3)
      if ! command -v ffmpeg >/dev/null 2>&1; then
        echo "bench.sh: ffmpeg is needed to decode $f" >&2
        exit 1
      fi
      label=$(basename "$f" .mp3)
      ffmpeg -v error -y -i "$f" -map_metadata -1 -acodec pcm_s16le "$WORK/$label.wav" || {
        echo "bench.sh: cannot decode $f" >&2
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
    echo "bench.sh: no .wav or .mp3 material in $W" >&2
    exit 1
  fi
else
  TRACKS="${KAC_TRACKS:-beatit20 croatian20 kissrain20 zuixuan3}"
  missing=""
  for f in $TRACKS; do
    [ -f "$W/$f.wav" ] || missing="$missing $f.wav"
  done
  if [ -n "$missing" ]; then
    echo "bench.sh: missing material in $W:$missing" >&2
    echo "          set KAC_MATERIAL to the directory holding them" >&2
    exit 1
  fi
  for f in $TRACKS; do
    PATHS+=("$W/$f.wav")
    LABELS+=("$f")
  done
fi

{
  echo "# length: ${SECS:-full}${SECS:+ s}"
  echo "track | tier | bit/sample | PSNR dB | clip % | pred>32767 % | encode s | size B"
} | tee "$OUT"

for i in "${!PATHS[@]}"; do
  f=${LABELS[$i]}
  src=${PATHS[$i]}
  for t in 2 3 4 5 6; do
    line=$(./build/kac --tier "$t" $LIMIT "$src" "$KAC_OUT" 2>&1)
    psnr=$(echo "$line"   | sed -n 's/.*PSNR \([0-9.]*\) dB.*/\1/p')
    clip=$(echo "$line"   | sed -n 's/.*clip \([0-9.]*\) %.*/\1/p')
    pover=$(echo "$line"  | sed -n 's/.*32767 \([0-9.]*\) %.*/\1/p')
    rate=$(echo "$line"   | sed -n 's/.*T[0-9] \([0-9.]*\) bit\/sample.*/\1/p')
    size=$(stat -c %s "$KAC_OUT")
    start=$(date +%s.%N)
    ./build/kac -S --tier "$t" $LIMIT "$src" "$KAC_OUT"
    end=$(date +%s.%N)
    secs=$(echo "$end $start" | awk '{printf "%.3f", $1 - $2}')
    printf "%-11s  T%s  %9s  %8s  %8s  %12s  %8s  %8s\n" \
           "$f" "$t" "$rate" "$psnr" "$clip" "$pover" "$secs" "$size" | tee -a "$OUT"
  done
done
