#!/bin/bash
# build.sh -- build everything (C99).
#   bash build.sh              kac binary and the seven test programs
#   bash build.sh --sanitize   same, plus tests/*_asan with ASan+UBSan
#   bash build.sh --format     reformat the sources (CLANG_FORMAT, default
#                              clang-format-18)
#   bash build.sh --clean      remove build products
#   KAC_LTO=1 bash build.sh    same, with -flto for kac and the tests (no PGO);
#                              fat LTO objects keep the audit's native view,
#                              sanitizer copies are unchanged
#   KAC_THREADS=1 bash build.sh  optional two-channel slice path (see below);
#                              the default build has no thread code at all
set -e
cd "$(dirname "$0")"

CFLAGS="-std=c99 -Wall -Wextra -pedantic-errors -O3"
if [ "${KAC_LTO:-0}" = "1" ]; then
    # Slim LTO objects hold only IR; the audit, nm and size read native code.
    CFLAGS="$CFLAGS -flto -ffat-lto-objects"
fi
# The encoder's channel loop is serial by default. With KAC_THREADS=1 one helper
# thread codes the second channel of a block; the stream is unchanged, and
# KAC_THREADS=0 in the environment turns the helper off at run time. That path
# needs POSIX threads, so the default build stays free of the dependency.
TFLAGS=""
if [ "${KAC_THREADS:-0}" = "1" ]; then
    TFLAGS="-DKAC_THREADS=1 -pthread"
fi
LDLIBS="-lm"
TESTS="test_roundtrip test_loop test_bad test_seek test_select test_block test_stream"
BUILD="build"
CLANG_FORMAT="${CLANG_FORMAT:-clang-format-18}"
FMT_SRC="kac.c kac_encode.c kac_decode.c kac.h kac_internal.h kac_dqt.h wav_io.h
         tests/test_roundtrip.c tests/test_loop.c tests/test_bad.c
         tests/test_seek.c tests/test_select.c tests/test_block.c tests/test_stream.c
         tests/kac_test_util.h tools/calibrate_v.c"

if [ "$1" = "--clean" ]; then
    rm -rf "$BUILD" kac_dqt.h.tmp
    echo "cleaned"
    exit 0
fi

if [ "$1" = "--format" ]; then
    # shellcheck disable=SC2086
    "$CLANG_FORMAT" -i $FMT_SRC
    # shellcheck disable=SC2086
    "$CLANG_FORMAT" --dry-run --Werror $FMT_SRC
    echo "formatted; sources match the style"
    exit 0
fi

echo "[1/3] dequantization tables"
PYTHON="${PYTHON:-python3}"
if ! "$PYTHON" -c 'import sys' >/dev/null 2>&1; then
    PYTHON=python
fi
"$PYTHON" tools/gen_dqt.py kac_dqt.h

mkdir -p "$BUILD"
echo "[2/3] kac binary and tests"
# shellcheck disable=SC2086
gcc $CFLAGS $TFLAGS -I. -c kac_encode.c -o "$BUILD/kac_encode.o"
gcc $CFLAGS $TFLAGS -I. -c kac_decode.c -o "$BUILD/kac_decode.o"
gcc $CFLAGS $TFLAGS -I. -o "$BUILD/kac" kac.c "$BUILD/kac_encode.o" "$BUILD/kac_decode.o" $LDLIBS
for t in $TESTS; do
    gcc $CFLAGS $TFLAGS -I. -o "$BUILD/$t" "tests/$t.c" "$BUILD/kac_encode.o" \
        "$BUILD/kac_decode.o" $LDLIBS
done

if [ "$1" = "--sanitize" ]; then
    echo "[3/3] sanitizer copies"
    # shellcheck disable=SC2086
    for t in $TESTS; do
        gcc -std=c99 -Wall -Wextra -pedantic-errors -O1 -g $TFLAGS \
            -fsanitize=undefined,address -fno-sanitize-recover=all \
            -I. -o "$BUILD/${t}_asan" "tests/$t.c" kac_encode.c kac_decode.c $LDLIBS
    done
    echo "done; run: bash tests/run.sh"
else
    echo "[3/3] sanitizer copies skipped (use --sanitize)"
    echo "done; run: bash tests/run.sh"
fi
