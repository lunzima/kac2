#!/usr/bin/env python3
"""Reproduce the V2 kac_est_fix_mdb recalibration from real-corpus blocks.

What it does, entirely in a private scratch directory (the source tree is
never modified):

1. Copies the encoder sources and puts the v1 eight-track correction table
   back into the copy (the V2 measurement started from that table; the
   reading of a tier is stored with the correction already added).
2. Instruments the copy: after every emitted block it logs
   row,tier,ms,order,xmode,raw_reading,actual_delivered,bytes.  raw_reading
   is the reading with the v1 correction taken back out; actual_delivered is
   the PSNR the block's real coded error delivers (vbr_level).
3. Relaxes the CLI of the copy so rows and tiers can be driven directly.
4. Encodes 655360-frame excerpts of the six real tracks (stereo 44.1 kHz):
   - rows 0..6 and the two brute settings with the tier pinned to T1..T7;
   - rows 7..10 with -V 0..9 (their form search is off, and a pinned tier
     then takes the low-delay path without reading tiers).
5. Aggregates per (row, tier): gap = delivered - reading, drops sentinel
   blocks (reading or delivery >= 99000 mdB, reading <= 0, |gap| > 20000),
   takes the mean gap rounded to the nearest 100 mdB.  Row 11 shares the two
   brute settings' samples.

Run:  python src/tools/estfix/measure_estfix.py [--media DIR] [--work DIR]
      python src/tools/estfix/measure_estfix.py --analyze-only DIR/logs
"""
import argparse
import concurrent.futures
import glob
import os
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
import wave
from pathlib import Path

TRACKS = ["66527-small-town", "66611-blizzard", "67925-cheap-n-chic",
          "71340-lake-ontario", "71346-same-block", "71617-just-fine"]
FRAMES = 655360
SRC_FILES = ["kac.c", "kac_encode.c", "kac_decode.c", "kac.h", "kac_internal.h",
             "kac_dqt.h", "wav_io.h"]
V1_TABLE = """static const int32_t kac_est_fix_mdb[KAC_QUALITY_MAX + 2][KAC_TIER_MAX] = {
    {1400, 1650, 1050, 700, 550, 450, 300},
    {1250, 950, 900, 650, 550, 450, 300},
    {1200, 950, 850, 650, 550, 450, 300},
    {1300, 1600, 1100, 700, 550, 450, 350},
    {700, 1050, 650, 350, 300, 250, 200},
    {2450, 1200, 350, 200, 150, 100, 100},
    {1700, 400, 50, 0, 0, 0, 0},
    {1800, 650, 150, 50, 0, 0, 0},
    {5500, 2550, 1550, 800, 450, 250, 250},
    {5650, 2200, 1400, 750, 450, 250, 250},
    {0, 0, 0, 0, 0, 0, 0},
    {1500, 1750, 1100, 700, 550, 450, 300},
};"""
HOOK = r'''
    {
        const char *lg = getenv("KAC_CALIB_LOG");

        if (lg && lg[0]) {
            FILE *fp = fopen(lg, "a");

            if (fp) {
                int     crow = g->brute_level ? (KAC_QUALITY_MAX + 1) : (int)g->quality;
                int32_t craw = g->tier_psnr[tier] - measure_fix(g, tier);
                int32_t cact = vbr_level(g, (uint64_t)(g->sse - sse_cal), len);

                fprintf(fp, "%d,%d,%d,%d,%d,%ld,%ld,%llu\n", crow, tier, ms, (int)win.order,
                        (int)win.xmode, (long)craw, (long)cact, (unsigned long long)bytes);
                fclose(fp);
            }
        }
    }
'''


def instrument(src: Path, dst: Path) -> None:
    h = (src / "kac_internal.h").read_text(encoding="utf-8")
    pat = re.compile(r"static const int32_t kac_est_fix_mdb\[KAC_QUALITY_MAX \+ 2\]\[KAC_TIER_MAX\] = \{.*?\};", re.S)
    assert pat.search(h)
    (dst / "kac_internal.h").write_text(pat.sub(lambda m: V1_TABLE, h, count=1), encoding="utf-8", newline="\n")

    e = (src / "kac_encode.c").read_text(encoding="utf-8")
    old = '#include <string.h>\n'
    assert e.count(old) == 1
    e = e.replace(old, '#include <string.h>\n#include <stdio.h>\n#include <stdlib.h>\n', 1)
    old = '    rc = emit_block(g, &probe, &win, out, len, ms, pos0, bytes, win_sse, win_clip);\n    if (rc != 0)\n        return rc;\n'
    assert e.count(old) == 1
    e = e.replace(old, '    int64_t sse_cal = g->sse;\n' + old + HOOK, 1)
    (dst / "kac_encode.c").write_text(e, encoding="utf-8", newline="\n")

    c = (src / "kac.c").read_text(encoding="utf-8")
    old = 'v < KAC_TIER_FIXED_MIN ||\n                v > KAC_TIER_FIXED_MAX)'
    assert c.count(old) == 1
    c = c.replace(old, 'v < KAC_TIER_MIN ||\n                v > KAC_TIER_MAX)', 1)
    old = 'if (v > KAC_CLI_QMAX)'
    assert c.count(old) == 1
    c = c.replace(old, 'if (v > KAC_QUALITY_MAX)', 1)
    (dst / "kac.c").write_text(c, encoding="utf-8", newline="\n")
    for name in ["kac_decode.c", "kac.h", "kac_dqt.h", "wav_io.h"]:
        shutil.copyfile(src / name, dst / name)


def make_excerpts(media: Path, dst: Path) -> None:
    dst.mkdir(parents=True, exist_ok=True)
    for n in TRACKS:
        with wave.open(str(media / (n + ".wav")), "rb") as r:
            assert (r.getnchannels(), r.getsampwidth(), r.getframerate()) == (2, 2, 44100), n
            pcm = r.readframes(FRAMES)
        with wave.open(str(dst / (n + ".wav")), "wb") as w:
            w.setnchannels(2); w.setsampwidth(2); w.setframerate(44100); w.writeframes(pcm)


def jobs(qmax_all):
    out = []
    for q in range(7):
        for t in range(1, 8):
            for tr in TRACKS:
                out.append(("q", q, t, tr))
    for b in (1, 2):
        for t in range(1, 8):
            for tr in TRACKS:
                out.append(("b", b, t, tr))
    for q in range(7, 11):
        for lvl in range(10):
            for tr in TRACKS:
                out.append(("v", q, lvl, tr))
    return out


def run_job(work: Path, exe: str, job) -> str:
    kind, val, arg, tr = job
    tag = {"q": "q%d_t%d_%s" % (val, arg, tr), "b": "b%d_t%d_%s" % (val, arg, tr),
           "v": "v%d_L%d_%s" % (val, arg, tr)}[kind]
    log = os.path.join("logs", tag + ".log")
    kac = os.path.join("out", tag + ".kac")
    for p in (log, kac):
        try:
            os.remove(work / p)
        except FileNotFoundError:
            pass
    if kind == "v":
        args = [exe, "-S", "-q", str(val), "-V", str(arg), "wav/%s.wav" % tr, kac]
    else:
        args = [exe, "-S"]
        if kind == "q":
            args += ["-q", str(val)]
        else:
            args += ["--brute", str(val)]
        args += ["--tier", str(arg), "wav/%s.wav" % tr, kac]
    env = dict(os.environ, KAC_CALIB_LOG=log)
    r = subprocess.run(args, cwd=str(work), env=env, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    try:
        os.remove(work / kac)
    except FileNotFoundError:
        pass
    if r.returncode != 0:
        return "FAIL %s: %s" % (tag, r.stderr.decode("utf-8", "replace").strip())
    return "ok " + tag


def collect(logdir: Path):
    data = {}

    def add(row, tier, tr, raw, act):
        d = data.setdefault((row, tier), [])
        if raw >= 99000 or act >= 99000 or raw <= 0:
            return
        gap = act - raw
        if abs(gap) > 20000:
            return
        d.append(gap)

    for p in sorted(logdir.glob("q*_t*.log")):
        m = re.match(r"q(\d+)_t(\d)_(.+)\.log$", p.name)
        if not m or int(m.group(1)) > 6:
            continue
        for l in p.open(encoding="utf-8"):
            f = l.strip().split(",")
            if len(f) == 8 and int(f[0]) == int(m.group(1)):
                add(int(f[0]), int(f[1]), m.group(3), int(f[5]), int(f[6]))
    for p in sorted(logdir.glob("b*_t*.log")):
        m = re.match(r"b(\d)_t(\d)_(.+)\.log$", p.name)
        if not m:
            continue
        for l in p.open(encoding="utf-8"):
            f = l.strip().split(",")
            if len(f) == 8 and int(f[0]) == 11:
                add(11, int(f[1]), m.group(3), int(f[5]), int(f[6]))
    for p in sorted(logdir.glob("v*_L*.log")):
        m = re.match(r"v(\d+)_L(\d+)_(.+)\.log$", p.name)
        if not m:
            continue
        for l in p.open(encoding="utf-8"):
            f = l.strip().split(",")
            if len(f) == 8 and int(f[0]) == int(m.group(1)):
                add(int(f[0]), int(f[1]), m.group(3), int(f[5]), int(f[6]))
    return data


def rnd100(x):
    return int((x + 50) // 100 * 100)


def report(logdir: Path):
    data = collect(logdir)
    print("row: [T1..T7] rounded mean gap mdB   (raw mean, valid block count per tier)")
    for row in range(12):
        vals, detail = [], []
        for tier in range(1, 8):
            g = data.get((row, tier), [])
            if not g:
                vals.append(None); detail.append("T%d:none" % tier)
                continue
            mean = statistics.mean(g)
            vals.append(rnd100(mean))
            detail.append("T%d:%d/%d %.1f" % (tier, rnd100(mean), len(g), mean))
        print("%2d: %s" % (row, vals))
        print("      " + " ".join(detail))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    here = Path(__file__).resolve()
    repo = here.parents[3]
    ap.add_argument("--media", default=str(repo.parent.parent / ".kac-test-media" / "wav"))
    ap.add_argument("--work", default="")
    ap.add_argument("--analyze-only", default="")
    ap.add_argument("--jobs", type=int, default=min(8, os.cpu_count() or 4))
    a = ap.parse_args()
    if a.analyze_only:
        report(Path(a.analyze_only)); return 0
    work = Path(a.work or tempfile.mkdtemp(prefix="kac_estfix_")).resolve()
    (work / "src" / "build").mkdir(parents=True, exist_ok=True)
    (work / "logs").mkdir(exist_ok=True)
    (work / "out").mkdir(exist_ok=True)
    instrument(repo / "src", work / "src")
    exe = str(work / "src" / "build" / "kac_cal.exe")
    subprocess.run(["gcc", "-std=c99", "-O3", "-I.", "-o", exe, "kac.c", "kac_encode.c", "kac_decode.c", "-lm"],
                   cwd=str(work / "src"), check=True)
    make_excerpts(Path(a.media), work / "wav")
    alljobs = jobs(True)
    fails = 0
    print("work dir:", work, " jobs:", len(alljobs), " workers:", a.jobs, flush=True)
    with concurrent.futures.ThreadPoolExecutor(max_workers=a.jobs) as pool:
        for i, res in enumerate(pool.map(lambda j: run_job(work, exe, j), alljobs), 1):
            if res.startswith("FAIL"):
                fails += 1; print(res, flush=True)
            if i % 50 == 0:
                print("  %d/%d done, %d failed" % (i, len(alljobs), fails), flush=True)
    print("failed runs:", fails)
    report(work / "logs")
    return 0 if fails == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
