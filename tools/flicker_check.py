#!/usr/bin/env python3
"""Finds flashes in a rendered video: a small patch of the picture jumps for a frame or three and comes back, while it was
calm before and stays calm after, and so do the patches around it. Motion does not count (it makes a long chain of changing
patches), neither does a camera that moves (then no patch is calm; see the share of the picture that could be judged).

    flicker_check.py <dir with 00000.png ...  |  video.mp4> ...  [--fps 10] [--json out.json] [--times 4] [--all]

A place that flashes --times times within 15 s is a fault (exit code 2). Less is only counted: a thin line of a scanned wall
may twinkle once, the shading of a slow arm steps now and then, nobody sees either. Calibrated 12-17 on the hot cup in the microwave: the cup is found (9 times), and nothing when the
cup is fixed.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

TILE = 24            # pixels (at the analysis size, at most 1280 wide)
JUMP = 0.9           # grey levels, mean over the patch, between two frames
RATIO = 4.5          # ... and this many times its usual frame-to-frame change
ACTIVE = 0.5         # a patch that changes by more than this is part of something happening
CALM = 0.8          # the patch is calm: usual change below this
SPAN, CORE = 12, 4   # frames looked at on both sides; the flash itself takes at most CORE
BACK = 0.5           # "flash": afterwards the patch is back (remaining change below this share of the jump, or 0.6 levels);
                     # else "jump": a new denoiser history, or an object that was really displaced in one go - look at it


def frames(src, ffmpeg="ffmpeg"):
    src = Path(src)
    if src.is_dir():
        from concurrent.futures import ThreadPoolExecutor
        from PIL import Image
        def one(p):
            return np.asarray(Image.open(p).convert("L"), dtype=np.float32)
        with ThreadPoolExecutor(8) as ex:
            yield from ex.map(one, sorted(src.glob("*.png")))
        return
    import re
    info = subprocess.run([ffmpeg, "-i", str(src)], capture_output=True, text=True).stderr
    w, h = map(int, re.search(r"Video:.*?(\d{3,5})x(\d{3,5})", info).groups())
    p = subprocess.Popen([ffmpeg, "-loglevel", "error", "-i", str(src), "-f", "rawvideo", "-pix_fmt", "gray", "-"], stdout=subprocess.PIPE)
    while True:
        b = p.stdout.read(w * h)
        if len(b) < w * h:
            break
        yield np.frombuffer(b, np.uint8).reshape(h, w).astype(np.float32)


def tiles(a):
    h, w = a.shape[0] // TILE, a.shape[1] // TILE
    return a[:h * TILE, :w * TILE].reshape(h, TILE, w, TILE).mean((1, 3))


def analyse(it, fps=10.0):
    """it: grey frames. {"frames", "calm_share", "events": [{frame, t, frames, box, jump, ratio}]}"""
    D, B, prev, keep = [], {}, None, []          # D[t] = change t-1 -> t per tile
    back = []
    for a in it:
        if prev is not None:
            D.append(tiles(np.abs(a - prev)))
        keep.append(a.astype(np.float16))
        if len(keep) > 2 * CORE + 2:             # change across the window t-1-CORE//2 ... : frame k vs frame k+CORE+3
            keep.pop(0)
        if len(keep) >= CORE + 4:
            back.append(tiles(np.abs(keep[-1].astype(np.float32) - keep[-(CORE + 4)].astype(np.float32))))
        prev = a
    n = len(D) + 1
    if n < 2 * SPAN:
        return {"frames": n, "calm_share": 0.0, "events": []}
    D = np.stack(D)                              # (n-1, h, w); D[i] = frame i -> i+1
    back = np.stack(back)                        # back[i] = |frame i+CORE+3 - frame i|
    # everything that changes, joined over neighbouring patches and frames: motion makes long chains, a flash a short one
    from scipy import ndimage
    usual = ndimage.median_filter(D, size=(2 * SPAN + 1, 1, 1), mode="nearest")
    lab, k = ndimage.label(D > np.maximum(ACTIVE, 2.5 * usual), structure=np.ones((3, 3, 3)))
    H, W = D.shape[1:]
    calm_n = calm_d = 0
    ev = []
    for g, sl in enumerate(ndimage.find_objects(lab), 1):
        t0, t1 = sl[0].start, sl[0].stop
        if t1 - t0 > CORE or t0 < 2 or t1 > len(D) - 2 or sl[1].start == 0 or sl[2].start == 0 or sl[1].stop == H or sl[2].stop == W:
            continue
        m = lab[sl] == g
        jump = np.where(m, D[sl], 0)
        if jump.max() < JUMP:
            continue
        t, y, x = np.unravel_index(int(jump.argmax()), jump.shape); t, y, x = t + t0, y + sl[1].start, x + sl[2].start
        side = np.concatenate([D[max(0, t0 - SPAN):t0, y, x], D[t1:t1 + SPAN, y, x]])
        calm = float(np.percentile(side, 80)) if len(side) >= SPAN else 9.0
        if calm > CALM or D[t, y, x] < RATIO * max(calm, 0.04):
            continue
        rest = float(back[min(max(0, t0 - 1), len(back) - 1)][y, x])
        ev.append({"kind": "flash" if rest <= max(BACK * D[t, y, x], 0.6) else "jump", "frame": t0 + 1, "t": round((t0 + 1) / fps, 2), "frames": t1 - t0,
                   "box": [int(v) * TILE for v in (sl[2].start, sl[1].start, sl[2].stop, sl[1].stop)],
                   "jump": round(float(D[t, y, x]), 2), "ratio": round(float(D[t, y, x]) / max(calm, 0.04), 1)})
    q = np.percentile(D[: len(D) // (2 * SPAN) * 2 * SPAN].reshape(-1, 2 * SPAN, H, W), 80, axis=1)
    calm_n, calm_d = int((q < CALM).sum()), q.size
    return {"frames": n, "calm_share": round(calm_n / max(calm_d, 1), 3), "events": sorted(ev, key=lambda e: e["frame"])}


def places(events, times=4, window=15.0):
    """one place that flashes `times` times within `window` seconds: [{box, count, t}] - the thing there flickers"""
    out, left = [], sorted(events, key=lambda e: -e["jump"])
    meet = lambda a, b: a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]
    while left:
        box = left[0]["box"]
        g = [e for e in left if meet(e["box"], box)]
        left = [e for e in left if not meet(e["box"], box)]
        t = []
        for x in sorted(e["t"] for e in g):      # parts of one flash count once
            if not t or x - t[-1] > 0.35:
                t.append(x)
        if any(t[i + times - 1] - t[i] <= window for i in range(len(t) - times + 1)):
            out.append({"box": box, "count": len(t), "t": t})
    return out


def check_recording(video_dir, fps, log=print, times=4):
    """all cameras of one recording (one folder of frames each): writes flicker.json next to them, logs what flickers"""
    out = {}
    for d in sorted(p for p in Path(video_dir).iterdir() if p.is_dir()):
        r = analyse(frames(d), fps)
        r["flicker"] = places(r["events"], times)
        out[d.name] = r
        for e in r["flicker"]:
            log(f"FLICKER {d.name}: box {e['box']} flashes {e['count']} times, at {e['t'][:10]} s")
    (Path(video_dir) / "flicker.json").write_text(json.dumps(out), encoding="utf-8")
    log(f"flicker check: {sum(bool(r['flicker']) for r in out.values())} of {len(out)} cameras flicker")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("src", nargs="+"); ap.add_argument("--fps", type=float, default=0); ap.add_argument("--json")
    ap.add_argument("--times", type=int, default=4, help="flashes at one place within 15 s that make it a fault")
    ap.add_argument("--all", action="store_true", help="list single flashes too"); ap.add_argument("--ffmpeg", default="ffmpeg")
    a = ap.parse_args(argv)
    out, bad = {}, 0
    for s in a.src:
        fps = a.fps
        if not fps:
            try:
                fps = float(json.load(open(Path(s).parent / "frames.json"))["fps"])
            except Exception:
                fps = 10.0
        r = out[s] = analyse(frames(s, a.ffmpeg), fps)
        r["flicker"] = places(r["events"], a.times)
        bad += bool(r["flicker"])
        print(f"{'FLICKER' if r['flicker'] else 'ok':8}{s}: {len(r['flicker'])} places flicker, {len(r['events'])} single flashes, "
              f"{r['frames']} frames, {100 * r['calm_share']:.0f}% of the picture could be judged", flush=True)
        for e in r["flicker"]:
            print(f"    box {e['box']}: {e['count']} times, at {', '.join(str(t) for t in e['t'][:15])} s")
        if a.all:
            for e in r["events"]:
                print(f"    {e['t']:7.2f} s  {e['kind']:5} box {e['box']}  jump {e['jump']}  x{e['ratio']}")
    if a.json:
        json.dump(out, open(a.json, "w"), indent=1)
    return 2 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
