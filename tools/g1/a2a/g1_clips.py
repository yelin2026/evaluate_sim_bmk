"""Report clips for G1 and R1 Pro Agent2Act runs: full videos in the format pick_clips.py expects, then its selection and cuts.

    python3 g1_clips.py <report data dir (episodes.jsonl)> [--no-pick]

--no-pick: only the full videos (tools/kosmo/bmk_report.py runs pick_clips.py itself once for all robots; 12-09 G1 in
the unified bmk.sh flow). A full video newer than its recording is kept (VIDEO_REBUILD=1 forces). H.264 when this ffmpeg
has libx264, else VP9 in mp4 (the geniesim4 rootfs ffmpeg on the devboxes has no libx264).

For every valid episode with a recording (tools/g1/a2a/episode.sh leaves <ep>/video/{third,head}.mp4 and
video/frames.json = {"t": [hook time of each frame], "fps"}), writes clips/<task>_full.mp4 (third-person view and head
camera side by side at their own resolution, the lower one padded; made from video*/{third,head}/*.png when the frames were
kept) and clips/<task>_full.json ({fps, n_frames, hold_frames, frames: [{i, t}]}), then runs
tools/kosmo/a2a_report/pick_clips.py on the directory (one or two representative episodes per failure mode, cut from
8 s before to 3 s after the failure time). Standard library + ffmpeg (P110: inside the geniesim4 rootfs).
"""
import json
import re
import subprocess
import sys
from pathlib import Path

import os

D = Path(sys.argv[1])
NO_PICK = "--no-pick" in sys.argv[2:]
_r = Path(os.environ.get("SIM_ROOT") or os.environ.get("SIM") or "/nonexistent") / "rootfs/usr/lib/x86_64-linux-gnu"
if (_r / "pulseaudio").is_dir():      # devboxes: the image's ffmpeg finds these only through LD_LIBRARY_PATH
    os.environ["LD_LIBRARY_PATH"] = ":".join([str(_r / k) for k in ("pulseaudio", "blas", "lapack")] +
                                             [x for x in [os.environ.get("LD_LIBRARY_PATH")] if x])
_enc = subprocess.run(["ffmpeg", "-hide_banner", "-encoders"], capture_output=True, text=True).stdout
VCODEC = (["-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "18"] if "libx264" in _enc else
          ["-c:v", "libvpx-vp9", "-deadline", "realtime", "-cpu-used", "8", "-row-mt", "1", "-b:v", "0", "-crf", "32", "-pix_fmt", "yuv420p"])


def size(src):
    """(width, height) of a picture or video, read from ffmpeg's own description"""
    t = subprocess.run(["ffmpeg", "-hide_banner", "-i", str(src)], capture_output=True, text=True).stderr
    m = re.search(r"Video:.*?\b(\d{2,5})x(\d{2,5})\b", t)
    return (int(m.group(1)), int(m.group(2))) if m else (640, 480)


def source(ep, cam, fps):
    """ffmpeg input of one camera: the png frames if they were kept (one encoding only), else the mp4"""
    for d in (ep / "video_png" / cam, ep / "video" / cam):
        png = sorted(d.glob("*.png"))
        if png:
            return ["-framerate", f"{fps:g}", "-start_number", str(int(png[0].stem)), "-i", str(d / f"%0{len(png[0].stem)}d.png")], size(png[0])
    return ["-i", str(ep / "video" / f"{cam}.mp4")], size(ep / "video" / f"{cam}.mp4")


clips = D / "clips"
clips.mkdir(parents=True, exist_ok=True)
HERE = Path(__file__).resolve()
PICK = HERE.parents[2] / "kosmo/a2a_report/pick_clips.py"
n_ok = 0
for line in open(D / "episodes.jsonl", encoding="utf-8"):
    e = json.loads(line)
    if not e.get("valid") or not e.get("hook_dir"):
        continue
    ep = Path(e["hook_dir"]).parents[1]
    vd = ep / "video"
    third, head, fj = vd / "third.mp4", vd / "head.mp4", vd / "frames.json"
    has = lambda cam: (vd / f"{cam}.mp4").exists() or any((ep / v / cam).glob("*.png") for v in ("video_png", "video"))   # noqa: E731
    if not (has("third") and fj.exists()):      # a host without ffmpeg leaves only the frames
        print(f"{e['task']}: no recording")
        continue
    fr = json.load(open(fj))
    fps, ts = float(fr.get("fps", 15)), fr.get("t") or []
    out = clips / f"{e['task']}_full.mp4"
    if (os.environ.get("VIDEO_REBUILD") != "1" and out.exists() and out.with_suffix(".json").exists()
            and out.stat().st_mtime >= max(p.stat().st_mtime for p in (third, head, fj) if p.exists())):
        n_ok += 1
        continue
    left, (_, h1) = source(ep, "third", fps)
    if has("head"):
        right, (_, h2) = source(ep, "head", fps)
        h = max(h1, h2) + max(h1, h2) % 2          # never scaled: a lower picture gets a dark band above and below
        cmd = ["ffmpeg", "-loglevel", "error", "-y"] + left + right + ["-filter_complex",
               f"[0:v]pad=iw:{h}:0:(oh-ih)/2:color=0x181818[a];[1:v]pad=iw:{h}:0:(oh-ih)/2:color=0x181818[b];"
               "[a][b]hstack=inputs=2,pad=ceil(iw/2)*2:ih[v]", "-map", "[v]"] + VCODEC + ["-movflags", "+faststart", str(out)]
    else:
        cmd = ["ffmpeg", "-loglevel", "error", "-y"] + left + VCODEC + ["-movflags", "+faststart", str(out)]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode:
        print(f"{e['task']}: ffmpeg failed {r.stderr[-200:]}")
        continue
    json.dump({"fps": fps, "n_frames": len(ts), "hold_frames": 0, "cams": ["third", "head"],
               "frames": [{"i": i, "t": t} for i, t in enumerate(ts)]},
              open(clips / f"{e['task']}_full.json", "w"))
    n_ok += 1
    print(f"{e['task']}: full video {len(ts)} frames at {fps:g} fps")
print(f"{n_ok} full videos")
if NO_PICK:
    sys.exit(0)
r = subprocess.run([sys.executable, str(PICK), str(D)], capture_output=True, text=True)
print(r.stdout[-1500:], r.stderr[-800:])
