"""Report clips for G1 Agent2Act runs: full videos in the format pick_clips.py expects, then its selection and cuts.

    python3 g1_clips.py <report data dir (episodes.jsonl)> [--no-pick]

--no-pick: only the full videos (tools/kosmo/bmk_report.py runs pick_clips.py itself once for all robots; 12-09 G1 in
the unified bmk.sh flow). A full video newer than its recording is kept (VIDEO_REBUILD=1 forces). H.264 when this ffmpeg
has libx264, else VP9 in mp4 (the geniesim4 rootfs ffmpeg on the devboxes has no libx264).

For every valid episode with a recording (tools/g1/a2a/episode.sh leaves <ep>/video/{third,head}.mp4 and
video/frames.json = {"t": [hook time of each frame], "fps"}), writes clips/<task>_full.mp4 (third-person view and head
camera side by side, 1280x480) and clips/<task>_full.json ({fps, n_frames, hold_frames, frames: [{i, t}]}), then runs
tools/kosmo/a2a_report/pick_clips.py on the directory (one or two representative episodes per failure mode, cut from
8 s before to 3 s after the failure time). Standard library + ffmpeg (P110: inside the geniesim4 rootfs).
"""
import json
import subprocess
import sys
from pathlib import Path

import os

D = Path(sys.argv[1])
NO_PICK = "--no-pick" in sys.argv[2:]
_enc = subprocess.run(["ffmpeg", "-hide_banner", "-encoders"], capture_output=True, text=True).stdout
VCODEC = (["-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23"] if "libx264" in _enc else
          ["-c:v", "libvpx-vp9", "-deadline", "realtime", "-cpu-used", "8", "-row-mt", "1", "-b:v", "0", "-crf", "32", "-pix_fmt", "yuv420p"])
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
    if not (third.exists() and fj.exists()):
        print(f"{e['task']}: no recording")
        continue
    fr = json.load(open(fj))
    fps, ts = float(fr.get("fps", 15)), fr.get("t") or []
    out = clips / f"{e['task']}_full.mp4"
    if (os.environ.get("VIDEO_REBUILD") != "1" and out.exists() and out.with_suffix(".json").exists()
            and out.stat().st_mtime >= max(p.stat().st_mtime for p in (third, head, fj) if p.exists())):
        n_ok += 1
        continue
    if head.exists():
        cmd = ["ffmpeg", "-loglevel", "error", "-y", "-i", str(third), "-i", str(head), "-filter_complex",
               "[0:v]scale=640:480[a];[1:v]scale=640:480[b];[a][b]hstack=inputs=2[v]", "-map", "[v]"] + VCODEC + [str(out)]
    else:
        cmd = ["ffmpeg", "-loglevel", "error", "-y", "-i", str(third)] + VCODEC + [str(out)]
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
