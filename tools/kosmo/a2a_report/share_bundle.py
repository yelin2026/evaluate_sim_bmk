"""把一份五层测评报告打成可分享的目录（12-08 用户：报告要分享出去，不能只在 localhost 隧道里看）。

  python3 share_bundle.py <报告目录 …/report/five_layer> <输出目录> [--create-report-url URL] [--reencode [--max-height 720] [--crf 30]]

- 复制各页面（index.html + 子页面 + pages.json）和页面引用的视频。视频缺省原样复制、不压缩（12-08 用户：要高质量视频；
  页面里视频是 preload='none'，点了才下载，不影响打开速度）；--reencode 才重新编码到 ≤ max-height（有 H.264 用 H.264，否则 VP9）。
- 报告目录外的链接改成包内能打开的：仿真链路报告（../pipeline/index.html）拷成 pipeline.html；
  “评测集”链到的 Task 创建报告（bmk_report/index.html）有 --create-report-url 时改成该地址，没有就去掉链接、留文字说明。
- 输出目录里写 manifest.json：每个文件的大小，发布时按单次上传上限分批用。
不改原报告。"""
from __future__ import annotations

import argparse
import json
import re
import shutil
import subprocess
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("src")
ap.add_argument("out")
ap.add_argument("--create-report-url", default="")
ap.add_argument("--reencode", action="store_true", help="视频重新编码变小（缺省原样复制）")
ap.add_argument("--max-height", type=int, default=720)
ap.add_argument("--crf", type=int, default=30)
a = ap.parse_args()
SRC, OUT = Path(a.src), Path(a.out)
OUT.mkdir(parents=True, exist_ok=True)
REF = re.compile(r"""(src|href|poster)=(['"])([^'"#?]+)([^'"]*)\2""")

pages = sorted(SRC.glob("*.html"))
refs = set()
for p in pages:
    for m in REF.finditer(p.read_text(encoding="utf-8")):
        u = m.group(3)
        if not re.match(r"^(https?:|data:|mailto:)", u):
            refs.add(u)


def fix(html: str) -> str:
    # 视频一律点了才下载（打开页面不拉视频，也不拉元数据）
    html = re.sub(r"preload=(['\"])(?:metadata|auto)\1", "preload='none'", html)
    html = html.replace("../pipeline/index.html", "pipeline.html")
    if a.create_report_url:
        html = html.replace("bmk_report/index.html", a.create_report_url)
    else:
        html = re.sub(r"<a href=(['\"])bmk_report/index\.html\1>(.*?)</a>", r"\2（另行分享）", html)
    return html


for p in pages:
    (OUT / p.name).write_text(fix(p.read_text(encoding="utf-8")), encoding="utf-8")
if (SRC / "pages.json").exists():
    shutil.copy2(SRC / "pages.json", OUT / "pages.json")
pipe = SRC.parent / "pipeline" / "index.html"
if pipe.exists():
    (OUT / "pipeline.html").write_text(pipe.read_text(encoding="utf-8").replace("../five_layer/index.html", "index.html"), encoding="utf-8")

have_ff = a.reencode and shutil.which("ffmpeg") is not None
# 有 H.264 编码器就用（兼容最好）；仿真机的 ffmpeg 没有，就用 VP9（报告原视频也是 VP9，主流浏览器都能放）
X264 = have_ff and "libx264" in subprocess.run(["ffmpeg", "-hide_banner", "-encoders"], capture_output=True, text=True).stdout
n_v = 0
for u in sorted(refs):
    s = (SRC / u)
    if not s.is_file() or u.endswith(".html"):
        continue
    d = OUT / u
    d.parent.mkdir(parents=True, exist_ok=True)
    if have_ff and s.suffix.lower() in (".mp4", ".webm", ".mov"):
        enc = (["-c:v", "libx264", "-preset", "veryfast", "-crf", str(a.crf), "-pix_fmt", "yuv420p"] if X264 else
               ["-c:v", "libvpx-vp9", "-deadline", "realtime", "-cpu-used", "8", "-row-mt", "1", "-b:v", "0", "-crf", str(a.crf)])
        r = subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(s), "-vf", f"scale=-2:'min({a.max_height},ih)'"]
                           + enc + ["-movflags", "+faststart", "-an", str(d)])
        if r.returncode == 0 and d.exists() and d.stat().st_size < s.stat().st_size:
            n_v += 1
            continue
    shutil.copy2(s, d)
files = sorted(str(p.relative_to(OUT)) for p in OUT.rglob("*") if p.is_file() and p.name != "manifest.json")
man = {f: (OUT / f).stat().st_size for f in files}
(OUT / "manifest.json").write_text(json.dumps(man, ensure_ascii=False, indent=1), encoding="utf-8")
print(f"wrote {OUT}: {len(files)} 个文件，{sum(man.values()) / 1e6:.0f} MB（重编码视频 {n_v} 个，最大单个 {max(man.values()) / 1e6:.1f} MB）")
