"""把五层测评报告（或链路报告）打包成一个独立的 HTML 文件：页面引用的视频（clips/*.mp4）和图片按 data URI 内嵌，
发给打不开 claude.ai 链接的同事，双击就能在浏览器里看。
  python3 standalone.py <报告目录里的 index.html> <输出 .html>
五层报告拆成了总览 + 子页面（同目录 pages.json 列出顺序）：单文件里每个子页面是一段，按地址里的 #页面名 只显示一段，
页内导航的 task.html 等链接改成 #task。没有 pages.json（链路报告）就按单页处理。
字体走 Google Fonts，离线时退回系统字体，不影响内容。"""
import base64
import json
import mimetypes
import re
import sys
from pathlib import Path

src, dst = Path(sys.argv[1]), Path(sys.argv[2])
base = src.parent
missing, n = [], 0
# 视频原画（12-15 起不压缩）总共可达几个 GB：内嵌到上限为止，超出的不内嵌（单文件里那几段放不了，正式报告里能放）
import os
VIDEO_BUDGET = float(os.environ.get("STANDALONE_VIDEO_MB", "300")) * 1e6
used, skipped = [0.0], []


def inline(m):
    global n
    attr, q, path = m.group(1), m.group(2), m.group(3)
    if re.match(r"^(https?:|data:|#|mailto:)", path):
        return m.group(0)
    f = (base / path).resolve()
    if not f.is_file():
        missing.append(path)
        return m.group(0)
    mt = mimetypes.guess_type(f.name)[0] or "application/octet-stream"
    if mt.startswith("video/"):
        if used[0] + f.stat().st_size > VIDEO_BUDGET:
            skipped.append(path)
            return m.group(0)
        used[0] += f.stat().st_size
    n += 1
    return f"{attr}={q}data:{mt};base64,{base64.b64encode(f.read_bytes()).decode()}{q}"


pj = base / "pages.json"
if pj.exists():
    pages = json.loads(pj.read_text(encoding="utf-8"))          # [[页面名, 文件, 显示名], ...]，第一个是总览
    to_hash = {f: ("#" + sid) for sid, f, _ in pages}
    head, parts = "", []
    for i, (sid, f, _) in enumerate(pages):
        h = (base / f).read_text(encoding="utf-8")
        m = re.search(r"<div class='wrap'>", h)
        if i == 0:
            head = h[:m.start()]                                  # title、字体、样式（各页相同），只留总览页的
        body = h[m.start():]
        for f2, hs in to_hash.items():
            body = body.replace(f"href='{f2}'", f"href='{hs}'").replace(f"href='{f2}#", "href='#")
        parts.append(f"<div class='pg' id='pg-{sid}' data-pg='{sid}'" + ("" if i == 0 else " hidden") + f">{body}</div>")
    first = pages[0][0]
    router = ("<script>(()=>{const ids=" + json.dumps([p[0] for p in pages]) + ";const show=()=>{const h=location.hash.slice(1);"
              "const el=h&&!ids.includes(h)?document.getElementById(h):null;"
              f"const id=ids.includes(h)?h:(el&&el.closest('.pg')?el.closest('.pg').dataset.pg:'{first}');document.querySelectorAll('.pg').forEach(d=>d.hidden=d.dataset.pg!==id);"
              "if(el)el.scrollIntoView();else window.scrollTo(0,0);"
              "document.querySelectorAll('.pg[hidden] video').forEach(v=>v.pause());};"
              "addEventListener('hashchange',show);show();})();</script>")
    html = head + "".join(parts) + router
else:
    html = src.read_text(encoding="utf-8")

html = re.sub(r"\b(src|poster)=(['\"])([^'\"]+)\2", inline, html)
# 相对链接（如指向链路报告的 ../pipeline/index.html）在单文件里打不开，去掉链接只留文字
html = re.sub(r"<a href=(['\"])(?!https?:|#)[^'\"]*\1>(.*?)</a>", r"\2（另见单独文件）", html)
if "<meta charset" not in html:
    html = "<!doctype html><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>" + html
dst.write_text(html, encoding="utf-8")
print(f"wrote {dst}  内嵌 {n} 个文件，{dst.stat().st_size / 1e6:.1f} MB" + (f"；缺 {len(missing)} 个：{missing[:5]}" if missing else "")
      + (f"；{len(skipped)} 段视频超出内嵌上限 {VIDEO_BUDGET / 1e6:.0f} MB 没内嵌（STANDALONE_VIDEO_MB 可调）" if skipped else ""))
