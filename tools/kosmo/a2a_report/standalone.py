"""把五层测评报告（或链路报告）打包成一个独立的 HTML 文件：页面引用的视频（clips/*.mp4）和图片按 data URI 内嵌，
发给打不开 claude.ai 链接的同事，双击就能在浏览器里看。
  python3 standalone.py <报告目录里的 index.html> <输出 .html>
字体走 Google Fonts，离线时退回系统字体，不影响内容。"""
import base64
import mimetypes
import re
import sys
from pathlib import Path

src, dst = Path(sys.argv[1]), Path(sys.argv[2])
html = src.read_text(encoding="utf-8")
base = src.parent
missing, n = [], 0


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
    n += 1
    return f"{attr}={q}data:{mt};base64,{base64.b64encode(f.read_bytes()).decode()}{q}"


html = re.sub(r"\b(src|poster)=(['\"])([^'\"]+)\2", inline, html)
# 相对链接（如指向链路报告的 ../pipeline/index.html）在单文件里打不开，去掉链接只留文字
html = re.sub(r"<a href=(['\"])(?!https?:|#)[^'\"]*\1>(.*?)</a>", r"\2（另见单独文件）", html)
if "<meta charset" not in html:
    html = "<!doctype html><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>" + html
dst.write_text(html, encoding="utf-8")
print(f"wrote {dst}  内嵌 {n} 个文件，{dst.stat().st_size / 1e6:.1f} MB" + (f"；缺 {len(missing)} 个：{missing[:5]}" if missing else ""))
