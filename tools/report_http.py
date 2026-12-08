"""只监听本机的报告浏览服务（经 ssh 隧道看报告用）。
  python3 tools/report_http.py <端口> <报告根目录>

- 文本类文件一律带 charset=utf-8（防中文乱码），HTML 不缓存（报告重生成后刷新即见）。
- 文本类（html / json / css / js / svg）浏览器支持就 gzip 压缩再发（12-08：隧道约 10 KB/s，470 KB 的诊断页要 40 多秒，
  用户只看到加载到 7.4 节；压缩后约为原来的十分之一）。
- 视频等大文件支持 Range（分段请求）：点播放边下边播、可以拖进度条；页面里视频是 preload='none'，不点不下载。
"""
import functools
import gzip
import http.server
import io
import os
import re
import sys

TEXT = (".html", ".json", ".jsonl", ".txt", ".md", ".css", ".js", ".svg")


class H(http.server.SimpleHTTPRequestHandler):
    extensions_map = {**http.server.SimpleHTTPRequestHandler.extensions_map,
                      ".html": "text/html; charset=utf-8", ".json": "application/json; charset=utf-8",
                      ".jsonl": "text/plain; charset=utf-8", ".txt": "text/plain; charset=utf-8",
                      ".md": "text/plain; charset=utf-8", ".css": "text/css; charset=utf-8",
                      ".js": "text/javascript; charset=utf-8", ".svg": "image/svg+xml; charset=utf-8",
                      ".mp4": "video/mp4", ".webm": "video/webm"}

    def log_message(self, *a):
        pass

    def send_head(self):
        path = self.translate_path(self.path)
        if os.path.isdir(path):
            return super().send_head()
        if not os.path.isfile(path):
            self.send_error(404, "File not found")
            return None
        ctype = self.guess_type(path)
        size = os.path.getsize(path)
        low = path.lower()
        # 文本：整份 gzip
        if low.endswith(TEXT) and "gzip" in (self.headers.get("Accept-Encoding") or ""):
            with open(path, "rb") as f:
                data = gzip.compress(f.read(), 6)
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Encoding", "gzip")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Vary", "Accept-Encoding")
            if low.endswith(".html"):
                self.send_header("Cache-Control", "no-store")
            self.end_headers()
            return io.BytesIO(data)
        # 其他：支持 Range
        rng = re.match(r"bytes=(\d*)-(\d*)$", self.headers.get("Range") or "")
        f = open(path, "rb")
        if rng and size:
            a, b = rng.groups()
            start = int(a) if a else max(0, size - int(b or 0))
            end = min(size - 1, int(b)) if (a and b) else size - 1
            if start >= size or start > end:
                f.close()
                self.send_response(416)
                self.send_header("Content-Range", f"bytes */{size}")
                self.end_headers()
                return None
            f.seek(start)
            self.send_response(206)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
            self.send_header("Content-Length", str(end - start + 1))
            self.send_header("Accept-Ranges", "bytes")
            self.end_headers()
            return io.BytesIO(f.read(end - start + 1)) if end - start < 64 << 20 else _Limited(f, end - start + 1)
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(size))
        self.send_header("Accept-Ranges", "bytes")
        if low.endswith(".html"):
            self.send_header("Cache-Control", "no-store")
        self.end_headers()
        return f


class _Limited:
    def __init__(self, f, n):
        self.f, self.n = f, n

    def read(self, k=-1):
        if self.n <= 0:
            return b""
        b = self.f.read(self.n if k < 0 else min(k, self.n))
        self.n -= len(b)
        return b

    def close(self):
        self.f.close()


if __name__ == "__main__":
    port, root = int(sys.argv[1]), sys.argv[2]
    http.server.ThreadingHTTPServer(("127.0.0.1", port), functools.partial(H, directory=root)).serve_forever()
