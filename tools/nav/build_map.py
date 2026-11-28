"""场景 USD → 二维占据栅格（.npz + .json + 预览 .png）。在 geniesim4 容器的 python3 里跑（要 pxr）。

  python3 tools/nav/build_map.py <场景 usd> <输出前缀> [--z-min 0.05] [--z-max 1.9] [--res 0.05]
         [--bounds xmin,ymin,xmax,ymax] [--exclude /World/Objects/xxx ...] [--include ...]

例：
  python3 tools/nav/build_map.py /geniesim_assets/background/sandbox/store/return_juice/background.usda configs/nav/maps/sandbox_store
高度带默认 0.02–1.9 m：G2 底盘离地 0.038 m、头顶 1.79 m，这之间都会碰到；地面和吊灯不算。
"""
import argparse
import json
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))

from navigation.usd_map import DEFAULT_EXCLUDE, grid_from_stage  # noqa: E402


def write_png(grid, path, scale=2, marks=()):
    import numpy as np
    img = grid.to_rgb(scale)
    h = img.shape[0]
    for (x, y, color) in marks:
        ix, iy = grid.world_to_cell(x, y)
        r, c = h - (int(iy) + 1) * scale, int(ix) * scale
        img[max(r - 3, 0):r + 3, max(c - 3, 0):c + 3] = color
    try:
        from PIL import Image
        Image.fromarray(img).save(path)
    except ImportError:
        import zlib, struct
        raw = b"".join(b"\x00" + row.tobytes() for row in img)
        def chunk(t, d):
            return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
        png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", img.shape[1], img.shape[0], 8, 2, 0, 0, 0))
        png += chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b"")
        Path(path).write_bytes(png)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("usd")
    ap.add_argument("out")
    ap.add_argument("--z-min", type=float, default=0.02, help="高度带下沿：底盘离地 0.038 m，5 cm 以下的踢脚 / 底座也要算")
    ap.add_argument("--z-max", type=float, default=1.9)
    ap.add_argument("--res", type=float, default=0.05)
    ap.add_argument("--bounds", default="")
    ap.add_argument("--exclude", nargs="*", default=[])
    ap.add_argument("--include", nargs="*", default=None)
    a = ap.parse_args()
    from pxr import Usd
    t0 = time.time()
    stage = Usd.Stage.Open(a.usd)
    bounds = tuple(float(v) for v in a.bounds.split(",")) if a.bounds else None
    grid, names = grid_from_stage(stage, a.z_min, a.z_max, a.res, bounds=bounds,
                                  exclude=tuple(DEFAULT_EXCLUDE) + tuple(a.exclude), include=a.include)
    grid.meta.update(source=a.usd, built_s=round(time.time() - t0, 1))
    grid.save(a.out)
    Path(a.out + "_prims.txt").write_text("\n".join(names))
    write_png(grid, a.out + ".png")
    print(json.dumps({"out": a.out, "shape": grid.shape, "bounds": grid.bounds, "occupied": float(grid.data.mean()),
                      **grid.meta}, ensure_ascii=False))


if __name__ == "__main__":
    main()
