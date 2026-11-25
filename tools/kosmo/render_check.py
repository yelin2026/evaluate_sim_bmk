"""茶水间资产渲染核对：按 bmk/render_profiles 的档位，用场景自带机位 /World/KosmoBalancedCamera 出 1200×840 静帧，
记录耗时，并和资产包交付的 preview.png（报告交付档 PT 256 SPP）比全图亮度 SSIM、RGB MAE。

    /isaac-sim/python.sh $CODE/tools/kosmo/render_check.py <stage.usda> <out_dir> [--profiles pt,rt2] [--ref preview.png]

stage 可以是资产根目录 scene.usda，也可以是 genie_g2/background.usda（G2 评测实际叠加的外壳）。
通过标准（报告数字，换 GPU / Isaac 6.2 允许少许偏差）：pt 档对 preview.png 亮度 SSIM ≥ 0.95；rt2 档能出图、无大面积色偏。
"""
import argparse
import json
import os
import sys
import time

ap = argparse.ArgumentParser()
ap.add_argument("stage")
ap.add_argument("out_dir")
ap.add_argument("--profiles", default="pt,rt2")
ap.add_argument("--ref", default="")
ap.add_argument("--camera", default="/World/KosmoBalancedCamera")
ap.add_argument("--res", default="1200x840")
args = ap.parse_args()
W, H = (int(v) for v in args.res.split("x"))

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "renderer": "RealTimePathTracing", "width": W, "height": H, "anti_aliasing": 0})

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from PIL import Image  # noqa: E402

sys.path.insert(0, os.environ.get("CODE") or os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
from bmk import render_profiles as RP  # noqa: E402

os.makedirs(args.out_dir, exist_ok=True)
t0 = time.time()
omni.usd.get_context().open_stage(args.stage)
while omni.usd.get_context().get_stage_loading_status()[2] > 0:
    app.update()
stage = omni.usd.get_context().get_stage()
t_open = time.time() - t0
assert stage.GetPrimAtPath(args.camera).IsValid(), f"场景里没有相机 {args.camera}"
pf = [p for p in stage.Traverse() if p.GetTypeName().startswith("ParticleField")]

rp = rep.create.render_product(args.camera, (W, H))
ann = rep.AnnotatorRegistry.get_annotator("rgb")
ann.attach([rp])


def lum(a):
    a = a.astype(np.float64) / 255.0
    return 0.2126 * a[..., 0] + 0.7152 * a[..., 1] + 0.0722 * a[..., 2]


def box(x, r=3):
    c = np.cumsum(np.cumsum(np.pad(x, ((r + 1, r), (r + 1, r)), mode="edge"), 0), 1)
    k = 2 * r + 1
    return (c[k:, k:] - c[:-k, k:] - c[k:, :-k] + c[:-k, :-k]) / (k * k)


def ssim(a, b):
    c1, c2 = 0.01 ** 2, 0.03 ** 2
    ma, mb = box(a), box(b)
    va, vb, cov = box(a * a) - ma * ma, box(b * b) - mb * mb, box(a * b) - ma * mb
    return float(np.mean(((2 * ma * mb + c1) * (2 * cov + c2)) / ((ma * ma + mb * mb + c1) * (va + vb + c2))))


ref = None
if args.ref and os.path.exists(args.ref):
    ref = np.asarray(Image.open(args.ref).convert("RGB").resize((W, H)))

out = {"stage": args.stage, "camera": args.camera, "res": [W, H], "open_s": round(t_open, 2),
       "particlefields": [str(p.GetPath()) for p in pf], "profiles": {}}
for name in [p for p in args.profiles.split(",") if p]:
    RP.apply(name)
    n = RP.frames_to_converge(name)
    t1 = time.time()
    for _ in range(n):
        app.update()
    rep.orchestrator.step(rt_subframes=1, pause_timeline=True)
    img = np.asarray(ann.get_data())[..., :3]
    dt = time.time() - t1
    png = os.path.join(args.out_dir, f"{name}.png")
    Image.fromarray(img).save(png)
    r = {"png": png, "updates": n, "seconds": round(dt, 2), "mean_rgb": [round(float(v), 1) for v in img.reshape(-1, 3).mean(0)]}
    if ref is not None:
        r["ssim_lum_vs_ref"] = round(ssim(lum(img), lum(ref)), 5)
        r["rgb_mae_vs_ref"] = round(float(np.abs(img.astype(float) - ref.astype(float)).mean()), 2)
    # 连续出帧速度（rt2 档评测用）：再跑 30 次 update 计每帧耗时
    t2 = time.time()
    for _ in range(30):
        app.update()
    r["per_update_s"] = round((time.time() - t2) / 30, 3)
    out["profiles"][name] = r
    print("[render_check]", name, json.dumps(r, ensure_ascii=False), flush=True)

json.dump(out, open(os.path.join(args.out_dir, "render_check.json"), "w"), ensure_ascii=False, indent=1)
print("[render_check] done", json.dumps(out, ensure_ascii=False), flush=True)
app.close()
