"""液体判定（倒水 / 端水）：PBD 粒子流体的判定信号和谓词，导入时注册进 predicates.PREDICATES（同 kosmo_predicates.py）。

来源：generative-sim-bmk（create_bmk）的液体 BMK（模板 pour / liq_carry，2026-11-30 起）原来把这部分放在生成器里
（bmkgen/fluid.py、bmkgen/bmk_ext.py），评测包离开生成器就判不了；2026-12-05 收进评测仓库，生成器只负责写绑定。

绑定 $geo.fluid（生成器 s6 写进 manifest 的 bindings.geo.fluid，评测原样传进 BMK_BINDINGS）：
  particles  粒子 PointInstancer 的 prim 路径（genie 场景里 /Workspace/Fluid/liquid/entity/Particles）
  count      开局粒子数（比例的分母）
  src / dst  盛水容器 / 接水容器的物体名（dst 可为 null：端水任务只有盛水容器）
  src_env    盛水容器局部系里的竖直圆柱 {c: [x, y], r, z0, z1}：在里面算"还在容器里"
  dst_cav    接水容器局部系里的竖直圆柱（内腔，半径 = 杯口内半径）：在里面算"倒进去了"
  dst_r_out  接水容器外形半径（只用于洒出位置的诊断量）

判定信号（WorldState.coverage，每个判定帧读一次粒子位置，序列化进 states.jsonl，离线重判同值）：
  fluid.in_dst   在接水容器内腔里的比例          fluid.in_src  还在盛水容器里的比例（不含已算进 in_dst 的）
  fluid.spilled  两处都不在的比例                fluid.total   当前粒子数 / 开局粒子数
  诊断（不进判定）：fluid.spill_at_src / spill_at_dst / spill_low，fluid.dbg_spill_near / far / r_med / air / dz_med
  （洒出的水在接水容器靠盛水容器一侧 / 另一侧、离轴中位距离、仍在杯口以上、相对内腔底的中位高度）

录制（回放视频用）：判定钩子开回合时调用 FluidSignals.record_to(输出目录)，粒子位置按 BMK_FLUID_REC_HZ（缺省 5）抽帧、
最多 BMK_FLUID_REC_N（缺省 2000）个，写 fluid_particles.json / .bin（FluidRecorder）。

| 谓词 | 含义 |
|---|---|
| fluid_ge {key, min} | coverage["fluid.<key>"] ≥ min；信号缺失一律 False（不会悄悄判成功） |
| fluid_le {key, max} | coverage["fluid.<key>"] ≤ max；信号缺失一律 False |
| fluid_frac {key} | 取值（指标用），缺失为 NaN |
| cloth_ge / cloth_le / cloth_frac | 同上，读 coverage["cloth.<key>"]（布料信号由仿真侧另行写入；没有时一律 False / NaN） |
"""
from __future__ import annotations

import json
import math
import os
from typing import Dict, Optional

DIAG_PAD_M = 0.03          # 洒出位置诊断：盛水 / 接水容器的范围各向外放宽这么多


# ---------------------------------------------------------------------------- 绑定
def geo_from_bindings(bindings) -> Optional[dict]:
    """BMK_BINDINGS（dict 或 JSON 字符串）里的 geo.fluid；没有时 None"""
    if isinstance(bindings, str):
        try:
            bindings = json.loads(bindings or "{}")
        except ValueError:
            return None
    geo = ((bindings or {}).get("geo") or {}).get("fluid") if isinstance(bindings, dict) else None
    if not geo or not geo.get("particles") or not geo.get("src") or not geo.get("src_env"):
        return None
    return geo


# ---------------------------------------------------------------------------- 测量（纯 numpy，可单测）
def _inv_rotate(q, P):
    """世界系偏移 P (N, 3) 转到四元数 q = (w, x, y, z) 的局部系"""
    import numpy as np
    w, x, y, z = q
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                  [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                  [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    return P @ R


def inside_cyl(P, pos, quat, region: dict):
    """世界系点 P (N, 3) 是否落在位姿 pos / quat 的局部系竖直圆柱 {c, r, z0, z1} 里"""
    import numpy as np
    L = _inv_rotate(quat, np.asarray(P, float) - np.asarray(pos, float))
    c = region["c"]
    return (np.hypot(L[:, 0] - c[0], L[:, 1] - c[1]) <= region["r"]) & (L[:, 2] >= region["z0"]) & (L[:, 2] <= region["z1"])


def measure(P, geo: dict, objects: Dict[str, tuple]) -> Dict[str, float]:
    """粒子位置 P → coverage 里的 fluid.* 比例；objects = {物体名: (pos, quat)}"""
    import numpy as np
    n0 = max(1, int(geo.get("count") or len(P)))
    P = np.asarray(P, float).reshape(-1, 3)
    dst = geo.get("dst")
    ind = inside_cyl(P, *objects[dst], geo["dst_cav"]) if dst in objects and geo.get("dst_cav") else np.zeros(len(P), bool)
    ins = inside_cyl(P, *objects[geo["src"]], geo["src_env"]) if geo["src"] in objects else np.zeros(len(P), bool)
    ins &= ~ind
    sp = ~ind & ~ins
    out = {"fluid.in_dst": round(float(ind.sum()) / n0, 4), "fluid.in_src": round(float(ins.sum()) / n0, 4),
           "fluid.spilled": round(float(sp.sum()) / n0, 4), "fluid.total": round(len(P) / n0, 4)}
    if geo["src"] in objects:
        e = dict(geo["src_env"], r=geo["src_env"]["r"] + DIAG_PAD_M, z0=geo["src_env"]["z0"] - 0.2,
                 z1=geo["src_env"]["z1"] + DIAG_PAD_M)
        out["fluid.spill_at_src"] = round(float((sp & inside_cyl(P, *objects[geo["src"]], e)).sum()) / n0, 4)
    if dst in objects and geo.get("dst_cav"):
        d = geo["dst_cav"]
        e = dict(d, r=geo.get("dst_r_out", d["r"] + 0.04) + DIAG_PAD_M, z0=d["z0"] - 0.05, z1=d["z1"] + 0.05)
        out["fluid.spill_at_dst"] = round(float((sp & inside_cyl(P, *objects[dst], e)).sum()) / n0, 4)
        out["fluid.spill_low"] = round(float((sp & (P[:, 2] < objects[dst][0][2] + 0.01)).sum()) / n0, 4)
        if geo["src"] in objects and sp.any():
            c0, s0 = np.asarray(objects[dst][0], float), np.asarray(objects[geo["src"]][0], float)
            u = (s0 - c0)[:2]
            u = u / (np.linalg.norm(u) or 1.0)
            Q = P[sp, :2] - c0[:2]
            near = (Q @ u) > 0
            out["fluid.dbg_spill_near"] = round(float(near.sum()) / n0, 4)
            out["fluid.dbg_spill_far"] = round(float((~near).sum()) / n0, 4)
            out["fluid.dbg_spill_r_med"] = round(float(np.median(np.hypot(Q[:, 0], Q[:, 1]))), 4)
            out["fluid.dbg_spill_air"] = round(float((P[sp, 2] > c0[2] + d["z1"]).sum()) / n0, 4)
            out["fluid.dbg_spill_dz_med"] = round(float(np.median(P[sp, 2] - c0[2])) - d["z0"], 4)
    return out


# ---------------------------------------------------------------------------- 粒子录制（回放视频用，12-05）
REC_HZ = float(os.environ.get("BMK_FLUID_REC_HZ", "5"))      # 0 = 不录
REC_N = int(os.environ.get("BMK_FLUID_REC_N", "2000"))       # 最多录这么多个粒子（等间隔抽）
REC_FORMAT = "bmk-fluid-rec/1"


class FluidRecorder:
    """把粒子位置按 REC_HZ 抽帧、最多 REC_N 个粒子，边跑边追加写进回合输出目录（回合被强杀也留得下）：
    fluid_particles.json  头：粒子 prim、总数、抽样步长、原点（开局抽样粒子的重心）、频率、记录格式
    fluid_particles.bin   每条记录 = float32 仿真时间 t + n × 3 个 float16（位置 − 原点，米）
    回放（generative-sim-bmk bmkgen/render_replay.py）按时间取最近一条摆回粒子，视频里才看得到水。"""

    def __init__(self, out_dir, geo: dict):
        from pathlib import Path
        self.dir, self.geo = Path(out_dir), geo
        self.f = self.idx = self.origin = self.last = None

    def add(self, t: float, P) -> None:
        import numpy as np
        if REC_HZ <= 0 or (self.last is not None and t - self.last < 1.0 / REC_HZ - 1e-6):
            return
        if self.f is None:
            n = len(P)
            step = max(1, int(math.ceil(n / max(1, REC_N))))
            self.idx = np.arange(0, n, step)
            self.origin = P[self.idx].mean(0)
            (self.dir / "fluid_particles.json").write_text(json.dumps({
                "format": REC_FORMAT, "particles": self.geo["particles"], "count": int(n), "n": int(len(self.idx)),
                "stride": step, "origin": [float(x) for x in self.origin], "rate_hz": REC_HZ,
                "record": "float32 t + n*3 float16 (position - origin, m)"}, ensure_ascii=False), encoding="utf-8")
            self.f = open(self.dir / "fluid_particles.bin", "ab")
        if len(P) <= self.idx[-1]:
            return                                     # 粒子数变了（不该发生）：不录这一帧
        self.f.write(np.float32(t).tobytes() + (P[self.idx] - self.origin).astype(np.float16).tobytes())
        self.f.flush()
        self.last = t

    def close(self) -> None:
        if self.f:
            self.f.close()
            self.f = None


# ---------------------------------------------------------------------------- 仿真侧读数（判定钩子，物理线程）
class FluidSignals:
    """每个判定帧读一次粒子位置，写 s.coverage 的 fluid.*；SignalReader 在绑定带 geo.fluid 时建一个"""

    def __init__(self, geo: dict):
        self.geo = geo
        self.attr = None
        self.rec: Optional[FluidRecorder] = None

    def record_to(self, out_dir) -> None:
        """判定钩子在回合开始时给出输出目录：之后按 REC_HZ 录粒子（FluidRecorder）"""
        if self.rec:
            self.rec.close()
        self.rec = FluidRecorder(out_dir, self.geo) if REC_HZ > 0 else None

    @classmethod
    def from_env(cls) -> Optional["FluidSignals"]:
        geo = geo_from_bindings(os.environ.get("BMK_BINDINGS"))
        return cls(geo) if geo else None

    def augment(self, s) -> None:
        """出错时抛出（调用方记进 errors；之后各帧没有 fluid.* → 流体谓词一律 False）"""
        import numpy as np
        if self.attr is None:
            from isaacsim.core.utils.stage import get_current_stage
            from pxr import UsdGeom
            prim = get_current_stage().GetPrimAtPath(self.geo["particles"])
            if not prim or not prim.IsValid():
                raise KeyError(f"没有粒子 prim {self.geo['particles']}")
            self.attr = UsdGeom.PointInstancer(prim).GetPositionsAttr()
        P = np.array(self.attr.Get(), float)
        objs = {k: (o.pos, o.quat) for k, o in s.objects.items() if k in (self.geo["src"], self.geo.get("dst"))}
        s.coverage.update(measure(P, self.geo, objs))
        if self.rec is not None:
            self.rec.add(float(s.t), P)


# ---------------------------------------------------------------------------- 谓词
def _get(ctx, ns: str, key):
    v = ctx.now.coverage.get(f"{ns}.{ctx.resolve(key) if isinstance(key, str) else key}")
    return None if v is None else float(v)


def fluid_ge(ctx, key: str, min: float) -> bool:  # noqa: A002 - 判定卡里的参数名
    v = _get(ctx, "fluid", key)
    return v is not None and v >= float(min)


def fluid_le(ctx, key: str, max: float) -> bool:  # noqa: A002
    v = _get(ctx, "fluid", key)
    return v is not None and v <= float(max)


def fluid_frac(ctx, key: str) -> float:
    v = _get(ctx, "fluid", key)
    return math.nan if v is None else v


def cloth_ge(ctx, key: str, min: float) -> bool:  # noqa: A002
    v = _get(ctx, "cloth", key)
    return v is not None and v >= float(min)


def cloth_le(ctx, key: str, max: float) -> bool:  # noqa: A002
    v = _get(ctx, "cloth", key)
    return v is not None and v <= float(max)


def cloth_frac(ctx, key: str) -> float:
    v = _get(ctx, "cloth", key)
    return math.nan if v is None else v


FLUID_PREDICATES = {"fluid_ge": fluid_ge, "fluid_le": fluid_le, "fluid_frac": fluid_frac,
                    "cloth_ge": cloth_ge, "cloth_le": cloth_le, "cloth_frac": cloth_frac}


def register(predicates: dict) -> None:
    clash = {k for k, f in FLUID_PREDICATES.items() if k in predicates and predicates[k] is not f}
    if clash:
        raise RuntimeError(f"流体谓词与已有谓词重名：{sorted(clash)}")
    predicates.update(FLUID_PREDICATES)
