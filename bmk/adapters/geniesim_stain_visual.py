"""污渍的可见贴片（Genie Sim）：把 bmk/stain.py 的网格画到台面上，被测模型在相机画面里能看到哪里脏、擦到哪儿了。

- 每个脏格子一块扁方片（UsdGeom.Cube，1 cm × 1 cm × 1 mm），贴在台面顶面（spill 部位上沿，与 StainField.top 同一口径）上方，
  建在 /World/bmk_stain/<台面>/c<i>_<j>。颜色按浓度分深 / 中 / 浅三档（StainField.levels，与判定的 DIRTY 口径一致）；
  擦到 ≤ DIRTY 的格子隐藏。格子第一次变脏时才建（干污渍 = 开局那些格子；液体抹出去时再按需建）。
- 每格一个方片（而不是一整张网格）：擦掉 / 变淡只是改这一格的显隐和颜色，不用重写拓扑。
- 只显示：不加 CollisionAPI / RigidBodyAPI，不参与物理和接触，PhysX 射线打不到，不影响 visible 的遮挡判断；
  方片只有 1 mm 高、平铺在台面上，不会挡住立在台面上的商品。
- 颜色按污渍类型：dry 近黑的咖啡色，liquid 紫红；浓度越高越深。
- BMK_STAIN_VISUAL=0 关闭（只留判定）；BMK_STAIN_LIFT 方片离台面多高（默认 0.001 m）。
"""
from __future__ import annotations

import os
from typing import Dict, Tuple

ROOT = "/World/bmk_stain"
LIFT_M = 0.001
THICK_M = 0.001
# 深 / 中 / 浅（线性色）。要和台面拉开反差：2026-11-24 实测褐色 (0.22, 0.12, 0.05) 在货架木纹层板上相机里几乎看不出来，
# 所以干污渍用近黑的咖啡色，液体用紫红（葡萄汁 / 红酒），浅档也要比木色深
COLORS = {
    "dry": [(0.02, 0.012, 0.006), (0.05, 0.03, 0.015), (0.10, 0.06, 0.03)],
    "liquid": [(0.25, 0.0, 0.06), (0.40, 0.03, 0.12), (0.55, 0.12, 0.25)],
}


def cell_states(levels) -> Dict[Tuple[int, int], int]:
    """levels()（每档一组格子）→ {格子: 档}。"""
    return {c: k for k, cells in enumerate(levels) for c in cells}


def diff(shown: Dict[Tuple[int, int], int], now: Dict[Tuple[int, int], int]):
    """要改的格子：{格子: 新档或 None（隐藏）}。"""
    out = {c: k for c, k in now.items() if shown.get(c) != k}
    out.update({c: None for c in shown if c not in now})
    return out


class StainVisual:
    def __init__(self, tracker, stage=None):
        self.t = tracker
        self.stage = stage
        self.root = f"{ROOT}/{tracker.surface}".replace(".", "_")
        self.z = None
        self.prims: Dict[Tuple[int, int], object] = {}
        self.shown: Dict[Tuple[int, int], int] = {}

    def setup(self):
        from pxr import UsdGeom
        if self.stage is None:
            from isaacsim.core.utils.stage import get_current_stage
            self.stage = get_current_stage()
        f = self.t.field
        self.z = f.top + float(os.environ.get("BMK_STAIN_LIFT", LIFT_M)) + THICK_M / 2
        UsdGeom.Xform.Define(self.stage, ROOT)
        UsdGeom.Xform.Define(self.stage, self.root)
        self.colors = COLORS.get(f.kind, COLORS["dry"])
        self.update()

    def _cube(self, i, j):
        from pxr import Gf, UsdGeom
        x0, y0, x1, y1 = self.t.field.cell_rect(i, j)
        c = UsdGeom.Cube.Define(self.stage, f"{self.root}/c{i}_{j}")
        c.CreateSizeAttr(1.0)
        api = UsdGeom.XformCommonAPI(c)
        api.SetTranslate(Gf.Vec3d((x0 + x1) / 2, (y0 + y1) / 2, self.z))
        api.SetScale(Gf.Vec3f(x1 - x0, y1 - y0, THICK_M))
        return c

    def update(self) -> Dict[str, int]:
        """按当前网格改变了的格子（新建 / 换色 / 隐藏）；返回各档格子数（写进 result 便于核对）。"""
        from pxr import Gf, UsdGeom
        lv = self.t.field.levels()
        now = cell_states(lv)
        for cell, k in diff(self.shown, now).items():
            c = self.prims.get(cell)
            if k is None:
                if c is not None:
                    UsdGeom.Imageable(c).MakeInvisible()
                continue
            if c is None:
                c = self.prims[cell] = self._cube(*cell)
            elif cell not in self.shown:
                UsdGeom.Imageable(c).MakeVisible()
            c.GetDisplayColorAttr().Set([Gf.Vec3f(*self.colors[k])])
        self.shown = now
        return {f"level{k}": len(cells) for k, cells in enumerate(lv)}
