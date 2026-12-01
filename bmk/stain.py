"""污渍覆盖（DEX.WIPE 的 coverage）：Genie Sim 没有污渍粒子，用台面网格近似，和仿真器无关。

- 网格：契约里台面的 surround 部位（包住 spill）按 1 cm 一格铺开；没标 surround 时取 spill 外扩 5 cm。
- 开局污渍：spill 区域里按难度档 region 摆形状（small_square：中间一半见方；large_square：整块；l_shape：去掉一个角的四分之一），
  浓度 1.0。stain 档：dry（干）/ liquid（液体，会被抹开）。
- 擦：工具（$tool）底面在台面顶面上下 1 cm 内、且这一帧水平移动 ≥ 2 mm 时，工具脚印下的格子按比例清掉
  （每擦过一遍：干的留 8%，一遍就擦掉；液体留 50%，要擦几遍）。液体擦掉的 30% 被抹布带着，在脚印下留一层膜（带着的平均浓度 × 0.6），
  抹布每帧吸掉 10%：刚从污渍区拖出来时膜最浓，拖出区域会留下痕迹（smeared_out）；液体要多擦几遍。光压着不动不算擦。
- 残留比例：区域内浓度 > 0.1 的格子占比。spill 用 spill 区域；surround 用 surround 里去掉 spill 的那一圈。
写进 WorldState.coverage["<台面>.spill"] / ["<台面>.surround"]。

建不建污渍场、工具和台面是谁：看判定卡本身（infer_stain）——覆盖率谓词（coverage_le / residue）的 region 指向
"<实例>.spill|surround" 就建，台面取这个实例，工具取卡里 holding / force_limit 的对象；绑定叫什么名字都行。
卡用了污渍区域却推不出台面 / 工具时抛 StainBindingError（钩子记进 errors 并大声打日志），不再静默不建。

画面：适配层按 levels() 给台面铺可见贴片（Genie Sim 见 adapters/geniesim_stain_visual.py），浓度分深 / 中 / 浅三档，
残留 ≤ DIRTY 的格子不显示，所以被测模型在相机里看到的“脏”与判定口径一致。
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

from .contract import AssetContract
from .state import AABB, WorldState

CELL = 0.01
KEEP = {"dry": 0.08, "liquid": 0.50}    # 每擦过一遍留下的比例（一帧内同一格只算一遍）
PICKUP = {"dry": 0.0, "liquid": 0.3}     # 清掉的部分有多少被工具带着走（其余被吸掉）
FILM = 0.6                               # 湿抹布在脚印下留下的膜：带着的平均浓度 × FILM
ABSORB = 0.10                            # 每帧被抹布吸掉（不再抹出来）的比例
CONTACT_H = 0.01
MIN_MOVE = 0.002
DIRTY = 0.1
LEVELS = (0.6, 0.3, DIRTY)              # 显示分档：深（> 0.6）/ 中（> 0.3）/ 浅（> DIRTY）


class StainField:
    def __init__(self, spill: AABB, surround: Optional[AABB], shape: str = "large_square", kind: str = "dry"):
        self.spill = spill
        self.surround = surround or AABB((spill.lo[0] - 0.05, spill.lo[1] - 0.05, spill.lo[2]),
                                         (spill.hi[0] + 0.05, spill.hi[1] + 0.05, spill.hi[2]))
        self.top = spill.hi[2]
        self.kind = kind if kind in KEEP else "dry"
        lo, hi = self.surround.lo, self.surround.hi
        self.x0, self.y0 = lo[0], lo[1]
        self.nx = max(1, int(round((hi[0] - lo[0]) / CELL)))
        self.ny = max(1, int(round((hi[1] - lo[1]) / CELL)))
        self.g = [[0.0] * self.ny for _ in range(self.nx)]
        self.in_spill = [[False] * self.ny for _ in range(self.nx)]
        sx0, sy0, sx1, sy1 = spill.lo[0], spill.lo[1], spill.hi[0], spill.hi[1]
        cx, cy = (sx0 + sx1) / 2, (sy0 + sy1) / 2
        for i in range(self.nx):
            for j in range(self.ny):
                x, y = self._center(i, j)
                inside = sx0 <= x <= sx1 and sy0 <= y <= sy1
                self.in_spill[i][j] = inside
                if not inside:
                    continue
                if shape == "small_square":
                    dirty = abs(x - cx) <= (sx1 - sx0) / 4 and abs(y - cy) <= (sy1 - sy0) / 4
                elif shape == "l_shape":
                    dirty = not (x > cx and y > cy)
                else:
                    dirty = True
                self.g[i][j] = 1.0 if dirty else 0.0
        self.load = 0.0                      # 工具带着的污渍量（格 × 浓度）
        self.prev_xy: Optional[Tuple[float, float]] = None
        self.prev_contact = False
        self.wiped_frames = 0

    def _center(self, i, j):
        return self.x0 + (i + 0.5) * CELL, self.y0 + (j + 0.5) * CELL

    def _cells(self, box: AABB) -> List[Tuple[int, int]]:
        i0 = max(0, int(math.floor((box.lo[0] - self.x0) / CELL)))
        i1 = min(self.nx - 1, int(math.floor((box.hi[0] - self.x0) / CELL)))
        j0 = max(0, int(math.floor((box.lo[1] - self.y0) / CELL)))
        j1 = min(self.ny - 1, int(math.floor((box.hi[1] - self.y0) / CELL)))
        return [(i, j) for i in range(i0, i1 + 1) for j in range(j0, j1 + 1)]

    def wipe(self, tool: AABB) -> bool:
        """工具这一帧的包围盒；贴着台面且在移动时擦。返回这一帧是否擦了。"""
        xy = ((tool.lo[0] + tool.hi[0]) / 2, (tool.lo[1] + tool.hi[1]) / 2)
        prev, was_on = self.prev_xy, self.prev_contact
        on = self.top - 0.03 <= tool.lo[2] <= self.top + CONTACT_H
        self.prev_xy, self.prev_contact = xy, on
        # 上一帧也贴着台面、这一帧移动了才算擦（刚落到台面那一帧不算从悬空的位置扫过来）
        if not (on and was_on) or math.dist(xy, prev) < MIN_MOVE:
            return False
        # 两帧之间扫过的整段都算擦到：按 ≤ 1 cm 一步插脚印（20 Hz 采样、擦得快时一帧能走好几厘米）
        n = max(1, int(math.ceil(math.dist(xy, prev) / CELL)))
        hx, hy = (tool.hi[0] - tool.lo[0]) / 2, (tool.hi[1] - tool.lo[1]) / 2
        seen = set()
        for k in range(1, n + 1):
            u = k / n
            cx, cy = prev[0] + (xy[0] - prev[0]) * u, prev[1] + (xy[1] - prev[1]) * u
            seen.update(self._cells(AABB((cx - hx, cy - hy, tool.lo[2]), (cx + hx, cy + hy, tool.hi[2]))))
        cells = sorted(seen)
        if not cells:
            return False
        keep = KEEP[self.kind]
        for i, j in cells:
            removed = self.g[i][j] * (1 - keep)
            self.g[i][j] -= removed
            self.load += removed * PICKUP[self.kind]
        # 液体：抹布带着的污渍在脚印下留一层膜（平均浓度 × FILM），抹布每帧吸掉 ABSORB；
        # 刚从污渍区拖出来时膜最浓，所以拖出区域会留下几厘米痕迹，在已擦干净的地方多擦几下膜就没了
        if self.load > 1e-9:
            film = min(1.0, self.load / len(cells)) * FILM
            for i, j in cells:
                self.g[i][j] = max(self.g[i][j], film)
            self.load *= 1 - ABSORB
        self.wiped_frames += 1
        return True

    def levels(self, bounds=LEVELS):
        """显示用：按浓度把格子分档，返回 [[(i, j), …] 每档一组]，档 k 是 (bounds[k], bounds[k-1]] 区间（bounds 降序）。
        低于最后一个界的格子（≤ DIRTY，判定也算干净）不在任何一档里。只读，不改状态。"""
        out = [[] for _ in bounds]
        for i in range(self.nx):
            for j in range(self.ny):
                v = self.g[i][j]
                for k, b in enumerate(bounds):
                    if v > b:
                        out[k].append((i, j))
                        break
        return out

    def cell_rect(self, i, j):
        """格子在台面上的矩形 (x0, y0, x1, y1)，世界坐标。"""
        return (self.x0 + i * CELL, self.y0 + j * CELL, self.x0 + (i + 1) * CELL, self.y0 + (j + 1) * CELL)

    def ratio(self, which: str) -> float:
        cells = [(i, j) for i in range(self.nx) for j in range(self.ny)
                 if (self.in_spill[i][j] if which == "spill" else not self.in_spill[i][j])]
        if not cells:
            return 0.0
        return sum(1 for i, j in cells if self.g[i][j] > DIRTY) / len(cells)


# ======================= 从判定卡推出工具和台面 =======================
COVERAGE_PREDS = ("coverage_le", "residue")      # 读 WorldState.coverage 的谓词（参数 region）
STAIN_PARTS = ("spill", "surround")              # 污渍场写的区域
TOOL_PREDS = ("holding", "force_limit")          # 参数 obj 是擦拭工具的候选（拿着它 / 限它的力）
WIPE_CATEGORIES = {"cloth", "tissue", "sponge", "towel", "rag", "wipe", "mop", "brush"}


class StainBindingError(ValueError):
    """判定卡用了污渍覆盖率，但推不出（或推出多个）台面 / 工具：加载阶段报错，不让覆盖率谓词静默恒为假。"""


def _ref(v, b: dict):
    """"$x" / "$x.part" 按绑定 b 换成具体值；字面值原样返回；未绑定的参数返回 None。"""
    if isinstance(v, list):
        return [_ref(x, b) for x in v]
    if not (isinstance(v, str) and v.startswith("$")):
        return v
    head, _, part = v[1:].partition(".")
    base = b.get(head)
    if isinstance(base, dict):               # $difficulty.stain
        return base.get(part) if part else base
    if base is None or isinstance(base, list):
        return None if part else base
    return f"{base}.{part}" if part else base


def _walk(node, b: dict, out: dict) -> None:
    """在表达式 / init / violations 里找覆盖率区域和工具候选（按绑定 b 解析成实例 id）。"""
    if isinstance(node, list):
        for x in node:
            _walk(x, b, out)
        return
    if not isinstance(node, dict):
        return
    for k, v in node.items():
        if isinstance(v, dict):
            if k in COVERAGE_PREDS and "region" in v:
                r = _ref(v["region"], b)
                if r is not None:
                    out["regions"].setdefault(r, None)
            elif k in TOOL_PREDS and "obj" in v:
                o = _ref(v["obj"], b)
                if isinstance(o, str):
                    out["tools"].setdefault(o.split(".", 1)[0], None)
        _walk(v, b, out)


def _scan_atom(spec: dict, b: dict, out: dict) -> None:
    for key in ("init", "success", "violations"):
        _walk(spec.get(key), b, out)
    for key in ("failure_tags", "metrics", "fail_fast"):
        for item in (spec.get(key) or {}).values():
            _walk(item.get("when") if key == "failure_tags" else item, b, out)


def _scan(spec: dict, bindings: dict, out: dict) -> None:
    from .composite import atom_spec, expand_steps, is_composite
    if not is_composite(spec):
        _scan_atom(spec, bindings, out)
        return
    for key in ("init", "goal", "violations"):
        _walk(spec.get(key), bindings, out)
    for tag in (spec.get("failure_tags") or {}).values():
        _walk(tag.get("when"), bindings, out)
    for st in expand_steps(spec, bindings):
        if st.get("keep"):
            _walk(st["keep"], {k: _ref(v, bindings) for k, v in st["keep_ns"].items()}, out)
        if st["kind"] == "expr":
            _walk(st["expr"], {k: _ref(v, bindings) for k, v in st["ns"].items()}, out)
            continue
        sb = {k: _ref(v, bindings) for k, v in st["with"].items() if k != "difficulty"}
        sb["difficulty"] = bindings.get("difficulty") or {}
        for aid in st["atoms"]:
            _scan_atom(atom_spec(aid), sb, out)


def infer_stain(spec: dict, bindings: dict, contract: AssetContract) -> Tuple[Optional[Tuple[str, str]], List[str]]:
    """看判定卡里谁用了覆盖率谓词，推出 (工具, 台面)，不依赖绑定叫什么名字。

    台面 = 覆盖率谓词 region "<实例>.spill|surround" 里的实例（卡里写 $参数.spill 或字面 id.spill 都行）；
    工具 = 卡里 holding / force_limit 的 obj（多个时取契约类别是抹布 / 海绵这类的；还不唯一时取绑定名叫 tool 的）。
    返回 ((tool, surface) 或 None, 警告)；卡没用污渍区域时返回 None。推不出来 / 有歧义时抛 StainBindingError。"""
    bindings = bindings or {}
    out = {"regions": {}, "tools": {}}
    _scan(spec, bindings, out)
    warns, surfaces = [], []
    for r in out["regions"]:
        inst, _, part = str(r).partition(".")
        if part in STAIN_PARTS:
            if inst not in surfaces:
                surfaces.append(inst)
        else:
            warns.append(f"覆盖率区域 {r} 不是污渍区（{'/'.join(STAIN_PARTS)}），没有适配层写这个值，相关谓词恒按残留 1.0 算")
    if not surfaces:
        return None, warns
    sid = spec.get("id", "?")
    if len(surfaces) > 1:
        raise StainBindingError(f"{sid}: 覆盖率谓词用到多个台面 {surfaces}，污渍场只支持一个")
    surface = surfaces[0]
    inst = contract.instances.get(surface)
    if inst is None:
        raise StainBindingError(f"{sid}: 覆盖率区域的台面 {surface} 不在资产契约里（检查绑定 / 卡里的实例 id）")
    if "spill" not in inst.parts:
        raise StainBindingError(f"{sid}: 台面 {surface} 在资产契约里没标 spill 部位，污渍场建不起来")
    cands = [t for t in out["tools"] if t != surface]
    if len(cands) > 1:
        wipe = [t for t in cands if t in contract.instances and contract.instances[t].category in WIPE_CATEGORIES]
        cands = wipe or cands
    if len(cands) > 1 and bindings.get("tool") in cands:
        cands = [bindings["tool"]]
    if not cands and isinstance(bindings.get("tool"), str):
        cands = [bindings["tool"]]          # 旧卡：只绑定了 tool，卡里没有 holding / force_limit
    if not cands:
        raise StainBindingError(f"{sid}: 覆盖率谓词用了 {surface} 的污渍区，但推不出擦拭工具"
                                f"（卡里要有 holding / force_limit 指向工具，或绑定名叫 tool）")
    if len(cands) > 1:
        raise StainBindingError(f"{sid}: 擦拭工具有歧义 {cands}（都不是 {sorted(WIPE_CATEGORIES)} 类别）；"
                                f"把工具绑定名改成 tool 或在契约里标对类别")
    return (cands[0], surface), warns


class StainTracker:
    """钩子用：按判定卡推出的工具 / 台面建污渍场（infer_stain），每帧更新 coverage。"""

    def __init__(self, contract: AssetContract, bindings: dict, tool: Optional[str] = None,
                 surface: Optional[str] = None):
        self.c = contract
        self.surface = surface or bindings.get("surface")
        self.tool = tool or bindings.get("tool")
        diff = bindings.get("difficulty") or {}
        self.shape = diff.get("region", "large_square")
        self.kind = diff.get("stain", "dry")
        self.field: Optional[StainField] = None
        self.warnings: List[str] = []

    @classmethod
    def from_spec(cls, spec: dict, bindings: dict, contract: AssetContract) -> Tuple[Optional["StainTracker"], List[str]]:
        """有判定卡时用这个：卡里用了污渍区域就建，否则 None；推不出来抛 StainBindingError。"""
        got, warns = infer_stain(spec, bindings, contract)
        if got is None:
            return None, warns
        tr = cls(contract, bindings or {}, tool=got[0], surface=got[1])
        tr.warnings = warns
        return tr, warns

    @classmethod
    def maybe(cls, contract, bindings, spec: Optional[dict] = None) -> Optional["StainTracker"]:
        """有 spec 时等于 from_spec（会抛 StainBindingError）；没有 spec 时按旧规则认绑定名 tool / surface。"""
        if spec is not None:
            return cls.from_spec(spec, bindings, contract)[0]
        sf = (bindings or {}).get("surface")
        if not sf or not bindings.get("tool"):
            return None
        inst = contract.instances.get(sf)
        return cls(contract, bindings) if inst and "spill" in inst.parts else None

    def update(self, s: WorldState) -> None:
        if self.field is None:
            spill = self.c.zone_box(f"{self.surface}.spill", s.objects)
            if spill is None:
                return
            sur = self.c.zone_box(f"{self.surface}.surround", s.objects) if "surround" in self.c.instances[self.surface].parts else None
            self.field = StainField(spill, sur, self.shape, self.kind)
        t = s.objects.get(self.tool)
        if t is not None:
            self.field.wipe(t.aabb)
        s.coverage[f"{self.surface}.spill"] = round(self.field.ratio("spill"), 4)
        s.coverage[f"{self.surface}.surround"] = round(self.field.ratio("surround"), 4)
