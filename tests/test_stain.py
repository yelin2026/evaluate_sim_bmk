"""污渍覆盖（bmk/stain.py）。"""
from bmk.contract import AssetContract
from bmk.stain import StainField, StainTracker
from bmk.state import AABB, ObjState, WorldState

SPILL = AABB((0.0, 0.0, 0.88), (0.20, 0.20, 0.90))


def _tool(x, y, z=0.902, w=0.06):
    return AABB((x - w / 2, y - w / 2, z), (x + w / 2, y + w / 2, z + 0.03))


def test_dry_wipe_raster_cleans():
    f = StainField(SPILL, None, "large_square", "dry")
    assert f.ratio("spill") == 1.0 and f.ratio("surround") == 0.0
    for y in [0.03, 0.08, 0.13, 0.18]:          # 蛇形擦四趟，每趟来回两遍
        for rep in range(2):
            for k in range(41):
                f.wipe(_tool(0.2 * k / 40 if rep == 0 else 0.2 * (40 - k) / 40, y))
    assert f.ratio("spill") <= 0.10 and f.ratio("surround") == 0.0


def test_hover_or_static_does_not_clean():
    f = StainField(SPILL, None, "large_square", "dry")
    for k in range(41):
        f.wipe(_tool(0.005 * k, 0.1, z=0.95))   # 离台面 5 cm：没接触
    for k in range(20):
        f.wipe(_tool(0.1, 0.1))                  # 贴着但不动：不算擦
    assert f.ratio("spill") == 1.0


def test_liquid_smears_out():
    f = StainField(SPILL, None, "large_square", "liquid")
    for k in range(61):                          # 从区域里拖到区域外 5 cm
        f.wipe(_tool(0.05 + 0.20 * k / 60, 0.1))
    assert f.ratio("surround") > 0.02


def test_shapes():
    assert abs(StainField(SPILL, None, "small_square").ratio("spill") - 0.25) < 0.03
    assert abs(StainField(SPILL, None, "l_shape").ratio("spill") - 0.75) < 0.03


def test_tracker_writes_coverage():
    c = AssetContract({"version": "t", "categories": {
        "counter": {"instances": [{"id": "ctr", "parts": {"spill": {"derive": "world_box", "lo": [0, 0, 0.88], "hi": [0.2, 0.2, 0.9]}}}]},
        "cloth": {"instances": [{"id": "rag"}]}}})
    tr = StainTracker.maybe(c, {"tool": "rag", "surface": "ctr", "difficulty": {"region": "small_square", "stain": "dry"}})
    for k in range(41):
        b = _tool(0.2 * k / 40, 0.1, w=0.12)
        s = WorldState(t=k * 0.05, objects={"rag": ObjState(b.center(), b)}, grippers={})
        tr.update(s)
    assert s.coverage["ctr.spill"] < 0.25 and s.coverage["ctr.surround"] == 0.0


# ---- 工具 / 台面从判定卡推出（不认绑定名；冒烟 TOOL-3 因绑定名不叫 tool / surface 静默不建污渍场）----
import json

import pytest

from bmk.composite import load_any_spec
from bmk.spec import ROOT, load_yaml
from bmk.stain import StainBindingError, infer_stain

_C = {"version": "t", "categories": {
    "counter": {"instances": [{"id": "ctr", "parts": {"spill": {"derive": "world_box", "lo": [0, 0, 0.88], "hi": [0.2, 0.2, 0.9]}}},
                              {"id": "bare"}]},
    "cloth": {"instances": [{"id": "rag"}]},
    "bottle": {"instances": [{"id": "btl"}]}}}


def _renamed(path, mapping):
    """读一张卡并把参数改名（$tool → $sponge …），模拟写卡人用了别的绑定名。"""
    text = (ROOT / path).read_text(encoding="utf-8")
    for old, new in mapping.items():
        text = text.replace(f"${old}", f"${new}").replace(f"  {old}:\n    type:", f"  {new}:\n    type:")
    spec = load_yaml(text)
    assert all(new in spec["params"] for new in mapping.values())
    return spec


def test_infer_dex_wipe_default_names_unchanged():
    spec = load_any_spec(ROOT / "specs/atoms/DEX.WIPE.yaml")
    got, warns = infer_stain(spec, {"tool": "rag", "surface": "ctr"}, AssetContract(_C))
    assert got == ("rag", "ctr") and warns == []


def test_infer_dex_wipe_other_names():
    spec = _renamed("specs/atoms/DEX.WIPE.yaml", {"tool": "cloth", "surface": "counter"})
    b = {"cloth": "rag", "counter": "ctr", "difficulty": {"region": "small_square", "stain": "dry"}}
    tr, _ = StainTracker.from_spec(spec, b, AssetContract(_C))
    assert (tr.tool, tr.surface, tr.shape) == ("rag", "ctr", "small_square")
    for k in range(41):                        # 改名后照样擦得掉
        box = _tool(0.2 * k / 40, 0.1, w=0.12)
        s = WorldState(t=k * 0.05, objects={"rag": ObjState(box.center(), box)}, grippers={})
        tr.update(s)
    assert s.coverage["ctr.spill"] < 0.25


def test_infer_composite_task_through_subtask():
    spec = load_any_spec(ROOT / "specs/tasks/T17.yaml")     # T17 → ST27 → DEX.WIPE
    got, _ = infer_stain(spec, {"area": "x", "surface": "ctr", "tool": "rag"}, AssetContract(_C))
    assert got == ("rag", "ctr")


def test_infer_smoke_tool3_renamed_bindings():
    c = AssetContract.load(ROOT / "contracts/smoke_g2op.yaml")
    spec = _renamed("specs/smoke/CS-TOOL-3.yaml", {"tool": "sponge", "surface": "pad"})
    got, warns = infer_stain(spec, {"sponge": "cs_sponge", "pad": "cs_pad"}, c)
    assert got == ("cs_sponge", "cs_pad") and warns == []


def test_infer_prefers_wipe_category_when_two_held():
    spec = {"id": "X", "success": {"all": [{"holding": {"obj": "$a"}}, {"holding": {"obj": "$b"}},
                                           {"coverage_le": {"region": "$s.spill"}}]}}
    got, _ = infer_stain(spec, {"a": "btl", "b": "rag", "s": "ctr"}, AssetContract(_C))
    assert got == ("rag", "ctr")


def test_infer_errors_instead_of_silent():
    c = AssetContract(_C)
    no_tool = {"id": "X", "success": {"coverage_le": {"region": "$s.spill"}}}
    with pytest.raises(StainBindingError, match="推不出擦拭工具"):
        infer_stain(no_tool, {"s": "ctr"}, c)
    assert infer_stain(no_tool, {"s": "ctr", "tool": "rag"}, c)[0] == ("rag", "ctr")    # 旧写法：绑定名叫 tool
    with pytest.raises(StainBindingError, match="没标 spill"):
        infer_stain({"id": "X", "success": {"all": [{"holding": {"obj": "rag"}}, {"coverage_le": {"region": "bare.spill"}}]}}, {}, c)
    with pytest.raises(StainBindingError, match="不在资产契约里"):
        infer_stain({"id": "X", "success": {"all": [{"holding": {"obj": "rag"}}, {"coverage_le": {"region": "nope.spill"}}]}}, {}, c)
    with pytest.raises(StainBindingError, match="歧义"):
        infer_stain({"id": "X", "success": {"all": [{"holding": {"obj": "btl"}}, {"force_limit": {"obj": "ctr2"}},
                                                    {"coverage_le": {"region": "ctr.spill"}}]}}, {}, c)


def test_no_coverage_no_tracker_and_non_stain_region_warns():
    c = AssetContract(_C)
    spec = {"id": "X", "success": {"holding": {"obj": "$tool"}}}       # 绑定有 tool / surface，但卡不看覆盖率
    assert StainTracker.from_spec(spec, {"tool": "rag", "surface": "ctr"}, c) == (None, [])
    got, warns = infer_stain(load_any_spec(ROOT / "specs/smoke/CS-DFM-1.yaml"), {}, c)
    assert got is None and len(warns) == 1 and "cloth.top" in warns[0]


def test_all_smoke_manifest_entries_infer():
    """冒烟清单里每张卡在自己的绑定和契约下都推得出来（不抛错），用了污渍区的只有 TOOL-3。"""
    built = {}
    for e in json.loads((ROOT / "configs/smoke/manifest_idle.json").read_text(encoding="utf-8")):
        if e["task_id"] in built:
            continue
        c = AssetContract.load(ROOT / e["contract"])
        got, _ = infer_stain(load_any_spec(ROOT / e["spec"]), e["bindings"], c)
        built[e["task_id"]] = got
    assert built["CS-TOOL-3"] == ("cs_sponge", "cs_pad")
    assert {k for k, v in built.items() if v} == {"CS-TOOL-3"}
