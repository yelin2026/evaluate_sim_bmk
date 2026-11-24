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
