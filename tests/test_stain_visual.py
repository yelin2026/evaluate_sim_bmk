"""污渍可见贴片：显示分档要和判定口径一致（≤ DIRTY 不显示），擦掉的格子从贴片里消失。"""
from bmk.adapters.geniesim_stain_visual import cell_states, diff
from bmk.stain import DIRTY, StainField
from bmk.state import AABB

SPILL = AABB((0.0, 0.0, 1.0), (0.10, 0.10, 1.02))


def _field(**kw):
    return StainField(SPILL, None, **kw)


def _tool(x):
    return AABB((x - 0.02, 0.03, 1.02), (x + 0.02, 0.07, 1.08))


def test_levels_partition_matches_dirty_ratio():
    f = _field(shape="l_shape")
    lv = f.levels()
    shown = [c for g in lv for c in g]
    assert len(shown) == len(set(shown))                       # 每格最多一档
    dirty = {(i, j) for i in range(f.nx) for j in range(f.ny) if f.g[i][j] > DIRTY}
    assert set(shown) == dirty                                  # 显示的 = 判定算脏的
    assert len(lv[0]) == len(dirty) and not lv[1] and not lv[2]  # 开局浓度 1.0 全在最深一档


def test_wipe_hides_swept_cells():
    f = _field(shape="large_square", kind="dry")
    before = cell_states(f.levels())
    f.wipe(_tool(0.02))
    f.wipe(_tool(0.08))                                         # 贴着台面横扫 6 cm
    after = cell_states(f.levels())
    ch = diff(before, after)
    hidden = {c for c, k in ch.items() if k is None}
    assert hidden and all(k is None for k in ch.values())      # 干污渍：扫过的只会隐藏，不会换色
    assert len(after) == len(before) - len(hidden)
    for i, j in hidden:                                         # 隐藏的都在扫过的范围里
        x0, y0, x1, y1 = f.cell_rect(i, j)
        assert x1 > 0.0 - 1e-9 and x0 < 0.10 and y1 > 0.03 - 1e-9 and y0 < 0.07 + 1e-9


def test_liquid_fades_to_lighter_level():
    f = _field(kind="liquid")
    before = cell_states(f.levels())
    f.wipe(_tool(0.04))
    f.wipe(_tool(0.06))                                         # 液体擦一遍留一半：深档 → 中档（换色，不隐藏）
    ch = diff(before, cell_states(f.levels()))
    assert ch and 1 in ch.values()


def test_diff_new_cells_and_cell_rect():
    assert diff({}, {(0, 0): 2}) == {(0, 0): 2}
    assert diff({(0, 0): 0}, {(0, 0): 0}) == {}
    assert diff({(0, 0): 0, (1, 0): 1}, {(1, 0): 2}) == {(0, 0): None, (1, 0): 2}
    f = _field()
    x0, y0, x1, y1 = f.cell_rect(0, 0)
    assert abs(x1 - x0 - 0.01) < 1e-9 and abs(y1 - y0 - 0.01) < 1e-9
