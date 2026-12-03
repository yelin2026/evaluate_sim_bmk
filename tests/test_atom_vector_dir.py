"""方向给 [x, y, z] 向量时，move_both_hands 不能在 `dr in ("advance", "retreat")` 上抛 numpy ValueError
（12-03 超市评测：提篮走时模型给向量方向，技能服务端异常、回合判死）。"""
from types import SimpleNamespace

import numpy as np

from skills.atoms import resolve_atom
from skills.library import SkillConfig

CTX = SimpleNamespace(cfg=SkillConfig())


def test_move_both_hands_vector_direction():
    r = resolve_atom(CTX, None, "move_both_hands", {"direction": [-0.36, 0.0, 0.05], "distance_m": 0.3}, [])
    assert np.allclose(np.linalg.norm(r["dir"]), 1.0) and r["distance"] == 0.3


def test_move_both_hands_named_direction():
    assert resolve_atom(CTX, None, "move_both_hands", {"direction": "up"}, [])["dir"] == "up"
