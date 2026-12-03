"""both_arms 合成动作块的 metadata（12-03 超市 r3：右手块更长时 cartesian_path 只有左手块那么长，Agent2Act 跟踪反馈越界、回合判死）。"""
import importlib.util
from pathlib import Path

import pytest

pytest.importorskip("agent2act")
from agent2act.domain.models import ActionChunk  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("a2a_skill_serve", ROOT / "tools/skills/a2a_skill_serve.py")
srv = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(srv)


def _chunk(n, tag):
    row = [0.0] * 7
    path = {"left": [[tag, k] for k in range(n)], "right": [[tag, k] for k in range(n)]}
    return ActionChunk("JOINT_ABS", "base_link", 1 / 30, [list(row) for _ in range(n)], [list(row) for _ in range(n)],
                       [[0.0, 0.0] for _ in range(n)], {"cartesian_path": path, "local_ik": {}, "compiler": "urdf_joint"},
                       [[0.0] * 5 for _ in range(n)], [])


def test_merge_pads_each_arm_path_to_merged_length():
    merged = srv.A2ACtx.merge_arm_chunks(None, _chunk(3, "L"), _chunk(5, "R"))
    p = merged.metadata["cartesian_path"]
    assert merged.steps == 5
    assert len(p["left"]) == 5 and len(p["right"]) == 5
    assert p["left"][-1] == ["L", 2] and p["right"][-1] == ["R", 4]
    assert "local_ik" not in merged.metadata
    p["left"][merged.steps - 1], p["right"][merged.steps - 1]      # 原来这里 IndexError


def test_guard_drops_short_path():
    ch = _chunk(5, "X")
    ch.metadata["cartesian_path"]["right"] = ch.metadata["cartesian_path"]["right"][:2]
    srv._check_chunk_meta(ch)
    assert "cartesian_path" not in ch.metadata
    ok = _chunk(4, "Y")
    srv._check_chunk_meta(ok)
    assert "cartesian_path" in ok.metadata
