"""存档选择（BMK_RESTORE=<文件或目录>@<秒>）：取 t ≤ 该秒的最后一份。写回仿真的部分要在 Genie Sim 里验证。"""
import json

import pytest

from bmk.adapters.geniesim_snapshot import load_snapshot


def _write(path, ts):
    path.write_text("".join(json.dumps({"t": t, "step": int(t * 30), "robot": {}, "objects": {}}) + "\n" for t in ts))


def test_pick_last_before(tmp_path):
    f = tmp_path / "snapshots.jsonl"
    _write(f, [0.0, 1.0, 2.0, 3.0])
    assert load_snapshot(f"{f}@2.5")["t"] == 2.0
    assert load_snapshot(f"{f}@2.0")["t"] == 2.0
    assert load_snapshot(f"{f}@99")["t"] == 3.0
    assert load_snapshot(f"{f}@0")["_source"] == str(f)


def test_run_dir_and_nested_dir(tmp_path):
    d = tmp_path / "runs" / "20261123-000000_task"
    d.mkdir(parents=True)
    _write(d / "snapshots.jsonl", [0.0, 1.0])
    assert load_snapshot(f"{d}@1.2")["t"] == 1.0
    assert load_snapshot(f"{tmp_path / 'runs'}@0.5")["t"] == 0.0     # 钩子输出目录下一层


def test_errors(tmp_path):
    f = tmp_path / "snapshots.jsonl"
    _write(f, [1.0, 2.0])
    with pytest.raises(ValueError):
        load_snapshot(f"{f}@0.5")           # 没有这么早的存档
    with pytest.raises(ValueError):
        load_snapshot(str(f))               # 缺 @秒
    (tmp_path / "empty").mkdir()
    with pytest.raises(FileNotFoundError):
        load_snapshot(f"{tmp_path / 'empty'}@1")
