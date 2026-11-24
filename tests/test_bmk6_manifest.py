"""BMK 6: manifest verify (pure python part; generation needs pxr and is exercised by tools/bmk6/manifest.sh)."""
import hashlib
import json
import os

import pytest

from bmk import manifest as M


@pytest.fixture(autouse=True)
def _tmp_cache(tmp_path, monkeypatch):
    monkeypatch.setattr(M, "CACHE", str(tmp_path / "cache.json"))
    monkeypatch.delenv("BMK_CONTAINER_IMAGE", raising=False)
    monkeypatch.delenv("BMK_ISAAC_VERSION", raising=False)
    monkeypatch.delenv("BMK_CODE_COMMIT", raising=False)


def _mk(root, files):
    out = {}
    for rel, data in files.items():
        p = root / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(data)
        out[rel] = {"sha256": hashlib.sha256(data).hexdigest(), "size": len(data)}
    return out


def _manifest(root):
    files = _mk(root, {"tasks/a/L0.usda": b"#usda 1.0\n", "scene.usda": b"scene", "obj/x.usd": b"x" * 100})
    return {"schema": 1, "environment": {}, "files": files,
            "tasks": {"tasks/a/L0.usda": ["tasks/a/L0.usda", "scene.usda"], "tasks/a/L1.usda": ["obj/x.usd"]}}


def test_verify_ok(tmp_path):
    m = _manifest(tmp_path)
    ok, rep = M.verify(m, str(tmp_path))
    assert ok and rep["checked"] == 3


def test_verify_changed_and_missing(tmp_path):
    m = _manifest(tmp_path)
    (tmp_path / "scene.usda").write_bytes(b"scenX")  # same size, different content
    os.remove(tmp_path / "obj/x.usd")
    ok, rep = M.verify(m, str(tmp_path))
    assert not ok
    assert rep["changed"] == ["scene.usda"] and rep["missing"] == ["obj/x.usd"]


def test_verify_task_subset(tmp_path):
    m = _manifest(tmp_path)
    os.remove(tmp_path / "obj/x.usd")
    ok, _ = M.verify(m, str(tmp_path), tasks=["tasks/a/L0.usda"])
    assert ok
    ok, rep = M.verify(m, str(tmp_path), tasks=["tasks/zz.usda"])
    assert not ok and "error" in rep


def test_verify_env_mismatch(tmp_path, monkeypatch):
    m = _manifest(tmp_path)
    m["environment"] = {"isaac_sim_version": "6.2.0", "code_commit": "abc"}
    monkeypatch.setenv("BMK_ISAAC_VERSION", "6.3.0")
    monkeypatch.setenv("BMK_CODE_COMMIT", "def")
    ok, rep = M.verify(m, str(tmp_path), repo=str(tmp_path))
    assert not ok and "isaac_sim_version" in rep["env"]
    assert "code_commit" not in rep["env"]          # code drift is reported, not fatal
    assert rep["code_commit"] == {"manifest": "abc", "now": "def"}


def test_cli_verify_exit_code(tmp_path):
    m = _manifest(tmp_path)
    mp = tmp_path / "m.json"
    mp.write_text(json.dumps(m))
    assert M.main(["verify", str(mp), "--assets-root", str(tmp_path)]) == 0
    (tmp_path / "scene.usda").write_bytes(b"other!")
    assert M.main(["verify", str(mp), "--assets-root", str(tmp_path)]) == 1


def test_committed_manifest_is_well_formed():
    p = os.path.join(os.path.dirname(__file__), "..", "configs", "bmk_manifest.json")
    if not os.path.exists(p):
        pytest.skip("no committed manifest")
    m = json.load(open(p))
    assert m["schema"] == M.SCHEMA and m["environment"].get("isaac_sim_version")
    for t, deps in m["tasks"].items():
        assert t in deps and all(d in m["files"] for d in deps)


def test_machine_diff_reported_not_fatal(tmp_path, monkeypatch):
    m = _manifest(tmp_path)
    m["machine"] = {"hostname": "ws", "cpu": "Some Other CPU 9000"}
    monkeypatch.setattr(M, "machine", lambda: {"hostname": "p110", "cpu": "This CPU"})
    ok, rep = M.verify(m, str(tmp_path))
    assert ok and rep["machine"] == {"cpu": {"manifest": "Some Other CPU 9000", "now": "This CPU"}}
    ok, _ = M.verify(m, str(tmp_path), strict_machine=True)
    assert not ok
