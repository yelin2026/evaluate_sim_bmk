"""扰动集 / 难例集（tools/kosmo/robust_followup.py、bmk/adapters/geniesim_robust.py 的纯计算部分、robust_report.py）
和隔离起点扰动（diag_followup.py --iso-perturb）。"""
import importlib.util
import json
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/kosmo"))
sys.path.insert(0, str(ROOT / "tools/kosmo/a2a_report"))
import robust_followup as R  # noqa: E402
import robust_report  # noqa: E402
from bmk.adapters.geniesim_robust import rel_to_world, map_asset  # noqa: E402

_s = importlib.util.spec_from_file_location("tdf", ROOT / "tests/test_diag_followup.py")
T = importlib.util.module_from_spec(_s)
_s.loader.exec_module(T)
F = T.F

NAV = {"id": "N1", "steps": [{"id": "arrived", "expr": {"robot_in_polygons": {"polygons": ["$geo.goal_poly"]}}}]}


def _code(tmp):
    code, chain = T._setup(tmp)
    (code / "cards/nav.yaml").write_text(yaml.safe_dump(NAV))
    man = json.loads((code / "man.json").read_text())
    for m in man:
        m["objects"] = [{"name": m["bindings"]["obj"], "usd": f"/geniesim_assets/x/{m['bindings']['obj']}/physics.usda"}]
    man[0]["objects"].append({"name": "Cola", "usd": "/geniesim_assets/x/Cola/physics.usda"})
    man.append({"task": "bmkgen_p_nav_l0", "spec": "cards/nav.yaml", "layout": "L0", "robot": [0.0, 0.0, 0.0],
                "bindings": {"mark": "Cola", "geo": {"goal_stance": [4.0, 0.0, 0.0]}}, "instruction": "Go to the cola."})
    (code / "man.json").write_text(json.dumps(man))
    T._ep(chain, "bmkgen_p_nav_l0", {"arrived": 3.0}, True)
    return code, chain


def test_geometry():
    dx, dy = rel_to_world((0.0, 0.0), (1.0, 0.0), (0.1, 0.2))
    assert abs(dx - 0.1) < 1e-9 and abs(dy - 0.2) < 1e-9
    dx, dy = rel_to_world((0.0, 0.0), (0.0, 2.0), (0.1, 0.0))      # 机器人 → 物体朝 +y：along 沿 +y
    assert abs(dx) < 1e-9 and abs(dy - 0.1) < 1e-9
    assert map_asset("/nowhere/a.usd") == "/nowhere/a.usd"


def test_plan_groups_and_skips(tmp_path):
    code, chain = _code(tmp_path)
    out = tmp_path / "rob"
    P = R.plan(chain, code, "man.json", out, layouts=2, corner_layouts=1)
    by = {}
    for tag, m in P["map"].items():
        by.setdefault((m["spec"], m["dim"], m["case"]), []).append(tag)
    assert len(by[("apple", "pose", None)]) == 2 and len(by[("apple", "light", None)]) == 2
    assert ("apple", "corner", "similar") in by and ("apple", "corner", "narrow") not in by
    assert P["skipped"]["cc-deep"]["pour"].startswith("液体") and P["skipped"]["cc-similar"]["nav"].startswith("导航")
    assert ("nav", "corner", "narrow") in by and ("nav", "corner", "facing_away") in by
    t = by[("apple", "pose", None)][0]
    env = json.loads((out / f"{t}.env.json").read_text())
    cfg = json.loads(env["BMK_ROBUST"])
    j = cfg["obj_jitter"][0]
    assert j["obj"] == "Apple" and 0.029 < (j["xy"][0] ** 2 + j["xy"][1] ** 2) ** 0.5 < 0.051 and 5 <= abs(j["dyaw_deg"]) <= 15
    x, y, yaw = (float(v) for v in env["BMK_ROBOT_START"].split(","))
    assert abs(x - 5.0) <= 0.05 and abs(yaw) <= 5
    pour_pose = json.loads((out / f"{by[('pour', 'pose', None)][0]}.env.json").read_text())
    assert "obj_jitter" not in json.loads(pour_pose["BMK_ROBUST"])          # 液体任务不挪容器，只扰动开局
    fa = json.loads((out / f"{by[('nav', 'corner', 'facing_away')][0]}.env.json").read_text())
    assert fa["BMK_ROBOT_START"].endswith(",180.00")
    nar = json.loads(json.loads((out / f"{by[('nav', 'corner', 'narrow')][0]}.env.json").read_text())["BMK_ROBUST"])
    ys = sorted(b["xy"][1] for b in nar["spawn"])
    assert abs(ys[1] - ys[0] - 2 * (0.475 + 0.3)) < 1e-6 and all(b["kinematic"] for b in nar["spawn"])
    di = json.loads(json.loads((out / f"{by[('apple', 'distract', None)][0]}.env.json").read_text())["BMK_ROBUST"])
    assert [s["usd"].split("/")[-2] for s in di["spawn"]] == ["Cola"]       # 自己的物体不当干扰物
    instr = (out / f"{by[('apple', 'instr', None)][0]}.instr.txt").read_text()
    assert "apple" in instr.lower()
    lines = (out / "episodes.txt").read_text().split()
    assert any("__ROB_cc-similar_r0" in x for x in lines)


def test_instr_cache(tmp_path):
    code, chain = _code(tmp_path)
    cache = tmp_path / "ic.json"
    cache.write_text(json.dumps({"bmkgen_p_apple_l0": {"original": "x", "variants": ["Place the apple on the counter.", "把苹果放到台面上。"]}}))
    v = R.instr_variants(code, str(cache), "bmkgen_p_apple_l0", "Put the apple on the counter.")
    assert v[1] == ("把苹果放到台面上。", "llm")
    assert R.instr_variants(code, "", "nope", "Put it.")[0][1] == "template"


def test_aggregate_and_report(tmp_path):
    code, chain = _code(tmp_path)
    out = tmp_path / "rob"
    P = R.plan(chain, code, "man.json", out, dims="pose light", corners="similar")
    run = tmp_path / "runs" / "fu_rob"
    for i, tag in enumerate(P["map"]):
        hd = run / tag / "hook" / "x"
        hd.mkdir(parents=True)
        ok = P["map"][tag]["dim"] == "light"
        rb = {"ok": not tag.endswith("cc-similar_r0") or False, "errors": ["spawn: x"] if "similar" in tag else [], "applied": []}
        (hd / "result.json").write_text(json.dumps({"valid": True, "result": {"success": ok, "end_reason": "timeout"}, "robust": rb}))
    data = tmp_path / "data"
    data.mkdir()
    eps = [{"spec": "apple", "layout": "L0", "valid": True, "success": True}, {"spec": "apple", "layout": "L1", "valid": True, "success": True}]
    (data / "episodes.jsonl").write_text("\n".join(json.dumps(e) for e in eps))
    res = R.aggregate(data, out / "robust_plan.json", [str(run)])
    assert res["dims"]["pose"]["tasks"]["apple"]["k"] == 0 and res["dims"]["pose"]["tasks"]["apple"]["base_k"] == 2
    assert res["dims"]["light"]["tasks"]["apple"]["k"] == 2
    assert all("similar" in x["episode"] for x in res["invalid"])            # 扰动没加上的回合不算
    html = robust_report.render(data, {"apple": "拿苹果"}, num="5.2")
    assert "5.2 抗干扰与难例" in html and "位姿扰动" in html and "拿苹果" in html
    assert "本轮没有扰动集和难例集的结果" in robust_report.render(tmp_path, {})


def test_isolation_perturbed_starts(tmp_path):
    code, chain = T._setup(tmp_path)
    snap = {"robot": {"base_pos": [1.0, 2.0, 0.0], "base_quat": [1.0, 0, 0, 0]},
            "objects": {"Apple": {"pos": [0.5, 0.5, 0.8], "quat": [1.0, 0, 0, 0], "lin_vel": [0, 0, 0], "ang_vel": [0, 0, 0], "root": "/W/A"}},
            "held": {}}
    for ep in chain.iterdir():
        f = next(ep.glob("hook/*/snapshots.jsonl"))
        f.write_text("".join(json.dumps({**snap, "t": t, "step": int(t * 30)}) + "\n" for t in (0.0, 1.0, 2.0, 3.0, 4.0, 5.0)))
    out = tmp_path / "fu"
    P = F.plan(chain, code, "man.json", out, layouts=2, iso_reps=2, iso_perturb=1)
    pert = {k: v for k, v in P["isolation"]["map"].items() if v.get("variant") == 1}
    assert {v["step"] for v in pert.values()} == {"lifted", "placed"}
    tag = next(iter(pert))
    line = next(l for l in (out / "iso/episodes.txt").read_text().split("\n") if l.startswith(tag))
    sf = Path(line.split()[-1].rsplit("@", 1)[0])
    s1 = json.loads(sf.read_text())
    d = ((s1["objects"]["Apple"]["pos"][0] - 0.5) ** 2 + (s1["objects"]["Apple"]["pos"][1] - 0.5) ** 2) ** 0.5
    assert 0.0099 < d < 0.0201
    assert P["isolation"]["planned"]["apple"]["lifted"] == 3
