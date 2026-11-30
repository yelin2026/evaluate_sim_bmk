"""tools/bmk_package.py: install a generative-sim-bmk evaluation package (bmkgen-eval/1), summarise a run of it"""
import hashlib
import json
import os
import subprocess
import sys
import tarfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOL = os.path.join(ROOT, "tools", "bmk_package.py")
TASK = "bmkgen_t_pick_place__cup__a__b_l0"
MAN = "configs/bmkgen/t/manifest.json"
REG = "source/geniesim_benchmark/src/geniesim_benchmark/benchmark/config/robot_init_states.py"


def _write(path, txt):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write(txt)


def _package(d):
    """what generative-sim-bmk's `bmkgen.cli export` writes"""
    man = [{"task": TASK, "task_id": "pick_place__cup__a__b", "layout": "L0", "spec": "configs/bmkgen/t/cards/c.yaml",
            "contract": "configs/bmkgen/t/contract.yaml", "platform": "g2_crsb_90d", "bindings": {"obj": "Cup"},
            "gripper_force": 4, "stepout_scale": 1, "ref": {"ok": True}, "source": "generative-sim-bmk"}]
    _write(f"{d}/repo/{MAN}", json.dumps(man))
    _write(f"{d}/repo/configs/bmkgen/t/cards/c.yaml", "id: K10\nt_max: 230.0\n")
    _write(f"{d}/repo/configs/bmkgen/t/contract.yaml", "version: bmkgen-0.1\n")
    _write(f"{d}/genie_sim/source/geniesim_benchmark/src/geniesim_benchmark/config/{TASK}.yaml", "benchmark: {}\n")
    _write(f"{d}/genie_sim_assets/bmkgen_out/t/scenes/{TASK}.usda", "#usda 1.0\n")
    _write(f"{d}/genie_sim_registry/robot_init_states.block.py", "# >>> bmkgen t (generated)\nNEW = 1\n# <<< bmkgen t\n")
    _write(f"{d}/BMK_PACKAGE.json", json.dumps({"format": "bmkgen-eval/1", "project": "t", "manifest": MAN, "tasks": 1,
                                                "layouts": 1, "ref_success": "1/1", "platform": ["g2_crsb_90d"],
                                                "requires": ["objects/cup.usda"],
                                                "genie_registry": [{"file": REG, "block": "genie_sim_registry/robot_init_states.block.py",
                                                                    "begin": "# >>> bmkgen t", "end": "# <<< bmkgen t"}]}))
    files = sorted(os.path.relpath(os.path.join(r, f), d) for r, _, fs in os.walk(d) for f in fs)
    _write(f"{d}/SHA256SUMS", "".join(f"{hashlib.sha256(open(os.path.join(d, f), 'rb').read()).hexdigest()}  {f}\n" for f in files))


def _run(*args):
    return subprocess.run([sys.executable, TOOL, *args], capture_output=True, text=True)


def test_install_verify_summary(tmp_path):
    pkg = tmp_path / "eval_package_t"
    _package(str(pkg))
    tgz = tmp_path / "p.tar.gz"
    with tarfile.open(tgz, "w:gz") as t:
        t.add(pkg, arcname="eval_package_t")
    repo, genie, assets = tmp_path / "repo", tmp_path / "genie", tmp_path / "assets"
    inst = ["install", str(tgz), "--repo", str(repo), "--genie-sim", str(genie), "--assets", str(assets),
            "--record", str(tmp_path / "rec.txt")]
    r = _run(*inst)
    assert r.returncode == 2 and "robot_init_states.py" in r.stderr      # genie_sim without its task registry
    _write(str(genie / REG), "TASK_INFO_DICT = {}\n# >>> bmkgen t\nOLD = 1\n# <<< bmkgen t\n# >>> bmkgen t2\nKEEP = 1\n# <<< bmkgen t2\n")
    r = _run(*inst)
    assert r.returncode == 3 and "objects/cup.usda" in r.stderr           # a base asset the scene needs is not there
    _write(str(assets / "objects/cup.usda"), "#usda 1.0\n")
    r = _run(*inst)
    assert r.returncode == 0, r.stderr
    reg = open(genie / REG).read()
    assert "OLD = 1" not in reg and "NEW = 1" in reg and "KEEP = 1" in reg and reg.count("# >>> bmkgen t ") == 1
    assert (repo / MAN).is_file() and (assets / f"bmkgen_out/t/scenes/{TASK}.usda").is_file()
    assert (genie / f"source/geniesim_benchmark/src/geniesim_benchmark/config/{TASK}.yaml").is_file()
    assert sorted(open(tmp_path / "rec.txt").read().split()) == sorted([str(repo / "configs"), str(genie / "source"), str(assets / "bmkgen_out")])
    assert _run("is-generated", MAN, "--code", str(repo)).returncode == 0
    assert _run("is-generated", "configs/kosmo_g2m/open_microwave.json", "--code", ROOT).returncode == 1
    # a tampered file is refused
    with open(pkg / "repo/configs/bmkgen/t/contract.yaml", "a") as f:
        f.write("x\n")
    r = _run("install", str(pkg), "--repo", str(repo), "--genie-sim", str(genie), "--assets", str(assets))
    assert r.returncode == 2 and "contract.yaml" in r.stderr
    # summary from the online judge results of a run (tools/bmk.sh report for a generated manifest)
    run = tmp_path / "out" / "r1"
    _write(str(run / TASK / "hook" / "a" / "result.json"),
           json.dumps({"valid": True, "result": {"success": True, "end_reason": "success", "progress": 1.0}}))
    _write(str(run / "run_config.json"), json.dumps({"policy": "a2a"}))
    r = _run("summary", str(run), "--manifest", MAN, "--code", str(repo), "--out", str(tmp_path / "rep"))
    assert r.returncode == 0, r.stderr
    s = json.load(open(tmp_path / "rep" / "summary.json"))
    assert s["total"] == {"episodes": 1, "valid": 1, "success": 1, "rate": 1.0, "ref_ok_layouts": 1, "layouts_in_manifest": 1}
    assert s["episodes"][0]["policy"] == "a2a" and (tmp_path / "rep" / "summary.md").is_file()
