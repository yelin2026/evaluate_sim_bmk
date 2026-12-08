"""tools/bmk_package.py: the three package formats (G2 genie / G1 / R1 Pro) install and pass `check` on a minimal fake package"""
import hashlib
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools"))
import bmk_package as B  # noqa: E402


def _pkg(root, fmt, kind):
    name = "p__t"
    rel = f"configs/bmkgen/{name}"
    os.makedirs(os.path.join(root, "repo", rel, "cards"))
    open(os.path.join(root, "repo", rel, "cards", "t.yaml"), "w").write("id: t\n")
    open(os.path.join(root, "repo", rel, "contract.yaml"), "w").write("objects: []\n")
    scene = "bmkgen_out/p/tasks/t_l0.usda"
    os.makedirs(os.path.dirname(os.path.join(root, "genie_sim_assets", scene)))
    open(os.path.join(root, "genie_sim_assets", scene), "w").write("#usda 1.0\n")
    os.makedirs(os.path.join(root, "ref", "plans"))
    open(os.path.join(root, "ref", "plans", "t_l0.json"), "w").write("{}")
    man = [{"task": "t_l0", "spec": f"{rel}/cards/t.yaml", "contract": f"{rel}/contract.yaml", "scene_usd": scene,
            "plan": "ref/plans/t_l0.json"}]
    json.dump(man, open(os.path.join(root, "repo", rel, "manifest.json"), "w"))
    for f in B.RUNNER_FILES.get(kind, []) + (["configs/r1pro_hand.json"] if kind == "r1pro" else []):
        os.makedirs(os.path.dirname(os.path.join(root, "repo", f)), exist_ok=True)
        open(os.path.join(root, "repo", f), "w").write("# runner copy\n")
    json.dump({"format": fmt, "project": name, "manifest": f"{rel}/manifest.json", "requires": []},
              open(os.path.join(root, "BMK_PACKAGE.json"), "w"))
    files = [os.path.join(d, f) for d, _, fs in os.walk(root) for f in fs]
    with open(os.path.join(root, "SHA256SUMS"), "w") as o:
        for f in sorted(files):
            o.write(f"{hashlib.sha256(open(f, 'rb').read()).hexdigest()}  {os.path.relpath(f, root)}\n")


def test_g1_and_r1pro_check_and_install(tmp_path):
    for fmt, kind in (("bmkgen-eval-g1/1", "g1"), ("bmkgen-eval-r1pro/1", "r1pro")):
        pk, repo, assets = tmp_path / kind / "pkg", tmp_path / kind / "repo", tmp_path / kind / "assets"
        pk.mkdir(parents=True), repo.mkdir(), assets.mkdir()
        _pkg(str(pk), fmt, kind)
        assert B.main(["check", str(pk), "--repo", str(repo), "--assets", str(assets), "--no-usd"]) == 0
        assert B.main(["install", str(pk), "--repo", str(repo), "--genie-sim", str(tmp_path), "--assets", str(assets)]) == 0
        assert (repo / "configs/bmkgen/p__t/ref/plans/t_l0.json").exists()
        f = repo / B.RUNNER_FILES[kind][0]
        f.write_text("# newer runner\n")                 # an installed runner is not overwritten by the package copy
        B.main(["install", str(pk), "--repo", str(repo), "--genie-sim", str(tmp_path), "--assets", str(assets)])
        assert f.read_text() == "# newer runner\n"


def test_unknown_format_is_rejected(tmp_path):
    _pkg(str(tmp_path), "bmkgen-eval-xx/1", "")
    assert B.main(["check", str(tmp_path), "--repo", str(tmp_path), "--no-usd"]) == 2
