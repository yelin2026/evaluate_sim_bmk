"""在不注册的情况下，检查一个合成轨迹模块与它的规格卡是否对得上。

用法：.venv/bin/python tools/check_wip.py bmk/scenarios/_wip_nav.py specs/_wip/NAV.P2P.yaml [更多 yaml …]
模块里 ATOMS = {编码: (绑定, {场景: 生成函数}, {场景: 预期})}；对每个场景跑判定并与预期比对，打印结果。
"""
import importlib.util
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from bmk.contract import AssetContract  # noqa: E402
from bmk.judge import AtomJudge  # noqa: E402
from bmk.spec import load_spec  # noqa: E402


def main(mod_path, *spec_paths):
    name = "bmk.scenarios." + Path(mod_path).stem
    spec_ = importlib.util.spec_from_file_location(name, mod_path, submodule_search_locations=None)
    mod = importlib.util.module_from_spec(spec_)
    mod.__package__ = "bmk.scenarios"
    spec_.loader.exec_module(mod)
    contract = AssetContract.load(ROOT / "contracts/placeholder_geniesim.yaml")
    specs = {}
    for p in spec_paths:
        s = load_spec(p)
        specs[s["id"]] = s
    bad = 0
    for atom, (bind, cases, expect) in mod.ATOMS.items():
        spec = specs.get(atom)
        if spec is None:
            print(f"!! {atom}: 没给规格卡"); bad += 1; continue
        if set(cases) != set(expect):
            print(f"!! {atom}: 场景与预期不一致 {set(cases) ^ set(expect)}"); bad += 1
        if {e[0] for e in expect.values()} != {True, False}:
            print(f"!! {atom}: 至少要一条成功和一条失败轨迹"); bad += 1
        for n, make in cases.items():
            j = AtomJudge(spec, {**bind, "difficulty": {k: v[0] for k, v in spec["difficulty"].items()}}, contract)
            for st in make():
                if j.step(st):
                    break
            r = j.result()
            ok, reason, must, must_not = expect[n]
            tags = set(r["failure_tags"])
            good = r["success"] is ok and r["end_reason"] == reason and must <= tags and not (must_not & tags)
            bad += not good
            print(f"{'ok' if good else 'XX'} {atom:18s} {n:24s} {r['end_reason']:28s} end={r['end_t']} "
                  f"tags={r['failure_tags'][1:]} metrics={r['metrics']}")
    for atom in set(specs) - set(mod.ATOMS):
        print(f"!! {atom}: 规格卡没有合成轨迹"); bad += 1
    print("全部通过" if not bad else f"{bad} 处不符")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:]))
