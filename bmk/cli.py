"""命令行入口。

  python -m bmk.cli validate specs/atoms/PLACE.IN.yaml
  python -m bmk.cli demo     specs/atoms/PLACE.IN.yaml          # 用合成轨迹跑一遍判定
  python -m bmk.cli compile  specs/atoms/PLACE.IN.yaml --out out/ --seeds 0 1
  python -m bmk.cli validate specs/subtasks/ST07.yaml       # 子任务卡、任务卡同样可以 validate / compile
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from . import scenarios
from .compiler import sample_episodes, to_geniesim
from .contract import AssetContract
from .composite import is_composite, load_any_spec
from .judge import AtomJudge
from .spec import ROOT

DEFAULT_CONTRACT = ROOT / "contracts" / "placeholder_geniesim.yaml"


def main(argv=None):
    ap = argparse.ArgumentParser(prog="bmk")
    ap.add_argument("cmd", choices=["validate", "demo", "compile"])
    ap.add_argument("spec")
    ap.add_argument("--contract", default=str(DEFAULT_CONTRACT))
    ap.add_argument("--out", default="out")
    ap.add_argument("--seeds", type=int, nargs="+", default=list(range(10)))
    a = ap.parse_args(argv)

    spec = load_any_spec(a.spec)
    contract = AssetContract.load(a.contract)
    if a.cmd == "validate":
        print(f"OK  {spec['id']} v{spec['version']}")
    elif a.cmd == "demo":
        if is_composite(spec):
            raise SystemExit("子任务 / 任务卡的合成轨迹在 tests/test_composite.py 里")
        if spec["id"] not in scenarios.REGISTRY:
            raise SystemExit(f"{spec['id']} 还没有合成轨迹")
        base, cases = scenarios.REGISTRY[spec["id"]]
        bindings = {**base, "difficulty": {k: v[0] for k, v in spec["difficulty"].items()}}
        for name, make in cases.items():
            j = AtomJudge(spec, bindings, contract)
            for s in make():
                if j.step(s):
                    break
            r = j.result()
            print(f"{name:22s} {'成功' if r['success'] else '失败':3s} {r['end_reason']:28s} "
                  f"end={r['end_t']}s tags={r['failure_tags'][1:]} metrics={r['metrics']}")
    else:
        eps = sample_episodes(spec, contract, a.seeds)
        for ep in eps:
            to_geniesim(ep, spec, contract, Path(a.out))
        manifest = Path(a.out) / f"{spec['id']}.episodes.jsonl"
        manifest.write_text("\n".join(json.dumps(e.__dict__, ensure_ascii=False) for e in eps), encoding="utf-8")
        print(f"{len(eps)} 个回合 → {a.out}/（清单：{manifest}）")


if __name__ == "__main__":
    main()
