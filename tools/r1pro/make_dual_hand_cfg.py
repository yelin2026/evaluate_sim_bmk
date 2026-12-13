"""Write the runner hand config for the R1 Pro with two Wuji Hand 2.2 hands.

configs/r1pro_hand.json (bmk-robot-galaxea-r1pro r1pro_hand.write_runner_cfg) holds the presets of the right hand:
each grasp type gives an `open` and a `closed` pose over the 20 right-hand joints, and the runner interpolates
between them with the policy's closure 0..1. The left Wuji is a true mirror of the right one (wuji-description
v2026.12.7 left.urdf: flexion axes negated, abduction axis unchanged, origins mirrored in y), so the same hand shape
is the same flexion value and the opposite abduction value.

    python3 tools/r1pro/make_dual_hand_cfg.py [--src configs/r1pro_hand.json] [--out configs/r1pro_dual_wuji.json]

The result drives both hands (`hands: [left, right]`); tools/r1pro/run_episode.py takes one closure per side.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/r1pro/a2a"))
import r1pro as R  # noqa: E402


def dual(cfg: dict) -> dict:
    out = dict(cfg)
    out["hands"] = {"left": "Wuji Hand 2.2", "right": "Wuji Hand 2.2"}
    out["grip_joints"] = {s: R.HAND_PREFIX[s] + "index_finger_mcp_flex" for s in R.SIDES}
    out["types"] = {}
    for name, t in (cfg.get("types") or {}).items():
        d = {k: v for k, v in t.items() if k not in ("open", "closed")}
        for end in ("open", "closed"):
            pose = {k: float(v) for k, v in (t.get(end) or {}).items()}
            d[end] = {**pose, **R.mirror_pose(pose, "left")}
        out["types"][name] = d
    out["_doc"] = ("R1 Pro with two Wuji Hand 2.2 hands: both hands' presets, written by "
                   "tools/r1pro/make_dual_hand_cfg.py from " + str(cfg.get("_src", "configs/r1pro_hand.json")) +
                   ". The policy sends one closure 0..1 per side; the runner interpolates open -> closed of the "
                   "grasp type (default " + str(cfg.get("default_type", "power")) + ").")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", default=str(ROOT / "configs/r1pro_hand.json"))
    ap.add_argument("--out", default=str(ROOT / "configs/r1pro_dual_wuji.json"))
    a = ap.parse_args(argv)
    cfg = json.loads(Path(a.src).read_text(encoding="utf-8"))
    cfg["_src"] = Path(a.src).name
    d = dual(cfg)
    Path(a.out).write_text(json.dumps(d, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    n = {k: len(v.get("closed", {})) for k, v in d["types"].items()}
    print(f"wrote {a.out}: types {n} joints each, hands {list(d['hands'])}")


if __name__ == "__main__":
    main()
