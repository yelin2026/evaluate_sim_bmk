"""用录制的 states.jsonl 离线重跑判定（不需要仿真）。

  python3 tools/replay.py out/runs/<目录> specs/atoms/ART.HINGE.OPEN.yaml '{"appliance":"benchmark_door_000"}'
G1 / Kosmo 回合：先设 BMK_CONTRACT=contracts/kosmo_g1.yaml（默认是 Genie Sim 的 placeholder 契约）。
也可以只看读到的状态摘要：python3 tools/replay.py out/runs/<目录> --summary
"""
import json
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from bmk.contract import AssetContract  # noqa: E402
from bmk.composite import load_any_spec, make_judge  # noqa: E402
from bmk.state import state_from_dict  # noqa: E402


def load(run_dir):
    with open(Path(run_dir) / "states.jsonl", encoding="utf-8") as f:
        return [state_from_dict(json.loads(l)) for l in f if l.strip()]


def summary(states):
    s0, s1 = states[0], states[-1]
    print(f"{len(states)} 帧，t = {s0.t:.2f} → {s1.t:.2f} s；物体 {len(s1.objects)} 个")
    for oid in sorted(s1.objects):
        a, b = s0.objects.get(oid), s1.objects[oid]
        moved = max(abs(x - y) for x, y in zip(a.pos, b.pos)) if a else float("nan")
        print(f"  {oid:45s} pos={tuple(round(v, 3) for v in b.pos)} 位移={moved:.3f} m")
    print("  关节：", {k: round(v, 2) for k, v in s1.joints.items()})
    print("  夹爪：", {k: (g.closed, sorted(g.contacts)) for k, g in s1.grippers.items()})
    print("  底盘：", tuple(round(v, 3) for v in s1.robot.base), "跌倒" if s1.robot_fallen else "")
    print("  接触对（末帧）：", [sorted(c) for c in s1.contacts][:10])


def main(run_dir, *rest):
    states = load(run_dir)
    if not rest or rest[0] == "--summary":
        summary(states)
        return
    spec = load_any_spec(rest[0])        # 原子操作卡、子任务卡、任务卡都行
    bind = json.loads(rest[1]) if len(rest) > 1 else {}
    contract = AssetContract.load(os.environ.get("BMK_CONTRACT") or ROOT / "contracts/placeholder_geniesim.yaml")   # G1 回合：contracts/kosmo_g1.yaml
    meta = Path(run_dir) / "meta.json"
    if meta.exists() and json.loads(meta.read_text()).get("control_hz"):
        contract.control_hz = float(json.loads(meta.read_text())["control_hz"])   # 时限按控制步数换算
    j = make_judge(spec, {**bind, "difficulty": bind.get("difficulty", {})}, contract)
    for s in states:
        if j.step(s):
            break
    print(json.dumps(j.result(), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main(*sys.argv[1:])
