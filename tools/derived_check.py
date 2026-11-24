"""离线重算派生关系（bmk/derived.py）：读录下的回合 states.jsonl，用指定契约逐帧重算，打印挂上 / 插入 / 盖上 / 扫码 / 按键 / 门锁的变化。

    python3 tools/derived_check.py out/runs_probe/<回合>/<子目录> [--contract contracts/x.yaml] [--json]

用途：同一回合换契约做对照（比如把条码面法向反过来，应扫不到），或资产标注改了以后重判旧回合。
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from bmk.contract import AssetContract  # noqa: E402
from bmk.derived import DerivedRelations  # noqa: E402
from bmk.state import state_from_dict  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("run")
ap.add_argument("--contract", default=str(ROOT / "contracts/placeholder_geniesim.yaml"))
ap.add_argument("--json", action="store_true")
a = ap.parse_args()
c = AssetContract.load(a.contract)
d = DerivedRelations(c)
prev, events, last = {}, [], None
for ln in open(Path(a.run) / "states.jsonl", encoding="utf-8"):
    s = state_from_dict(json.loads(ln))
    for k in ("hung", "insertions", "caps", "presses"):     # 用新契约重算，不沿用录下的值
        getattr(s, k).clear()
    s.scans, s.latched = [], set()
    d.update(s)
    cur = {"hung": dict(s.hung), "insertions": dict(s.insertions), "caps": dict(s.caps),
           "scans": [list(x) for x in s.scans], "presses": dict(s.presses), "latched": sorted(s.latched)}
    for k, v in cur.items():
        if v != prev.get(k):
            events.append({"t": s.t, k: v})
    prev, last = cur, s
if a.json:
    print(json.dumps({"events": events, "final": prev}, ensure_ascii=False, indent=1))
else:
    for e in events:
        print(json.dumps(e, ensure_ascii=False)[:260])
    print("最终：", json.dumps(prev, ensure_ascii=False)[:600])
