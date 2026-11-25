"""Write kosmo/splits.yaml from the physics validation report(s) (BMK 3).

    python3 kosmo/make_splits.py <validate report.json>... [--n-eval 20] [--out kosmo/splits.yaml]

Reports are read in order; for the same variant a later report wins (re-validation after a fix).

Held-out layouts and the train seed range are fixed below; eval seeds per layout = the first n_eval seeds (ascending)
whose variant passed validate_variants.py. Train seeds start at TRAIN_SEED_FROM, so they never collide with eval seeds;
a training pipeline generates them on demand with variants.py and should validate them the same way (or just drop the
rejected ones).
"""
import argparse
import json
from collections import defaultdict
from pathlib import Path

import yaml

HELD_OUT = {  # one layout per task: a new combination whose parts are all covered by the train layouts
    "open_microwave": ["L4"],          # T07 table, door +X (orientation seen in L3/T08, table not seen)
    "move_orange_to_table": ["L4"],    # orange mid-counter by the sink -> T08 table (spot and table not in train)
    "cart_drinks_to_cart": ["L4"],     # booth table T08, shuffled order (booth-table approach seen in L3/T07)
}
LAYOUTS = ["L0", "L1", "L2", "L3", "L4"]
FIXED = {"move_orange_to_table"}  # user decision 2026-11-25: K02 uses the 5 hand layouts only, no seeded variants
TRAIN_SEED_FROM = 1000

ap = argparse.ArgumentParser()
ap.add_argument("reports", nargs="+")
ap.add_argument("--n-eval", type=int, default=20)
ap.add_argument("--out", default=str(Path(__file__).resolve().parent / "splits.yaml"))
a = ap.parse_args()

passed = defaultdict(set)
tested = defaultdict(set)
why = defaultdict(dict)  # (task, layout) -> seed -> reasons of its latest record
base = {}
for rp in a.reports:
    for r in json.load(open(rp)):
        u = Path(r["usd"])
        if u.parent.name != "variants":  # an unperturbed layout
            base[(u.parent.name, u.stem)] = r.get("ok")
            continue
        L, s_ = u.stem.split("_s")
        r["task"], r["layout"], r["seed"] = u.parent.parent.name, L, int(s_)  # also for crash records
        k = (r["task"], r["layout"])
        tested[k].add(r["seed"])
        passed[k].discard(r["seed"])  # a later report (re-validation after a fix) overrides an earlier one
        rs = why[k][r["seed"]] = []
        if r.get("ok"):
            passed[k].add(r["seed"])
            continue
        for n, o in r.get("objects", {}).items():
            if not o.get("stable") or not o.get("upright"):
                kind = "Distractor" if n.startswith("Distractor") else n
                if o.get("joint_motion_deg", 0) >= 5.0 and (o.get("drift_mm") or 0) < 5.0:
                    rs.append(f"{kind}:joint")
                else:
                    rs.append(f"{kind}:drift")
        for pn in r.get("penetrations", []):
            rs.append("penetration:" + ("Distractor" if pn["b"].startswith("Distractor") else pn["b"].rsplit("/", 1)[-1]))
        if "error" in r:
            rs.append("error")

print(f"{'task':24s} {'L':3s} base  pass/tested  reject%  reasons")
tot_p = tot_t = 0
for (task, L) in sorted(tested):
    n_t, n_p = len(tested[(task, L)]), len(passed[(task, L)])
    tot_t += n_t
    tot_p += n_p
    cnt = defaultdict(int)
    for rs in why[(task, L)].values():
        for x in set(rs):
            cnt[x] += 1
    print(f"{task:24s} {L:3s} {str(base.get((task, L), '-')):5s} {n_p:3d}/{n_t:<3d}       {100 * (1 - n_p / n_t):5.1f}  "
          + ", ".join(f"{k} {v}" for k, v in sorted(cnt.items(), key=lambda x: -x[1])))
if tot_t:
    print(f"total {tot_p}/{tot_t} pass, reject rate {100 * (1 - tot_p / tot_t):.1f}%")

doc = {"version": 1,
       "variant_usd": "tasks/{task}/variants/{layout}_s{seed:04d}.usda",
       "runner_level": "variants/{layout}_s{seed:04d}",
       "notes": "seeds are variants.py seeds; eval seeds passed the physics check (kosmo/validate_variants.py); "
                "train seeds are any seed >= train.seeds.from, generated on demand; unperturbed layouts = tasks/<task>/<L>.usda; "
                "fixed_layouts: true = no variants, train / eval on the unperturbed layouts (--level <L>)",
       "tasks": {}}
short = []
for task, held in HELD_OUT.items():
    train_L = [L for L in LAYOUTS if L not in held]
    if task in FIXED:  # run tasks/<task>/<L>.usda as is (--level L2)
        doc["tasks"][task] = {"fixed_layouts": True, "train": {"layouts": train_L},
                              "eval": {"seen_layout": {"layouts": list(train_L)}, "unseen_layout": {"layouts": list(held)}}}
        continue
    ev = {}
    for group, Ls in (("seen_layout", train_L), ("unseen_layout", held)):
        g = {"layouts": list(Ls), "seeds": {}}
        for L in Ls:
            ok = sorted(passed[(task, L)])[:a.n_eval]
            if len(ok) < a.n_eval:
                short.append(f"{task} {L}: only {len(ok)} passing seeds of {len(tested[(task, L)])} tested")
            g["seeds"][L] = ok
        ev[group] = g
    doc["tasks"][task] = {"train": {"layouts": train_L, "seeds": {"from": TRAIN_SEED_FROM}}, "eval": ev}


class Flow(yaml.SafeDumper):
    pass


def _list(d, v):
    return d.represent_sequence("tag:yaml.org,2002:seq", v, flow_style=True)


Flow.add_representer(list, _list)
head = ("# Train / eval split of the Kosmo G1 tasks (BMK 3). Written by kosmo/make_splits.py from the physics check.\n"
        "# eval.seen_layout   = train layouts, unseen seeds (in-distribution)\n"
        "# eval.unseen_layout = held-out layout(s), never used for training\n"
        "# run one episode: tools/g1/run_episode.py --task <task> --level variants/<L>_s<seed:04d>\n")
Path(a.out).write_text(head + yaml.dump(doc, Dumper=Flow, sort_keys=False, allow_unicode=True, width=140))
print("wrote", a.out)
for s in short:
    print("WARNING", s)
