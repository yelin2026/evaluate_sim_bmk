"""看一批 A 轨回合跑到哪了：每个回合的技能调用 / 结果 / 导航 / 判定结果 / 当前门角度。只用标准库。

  python3 tools/tracks/peek_run.py <run 输出目录> [--trace]
"""
import glob
import json
import os
import subprocess
import sys


def main(run, trace=False):
    for d in sorted(glob.glob(f"{run}/*/")):
        if not os.path.exists(f"{d}/start_epoch"):
            continue
        print(f"== {os.path.basename(d.rstrip('/'))}")
        if os.path.exists(f"{d}/preflight_failed"):
            print("   PREFLIGHT", open(f"{d}/preflight_failed").read()[-300:].replace("\n", " | "))
        ev = []
        for name in ("skill_log.jsonl", "nav_log.jsonl"):
            p = f"{d}/{name}"
            if not os.path.exists(p):
                continue
            for ln in open(p, errors="replace"):
                try:
                    e = json.loads(ln)
                except ValueError:
                    continue
                e["_src"] = name
                ev.append(e)
        ev.sort(key=lambda e: e.get("wall", 0))
        for e in ev:
            k = e.get("event")
            if e["_src"] == "nav_log.jsonl":
                if k in ("job_start", "job_finished"):
                    print(f"   nav {k} {e.get('label') or ''} {e.get('status') or ''} {e.get('reason') or ''}")
            elif k == "issued":
                extra = ""
                r = e.get("resolved") or {}
                for item in (r if isinstance(r, list) else [r]):          # 原子操作串：[{名字: 解析结果}, …]
                    rr = next(iter(item.values())) if isinstance(item, dict) and len(item) == 1 else item
                    if isinstance(rr, dict) and rr.get("surface"):
                        sf = rr["surface"]
                        extra += f" surface={sf.get('kind')} n={sf.get('n')} edges={sf.get('edges')}"
                print(f"   issued {e.get('skill')} gt={e.get('gt') or ''}{extra}")
            elif k == "sequence_finished":
                print(f"   => {e.get('skills')} {e.get('result')} step={e.get('failed_step') or ''} wall={e.get('wall_s')}")
            elif k == "finished":
                print(f"   finished {e.get('step') or ''} {e.get('skill')} {e.get('result')} {e.get('reason') or ''} "
                      f"{(e.get('message') or '')[:220]} chunks={e.get('chunks')} wall={e.get('wall_s')}"
                      + (f" drift={e['base_drift_max']}" if e.get("base_drift_max") else ""))
                if trace and e.get("trace"):
                    print("     trace", json.dumps(e["trace"])[:800])
            elif k in ("gt_error",):
                print(f"   {k} {e.get('skill')} {e.get('error')}")
        r = glob.glob(f"{d}/hook/*/result.json")
        if r:
            x = json.load(open(r[0])).get("result") or {}
            print("   RESULT", x.get("success"), x.get("end_reason"),
                  [(c["id"], c.get("achieved_t")) for c in x.get("checkpoints") or []])
        s = glob.glob(f"{d}/hook/*/states.jsonl")
        if s:
            last = subprocess.run(["tail", "-1", s[0]], capture_output=True, text=True).stdout
            try:
                st = json.loads(last)
                doors = {k: round(v, 1) for k, v in (st.get("joints") or {}).items() if k.endswith(".door")
                         and abs(v) > 0.05}                       # 度
                print(f"   t={st.get('t')} doors={doors} fallen={st.get('robot_fallen')}")
            except ValueError:
                pass


if __name__ == "__main__":
    main(sys.argv[1], "--trace" in sys.argv)
