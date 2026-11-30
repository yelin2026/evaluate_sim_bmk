"""被测方宣布“完成 / 放弃”后不空转（从 bmk/adapters/geniesim_launch.py 的 _policy_done 和
tools/nav/a2a_nav_serve.py 的 _policy_done 拷贝）。两半配合，用同一个文件路径：

- agent 端 write_done(path, status, sequence)：规划器宣布完成 / 放弃时写这个文件（JSON：status = complete / abandon）。
  Agent2Act 里对应动作块 metadata.status = planner_complete_unverified / planner_abandoned，见 write_from_chunk。
- 仿真端 install_hook(active, path, grace_s)：钩子看到文件后再给判定 grace_s 仿真秒（缺省 5；K02 成功要台面上保持 1 s
  + 成功保持 2 s）。这期间判定卡判成功就照常成功；到点还没判完就判失败结束回合，
  end_reason = policy_complete_unverified / policy_abandon。

原来 Agent2Act 宣布完成后下发 1000 步原地保持（约 40 仿真秒、P110 上约 18 分钟墙钟），判定没过就再问模型、再保持，
一直空转到 t_max（2026-11-29 十个 K02 回合里 4 个，每个白耗 30–60 min）。修复后回合墙钟中位约 15 min。
"""
from __future__ import annotations

import json
import os
import time


# ---------------- agent 端 ----------------
def write_done(path: str, status: str, sequence=None) -> bool:
    """写完成 / 放弃标志（原子写：.tmp + os.replace）。已存在就不覆盖。返回是否写了。"""
    if not path or os.path.exists(path):
        return False
    with open(path + ".tmp", "w") as f:
        json.dump({"status": status, "sequence": sequence, "wall": time.time()}, f)
    os.replace(path + ".tmp", path)
    return True


def write_from_chunk(path: str, chunk, sequence=None) -> bool:
    """Agent2Act 用：动作块 metadata.status 是完成 / 放弃时写标志。"""
    st = (getattr(chunk, "metadata", None) or {}).get("status") if chunk is not None else None
    if st not in ("planner_complete_unverified", "planner_abandoned"):
        return False
    return write_done(path, "complete" if st == "planner_complete_unverified" else "abandon", sequence)


# ---------------- 仿真端（genie_sim 评测钩子） ----------------
def install_hook(active, path, grace_s=5.0):
    """active：评测钩子列表，元素有 .judge（判定器：done / _finish(ok, reason) / ctx.now.t 仿真时间）。"""
    from geniesim_benchmark.plugins.ader.action import common_actions as ca

    upd = ca.StepOut.update
    seen = {}

    def update(self, delta_time):
        if self.is_running() and not self._done_flag and os.path.exists(path):
            j = next((hk.judge for hk in active if getattr(hk, "judge", None) is not None), None)
            now = getattr(getattr(getattr(j, "ctx", None), "now", None), "t", None) if j is not None else None
            if j is not None and not j.done and now is not None:
                if "t0" not in seen:
                    try:
                        seen["status"] = json.load(open(path)).get("status") or "complete"
                    except Exception:
                        seen["status"] = "complete"
                    seen["t0"] = now
                    print(f"[bmk] 被测方宣布 {seen['status']}（t={now:.1f}），再等判定 {grace_s} s", flush=True)
                elif now - seen["t0"] >= grace_s:
                    reason = "policy_abandon" if seen["status"] == "abandon" else "policy_complete_unverified"
                    j._finish(False, reason)
                    self._done_flag = True
                    self.progress_info["SCORE"] = 0
                    print(f"[bmk] 判定 {grace_s} s 内没判成功：{reason}，结束回合", flush=True)
        return upd(self, delta_time)

    ca.StepOut.update = update
    print(f"[bmk] 被测方宣布完成 / 放弃后最多再等 {grace_s} 仿真秒：{path}", flush=True)
