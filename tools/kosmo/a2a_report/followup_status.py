"""报告里“本轮没跑某项跟进”时，说清楚为什么（12-09：G1 验证批次用 ROBUST=0 关了扰动集，报告却写“这批早于自动跟进”）。

数据：<数据目录>/followups.json（bmk.sh report 从 <链式输出>/followup/followups.json 拷来），其中 switches 记着
跟进启动时各开关的取值（diag_followup.sh 写）。三种情况：
  - 没有 followups.json：这批没起自动跟进（早于该功能，或 DIAG_FOLLOWUP=0）
  - 有 switches 且该开关是 0：跑的时候用 <开关>=0 关掉了
  - 有 followups.json 但没记这个开关：这批的跟进代码还没有这一项
"""
from __future__ import annotations

import json
from pathlib import Path

NAMES = {"ISOLATION": "子任务隔离", "DIAG": "真值替换 / 难度扫描", "ROBUST": "扰动集", "CORNER": "难例集",
         "CTRACK": "C 轨", "LANG_LADDER": "语言变体"}


def _load(D):
    f = Path(D) / "followups.json"
    try:
        return json.loads(f.read_text(encoding="utf-8")) if f.exists() else None
    except Exception:
        return None


def why_missing(D, *switches) -> str:
    """一句话：这几项为什么没有结果。switches 是开关名（ROBUST、CORNER…），给几个都算同一节。"""
    fu = _load(D)
    what = "、".join(NAMES.get(s, s) for s in switches)
    if fu is None:
        return ("链式跑完没有起自动跟进（批次早于这项功能，或跑时用了 DIAG_FOLLOWUP=0）。"
                f"老批次可用 tools/kosmo/diag_followup.sh launch &lt;批次&gt; 补跑")
    sw = fu.get("switches") or {}
    off = [s for s in switches if str(sw.get(s, "")) == "0"]
    if off:
        return f"这批跑的时候关掉了：{'、'.join(f'{s}=0（{NAMES.get(s, s)}）' for s in off)}"
    if "CTRACK" in switches and (fu.get("ctrack_skip") or "").strip():
        # 原因里有 <链式输出> 这样的尖括号，原样塞进页面会被浏览器当成标签吞掉（12-14 复查）
        import html
        return f"这批开了 C 轨，但没跑成：{html.escape(fu['ctrack_skip'].strip())}"
    if not sw:
        return f"这批的自动跟进里没有{what}：跟进时用的评测代码还没有这一项。可用 tools/kosmo/diag_followup.sh launch &lt;批次&gt; 补跑"
    return f"这批的自动跟进开了{what}，但没有产出结果，看 &lt;链式输出&gt;/followup/followup.log"
