"""Agent2Act 的三处修正，减少“整次退回、让模型重想”：所有模型（Gemini / Anthropic / OpenAI 接口）、所有机型同一份，由各机型的
启动脚本串在 Agent2Act 前面；Agent2Act 和 g2_agent 的源码都不动。A2A_REPLAN_FIX=0 关掉（复现旧成绩用）。

1. 关节限位误判。IK 的解可以正好落在限位上，插值 a + (b - a) * 1.0 的舍入误差让最后一步比限位多出约 1e-16，校验器按
   “lower <= value <= upper” 判整个动作超限（"joint limit exceeded at step 44"）。合法的目标被退回，模型还据此去改姿态。
   改：IK 搜索的解离限位至少 INSET（1e-9 rad，远小于 IK 容差 1e-4）。限位本身不变。
2. 查询次数的口径。给模型的说明是 "at most 2 tool rounds per decision"，代码却按总次数 2 算，一轮里查两个相机再补一次就整次作废。
   改：按轮数算，和说明一致；一轮里的几个查询依次回答，第 2 轮之后不再开放工具，模型必须给出决策。
3. 说明里补一句接口事实：一轮可以放几个查询，一轮是一次模型请求。不写该怎么用。

用法（工作目录 = Agent2Act）：a2a_replan_fix.py <serve 脚本 | -m 模块> --config … --port …；可以再套在 a2a_usage_serve.py 里面。

每处都核对原文，Agent2Act 换了版本对不上就直接报错，不会悄悄失效。
"""
from __future__ import annotations

import inspect
import os
import runpy
import sys
import textwrap

INSET = 1e-9                       # rad
MAX_CALLS_PER_ROUND = 8            # 防失控，正常用不到
VERSION = "replan-fix-1"
ROUND_FACT = (" One round may contain several calls (for example one per camera); all of them are answered together, and "
              "each round is one more model request.")


def _swap(src, pairs, where):
    for a, b in pairs:
        if src.count(a) != 1:
            raise RuntimeError(f"Agent2Act changed, a2a_replan_fix.py no longer fits {where} ({src.count(a)}x): {a[:80]!r}")
        src = src.replace(a, b)
    return src


def _patch_method(module, cls, name, pairs):
    src = _swap(textwrap.dedent(inspect.getsource(getattr(cls, name))), pairs, f"{cls.__name__}.{name}")
    ns = {}
    exec(compile(src, f"<a2a_replan_fix: {cls.__name__}.{name}>", "exec"), module.__dict__, ns)
    setattr(cls, name, ns[name])


def patch_joint_bounds():
    import agent2act.adapters.kinematics.numerical as N
    search = N.NumericalIK._search

    def inset(self, target, q, body, side):
        out, error, n = search(self, target, q, body, side)
        out = list(out)
        for i in self.indices[side]:
            lo, hi = self.bounds[i]
            if hi - lo > 4 * INSET:
                out[i] = min(hi - INSET, max(lo + INSET, out[i]))
        return out, error, n

    N.NumericalIK._search = inset


def patch_tool_rounds():
    import agent2act.adapters.planners.anthropic as A
    import agent2act.adapters.planners.embodied as E
    import agent2act.adapters.planners.gemini as G
    over = f"turn == 2 or len(calls) > {MAX_CALLS_PER_ROUND}"
    _patch_method(G, G.GeminiPlanner, "_tool_decision_response", [
        ("if tool_calls + len(calls) > 2:", f"if {over}:"), ("if tool_calls == 2:", "if turn == 1:")])
    _patch_method(A, A.AnthropicPlanner, "_tool_decision_response", [
        ("if turn == 2 or tool_calls + len(calls) > 2:", f"if {over}:"), ("if tool_calls == 2:", "if turn == 1:")])
    _patch_method(E, E.EmbodiedPlanner, "_tool_decision_response", [
        ("if turn == 2 or len(calls) > 1:", f"if {over}:"),
        ("        call = calls[0]\n", "        for call in calls:\n            self._check_geometry_call(call)\n"),
        ('        if call.get("name") not in {s["name"] for s in self._geometry_tools()} or not isinstance(\n'
         '            call.get("call_id"), str\n'
         '        ):\n'
         '            raise ContractError("unsupported geometry tool call")\n', ""),
        ("result = self._execute_geometry_call(call, observation)",
         "results = [(c, self._execute_geometry_call(c, observation)) for c in calls]"),
        ('                {\n'
         '                    "type": "function_call_output",\n'
         '                    "call_id": call["call_id"],\n'
         '                    "output": json.dumps(result, allow_nan=False),\n'
         '                },\n',
         '                *({"type": "function_call_output", "call_id": c["call_id"],\n'
         '                   "output": json.dumps(r, allow_nan=False)} for c, r in results),\n'),
    ])

    def check(self, call):
        if call.get("name") not in {s["name"] for s in self._geometry_tools()} or not isinstance(call.get("call_id"), str):
            raise E.ContractError("unsupported geometry tool call")

    E.EmbodiedPlanner._check_geometry_call = check

    # 一轮多个查询：三种接口一样放开（Gemini 本来就允许）
    e_body, a_body = E.EmbodiedPlanner._request_body, A.AnthropicPlanner._request_body

    def embodied_body(self, content):
        body = e_body(self, content)
        if "parallel_tool_calls" in body:
            body["parallel_tool_calls"] = True
        return body

    def anthropic_body(self, content):
        body = a_body(self, content)
        if body.get("tool_choice", {}).get("disable_parallel_tool_use"):
            body["tool_choice"] = {"type": "auto"}
        return body

    E.EmbodiedPlanner._request_body, A.AnthropicPlanner._request_body = embodied_body, anthropic_body
    old = "at most 2 tool rounds per decision."
    E.RAW_DEPTH_INSTRUCTIONS = _swap(E.RAW_DEPTH_INSTRUCTIONS, [(old, old + ROUND_FACT)], "RAW_DEPTH_INSTRUCTIONS")


def install() -> bool:
    if os.environ.get("A2A_REPLAN_FIX", "1") == "0":
        return False
    patch_joint_bounds()
    patch_tool_rounds()
    print(f"a2a_replan_fix: {VERSION} installed", flush=True)
    return True


def diagnostics_off() -> bool:
    """不让模型在每次决策后面再写一份诊断说明（Agent2Act 的 diagnostic_mode）。它不参与控制，却占回答文字的七成：同一批请求出决策
    45 s -> 20 s，首选动作的差别在模型自己的随机波动以内（2026-12-16，用户定：所有模型一律关）。配置文件里写 true 也按关处理，
    免得各机型、各模型不一致；A2A_DIAGNOSTICS=1 时按配置文件。"""
    if os.environ.get("A2A_DIAGNOSTICS", "0") == "1":
        return False
    import agent2act.adapters.planners.responses as R
    init = R.ResponsesPlanner.__init__
    if "diagnostic_mode" not in inspect.signature(init).parameters:
        raise RuntimeError("Agent2Act changed: ResponsesPlanner has no diagnostic_mode")

    def quiet(self, *a, **k):
        k["diagnostic_mode"] = False
        init(self, *a, **k)

    R.ResponsesPlanner.__init__ = quiet
    print("a2a_replan_fix: diagnostics report off", flush=True)
    return True


def main():
    sys.path.insert(0, "src")
    install()
    diagnostics_off()
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import a2a_arc
    a2a_arc.install()             # 绕轴转动的动作；A2A_ARC=1 才装
    rest = sys.argv[1:]
    if rest[0] == "-m":
        sys.argv = rest[1:]
        runpy.run_module(rest[1], run_name="__main__", alter_sys=True)
    else:
        sys.argv = rest
        runpy.run_path(rest[0], run_name="__main__")


if __name__ == "__main__":
    main()
