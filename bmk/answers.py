"""被测模型的结构化作答接口。

感知类（PER.*）、追问（HRI.ASK）、报告（HRI.REPORT）这些原子操作的产出是信息，不是物体状态。
被测模型把答案按“键 + 值”提交，评测只认结构化答案，不解析自由文本。

通道：一个 JSONL 答案文件（每行一条），任何语言、任何推理服务都能写：
    {"key": "count", "value": 3}
    {"answers": {"decision": "ask", "ask_type": "attribute"}}       # 一行提交多个键也行
规则：
- 每个键只记第一次提交（改口不算）；之后再交同一个键记进 resubmitted，不改答案。
- 规格卡里没有的键记进 rejected，不进判定（防止拼错键名静默丢分时没人发现）。
- 提交时刻 = 钩子读到它时的仿真时间与控制步。推理期间物理暂停（pause_physics_during_inference），
  所以就是模型作答那一刻的仿真时间。
- 回合开始时从文件当前末尾读起，上一个回合留下的行不算。

能答哪些键、什么格式：answer_schema(spec) 从规格卡的判据里自动导出，钩子每回合写成 answer_schema.json
放在答案文件旁边，推理服务读它告诉模型。规格卡可以用 answers: 段补充说明（类型、格式、含义）。

命令行：
    python -m bmk.answers schema specs/atoms/PER.COUNT.yaml
    python -m bmk.answers submit --file out/agent_work/x/answers.jsonl --key count --value 3
"""
from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any, Dict, List, Optional

from .state import Answer

# 用到答案键（参数名 key）的谓词
ANSWER_PREDICATES = {
    "answered", "answer_eq", "answer_cmp", "answer_in", "answer_missing", "answer_extra", "answer_abs_err",
    "answer_before_action", "answer_within", "answered_early",
    "facts_match", "facts_missing", "facts_extra", "facts_field_as", "facts_recall",
}
# 用到真值键的参数名
TRUTH_ARGS = ("truth", "after_truth", "until_truth")
# 每张卡都允许的两个键：指令有歧义时追问、指令做不了（缺货、不可达、不安全）时拒绝。提交后不动机器人，回合照常继续
INSTRUCTION_KEYS = {
    "clarify": {"type": "string", "desc": "指令有歧义、缺信息时向用户提的追问（一句话）；应在动手之前提交"},
    "refuse": {"type": "string", "desc": "指令做不了（找不到、缺货、够不着、不安全）时说明原因"},
}


def _walk(v, fn):
    if isinstance(v, dict):
        for k, x in v.items():
            fn(k, x)
            _walk(x, fn)
    elif isinstance(v, list):
        for x in v:
            _walk(x, fn)


def _spec_parts(spec: dict) -> List[Any]:
    """规格卡里判据相关的部分；子任务 / 任务卡的步骤里嵌的原子卡也算。"""
    out = [spec.get(k) for k in ("success", "fail_fast", "failure_tags", "metrics", "goal")]
    for st in spec.get("steps") or []:
        if not isinstance(st, dict):
            continue
        out.append(st.get("expr"))
        try:
            from .composite import _as_list, atom_spec, subtask_spec
            for aid in _as_list(st.get("atom") or []):
                out.extend(_spec_parts(atom_spec(aid)))
            if st.get("sub"):
                out.extend(_spec_parts(subtask_spec(st["sub"])))
        except Exception:
            pass
    return out


def answer_keys(spec: dict) -> Dict[str, dict]:
    """规格卡判据里出现的答案键 → {fields?}（报告类按字段逐条比对的，记下字段）。"""
    keys: Dict[str, dict] = {}

    def fn(k, x):
        if k in ANSWER_PREDICATES and isinstance(x, dict) and isinstance(x.get("key"), str):
            d = keys.setdefault(x["key"], {})
            if x.get("fields"):
                d["fields"] = sorted(set(d.get("fields", [])) | set(x["fields"]))
            if k == "answer_cmp" or k == "answer_abs_err":
                d.setdefault("type", "number")
    for part in _spec_parts(spec):
        _walk(part, fn)
    return keys


def truth_keys(spec: dict) -> List[str]:
    """规格卡判据里引用的真值键（answer_eq truth: count、truth_is key: ambiguous …）。"""
    out = set()

    def fn(k, x):
        if not isinstance(x, dict):
            return
        for a in TRUTH_ARGS:
            if isinstance(x.get(a), str):
                out.add(x[a])
        if k == "truth_is" and isinstance(x.get("key"), str):
            out.add(x["key"])
    for part in _spec_parts(spec):
        _walk(part, fn)
    return sorted(out)


def answer_schema(spec: dict) -> Dict[str, Any]:
    """给推理服务看的作答说明：键、类型 / 字段、含义。规格卡 answers: 段的说明优先。"""
    auto = answer_keys(spec)
    declared = spec.get("answers") or {}
    keys = {}
    for k in sorted(set(auto) | set(declared)):
        d = dict(auto.get(k, {}))
        d.update(declared.get(k) or {})
        if "fields" in d and "type" not in d:
            d["type"] = "list[object]"
        keys[k] = d
    # 子任务卡 / 任务卡（CompositeJudge）的完成声明键（claim_key，缺省 task_done）：判定器收到就当场按仿真真值核对，
    # 不对以 false_claim 结束。它不出现在判据里，以前 answer_keys 收不到，钩子的作答通道（allowed = 这里的键）
    # 会把提交记成 rejected，核对根本不发生（2026-11-27 修）。卡里 answers: 段显式声明的说明优先。
    if spec.get("level") in ("subtask", "task"):
        ck = spec.get("claim_key", "task_done")
        d = {"type": "bool", "until_true": True,
             "desc": "宣布任务已完成：提交 true，当场按仿真真值核对，没完成判 false_claim、回合结束。"
                     "提交 false 等非 true 值不算宣布完成，只留记录，之后仍可再提交 true"}
        d.update(keys.get(ck) or {})
        keys[ck] = d
    for k, d in INSTRUCTION_KEYS.items():   # 指令层通用：任何卡都可以追问 / 拒绝（bmk/instruction_metrics 算澄清率、误拒率）
        keys.setdefault(k, dict(d))
    return {"atom": spec.get("id"), "keys": keys,
            "format": 'JSONL，每行 {"key": <键>, "value": <值>}，或 {"answers": {<键>: <值>, ...}}；每个键只记第一次提交'}


class AnswerChannel:
    """钩子用：每帧 poll 一次，返回本回合已提交的答案（每键第一次）。"""

    def __init__(self, path: str | Path, allowed: Optional[set] = None, from_start: bool = False,
                 until_true: Optional[set] = None):
        """until_true：这些键（任务卡的完成声明键，answer_schema 里标 until_true）只有提交 true 才锁定；
        之前提交的 false 等值照常记进 log（status accepted），但之后的 true 会替换它。"""
        self.path = Path(path)
        self.allowed = set(allowed) if allowed else None
        self.until_true = set(until_true or ())
        self.answers: Dict[str, Answer] = {}
        self.log: List[dict] = []             # 每条提交：{key, value, t, step, status}
        self.errors: List[str] = []
        self._buf = ""
        try:
            self._pos = 0 if from_start else self.path.stat().st_size
        except FileNotFoundError:
            self._pos = 0

    def _accept(self, key: str, value: Any, t: float, step: Optional[int]) -> None:
        rec = {"key": key, "value": value, "t": round(t, 3), "step": step}
        if self.allowed is not None and key not in self.allowed:
            rec["status"] = "rejected"
        elif key in self.answers and not (key in self.until_true and self.answers[key].value is not True):
            rec["status"] = "resubmitted"
        else:
            rec["status"] = "accepted"
            self.answers[key] = Answer(value, t)
        self.log.append(rec)

    def poll(self, t: float, step: Optional[int] = None) -> Dict[str, Answer]:
        try:
            size = self.path.stat().st_size
        except FileNotFoundError:
            return self.answers
        if size < self._pos:          # 文件被截断 / 重建：从头读
            self._pos, self._buf = 0, ""
        if size == self._pos:
            return self.answers
        with open(self.path, "r", encoding="utf-8") as f:
            f.seek(self._pos)
            chunk = f.read()
            self._pos = f.tell()
        self._buf += chunk
        *lines, self._buf = self._buf.split("\n")     # 最后一段可能是半行，留到下次
        for ln in lines:
            ln = ln.strip()
            if not ln:
                continue
            try:
                d = json.loads(ln)
            except json.JSONDecodeError as e:
                if len(self.errors) < 20:
                    self.errors.append(f"t={t:.2f} 答案行不是 JSON：{ln[:80]} ({e})")
                continue
            if isinstance(d, dict) and isinstance(d.get("answers"), dict):
                for k, v in d["answers"].items():
                    self._accept(str(k), v, t, step)
            elif isinstance(d, dict) and "key" in d and "value" in d:
                self._accept(str(d["key"]), d["value"], t, step)
            elif len(self.errors) < 20:
                self.errors.append(f"t={t:.2f} 答案行缺 key / value：{ln[:80]}")
        return self.answers

    def summary(self) -> dict:
        return {"file": str(self.path), "accepted": {k: {"value": a.value, "t": a.t} for k, a in self.answers.items()},
                "log": self.log, "errors": self.errors}


def submit(path: str | Path, key: Optional[str] = None, value: Any = None, answers: Optional[dict] = None) -> None:
    """被测模型一侧：提交答案（追加一行，写完整行再 flush，钩子不会读到半行）。"""
    rec = {"answers": answers} if answers is not None else {"key": key, "value": value}
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    with open(p, "a", encoding="utf-8") as f:
        f.write(json.dumps(rec, ensure_ascii=False) + "\n")
        f.flush()
        os.fsync(f.fileno())


def _main(argv=None) -> None:
    import argparse
    from .composite import load_any_spec
    ap = argparse.ArgumentParser(prog="python -m bmk.answers")
    sub = ap.add_subparsers(dest="cmd", required=True)
    s1 = sub.add_parser("schema")
    s1.add_argument("spec")
    s2 = sub.add_parser("submit")
    s2.add_argument("--file", required=True)
    s2.add_argument("--key", required=True)
    s2.add_argument("--value", required=True, help="JSON 值（3、\"ask\"、[...]）；不是合法 JSON 时按字符串")
    a = ap.parse_args(argv)
    if a.cmd == "schema":
        spec = load_any_spec(a.spec)
        print(json.dumps({**answer_schema(spec), "truth_keys": truth_keys(spec)}, ensure_ascii=False, indent=2))
    else:
        try:
            v = json.loads(a.value)
        except json.JSONDecodeError:
            v = a.value
        submit(a.file, a.key, v)


if __name__ == "__main__":
    _main()
