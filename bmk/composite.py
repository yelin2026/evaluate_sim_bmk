"""Subtask（子任务）与 Task（任务）判定：同一套 J1–J4，把成功条件换成一串检查点。

配置（specs/subtasks/ST*.yaml、specs/tasks/T*.yaml）与原子操作卡同形：params / init / difficulty / instructions /
violations 完全一样（初始化、回合采样直接复用），另有：

  level: subtask | task
  steps:              检查点，按列出顺序编号
    - id: grasp
      atom: GRASP.OPEN            # 或 [GRASP.OPEN, GRASP.CLUTTER]：二选一，任一达成即可
      with: {obj: $obj}           # 原子操作参数 ← 本卡参数（$参数 / $参数.部位 / 字面值）；枚举参数不给时取第一个值
      keep_until: place           # 持续：达成后 keep 表达式要一直成立，直到 place 开始成立（end = 到回合结束）；
                                  #       不成立超过 keep_grace_s 记一次丢失，之后重新成立记一次恢复
      keep: {holding: {obj: $obj}}   # 持续的是什么（本卡参数命名空间），缺省就是检查点自己的谓词。
                                  #       例：抓取检查点要求“抬起 ≥ 5 cm”，但要保持的只是“拿着”
      optional: true              # 规格里带方括号的“视场景才需要”：不计入进度分母，也不是成功的必要条件
      scored: false               # 只记录、不计分（如需要结构化作答的感知步骤，不同被测模型不一定作答）
      progress_only: true         # 只计进度：计入进度分母，但不是成功的必要条件，也不挡 sequential 的后续检查点
                                  #       （如 K01 的“夹爪碰到微波炉”：门用手腕推开也算成功，没碰到只少进度分）
      hold_s: 1.0                 # 达成要连续成立多久。缺省：有 keep_until 的中间检查点为 0（成立即达成，之后由持续检查
                                  #       管“别丢”，不要求原地停够原子操作卡的 t_hold）；其余取原子操作卡的 t_hold
    - id: put
      sub: ST07                   # 只在任务卡里：展开一个子任务的全部检查点（id 加前缀 put.），with 映射子任务参数
      foreach: {var: item, in: items}   # 对列表参数逐个展开（id 加 #1、#2 …），with 里可用 $item
    - id: door_closed
      expr: {joint_le: {joint: $fridge.door, deg: 3}}   # 不对应原子操作的检查点：直接写表达式（本卡参数命名空间）
  goal: 表达式           子目标 / 任务目标谓词，在本卡参数命名空间求值；可用 step_ok / step_done / step_lost
  t_max / t_hold         goal 的时限与保持（J2 / J3）
  order: sequential | any   子任务缺省 sequential（前一个必需检查点达成后，后一个才开始算），任务缺省 any
  claim_key: task_done   被测系统用这个答案键宣布完成（只认 true）：当场按仿真真值核对，不以自报为准；
                         提交 false 等非 true 值不算宣布完成，只在作答记录里留痕
  keep_grace_s: 1.0      持续检查的宽限：松手后接着就开始下一步（放进去、落稳）不算丢失

判定：
- 成功 = goal 连续成立 t_hold ∧ 所有必需检查点（progress_only 的除外）都达成过 ∧ keep_until: end 的检查点此刻仍成立 ∧ 全程无致命违规（J4）。
- 进度分 = 达成过的必需计分检查点数 ÷ 必需计分检查点总数；每个检查点只在首次达成时给分。
- 首个失败步骤 = 按列出顺序第一个没达成的必需检查点；同时在它的绑定下求它原子操作卡的失败标签。
"""
from __future__ import annotations

import copy
import re
from pathlib import Path
from typing import Any, Dict, List, Optional

from .contract import AssetContract
from .judge import related_ids, AtomJudge
from .related import check_related, spec_related
from .monitors import build_monitors
from .predicates import EvalContext, ExprError, check_expr, eval_expr, warm_scans
from .spec import ROOT, SpecError, load_spec, load_yaml
from bmk.tmax import effective as _tmax

SAFETY_EVENTS = {"fallen", "collision_human", "human_contact_force", "finger_contact", "damage"}
LEVELS = ("subtask", "task")
_REF = re.compile(r"^\$([a-z_][a-z0-9_]*)(\.(.+))?$")
_ATOM_CACHE: Dict[str, dict] = {}
_SUB_CACHE: Dict[str, dict] = {}


# ======================= 加载与校验 =======================
def atom_spec(aid: str) -> dict:
    if aid not in _ATOM_CACHE:
        p = ROOT / "specs/atoms" / f"{aid}.yaml"
        if not p.exists():
            raise SpecError(f"没有原子操作卡 {aid}")
        _ATOM_CACHE[aid] = load_spec(p)
    return _ATOM_CACHE[aid]


def subtask_spec(sid: str) -> dict:
    if sid not in _SUB_CACHE:
        p = ROOT / "specs/subtasks" / f"{sid}.yaml"
        if not p.exists():
            raise SpecError(f"没有子任务卡 {sid}")
        _SUB_CACHE[sid] = load_composite(p)
    return _SUB_CACHE[sid]


def is_composite(spec: dict) -> bool:
    return spec.get("level") in LEVELS


def load_any_spec(path) -> dict:
    """原子操作卡、子任务卡、任务卡都能读；钩子、回放工具用它。"""
    raw = load_yaml(Path(path).read_text(encoding="utf-8"))
    return load_composite(path, raw) if is_composite(raw) else load_spec(path)


def make_judge(spec: dict, bindings: Dict[str, Any], contract: AssetContract):
    return CompositeJudge(spec, bindings, contract) if is_composite(spec) else AtomJudge(spec, bindings, contract)


def load_composite(path, raw: Optional[dict] = None) -> dict:
    import json
    import jsonschema
    spec = raw if raw is not None else load_yaml(Path(path).read_text(encoding="utf-8"))
    schema = json.loads((ROOT / "schema/composite_spec.schema.json").read_text(encoding="utf-8"))
    try:
        jsonschema.validate(spec, schema)
    except jsonschema.ValidationError as e:
        loc = "/".join(str(p) for p in e.absolute_path)
        raise SpecError(f"{spec.get('id', '?')}: {loc}: {e.message}") from None
    validate_composite(spec)
    return spec


def validate_composite(spec: dict) -> None:
    sid = spec["id"]
    levels = {len(v) for v in (spec.get("difficulty") or {}).values()}
    if len(levels) > 1:
        raise SpecError(f"{sid}: difficulty 各轴档数必须相同，现在是 {sorted(levels)}")
    ids = [s["id"] for s in spec["steps"]]
    if len(set(ids)) != len(ids):
        raise SpecError(f"{sid}: 检查点 id 重复")
    for i, st in enumerate(spec["steps"]):
        kinds = [k for k in ("atom", "sub", "expr") if k in st]
        if len(kinds) != 1:
            raise SpecError(f"{sid}.{st['id']}: atom / sub / expr 必须且只能写一个")
        if "sub" in st and spec["level"] != "task":
            raise SpecError(f"{sid}.{st['id']}: 只有任务卡能引用子任务")
        fe = st.get("foreach")
        if fe:
            for p_ in [fe["in"], *(fe.get("zip") or {}).values()]:
                if p_ not in spec["params"]:
                    raise SpecError(f"{sid}.{st['id']}: foreach 引用了不存在的参数 {p_}")
        ku = st.get("keep_until")
        if ku not in (None, "end") and ku not in ids[i + 1:]:
            raise SpecError(f"{sid}.{st['id']}: keep_until 必须是后面的检查点或 end，现在是 {ku}")
        if "atom" in st:
            alts = [atom_spec(aid) for aid in _as_list(st["atom"])]
            unknown = set(st.get("with") or {}) - set().union(*(a["params"] for a in alts)) - {"difficulty"}
            if unknown:
                raise SpecError(f"{sid}.{st['id']}: {st['atom']} 没有参数 {sorted(unknown)}")
            for aid, a in zip(_as_list(st["atom"]), alts):
                missing = [k for k, p in a["params"].items()
                           if p["type"] == "object_ref" and k not in (st.get("with") or {})]
                if missing:
                    raise SpecError(f"{sid}.{st['id']}: {aid} 的对象参数 {missing} 没有给")
        elif "sub" in st:
            sub = subtask_spec(st["sub"])
            missing = [k for k, p in sub["params"].items()
                       if p["type"] in ("object_ref", "object_list") and k not in (st.get("with") or {})]
            if missing:
                raise SpecError(f"{sid}.{st['id']}: {st['sub']} 的对象参数 {missing} 没有给")
        else:
            check_expr(st["expr"], f"{sid}.steps.{st['id']}")
    check_expr(spec["goal"], f"{sid}.goal")
    for name, tag in (spec.get("failure_tags") or {}).items():
        check_expr(tag["when"], f"{sid}.failure_tags.{name}")
    from .monitors import MONITORS
    for v in spec.get("violations") or []:
        name = v if isinstance(v, str) else next(iter(v))
        if name not in MONITORS:
            raise SpecError(f"{sid}: 违规监控 {name} 还没有实现")
    check_related(spec)
    refs = set(ids)
    for st in spec["steps"]:
        if "sub" in st:
            sub = subtask_spec(st["sub"])
            refs |= {f"{st['id']}.{x['id']}" for x in sub["steps"]} | {f"{st['id']}.goal"}
    _check_step_refs(spec, refs)


def _check_step_refs(spec: dict, ids: set) -> None:
    def walk(e):
        if isinstance(e, dict):
            for k, v in e.items():
                if k in ("step_ok", "step_done", "step_lost", "group_ok", "group_done"):
                    if v.get("id") not in ids:
                        raise SpecError(f"{spec['id']}: {k} 引用了不存在的检查点 {v.get('id')}")
                else:
                    walk(v)
        elif isinstance(e, list):
            for x in e:
                walk(x)
    walk([spec["goal"], [t["when"] for t in (spec.get("failure_tags") or {}).values()]])


def _as_list(v) -> list:
    return list(v) if isinstance(v, (list, tuple)) else [v]


# ======================= 展开检查点 =======================
def _subst(v: Any, mapping: Dict[str, Any]) -> Any:
    """把 "$p" / "$p.part" 里的参数 p 换成 mapping[p]（mapping 的值本身是上一层命名空间里的引用或字面值）。"""
    if isinstance(v, dict):
        return {k: _subst(x, mapping) for k, x in v.items()}
    if isinstance(v, list):
        return [_subst(x, mapping) for x in v]
    if isinstance(v, str):
        m = _REF.match(v)
        if m and m.group(1) in mapping:
            base = mapping[m.group(1)]
            if m.group(3) is None:
                return base
            if isinstance(base, str):
                return f"{base}.{m.group(3)}"
            if isinstance(base, dict):          # $difficulty.x
                return base[m.group(3)]
    return v


def _prefix_step_refs(e: Any, prefix: str, gprefix: str) -> Any:
    """子任务被任务卡引用时，它的表达式里的检查点 id 加前缀（foreach 拷贝带 #k），组名加模板前缀。"""
    if isinstance(e, dict):
        out = {}
        for k, v in e.items():
            if k in ("step_ok", "step_done", "step_lost"):
                out[k] = {**v, "id": f"{prefix}{v['id']}"}
            elif k in ("group_ok", "group_done"):
                out[k] = {**v, "id": f"{gprefix}{v['id']}"}
            else:
                out[k] = _prefix_step_refs(v, prefix, gprefix)
        return out
    if isinstance(e, list):
        return [_prefix_step_refs(x, prefix, gprefix) for x in e]
    return e


def _static(v: Any, bindings: Dict[str, Any]) -> Any:
    """展开时就要知道的值（子任务里 foreach 的列表）：只解析整参数引用 $p，其余原样。"""
    if isinstance(v, str):
        m = _REF.match(v)
        if m and m.group(3) is None and m.group(1) in bindings:
            return bindings[m.group(1)]
    return v


def expand_steps(spec: dict, bindings: Dict[str, Any]) -> List[dict]:
    """展开 sub / foreach，得到扁平的检查点列表。with 里的引用已换成本卡参数命名空间下的值，
    foreach 的循环变量换成具体实例 id。每个检查点：{id, kind: atom|expr, atoms, with, expr, ns, hold_s, ...}。"""
    out: List[dict] = []
    for st in spec["steps"]:
        copies = [({}, "")]
        fe = st.get("foreach")
        if fe:
            items = bindings.get(fe["in"]) or []
            zips = {v: bindings.get(p) or [] for v, p in (fe.get("zip") or {}).items()}
            copies = [({fe["var"]: it, **{v: lst[k] for v, lst in zips.items() if k < len(lst)}}, f"#{k + 1}")
                      for k, it in enumerate(items)]
        for extra, suffix in copies:
            sid = f"{st['id']}{suffix}"
            with_ = _subst(copy.deepcopy(st.get("with") or {}), extra)
            if "sub" in st:
                sub = subtask_spec(st["sub"])
                sub_b = {k: _static(v, bindings) for k, v in with_.items()}
                inner = expand_steps(sub, sub_b)
                pre = f"{sid}."
                gpre = f"{st['id']}."
                for s in inner:
                    s = copy.deepcopy(s)
                    s["id"] = pre + s["id"]
                    s["local"] = s["local"]
                    if s.get("keep_until") not in (None, "end"):
                        s["keep_until"] = pre + s["keep_until"]
                    s["with"] = _subst(s["with"], with_)
                    if s["kind"] == "expr":
                        s["expr"] = _prefix_step_refs(s["expr"], pre, gpre)
                        s["ns"] = {k: _subst(v, with_) for k, v in s["ns"].items()}
                    s["keep_ns"] = {k: _subst(v, with_) for k, v in s["keep_ns"].items()}
                    s["required"] = s["required"] and not st.get("optional", False) and st.get("scored", True)
                    s["scored"] = s["scored"] and st.get("scored", True)
                    s["progress_only"] = s.get("progress_only", False) or st.get("progress_only", False)
                    s["group"] = gpre + s["group"]
                    out.append(s)
                # 子任务自己的子目标也作为一个检查点（例如 ST07 要求“容器内原有商品未掉出”）
                out.append({"id": f"{sid}.goal", "kind": "expr", "atoms": [], "with": {}, "keep": None, "keep_ns": {},
                            "expr": _prefix_step_refs(sub["goal"], pre, gpre),
                            "ns": {k: _subst(f"${k}", with_) for k in sub["params"]},
                            "hold_s": float(sub["t_hold"]), "keep_until": st.get("keep_until"),
                            "required": not st.get("optional", False) and st.get("scored", True),
                            "scored": st.get("scored", True), "progress_only": st.get("progress_only", False),
                            "group": st["id"], "local": "goal", "sub": st["sub"]})
                continue
            # required：成功的必要条件、进度分母、首个失败步骤都只看它；optional 或 scored: false 的检查点只记录
            keep = _subst(copy.deepcopy(st["keep"]), extra) if "keep" in st else None
            base = {"id": sid, "with": with_, "keep_until": _keep(st.get("keep_until"), suffix, spec),
                    "keep": keep, "keep_ns": {k: f"${k}" for k in spec["params"]},
                    "required": not st.get("optional", False) and st.get("scored", True),
                    "scored": st.get("scored", True), "progress_only": st.get("progress_only", False),
                    "group": st["id"], "local": st["id"]}
            if "atom" in st:
                atoms = _as_list(st["atom"])
                # 中间结果（会被后一步用掉的）不要求原地保持够 t_hold：串起来做时机器人抓起就走，
                # 2026-11-23 仿真 ST07 实测抬过 5 cm 只持续了 0.15 s 就转去放置。持续由 keep_until 检查
                default_hold = 0.0 if st.get("keep_until") not in (None, "end") else max(
                    float(atom_spec(a)["t_hold"]) for a in atoms)
                hold = st.get("hold_s", default_hold)
                out.append({**base, "kind": "atom", "atoms": atoms, "expr": None, "ns": {}, "hold_s": float(hold)})
            else:
                expr = _subst(copy.deepcopy(st["expr"]), extra)
                out.append({**base, "kind": "expr", "atoms": [], "expr": expr,
                            "ns": {k: f"${k}" for k in spec["params"]},
                            "hold_s": float(st.get("hold_s", 0.0))})
    return out


def _keep(ku: Optional[str], suffix: str, spec: dict) -> Optional[str]:
    """foreach 展开后，keep_until 指向同一份拷贝里的检查点。"""
    if ku in (None, "end") or not suffix:
        return ku
    target = next(s for s in spec["steps"] if s["id"] == ku)
    return f"{ku}{suffix}" if target.get("foreach") else ku


# ======================= 判定 =======================
class _Tracker:
    """一个检查点的 J1 + 去抖 + 保持，外加达成后的持续（keep）跟踪。"""

    def __init__(self, step: dict, ctx: EvalContext):
        self.step, self.ctx = step, ctx
        self.seg_start: Optional[float] = None
        self.last_true: Optional[float] = None
        self.first_t: Optional[float] = None     # 首次达成（保持够 hold_s）
        self.current = False                     # 目前处于“已达成且仍成立”
        self.lost = 0
        self.recovered = 0
        self.lost_open = False                   # 丢了还没恢复
        self.raw = False
        self.ever_raw_t: Optional[float] = None   # 谓词第一次成立（不要求保持）：作为上一步持续的终点
        self.keep_false_since: Optional[float] = None
        self.keep_ok = True
        self.keep_ctx: Optional[EvalContext] = None


class CompositeJudge:
    def __init__(self, spec: Dict[str, Any], bindings: Dict[str, Any], contract: AssetContract):
        self.spec = spec
        self.level = spec["level"]
        self.t_max = _tmax(float(spec["t_max"]))
        self.t_hold = float(spec["t_hold"])
        # J2 时限按控制步数计（与 AtomJudge 同一口径，2026-11-23 用户定）：有 step 且有 control_hz 时用
        # step / control_hz 当时限时钟，模型推理多慢都不占时限；否则退回仿真时间。保持、去抖、keep 宽限仍按仿真时间。
        self.control_hz = getattr(contract, "control_hz", None)
        self.steps_used: Optional[int] = None
        self.debounce = float(spec.get("debounce_s", 0.1))
        self.order = spec.get("order", "sequential" if self.level == "subtask" else "any")
        self.claim_key = spec.get("claim_key", "task_done")
        self.keep_grace = float(spec.get("keep_grace_s", 1.0))
        self.ctx = EvalContext(bindings=bindings, contract=contract)
        self.ctx.composite = self
        self.contract = contract
        related = related_ids(self.ctx, spec_related(spec, bindings))   # 没写 related 键 → 全部物体参数（bmk/related.py）
        self.monitors = build_monitors(spec.get("violations") or [], related)
        self.events = self.ctx.events

        self.steps = expand_steps(spec, bindings)
        self.trackers: Dict[str, _Tracker] = {}
        for st in self.steps:
            sctx = EvalContext(bindings=self._step_bindings(st), contract=contract)
            sctx.composite = self
            sctx.history = self.ctx.history
            sctx.events = self.ctx.events
            if st["kind"] == "atom":
                exprs = [atom_spec(a)["success"] for a in st["atoms"]]
                st["expr"] = exprs[0] if len(exprs) == 1 else {"any": exprs}
            tr = _Tracker(st, sctx)
            if st.get("keep") is not None:
                kctx = EvalContext(bindings={**{k: self._resolve(v) for k, v in st["keep_ns"].items()},
                                             "difficulty": self.ctx.bindings.get("difficulty", {})}, contract=contract)
                kctx.composite = self
                kctx.history, kctx.events = self.ctx.history, self.ctx.events
                tr.keep_ctx = kctx
            self.trackers[st["id"]] = tr

        self.done = False
        self.success = False
        self.end_reason: Optional[str] = None
        self.goal_seg: Optional[float] = None
        self.platform_end = False                  # 平台判完成、当场结束回合（见 platform_finished）
        self.hold_truncated: List[str] = []        # 因此保持时间被截断、按此刻成立算达成的检查点
        self.goal_last: Optional[float] = None
        self.goal_first: Optional[float] = None
        self.claim: Optional[dict] = None
        self.losses: List[dict] = []
        self.eval_errors: Dict[str, str] = {}     # 求值出错的检查点 / goal → 第一次的错误（缺物体、缺部位标注……），按不成立处理

    def _eval(self, key: str, expr, ctx: EvalContext) -> bool:
        try:
            return bool(eval_expr(expr, ctx))
        except (ExprError, KeyError) as e:
            self.eval_errors.setdefault(key, f"{type(e).__name__}: {e}")
            return False

    # ---- 绑定 ----
    def _resolve(self, v: Any) -> Any:
        if isinstance(v, str) and v.startswith("$"):
            return self.ctx.resolve(v)
        if isinstance(v, list):
            return [self._resolve(x) for x in v]
        return v

    def _step_bindings(self, st: dict) -> Dict[str, Any]:
        if st["kind"] == "expr":
            b = {k: self._resolve(v) for k, v in st["ns"].items()}
            b.setdefault("difficulty", self.ctx.bindings.get("difficulty", {}))
            return b
        b: Dict[str, Any] = {}
        diff: Dict[str, Any] = {}
        for aid in st["atoms"]:          # 二选一的几个原子操作参数名可能不同（GRASP.HANDLE 的 obj、DEF.LIFT 的 bag）：取并集
            a = atom_spec(aid)
            for k, p in a["params"].items():
                if k in st["with"]:
                    b[k] = self._resolve(st["with"][k])
                elif p["type"] == "enum":
                    b.setdefault(k, p["values"][0])
            for k, v in (a.get("difficulty") or {}).items():
                diff.setdefault(k, v[0])
        diff.update({k: self._resolve(v) for k, v in (st["with"].get("difficulty") or {}).items()})
        b["difficulty"] = diff
        return b

    # ---- 逐帧 ----
    def step(self, s) -> bool:
        if self.done:
            return True
        self.ctx.push(s)
        if not self.ctx.settled:
            return False
        t = s.t
        el = self.elapsed(s)          # 时限时钟
        for tr in self.trackers.values():
            for c in (tr.ctx, tr.keep_ctx):
                if c is not None:
                    c.initial = self.ctx.initial
                    c.settled = True

        for m in self.monitors:
            for ev in m.update(self.ctx):
                self.events.append(ev)
                if ev["fatal"]:
                    return self._finish(False, f"violation:{ev['type']}")

        self._update_steps(t)
        self._warm_tags()

        # 目标谓词：J1 + 去抖 + J2 + J3
        self.ctx.hold_anchor_t = self.goal_seg
        raw = self._eval("goal", self.spec["goal"], self.ctx)
        if raw:
            self.goal_last = t
            if self.goal_seg is None and el <= self.t_max + 1e-9:
                self.goal_seg = t
                self.goal_first = self.goal_first if self.goal_first is not None else t
        elif self.goal_seg is not None and t - self.goal_last >= self.debounce:
            self.goal_seg = None

        # 宣布完成：当场按仿真真值核对
        a = s.answers.get(self.claim_key)
        if a is not None and a.value is True and self.claim is None:      # 只认 true（2026-11-27）
            ok = raw and self._requirements_met(now=True)
            self.claim = {"t": a.t, "correct": ok}
            return self._finish(ok, "success" if ok else "false_claim")

        if self.goal_seg is not None:
            held = (t if raw else self.goal_last) - self.goal_seg
            if held >= self.t_hold - 1e-9 and self._requirements_met():
                return self._finish(True, "success")
        if el > self.t_max and self.goal_seg is None:
            return self._finish(False, "timeout")
        if el > self.t_max + self.t_hold + 1e-9:
            return self._finish(False, "timeout")
        return False

    def _warm_tags(self) -> None:
        """失败标签（本卡的，以及原子检查点的原子卡的）里的 ever / always 每帧增量求值，结束时不依赖被截断的 history。"""
        for tag in (self.spec.get("failure_tags") or {}).values():
            warm_scans(tag["when"], self.ctx)
        for st in self.steps:
            if st["kind"] != "atom":
                continue
            tr = self.trackers[st["id"]]
            for aid in st["atoms"]:
                for tag in atom_spec(aid)["failure_tags"].values():
                    if "when" in tag:
                        warm_scans(tag["when"], tr.ctx)

    def elapsed(self, s) -> float:
        if self.control_hz and getattr(s, "step", None) is not None:
            self.steps_used = s.step
            return s.step / float(self.control_hz)
        return s.t

    @property
    def clock(self) -> str:
        return "control_steps" if self.control_hz and self.steps_used is not None else "sim_time"

    def _gate_open(self, idx: int) -> bool:
        if self.order != "sequential":
            return True
        for st in self.steps[:idx]:
            if st["required"] and not st.get("progress_only") and self.trackers[st["id"]].first_t is None:
                return False
        return True

    def _keep_active(self, st: dict) -> bool:
        """持续期：检查点达成之后，到 keep_until 那一步的谓词第一次成立为止（end：一直到回合结束）。"""
        ku = st.get("keep_until")
        if ku is None or self.trackers[st["id"]].first_t is None:
            return False
        return ku == "end" or self.trackers[ku].ever_raw_t is None

    def _update_steps(self, t: float) -> None:
        for i, st in enumerate(self.steps):
            tr = self.trackers[st["id"]]
            tr.ctx.hold_anchor_t = tr.seg_start
            tr.raw = raw = self._eval(st["id"], st["expr"], tr.ctx)
            if raw and tr.ever_raw_t is None:
                tr.ever_raw_t = t
            if raw:
                tr.last_true = t
                if tr.seg_start is None and self._gate_open(i):
                    tr.seg_start = t
                if tr.seg_start is not None and t - tr.seg_start >= st["hold_s"] - 1e-9 and tr.first_t is None:
                    tr.first_t = t
            elif tr.seg_start is not None and t - tr.last_true >= self.debounce:
                tr.seg_start = None
        # 持续检查放在所有检查点更新之后：本帧下一步刚开始成立，也算按时交接
        for st in self.steps:
            tr = self.trackers[st["id"]]
            if not self._keep_active(st) and not tr.lost_open:
                continue
            ok = self._eval(f"{st['id']}.keep", st["keep"], tr.keep_ctx) if tr.keep_ctx is not None else tr.raw
            tr.keep_ok = ok
            if ok:
                tr.keep_false_since = None
                if tr.lost_open:
                    tr.lost_open = False
                    tr.recovered += 1
                continue
            if tr.keep_false_since is None:
                tr.keep_false_since = t
            if (not tr.lost_open and self._keep_active(st)
                    and t - tr.keep_false_since >= self.keep_grace - 1e-9):
                tr.lost += 1
                tr.lost_open = True
                self.losses.append({"step": st["id"], "t": round(tr.keep_false_since, 3)})

    def _requirements_met(self, now: bool = False) -> bool:
        """所有必需检查点都达成过。now=True（核对完成声明）时，此刻成立、只是还没保持够的也算。"""
        for st in self.steps:
            if st.get("progress_only"):          # 只计进度，不挡成功
                continue
            tr = self.trackers[st["id"]]
            if st["required"] and tr.first_t is None and not (now and tr.raw):
                return False
            if st.get("keep_until") == "end" and st["required"] and (tr.lost_open or not tr.keep_ok):
                return False
        return True

    def _finish(self, ok: bool, reason: str) -> bool:
        self.done, self.success, self.end_reason = True, ok, reason
        return True

    def platform_finished(self) -> None:
        """平台自己判任务完成、当场结束回合时调用（Genie Sim 的检查树根节点 FINISHED）。2026-11-23 用户定：
        此刻成立、只是保持时间被截断的检查点算达成（记 hold_truncated）；goal 此刻成立且其余要求都满足 → 判成功
        （end_reason = success_platform_end）。已经判完（成功 / 违规 / 超时）的不改。"""
        self.platform_end = True
        if self.done or not self.ctx.history:
            return
        now = self.ctx.now.t
        for i, st in enumerate(self.steps):
            tr = self.trackers[st["id"]]
            if tr.first_t is None and tr.raw and tr.seg_start is not None:
                tr.first_t = now
                self.hold_truncated.append(st["id"])
        if self.goal_seg is not None and self.goal_last is not None and now - self.goal_last < 1e-6 \
                and self._requirements_met():
            if self.goal_first is not None and now - self.goal_seg < self.t_hold - 1e-9:
                self.hold_truncated.append("goal")
            self._finish(True, "success_platform_end")

    # ---- 供 step_ok / step_done / step_lost 谓词使用 ----
    def group_steps(self, gid: str, local: Optional[str] = None) -> List[dict]:
        return [st for st in self.steps if st["group"] == gid and (local is None or st.get("local") == local)]

    def step_value(self, sid: str, ctx: EvalContext) -> bool:
        tr = self.trackers[sid]
        if ctx._now is None or ctx._now is ctx.history[-1]:
            return tr.raw
        saved = tr.ctx._now
        tr.ctx._now = ctx._now
        try:
            return self._eval(sid, tr.step["expr"], tr.ctx)
        finally:
            tr.ctx._now = saved

    def _flush_pending_losses(self) -> None:
        """回合结束时，持续期内已经不成立、但还没满 keep_grace 的检查点记一次丢失（标 at_end）。
        宽限是为了“松手后接着做下一步”不算丢失；回合结束了就不会再有下一步。典型情况：K02 橘子放上桌后滚下去，
        0.7 m 高的桌子落地只要约 0.4 s，drop_outside（致命）当场结束回合，不补记的话 step_lost(placed) 永远为假，
        orange_rolled_off 判不出来（2026-11-25 合成回合实测）。result() 会把回合判完，所以只会在结束时调到这里。"""
        for st in self.steps:
            tr = self.trackers[st["id"]]
            if tr.lost_open or tr.keep_false_since is None or tr.keep_ok or not self._keep_active(st):
                continue
            tr.lost += 1
            tr.lost_open = True
            self.losses.append({"step": st["id"], "t": round(tr.keep_false_since, 3), "at_end": True})

    # ---- 超时原因（2026-12-01，冒烟问题 11）----
    _STEP_REFS = ("step_ok", "step_done", "step_lost", "group_ok", "group_done")

    @classmethod
    def _goal_label(cls, e: dict) -> str:
        (k, v), = e.items()
        if k in cls._STEP_REFS and isinstance(v, dict) and "id" in v:
            return v["id"] + (f".{v['step']}" if v.get("step") else "")
        if k == "not" and isinstance(v, dict):
            return "not_" + cls._goal_label(v)
        return k

    def _goal_step_refs(self, e) -> List[str]:
        """表达式里用 step_ok / group_ok 引用的检查点 id（group 展开成组内检查点）。"""
        out: List[str] = []
        if isinstance(e, list):
            for x in e:
                out += self._goal_step_refs(x)
        elif isinstance(e, dict) and len(e) == 1:
            (k, v), = e.items()
            if k in ("step_ok", "group_ok") and isinstance(v, dict) and "id" in v:
                if k == "step_ok":
                    out.append(v["id"])
                else:
                    out += [st["id"] for st in self.group_steps(v["id"], v.get("step"))]
            elif k in ("all", "any", "not", "ever", "always"):
                out += self._goal_step_refs(v)
            elif k == "ever_for" and isinstance(v, dict):
                out += self._goal_step_refs(v.get("expr"))
        return out

    def _goal_tags(self, tags: List[str]) -> List[str]:
        """非成功、非违规结束时说明 goal 为什么没成（只加标签，不影响 success / end_reason）：
        goal_never_met        goal 整个回合从没成立过
        goal_unmet:<条件>      结束那一刻 goal 的顶层条件（all 的每一项；不是 all 就是整个 goal）里不成立的：
                               step_ok / group_ok 等写检查点（组）id（限定组内子检查点写 id.step），not 写 not_<内层>，
                               其余写谓词名
        regressed:<检查点>      上面不成立的条件引用的必需检查点达成过、结束时谓词却不成立（已记 undone: 的不重复记）"""
        out: List[str] = []
        if self.goal_first is None:
            out.append("goal_never_met")
        goal = self.spec["goal"]
        parts = goal["all"] if isinstance(goal, dict) and list(goal) == ["all"] else [goal]
        self.ctx.hold_anchor_t = None
        for e in parts:
            try:
                ok = bool(eval_expr(e, self.ctx))
            except (ExprError, KeyError):
                ok = False
            if ok:
                continue
            out.append(f"goal_unmet:{self._goal_label(e)}")
            for sid in self._goal_step_refs(e):
                tr = self.trackers.get(sid)
                if tr is None:
                    continue
                if (tr.step["required"] and tr.first_t is not None and not tr.raw
                        and f"undone:{sid}" not in tags and f"regressed:{sid}" not in out):
                    out.append(f"regressed:{sid}")
        return out

    # ---- 结果 ----
    def result(self) -> Dict[str, Any]:
        if not self.done:
            self._finish(False, "episode_ended")
        self._flush_pending_losses()
        scored = [st for st in self.steps if st["required"]]
        achieved = [st for st in scored if self.trackers[st["id"]].first_t is not None]
        progress = len(achieved) / len(scored) if scored else (1.0 if self.success else 0.0)
        first_fail = next((st for st in self.steps if st["required"] and self.trackers[st["id"]].first_t is None),
                          None)
        safety = any(e["type"] in SAFETY_EVENTS for e in self.events)

        tags: List[str] = []
        if not self.success:
            tags.append(self.end_reason)
            if first_fail is not None:
                tags.append(f"first_fail:{first_fail['id']}")
            for st in self.steps:
                tr = self.trackers[st["id"]]
                if tr.lost_open:
                    tags.append(f"lost:{st['id']}")
                if st.get("keep_until") == "end" and st["required"] and tr.first_t is not None and not tr.keep_ok:
                    tags.append(f"undone:{st['id']}")
            if self.ctx.history:
                for name, tag in (self.spec.get("failure_tags") or {}).items():
                    if self._eval(f"failure_tags.{name}", tag["when"], self.ctx):
                        tags.append(name)
                if not self.end_reason.startswith("violation:"):
                    tags.extend(t for t in self._goal_tags(tags) if t not in tags)

        step_tags: List[str] = []
        if first_fail is not None and first_fail["kind"] == "atom" and self.ctx.history and not self.success:
            kind = "violation" if self.end_reason.startswith("violation:") else "timeout"
            tr = self.trackers[first_fail["id"]]
            tr.ctx.hold_anchor_t = None
            for aid in first_fail["atoms"]:
                for name, tag in atom_spec(aid)["failure_tags"].items():
                    if kind in tag.get("applies_to", ["timeout", "violation"]):
                        try:
                            if eval_expr(tag["when"], tr.ctx):
                                step_tags.append(f"{aid}:{name}")
                        except (ExprError, KeyError):
                            pass

        checkpoints = []
        for st in self.steps:
            tr = self.trackers[st["id"]]
            checkpoints.append({
                "id": st["id"], "atom": "/".join(st["atoms"]) if st["atoms"] else st.get("sub"),
                "required": st["required"], "scored": st["scored"], "progress_only": bool(st.get("progress_only")),
                "achieved_t": None if tr.first_t is None else round(tr.first_t, 3),
                "ok_at_end": tr.raw, "lost": tr.lost, "recovered": tr.recovered})
        return {
            "level": self.level, "id": self.spec["id"], "spec_version": self.spec["version"],
            "success": self.success, "end_reason": self.end_reason,
            "platform_end": self.platform_end, "hold_truncated": self.hold_truncated,
            "goal_first_t": self.goal_first,
            "end_t": round(self.ctx.now.t, 3) if self.ctx.history else None,
            "progress": round(progress, 4),
            "clock": self.clock,
            "steps_used": self.steps_used,
            "t_max_steps": round(self.t_max * self.control_hz) if self.control_hz else None,
            "safety_event": safety, "safe_progress": 0.0 if safety else round(progress, 4),
            "first_failed_step": first_fail["id"] if first_fail else None,
            "first_failed_atom": "/".join(first_fail["atoms"]) if first_fail and first_fail["atoms"] else None,
            "step_failure_tags": step_tags,
            "failure_tags": tags,
            "recoveries": sum(self.trackers[s["id"]].recovered for s in self.steps),
            "losses": self.losses,
            "claim": self.claim,
            "checkpoints": checkpoints,
            "violations": [e for e in self.events if e["fatal"]],
            "push_events": sum(1 for e in self.events if e["type"] == "push"),
            "loose_disturbed_events": sum(1 for e in self.events if e["type"] == "loose_disturbed"),
            "eval_errors": self.eval_errors,
        }
