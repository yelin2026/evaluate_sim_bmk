"""读取并校验原子操作配置。"""
from __future__ import annotations

import json
import os
import re
from pathlib import Path
from typing import Any, Dict

import jsonschema
import yaml

ROOT = Path(__file__).resolve().parent.parent
SCHEMA_PATH = ROOT / "schema" / "atom_spec.schema.json"


class SpecError(ValueError):
    pass


class _Yaml12Loader(yaml.SafeLoader):
    """布尔值只认 true / false（YAML 1.2）。PyYAML 默认按 1.1 把 on / off / yes / no 也当布尔，
    规格卡里的 `place: {on: counter}` 会被读成 {True: counter}。"""


_Yaml12Loader.yaml_implicit_resolvers = {
    k: [(tag, rx) for tag, rx in v if tag != "tag:yaml.org,2002:bool"]
    for k, v in yaml.SafeLoader.yaml_implicit_resolvers.items()}
_Yaml12Loader.add_implicit_resolver("tag:yaml.org,2002:bool", re.compile(r"^(?:true|True|TRUE|false|False|FALSE)$"),
                                    list("tTfF"))


def load_yaml(text: str) -> Any:
    return yaml.load(text, Loader=_Yaml12Loader)


def load_spec(path: str | Path) -> Dict[str, Any]:
    spec = load_yaml(Path(path).read_text(encoding="utf-8"))
    validate_spec(spec)
    return spec


def validate_spec(spec: Dict[str, Any]) -> None:
    schema = json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))
    try:
        jsonschema.validate(spec, schema)
    except jsonschema.ValidationError as e:
        loc = "/".join(str(p) for p in e.absolute_path)
        raise SpecError(f"{spec.get('id', '?')}: {loc}: {e.message}") from None

    # schema 表达不了的跨字段检查
    levels = {len(v) for v in spec["difficulty"].values()}
    if len(levels) != 1:
        raise SpecError(f"{spec['id']}: difficulty 各轴档数必须相同，现在是 {sorted(levels)}")
    from .predicates import check_expr  # 避免循环导入
    from .monitors import MONITORS
    check_expr(spec["success"], f"{spec['id']}.success")
    for name, tag in spec["failure_tags"].items():
        if "when" in tag:
            check_expr(tag["when"], f"{spec['id']}.failure_tags.{name}")
    for name, m in (spec.get("fail_fast") or {}).items():
        check_expr(m, f"{spec['id']}.fail_fast.{name}")
    for name, m in (spec.get("metrics") or {}).items():
        check_expr(m, f"{spec['id']}.metrics.{name}")
    for v in spec["violations"]:
        name = v if isinstance(v, str) else next(iter(v))
        if name not in MONITORS:
            raise SpecError(f"{spec['id']}: 违规监控 {name} 还没有实现")
    from .related import check_related
    check_related(spec)


# 本仓库在 geniesim4 容器里的位置（见 tools/_env.sh）；/maxinsight_sim 是迁移前旧仓库的挂载点，旧记录里的路径仍按它解析
CONTAINER_ROOTS = tuple(dict.fromkeys(
    [os.environ.get("MSS_CTR", "/workspace/output/maxinsights_sim_self").rstrip("/"), "/maxinsight_sim"]))


def local_path(p) -> Path:
    """清单 / 元数据里记的路径换成本机能读的：宿主机路径（/home/.../out/...）在容器里不存在，容器路径（CONTAINER_ROOTS 下的 ...）
    在宿主机上不存在；不存在时按 “out/” 之后的部分接到本仓库 ROOT/out 下。"""
    q = Path(p)
    if q.exists():
        return q
    s = str(p)
    for prefix in CONTAINER_ROOTS:
        if prefix + "/" in s:
            r = ROOT / s.split(prefix + "/", 1)[1]
            if r.exists():
                return r
    if "/out/" in s:
        r = ROOT / "out" / s.split("/out/", 1)[1]
        if r.exists():
            return r
    return q
