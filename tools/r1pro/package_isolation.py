"""子任务隔离模式：bmkgen-eval-r1pro 评测包（自带参考解轨迹和运行器）的隔离回合。

链式模式（整段任务从头跑）回答“整件事做没做成”，隔离模式回答“每一步单独拿出来做不做得成、误差会不会攒起来”。
这份包的运行器用的是 AtomJudge 而不是带存档的 BmkJudgeHook，所以起点不是存档恢复，而是**参考解重放**：
物理是确定的，把参考解的关节目标重放到第 i 步的起点，就得到和参考解同一时刻一模一样的状态，再按
bmk/isolation.py 的规矩给起点加扰动（本步要动的物体平移 1–2 cm、绕竖直轴 ±5°），然后交给被测方从这里接着做。

  python3 tools/r1pro/package_isolation.py --manifest <manifest.json> --assets <资产根> --layout L0 \
      --subtask 2 --variant 1 --policy reference --out <回合目录> [--budget-scale 1.5]

子任务按参考解里三个物体先后独立接触圆桌面的时刻切开（milestones，和判定卡的 placements 探针同源）：
  1 纸巾盒上桌  2 遥控器上桌  3 托盘上桌  4 摆盘、推盘、撤手（整张判定卡）
判成功：前三步看本步物体的 milestone 是否出现且没有致命违规；第四步看判定卡 success。
写出的 result.json 和 tools/kosmo/diag_followup.py 读隔离回合的格式一致（result / restore / valid）。
"""
import argparse
import importlib.util
import json
import sys
import traceback
from pathlib import Path

import numpy as np

SUBTASKS = ["tissue", "remote", "tray", "final"]
CN = {"tissue": "纸巾盒上桌", "remote": "遥控器上桌", "tray": "托盘上桌", "final": "摆盘、推盘、撤手"}
OBJ_XY_CM = (1.0, 2.0)        # 和 bmk/isolation.py 一致
OBJ_YAW_DEG = 5.0


def perturb(rng):
    r = rng.uniform(OBJ_XY_CM[0], OBJ_XY_CM[1]) / 100.0
    a = rng.uniform(0, 2 * np.pi)
    return float(r * np.cos(a)), float(r * np.sin(a)), float(rng.uniform(-OBJ_YAW_DEG, OBJ_YAW_DEG))


def run(args, app):
    import omni.usd
    import yaml
    from bmk.contract import AssetContract
    from bmk.judge import AtomJudge
    from bmk.spec import load_spec
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
    from isaacsim.core.utils.types import ArticulationAction
    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools, Usd, UsdGeom, UsdPhysics, Gf

    cfg = args.manifest.resolve().parent
    sys.path.insert(0, str(cfg / "ref"))
    from physical_goal import Measurements

    entry = next(e for e in json.loads(args.manifest.read_text()) if e["layout"] == args.layout)
    layout = json.loads((cfg / entry["layout_file"]).read_text())
    hz = layout["physics_hz"]
    spec = load_spec(cfg / "cards" / Path(entry["spec"]).name)
    contract = AssetContract(yaml.safe_load((cfg / Path(entry["contract"]).name).read_text()))
    judge = AtomJudge(spec, entry["bindings"], contract)
    with np.load(cfg / "ref" / "plans" / Path(entry["plan"]).name) as f:
        ref_targets = f["targets"]
        ref_joints = f["joint_names"].tolist()
    policy = None
    if args.policy not in ("reference", "hold"):
        m = importlib.util.spec_from_file_location("iso_agent", Path(args.policy).resolve())
        mod = importlib.util.module_from_spec(m)
        m.loader.exec_module(mod)
        policy = mod.act

    ctx = omni.usd.get_context()
    if not ctx.open_stage(str((args.assets / entry["scene_usd"]).resolve())):
        raise RuntimeError("Could not load task USD")
    for _ in range(10):
        app.update()
    stage = ctx.get_stage()
    sim = SimulationContext(physics_dt=1 / hz, rendering_dt=1 / hz, stage_units_in_meters=1,
                            physics_prim_path="/World/PhysicsScene", device="cpu")
    pc = sim.get_physics_context()
    pc.enable_fabric(False)
    pc.set_physx_update_transformations_settings(update_to_usd=True)
    sim.initialize_physics()
    sim.play()
    robot_root = stage.GetPrimAtPath("/World/Robot")
    articulation = next(p for p in Usd.PrimRange(robot_root) if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    robot = SingleArticulation(str(articulation.GetPath()))
    robot.initialize()
    names = list(robot.dof_names)
    expected = list(layout["robot"]["joints"])
    indices = [expected.index(n) for n in names]
    if ref_joints != expected or set(names) != set(expected):
        raise ValueError("reference plan / articulation joints differ from the layout")
    q0 = np.array([layout["robot"]["joints"][n] for n in names])
    robot.set_joint_positions(q0)
    robot.apply_action(ArticulationAction(joint_positions=q0))
    roots = {k: v["prim"] for k, v in layout["objects"].items()}
    prims = [stage.GetPrimAtPath(p) for p in roots.values()]
    digits = [p for p in Usd.PrimRange(robot_root) if p.HasAPI(UsdPhysics.RigidBodyAPI) and p.GetName().endswith("_distal")]
    bounds = {}
    box = UsdGeom.BBoxCache(0, ["default", "render", "proxy", "guide"], False, True)
    for name, root in zip(roots, prims):
        rg = Gf.Range3d()
        for p in Usd.PrimRange(root):
            if p.HasAPI(UsdPhysics.CollisionAPI) and p != root:
                rg.UnionWith(box.ComputeRelativeBound(p, root).ComputeAlignedRange())
        bounds[name] = (np.array(rg.GetMin()), np.array(rg.GetMax()))
    metrics = Measurements(layout, bounds)
    touched = {k: set() for k in roots}
    cached = {}

    def path_string(key):
        if key not in cached:
            cached[key] = str(PhysicsSchemaTools.intToSdfPath(key))
        return cached[key]

    def contacts(headers, data, *_):
        for h in headers:
            if not h.num_contact_data:
                continue
            a, b = path_string(h.collider0), path_string(h.collider1)
            inv = [(n, b if a.startswith(r + "/") else a) for n, r in roots.items()
                   if a.startswith(r + "/") or b.startswith(r + "/")]
            if inv and any(np.linalg.norm(pt.impulse) > 1e-6 for pt in data[h.contact_data_offset:h.contact_data_offset + h.num_contact_data]):
                for n, other in inv:
                    touched[n].add(other)

    sub = get_physx_simulation_interface().subscribe_contact_report_events(contacts)
    for _ in range(layout["settle_steps"]):
        sim.step(render=False)
    cache = UsdGeom.XformCache()

    def observe():
        cache.Clear()
        poses = np.array([np.asarray(cache.GetLocalToWorldTransform(p)).T for p in prims])
        pts = np.array([list(cache.GetLocalToWorldTransform(p).ExtractTranslation()) for p in digits])
        return poses, pts

    clock = [0]

    def step_once(q):
        for v in touched.values():
            v.clear()
        robot.apply_action(ArticulationAction(joint_positions=q))
        sim.step(render=False)
        clock[0] += 1
        poses, fingers = observe()
        return metrics.state(clock[0], poses, touched, fingers), poses

    # ---- 1) 重放参考解到本步起点
    idx = SUBTASKS.index(args.subtask) if args.subtask in SUBTASKS else int(args.subtask) - 1
    sub_name = SUBTASKS[idx]
    start = 0
    tick = 0
    reached = {}
    while idx > 0 and tick < len(ref_targets):
        if SUBTASKS[idx - 1] in metrics.milestones:
            break
        state, _ = step_once(ref_targets[tick, indices])
        tick += 1
        reached = dict(metrics.milestones)
    start = tick
    if idx > 0 and SUBTASKS[idx - 1] not in metrics.milestones:
        raise RuntimeError(f"replay never reached {SUBTASKS[idx - 1]}")
    print(f"[iso] subtask {idx + 1} ({sub_name}) starts at reference step {start}, milestones {reached}", flush=True)

    # ---- 2) 起点扰动：本步要动的物体（手里没有的）平移 1–2 cm、转 ±5°
    applied = {}
    if args.variant:
        import zlib
        rng = np.random.default_rng(zlib.crc32(f"{args.layout}/{sub_name}/{args.variant}".encode()))
        targets_to_move = [sub_name] if sub_name != "final" else ["tissue", "remote"]
        for name in targets_to_move:
            held = any(p.startswith("/World/Robot/") for p in touched[name])
            if held:
                print(f"[iso] {name} is in the hand, left alone", flush=True)
                continue
            dx, dy, dyaw = perturb(rng)
            rp = SingleRigidPrim(roots[name])
            rp.initialize()
            pos, quat = rp.get_world_pose()
            w, x, y, z = (float(v) for v in quat)
            h = np.radians(dyaw) / 2
            qw, qz = np.cos(h), np.sin(h)
            nq = (qw * w - qz * z, qw * x - qz * y, qw * y + qz * x, qw * z + qz * w)
            rp.set_world_pose(np.array([pos[0] + dx, pos[1] + dy, pos[2]]), np.array(nq))
            rp.set_linear_velocity(np.zeros(3))
            rp.set_angular_velocity(np.zeros(3))
            applied[name] = {"dx_m": dx, "dy_m": dy, "dyaw_deg": dyaw}
        for _ in range(int(0.1 * hz)):      # 让扰动后的物体落稳
            step_once(robot.get_joint_positions().copy())

    # ---- 3) 被测方从这里接着做，只判这一步
    ref_ms = {}
    if args.ref_result and args.ref_result.exists():
        ref_ms = (json.loads(args.ref_result.read_text()).get("final") or {}).get("milestones") or {}
    if sub_name == "final":
        span = len(ref_targets) - start
    elif ref_ms.get(sub_name):
        span = int(ref_ms[sub_name]) - start
    else:
        span = int(20 * hz)
    budget = max(int(args.budget_scale * max(1, span)), int(5 * hz))
    done = {"success": False, "end_reason": "budget_exhausted", "failure_tags": []}
    q_hold = robot.get_joint_positions().copy()
    for k in range(budget):
        if args.policy == "reference":
            t = start + k
            q = ref_targets[t, indices] if t < len(ref_targets) else ref_targets[-1, indices]
        elif policy is None:
            q = q_hold
        else:
            poses, fingers = observe()
            obs = dict(step=k, hz=hz, joint_names=names, q=robot.get_joint_positions().copy(),
                       qdot=robot.get_joint_velocities().copy(), object_poses=dict(zip(roots, poses)),
                       contacts={kk: sorted(v) for kk, v in touched.items()}, finger_points=fingers,
                       subtask=sub_name, subtask_zh=CN[sub_name])
            q = np.asarray(policy(obs), dtype=float)
        state, _ = step_once(q)
        card = judge.step(state)
        if metrics.fatal:
            done = {"success": False, "end_reason": "fatal", "failure_tags": sorted(metrics.fatal)}
            break
        if sub_name != "final":
            if sub_name in metrics.milestones:
                done = {"success": True, "end_reason": "milestone", "failure_tags": []}
                break
        elif card and judge.success:
            done = {"success": True, "end_reason": "success", "failure_tags": []}
            break
    used = k + 1
    res = judge.result()
    out = {"success": bool(done["success"]), "valid": True, "layout": args.layout, "policy": args.policy,
           "subtask": sub_name, "subtask_index": idx + 1, "subtask_zh": CN[sub_name], "variant": args.variant,
           "start_step": start, "budget_steps": budget, "steps_used": used, "physics_hz": hz,
           "result": {"success": bool(done["success"]), "end_reason": done["end_reason"],
                      "failure_tags": done["failure_tags"], "steps_used": used, "card": res},
           # 起点不是存档恢复而是参考解重放，所以恢复误差恒为 0；扰动量单独记
           "restore": {"at_release": {"obj_max_err_m": 0.0}, "method": "reference_replay", "perturb": applied},
           "final": metrics.details}
    del sub
    sim.stop()
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--manifest", type=Path, required=True)
    ap.add_argument("--assets", type=Path, required=True)
    ap.add_argument("--layout", default="L0")
    ap.add_argument("--subtask", default="1", help="1..4 或 tissue / remote / tray / final")
    ap.add_argument("--variant", type=int, default=0, help="0 = 不扰动；>0 = 第几个扰动变体")
    ap.add_argument("--policy", default="reference", help="reference（专家验收）、hold，或实现 act(observation) 的 .py")
    ap.add_argument("--budget-scale", type=float, default=1.5)
    ap.add_argument("--ref-result", type=Path, help="参考解回合的 result.json：用它的 milestones 定每步的步数预算")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    if a.subtask.isdigit():
        a.subtask = SUBTASKS[int(a.subtask) - 1]
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    status = 2
    try:
        r = run(a, app)
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(r, ensure_ascii=False, indent=1, allow_nan=False) + "\n")
        print(f"[iso] subtask={r['subtask']} variant={r['variant']} success={r['success']} "
              f"end={r['result']['end_reason']} steps={r['steps_used']}/{r['budget_steps']} -> {a.out}", flush=True)
        status = 0 if r["success"] else 1
    except Exception:
        traceback.print_exc()
    finally:
        sys.stdout.flush()
        app.close(exit_code=status)
    sys.exit(status)
