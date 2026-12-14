"""bmkgen-eval-r1pro 评测包的仿真骨架：装场景、起物理、接判定，链式回合和隔离回合共用。

包自带的运行器（<project>/ref/run_episode.py）只跑一个完整回合、只写一份 result.json。评测这边还要
每帧状态（states.jsonl，五层报告离线重判用）和子任务隔离（从参考解重放的某一步接着跑），所以把它的流程
拆成这个骨架：开局、落稳、每步、判定都和包里的运行器逐行一致（参考解重放能精确复现它的 milestone 步数，
12-13 验过），只是多了记录和中途接管的口子。
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np


class PackageEpisode:
    def __init__(self, manifest: Path, assets: Path, layout: str = "L0"):
        self.cfg = Path(manifest).resolve().parent
        self.assets = Path(assets)
        self.entry = next(e for e in json.loads(Path(manifest).read_text()) if e["layout"] == layout)
        self.layout_name = layout
        self.layout = json.loads((self.cfg / self.entry["layout_file"]).read_text())
        self.hz = self.layout["physics_hz"]
        self.clock = 0

    def load_reference(self):
        with np.load(self.cfg / "ref" / "plans" / Path(self.entry["plan"]).name) as f:
            if f["joint_names"].tolist() != list(self.layout["robot"]["joints"]) or int(f["hz"]) != self.hz:
                raise ValueError("reference plan is incompatible with this layout")
            return f["targets"]

    def setup(self, app):
        import omni.usd
        import sys
        import yaml
        from bmk.contract import AssetContract
        from bmk.judge import AtomJudge
        from bmk.spec import load_spec
        from isaacsim.core.api import SimulationContext
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.types import ArticulationAction
        from omni.physx import get_physx_simulation_interface
        from pxr import Gf, PhysicsSchemaTools, Usd, UsdGeom, UsdPhysics

        sys.path.insert(0, str(self.cfg / "ref"))
        from physical_goal import Measurements

        self.spec = load_spec(self.cfg / "cards" / Path(self.entry["spec"]).name)
        contract = AssetContract(yaml.safe_load((self.cfg / Path(self.entry["contract"]).name).read_text()))
        self.judge = AtomJudge(self.spec, self.entry["bindings"], contract)
        ctx = omni.usd.get_context()
        if not ctx.open_stage(str((self.assets / self.entry["scene_usd"]).resolve())):
            raise RuntimeError("could not load the task USD")
        for _ in range(10):
            app.update()
        self.stage = stage = ctx.get_stage()
        if stage.GetCompositionErrors():
            raise ValueError(stage.GetCompositionErrors())
        self.sim = SimulationContext(physics_dt=1 / self.hz, rendering_dt=1 / self.hz, stage_units_in_meters=1,
                                     physics_prim_path="/World/PhysicsScene", device="cpu")
        pc = self.sim.get_physics_context()
        pc.enable_fabric(False)
        pc.set_physx_update_transformations_settings(update_to_usd=True)
        self.sim.initialize_physics()
        self.sim.play()
        root = stage.GetPrimAtPath("/World/Robot")
        art = next(p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI))
        self.robot = SingleArticulation(str(art.GetPath()))
        self.robot.initialize()
        self.names = list(self.robot.dof_names)
        expected = list(self.layout["robot"]["joints"])
        if set(self.names) != set(expected):
            raise ValueError("USD articulation and manifest joints differ")
        self.indices = [expected.index(n) for n in self.names]
        self._action = ArticulationAction
        self.q0 = np.array([self.layout["robot"]["joints"][n] for n in self.names])
        self.robot.set_joint_positions(self.q0)
        self.robot.apply_action(ArticulationAction(joint_positions=self.q0))
        self.roots = {k: v["prim"] for k, v in self.layout["objects"].items()}
        self.prims = [stage.GetPrimAtPath(p) for p in self.roots.values()]
        self.digits = [p for p in Usd.PrimRange(root)
                       if p.HasAPI(UsdPhysics.RigidBodyAPI) and p.GetName().endswith("_distal")]
        if len(self.digits) != 10:
            raise ValueError(f"expected 10 distal links, found {len(self.digits)}")
        box = UsdGeom.BBoxCache(0, ["default", "render", "proxy", "guide"], False, True)
        bounds = {}
        for name, r in zip(self.roots, self.prims):
            rg = Gf.Range3d()
            for p in Usd.PrimRange(r):
                if p.HasAPI(UsdPhysics.CollisionAPI) and p != r:
                    rg.UnionWith(box.ComputeRelativeBound(p, r).ComputeAlignedRange())
            if rg.IsEmpty():
                raise ValueError(f"no collision bounds for {name}")
            bounds[name] = (np.array(rg.GetMin()), np.array(rg.GetMax()))
        self.metrics = Measurements(self.layout, bounds)
        self.touched = {k: set() for k in self.roots}
        self._paths = {}

        def path_string(key):
            if key not in self._paths:
                self._paths[key] = str(PhysicsSchemaTools.intToSdfPath(key))
            return self._paths[key]

        def on_contact(headers, data, *_):
            for h in headers:
                if not h.num_contact_data:
                    continue
                a, b = path_string(h.collider0), path_string(h.collider1)
                inv = [(n, b if a.startswith(r + "/") else a) for n, r in self.roots.items()
                       if a.startswith(r + "/") or b.startswith(r + "/")]
                if inv and any(np.linalg.norm(pt.impulse) > 1e-6
                               for pt in data[h.contact_data_offset:h.contact_data_offset + h.num_contact_data]):
                    for n, other in inv:
                        self.touched[n].add(other)

        self._sub = get_physx_simulation_interface().subscribe_contact_report_events(on_contact)
        self._cache = UsdGeom.XformCache()
        for _ in range(self.layout["settle_steps"]):
            self.sim.step(render=False)
        return self

    # ---------------------------------------------------------------- 头部相机
    # 包自带的运行器只跑物理、不渲染，所以回合没有任何画面：五层报告的视频页和 C 轨（离线推理题，
    # 每道题就是录像里的一帧图）都没东西可用。场景里本来就有 /World/Robot/zed_link/Camera（R1 Pro 的
    # ZED），这里把它接出来按固定频率抓帧；内参直接取相机自己的（写进 episode.json，出题时按这份投影）。
    CAM_PATH = "/World/Robot/zed_link/Camera"

    def enable_camera(self, width=640, height=400, path="", settle=6):
        from isaacsim.sensors.camera import Camera
        self.cam_settle = settle
        self.cam = Camera(prim_path=path or self.CAM_PATH, resolution=(width, height))
        self.cam.initialize()
        for _ in range(settle):
            self.sim.render()
        K = np.asarray(self.cam.get_intrinsics_matrix(), float)
        self.cam_K = {"fx": float(K[0, 0]), "fy": float(K[1, 1]), "cx": float(K[0, 2]), "cy": float(K[1, 2]),
                      "width": int(width), "height": int(height)}
        return self.cam_K

    def head_pose(self):
        """头部相机的世界位置、光轴方向（USD 相机看 -Z），以及横滚角（出题的投影假设无横滚）。"""
        from pxr import UsdGeom
        T = np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(
            self.stage.GetPrimAtPath(self.cam.prim_path))).T
        R = T[:3, :3]
        R = R / np.linalg.norm(R, axis=0)
        fwd = -R[:, 2]
        right = R[:, 0]
        roll = float(np.degrees(np.arcsin(np.clip(right[2], -1.0, 1.0))))
        return T[:3, 3].tolist(), fwd.tolist(), right.tolist(), roll

    def grab(self):
        """抓一帧：渲染是异步的，连渲几次再取，画面才和当前物理状态对得上（12-10 的 annotator 滞后）。"""
        for _ in range(self.cam_settle):
            self.sim.render()
        rgba = self.cam.get_rgba()
        if rgba is None or not len(rgba):
            return None
        return np.asarray(rgba[:, :, :3] * 255 if rgba.dtype.kind == "f" else rgba[:, :, :3], dtype=np.uint8)

    def observe(self):
        self._cache.Clear()
        poses = np.array([np.asarray(self._cache.GetLocalToWorldTransform(p)).T for p in self.prims])
        pts = np.array([list(self._cache.GetLocalToWorldTransform(p).ExtractTranslation()) for p in self.digits])
        return poses, pts

    def step(self, q):
        """one control step: same order as the package runner (clear contacts, drive, step, measure)"""
        for v in self.touched.values():
            v.clear()
        self.robot.apply_action(self._action(joint_positions=np.asarray(q, dtype=float)))
        self.sim.step(render=False)
        self.clock += 1
        poses, fingers = self.observe()
        return self.metrics.state(self.clock, poses, self.touched, fingers), poses

    def policy_observation(self, step, **extra):
        poses, fingers = self.observe()
        return dict(step=step, hz=self.hz, joint_names=self.names, q=self.robot.get_joint_positions().copy(),
                    qdot=self.robot.get_joint_velocities().copy(), object_poses=dict(zip(self.roots, poses)),
                    contacts={k: sorted(v) for k, v in self.touched.items()}, finger_points=fingers, **extra)

    def close(self):
        del self._sub
        self.sim.stop()


def load_policy(path):
    """a module with act(observation) -> one position target per joint"""
    import importlib.util
    m = importlib.util.spec_from_file_location("package_policy", Path(path).resolve())
    mod = importlib.util.module_from_spec(m)
    m.loader.exec_module(mod)
    return mod.act


OBJ_XY_CM = (1.0, 2.0)      # 和 bmk/isolation.py 的起点扰动一致
OBJ_YAW_DEG = 5.0


def perturb_start(ep, variant: int):
    """把三个物体在原地平移 1–2 cm、绕竖直轴转 ±5°，再落稳 0.1 s：看被测方对起点的敏感度。"""
    import zlib

    from isaacsim.core.prims import SingleRigidPrim
    rng = np.random.default_rng(zlib.crc32(f"{ep.layout_name}/start/{variant}".encode()))
    applied = {}
    for name, path in ep.roots.items():
        r = rng.uniform(*OBJ_XY_CM) / 100.0
        a = rng.uniform(0, 2 * np.pi)
        dx, dy = float(r * np.cos(a)), float(r * np.sin(a))
        dyaw = float(rng.uniform(-OBJ_YAW_DEG, OBJ_YAW_DEG))
        rp = SingleRigidPrim(path)
        rp.initialize()
        pos, quat = rp.get_world_pose()
        w, x, y, z = (float(v) for v in quat)
        h = np.radians(dyaw) / 2
        qw, qz = np.cos(h), np.sin(h)
        rp.set_world_pose(np.array([pos[0] + dx, pos[1] + dy, pos[2]]),
                          np.array([qw * w - qz * z, qw * x - qz * y, qw * y + qz * x, qw * z + qz * w]))
        rp.set_linear_velocity(np.zeros(3))
        rp.set_angular_velocity(np.zeros(3))
        applied[name] = {"dx_m": dx, "dy_m": dy, "dyaw_deg": dyaw}
    for _ in range(int(0.1 * ep.hz)):
        ep.step(ep.q0)
    return applied
