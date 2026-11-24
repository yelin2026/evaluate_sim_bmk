"""机械臂能否够到目标（WorldState.reachable）：用 Genie Sim 运行时同一个 Hard IK（EEF_ABS 动作走的那一条）沿路径判断。

做法（2026-11-23，与另一窗口离线可达范围图的结论一致）：
- 求解器：环境里的 ikfk_solver（geniesim_benchmark.utils.hard_ik.HardIKFKSolver，线程安全），
  经 eef_control.eef_poses_to_joints 把 base_link 系末端位姿转成关节角；抛 IKConvergenceError 即不可达，
  用它内置的收敛阈值，和仿真执行 EEF_ABS 时的行为完全一致，不另设阈值。
- 沿路径：以当前关节角为初值，从当前末端位姿直线插值到目标（每步 ≤ 5 cm、≤ 10°），以上一步的解为下一步初值；
  只算终点会偏乐观（手指朝前时近处到不了，但边伸边转能到远处）。
- 两档朝向：手指朝下（末端 xyzw [0,1,0,0]）、手指水平朝前（绕 y 90° 再绕 z 90°）；任一档可达即“可达”。
- 目标点：物体或部位包围盒中心；末端（arm_*_end_link）在夹爪中心沿末端 z 往回 0.148 m（URDF）。
- arm_base_link → base_link：由两个连杆的实时世界位姿算（腰动了也对），同 pi_env 的观测。
写进 WorldState.reachable 的条目："<目标>|<手>"（任一档可达），另记 "<目标>|<手>|down" / "|forward"。
"""
from __future__ import annotations

import contextlib
import io
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np
from scipy.spatial.transform import Rotation as R

GRIP_OFFSET_M = 0.148          # 夹爪中心在末端 z 方向的距离（URDF：0.00537 + 0.14308）
STEP_M = 0.05                  # 与运行时一致：每次推理末端最多走 5 cm
STEP_DEG = 10.0
MODES = {
    "down": R.from_quat([0, 1, 0, 0]),                                                      # 手指朝下（顶抓）
    "forward": R.from_euler("y", 90, degrees=True) * R.from_euler("z", 90, degrees=True),  # 手指水平朝前
}




def ee_target(center_base: Sequence[float], mode_rot: R) -> np.ndarray:
    """夹爪中心要到 center_base 时，末端（arm_*_end_link）应在的位置。"""
    return np.asarray(center_base, float) - mode_rot.apply([0.0, 0.0, GRIP_OFFSET_M])


def path_reachable(solver, q14: Sequence[float], T: np.ndarray, ee_now: Dict[str, Tuple[np.ndarray, R]],
                   hand: str, goal_pos: np.ndarray, goal_rot: R, ik=None) -> bool:
    """从当前末端位姿沿直线插值到目标末端位姿，逐点逆解；全程收敛返回 True。

    ee_now：{left/right: (base_link 系位置, base_link 系姿态)}；另一只手保持当前位姿。"""
    if ik is None:     # BMK_SOFT_IK 打过补丁时用原版（见 geniesim_launch._soft_ik）
        from geniesim_benchmark.utils import eef_control
        ik = getattr(eef_control, "_bmk_strict_eef_poses_to_joints", eef_control.eef_poses_to_joints)
    from geniesim_benchmark.utils.hard_ik import IKConvergenceError
    p0, r0 = ee_now[hand]
    dist = float(np.linalg.norm(goal_pos - p0))
    ang = float(np.degrees((goal_rot * r0.inv()).magnitude()))
    n = max(1, int(np.ceil(max(dist / STEP_M, ang / STEP_DEG))))
    from scipy.spatial.transform import Slerp
    slerp = Slerp([0, 1], R.concatenate([r0, goal_rot]))
    other = "left" if hand == "right" else "right"
    po, ro = ee_now[other]
    other_pose = [list(po) + list(ro.as_quat())]
    q = np.asarray(q14, float)
    for i in range(1, n + 1):
        u = i / n
        p = p0 + (goal_pos - p0) * u
        pose = [list(p) + list(slerp([u])[0].as_quat())]
        left, right = (pose, other_pose) if hand == "left" else (other_pose, pose)
        try:
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                out = ik(solver, left, right, q, "base_link", T)
        except IKConvergenceError:
            return False
        q = np.asarray(out[-1], float)
    return True


def ee_poses_base(solver, q14: Sequence[float], T: np.ndarray) -> Dict[str, Tuple[np.ndarray, R]]:
    """当前末端位姿：正解（arm_base_link 系，四元数 wxyz）→ base_link 系。"""
    with contextlib.redirect_stdout(io.StringIO()):
        e = solver.compute_eef(list(q14))
    out = {}
    for side in ("left", "right"):
        v = np.asarray(e[side], float)
        rot = R.from_quat([v[4], v[5], v[6], v[3]])
        out[side] = (T[:3, :3] @ v[:3] + T[:3, 3], R.from_matrix(T[:3, :3]) * rot)
    return out


class ReachChecker:
    """钩子里用：对规格卡绑定的目标，按两档朝向判断左右手能否够到。"""

    def __init__(self, env, contract, bindings: dict, hands: Iterable[str] = ("left", "right"), period_s: float = 0.5):
        self.env, self.contract = env, contract
        self.hands = tuple(hands)
        self.period_s = period_s
        self.targets = self._targets(bindings)
        self.next_t = 0.0
        self.last: set = set()
        self.errors: List[str] = []
        self.solver = getattr(env, "ikfk_solver", None)
        if self.solver is None:
            from geniesim_benchmark.utils.ikfk_utils import get_shared_ikfk_solver
            with contextlib.redirect_stdout(io.StringIO()):
                self.solver = get_shared_ikfk_solver([0.0] * 14, [0.0] * 3, [0.0] * 5,
                                                     robot_cfg=getattr(env, "robot_cfg", "G2_omnipicker"))

    def _targets(self, bindings: dict) -> List[str]:
        out = []
        for k, v in (bindings or {}).items():
            if k in ("hand", "difficulty") or not isinstance(v, str):
                continue
            oid = v.split(".", 1)[0]
            if oid in self.contract.instances or "." not in v:
                out.append(v)
        return out

    def _arm_T(self) -> np.ndarray:
        from geniesim_benchmark.utils.ikfk_utils import arm_base_transform_from_poses, ik_frame
        if ik_frame(getattr(self.env, "robot_cfg", "")) == "base_link":
            return np.eye(4)
        api = self.env.api_core
        bp, br = api._get_link_world_pose("base_link")
        ap, ar = api._get_link_world_pose("arm_base_link")
        return arm_base_transform_from_poses(bp, br, ap, ar)

    def _base_pose(self) -> Tuple[np.ndarray, R]:
        bp, br = self.env.api_core._get_link_world_pose("base_link")       # 四元数 wxyz
        return np.asarray(bp, float), R.from_quat([br[1], br[2], br[3], br[0]])

    def compute(self, state) -> set:
        """返回 reachable 集合；按 period_s 节流，其余帧沿用上次结果。"""
        if state.t + 1e-9 < self.next_t or not self.targets:
            return set(self.last)
        self.next_t = state.t + self.period_s
        try:
            q14 = list(getattr(self.env, "cur_arm"))[:14]
            T = self._arm_T()
            ee_now = ee_poses_base(self.solver, q14, T)
            bp, br = self._base_pose()
            res = set()
            for key in self.targets:
                box = self.contract.zone_box(key, state.objects) if "." in key else (
                    state.objects[key].aabb if key in state.objects else None)
                if box is None:
                    continue
                center_base = br.inv().apply(np.asarray(box.center(), float) - bp)
                for hand in self.hands:
                    ok_any = False
                    for mode, rot in MODES.items():
                        if path_reachable(self.solver, q14, T, ee_now, hand, ee_target(center_base, rot), rot):
                            res.add(f"{key}|{hand}|{mode}")
                            ok_any = True
                    if ok_any:
                        res.add(f"{key}|{hand}")
            self.last = res
        except Exception as e:
            if len(self.errors) < 5:
                self.errors.append(f"reach t={state.t:.2f} {type(e).__name__}: {e}")
        return set(self.last)
