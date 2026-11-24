"""逆解不收敛的兜底：只让解不出的那只手保持当前关节角，另一只手照常解（geniesim_launch.soft_ik_wrapper）。"""
import pytest

np = pytest.importorskip("numpy")     # Genie Sim 容器 / 工作站有；Mac 上的轻量测试环境没有就跳过
pytest.importorskip("scipy")

from bmk.adapters.geniesim_launch import current_pose_chunk, failed_side, soft_ik_wrapper

DOF = 7


class Err(Exception):
    pass


class FakeSolver:
    arm_dof = DOF
    frame = "arm_base_link"

    def compute_eef(self, q):
        # 位置 = 每只手前三个关节角，姿态单位四元数（wxyz）
        return {"left": list(q[:3]) + [1, 0, 0, 0], "right": list(q[DOF:DOF + 3]) + [1, 0, 0, 0]}


def make_orig(bad):
    """bad：解不出的手的集合；目标 x 坐标 > 1 的那只手也解不出。解出的关节角 = 目标 x 填满 7 维。"""
    calls = []

    def orig(solver, left, right, joints, frame, T=None):
        calls.append((left, right))
        for side, v in (("left", left), ("right", right)):
            if side in bad and v[0][0] > 0.5:
                raise Err(f"Hard IK did not converge for {side} in arm_base_link: position=0.003 m")
        return np.array([[lp[0]] * DOF + [rp[0]] * DOF for lp, rp in zip(left, right)])
    return orig, calls


Q = np.arange(16, dtype=float) / 100.0      # 14 个手臂关节 + 2 个多余（Genie Sim 会传更长的关节向量）


def test_failed_side():
    assert failed_side("Hard IK did not converge for right in arm_base_link") == "right"
    assert failed_side("Hard IK did not converge for left in base_link") == "left"
    assert failed_side("other") is None


def test_one_arm_fails_other_still_moves():
    rec = []
    orig, calls = make_orig({"left"})
    f = soft_ik_wrapper(orig, Err, rec.append)
    out = f(FakeSolver(), [[0.9, 0, 0, 0, 0, 0, 1]] * 2, [[0.3, 0, 0, 0, 0, 0, 1]] * 2, Q, "arm_base_link")
    assert out.shape == (2, 2 * DOF)
    assert np.allclose(out[:, :DOF], Q[:DOF])            # 左手严格保持当前关节角
    assert np.allclose(out[:, DOF:], 0.3)                # 右手照常解
    assert rec[0]["error"].startswith("Hard IK") and rec[-1]["fallback"] == "left_hold"
    assert calls[1][0][0][:3] == list(Q[:3])            # 重试时左手目标换成当前正解位姿


def test_both_fail_hold_all():
    rec = []
    orig, _ = make_orig({"left", "right"})
    f = soft_ik_wrapper(orig, Err, rec.append)
    out = f(FakeSolver(), [[0.9, 0, 0, 0, 0, 0, 1]], [[0.9, 0, 0, 0, 0, 0, 1]], np.r_[0.6, Q[1:]], "arm_base_link")
    assert np.allclose(out, np.r_[0.6, Q[1:]][:2 * DOF])
    assert rec[-1]["fallback"] == "both_hold"


def test_success_passthrough():
    rec = []
    orig, _ = make_orig(set())
    out = soft_ik_wrapper(orig, Err, rec.append)(FakeSolver(), [[0.2, 0, 0, 0, 0, 0, 1]], [[0.3, 0, 0, 0, 0, 0, 1]], Q, "arm_base_link")
    assert np.allclose(out[0, :DOF], 0.2) and not rec


def test_current_pose_chunk_base_link():
    T = np.eye(4)
    T[:3, 3] = [0.1, 0.0, 0.5]
    ch = current_pose_chunk(FakeSolver(), Q, "right", "base_link", T, 3)
    assert len(ch) == 3 and np.allclose(ch[0][:3], Q[DOF:DOF + 3] + [0.1, 0, 0.5]) and np.allclose(ch[0][3:], [0, 0, 0, 1])
