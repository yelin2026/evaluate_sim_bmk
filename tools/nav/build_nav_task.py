"""超市导航测评台的 genie_sim 任务：g2m_nav_store（移动版 G2：平台 g2_crsb_90d，robot_cfg G2_crsB_90d_wbc.json，free_base）。

场景用 genie_sim 自带的沙盒超市（background/sandbox/store/return_juice/background.usda，9 m × 9.6 m，货架 / 冷柜 / 收银台）。
每个测试用例的起点由钩子的 BMK_ROBOT_START 放，目标点标记、临时障碍、行人由 BMK_NAV_ACTORS 建（见 tools/nav/run_case.py），
所以只要一个任务。回合多长由判定卡决定（BMK_CARD_END），genie_sim 自己的检查只有一个很长的 StepOut。

写入 genie_sim 工作副本（不提交到 genie_sim）：
  config/g2m_nav_store.yaml、benchmark/config/eval_tasks/g2m_nav_store.json、benchmark/config/llm_task/g2m_nav_store/0/、
  robot_init_states.py 里 "# g2m nav store" 一段（手臂用导航收手姿态 NAV_TUCK）
在 geniesim4 容器里跑：python3 tools/nav/build_nav_task.py
"""
import json
import math
import os
import shutil
from pathlib import Path

GS = Path(os.environ.get("GS_PKG", "/workspace/source/geniesim_benchmark/src/geniesim_benchmark"))
TASK = SUB = "g2m_nav_store"
PLATFORM, ROBOT_CFG, ROBOT_KEY = "g2_crsb_90d", "G2_crsB_90d_wbc.json", "G2_crsB_90d"
SCENE = "background/sandbox/store/return_juice/background.usda"
SCENE_DIR = "background/sandbox/store/return_juice"
START = (1.6, 3.2, 180.0)          # 缺省起点（各用例用 BMK_ROBOT_START 覆盖）
MARK = "# g2m nav store"
# 导航收手姿态（genie_sim 沙盒超市任务的初始手臂）：两臂所有连杆的水平投影都在底盘矩形里（navigation/arm_fk.py 算的：
# |y| ≤ 0.284 m、x ∈ [-0.18, 0.26] m），过窄通道不用给手臂额外留宽度。kosmo G2m 任务的收手姿态左手伸到 y = 0.46 m。
NAV_TUCK = [2.699052, -1.449331, -1.483798, -1.905969, -1.657605, -0.121615, -1.239675,
            -2.699002, -1.448731, 1.483238, -1.905969, 1.657993, -0.122322, 1.239733]
STATES = ('G2M_NAV_STATES = {"body_state": [-0.85, 1.7, -0.85, 0.0, 0.0], "head_state": [0.0, 0.0, 0.0], '
          f'"init_arm": {NAV_TUCK}, "init_hand": [0.0, 0.0]}}')


def yaw_quat(deg):
    h = math.radians(deg) / 2
    return [math.cos(h), 0.0, 0.0, math.sin(h)]


def main():
    tmpl = json.load(open(GS / "benchmark/config/eval_tasks/kosmo_g2m_orange_l0.json"))
    pose = {"position": [START[0], START[1], 0.0], "quaternion": yaw_quat(START[2])}
    tmpl["task"] = TASK
    tmpl["robot"]["robot_cfg"] = ROBOT_CFG
    tmpl["robot"]["free_base"] = True
    tmpl["robot"]["robot_init_pose"] = {"workspace_00": pose}
    tmpl["generalization"]["init_base"] = {"enable": True, "num": 0, "poses_by_instance": {"0": pose}, "x_thresh": 0.0, "y_thresh": 0.0}
    tmpl["scene"] = {"function_space_objects": {"workspace_00": {"material_obj_prim": {}, "position": [0, 0, 0],
                                                                  "quaternion": [1, 0, 0, 0], "size": [0, 0, 0]}},
                     "scene_id": "workspace_00", "scene_info_dir": SCENE_DIR, "scene_usd": SCENE}
    tmpl["stages"][0]["passive"]["object_id"] = "doc_juice"
    json.dump(tmpl, open(GS / f"benchmark/config/eval_tasks/{TASK}.json", "w"), indent=2)
    (GS / f"config/{TASK}.yaml").write_text(
        "app:\n  physics_step: 60\n  enable_rate_limit: true\n  enable_ros: false\nbenchmark:\n"
        f"  task_name: {TASK}\n  platform: {PLATFORM}\n  sub_task_name: {SUB}\n  seed: 1\n  model_arc: corobot\n"
        "  num_episode: 1\n  record: false\n")
    d = GS / "benchmark/config/llm_task" / SUB / "0"
    d.mkdir(parents=True, exist_ok=True)
    src = GS / "benchmark/config/llm_task/sandbox_store_return_juice/0"
    shutil.copy(src / "scene.usda", d / "scene.usda")
    info = json.load(open(src / "scene_info.json"))
    q = yaw_quat(START[2])
    info["initial_state"]["base_pose_xyzw"] = [START[0], START[1], 0.0281126294952034, q[1], q[2], q[3], q[0]]
    json.dump(info, open(d / "scene_info.json", "w"), indent=2)
    json.dump({"problem1": {"Acts": [{"ActionList": [{"StepOut": 40000000000}]}], "Init": [], "Objects": [], "Problem": TASK}},
              open(d / "problems.json", "w"), indent=2)
    json.dump({"instructions": [{"instruction": "Navigate to the marked goal on the floor without touching anything."}],
               "subtask_steps": [], "task_id": SUB}, open(d / "instructions.json", "w"), indent=2)
    p = GS / "benchmark/config/robot_init_states.py"
    s = p.read_text()
    keep, skip = [], False
    for ln in s.split("\n"):
        if ln.startswith(MARK):
            skip = True
            continue
        if skip:
            if ln.strip() == "":
                skip = False
            continue
        keep.append(ln)
    s = "\n".join(keep).rstrip() + "\n"
    s += (f"\n{MARK}（tools/nav/build_nav_task.py 生成，maxinsights_sim_self；手臂用导航收手姿态）\n{STATES}\n"
          f'TASK_INFO_DICT.update({{"{SUB}": {{"{ROBOT_KEY}": G2M_NAV_STATES}}}})\n')
    p.write_text(s)
    print(f"写好 {TASK}：{SCENE}，缺省起点 {START}")


if __name__ == "__main__":
    main()
