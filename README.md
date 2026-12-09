# [evaluate_sim_bmk](https://github.com/yelin2026/evaluate_sim_bmk)

MaxInsights 仿真 BMK 测评代码：在 genie_sim + Isaac Sim 里让机器人策略跑家电店任务，自动判定，并出五层测评报告和评测视频。

- 本页是使用说明：包含什么、主要方法、使用步骤、运行环境。
- 细节见 [docs/USAGE.md](docs/USAGE.md)（功能、输出、常见问题）和 [docs/INSTALL.md](docs/INSTALL.md)（新机器安装）。

## 1. 包含哪些内容

### 1.1 测评任务

场景是 kosmo 家电店，机器人是智元 G2 移动版（g2crsb90d）：轮式底盘、双臂带夹爪，有头部相机和两个腕部相机。每个任务 5 个布局（L0–L4），一轮共 15 个回合。

| 编号 | 任务 | 成功条件 | 时限 |
|---|---|---|---|
| K01 | 开微波炉 | 走到微波炉前，把门开到 60° 以上 | 90 s |
| K02 | 橘子拿到卡座桌 | 从台面拿起橘子，走到卡座区的桌子放下 | 180 s |
| K03 | 推车装饮料 | 把购物车推到吧台，再把葡萄汁、橙汁、可乐逐瓶放进车里 | 300 s |

除了这三个任务，也能跑 [generative-sim-bmk](https://github.com/yelin2026/generative-sim-bmk) 从仿真资产自动生成的 BMK：它导出一个评测包，用 `tools/bmk.sh install-bmk` 装上，同样用 `run` 跑、`report` 汇总成功率，见第 3 节 ⑩ 和 [docs/USAGE.md](docs/USAGE.md) 4.7。

### 1.2 被测方

- **Agent2Act + 规划大模型**：缺省用 Gemini 4 Argon（经 Vertex AI），也可以换成 Claude 等。配置在 `configs/agent2act/`。
- **参考解**：读仿真真值的脚本控制器，用来检验任务可行性、做验收，也用作诊断层的“满分对照”。

### 1.3 仓库结构

| 路径 | 内容 |
|---|---|
| `tools/bmk.sh` | 统一入口：install / doctor / proxy / smoke / run / status / report / diag / install-bmk |
| `tools/bmk_package.py` | generative-sim-bmk 评测包：安装、校验、按在线判定汇总成功率 |
| `genie_sim_maxinsights/` | 子模块：修改版 genie_sim（[yelin2026/genie_sim_maxinsights](https://github.com/yelin2026/genie_sim_maxinsights)），锁定配套提交 |
| `unitree_g1_loco/` | 子模块：G1 运控（[yelin2026/unitree_g1_loco](https://github.com/yelin2026/unitree_g1_loco)，GEAR-SONIC 全身控制、走到位姿、导航、端物稳定）；`tools/g1/` 里的运控文件是指向它的符号链接，运行器 `run_episode.py` 和 A2A 对接留在本仓库 |
| `configs/site/` | 站点配置，每台机器一个 `.env`（数据目录、GPU、起仿真方式、模型认证） |
| `configs/kosmo_g2m/` | 三个任务的回合清单 |
| `configs/agent2act/` | 被测方配置（机器人、模型、推理强度） |
| `specs/` | 任务规格卡（`specs/tasks/K0x.yaml`）、子任务、能力原子、诊断参考 |
| `bmk/` | 判定、打分、统计：谓词、检查点、违规、Wilson / Newcombe 区间、难度扫描 |
| `bmk/adapters/` | 挂进 genie_sim 的判定钩子（不改 genie_sim 源码） |
| `tools/kosmo/` | 批量调度、单回合启动、参考解（`g2m/ref_*.py`）、报告生成（`a2a_report/`） |
| `kosmo/` | 场景构建和物理参数覆盖层 |
| `navigation/` | 底盘导航技能（栅格地图、A* 规划、避障） |
| `tests/` | 单元测试 |
| `docs/` | 使用、安装、报告和各模块说明 |

仓库里还有 G1 人形机器人、导航等开发中的内容，见本页最后的“其他内容”。

## 2. 主要方法

| 方法 | 做法 |
|---|---|
| 批量调度 | 按任务清单起回合；多卡、每卡多槽并行；全批共用一个截止时间，到点前 10 分钟正常收尾。每批先拷一份代码快照，跑的过程中改代码不影响这批 |
| 规格卡判定 | 每个任务一张规格卡：检查点、成功条件、致命违规（碰倒、掉落、跌倒）、时限。判定钩子以 20 Hz 记录状态到 `states.jsonl`，离线可以重判 |
| 五层测评报告 | **Task**：成功率和 Wilson 区间、结束原因。**Subtask**：检查点达成率。**Capability**：能力维度雷达。**Diagnosis**：溯因。**时间**：仿真时长、墙钟、模型推理占比 |
| 诊断 D1 溯因 | 每个失败回合按“现象 → 执行阶段 → 责任模块”归因，附时间线、证据和模型原话 |
| 诊断 D2 真值替换 | 逐项把被测方的一个环节换成真值：O1 目标坐标、O2 站位、O3 抓法、O4 步骤、O5 参考解。和对照组比，提升的 Newcombe 95% 区间下界 > 0 就判为瓶颈 |
| 诊断 D3 难度扫描 | 按开局离参考站位的距离分档，单调拟合，给出成功率跌破 50% 的能力边界 |
| 评测视频 | 每回合一段全长视频（三路相机加判定面板）；按失败类型自动选片，剪出失败前后的片段 |
| 可复现 | genie_sim 由子模块锁定提交；`doctor` 核对提交和资产；每批记录 `run_config.json`（代码版本、genie_sim 提交） |

## 3. 使用步骤

以下命令都在**跑仿真的那台机器**上、仓库目录里执行。

**① 下载代码**：修改版 genie_sim 会作为子模块一起拉下来。

```bash
git clone --recursive git@github.com:yelin2026/evaluate_sim_bmk.git && cd evaluate_sim_bmk
```

如果 clone 时忘了加 `--recursive`，补一句 `git submodule update --init`。三个子模块都跟踪各自仓库的 **main 分支**（`.gitmodules` 里
`branch = main`）；本仓库记录的是验证过的提交，要直接换成三个仓库 main 的最新提交：`git submodule update --init --remote`（之后
`git add genie_sim_maxinsights g2_agent unitree_g1_loco && git commit` 再推送，别人才用得上）。三个子模块（修改版 genie_sim、G1 运控、G2 agent）都会拉下来；G2 agent（`g2_agent/`，私有仓库 yelin2026/g2_agent，SSH 地址，要有它的访问权限）是大模型调的原子技能、导航、Agent2Act 启动器和模型配置，原来的 `skills/`、`navigation/`、`tools/skills/`、`configs/agent2act/g2*.json` 等现在是指向它的链接，路径照旧能用；技能要改就在 `g2_agent/` 里改、提交、推到它自己的仓库，再回本仓库提交子模块指针。真值替换和“技能不读真值”的检查留在本仓库的 `skill_eval/`（评测插件，见 `g2_agent/docs/INTERFACE.md`）；G1 运控在 `unitree_g1_loco/` 里改、提交、推到它自己的仓库，再回本仓库提交子模块指针（见 `unitree_g1_loco/README.md` 第 4 节）。

**② 准备镜像和资产**：它们不在 git 里，按 [INSTALL.md](docs/INSTALL.md) §2 准备：
- geniesim4 镜像，约 32 GB；
- genie_sim 基础资产，约 16 GB；
- kosmo 场景资产，约 5 MB；
- 只跑参考解不需要 Vertex AI 凭证，跑 Gemini 才需要。

**③ 写站点配置**：从模板复制一份，填这台机器的数据目录、资产目录、起仿真方式（`ctr` 或 `host`）、可用 GPU、模型认证方式。

```bash
cp configs/site/example.env configs/site/<机器>.env
export BMK_SITE=<机器>
```

**④ 安装和自检**：建数据目录，然后自动跑 doctor。每项都 ✓ 再往下；有 ✗ 的按提示处理。

```bash
bash tools/bmk.sh install
```

**⑤ 起模型代理**（只跑参考解可以跳过）：

```bash
bash tools/bmk.sh proxy
```

**⑥ 验收**：参考解跑 K01 L0，约 10 分钟，判成功且有录像即通过。

```bash
bash tools/bmk.sh smoke
```

**⑦ 跑一轮评测**：第一个参数是截止时间，第二个是任务名过滤（正则）。

```bash
bash tools/bmk.sh run "2026-12-01 06:00" "_l[0-4]$"
bash tools/bmk.sh status
```

- `run` 会打印 run id。上面的过滤条件跑 15 个回合（3 任务 × 5 布局）。
- 换模型：`A2A_CONFIG=<configs/agent2act/ 下的文件>`。
- 用参考解：`POLICY=ref REF_SERVER=auto`。
- 同时跑几个回合：`MAX_PARALLEL=6`。
- Gemini 每次决策约 1–2 分钟，一个 K03 回合可能要 1–2 小时，截止时间要留够。

**⑧ 报告**：每一批跑完会**自动**出这一批的五层测评报告和仿真链路报告（多台机器 `join` 同一批时，由最后结束的那台出），
产出在 `$SIM_ROOT/report/<run_id>/`，批次日志最后一行给出路径。`AUTO_REPORT=0` 关掉自动出报告，
`AUTO_REPORT_ARGS=--no-video` 不剪评测视频。要把几批合在一起、或换个名字重出：

```bash
bash tools/bmk.sh report round1 <run_id> [<run_id> …]
```

产出在 `$SIM_ROOT/report/<名字>/`：
- `report/five_layer/index.html`：五层报告；
- `report/five_layer_standalone.html`：单文件版，视频内嵌，可以直接发给别人；
- `report/pipeline/index.html`：仿真链路报告；
- `clips/`：评测视频。

**⑨ 诊断层**（可选）：

```bash
bash tools/bmk.sh diag "2026-12-01 06:00" "_l[0-4]$" O2 O1+O3+O4 O5 sweep:0 sweep:0.5
bash tools/bmk.sh report round1_diag <对照组 run_id> --diag <诊断批 run_id …>
```

每组至少 20 个回合，才能下“瓶颈”结论。

**⑩ 跑 generative-sim-bmk 生成的 BMK**（可选）：建 BMK 时（验收结束自动 `export`）评测包会放到默认目录
`<资产根目录>/bmk_packages/<项目>/`（本仓库的 `BMK_PACKAGES`，默认 `$ASSETS_DIR/bmk_packages`，两边是同一个资产目录）。只给项目名就能跑，
不用自己装包、不用写 `MANIFEST`：

```bash
bash tools/bmk.sh list-bmk                                           # 默认目录里有哪些 BMK
BMK=<项目> bash tools/bmk.sh run "2026-12-10 06:00"                  # 找到评测包，没装过先装，再跑（BMK=latest = 最新的一个）
BMK=<项目> bash tools/bmk.sh report <名字> <run_id>                  # 手动重出报告
BMK=/path/to/eval_package_<项目>.tar.gz bash tools/bmk.sh run "…"     # 也可以直接给评测包（目录或 .tar.gz）
bash tools/bmk.sh which-bmk <项目>                                   # 会用哪个包、MANIFEST、装没装
```

评测包不在共享的资产目录里时（例如在另一台机器上建的），照旧拷过来手动装：

```bash
bash tools/bmk.sh install-bmk eval_package_<项目>.tar.gz          # 判定卡、资产契约、manifest 进本仓库，任务文件进 genie_sim，场景 USD 进资产目录
MANIFEST=configs/bmkgen/<项目>/manifest.json bash tools/bmk.sh run "2026-12-01 06:00"   # 跑完自动出报告
MANIFEST=configs/bmkgen/<项目>/manifest.json bash tools/bmk.sh report <名字> <run_id>   # 手动重出
```

几个评测包一起跑时 `MANIFEST` 写逗号分隔的多个清单。报告除五层报告外另有 `summary.md`：每个任务的成功数，旁边是参考解成功的
layout 数。生成任务用的判定钩子和 kosmo 任务是同一个（generative-sim-bmk 建 BMK 时跑参考解也挂的它），所以成功率可以直接和包里
记录的参考解结果对照。五层报告按每个任务自己的判定卡和契约离线重判（和在线判定同一口径，A 轨的时限倍数按回合记录），
封面、评测集、运行环境等说明按本轮数据自动生成（`tools/kosmo/a2a_report/meta_dynamic.py`）。

## 4. 运行环境

| 项 | 要求 |
|---|---|
| 镜像 | `registry.agibot.com/genie-sim/geniesim4:latest`（智元发布，约 32 GB）。评测代码不需要另装 Python 依赖 |
| 系统 / 仿真 | Ubuntu 24.04；Isaac Sim 6.2.0-rc.15；ROS 2 Jazzy；Python 3.12 |
| genie_sim | 必须用修改版 `genie_sim_maxinsights`（智元 a3995e9 加我们的改动），不能用智元原版 |
| GPU | NVIDIA RTX 级显卡，要有图形能力（Vulkan）；驱动 ≥ 570.169；每卡缺省同时跑 3 个回合（站点配置 `SLOTS_PER_GPU`） |
| 起仿真方式 | `ctr`：containerd 容器，镜像解成 rootfs，每回合起一个容器。`host`：没有 docker 的机器，直接用解开的 rootfs 跑 |
| 宿主机 | bash、git、python ≥ 3.8 |
| 规划模型 | Gemini 4 经 Vertex AI：本机 ADC 登录，或由工作站推送 1 小时有效的令牌 |

已验证的机器：

| 机器 | 方式 | 配置 |
|---|---|---|
| P110 | ctr | `configs/site/p110.env` |
| MaxMerlin 开发机 mm-dev4 | host | `configs/site/mm-dev4.env` |

**许可**：`genie_sim_maxinsights` 保留了智元的全部许可文件；Agent2Act 是 MPL-2.0，按文件生效，改过的文件以源码形式发布并保留原声明。

## 其他内容（开发说明）

## kosmo/: Kosmo appliance-store scene + Unitree G1 task scenes
Scene data is not in this repo:
- Host: `/home/yelin/codes/genie_sim_assets/background/kosmo_appliances/`
- Container: `/geniesim_assets/background/kosmo_appliances`

The G1 assets are in `genie_sim_assets/robot/unitree_g1/`. The source is the HF dataset `unitreerobotics/unitree_sim_isaaclab_usds`.

| File | Purpose |
|---|---|
| build_tasks.py | Builds the task-scene USDs (scene.usda + G1 + task objects) into `tasks/` |
| render_task.py | Showcase videos for tasks 1 and 2 (third-person view + G1 head camera) |
| render_task3.py | Task 3: push the shopping cart, then put the drinks into the cart one by one (scripted motion). `--mode dry` runs physics only, without rendering |
| g1_kin.py | G1 right-arm FK/IK, built from the USD joint parameters |
| reach_probe.py | Offline reachability check and pick-and-place keyframe planning |
| free_space_probe.py | Ray-casts counters and tables to find free areas |
| compose.sh | Composes frame sequences into an mp4 with Chinese captions |

## Running
```bash
tools/run_in_container.sh '/isaac-sim/python.sh $CODE/kosmo/render_task3.py $KOSMO/tasks/cart_drinks_to_cart.usda /tmp/kosmo_out/t3 --mode dry'
```

## Eval framework (bmk/ and related directories): migrated from maxinsight_sim
`bmk/ specs/ contracts/ schema/ tests/ configs/ docs/ pytest.ini` and the eval scripts under `tools/` come from `/home/yelin/codes/maxinsight_sim` at commit b515d03 (2026-11-24); its uncommitted kosmo/G2 changes were not included. The original README is at `docs/eval_framework.md`.

Migration plan: run the full pipeline with AgiBot robots first, using the native Genie Sim runner (assets in `/data/shared_data/agibot_robot_assets/`), then move to Unitree G1 (Dex1 gripper plus a walking policy, using our own Isaac runner).

### Running in the container
The geniesim4 container cannot mount this repo (mounts cannot be added after the container is created), so `tools/_env.sh` provides:
- `mss_sync`: rsyncs the code (without `.git` / `out`) to `/home/yelin/codes/genie_sim/output/maxinsights_sim_self`. The container sees it as `$MSS_CTR = /workspace/output/maxinsights_sim_self`.
- Run outputs are written to the mirror's `out/`. The repo's `out` is a symlink to it, so results show up under `<repo>/out`.

Every host-side script under `tools/` (`*_check.sh`, `*_bench.sh`, `task_probe.sh`) runs `mss_sync` first. To run something by hand in the container, sync first:
`bash -c '. tools/_env.sh; mss_sync'`. Then use `$MSS_CTR/...` paths inside the container.
The old container mount `/maxinsight_sim` still points at the old repo. Paths recorded under it in old run logs still resolve (`bmk.spec.local_path`).

Still to do: bring over the kosmo/G2 integration from the 「Isaac Sim 资产集成到 genie_sim」 window (hook generalization, contract entries, `tools/kosmo/`) once it is committed.

Tests (inside the container, against a copy of the repo): `python3 -m pytest -q -p no:cacheprovider`. 742 passed on 2026-11-24.
