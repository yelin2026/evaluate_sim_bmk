# 仿真 BMK 测评 · 使用说明

适用版本：bmk-eval-v1.0.1 及以后。装机细节见 [INSTALL.md](INSTALL.md)，本文讲这套工具能做什么、怎么用。

## 1. 主要功能

| 功能 | 说明 |
|---|---|
| 批量跑仿真回合 | 在 genie_sim + Isaac Sim 里按任务清单起回合；多张 GPU、每卡多个槽位并行；所有回合共用一个截止时间，到点前 10 分钟正常收尾 |
| 两种被测方 | **Agent2Act + 规划大模型**：缺省 Gemini 4 Argon，经 Vertex AI；也可用 Claude 等，配置在 `configs/agent2act/`。**参考解**：读仿真真值的脚本控制器，用来检验场景可行性和做 D2 的 O5 |
| 按规格卡判定 | 每个任务一张规格卡（`specs/tasks/K0x.yaml`）：检查点、成功条件、致命违规（碰倒、掉落、跌倒）、时限。判定钩子挂进 genie_sim，以 20 Hz 记录状态（`states.jsonl`），离线可以重判 |
| 五层测评报告 | **Task**（成功率与 Wilson 区间、结束原因）、**Subtask**（检查点达成率、链式条件成功率）、**Capability**（能力维度雷达）、**Diagnosis**（溯因）、**时间消耗**（仿真时长、墙钟、模型推理占比）。另有仿真链路报告，看判定钩子、录像、控制频率是否正常 |
| 诊断层 D1 溯因 | 每个没成功的回合按“现象 → 执行阶段 → 责任模块”三层归因（感知、站位、抓取规划、控制、全身协调、任务规划、决策效率、执行监控），附时间线图、证据和模型当时的原话 |
| 诊断层 D2 真值替换 | O1 真值目标坐标、O2 真值站位、O3 参考抓法、O4 参考步骤、O5 参考解。和对照组比提升多少；提升的 Newcombe 95% 区间下界 > 0 判为瓶颈 |
| 诊断层 D3 难度扫描 | 开局离参考站位的距离分档（K03 连购物车一起挪），单调拟合加 Jeffreys 抽样，给出成功率跌破 50% 的能力边界 |
| 评测视频 | 每个回合出全长视频：三路相机加判定面板（检查点逐项亮起）；按失败类型自动选片，剪出失败前 8 秒到失败后 3 秒的片段 |
| 单文件报告 | 视频内嵌的单个 HTML，可以直接发给打不开链接的人 |
| 换机运行 | 机器相关设置都在 `configs/site/<机器>.env`；起仿真支持 containerd 容器（ctr）和无 docker 的宿主机模式（host） |

## 2. 评测任务

kosmo 家电店场景，智元 G2 移动版（g2crsb90d：轮式底盘，双臂带夹爪，头部相机加两个腕部相机）。每个任务 5 个布局（L0–L4）：

| 编号 | 任务 | 指令（英文原文下发给模型） | 时限 |
|---|---|---|---|
| K01 | 开微波炉 | 走到台面上的微波炉前，把门完全打开（门开到 60° 以上算成功） | 90 s |
| K02 | 橘子拿到卡座桌 | 从台面拿起橘子，带着走到卡座区的桌子并放下 | 180 s |
| K03 | 推车装饮料 | 把购物车推到吧台，再把葡萄汁、橙汁、可乐逐瓶放进车里 | 300 s |

任务清单在 `configs/kosmo_g2m/{open_microwave,move_orange,cart_drinks}.json`，场景在 genie_sim 资产的 `background/kosmo_appliances/`。

## 3. 运行的镜像

所有仿真都跑在 **geniesim4** 镜像里，评测代码不需要另装 Python 依赖：

| 项 | 值 |
|---|---|
| 镜像 | `registry.agibot.com/genie-sim/geniesim4:latest`（智元发布），镜像 ID `sha256:853a8f5eb8c8…`，2026-11-12 构建，约 32 GB |
| 系统 | Ubuntu 24.04.3 LTS |
| 仿真 | Isaac Sim 6.2.0-rc.15；genie_sim 用修改版仓库 `genie_sim_maxinsights`（智元 a3995e9 加我们的改动，作为子模块挂在 `genie_sim_maxinsights/`），挂成 `/workspace` |
| 机器人中间件 | ROS 2 Jazzy |
| Python | 3.12.3（torch 2.11.0+cu128、jsonschema、PyYAML、numpy、OpenCV、Pillow） |
| 其他 | ffmpeg 6.1.1（录像用 libvpx-vp9） |
| 驱动要求 | NVIDIA ≥ 570.169，且要有图形能力（Vulkan），容器里要设 `NVIDIA_DRIVER_CAPABILITIES=all` |

各机器上的用法：

| 机器 | 镜像用法 |
|---|---|
| GPU 工作站 | docker 镜像 `geniesim4` |
| P110 | 上面的镜像解成 rootfs（`/mnt/data/yelin/geniesim4/rootfs`，加上 `config.json`），用 containerd 的 `ctr run --rootfs` 每回合起一个容器 |
| MaxMerlin 开发机 mm-dev4 | 没有 docker：rootfs 解到 CPFS，用宿主机模式跑（`bin/geniesim-host-env.sh` 包装，`bin/geniesim-host-links.sh` 建 `/workspace` 等链接） |
| MaxMerlin 集群任务 | Runtime `usr-geniesim4@2`（镜像 `geniesim4-maxmerlin:v2`）：在 geniesim4 上加了 genie_sim 代码和 580.126.09 图形驱动用户态库。已验证 4 卡渲染，还没用于正式评测 |

## 4. 使用步骤

下面的命令都在**跑仿真的那台机器**上、仓库检出目录里执行。先选站点：

```bash
export BMK_SITE=p110            # 或 mm-dev4，或你新建的 configs/site/<机器>.env
```

### 4.1 第一次：安装和自检

```bash
git submodule update --init genie_sim_maxinsights   # 修改版 genie_sim（clone 时用了 --recursive 就已经有了）
git submodule update --init unitree_g1_loco         # G1 运控（tools/g1 里的运控文件指向它）
bash tools/bmk.sh install       # 建数据目录、拷字体，然后自动 doctor
bash tools/genie_sim_overlay.sh apply kosmo_assets-<版本>.tar.gz <资产目录>/background/kosmo_appliances      # kosmo 资产包
bash tools/bmk.sh doctor        # 每项都 ✓ 再往下
```

### 4.2 起规划模型代理（只跑参考解可以跳过）

```bash
bash tools/bmk.sh proxy         # 127.0.0.1:19800 → Vertex AI
```

凭证二选一：本机 `gcloud auth application-default login`（`GEMINI_AUTH=adc`），或者由工作站推令牌（`GEMINI_AUTH=token-file`，见 INSTALL.md §4）。

### 4.3 验收

```bash
bash tools/bmk.sh smoke         # 参考解跑 K01 L0，约 10 分钟；判成功且有录像即通过
```

### 4.4 跑一轮评测

```bash
bash tools/bmk.sh run "2026-12-01 06:00" "_l[0-4]$"      # 15 个回合（3 任务 × 5 布局），打印 run id
bash tools/bmk.sh status                                  # 看进度：回合数 / 跑完 / 成功
```

- 第一个参数是截止时间，第二个是任务名过滤（正则）。例如只跑开微波炉：`"open_microwave_l[0-4]$"`。
- 常用环境变量：

  | 变量 | 用途 |
  |---|---|
  | `A2A_CONFIG=<configs/agent2act/ 下的文件>` | 换规划模型或推理强度 |
  | `POLICY=ref REF_SERVER=auto` | 用参考解 |
  | `MAX_PARALLEL=6` | 同时跑几个回合 |

- 一个回合的墙钟时间：Gemini 每次决策约 1–2 分钟，K01 约 15–40 分钟，K03 可达 1–2 小时。截止时间要留够。

### 4.5 出报告

```bash
bash tools/bmk.sh report round1 <run_id> [<run_id> …]
```

产出在 `$SIM_ROOT/report/round1/`：

| 文件 | 内容 |
|---|---|
| `report/five_layer/index.html` | 五层测评报告（视频在同目录 `clips/`） |
| `report/five_layer_standalone.html` | 单文件版，视频内嵌 |
| `report/pipeline/index.html` | 仿真链路报告 |
| `episodes.jsonl`、`summary.json` | 逐回合数据和汇总（可自己再分析） |
| `clips/*_full.mp4` | 每个回合的全长评测视频 |

### 4.6 诊断层（可选）

```bash
bash tools/bmk.sh diag "2026-12-01 06:00" "_l[0-4]$" O2 O1+O3+O4 O5 sweep:0 sweep:0.5 sweep_ref:0 sweep_ref:0.5
bash tools/bmk.sh report round1_diag <对照组 run_id> --diag <各诊断批 run_id …>
```

- 每组单独起一批，所有组同时排队等 GPU 槽位。
- 对照组用一轮普通评测（同一规划模型）。
- 报告第 7.7 节显示各开关的提升与判定，以及开局距离的成功率曲线。
- 每组 5 个回合时区间很宽，只能看方向；要下“瓶颈”结论，每组至少 20 个回合。

### 4.7 跑 generative-sim-bmk 生成的 BMK

[generative-sim-bmk](https://github.com/yelin2026/generative-sim-bmk)（Python 包 `bmkgen`）从场景和物体资产自动生成任务、判定卡和 layout，并用本仓库的判定钩子跑参考解验证。它和本仓库的交接物是**评测包**（格式 `bmkgen-eval/1`）：

```bash
# 建 BMK 的机器上（generative-sim-bmk 检出目录）
.venv/bin/python -m bmkgen.cli export projects/<项目>.yaml        # → <out>/eval_package_<项目>.tar.gz；默认只收参考解成功的 layout，--select all 全收，--variants 加评测变体
# 跑评测的机器上（本仓库检出目录）
bash tools/bmk.sh install-bmk eval_package_<项目>.tar.gz
MANIFEST=configs/bmkgen/<项目>/manifest.json bash tools/bmk.sh run "<截止>" [任务过滤]
MANIFEST=configs/bmkgen/<项目>/manifest.json bash tools/bmk.sh report <名字> <run_id>
```

`install-bmk`（`tools/bmk_package.py install`）先按 `SHA256SUMS` 校验，再装三部分：

| 包里 | 装到 | 内容 |
|---|---|---|
| `repo/configs/bmkgen/<项目>/` | 本仓库 | `manifest.json`、`cards/<任务>.yaml`（判定卡）、`contract.yaml`（资产契约：生成物体的类别和 prim 路径，判定器靠它找到物体） |
| `genie_sim/` | 站点 `GENIE_SIM_DIR` | genie_sim 任务文件 `bmkgen_<项目>_*`（`config/`、`benchmark/config/eval_tasks/`、`llm_task/`） |
| `genie_sim_assets/bmkgen_out/<项目>/` | 站点 `ASSETS_DIR`（容器里 `/geniesim_assets`） | 任务场景 USD、物体的物理覆盖层和它引用的标注 / 归一化层 |
| `genie_sim_registry/robot_init_states.block.py` | 站点 `GENIE_SIM_DIR` 的 `benchmark/config/robot_init_states.py` | genie_sim 任务登记表里这个项目的一段（每个任务的机器人初始状态，genie 建环境时按任务名查）；同名旧段先删再追加，其他行不动 |

场景引用、但不在包里的基础资产（背景、原始物体 USD）列在 `BMK_PACKAGE.json` 的 `requires` 里，装的时候检查本机 `ASSETS_DIR` 下有没有，缺了退出码 3 并列出来。

**manifest 条目**（`run` 的 `MANIFEST`；kosmo 任务的清单也是同一格式，多出 `kosmo_task` 和 kosmo 专用的几何字段）：

| 字段 | 含义 |
|---|---|
| `task`、`layout` | genie_sim 任务名（`geniesim benchmark run <task>`）、布局 |
| `spec` | 判定卡，路径相对仓库根目录（也可以是绝对路径） |
| `contract` | 资产契约；不给就用 `contracts/placeholder_geniesim.yaml`（kosmo 任务） |
| `bindings` | 判定卡里的角色绑定到场景物体（`BMK_BINDINGS`） |
| `platform`、`robot`、`instruction` | 机器人、起点、下发给被测模型的指令 |
| `gripper_force`、`stepout_scale` | 夹爪最大力（N）、genie_sim StepOut 放大倍数；不给按 kosmo 任务的缺省 |
| `ref` | 生成方参考解在这个 layout 上的结果（`ok`、用时） |
| `source` | `generative-sim-bmk` 表示生成任务（`report` 据此出成功率汇总；`run` 据此检查任务文件装没装） |

- 生成任务的参考解在 generative-sim-bmk 里跑（它的 s8），这里 `POLICY=ref` 只支持 `REF_SERVER=tools/kosmo/ref_server.py REF_ARGS="--task idle"`（站着不动，用来检查任务能加载、判定能出结果）。
- `report` 对生成任务出 `summary.md` / `summary.json`：每个任务的有效回合、成功数、结束原因，旁边是参考解成功的 layout 数。五层报告的离线重判（`bmk/kosmo_metrics.py`）目前只认 K01–K03。

## 5. 一个回合的输出（`$SIM_ROOT/out/<run_id>/<任务>/`）

| 文件 | 内容 |
|---|---|
| `hook/<时间戳>/result.json` | 判定结果：是否成功、结束原因、进度分、首个失败检查点、违规 |
| `hook/<时间戳>/states.jsonl` | 20 Hz 状态记录（物体位姿、夹爪、接触、底盘、跌倒标记…），离线重判和溯因都用它 |
| `video/<任务>/{head,hand_left,hand_right}.webm` | 三路相机录像 |
| `agent2act.jsonl`、`agent2act.trace/` | 模型每次决策的请求、回复和动作 |
| `sim.log`、`server.log` | 仿真和被测方服务的日志 |
| `robot_start`、`obj_shift`、`oracle`、`oracle_hints.jsonl` | 诊断批才有：开局传送位姿、物体平移、真值开关和每次接到指令后的提示 |

## 6. 站点配置（`configs/site/<机器>.env`）

| 变量 | 含义 |
|---|---|
| `SIM_ROOT` | 数据根目录（out / runs / report / locks / cache / fonts） |
| `GENIE_SIM_DIR`、`ASSETS_DIR` | genie_sim 源码、资产目录 |
| `RUNNER` | `ctr`（containerd 容器）或 `host`（宿主机模式） |
| `ROOTFS`、`ROOTFS_CONFIG`、`CTR_UID` | ctr：镜像 rootfs、镜像配置、容器用户 |
| `HOSTENV`、`HOST_LD_EXTRA` | host：包装脚本、要补的库目录 |
| `GPUS`、`SLOTS_PER_GPU`、`MAX_USED_MB`、`PIN_GPU` | 用哪些卡、每卡槽数、显存上限、是否钉卡 |
| `HOST_PY` | 宿主机 python（≥ 3.8） |
| `GEMINI_PROXY_PORT`、`GEMINI_AUTH`、`GEMINI_ADC`、`GEMINI_TOKEN_FILE` | 规划模型代理端口和认证方式 |

## 7. 常见问题

| 现象 | 处理 |
|---|---|
| `doctor` 报某项 ✗ | 按它给的提示处理，提示里写了命令 |
| 批次日志一直没有“→ GPU”那行 | 槽位被占满（别的批次或别人在用）。`status` 看占用；或调 `GPUS` / `SLOTS_PER_GPU` |
| 回合 `episode_ended` 且进度低 | 多半是分到的墙钟不够被截断（批次日志里有“提醒：走满时限约要 N 分钟”）。截止时间放宽或减少并行 |
| `LLM HTTP status 400 / invalid_rapt` | Vertex 凭证失效：重新 ADC 登录，或改 token-file 由工作站推令牌 |
| 录像为空（`encoder failed or produced no frames`） | host 模式缺库：把缺的库目录加进 `HOST_LD_EXTRA`（`doctor` 会检查 ffmpeg） |
| 各机器结果对不上 | 检查 genie_sim 提交和 kosmo 资产包是否同一版本（`doctor` 核对子模块锁定的 genie_sim 提交和资产清单；`run_config.json` 记录了这批用的 genie_sim 目录和提交） |
| MaxMerlin 开发机上 Isaac 起不来（`Resource temporarily unavailable`） | 平台进程数上限约 7500，同时起的仿真太多。每卡不超过 3 槽 |

## 8. 代码结构（评测相关部分）

| 路径 | 内容 |
|---|---|
| `tools/bmk.sh` | 统一入口 |
| `tools/kosmo/site.sh`、`configs/site/` | 站点配置 |
| `tools/kosmo/p110_a2a_batch.sh` | 批量调度：GPU 槽位、ctr / host 起回合 |
| `tools/kosmo/p110_a2a_episode.sh` | 单个回合：起被测方服务、开局传送、起仿真 |
| `bmk/adapters/geniesim_hook.py`、`geniesim_launch.py` | 挂进 genie_sim 的判定钩子（不改 genie_sim 源码） |
| `specs/tasks/`、`bmk/` | 规格卡和判定、打分、统计（scoring / sweep / oracles） |
| `tools/kosmo/a2a_report_data.py`、`a2a_report/` | 汇总和两份报告的生成 |
| `tools/kosmo/a2a_oracle_serve.py`、`specs/diagnosis/reference/kosmo_g2m.json` | D2 真值开关、D3 扫描轴 |
| `tools/kosmo/g2m/ref_*.py` | 三个任务的参考解 |
| `tools/genie_sim_overlay.sh` | 离线包：修改版 genie_sim（完整源码 / 只含改动）、kosmo 资产包；有 git 时不需要 |
| `tools/vertex_gemini_proxy.py`、`tools/vertex_token_push.sh` | Gemini → Vertex 代理、令牌推送 |
