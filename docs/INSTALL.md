# 仿真 BMK 测评：换机安装与从零跑一轮

本仓库（maxinsights_sim_self）在 genie_sim + Isaac Sim 6.2 上测机器人策略。
- **跑什么**：kosmo 家电店三个 G2 移动版任务（K01 开微波炉、K02 橘子拿到卡座桌、K03 推车装饮料），每个任务 5 个布局。
- **谁来做**：被测方是 Agent2Act + 规划模型（缺省 Gemini 4 Argon，经 Vertex AI），也可以换成读真值的参考解。
- **产出**：五层测评报告 + 仿真链路报告（含诊断层 D1–D3）。

所有和机器有关的设置都在一个站点配置文件里，脚本本身不写死路径。

## 1. 机器要求

| 项 | 要求 |
|---|---|
| GPU | NVIDIA RTX / 数据中心卡，带图形能力（Isaac 要 Vulkan）。每张 96 GB 卡同时跑 3 个仿真 |
| 驱动 | 与 geniesim4 镜像里的 CUDA 匹配（已验证 580.x、595.x） |
| 系统 | Linux x86_64；宿主机 python ≥ 3.8（只用标准库） |
| 起仿真的方式（二选一） | **ctr**：containerd + nvidia-container-runtime，用 geniesim4 镜像解出的 rootfs；**host**：没有 docker 的开发机，镜像 rootfs 解到本地，用包装脚本在宿主机直接跑（MaxMerlin devbox 的做法） |
| 磁盘 | 镜像 rootfs 约 45 GB，genie_sim 资产 16 GB，每个回合输出 50–300 MB（含三路录像） |
| 网络 | 规划模型要能直连 `aiplatform.googleapis.com`；只跑参考解不需要外网 |

## 2. 需要事先准备的三样东西

1. **geniesim4 镜像**：Isaac Sim 6.2 + ROS 2 Jazzy + genie_sim 3.6 运行环境。
   - **ctr**：把镜像解成 rootfs 目录，加上镜像的 `config.json`，见 `tools/p110/pull_image_rootfs.py`。
   - **host**：解到本地，再用包装脚本把镜像的 site 目录、库路径、ROS 环境带进来，例子是 mm-dev4 的 `bin/geniesim-host-env.sh`。另外还要建两个链接，例子是 mm-dev4 的 `bin/geniesim-host-links.sh`：
     - `/workspace` → genie_sim 源码
     - `/geniesim_assets` → 资产目录
2. **genie_sim 修改版（公开仓库 https://github.com/yelin2026/genie_sim_maxinsights ，即本仓库的子模块 `genie_sim_maxinsights/`）**：
   - 评测代码运行时会 import genie_sim：用它的 `geniesim benchmark run` 起仿真，用它里面的 Agent2Act 当被测方，参考解也调它的逆解。genie_sim 里有我们改过的代码（Agent2Act 补丁、kosmo 任务配置），**只能用这个仓库**，不能拿智元的上游版本代替。
   - 仓库的第一个提交是智元上游 a3995e9 原样，之后是我们的改动。改了什么见仓库里的 `MAXINSIGHTS.md`。
   - G2 agent（原子技能、导航、Agent2Act 启动器）是子模块 `g2_agent/`（私有仓库，SSH 地址 git@github.com:yelin2026/g2_agent.git，要先让仓库主人给你开访问权限、本机配好 GitHub SSH 密钥），`--recursive` 一起拉。
   - 它作为子模块挂在本仓库的 `genie_sim_maxinsights/`，锁定配套的提交。clone 时加 `--recursive` 就一起拿到；已经 clone 过的，补一句 `git submodule update --init`。站点配置的 `GENIE_SIM_DIR` 缺省就指向它：

     ```bash
     git clone --recursive git@github.com:yelin2026/evaluate_sim_bmk.git
     ```

   - 想把 genie_sim 放在别处（比如多个检出共用一份）：单独 clone https://github.com/yelin2026/genie_sim_maxinsights ，检出 `git ls-tree HEAD genie_sim_maxinsights` 显示的提交，把 `GENIE_SIM_DIR` 指过去。

   - ctr 模式会把这个目录挂成容器里的 `/workspace`。host 模式要让 `/workspace` 链接到它，因为镜像按 `/workspace` 导入 genie_sim。`doctor` 会检查链接方向，并核对 genie_sim 的提交与子模块锁定的一致、没有未提交的改动。
   - 没有 git 访问权限的机器，可以用离线包：工作站上运行 `bash tools/genie_sim_overlay.sh pack-full <genie_sim 目录> genie_sim.tar.gz`，拷过去后执行 `apply genie_sim.tar.gz <空目录>`。`doctor` 会按包里的清单逐个校验文件。
3. **genie_sim 资产和 kosmo 资产包**：
   - 资产：约 16 GB，从工作站 `/home/yelin/codes/genie_sim_assets` 拷一次。
   - kosmo 资产包：kosmo 家电店的场景、布局、物理参数会随 BMK 建设更新，所以单独打成资产包（约 5 MB），每次更新后重装：

     ```bash
     bash tools/genie_sim_overlay.sh pack-assets /home/yelin/codes/genie_sim_assets/background/kosmo_appliances kosmo_assets.tar.gz
     bash tools/genie_sim_overlay.sh apply kosmo_assets.tar.gz <资产目录>/background/kosmo_appliances
     ```

## 3. 安装

```bash
git clone --recursive git@github.com:yelin2026/evaluate_sim_bmk.git && cd evaluate_sim_bmk   # 或从工作站 git bundle / rsync
cp configs/site/example.env configs/site/<机器名>.env    # 按注释改：数据目录、genie_sim、资产、RUNNER、GPU、Gemini 认证
export BMK_SITE=<机器名>
bash tools/bmk.sh install      # 建 $SIM_ROOT/{out,runs,report,locks,cache,fonts}，拷中文字体，然后逐项自检
```

`doctor`（`install` 末尾会自动跑）检查以下各项，每项打 ✓ / ✗，并给出处理办法：
- 数据目录可写、宿主机 python 版本
- 每张 GPU
- ctr / rootfs，或 host 包装脚本，以及镜像环境里有没有 `geniesim` 命令
- genie_sim 和 Agent2Act 的版本
- 三个任务的资产
- 镜像 python 的报告依赖
- 中文字体
- Gemini 代理或凭证

已配好的站点：
- `configs/site/p110.env`：P110，ctr 模式，GPU 0/2/3/6/7。
- `configs/site/mm-dev4.env`：MaxMerlin 4 卡开发机，host 模式。

## 4. 规划模型（Gemini → Vertex AI）

Agent2Act 的 Gemini 规划器发 Gemini API 形式的请求。`tools/vertex_gemini_proxy.py` 在本机 `127.0.0.1:19800` 把它转给 Vertex AI。认证有两种（站点配置 `GEMINI_AUTH`）：

- `adc`：本机登录一次 `gcloud auth application-default login`。ADC 文件里的 `quota_project_id` 就是计费项目，要开通 Vertex AI API。
- `token-file`：长期凭证不放在这台机器上，由工作站定时推送 1 小时有效的访问令牌：
  - 通用版：`setsid nohup bash tools/vertex_token_push.sh <ssh别名>:<令牌文件> … &`，可同时推多台，每 45 分钟一次；
  - P110 用带 `command=` 限制的专用密钥版：`tools/p110/push_vertex_token_ws.sh`。

  账号开了“定期重新登录”策略时，仿真机自己的 ADC 过一段时间会失效（报 `invalid_rapt`），这时就改用 `token-file`。`doctor` 会真的换一次令牌来检查凭证是否有效。

```bash
bash tools/bmk.sh proxy        # 起代理（已在就跳过）
```

只跑参考解（`POLICY=ref`）不需要代理。

## 5. 验收

```bash
bash tools/bmk.sh smoke        # 参考解跑 K01 开微波炉 L0，约 10 分钟，判成功即通过
```

## 6. 跑一轮正式评测

```bash
bash tools/bmk.sh run "2026-12-01 06:00" "_l[0-4]$"          # 三个任务 × 5 布局，Gemini + Agent2Act，打印 run id
bash tools/bmk.sh status                                      # 各批：回合数 / 跑完 / 成功
# 跑完自动出报告：$SIM_ROOT/report/<run_id>/（批次日志最后一行给路径；AUTO_REPORT=0 关掉，AUTO_REPORT_ARGS=--no-video 不剪视频）
bash tools/bmk.sh report round1 <run_id> [<run_id> …]         # 手动重出 / 几批合成一份
```

- `run` 的截止时间对所有回合生效：到点前 10 分钟正常结束，判定照常出。
- 常用环境变量：

  | 变量 | 用途 |
  |---|---|
  | `A2A_CONFIG` | 规划配置，在 `configs/agent2act/` 下，缺省 `g2crsb90d_gemini4argon.json` |
  | `POLICY=ref` | 参考解 |
  | `MAX_PARALLEL` | 本机同时跑几个回合，缺省 3；A 轨（`TRACK=A`）缺省 24（`A_MAX_PARALLEL` 改） |
  | `MANIFEST` | 任务清单，缺省三个 G2 任务 |
  | `LAUNCH_STAGGER_S` | 两个回合启动之间的间隔（秒），缺省 10 |
  | `EP_WALL_MAX_MIN` | 每回合墙钟上限（分钟），A 轨（`TRACK=A`）缺省 30；到点正常结束、按失败计 |
  | `AUTO_REPORT` | 跑完自动出报告，缺省 1；`AUTO_REPORT_ARGS=--no-video` 不剪视频 |

- 报告在 `$SIM_ROOT/report/<run_id>/report/`（手动重出时是 `<名字>`）：
  - `five_layer/index.html`：五层测评报告；视频在同目录的 `clips/`。
  - `pipeline/index.html`：仿真链路报告。
  - `five_layer_standalone.html`：单文件版，视频内嵌，可以直接发给别人。

## 7. 诊断层（D2 真值替换 / D3 难度扫描）

```bash
bash tools/bmk.sh diag "2026-12-01 06:00" "_l[0-4]$" base O2 O1+O3+O4 O5 sweep:0 sweep:0.5 sweep_ref:0 sweep_ref:0.5
bash tools/bmk.sh report round1_diag <对照组 run_id> --diag <各诊断批 run_id>
```

各组的做法：

| 组 | 做法 |
|---|---|
| `O1` | 每次决策把目标的真值坐标写进指令 |
| `O2` | 开局把底盘传送到参考站位，并告诉模型已在站位 |
| `O3` | 参考抓法写进提示 |
| `O4` | 参考步骤写进提示 |
| `O5` | 参考解，即场景可行性上界 |
| `sweep:<alpha>` | 开局在站位（0）和原始开局（1）之间插值；K03 购物车同步平移 |
| `sweep_ref:<alpha>` | 同一条轴，用参考解跑 |

- 开关内容在 `specs/diagnosis/reference/kosmo_g2m.json`。
- 统计规则：
  - 提升的 Newcombe 95% 区间下界 > 0 才判“瓶颈”；
  - O5 成功率区间上界 < 50% 判场景不可行；
  - D3 用单调拟合加 Jeffreys 抽样给能力边界。
- 报告第 7.7 节显示实测结果。

## 8. 从别的机器远程发起（可选）

在 Mac 上：

```bash
WS_HOST=<工作站> BMK_SITE=p110 SIM_HOST=P110 bash tools/kosmo/p110_a2a_launch.sh "<截止>" "<过滤>"
```

这条命令会从工作站同步代码，必要时也同步资产和 genie_sim 改动，然后在仿真机上起批次。仿真机本机上用 `tools/bmk.sh` 就够了。

## 9. 已知限制

- **host 模式多卡**：MaxMerlin devbox 上把 Isaac 钉到非 0 号卡会崩，所以 `mm-dev4.env` 缺省把所有槽都放在 0 号卡（3 槽）。想试多卡，设 `PIN_GPU=1 GPUS="0 1 2 3"`。
- **MaxMerlin devbox 的进程数上限**（约 7500）：同时起太多 Isaac 会报 `Resource temporarily unavailable`，每卡 3 槽为宜。
- **看门狗**（`p110_a2a_watchdog.py`，额度暂停 / 续跑，用于 Claude 规划器的夜间批跑）只支持 ctr 站点。Gemini 批次不需要它；每批跑完由批处理自动出报告（任何站点）。
- **报告里标“本轮未测”的几块**：子任务隔离模式、指令变体分级、人类遥操作基线。代码有框架，还没跑出过数据。
- **样本量**：D2 / D3 每组 5–15 个回合时区间很宽，结论只看方向；要下“瓶颈”结论，每组至少 20 个回合。
