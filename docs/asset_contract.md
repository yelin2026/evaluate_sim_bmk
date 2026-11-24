# 资产契约：评测需要资产团队提供什么

评测代码只认语义名，例如 `$container.cavity`、类别 `bag`，不写死 prim 路径。资产交付时附一份契约 YAML，格式同 `contracts/placeholder_geniesim.yaml`，评测侧只换这个文件。

## 每个实例必填
| 字段 | 说明 | 用在哪 |
|---|---|---|
| `id` | 场景里唯一的对象名 | 判定、日志 |
| `category` | 与规格卡参数类别一致：`beverage_bottle`、`bag`、`basket`、`microwave` … | 回合采样 |
| `name_zh` | 指令里的中文叫法 | 指令生成 |
| `prim` | USD prim 路径 | 适配层读位姿 |
| `max_extra_force_n` | 允许超出正常受力基准的力（N）：被夹着时基准是机器人的正常夹持力，没被夹着时基准为 0。易碎品、面包、薯片袋单独设 | J4 damage |
| `max_grip_force_n`（可选） | 受力绝对上限（N），超过即判挤坏，不看基准。用来拦“一合爪就夹坏”（过大的力会被算进本次抓取的基准） | J4 damage |

## 类别级（可选）
| 字段 | 说明 |
|---|---|
| `default_max_extra_force_n` | 类别默认受力上限（N）。实例没写 `max_extra_force_n` 时继承；实例写了以实例为准（真实商品实测 / 供应商数据按商品覆盖） |
| `force_source` | 默认值从哪来（公开数据、取值理由）；没有数据的类别写“待数据”，且不设默认值（不判挤坏）。实例也可写 `force_source` 说明自己的值 |

## 契约顶层
| 字段 | 说明 |
|---|---|
| `floor_z` | 地面高度 |
| `surfaces` | 支撑面语义名 → 物体或部位，如 `counter: checkout_counter_01.top`。规格卡 `place: {on: counter}` 初始化要用 |
| `fillers` | 往容器里预放的填充商品 id 列表（`fill_container`） |
| `grip_nominal_n` | 机器人夹爪正常夹持力（N），一个数或 `{left, right}`。由评测侧按机器人 / 夹爪实测，不是资产属性；G2 在 Genie Sim 里约 91.5 N |
| `robot_radius_m` | 机器人底盘外接圆半径（m），缺省 0.35。判“机身进入门扫过区域”（NAV.ALIGN `blocks_door`）。评测侧按机器人填 |

“挤坏”（damage）和 force_limit 都按“额外力”判：受力 − 基准 > 上限。基准 = **本次抓取的稳态夹持力**：同一组手连续夹着物体时，合爪后跳过 0.2 s、取接下来 0.5 s 受力的中位数（2026-11-23 起；正常夹持力随抓法变化，侧抓约 94 N、从上往下抓约 178 N）。合爪后 0.7 s 内不判额外力，只看 `max_grip_force_n`；`grip_nominal_n` 只作为这段时间的后备值。
这样仿真夹爪力度怎么设都不影响判定，判的始终是“比正常抓取多用了多少力”；摔落冲击、被门夹之类没被夹着的情况按绝对受力判。

## 功能部位（`parts`）
判定里用到的部位必须标注。优先在 USD 里直接给部位 prim 或包围盒，没有时在契约里写近似规则（`derive`）。

| 部位 | 适用 | 用于 |
|---|---|---|
| `cavity` | 篮、袋、微波炉、冰箱、周转箱 | `inside`（PLACE.IN） |
| `rim` | 篮、袋 | 失败模式“搭边沿” |
| `door`：`joint_index`、`open_deg` | 冰箱、微波炉、冰柜 | `joint_ge` / `joint_le`（ART 类）、前置条件“门已开”。`open_deg` 是该门“算打开”的角度（冰箱 60°、微波炉 75°、上翻盖 70°） |
| `handle` | 带把手的门、篮子、推车 | `holding($x.handle)`：夹爪接触报告里要能区分“碰的是把手还是门板” |
| `cavity`（货架层） | 货架每一层 | `outside`（GRASP.CONSTRAINED：物体完整移出层空间） |
| `front_face`、`barcode_face` | 商品 | 朝向判定、扫码（DEX.SCAN） |
| 支撑面（货架每一层、收银台面） | 场景 | `on`、碰倒检测里的“掉出支撑面” |
| `door_swing`（`derive: door_swing, front: +x`，可加 `width_m`） | 冰箱、微波炉等有侧开门的设备 | 门扫过的地面区域，NAV.ALIGN `blocks_door`。`front` 是设备正面朝向（世界系 ±x / ±y） |
| `work_zone`（如 `derive: aabb_above, height_m: 0.1`） | DEX.HOLD 的被固定物 | 另一只手的操作区，DEX.HOLD `occluded_partner`；不标时取物体上方 10 cm |
| `layer_a`、`layer_b` | 塑料袋袋口两层膜 | DEF.OPEN `single_layer`：夹爪接触报告要能区分碰到的是哪一层 |
| `handle.grasp_types`（如 `[top]`） | 篮子、袋子、冰箱把手 | GRASP.HANDLE `bad_grasp_pose`：允许的抓法（top / side），不写则不判 |

## 实例可选属性（`attrs`）
| 属性 | 适用 | 用于 |
|---|---|---|
| `break_force_n` | 竹签等易折件 | 额外受力超过它记 `broken` 事件（DEX.INSERT `skewer_broken`） |
| `tear_force_n` | 塑料袋 | 额外受力超过它记 `torn` 事件（DEF.LIFT / DEF.OPEN `torn`） |

## 场景生成要写的真值（`truth`）
| 键 | 内容 | 用于 |
|---|---|---|
| `distractors` | 同类干扰物 id 列表 | PER.LOCATE `picked_distractor`、NAV.SEM `wrong_target` |
| `spatial_confusers` | 同类、但不满足指令空间关系的物体 id 列表 | PER.LOCATE `spatial_misread` |
| `label_neighbors` | 相邻商品同一字段的取值 | PER.READ `wrong_item` |

## 约定
- 单位：米、千克、牛顿、度；世界坐标 Z 朝上，四元数顺序 `wxyz`（与 Genie Sim ADER 一致）。
- 场景给出 `floor_z`。
- 训练用 SKU、布局与测试用的分开登记（方案的“赛道”一节）。
- 契约文件带版本号，进入评测集版本：配置 + 谓词库 + 资产库 + 场景种子。
