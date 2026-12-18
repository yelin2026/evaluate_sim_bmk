"""五层测评报告的模版与写作规则：生成器（gen_report.py）按这里出章节、检查手写内容。
说明文档：docs/five_layer_report.md。改模版或规则只改这里，不要在生成器里另写一份。

来源：《商超具身测评 评测体系》第 2 页“5 层测评——测评报告模版”（10 节）。
仿真链路测试不放在五层报告里，单独一份（gen_pipeline_report.py）。"""

# (锚点, 编号, 层级色, 层级名, 标题, 这一节必须有的内容)
import os as _os
# C 轨（离线推理题）暂不放进报告（12-18 用户）：不出页面、不进导航、不进诊断结论的素材。REPORT_CTRACK=1 恢复
SHOW_CTRACK = _os.environ.get("REPORT_CTRACK", "0") == "1"

SECTIONS = [
    ("cover", "01", None, None, "报告封面",
     "被测方（模型 + Agent + 测评轨道）、赛道、观测与真值、本体、评测模式、评测时间；官方总分（基础 / 长程分开，带 95% 区间）；组内排名（数据目录有 peers.json 时和同组评测按官方总分排、并出同组对比表；只有一个被测方时写“—”并说明）"),
    ("bmks", "B", None, None, "任务与录像",
     "每个 Task 一张卡（bmk_cards.py）：给模型的指令、怎样算成功；按任务组排列在同一页（顶部是任务组目录，暂不拆子页面）；一次测试少于 8 个任务时各页都不分任务类别、不折叠（scene_view.CAT_MIN_TASKS），8 个及以上才分类折叠；参考解示范录像；被测方每个布局一段录像，录像下面文字写结果、进度（每个检查点 ✓ 时刻 / ✗）、卡在哪一步、用时；"
     ""),
    ("details", "详", None, None, "详情",
     "首页（index.html）只放一句话结论、四项总分图（Task / Subtask 链式 + 隔离 / Instruction / Capability，每张点进对应明细页，leaderboard.py）和两个入口；按任务类别的对比表在 Task 页；"
     "详情页开头直接是五层结果（五张卡，点卡进该层子页面）与本次结论，后面是时间消耗；五层各层是详情下的子页面。"
     "C 轨和逐回合记录也是详情下的子页面；一屏看懂、封面、组内对比、安全运营与版本不再出（12-15）"),
    ("overview", "02", None, None, "五层结果总览",
     "五张卡片：Task / Subtask / Instruction / Capability / Diagnosis 各一个主数、一句指标说明、一句结论；Task 卡写做完 / 失败 / 未完成各几个"),
    ("task", "03", "task", "Task", "逐任务结果",
     "每任务的严格成功率（Wilson 95% 区间，按全部有效回合）、做完 / 失败 / 未完成个数、只算判完回合的成功率（带样本数）、进度分、安全调整分；按布局的结束类别表"),
    ("subtask", "04", "sub", "Subtask", "隔离与链式",
     "链式：每个检查点达成率和链式条件成功率；隔离模式、误差累积没测就写“本轮未测”和原因"),
    ("instruction", "05", "ins", "Instruction", "单步结果",
     "检查点按动作大类归并后的达成率；稳定 / 瞬时拆分、语言变体分级没测就写“本轮未测”"),
    ("capability", "06", "cap", "Capability", "能力雷达与评级",
     "能力雷达图、各能力分数与 A–D 评级（基线成功率 < 30% 不评级）；覆盖不到的能力列出来"),
    ("ctrack", "C", None, None, "C 轨 离线推理题",
     "只看图答题、不动手（ctrack_report.py，数据 ctrack.json）：按题型的准确率（指点题报落在图外的个数）、和 A 轨按任务类别对照"
     "（看懂了但做不成 / 看都看不准）、逐任务明细；没有 C 轨结果时说明原因。详情下的子页面"),
    ("diagnosis", "07", "dia", "Diagnosis", "失败原因与能力边界",
     "溯因（diag_report.py 排版、diag_data.py 出数据）：7.1 方法与核对的数据量；7.2 没成功回合的责任模块（任务 × 模块，"
     "附按首个失败检查点的现象归因，分开失败 / 未完成）；7.3 执行阶段漏斗（D1）；7.4 逐回合溯因卡（按任务组 → Task 折叠，Task 名和布局号链到录像页；结论、阶段条、时间线、证据、"
     "模型原话）；7.5 跨回合行为指标；7.6 专题（门角曲线、跌倒前状态）；7.7 能力上限增益与边界（D2 / D3，没测写补跑方案）。“本次测评结论”是整份测评的结论，放在详情页首页（五层卡片之后），最前面是优势 / 不足两栏（insights.pros_cons，每栏最多 3 条，不足只算模型自己的），大字、分条分点"),
    ("time", "08", None, None, "时间消耗",
     "仿真时长、墙钟、GPU 时、推理占墙钟比例；成功回合用时与时限对比、人类基线"),
    ("appendix", "附", None, None, "逐回合判定记录",
     "每个回合一行：结束类别、结束原因、进度、首个失败检查点、仿真秒数、墙钟、规划次数、扣分标签；按任务组分表、默认收起，Task 名链到录像页对应卡片、布局号链到那段录像。详情下的子页面"),
]
SECTION = {s[0]: s for s in SECTIONS}

# ---------- 写作规则（生成器会检查能检查的部分） ----------
RULES = [
    "数字全部从 summary.json / episodes.jsonl 算出来，不手填；手写的只有结论和静态说明（conclusions.json、meta_static.py）。",
    "没测的项目写“本轮未测”和原因，不编数字、不留空表。",
    "样本少时只报区间、不排名；结论里提到成功率要带样本数。",
    "“本次结论”分条分点：每条一个短标题（一句话判断）+ 2–4 个要点；不写成大段文字。",
    "要点用简单直接的中文，一个要点只说一件事；数字写清单位和样本（如“9 个回合里 7 个”）。",
    "仿真链路、批跑、额度、机器环境这些不属于被测方能力的内容，放到仿真链路测试报告里，不进五层报告。",
    "没成功的回合分“失败”（做错结束：致命违规或到判定卡时限）和“未完成”（被墙钟、额度、规划器或平台截断），"
    "两者分开计数；成功率按全部有效回合报，同时报只算判完回合的成功率和样本数；第一条结论写明没成功的里有几个是没做完。",
]

CONCL_MAX_ITEMS = 6
CONCL_TITLE_MAX = 30     # 字
CONCL_POINTS = (1, 4)
CONCL_POINT_MAX = 70     # 字


def check_conclusions(items):
    """conclusions.json 必须是 [{"title": "...", "points": ["...", ...]}, ...]；不合规直接报错，指明哪一条。"""
    errs = []
    if not isinstance(items, list) or not items:
        return ["conclusions 必须是非空列表"]
    if len(items) > CONCL_MAX_ITEMS:
        errs.append(f"结论最多 {CONCL_MAX_ITEMS} 条，现在 {len(items)} 条")
    for i, it in enumerate(items, 1):
        if not isinstance(it, dict) or "title" not in it or "points" not in it:
            errs.append(f"第 {i} 条要写成 {{title, points}}，不要整段文字")
            continue
        if len(it["title"]) > CONCL_TITLE_MAX:
            errs.append(f"第 {i} 条标题 {len(it['title'])} 字，超过 {CONCL_TITLE_MAX} 字：{it['title']}")
        pts = it["points"]
        if not (CONCL_POINTS[0] <= len(pts) <= CONCL_POINTS[1]):
            errs.append(f"第 {i} 条要点 {len(pts)} 个，应为 {CONCL_POINTS[0]}–{CONCL_POINTS[1]} 个")
        for j, p in enumerate(pts, 1):
            if len(p) > CONCL_POINT_MAX:
                errs.append(f"第 {i} 条第 {j} 个要点 {len(p)} 字，超过 {CONCL_POINT_MAX} 字，拆开写：{p}")
    return errs
