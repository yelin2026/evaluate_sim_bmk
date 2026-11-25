"""Isaac Sim 渲染档位（kosmo 茶水间资产 kosmo_5_tea_room_20261125_1 配套）。

依据：Kosmo_IsaacSim_渲染优化报告（2026-11-25，Isaac Sim 6.1 / RTX 3090 实测）的“渲染模式怎么选”：
- pt   交付静帧 / 最终验收：RTX Interactive（Path Tracing），每次 16 SPP、累计 256 SPP、OptiX 降噪开，
       关自适应采样和自动曝光直方图，tone mapping operator 6，anti_aliasing 0（报告实测约 10 s/帧 @1200×840）。
- rt2  交互 / 持续出帧（评测回合、录像）：RTX Real-Time 2.0（rendermode RealTimePathTracing，genie_sim 默认），
       只沿用报告的曝光与 tone mapping（op 6、关直方图），抗锯齿保持默认 —— 路径追踪 10 s/帧没法跑 30 Hz 回合。
场景层 scene.usda 的 customLayerData.renderSettings 写的是 pt 档；它只在把 scene.usda 当根层打开时生效，
genie_sim 把它当子层叠加，所以评测里由这里显式设置。

用法：评测时 BMK_RENDER_PROFILE=rt2|pt（bmk/adapters/geniesim_launch.py 读取）；脚本里 apply("pt")。
"""

COMMON = {
    "/rtx/post/tonemap/op": 6,
    "/rtx/post/histogram/enabled": False,
    "/rtx/rtpt/gaussian/skipTonemapping/enabled": False,
}

PROFILES = {
    "rt2": {
        **COMMON,
        "/rtx/rendermode": "RealTimePathTracing",
    },
    "pt": {
        **COMMON,
        "/rtx/rendermode": "PathTracing",
        "/rtx/pathtracing/spp": 16,
        "/rtx/pathtracing/clampSpp": 16,
        "/rtx/pathtracing/totalSpp": 256,
        "/rtx/pathtracing/optixDenoiser/enabled": True,
        "/rtx/pathtracing/adaptiveSampling/enabled": False,
        "/rtx/post/aa/op": 0,
    },
}
# 同一 pt 档的快速预览 / 高质量复核（报告：128 SPP 约 8 s，512 SPP 约 13 s）
PROFILES["pt128"] = {**PROFILES["pt"], "/rtx/pathtracing/totalSpp": 128}
PROFILES["pt512"] = {**PROFILES["pt"], "/rtx/pathtracing/totalSpp": 512}

# 静帧要累计满 totalSpp：每次 16 SPP → 至少 totalSpp/16 次 update，再加报告的 6 次预热
def frames_to_converge(name):
    p = PROFILES[name]
    if p["/rtx/rendermode"] != "PathTracing":
        return 6
    return 6 + p["/rtx/pathtracing/totalSpp"] // p["/rtx/pathtracing/spp"]


def apply(name):
    import carb
    if name not in PROFILES:
        raise ValueError(f"未知渲染档位 {name}，可选 {sorted(PROFILES)}")
    s = carb.settings.get_settings()
    for k, v in PROFILES[name].items():
        s.set(k, v)
    return PROFILES[name]
