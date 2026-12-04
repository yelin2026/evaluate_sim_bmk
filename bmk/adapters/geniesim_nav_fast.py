"""导航期间让 genie_sim 少干活（BMK_NAV_FAST_FILE=<标志文件>）：标志文件存在时（tools/nav/a2a_nav_serve.py 在 navigate_to
运行期间创建、结束时删除）——

  - 观测不再从相机取图：DataCourier.get_obs_bundle 只取关节 / 底盘状态，images / depth 用上一次真取到的那份
    （导航技能不看图；Agent2Act 的解码仍然拿到完整格式的观测）。省掉每段 3 路相机 + 深度的读回和编码。
  - 不等机器人停稳：PiEnv._wait_robot_settled / _wait_arm_settled 直接返回。导航技能自己按梯形曲线拆小段控速，
    中间不需要停车；缺省每段要等最多 2 仿真秒。

录像照常（录像器自己取帧）。标志文件不存在时行为和原来完全一样。由 geniesim_launch 在 BMK_NAV_FAST_FILE 设了时挂上。
"""
from __future__ import annotations

import os


def install(flag_path: str, images_only_path: str = "") -> None:
    """flag_path：导航期间（不取图、不等落稳）。images_only_path（12-05）：技能序列执行期间，只不取图、照常等稳 ——
    手臂技能执行中只用关节 / 末端状态，图在序列开始时已经用新图解析过；剖析（开微波炉参考解）里观测出图占仿真主线程约 31%。"""
    from geniesim_benchmark.benchmark.envs import pi_env
    from geniesim_benchmark.utils import data_courier

    def active() -> bool:
        return bool(flag_path) and os.path.exists(flag_path)

    def no_images() -> bool:
        return active() or (bool(images_only_path) and os.path.exists(images_only_path))

    cache = {}
    orig_bundle = data_courier.DataCourier.get_obs_bundle

    def get_obs_bundle(self, fetch_images=True, link_names=None, **kwargs):
        if fetch_images and no_images() and "images" in cache:
            bundle = orig_bundle(self, fetch_images=False, link_names=link_names, **kwargs)
            bundle["images"] = cache["images"]
            if cache.get("depth") is not None:
                bundle["depth"] = cache["depth"]
            stats["skipped"] += 1
            return bundle
        bundle = orig_bundle(self, fetch_images=fetch_images, link_names=link_names, **kwargs)
        if fetch_images and bundle.get("images"):
            cache["images"] = bundle.get("images")
            cache["depth"] = bundle.get("depth")
            stats["fetched"] += 1
        return bundle

    data_courier.DataCourier.get_obs_bundle = get_obs_bundle

    for name in ("_wait_robot_settled", "_wait_arm_settled"):
        orig = getattr(pi_env.PiEnv, name, None)
        if orig is None:
            continue

        def wrapped(self, *args, _orig=orig, **kw):
            if active():
                stats["no_settle"] += 1
                return True
            return _orig(self, *args, **kw)

        setattr(pi_env.PiEnv, name, wrapped)
    print(f"[bmk] 导航加速：{flag_path or '—'} 存在时观测不取图、不等落稳；{images_only_path or '—'} 存在时只不取图", flush=True)


stats = {"skipped": 0, "fetched": 0, "no_settle": 0}
