# 本机 Kit 缓存：回合脚本在 W（回合输出目录）定好之后 source 本文件（G2：tools/kosmo/p110_a2a_episode.sh，G1：tools/g1/a2a/episode.sh）。
#
# 宿主机模式下 Kit 的两份可写缓存默认都在 CPFS 上、三台开发机所有回合共用：
#   驱动着色器缓存（/isaac-sim/kit/cache/nv_shadercache，上限 4000 MB，已 95% 满，条目互相挤掉）；
#   UJITSO 派生数据缓存（DerivedDataCache，含 PhysX 碰撞网格 cook 结果）。
# CPFS 挂载是 NFSv3 + local_lock=all：文件锁只在本机有效，三台机器并发改同一份缓存索引时互相看不见对方的锁。
# 12-14 归因（报告 https://claude.ai/artifact/9oyS35Q5N3JTiGWBf8uabd）：n27 生产启动中位 274 s、单跑 91 s，多出来的时间集中在
# RTX 初始化（读这份缓存，生产中位 32 s / p90 127 s，单跑 1.5 s）和首帧着色器编译（长尾到 272 s）；读带宽本身不是瓶颈
# （CPFS 直读 794 MB/s，比本机盘快）。12-07 A/B：本机缓存热了以后这两段 0–2 s；每台机器每个场景第一次冷编一遍（约 2–3 分钟）。
#
# 宿主机模式（RUNS_DIR 有值）缺省打开，用 ${TMPDIR:-/tmp}/bmk_kitcache_<uid>；BMK_LOCAL_KIT_CACHE=0 关（回到 CPFS 共享缓存），
# =<目录> 指定位置。驱动缓存上限 BMK_SHADER_CACHE_MB（缺省 20000）。
LKC=${BMK_LOCAL_KIT_CACHE:-}
[ -z "$LKC" ] && { [ -n "${RUNS_DIR:-}" ] && LKC=1 || LKC=0; }
# 按 Kit 配置分开放：G1（tools/g1/run_episode.py）和 G2（genie_sim）启动参数不同（G2 关了 UJITSO 贴图转换、渲染设置也不同），
# 12-14 mm-dev8 实测两者同时用同一份本机缓存时 RTX 初始化卡 140 s 左右（2 次里 2 次；两个 G2 同时用没卡，关掉本机缓存也没卡）。
# 回合脚本 source 前设 BMK_KIT_CACHE_TAG（G1 = g1，缺省 g2）。
[ "$LKC" = 1 ] && LKC=${TMPDIR:-/tmp}/bmk_kitcache_$(id -u)_${BMK_KIT_CACHE_TAG:-g2}
[ "$LKC" = 0 ] && LKC=
if [ -n "$LKC" ]; then
  mkdir -p "$LKC/DerivedDataCache" "$LKC/nv_shadercache"
  # Kit 自己设驱动缓存路径（__GL_SHADER_DISK_CACHE_PATH 会被它覆盖），要用 /rtx/shaderDb/driverShaderCachePath 指过去
  export BMK_KIT_ARGS="${BMK_KIT_ARGS:-} --/UJITSO/datastore/localCachePath=$LKC/DerivedDataCache --/rtx/shaderDb/driverShaderCachePath=$LKC/nv_shadercache --/renderer/shadercache/driverDiskCache/sizeInMB=${BMK_SHADER_CACHE_MB:-20000} --/persistent/renderer/shadercache/driverDiskCache/sizeInMB=${BMK_SHADER_CACHE_MB:-20000}"
  echo "$LKC" > "$W/local_kit_cache"
fi
