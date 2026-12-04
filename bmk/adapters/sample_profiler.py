"""纯 Python 采样分析器（12-05，查仿真为什么比实时慢 10–16 倍）：后台线程每 interval 秒取一次主线程的调用栈，
统计每个函数“在栈顶”（自身耗时）和“在栈里”（含子调用）的采样数，每 dump_every 秒写一次 JSON（Isaac 常直接 os._exit，
不能等退出时再写）。不需要安装 py-spy 之类的工具。

由 bmk/adapters/geniesim_launch.py 在 BMK_SAMPLE_PROFILE=<输出 json> 时启动；BMK_SAMPLE_INTERVAL_S（缺省 0.01）。
看结果：python3 -m bmk.adapters.sample_profiler <json> [前 N 行]
"""
import json
import os
import re
import sys
import threading
import time
from collections import Counter


def _key(code):
    return f"{os.path.basename(code.co_filename)}:{code.co_firstlineno}:{code.co_name}"


def start(out_path, interval=0.01, dump_every=30.0):
    main_id = threading.main_thread().ident
    self_cnt, cum_cnt = Counter(), Counter()
    state = {"n": 0, "t0": time.time()}

    def dump():
        tmp = out_path + ".tmp"
        names = Counter(re.sub(r"[-_]?\\d+$", "", t.name) for t in threading.enumerate())
        try:
            native = len(os.listdir("/proc/self/task"))
        except OSError:
            native = None
        with open(tmp, "w") as f:
            json.dump({"python_threads": sum(names.values()), "native_threads": native,
                       "python_thread_names": names.most_common(20),
                       "samples": state["n"], "interval_s": interval, "wall_s": round(time.time() - state["t0"], 1),
                       "self": self_cnt.most_common(300), "cum": cum_cnt.most_common(300)}, f)
        os.replace(tmp, out_path)

    def loop():
        last = time.time()
        while True:
            time.sleep(interval)
            fr = sys._current_frames().get(main_id)
            if fr is None:
                continue
            state["n"] += 1
            self_cnt[_key(fr.f_code)] += 1
            seen = set()
            while fr is not None:
                k = _key(fr.f_code)
                if k not in seen:
                    cum_cnt[k] += 1
                    seen.add(k)
                fr = fr.f_back
            if time.time() - last > dump_every:
                last = time.time()
                try:
                    dump()
                except Exception:
                    pass

    threading.Thread(target=loop, name="bmk-sample-profiler", daemon=True).start()


def main(argv):
    d = json.load(open(argv[0]))
    n = int(argv[1]) if len(argv) > 1 else 30
    tot = max(1, d["samples"])
    print(f"{d['samples']} 次采样，{d['wall_s']} s")
    if "native_threads" in d:
        print(f"线程：系统层 {d['native_threads']}，Python 层 {d['python_threads']}：{d['python_thread_names'][:8]}")
    for title, key in (("自身耗时（栈顶）", "self"), ("含子调用", "cum")):
        print(f"--- {title}")
        for k, c in d[key][:n]:
            print(f"{100 * c / tot:5.1f}%  {k}")


if __name__ == "__main__":
    main(sys.argv[1:])
