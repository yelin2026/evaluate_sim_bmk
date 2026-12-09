"""Kit 模块索引缓存补丁（bmk/adapters/geniesim_launch._import_cache，12-09）：用一个仿 Kit fast_importer 的假模块，
验证补丁在模块加载时挂上、存取走本机文件、原子写、文件损坏 / 过期时当没有缓存（不抛异常）。"""
import os
import subprocess
import sys
import textwrap

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

FAKE = '''
import pickle
CACHE_VERSION = 3
class FastImporterSettings:
    def __init__(self):
        self.file_cache = False
_settings = None
def initialize(settings):
    global _settings
    _settings = settings
class _Cache:
    def __init__(self):
        self.version = CACHE_VERSION
        self.modules = {}
    @staticmethod
    def _get_cache_path():
        return "/nonexistent/shared.pickle"
    @staticmethod
    def load():
        with open(_Cache._get_cache_path(), "rb") as f:     # 原版：读坏直接抛
            return pickle.load(f)
    def save(self):
        with open(_Cache._get_cache_path(), "wb") as f:
            pickle.dump(self, f)
'''


def _run(tmp, code, preload=False):
    pkg = os.path.join(tmp, "omni", "ext", "_impl")
    os.makedirs(pkg, exist_ok=True)
    for d in ("omni", "omni/ext", "omni/ext/_impl"):
        open(os.path.join(tmp, d, "__init__.py"), "w").close()
    open(os.path.join(pkg, "fast_importer.py"), "w").write(FAKE)
    prog = textwrap.dedent(f"""
        import sys, os
        sys.path[:0] = [{tmp!r}, {ROOT!r}]
        from bmk.adapters.geniesim_launch import _import_cache
        path = os.path.join({tmp!r}, "cache.pickle")
        if {preload!r}:
            import omni.ext._impl.fast_importer                  # 模拟 isaacsim 先把它导入了
        _import_cache(path)
        import omni.ext._impl.fast_importer as m
        m.initialize(m.FastImporterSettings())
        assert m._settings.file_cache is True                   # 文件缓存由补丁打开
    """) + textwrap.dedent(code)
    return subprocess.run([sys.executable, "-c", prog], capture_output=True, text=True, timeout=60)


import pytest


@pytest.mark.parametrize("preload", [False, True])
def test_roundtrip_corrupt_and_stale(tmp_path, preload):
    r = _run(str(tmp_path), preload=preload, code="""
        assert m._Cache._get_cache_path() == path
        c = m._Cache.load(); assert c.modules == {}            # 没有文件：空缓存
        c.modules = {"a": "/x/a.py"}; c.save()
        assert m._Cache.load().modules == {"a": "/x/a.py"}     # 存了能读回
        assert not [f for f in os.listdir(os.path.dirname(path)) if f.endswith(".tmp")]
        open(path, "wb").write(b"half-written")                 # 写了一半：当没有缓存，不抛
        assert m._Cache.load().modules == {}
        c.save(); os.utime(path, (0, 0))                        # 过期：当没有缓存
        assert m._Cache.load().modules == {}
        print("OK")
    """)
    assert r.returncode == 0 and "OK" in r.stdout, r.stdout + r.stderr
