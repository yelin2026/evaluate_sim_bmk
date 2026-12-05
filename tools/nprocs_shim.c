/* 让仿真进程树里按 CPU 核数开线程池的库只看到 BMK_NPROCS 个核（缺省 16）。由 tools/kosmo/p110_a2a_episode.sh 在宿主机模式预加载。
 * 背景（12-05 实测）：开发机 256 核（cgroup 配额 127 核），每个 Isaac 进程约 660 个线程，其中约 600 个是按核数开的空闲线程池：
 *   Replicator EXR 写图 256、OpenCV 126（std::thread::hardware_concurrency() = get_nprocs() / sysconf）、
 *   图像解码插件 127（读 cgroup 的 cpu.max 配额）、网络插件 64。一台机器的线程上限下只能同时跑约 16 个回合。
 * 这里改写 get_nprocs / get_nprocs_conf / sysconf(_SC_NPROCESSORS_*)，并把对 /sys/fs/cgroup/.../cpu.max 的打开换成
 * 内容为 “BMK_NPROCS×100000 100000” 的内存文件。只影响库“以为”有几个核，不改 CPU 亲和性、不影响计算结果。
 * 编译：gcc -shared -fPIC -O2 -o nprocs_shim.so nprocs_shim.c -ldl */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

static int n_override(void) {
    const char *s = getenv("BMK_NPROCS");
    int n = s ? atoi(s) : 16;
    return n > 0 ? n : 16;
}
int get_nprocs(void) { return n_override(); }
int get_nprocs_conf(void) { return n_override(); }
long sysconf(int name) {
    static long (*real)(int) = 0;
    if (name == _SC_NPROCESSORS_ONLN || name == _SC_NPROCESSORS_CONF) return n_override();
    if (!real) real = (long (*)(int))dlsym(RTLD_NEXT, "sysconf");
    return real(name);
}

static int is_cpu_max(const char *p) {
    size_t n;
    if (!p || strncmp(p, "/sys/fs/cgroup", 14) != 0) return 0;
    n = strlen(p);
    return n >= 8 && strcmp(p + n - 8, "/cpu.max") == 0;
}
static int fake_cpu_max_fd(void) {
    char buf[64];
    int fd = memfd_create("bmk_cpu_max", 0), len;
    if (fd < 0) return -1;
    len = snprintf(buf, sizeof buf, "%ld 100000\n", (long)n_override() * 100000L);
    if (write(fd, buf, len) != len) { close(fd); return -1; }
    lseek(fd, 0, SEEK_SET);
    return fd;
}
#define REAL(ret, name, ...) static ret (*real_##name)(__VA_ARGS__) = 0; \
    if (!real_##name) real_##name = (ret (*)(__VA_ARGS__))dlsym(RTLD_NEXT, #name)

FILE *fopen(const char *p, const char *m) {
    REAL(FILE *, fopen, const char *, const char *);
    if (is_cpu_max(p)) { int fd = fake_cpu_max_fd(); if (fd >= 0) return fdopen(fd, "r"); }
    return real_fopen(p, m);
}
FILE *fopen64(const char *p, const char *m) {
    REAL(FILE *, fopen64, const char *, const char *);
    if (is_cpu_max(p)) { int fd = fake_cpu_max_fd(); if (fd >= 0) return fdopen(fd, "r"); }
    return real_fopen64(p, m);
}
#define OPEN_WRAP(name, ...) \
    int name(__VA_ARGS__, int flags, ...) { \
        mode_t mode = 0; va_list ap; \
        if (flags & (O_CREAT | O_TMPFILE)) { va_start(ap, flags); mode = va_arg(ap, int); va_end(ap); }
OPEN_WRAP(open, const char *p)
    REAL(int, open, const char *, int, ...);
    if (is_cpu_max(p)) { int fd = fake_cpu_max_fd(); if (fd >= 0) return fd; }
    return real_open(p, flags, mode);
}
OPEN_WRAP(open64, const char *p)
    REAL(int, open64, const char *, int, ...);
    if (is_cpu_max(p)) { int fd = fake_cpu_max_fd(); if (fd >= 0) return fd; }
    return real_open64(p, flags, mode);
}
OPEN_WRAP(openat, int d, const char *p)
    REAL(int, openat, int, const char *, int, ...);
    if (is_cpu_max(p)) { int fd = fake_cpu_max_fd(); if (fd >= 0) return fd; }
    return real_openat(d, p, flags, mode);
}
OPEN_WRAP(openat64, int d, const char *p)
    REAL(int, openat64, int, const char *, int, ...);
    if (is_cpu_max(p)) { int fd = fake_cpu_max_fd(); if (fd >= 0) return fd; }
    return real_openat64(d, p, flags, mode);
}
