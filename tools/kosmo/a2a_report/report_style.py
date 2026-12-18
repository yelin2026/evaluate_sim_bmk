"""两份报告（五层测评、仿真链路测试）共用的样式。"""
import re
CSS = """
:root{--bg:#f5f7f6;--surface:#fff;--sunk:#eceff0;--fg:#18201f;--muted:#5b6866;--line:#d7dddc;--accent:#0f6e64;--accent-soft:#dcefeb;
--ok:#2f8a52;--bad:#be123c;--warn:#a16207;--l-task:#9a3412;--l-sub:#a16207;--l-ins:#0f6e64;--l-cap:#4338ca;--l-dia:#be123c;
--f-body:"Noto Sans SC","PingFang SC","Microsoft YaHei",system-ui,sans-serif;--f-head:"Space Grotesk","Noto Sans SC",system-ui,sans-serif;--f-mono:"JetBrains Mono",ui-monospace,Menlo,monospace}
@media (prefers-color-scheme:dark){:root:not([data-theme="light"]){--bg:#111615;--surface:#182020;--sunk:#1f2828;--fg:#e4ebe9;--muted:#9aa8a5;--line:#2e3a39;
--accent:#5cc4b5;--accent-soft:#1d3532;--ok:#6cc48f;--bad:#f2879e;--warn:#e0b44f;--l-task:#f0956a;--l-sub:#e0b44f;--l-ins:#5cc4b5;--l-cap:#a5a8f5;--l-dia:#f2879e;color-scheme:dark}}
:root[data-theme="dark"]{--bg:#111615;--surface:#182020;--sunk:#1f2828;--fg:#e4ebe9;--muted:#9aa8a5;--line:#2e3a39;
--accent:#5cc4b5;--accent-soft:#1d3532;--ok:#6cc48f;--bad:#f2879e;--warn:#e0b44f;--l-task:#f0956a;--l-sub:#e0b44f;--l-ins:#5cc4b5;--l-cap:#a5a8f5;--l-dia:#f2879e;color-scheme:dark}
*{box-sizing:border-box}body{background:var(--bg);color:var(--fg);font-family:var(--f-body);font-size:15px;line-height:1.7}
.wrap{max-width:1000px;margin:0 auto;padding-block:32px 64px;padding-left:max(16px,env(safe-area-inset-left,0px));padding-right:max(16px,env(safe-area-inset-right,0px))}
h1,h2,h3{font-family:var(--f-head);text-wrap:balance;line-height:1.3;margin:0}h1{font-size:clamp(24px,4vw,32px)}h2{font-size:21px;display:flex;gap:10px;align-items:baseline}h3{font-size:16px}
p{margin:0}.muted{color:var(--muted)}.note{font-size:12.5px;color:var(--muted)}
section{padding-top:32px;display:grid;gap:14px}.sec-n{font-family:var(--f-mono);font-size:13px;color:var(--muted)}
.lv{display:inline-flex;align-items:center;gap:6px;font-family:var(--f-mono);font-size:12px;font-weight:600;color:var(--l)}.lv::before{content:"";width:9px;height:9px;border-radius:2px;background:var(--l)}
.eyebrow{font-size:12px;letter-spacing:.1em;color:var(--accent);font-weight:700}
.cover{display:grid;gap:10px;grid-template-columns:2fr 1fr 1fr 1fr}.cover>div{background:var(--surface);border:1px solid var(--line);border-radius:8px;padding:14px 16px;display:grid;gap:6px;align-content:start;min-width:0}
.k{font-size:12px;color:var(--muted)}.big{font-family:var(--f-head);font-size:32px;font-weight:700;font-variant-numeric:tabular-nums;line-height:1.1}
dl.meta{display:grid;grid-template-columns:auto 1fr;gap:2px 12px;margin:0;font-size:13.5px}dl.meta dt{color:var(--muted)}dl.meta dd{margin:0;min-width:0}
.five{display:grid;gap:10px;grid-template-columns:repeat(auto-fit,minmax(170px,1fr))}.five a{display:grid;gap:4px;background:var(--surface);border:1px solid var(--line);border-top:4px solid var(--l);border-radius:8px;padding:12px 14px;text-decoration:none;color:var(--fg)}
.five .v{font-family:var(--f-head);font-size:22px;font-weight:700;font-variant-numeric:tabular-nums}.five .m{font-size:12.5px;color:var(--muted)}.five .c{font-size:13px}
.tbl{overflow-x:auto;background:var(--surface);border:1px solid var(--line);border-radius:8px}table{border-collapse:collapse;width:100%;font-size:13.5px;min-width:620px}
th,td{text-align:left;padding:8px 11px;border-bottom:1px solid var(--line);vertical-align:top}th{font-size:12.5px;color:var(--muted);background:var(--sunk);font-weight:600}tr:last-child td{border-bottom:0}
td.num{font-family:var(--f-mono);font-variant-numeric:tabular-nums;white-space:nowrap}
.tr{position:relative;display:block;height:12px;background:var(--sunk);border-radius:3px;min-width:120px}.fl{position:absolute;left:0;top:0;bottom:0;border-radius:3px;background:var(--c)}
.fl.o{background:transparent;border:1.5px solid var(--c)}.ci{position:absolute;top:50%;height:2px;margin-top:-1px;background:var(--fg);opacity:.6}
.pill{display:inline-block;font-size:12px;font-weight:600;padding:0 8px;border-radius:999px;white-space:nowrap}.pill.ok{background:color-mix(in srgb,var(--ok) 18%,transparent);color:var(--ok)}
.pill.bad{background:color-mix(in srgb,var(--bad) 15%,transparent);color:var(--bad)}.pill.na{background:var(--sunk);color:var(--muted)}.pill.warn{background:color-mix(in srgb,var(--warn) 18%,transparent);color:var(--warn)}
.na-box{border:1px dashed var(--line);border-radius:8px;padding:12px 14px;color:var(--muted);font-size:13.5px}
.callout{border-left:4px solid var(--accent);background:var(--accent-soft);padding:12px 16px;border-radius:0 8px 8px 0;display:grid;gap:6px}
.two{display:grid;gap:14px;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));align-items:start}.two>div{min-width:0;display:grid;gap:8px}
.radar{background:#fff;border:1px solid var(--line);border-radius:8px;padding:8px;overflow-x:auto}.radar svg{width:100%;min-width:560px;max-width:none;height:auto;display:block;margin:0 auto}
figure{margin:0;display:grid;gap:6px;min-width:0}video,figure img{width:100%;max-width:100%;border-radius:6px;border:1px solid var(--line);background:#000}figcaption{font-size:12.5px;color:var(--muted)}
.clips{display:grid;gap:12px;grid-template-columns:repeat(auto-fit,minmax(min(100%,460px),1fr))}.zoom{justify-self:start;font:inherit;font-size:12.5px;padding:2px 10px;border:1px solid var(--line);border-radius:999px;background:var(--surface);color:var(--fg);cursor:pointer}.zoom:focus-visible{outline:2px solid var(--accent);outline-offset:2px}#lb{position:fixed;inset:0;z-index:50;background:rgba(0,0,0,.88);display:none;place-items:center;padding:16px}#lb.on{display:grid}#lb video{width:auto;height:auto;max-width:min(100%,1920px);max-height:calc(100vh - 80px);border:0;border-radius:4px}#lb .bar{display:flex;gap:12px;align-items:center;justify-content:space-between;width:min(100%,1920px);color:#ddd;font-size:13px;margin-bottom:8px}#lb button{font:inherit;font-size:13px;padding:4px 12px;border:1px solid #666;border-radius:999px;background:#222;color:#fff;cursor:pointer}#lb .in{display:grid;justify-items:center;max-width:100%}
ul{margin:0;padding-left:1.2em;display:grid;gap:4px}code{font-family:var(--f-mono);font-size:.88em;background:var(--sunk);border-radius:4px;padding:0 4px;overflow-wrap:anywhere}
.concl ol{margin:0;padding-left:1.4em;display:grid;gap:10px;max-width:none}.concl ol>li>b{display:block}.concl ul{margin-top:4px;gap:2px;font-size:14px}
.big-concl{margin-top:18px;padding:16px 20px;gap:10px}.big-concl h3{margin:0;font-size:20px}.big-concl ol{gap:14px;font-size:16px}.big-concl ol>li>b{font-size:17px;margin-bottom:2px}.big-concl ul{font-size:15px;gap:4px;padding-left:1.1em}.big-concl ul li{line-height:1.6}
.seg{display:inline-flex;border:1px solid var(--line);border-radius:999px;overflow:hidden;width:max-content}.seg button{font:inherit;font-size:13px;padding:4px 14px;border:0;background:var(--surface);color:var(--muted);cursor:pointer}.seg button.on{background:var(--accent);color:#fff}.seg button:focus-visible{outline:2px solid var(--accent);outline-offset:2px}#clipgroups{display:grid;gap:18px}.cg{display:grid;gap:8px}
@media (max-width:720px){.cover{grid-template-columns:1fr 1fr}.cover>div:first-child{grid-column:1/-1}}
.xs td.c{text-align:center;font-variant-numeric:tabular-nums;background:color-mix(in srgb,var(--ok) var(--a),transparent)}
.xs td.c small{display:block;font-size:11px;opacity:.75}
.glance .gl-one{font-size:16px;line-height:1.6;margin:4px 0 10px}
.gl-two{display:grid;gap:12px;grid-template-columns:repeat(auto-fit,minmax(280px,1fr))}.gl-two ul{margin:2px 0;padding-left:1.2em;display:grid;gap:3px}
.gl-box{background:var(--surface);border:1px solid var(--line);border-radius:8px;padding:10px 14px}.gl-box ul{font-size:15px;gap:8px}.gl-h small{font-weight:400;color:var(--muted);font-size:13px}.gl-h{font-weight:700;margin:6px 0 2px}.gl-h.ok{color:var(--ok)}.gl-h.bad{color:var(--bad)}
.gl-chips{display:flex;flex-wrap:wrap;gap:6px}.gl-chips .chip{display:grid;padding:6px 10px;border-radius:6px;border:1px solid var(--line);text-decoration:none;color:var(--fg);
background:color-mix(in srgb,var(--ok) var(--a),var(--surface));min-width:7em}.gl-chips .chip span{font-size:12px;color:var(--muted)}
.kpis{display:grid;gap:10px;grid-template-columns:repeat(auto-fit,minmax(170px,1fr))}.kpis>div{background:var(--surface);border:1px solid var(--line);border-radius:8px;padding:10px 12px;display:grid;gap:2px}
.kpis b{font-family:var(--f-head);font-size:20px}.kpis span{font-size:13px}.kpis small{font-size:12px;color:var(--muted)}
.pill.ok{background:color-mix(in srgb,var(--ok) 18%,transparent);color:var(--ok)}.pill.warn{background:color-mix(in srgb,var(--warn) 22%,transparent);color:var(--fg)}
"""


def generator_note(script):
    """页脚：本页由哪个评测代码文件、哪个代码版本生成（报告只由评测代码出，页面版本能对回代码）。
    代码版本优先读 git（工作站），没有 git 时读批跑同步代码时写的 CODE_VERSION（P110）。"""
    import subprocess
    from pathlib import Path
    repo = Path(__file__).resolve().parents[3]
    ver = None
    try:
        h = subprocess.run(["git", "-C", str(repo), "rev-parse", "--short", "HEAD"], capture_output=True, text=True, timeout=5)
        if h.returncode == 0:
            dirty = subprocess.run(["git", "-C", str(repo), "status", "--porcelain", "--", "tools/kosmo/a2a_report"],
                                   capture_output=True, text=True, timeout=5).stdout.strip()
            ver = h.stdout.strip() + ("（报告代码有未提交改动）" if dirty else "")
    except Exception:
        pass
    if ver is None and (repo / "CODE_VERSION").exists():
        ver = (repo / "CODE_VERSION").read_text().strip()
    return (f"<div class='wrap'><p class='note'>本页由评测代码自动生成：maxinsights_sim_self/tools/kosmo/a2a_report/{script}"
            f"（代码版本 {ver or '未记录'}）。改报告请改这份代码再重新生成，不要直接改页面。</p></div>")

def no_bmk(h):
    """报告里不说 BMK，说 Task（12-18 用户：两者不是一种东西）。代码里的文字已改；这里兜底数据带进来的字样
    （结束原因、诊断结论、能力雷达标题、旧 meta.json）。只改看得见的文字和 title 提示，不动标签、链接和脚本。"""
    def txt(t):
        t = t.replace("墙钟到 BMK_WALL_DEADLINE", "到墙钟上限").replace("（BMK_WALL_DEADLINE，", "（").replace("BMK_WALL_DEADLINE", "墙钟上限")
        t = re.sub(r"BMK ((?:\w+ )?能力雷达)", r"\1", t)
        t = t.replace("商超具身 BMK", "商超具身测评").replace("具身 BMK", "具身测评")
        return re.sub(r"(?<![A-Za-z_])BMK(?![A-Za-z0-9_])", "Task", t)
    out = []
    for part in re.split(r"(<script\b.*?</script>|<style\b.*?</style>|<[^>]+>)", h, flags=re.S | re.I):
        if not part.startswith("<"):
            out.append(txt(part))
        elif part[:7].lower() in ("<script", "<style>", "<style ") or "BMK" not in part:
            out.append(part)
        else:
            out.append(re.sub(r"(title|aria-label)='([^']*)'", lambda m: f"{m.group(1)}='{txt(m.group(2))}'", part))
    return "".join(out)
