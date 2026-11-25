"""P110 宿主机：给有录像的回合出评测视频（eval_video.py，判定面板按 K01–K03），再剪最后 11 s（保持 1280 宽原分辨率，crf 20；原来缩到 854 宽 + crf 32，文字和手部糊）。
  python3.11 p110_clips.py <代码目录> <输出目录> <回合目录>...   （回合目录 = /mnt/data/yelin/sim/out/<run>/<任务>）"""
import json, subprocess, sys, time
from pathlib import Path
SIM = Path("/mnt/data/yelin/sim"); OUT = SIM / "out"; ROOTFS = "/mnt/data/yelin/geniesim4/rootfs"
code, dst = Path(sys.argv[1]), Path(sys.argv[2]); dst.mkdir(parents=True, exist_ok=True)
man = {m["task"]: m for m in json.load(open(code / "configs/kosmo_g2/manifest.json"))}
rep_rel = "/report/" + str(dst.relative_to(SIM / "report"))
base = (f"ctr -n default run --rm --rootfs --mount type=bind,src={code},dst=/code,options=rbind:ro "
        f"--mount type=bind,src={OUT},dst=/runs,options=rbind:ro --mount type=bind,src={SIM}/report,dst=/report,options=rbind:rw "
        f"--mount type=bind,src={SIM}/fonts,dst=/fonts,options=rbind:ro {ROOTFS}")
for e in map(Path, sys.argv[3:]):
    task = e.name; m = man[task]
    hooks = sorted(e.glob("hook/*/frames.json")); vids = sorted(e.glob("video/*/head.webm"))
    if not hooks or not vids:
        print(task, "无录像"); continue
    (dst / f"{task}.bind.json").write_text(json.dumps(m["bindings"], ensure_ascii=False))
    rel = lambda p: "/runs/" + str(p.relative_to(OUT))
    full = f"{rep_rel}/{task}_full.mp4"
    r = subprocess.run(f"{base} clip_{int(time.time()*1000)%10**8} /usr/bin/python3.12 /code/tools/eval_video.py {rel(hooks[-1].parent)} {rel(vids[-1].parent)} {full} "
                       f"--spec /code/{m['spec']} \"$(cat {dst}/{task}.bind.json)\" --contract /code/contracts/placeholder_geniesim.yaml "
                       f"--font /fonts/NotoSansCJK-Regular.ttc --cams head,hand_right --title '{m['spec']} {m['layout']} · Opus 5.5 + Agent2Act' < /dev/null",
                       shell=True, capture_output=True, text=True)
    if not (dst / f"{task}_full.mp4").exists():
        print(task, "评测视频失败", r.stdout[-200:], r.stderr[-300:]); continue
    subprocess.run(f"{base} ff_{int(time.time()*1000)%10**8} /usr/bin/ffmpeg -loglevel error -y -sseof -11 -i {full} "
                   f"-c:v libx264 -crf 20 -preset slow -pix_fmt yuv420p -movflags +faststart -an {rep_rel}/{task}_last11s.mp4 < /dev/null", shell=True, capture_output=True, text=True)
    print(task, "ok", (r.stdout.strip().splitlines() or [""])[0][:160])
