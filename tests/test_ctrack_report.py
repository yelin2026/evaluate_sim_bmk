"""C 轨并进五层报告：汇总（ctrack_summary.py）和子页面（ctrack_report.py）。"""
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/kosmo/a2a_report"))
import ctrack_report as CR  # noqa: E402


def _bank(tmp):
    b = tmp / "bank"; b.mkdir()
    items = [{"id": "p1", "type": "point_object", "answer_format": "pixel", "gt": {"box": [10, 10, 50, 50], "center": [30, 30]},
              "image_size": [640, 400], "family": "fine_stack", "run": "r"},
             {"id": "p2", "type": "point_object", "answer_format": "pixel", "gt": {"box": [10, 10, 50, 50], "center": [30, 30]},
              "image_size": [640, 400], "family": "fine_stack", "run": "r"},
             {"id": "h1", "type": "holding_object", "answer_format": "choice", "gt": {"answer": "yes"}, "family": "nav_turn", "run": "r"}]
    (b / "bank.jsonl").write_text("\n".join(json.dumps(x) for x in items))
    r = tmp / "run"; r.mkdir()
    ans = [{"id": "p1", "answer": [30, 30], "latency_s": 2}, {"id": "p2", "answer": [47, 75], "latency_s": 2},   # 0–1000 坐标：换算后 (30, 30)
           {"id": "h1", "answer": "yes", "latency_s": 1}]
    (r / "answers.jsonl").write_text("\n".join(json.dumps(x) for x in ans))
    (r / "run.json").write_text(json.dumps({"model": "gemini", "effort": "low", "bank_version": "t", "split": "eval"}))
    return b, r


def test_summary_and_page(tmp_path):
    b, r = _bank(tmp_path)
    D = tmp_path / "data"
    subprocess.run([sys.executable, str(ROOT / "tools/kosmo/ctrack_summary.py"), str(b), str(r), str(D)], check=True)
    C = json.loads((D / "ctrack.json").read_text())
    assert C["all"]["n"] == 3 and C["all"]["correct"] == 2
    po = C["by_type"]["point_object"]
    assert po["pixel_out_of_image"] == 0 or po["correct_rescaled"] >= po["correct"]
    s = CR.summary(C)
    assert s["n"] == 3 and "指出物体位置" in s["by_type"]
    eps = [{"spec": "fine_stack", "success": False}, {"spec": "nav_turn", "success": True}]
    html = CR.render(D, {"fine_stack": "叠放"}, {"fine_stack": "精细操作", "nav_turn": "导航"}, eps)
    assert "按题型" in html and "和 A 轨对照" in html and "精细操作" in html


def test_page_without_data(tmp_path):
    assert "本轮没有 C 轨结果" in CR.render(tmp_path, {}, {}, [])
