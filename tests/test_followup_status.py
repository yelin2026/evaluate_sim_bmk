"""报告里没跑某项跟进时说明原因（a2a_report/followup_status.py）。"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/kosmo/a2a_report"))
import followup_status as FS  # noqa: E402


def test_reasons(tmp_path):
    assert "没有起自动跟进" in FS.why_missing(tmp_path, "ROBUST")
    (tmp_path / "followups.json").write_text(json.dumps({"isolation": []}))
    assert "还没有这一项" in FS.why_missing(tmp_path, "LANG_LADDER")
    (tmp_path / "followups.json").write_text(json.dumps({"switches": {"ROBUST": "0", "CORNER": "0", "CTRACK": "1"}}))
    r = FS.why_missing(tmp_path, "ROBUST", "CORNER")
    assert "ROBUST=0" in r and "CORNER=0" in r
    assert "followup.log" in FS.why_missing(tmp_path, "CTRACK")


def test_dut_short_g1():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/kosmo/a2a_report"))
    import report_auto as RA
    g1 = [{"planner": {"model": "gemini-4-argon"}, "task": "bmkgen_g1_nav_nav_turn_l0"}]
    g2 = [{"planner": {"model": "gemini-4-argon"}, "task": "bmkgen_nine_nav_g2m_nav_turn_l0", "platform": "g2_crsb_90d"}]
    assert RA.dut_short_of(g1, "x").endswith("Agent2FootAct")
    assert RA.dut_short_of(g2, "x").endswith("Agent2Act")
