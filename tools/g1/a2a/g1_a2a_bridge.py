"""Moved to Agent2FootAct (agent2footact.bridge); this entry point stays for old commands.

The G1 Agent2Act bridge, its walking-base parts (base_goal, odometry, arm rate limit, fall signals), the G1 URDF,
the Dex1 embodiment and the Agent2Act config templates live in the Agent2FootAct repo
(/home/yelin/codes/Agent2FootAct). The commit this repo uses is pinned in tools/g1/a2a/AGENT2FOOTACT_COMMIT;
tools/g1/a2a/fetch_agent2footact.sh puts it into third_party/Agent2FootAct. Same arguments as agent2footact.bridge.
"""
import os
import runpy
import sys
from pathlib import Path

A2F = Path(os.environ.get("A2F", Path(__file__).resolve().parents[3] / "third_party" / "Agent2FootAct"))
sys.path.insert(0, str(A2F / "src"))
runpy.run_module("agent2footact.bridge", run_name="__main__")
