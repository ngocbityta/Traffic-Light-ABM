"""SUMO 1.27.1 (SL2015) runner wired directly to the NEW Output LeVanLuong dataset
(calibration_20261228_v2/du_lieu/dau_vao_*.json and video_*.json.gz).

Reuses exact measured site geometry & UTM->BEV transform from calibration_20261227/sumo_geom.json.
"""
import os
import sys
from pathlib import Path

WORK = Path(__file__).resolve().parents[1] / "calibration_20261228_v2"
OLD_WORK = Path(__file__).resolve().parents[1] / "calibration_20261227"
sys.path.insert(0, str(OLD_WORK))
sys.path.insert(0, str(WORK))

import common_v2 as CM2  # noqa: E402
import sumo_runner as SR  # noqa: E402

# Monkey-patch SR.MP.kich_ban ONLY inside this runner to read the NEW dau_vao_*.json files!
def run_clip_v2(clip, seed, p, timeout=300):
    orig_kb = SR.MP.kich_ban
    SR.MP.kich_ban = CM2.kich_ban_v2
    try:
        return SR.run_clip(clip, seed, p, timeout=timeout)
    finally:
        SR.MP.kich_ban = orig_kb
