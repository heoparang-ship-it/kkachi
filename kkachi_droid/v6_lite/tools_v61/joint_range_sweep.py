"""v6.1b: measure each joint's collision-free range from the standing pose, with servo bodies included.

Run from v6_lite/:  python tools_v61/joint_range_sweep.py [joint ...]
Each joint is turned alone from 0 rad outward in 1 deg steps (both directions, up to the old v6.0 range) until any
two parts on different bodies overlap by more than 1 mm^3 (see pose_overlap.py). Prints the first blocked angle
and the parts that touch; writes tools_v61/joint_range_report.json. safety_v61.py takes these minus ~2 deg.
"""
from __future__ import annotations

import json
import math
import pathlib
import sys

import numpy as np

V6 = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(V6))
sys.path.insert(0, str(V6 / "tools_v61"))
from pose_overlap import JOINTS, check  # noqa: E402

HOME = np.array([0, 0, 0, 0, 0, 0, 0, 0, 0, 0.04, 0, 2.25, 2.25, 0], dtype=float)
OLD_RANGE = {
    "left_hip_roll": (-0.62, 0.62), "right_hip_roll": (-0.62, 0.62),
    "left_hip_pitch": (-1.68, 1.35), "right_hip_pitch": (-1.68, 1.35),
    "left_knee": (-1.55, 1.15), "right_knee": (-1.55, 1.15),
    "left_ankle": (-1.15, 1.15), "right_ankle": (-1.15, 1.15),
    "neck_yaw": (-2.2, 2.2), "neck_pitch": (-0.68, 0.82), "head_roll": (-0.55, 0.55),
    "wing_left_pitch": (-2.45, 2.45), "wing_right_pitch": (-2.45, 2.45), "tail_pitch": (-1.25, 1.05),
}


def sweep(j: str, step_deg: float = 1.0) -> dict:
    i = JOINTS.index(j)
    out = {}
    for sgn, key in ((-1.0, "lo"), (+1.0, "hi")):
        lim = OLD_RANGE[j][0 if sgn < 0 else 1]
        a = HOME[i]
        free, hit = a, None
        while True:
            a_next = a + sgn * math.radians(step_deg)
            if (sgn < 0 and a_next < lim) or (sgn > 0 and a_next > lim):
                free = lim
                break
            q = HOME.copy()
            q[i] = a_next
            h = check(q)
            if h:
                hit = h
                break
            free = a = a_next
        out[key] = round(free, 3)
        out[key + "_blocked_by"] = hit[:3] if hit else None
    return out


def main() -> None:
    js = sys.argv[1:] or JOINTS
    rep_p = V6 / "tools_v61" / "joint_range_report.json"
    rep = json.loads(rep_p.read_text()) if rep_p.exists() else {}
    for j in js:
        rep[j] = sweep(j)
        print(j, rep[j], flush=True)
    rep_p.write_text(json.dumps(rep, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()
