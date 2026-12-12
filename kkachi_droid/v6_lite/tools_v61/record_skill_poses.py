"""v6.1: record the joint angles that the packed policies really use, per skill, for the exact-collision audit.

Runs the same rollouts as verify_v6_all.py (no OpenGL needed) and samples the simulated joint angles at 50 Hz.
Writes bundle_v6/recorded_skill_poses.npz with arrays `q` (N x 14, rad) and `skill` (N,), which
audit_cad_v6.py Gate 5 then checks with exact mesh booleans. Usage:  python3 tools_v61/record_skill_poses.py
"""
from __future__ import annotations

import pathlib
import sys

import numpy as np

V6_DIR = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(V6_DIR))

import train_and_pack_v6 as T  # noqa: E402
import verify_v6_all as V  # noqa: E402

LOG: list[np.ndarray] = []
TAG: list[str] = []
_cnt = [0]
_orig_step = T.V6OpenLoopSim.step_1khz


def _rec_step(self, q_target, current_scale=1.0):
    _orig_step(self, q_target, current_scale)
    _cnt[0] += 1
    if _cnt[0] % 20 == 0:
        LOG.append(self.data.qpos[self.qadr].copy())
        TAG.append(_cur[0])


_cur = ["setup"]
_orig_roll = V.run_onnx_rollout


def _rec_roll(sim, sess, steps, cmd_fn, eye=None, skill_name="locomotion", **kw):
    _cur[0] = skill_name
    try:
        return _orig_roll(sim, sess, steps, cmd_fn, eye, skill_name, **kw)
    finally:
        _cur[0] = "setup"


_orig_side = V.side_roll_targets


def _rec_side(*a, **kw):
    _cur[0] = "standup"  # v6.2: the side roll before the standup policy is part of self-righting
    return _orig_side(*a, **kw)


def main() -> None:
    T.V6OpenLoopSim.step_1khz = _rec_step
    V.run_onnx_rollout = _rec_roll
    V.side_roll_targets = _rec_side
    V.mujoco.Renderer = lambda model, height=540, width=720: V._BlankRenderer(height, width)
    try:
        V.main()
    finally:
        q = np.array([x for x, t in zip(LOG, TAG) if t != "setup"])
        tag = np.array([t for t in TAG if t != "setup"])
        out = V6_DIR / "bundle_v6" / "recorded_skill_poses.npz"
        np.savez_compressed(out, q=q, skill=tag)
        print(f"[record] {len(q)} poses -> {out}")
        for sk in sorted(set(tag.tolist())):
            qq = q[tag == sk]
            print(sk, "min", np.round(qq.min(0), 2).tolist(), "max", np.round(qq.max(0), 2).tolist())


if __name__ == "__main__":
    main()
