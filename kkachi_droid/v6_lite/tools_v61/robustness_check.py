"""v6.1 robustness check for the trained ONNX skills (run from v6_lite/: `python tools_v61/robustness_check.py`).

verify_v6_all.py runs every benchmark once with a perfect sensor and perfectly zeroed servos. Real hardware has
neither, so this script re-runs walk / kick / skate / wing-hug / self-righting (v6.2) N times with
  * MPU6050 noise on the tilt sensor (same noise model used in training), and
  * a random fixed zero error per servo (uniform +-ZERO_DEG, i.e. what is left after a rough hand calibration),
and prints how many runs still pass the same pass lines as verify_v6_all.py. Results go to
`tools_v61/robustness_report.json`.
"""
from __future__ import annotations

import json
import math
import pathlib
import sys

import mujoco
import numpy as np

V6 = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(V6))
from deploy_v6_pca9685 import StridedObsBuilder144, tilt_deg_from_quat, verify_and_load_app  # noqa: E402
from train_and_pack_v6 import ACT_DIM, ACTION_SCALE_V6, HOME_V6, V6OpenLoopSim, make_cmd8  # noqa: E402
from standup_v62 import side_fall_direction, side_roll_targets  # noqa: E402

FALL_QUATS = {"front": [0.7071, 0.0, 0.7071, 0.0], "back": [0.7071, 0.0, -0.7071, 0.0],
              "right": [0.7071, 0.7071, 0.0, 0.0], "left": [0.7071, -0.7071, 0.0, 0.0]}

N_RUNS = int(sys.argv[1]) if len(sys.argv) > 1 else 8
ZERO_DEG = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0


def rollout(sim, sess, steps, cmd_fn, rng, zero_err, init_q=None):
    b = StridedObsBuilder144(home_pose=HOME_V6, act_dim=ACT_DIM)
    q0 = HOME_V6.copy() if init_q is None else init_q.copy()
    pg, _, _ = sim.read_imu_mpu6050(rng=rng)
    b.reset(init_proj_g=pg, init_q_cmd=q0)
    prev_q, prev_a, phase = q0.copy(), (q0 - HOME_V6) / ACTION_SCALE_V6, 0.0
    x0 = float(sim.data.qpos[sim.root_qadr])
    held = 0
    for st in range(steps):
        cmd8 = cmd_fn(st, steps, phase)
        pg, gy, _ = sim.read_imu_mpu6050(rng=rng)
        act = sess.run(["actions"], {"obs": b.push_and_build(pg, gy, prev_q, prev_a, cmd8)[None, :]})[0][0]
        q = HOME_V6 + act.astype(np.float64) * ACTION_SCALE_V6
        sim.step_control_50hz(q + zero_err)  # the servo horn sits a little off from where the program thinks
        prev_q, prev_a = q, act.astype(np.float64)
        phase += 2.0 * math.pi * 2.5 * 0.02
        if float(sim.data.qpos[sim.scroll_qadr + 2]) > 0.055:
            held += 1
    _, _, qe = sim.read_imu_mpu6050(rng=None)
    p = sim.data.qpos[sim.root_qadr : sim.root_qadr + 3]
    return dict(dx=(float(p[0]) - x0) * 1000.0, z=float(p[2]) * 1000.0, tilt=tilt_deg_from_quat(qe), held=held)


def main() -> None:
    sessions, _ = verify_and_load_app(V6 / "bundle_v6" / "kkachi_v6.app")
    sim, sk = V6OpenLoopSim(False), V6OpenLoopSim(True)
    res: dict[str, list] = {k: [] for k in ("walk", "kick", "skate", "wing_hug", "standup")}
    for i in range(N_RUNS):
        rng = np.random.default_rng(1000 + i)
        ze = np.radians(rng.uniform(-ZERO_DEG, ZERO_DEG, size=ACT_DIM))

        sim.reset_standing()
        m = rollout(sim, sessions["locomotion"], 165, lambda s, n, ph: make_cmd8(vx=0.85, phase=ph, prog=s / float(n - 1)), rng, ze)
        res["walk"].append(dict(m, ok=m["dx"] > 120.0 and m["tilt"] < 15.0))

        sim.reset_standing()
        sim.data.qpos[sim.ball_qadr : sim.ball_qadr + 3] = [0.0645, -0.0298, 0.018]
        sim.data.qvel[sim.ball_vadr : sim.ball_vadr + 6] = 0.0
        mujoco.mj_forward(sim.model, sim.data)
        b0 = sim.data.qpos[sim.ball_qadr : sim.ball_qadr + 2].copy()
        m = rollout(sim, sessions["soccer_kick"], 120, lambda s, n, ph: make_cmd8(vx=0.0, phase=ph, prog=min(1.0, s / 94.0)), rng, ze)
        m["ball"] = float(np.linalg.norm(sim.data.qpos[sim.ball_qadr : sim.ball_qadr + 2] - b0)) * 1000.0
        res["kick"].append(dict(m, ok=m["ball"] > 160.0 and m["z"] > 115.0 and m["tilt"] < 14.0))

        sk.reset_standing()
        m = rollout(sk, sessions["roller_skate_glide"], 190, lambda s, n, ph: make_cmd8(vx=0.0, phase=ph, prog=min(1.0, s / 170.0)), rng, ze)
        res["skate"].append(dict(m, ok=abs(m["dx"]) > 120.0 and m["z"] > 135.0 and m["tilt"] < 18.0))

        sim.reset_standing()
        qh = sim.prepare_wing_hug_scroll()
        m = rollout(sim, sessions["wing_hug_deliver"], 120, lambda s, n, ph: make_cmd8(vx=(0.55 if s < 90 else 0.0), phase=ph, hug=(1.0 if s < 90 else 0.0), prog=s / float(n - 1)), rng, ze, init_q=qh)
        res["wing_hug"].append(dict(m, ok=m["held"] >= 85 and m["tilt"] < 14.0))

        # v6.2 self-righting: fall direction cycles front/back/right/left over the runs
        d = list(FALL_QUATS)[i % 4]
        mujoco.mj_resetData(sim.model, sim.data)
        sim.servo.reset()
        sim.data.qpos[sim.qadr] = HOME_V6
        sim.data.qpos[sim.root_qadr : sim.root_qadr + 3] = [0.0, 0.0, 0.058]
        sim.data.qpos[sim.root_qadr + 3 : sim.root_qadr + 7] = FALL_QUATS[d]
        mujoco.mj_forward(sim.model, sim.data)
        for _ in range(120):
            mujoco.mj_step(sim.model, sim.data)
        sim.pose_limiter.reset()
        q0 = HOME_V6.copy()
        side = side_fall_direction(sim.read_imu_mpu6050(rng=rng)[0])
        if side is not None:
            for q0 in side_roll_targets(side, HOME_V6, sim.lo, sim.hi):
                sim.step_control_50hz(q0 + ze)
        m = rollout(sim, sessions["standup"], 270, lambda s, n, ph: make_cmd8(phase=ph, prog=s / float(n - 1)), rng, ze, init_q=q0)
        res["standup"].append(dict(m, fall=d, ok=m["z"] > 115.0 and m["tilt"] < 15.0))

    summary = {k: f"{sum(r['ok'] for r in v)}/{len(v)}" for k, v in res.items()}
    out = {"n_runs": N_RUNS, "zero_error_deg": ZERO_DEG, "imu_noise": "MPU6050 model from training", "pass": summary,
           "runs": {k: [{kk: (round(vv, 1) if isinstance(vv, float) else vv) for kk, vv in r.items()} for r in v] for k, v in res.items()}}
    (V6 / "tools_v61" / f"robustness_report_zero{ZERO_DEG:g}deg.json").write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print(json.dumps(summary))


if __name__ == "__main__":
    main()
