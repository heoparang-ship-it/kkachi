"""
KKACHI-Droid v6.0 Ultra-Low-Cost (~₩150k) — Full 9-Benchmark 1 kHz IMU-Only ONNX Verification & Render Suite
============================================================================================================
Evaluates the ACTUAL exported `bundle_v6/kkachi_v6.app` IMU-ONLY ONNX policies (`obs[1,144] -> act[1,14]`)
inside 1 kHz MuJoCo physics (`±1.00°` MG92B / `±1.25°` MG90S backlash + honest `5.0V` `0.30 N*m` / `0.19 N*m`
torque-speed & thermal curves, ZERO joint encoders!) and renders high-resolution oak-desk audit sheets:
  - `kkachi_v6_4view_master.png`     (243 mm Chibi 2.5-Head 4-View + Onboard OV5647 Cam & VL53L0X ToF HUD!)
  - `kkachi_v6_8skills_showcase.png` (Push, Walk, Kick, Scroll Hug, Skates, Bow, 25° Tilt, 4-Way Standup!)
"""

from __future__ import annotations

import json
import math
import pathlib
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw

V6_DIR = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(V6_DIR))

from deploy_v6_pca9685 import StridedObsBuilder144, tilt_deg_from_quat, verify_and_load_app
from eye_ai_v6 import UnstillOpticalEyeEngineV6
from standup_v62 import side_fall_direction, side_roll_targets
from train_and_pack_v6 import (
    ACT_DIM,
    ACTION_SCALE_V6,
    HOME_V6,
    V6OpenLoopSim,
    make_cmd8,
)


def render_cam(
    renderer: mujoco.Renderer,
    data: mujoco.MjData,
    lookat: tuple[float, float, float],
    dist: float,
    azim: float,
    elev: float,
    title: str,
) -> Image.Image:
    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam.lookat[:] = lookat
    cam.distance = dist
    cam.azimuth = azim
    cam.elevation = elev
    renderer.update_scene(data, camera=cam)
    im = Image.fromarray(renderer.render())
    draw = ImageDraw.Draw(im, "RGBA")
    draw.rectangle([12, 12, 12 + min(im.width - 24, len(title) * 8 + 24), 40], fill=(12, 15, 22, 205))
    draw.text((22, 19), title, fill=(248, 250, 252, 255))
    return im


def run_onnx_rollout(
    sim: V6OpenLoopSim,
    sess,
    steps: int,
    cmd_fn,
    eye: UnstillOpticalEyeEngineV6 | None = None,
    skill_name: str = "locomotion",
    init_q_cmd: np.ndarray | None = None,
    capture_step: int = -1,
    renderer: mujoco.Renderer | None = None,
    cam_cfg: tuple | None = None,
    push_at: dict[int, tuple[float, float]] | None = None,
) -> tuple[dict, Image.Image | None]:
    builder = StridedObsBuilder144(home_pose=HOME_V6, act_dim=ACT_DIM)
    q_cmd0 = HOME_V6.copy() if init_q_cmd is None else init_q_cmd.copy()
    pg0, _, _ = sim.read_imu_mpu6050(rng=None)
    builder.reset(init_proj_g=pg0, init_q_cmd=q_cmd0)
    prev_q_cmd = q_cmd0.copy()
    prev_act = ((q_cmd0 - HOME_V6) / ACTION_SCALE_V6).astype(np.float64)
    phase = 0.0
    snap_img = None

    x0, y0, _ = sim.data.qpos[sim.root_qadr : sim.root_qadr + 3].copy()
    max_tilt = 0.0
    peak_torque_nm = 0.0
    scroll_held_ticks = 0

    for st in range(steps):
        if push_at and st in push_at:
            fx, fy = push_at[st]
            sim.data.xfrc_applied[sim.torso_id, 0] = fx
            sim.data.xfrc_applied[sim.torso_id, 1] = fy
        else:
            sim.data.xfrc_applied[sim.torso_id, :] = 0.0

        cmd8 = cmd_fn(st, steps, phase)
        proj_g, gyro_b, _ = sim.read_imu_mpu6050(rng=None)
        obs = builder.push_and_build(proj_g, gyro_b, prev_q_cmd, prev_act, cmd8)
        act = sess.run(["actions"], {"obs": obs[None, :]})[0][0]
        q_tgt = HOME_V6 + act.astype(np.float64) * ACTION_SCALE_V6

        if eye is not None:
            tel = eye.step(0.02, st * 0.02, float(cmd8[0]), float(cmd8[2]), skill_name)
            sim.set_iris(tel.iris_openness)

        sim.step_control_50hz(q_tgt)
        prev_q_cmd = q_tgt
        prev_act = act.astype(np.float64)
        phase += 2.0 * math.pi * 2.5 * 0.02

        _, _, q_now = sim.read_imu_mpu6050(rng=None)
        max_tilt = max(max_tilt, tilt_deg_from_quat(q_now))
        peak_torque_nm = max(peak_torque_nm, float(np.max(np.abs(sim.servo.last_torque))))
        if float(sim.data.qpos[sim.scroll_qadr + 2]) > 0.055:
            scroll_held_ticks += 1

        if st == capture_step and renderer is not None and cam_cfg is not None:
            lk, dist, az, el, ttl = cam_cfg
            rx, ry, _ = sim.data.qpos[sim.root_qadr : sim.root_qadr + 3]
            snap_img = render_cam(renderer, sim.data, (float(rx) + lk[0], float(ry) + lk[1], lk[2]), dist, az, el, ttl)

    sim.data.xfrc_applied[sim.torso_id, :] = 0.0
    x1, y1, z1 = sim.data.qpos[sim.root_qadr : sim.root_qadr + 3].copy()
    _, _, q_end = sim.read_imu_mpu6050(rng=None)
    metrics = {
        "dx_mm": round(float(x1 - x0) * 1000.0, 1),
        "dy_mm": round(float(y1 - y0) * 1000.0, 1),
        "final_z_mm": round(float(z1) * 1000.0, 1),
        "final_tilt_deg": round(tilt_deg_from_quat(q_end), 2),
        "max_tilt_deg": round(max_tilt, 2),
        "peak_torque_nm": round(peak_torque_nm, 4),
        "max_thermal_pct": round(float(np.max(sim.servo.thermal)) * 100.0, 1),
        "scroll_held_ticks": scroll_held_ticks,
    }
    return metrics, snap_img


class _BlankRenderer:
    """v6.1 headless fallback: physics benchmarks still run when no OpenGL (EGL/OSMesa/GLFW) is available.
    Pictures come out blank; set MUJOCO_GL=egl (GPU) or MUJOCO_GL=osmesa (CPU) to get real images."""

    def __init__(self, height: int = 540, width: int = 720) -> None:
        self.h, self.w = height, width

    def update_scene(self, *a, **k) -> None:
        pass

    def render(self) -> np.ndarray:
        return np.zeros((self.h, self.w, 3), dtype=np.uint8)

    def close(self) -> None:
        pass


def _make_renderer(model, height: int = 540, width: int = 720):
    try:
        return mujoco.Renderer(model, height=height, width=width)
    except Exception as e:  # no display / no GL context
        print(f"[verify] OpenGL renderer unavailable ({type(e).__name__}: {e}); images will be blank. "
              "Try MUJOCO_GL=egl or MUJOCO_GL=osmesa.")
        return _BlankRenderer(height, width)


def main() -> None:
    app_path = V6_DIR / "bundle_v6" / "kkachi_v6.app"
    sessions, parity = verify_and_load_app(app_path)
    eye = UnstillOpticalEyeEngineV6()

    sim = V6OpenLoopSim(skates=False)
    sim_sk = V6OpenLoopSim(skates=True)
    rend = _make_renderer(sim.model)
    rend_sk = _make_renderer(sim_sk.model)

    # Hard honesty gate on motor_config_v6.yaml curves!
    assert float(np.max(sim.profile.plateau[:8])) <= 0.30 + 1e-6, "MG92B leg torque exceeded 0.30 N*m!"
    assert float(np.max(sim.profile.plateau[8:])) <= 0.19 + 1e-6, "MG90S upper torque exceeded 0.19 N*m!"

    # ---- A. Render 4-View Master Photo Comparison Sheet (`kkachi_v6_4view_master.png`) ----
    sim.reset_standing()
    sim.set_mini_gat(False)
    sim.set_iris(0.92)
    # View 1: Exact 1:1 Master Photo Scroll-Hug Hero (Curious Head Tilt + 1-DoF Wing Scroll Hug + Nest & Gat!)
    sim.data.qpos[sim.qadr[8]] = -0.06
    sim.data.qpos[sim.qadr[9]] = 0.05
    sim.data.qpos[sim.qadr[10]] = -0.14
    sim.data.qpos[sim.qadr[11]] = 0.10
    sim.data.qpos[sim.qadr[12]] = 0.10
    sim.data.qpos[sim.scroll_qadr : sim.scroll_qadr + 3] = [0.0713, 0.0, 0.137]
    sim.data.qpos[sim.ball_qadr : sim.ball_qadr + 3] = [0.80, -0.80, 0.018]
    mujoco.mj_forward(sim.model, sim.data)
    v1 = render_cam(
        rend, sim.data, (-0.01, -0.02, 0.120), 0.56, 142, -16,
        "1. v6.1 SCROLL-HUG HERO (245mm | ~692g | ~202k KRW | Head 105.6mm > Pebble 99.6mm)",
    )

    # View 2 & 3: Swept-Back Wing Hero & Front 2.5-Head Chibi Proportion
    sim.reset_standing()
    sim.set_iris(0.92)
    sim.data.qpos[sim.qadr[8]] = -0.05
    sim.data.qpos[sim.qadr[10]] = -0.12
    sim.data.qpos[sim.scroll_qadr : sim.scroll_qadr + 3] = [0.80, 0.80, 0.00825]
    sim.data.qpos[sim.ball_qadr : sim.ball_qadr + 3] = [0.80, -0.80, 0.018]
    mujoco.mj_forward(sim.model, sim.data)
    v2 = render_cam(
        rend, sim.data, (-0.01, -0.01, 0.120), 0.54, 138, -15,
        "2. SWEPT-BACK WING HERO (14/14 MG92B+MG90S on PCA9685 @ 5.0V + Sapphire Tail)",
    )
    v3 = render_cam(
        rend, sim.data, (0.0, 0.0, 0.120), 0.54, 180, -10,
        "3. FRONT 2.5-HEAD CHIBI PROPORTION (105.6mm Leica Head > 99.6mm Oat Pebble)",
    )

    # View 4: Real Onboard 1st-Person OV5647 Leica Camera (through SK16 Iris) + VL53L0X ToF HUD!
    sim.data.qpos[sim.qadr[9]] = 0.44
    sim.data.qpos[sim.scroll_qadr : sim.scroll_qadr + 3] = [0.23, 0.048, 0.00825]
    sim.data.qpos[sim.ball_qadr : sim.ball_qadr + 3] = [0.21, -0.048, 0.018]
    mujoco.mj_forward(sim.model, sim.data)
    rend.update_scene(sim.data, camera="leica_cam")
    v4 = Image.fromarray(rend.render())
    d4 = ImageDraw.Draw(v4, "RGBA")
    d4.rectangle([12, 12, 575, 40], fill=(12, 15, 22, 205))
    d4.text((22, 19), "4. ONBOARD OV5647 Pi Zero Cam (through SK16 Iris) + VL53L0X ToF", fill=(248, 250, 252, 255))
    tof_m = sim.read_tof_vl53l0x_m()
    cliff_flag = tof_m > eye.CLIFF_DROP_THRESHOLD_M
    hx0, hy0 = v4.width - 240, v4.height - 86
    d4.rectangle([hx0, hy0, v4.width - 14, v4.height - 14], fill=(10, 14, 24, 225), outline=(59, 130, 246, 255))
    d4.text((hx0 + 10, hy0 + 8), f"VL53L0X @0x29: {int(round(tof_m * 1000))} mm", fill=(147, 197, 253, 255))
    d4.text((hx0 + 10, hy0 + 28), f"CLIFF BRAKE: {'ACTIVE' if cliff_flag else 'SAFE DESK'}", fill=(248, 113, 113, 255) if cliff_flag else (74, 222, 128, 255))
    bar_w = int(max(4, min(200, (tof_m / 0.60) * 200)))
    d4.rectangle([hx0 + 10, hy0 + 50, hx0 + 210, hy0 + 62], fill=(30, 41, 59, 255))
    d4.rectangle([hx0 + 10, hy0 + 50, hx0 + 10 + bar_w, hy0 + 62], fill=(239, 68, 68, 255) if cliff_flag else (34, 197, 94, 255))

    master_4v = Image.new("RGB", (1440, 1080), (14, 18, 26))
    master_4v.paste(v1, (0, 0))
    master_4v.paste(v2, (720, 0))
    master_4v.paste(v3, (0, 540))
    master_4v.paste(v4, (720, 540))
    master_4v.save(V6_DIR / "kkachi_v6_4view_master.png")

    # ---- B. Run ALL 9 IMU-Only 5.0V ONNX Physics Benchmarks & Capture 8-Skill Showcase! ----
    results: dict = {
        "version": "6.0.0",
        "voltage_v": 5.0,
        "obs_mode": "imu_only_open_loop_pwm_144d",
        "leg_plateau_torque_nm": round(float(np.max(sim.profile.plateau[:8])), 4),
        "upper_plateau_torque_nm": round(float(np.max(sim.profile.plateau[8:])), 4),
        "max_configured_cutoff_rpm": round(float(np.max(sim.profile.cutoff)) * 60.0 / (2.0 * math.pi), 1),
        "parity": parity,
        "benchmarks": {},
    }
    shots: list[Image.Image] = []

    # [1] Stand + 1.05 N External Lateral Push Recovery (IMU-Only 5.0V MG92B!)
    sim.reset_standing()
    m_push, im_push = run_onnx_rollout(
        sim, sessions["locomotion"], 90,
        lambda s, n, ph: make_cmd8(vx=0.0, phase=ph, prog=s / float(n)),
        eye=eye, skill_name="locomotion", capture_step=24, renderer=rend,
        cam_cfg=((0.0, 0.0, 0.120), 0.54, 145, -15, "1. 1.05N PUSH RECOVERY (IMU-Only 5.0V MG92B)"),
        push_at={k: (0.25, -1.05) for k in range(18, 28)},
    )
    m_push["ok"] = m_push["final_z_mm"] > 115.0 and m_push["final_tilt_deg"] < 12.0
    results["benchmarks"]["stand_push_1N"] = m_push
    shots.append(im_push)

    # [2] IMU-Only 5.0V ONNX Chibi Waddle Walk (3.3 s, dx > 120 mm)
    sim.reset_standing()
    m_walk, im_walk = run_onnx_rollout(
        sim, sessions["locomotion"], 165,
        lambda s, n, ph: make_cmd8(vx=0.85, phase=ph, prog=s / float(n - 1)),
        eye=eye, skill_name="locomotion", capture_step=90, renderer=rend,
        cam_cfg=((0.0, 0.0, 0.120), 0.54, 134, -16, "2. IMU-ONLY 5.0V ONNX CHIBI WALK (0.30 N*m)"),
    )
    m_walk["ok"] = m_walk["dx_mm"] > 120.0 and m_walk["final_tilt_deg"] < 15.0 and m_walk["max_thermal_pct"] < 35.0
    results["benchmarks"]["onnx_chibi_walk"] = m_walk
    shots.append(im_walk)

    # [3] KICK! IMU-Only Phase-Locked Right-Toe Dribble-Strike (`Y = -29.8 mm`, ball > 160 mm!)
    sim.reset_standing()
    sim.data.qpos[sim.ball_qadr : sim.ball_qadr + 3] = [0.0645, -0.0298, 0.018]
    sim.data.qvel[sim.ball_vadr : sim.ball_vadr + 6] = 0.0
    mujoco.mj_forward(sim.model, sim.data)
    bx0, by0 = float(sim.data.qpos[sim.ball_qadr]), float(sim.data.qpos[sim.ball_qadr + 1])
    m_kick, im_kick = run_onnx_rollout(
        sim, sessions["soccer_kick"], 120,
        lambda s, n, ph: make_cmd8(vx=0.0, phase=ph, prog=min(1.0, s / 94.0)),
        eye=eye, skill_name="soccer_kick", capture_step=32, renderer=rend,
        cam_cfg=((0.06, 0.0, 0.110), 0.60, 130, -16, "3. KICK! RIGHT-TOE DRIBBLE-STRIKE (5.0V MG92B)"),
    )
    bx1, by1 = float(sim.data.qpos[sim.ball_qadr]), float(sim.data.qpos[sim.ball_qadr + 1])
    ball_dist_mm = round(math.hypot(bx1 - bx0, by1 - by0) * 1000.0, 1)
    m_kick["ball_travel_mm"] = ball_dist_mm
    m_kick["ok"] = ball_dist_mm > 160.0 and m_kick["final_z_mm"] > 115.0 and m_kick["final_tilt_deg"] < 14.0
    results["benchmarks"]["onnx_soccer_kick"] = m_kick
    shots.append(im_kick)

    # [4] WING-HUG! 1-DoF C-Arch Wing Physical 8g Memo Scroll Carry + Clean Desk Drop
    sim.reset_standing()
    q_hug0 = sim.prepare_wing_hug_scroll()
    m_hug, im_hug = run_onnx_rollout(
        sim, sessions["wing_hug_deliver"], 120,
        lambda s, n, ph: make_cmd8(vx=(0.55 if s < 90 else 0.0), phase=ph, hug=(1.0 if s < 90 else 0.0), prog=s / float(n - 1)),
        eye=eye, skill_name="wing_hug_deliver", init_q_cmd=q_hug0, capture_step=55, renderer=rend,
        cam_cfg=((0.0, 0.0, 0.120), 0.53, 140, -15, "4. 1-DOF WING-HUG 8g MEMO SCROLL CARRY"),
    )
    dropped_z_mm = round(float(sim.data.qpos[sim.scroll_qadr + 2]) * 1000.0, 1)
    m_hug["dropped_z_mm"] = dropped_z_mm
    m_hug["ok"] = m_hug["scroll_held_ticks"] >= 85 and dropped_z_mm < 22.0 and m_hug["final_tilt_deg"] < 14.0
    results["benchmarks"]["onnx_wing_hug_carry"] = m_hug
    shots.append(im_hug)

    # [5] RIDE! Snap-On Mini Roller-Skate Wide-Stance Push-Stride & Crouch Glide (`dx > 120 mm`!)
    sim_sk.reset_standing()
    m_sk, im_sk = run_onnx_rollout(
        sim_sk, sessions["roller_skate_glide"], 190,
        lambda s, n, ph: make_cmd8(vx=0.0, phase=ph, prog=min(1.0, s / 170.0)),
        eye=eye, skill_name="roller_skate_glide", capture_step=130, renderer=rend_sk,
        cam_cfg=((0.0, 0.0, 0.135), 0.58, 130, -14, "5. SNAP-ON ROLLER-SKATE CROUCH GLIDE (No Hip-Yaw)"),
    )
    m_sk["ok"] = abs(m_sk["dx_mm"]) > 120.0 and m_sk["final_z_mm"] > 135.0 and m_sk["final_tilt_deg"] < 18.0
    results["benchmarks"]["onnx_roller_skate_glide"] = m_sk
    shots.append(im_sk)

    # [6] Magnetic Mini-Gat Seonbi Bow + Curious 25-deg Head-Roll Showcase
    sim.reset_standing()
    sim.set_mini_gat(True)
    _, im_bow = run_onnx_rollout(
        sim, sessions["scholar_bow"], 95,
        lambda s, n, ph: make_cmd8(phase=ph, prog=s / float(n - 1)),
        eye=eye, skill_name="scholar_bow", capture_step=47, renderer=rend,
        cam_cfg=((0.0, 0.0, 0.125), 0.57, 138, -15, "6. MAGNETIC MINI-GAT SEONBI BOW (MG90S 5.0V)"),
    )
    shots.append(im_bow)

    sim.reset_standing()
    sim.set_mini_gat(False)
    _, im_cur = run_onnx_rollout(
        sim, sessions["curious_greet"], 95,
        lambda s, n, ph: make_cmd8(phase=ph, prog=s / float(n - 1)),
        eye=eye, skill_name="curious_greet", capture_step=47, renderer=rend,
        cam_cfg=((0.0, 0.0, 0.122), 0.53, 146, -13, "7. 25-DEG HEAD-ROLL + SK16 IRIS CH14 GAZE"),
    )
    shots.append(im_cur)

    # [7..10] ALL 4-Way Physical Self-Righting (`standup.onnx`: Front, Back, Right, Left @ 0.30/0.19 N*m!)
    sr_results = {}
    im_sr = None
    fall_quats = {
        "front": [0.7071, 0.0, 0.7071, 0.0],
        "back":  [0.7071, 0.0, -0.7071, 0.0],
        "right": [0.7071, 0.7071, 0.0, 0.0],
        "left":  [0.7071, -0.7071, 0.0, 0.0],
    }
    for dname, fq in fall_quats.items():
        mujoco.mj_resetData(sim.model, sim.data)
        sim.servo.reset()
        sim.data.qpos[sim.qadr] = HOME_V6
        sim.data.qpos[sim.root_qadr : sim.root_qadr + 3] = [0.0, 0.0, 0.058]
        sim.data.qpos[sim.root_qadr + 3 : sim.root_qadr + 7] = fq
        mujoco.mj_forward(sim.model, sim.data)
        for _ in range(120):
            mujoco.mj_step(sim.model, sim.data)
        sim.pose_limiter.reset()
        # v6.2: lying on a side -> roll onto the belly first (fixed key poses, standup_v62.py), then the policy
        q_sr0 = HOME_V6.copy()
        side = side_fall_direction(sim.read_imu_mpu6050(rng=None)[0])
        if side is not None:
            for q_sr0 in side_roll_targets(side, HOME_V6, sim.lo, sim.hi):
                sim.step_control_50hz(q_sr0)

        m_sr, snap = run_onnx_rollout(
            sim, sessions["standup"], 270,
            lambda s, n, ph: make_cmd8(phase=ph, prog=s / float(n - 1)),
            eye=eye, skill_name="standup", init_q_cmd=q_sr0,
            capture_step=(245 if dname == "back" else -1),
            renderer=(rend if dname == "back" else None),
            cam_cfg=((0.0, 0.0, 0.120), 0.54, 140, -15, "8. 4-WAY IMU-ONLY SELF-RIGHTING (0.30 N*m ALL 4!)"),
        )
        if snap is not None:
            im_sr = snap
        ok_sr = m_sr["final_z_mm"] > 115.0 and m_sr["final_tilt_deg"] < 15.0
        sr_results[dname] = {
            "ok": ok_sr,
            "final_z_mm": m_sr["final_z_mm"],
            "final_tilt_deg": m_sr["final_tilt_deg"],
            "peak_torque_nm": m_sr["peak_torque_nm"],
        }
    results["benchmarks"]["onnx_4way_self_righting"] = sr_results
    if im_sr is not None:
        shots.append(im_sr)

    # Assemble 4x2 8-Skill Showcase Board (`kkachi_v6_8skills_showcase.png`)
    board = Image.new("RGB", (720 * 4, 540 * 2), (12, 15, 22))
    for i, sh in enumerate(shots[:8]):
        if sh is not None:
            board.paste(sh, ((i % 4) * 720, (i // 4) * 540))
    board.save(V6_DIR / "kkachi_v6_8skills_showcase.png")

    all_ok = (
        results["benchmarks"]["stand_push_1N"]["ok"]
        and results["benchmarks"]["onnx_chibi_walk"]["ok"]
        and results["benchmarks"]["onnx_soccer_kick"]["ok"]
        and results["benchmarks"]["onnx_wing_hug_carry"]["ok"]
        and results["benchmarks"]["onnx_roller_skate_glide"]["ok"]
        and all(v["ok"] for v in sr_results.values())
    )
    results["all_9_benchmarks_pass"] = all_ok
    (V6_DIR / "verify_v6_report.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(json.dumps(results, indent=2))
    if not all_ok:
        sys.exit(1)


if __name__ == "__main__":
    main()
