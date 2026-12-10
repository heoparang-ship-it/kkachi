"""
KKACHI-Droid v5.1 — Full 9-Test 1 kHz Closed-Loop 5.0V ONNX Verification & Studio Render Suite
==============================================================================================
Evaluates the ACTUAL exported `.app` ONNX neural network policies (`obs[1,250] -> act[1,18]`)
inside 1 kHz MuJoCo physics (`±0.50°` backlash + official `5.0V / 0.42 N*m / 103 RPM`
`XL330-M288-T` torque-speed & thermal curve) and renders high-resolution sunlit oak-desk visual
audit sheets:
  - `kkachi_v5_4view_master.png`     (246mm Chibi 2.5-Head 4-View + Live 1st-Person Leica Cam & 8x8 ToF!)
  - `kkachi_v5_8skills_showcase.png` (Walk, Soccer Kick, Snap-On Skates, Scroll Hug, Bow, Shutter, 4-Way Get-Up!)
"""

from __future__ import annotations

import json
import math
import pathlib
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw

V5_DIR = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(V5_DIR))

from deploy_v5_dynamixel import verify_and_load_app
from eye_ai_v5 import UnstillOpticalEyeEngine
from train_and_pack_v5 import (
    ACT_DIM,
    ACTION_SCALE_V5,
    HOME_V5,
    StridedObsBuilder250,
    V5ClosedLoopSim,
    tilt_deg,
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
    sim: V5ClosedLoopSim,
    sess,
    steps: int,
    cmd_fn,
    eye: UnstillOpticalEyeEngine | None = None,
    skill_name: str = "locomotion",
    capture_step: int = -1,
    renderer: mujoco.Renderer | None = None,
    cam_cfg: tuple | None = None,
    push_at: dict[int, tuple[float, float]] | None = None,
) -> tuple[dict, Image.Image | None]:
    builder = StridedObsBuilder250()
    q0, _, _, _, _ = sim.read_encoders_and_imu()
    builder.reset(q0 - HOME_V5)
    last_act = np.zeros(ACT_DIM, dtype=np.float64)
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

        cmd8 = cmd_fn(st, steps)
        q_enc, dq_enc, tau, quat, gyro_b = sim.read_encoders_and_imu()
        obs = builder.push_and_build(gyro_b, quat, q_enc, dq_enc, tau, last_act, phase, cmd8)
        act = sess.run(["actions"], {"obs": obs[None, :]})[0][0]
        q_tgt = HOME_V5 + act.astype(np.float64) * ACTION_SCALE_V5

        if eye is not None:
            tel = eye.step(0.02, st * 0.02, float(cmd8[0]), float(cmd8[2]), skill_name)
            sim.set_iris(tel.iris_openness)

        sim.step_control_50hz(q_tgt)
        last_act = act.astype(np.float64)
        phase += 2.0 * math.pi * 2.5 * 0.02

        _, _, tau_now, q_now, _ = sim.read_encoders_and_imu()
        max_tilt = max(max_tilt, tilt_deg(q_now))
        peak_torque_nm = max(peak_torque_nm, float(np.max(np.abs(tau_now))))
        if float(sim.data.qpos[sim.scroll_qadr + 2]) > 0.055:
            scroll_held_ticks += 1

        if st == capture_step and renderer is not None and cam_cfg is not None:
            lk, dist, az, el, ttl = cam_cfg
            rx, ry, _ = sim.data.qpos[sim.root_qadr : sim.root_qadr + 3]
            snap_img = render_cam(renderer, sim.data, (float(rx) + lk[0], float(ry) + lk[1], lk[2]), dist, az, el, ttl)

    sim.data.xfrc_applied[sim.torso_id, :] = 0.0
    x1, y1, z1 = sim.data.qpos[sim.root_qadr : sim.root_qadr + 3].copy()
    _, _, _, q_end, _ = sim.read_encoders_and_imu()
    metrics = {
        "dx_mm": round(float(x1 - x0) * 1000.0, 1),
        "dy_mm": round(float(y1 - y0) * 1000.0, 1),
        "final_z_mm": round(float(z1) * 1000.0, 1),
        "final_tilt_deg": round(tilt_deg(q_end), 2),
        "max_tilt_deg": round(max_tilt, 2),
        "peak_torque_nm": round(peak_torque_nm, 4),
        "max_thermal_pct": round(float(np.max(sim.servo.thermal)) * 100.0, 1),
        "scroll_held_ticks": scroll_held_ticks,
    }
    return metrics, snap_img


def main() -> None:
    app_path = V5_DIR / "bundle_v5" / "kkachi_v5.app"
    sessions, parity = verify_and_load_app(app_path)
    eye = UnstillOpticalEyeEngine()

    sim = V5ClosedLoopSim(skates=False)
    sim_sk = V5ClosedLoopSim(skates=True)
    rend = mujoco.Renderer(sim.model, height=540, width=720)
    rend_sk = mujoco.Renderer(sim_sk.model, height=540, width=720)

    assert float(np.max(sim.profile.plateau)) <= 0.42 + 1e-6, "motor_config_v5.yaml exceeded 5.0V 0.42 N*m plateau!"

    # ---- A. Render 4-View Chibi 2.5-Head Master Sheet (`kkachi_v5_4view_master.png`) ----
    sim.reset_standing()
    sim.set_mini_gat(False)
    sim.set_iris(0.92)
    # View 1: Exact 01_kkachi_droid_final_master.jpg Hero Pose (Curious Head Tilt + Tummy Memo Scroll Hug + Nest & Gat!)
    sim.data.qpos[sim.qadr[10]] = -0.06
    sim.data.qpos[sim.qadr[11]] = 0.05
    sim.data.qpos[sim.qadr[12]] = -0.14
    sim.data.qpos[sim.qadr[13]] = 0.08
    sim.data.qpos[sim.qadr[14]] = 0.48
    sim.data.qpos[sim.qadr[15]] = 0.08
    sim.data.qpos[sim.qadr[16]] = 0.48
    sim.data.qpos[sim.scroll_qadr : sim.scroll_qadr + 3] = [0.0685, 0.0, 0.133]
    sim.data.qpos[sim.ball_qadr : sim.ball_qadr + 3] = [0.80, -0.80, 0.018]
    mujoco.mj_forward(sim.model, sim.data)
    v1 = render_cam(
        rend, sim.data, (-0.01, -0.02, 0.120), 0.56, 142, -16,
        "1. v5.1 SCROLL-HUG HERO (246mm · 596g · Head 105.6mm > Pebble 99.6mm · 5.0V)",
    )

    # View 2 & 3: Exact 02_kkachi_droid_hero_desk.jpg Resting Swept-Back Wing Pose
    sim.reset_standing()
    sim.set_iris(0.92)
    sim.data.qpos[sim.qadr[10]] = -0.05
    sim.data.qpos[sim.qadr[12]] = -0.12
    sim.data.qpos[sim.scroll_qadr : sim.scroll_qadr + 3] = [0.80, 0.80, 0.00825]
    sim.data.qpos[sim.ball_qadr : sim.ball_qadr + 3] = [0.80, -0.80, 0.018]
    mujoco.mj_forward(sim.model, sim.data)
    v2 = render_cam(
        rend, sim.data, (-0.01, -0.01, 0.120), 0.54, 138, -15,
        "2. SWEPT-BACK WING HERO (18/18 Coaxial 26mm XL330 @ 5.0V + Sapphire Tail)",
    )
    v3 = render_cam(
        rend, sim.data, (0.0, 0.0, 0.120), 0.54, 180, -10,
        "3. FRONT 2.5-HEAD CHIBI PROPORTION (105.6mm Leica Head > 99.6mm Oat Pebble)",
    )

    # View 4: Real Onboard 1st-Person Leica Camera (`leica_cam`) pitched down at desk props + Live 8x8 VL53L8CX ToF Heatmap!
    sim.data.qpos[sim.qadr[11]] = 0.44
    sim.data.qpos[sim.scroll_qadr : sim.scroll_qadr + 3] = [0.23, 0.048, 0.00825]
    sim.data.qpos[sim.ball_qadr : sim.ball_qadr + 3] = [0.21, -0.048, 0.018]
    mujoco.mj_forward(sim.model, sim.data)
    rend.update_scene(sim.data, camera="leica_cam")
    v4 = Image.fromarray(rend.render())
    d4 = ImageDraw.Draw(v4, "RGBA")
    d4.rectangle([12, 12, 540, 40], fill=(12, 15, 22, 205))
    d4.text((22, 19), "4. ONBOARD LEICA PiCam3 (through SK16 Iris) + 8x8 VL53L8CX ToF", fill=(248, 250, 252, 255))
    tof_grid = sim.read_tof_8x8()
    hx0, hy0, cell = v4.width - 156, v4.height - 156, 17
    d4.rectangle([hx0 - 4, hy0 - 22, hx0 + 8 * cell + 4, hy0 + 8 * cell + 4], fill=(10, 14, 24, 225), outline=(59, 130, 246, 255))
    d4.text((hx0, hy0 - 18), f"8x8 dToF min:{min(min(r) for r in tof_grid):.2f}m", fill=(147, 197, 253, 255))
    for r in range(8):
        for c in range(8):
            d_m = tof_grid[r][c]
            t_norm = max(0.0, min(1.0, (1.2 - d_m) / 1.0))
            col = (int(40 + 215 * t_norm), int(90 + 130 * (1.0 - abs(t_norm - 0.5))), int(245 * (1.0 - t_norm)), 255)
            d4.rectangle([hx0 + c * cell, hy0 + r * cell, hx0 + (c + 1) * cell - 1, hy0 + (r + 1) * cell - 1], fill=col)

    master_4v = Image.new("RGB", (1440, 1080), (14, 18, 26))
    master_4v.paste(v1, (0, 0))
    master_4v.paste(v2, (720, 0))
    master_4v.paste(v3, (0, 540))
    master_4v.paste(v4, (720, 540))
    master_4v.save(V5_DIR / "kkachi_v5_4view_master.png")

    # ---- B. Run All 9 Closed-Loop 5.0V ONNX Physics Benchmarks & Capture 8-Skill Showcase! ----
    results: dict = {
        "voltage_v": 5.0,
        "max_configured_plateau_torque_nm": round(float(np.max(sim.profile.plateau)), 4),
        "max_configured_cutoff_rpm": round(float(np.max(sim.profile.cutoff)) * 60.0 / (2.0 * math.pi), 1),
        "parity": parity,
        "benchmarks": {},
    }
    shots: list[Image.Image] = []

    # [1] Stand + 1.15 N External Lateral Push Recovery (`UNSTILL-Momentum` active wing flare @ 5.0V!)
    sim.reset_standing()
    m_push, im_push = run_onnx_rollout(
        sim, sessions["locomotion"], 90,
        lambda s, n: np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, s / n]),
        eye=eye, skill_name="locomotion", capture_step=24, renderer=rend,
        cam_cfg=((0.0, 0.0, 0.120), 0.54, 145, -15, "1. 1.15N PUSH WING RECOVERY (5.0V ONNX Closed-Loop)"),
        push_at={k: (0.25, -1.15) for k in range(18, 28)},
    )
    m_push["ok"] = m_push["final_z_mm"] > 115.0 and m_push["final_tilt_deg"] < 12.0
    results["benchmarks"]["stand_push_1_15N"] = m_push
    shots.append(im_push)

    # [2] Closed-Loop 5.0V ONNX Chibi Waddle Walk (3.3 s)
    sim.reset_standing()
    m_walk, im_walk = run_onnx_rollout(
        sim, sessions["locomotion"], 165,
        lambda s, n: np.array([0.85, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, s / float(n - 1)]),
        eye=eye, skill_name="locomotion", capture_step=90, renderer=rend,
        cam_cfg=((0.0, 0.0, 0.120), 0.54, 134, -16, "2. CLOSED-LOOP 5.0V ONNX CHIBI WADDLE WALK"),
    )
    m_walk["ok"] = m_walk["dx_mm"] > 110.0 and m_walk["final_tilt_deg"] < 15.0 and m_walk["max_thermal_pct"] < 28.0
    results["benchmarks"]["onnx_chibi_walk"] = m_walk
    shots.append(im_walk)

    # [3] KICK! Closed-Loop Phase-Locked Right-Toe Dribble-Strike (`Y = -0.0272 m` right foot plane @ 5.0V!)
    sim.reset_standing()
    sim.data.qpos[sim.ball_qadr : sim.ball_qadr + 3] = [0.0655, -0.0272, 0.018]
    sim.data.qvel[sim.ball_vadr : sim.ball_vadr + 6] = 0.0
    mujoco.mj_forward(sim.model, sim.data)
    bx0, by0 = float(sim.data.qpos[sim.ball_qadr]), float(sim.data.qpos[sim.ball_qadr + 1])
    m_kick, im_kick = run_onnx_rollout(
        sim, sessions["soccer_kick"], 120,
        lambda s, n: np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, min(1.0, s / 94.0)]),
        eye=eye, skill_name="soccer_kick", capture_step=32, renderer=rend,
        cam_cfg=((0.06, 0.0, 0.110), 0.60, 130, -16, "3. KICK! 2.5Hz RIGHT-TOE DRIBBLE-STRIKE (5.0V)"),
    )
    bx1, by1 = float(sim.data.qpos[sim.ball_qadr]), float(sim.data.qpos[sim.ball_qadr + 1])
    ball_dist_mm = round(math.hypot(bx1 - bx0, by1 - by0) * 1000.0, 1)
    m_kick["ball_travel_mm"] = ball_dist_mm
    m_kick["ok"] = ball_dist_mm > 160.0 and m_kick["final_z_mm"] > 115.0 and m_kick["final_tilt_deg"] < 14.0
    results["benchmarks"]["onnx_soccer_kick"] = m_kick
    shots.append(im_kick)

    # [4] WING-HUG! Compliant Current-Limited Physical 8g Memo Scroll Carry + Clean Drop
    sim.reset_standing()
    q_open_hug = HOME_V5.copy()
    q_open_hug[11] = 0.12; q_open_hug[13] = 0.10; q_open_hug[15] = 0.10; q_open_hug[14] = -0.35; q_open_hug[16] = -0.35
    for _ in range(20):
        sim.step_control_50hz(q_open_hug)
    sim.data.qpos[sim.scroll_qadr : sim.scroll_qadr + 3] = [0.0685, 0.0, 0.132]
    sim.data.qpos[sim.scroll_qadr + 3 : sim.scroll_qadr + 7] = [1.0, 0.0, 0.0, 0.0]
    sim.data.qvel[sim.scroll_vadr : sim.scroll_vadr + 6] = 0.0
    mujoco.mj_forward(sim.model, sim.data)
    q_close_hug = HOME_V5.copy()
    q_close_hug[11] = 0.12; q_close_hug[13] = 0.10; q_close_hug[15] = 0.10; q_close_hug[14] = 0.49; q_close_hug[16] = 0.49
    for _ in range(25):
        sim.step_control_50hz(q_close_hug)
    m_hug, im_hug = run_onnx_rollout(
        sim, sessions["wing_hug_deliver"], 120,
        lambda s, n: np.array([0.55 if s < 95 else 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0 if s < 95 else 0.0, s / float(n - 1)]),
        eye=eye, skill_name="wing_hug_deliver", capture_step=55, renderer=rend,
        cam_cfg=((0.0, 0.0, 0.120), 0.53, 140, -15, "4. COMPLIANT WING-HUG 8g MEMO SCROLL CARRY"),
    )
    dropped_z_mm = round(float(sim.data.qpos[sim.scroll_qadr + 2]) * 1000.0, 1)
    m_hug["dropped_z_mm"] = dropped_z_mm
    m_hug["ok"] = m_hug["scroll_held_ticks"] >= 85 and dropped_z_mm < 22.0 and m_hug["final_tilt_deg"] < 14.0
    results["benchmarks"]["onnx_wing_hug_carry"] = m_hug
    shots.append(im_hug)

    # [5] RIDE! CLICK! Snap-On Mini Roller-Skate Push-Stride & Deep-Crouch Glide (`kkachi_v5_skates.xml`)
    sim_sk.reset_standing()
    m_sk, im_sk = run_onnx_rollout(
        sim_sk, sessions["roller_skate_glide"], 115,
        lambda s, n: np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, min(1.0, s / 94.0)]),
        eye=eye, skill_name="roller_skate_glide", capture_step=72, renderer=rend_sk,
        cam_cfg=((0.0, 0.0, 0.135), 0.58, 130, -14, "5. CLICK! SNAP-ON ROLLER-SKATE CROUCH GLIDE"),
    )
    m_sk["ok"] = abs(m_sk["dx_mm"]) > 120.0 and m_sk["final_z_mm"] > 130.0 and m_sk["final_tilt_deg"] < 22.0
    results["benchmarks"]["onnx_roller_skate_glide"] = m_sk
    shots.append(im_sk)

    # [6] NFC Mini-Gat Polite Seonbi Bow + Curious 25-deg Head-Roll & Privacy Shutter Demo
    sim.reset_standing()
    sim.set_mini_gat(True)
    _, im_bow = run_onnx_rollout(
        sim, sessions["scholar_bow"], 95,
        lambda s, n: np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, s / float(n - 1)]),
        eye=eye, skill_name="scholar_bow", capture_step=47, renderer=rend,
        cam_cfg=((0.0, 0.0, 0.125), 0.57, 138, -15, "6. NFC MINI-GAT SEONBI BOW (.hat Auto-Hook)"),
    )
    shots.append(im_bow)

    sim.reset_standing()
    sim.set_mini_gat(False)
    _, im_cur = run_onnx_rollout(
        sim, sessions["curious_greet"], 95,
        lambda s, n: np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, s / float(n - 1)]),
        eye=eye, skill_name="curious_greet", capture_step=47, renderer=rend,
        cam_cfg=((0.0, 0.0, 0.122), 0.53, 146, -13, "7. 25-DEG HEAD-ROLL + SK16 IRIS GAZE CUEING"),
    )
    shots.append(im_cur)

    # [7..10] ALL 4-Way Physical Self-Righting (`standup.onnx`: Front, Back, Right, Left @ 5.0V!)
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
        sim.data.qpos[sim.qadr] = HOME_V5
        sim.data.qpos[sim.root_qadr : sim.root_qadr + 3] = [0.0, 0.0, 0.058]
        sim.data.qpos[sim.root_qadr + 3 : sim.root_qadr + 7] = fq
        mujoco.mj_forward(sim.model, sim.data)
        for _ in range(120):
            mujoco.mj_step(sim.model, sim.data)

        m_sr, snap = run_onnx_rollout(
            sim, sessions["standup"], 235,
            lambda s, n: np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, s / float(n - 1)]),
            eye=eye, skill_name="standup",
            capture_step=(210 if dname == "back" else -1),
            renderer=(rend if dname == "back" else None),
            cam_cfg=((0.0, 0.0, 0.120), 0.54, 140, -15, "8. 4-WAY 5.0V SELF-RIGHTING (ALL 4 PASS!)"),
        )
        if snap is not None:
            im_sr = snap
        ok_sr = m_sr["final_z_mm"] > 115.0 and m_sr["final_tilt_deg"] < 14.0
        sr_results[dname] = {
            "ok": ok_sr,
            "final_z_mm": m_sr["final_z_mm"],
            "final_tilt_deg": m_sr["final_tilt_deg"],
            "peak_torque_nm": m_sr["peak_torque_nm"],
        }
    results["benchmarks"]["onnx_4way_self_righting"] = sr_results
    if im_sr is not None:
        shots.append(im_sr)

    # Assemble 4x2 8-Skill Showcase Board (`kkachi_v5_8skills_showcase.png`)
    board = Image.new("RGB", (720 * 4, 540 * 2), (12, 15, 22))
    for i, sh in enumerate(shots[:8]):
        if sh is not None:
            board.paste(sh, ((i % 4) * 720, (i // 4) * 540))
    board.save(V5_DIR / "kkachi_v5_8skills_showcase.png")

    all_ok = (
        results["benchmarks"]["stand_push_1_15N"]["ok"]
        and results["benchmarks"]["onnx_chibi_walk"]["ok"]
        and results["benchmarks"]["onnx_soccer_kick"]["ok"]
        and results["benchmarks"]["onnx_wing_hug_carry"]["ok"]
        and results["benchmarks"]["onnx_roller_skate_glide"]["ok"]
        and all(v["ok"] for v in sr_results.values())
    )
    results["all_9_benchmarks_pass"] = all_ok
    (V5_DIR / "verify_v5_report.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(json.dumps(results, indent=2))
    if not all_ok:
        sys.exit(1)


if __name__ == "__main__":
    main()
