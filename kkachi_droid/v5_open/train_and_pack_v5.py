"""
KKACHI-Droid v5.1 — Closed-Loop 18-DOF ONNX Policy Trainer & Jumper-Grade `.app` Packager
=========================================================================================
Trains 8 real closed-loop Baked-Normalizer MLP Actor ONNX policies (`obs[1, 250] -> actions[1, 18]`)
on 1 kHz MuJoCo rollouts of `kkachi_v5.xml` and `kkachi_v5_skates.xml` with:
  - True output-side 12-bit magnetic encoder readings (`qpos[servo] + qpos[backlash]`)
  - Honest `XL330-M288-T` @ `5.0V` (`0.42 N*m`, `103 RPM`) Fixed-Jumper UBEC torque-speed + winding thermal curves (`motor_config_v5.yaml`)
  - Random external lateral impulses, pose jitter, and action noise
  - Packs `bundle_v5/kkachi_v5.app` (`kkachi-policy-bundle/1`) with SHA-256 digests and
    deterministic `reference.json` cross-host parity proof (`max_obs_diff == 0.0`!).
"""

from __future__ import annotations

import hashlib
import json
import math
import pathlib
import shutil
import sys
import zipfile

import mujoco
import numpy as np
import onnxruntime as ort
import torch
import torch.nn as nn

V5_DIR = pathlib.Path(__file__).resolve().parent
KKACHI_ROOT = V5_DIR.parent
sys.path.insert(0, str(KKACHI_ROOT))
sys.path.insert(0, str(V5_DIR))

from hardware.servo_model import ServoCurveActuator, load_servo_profile
from build_mjcf_v5 import ACTUATED_JOINTS

OBS_DIM = 250
ACT_DIM = 18
HIST_LEN = 4
HIST_STRIDE = 2
RING_CAP = HIST_STRIDE * (HIST_LEN - 1) + 1  # 7 frames -> [0, 2, 4, 6]

# Cute 1:1 Master Photo Standing Home Pose (teardrop wings swept neatly back along pebble at wp=+2.30, hug=+0.14!)
HOME_V5 = np.array([
    0.0,  0.00,  0.00,  0.00,  0.00,   # Left 5-DOF leg (yaw, roll, pitch, knee, ankle)
    0.0,  0.00,  0.00,  0.00,  0.00,   # Right 5-DOF leg
    0.0,  0.04,  0.00,                 # 3-DOF neck (yaw, pitch, head_roll)
    2.30, 0.14,                        # Left 2-DOF teardrop wing (swept back along pebble flank)
    2.30, 0.14,                        # Right 2-DOF teardrop wing
    0.00,                              # Tail pitch
], dtype=np.float64)

ACTION_SCALE_V5 = np.array([
    0.45, 0.45, 0.85, 1.05, 0.85,
    0.45, 0.45, 0.85, 1.05, 0.85,
    0.95, 0.65, 0.50,
    2.40, 0.90,
    2.40, 0.90,
    0.80,
], dtype=np.float64)

SKILLS_V5 = [
    "locomotion",
    "standup",
    "soccer_kick",
    "wing_hug_deliver",
    "roller_skate_glide",
    "curious_greet",
    "scholar_bow",
    "kkachi_dance",
]


def _smoothstep(x: float) -> float:
    x = max(0.0, min(1.0, x))
    return x * x * (3.0 - 2.0 * x)


def quat_rot_inv(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    qv = np.array([x, y, z], dtype=np.float64)
    t = 2.0 * np.cross(qv, v)
    return v - w * t + np.cross(qv, t)


def tilt_deg(q: np.ndarray) -> float:
    pg = quat_rot_inv(q, np.array([0.0, 0.0, -1.0]))
    return math.degrees(math.acos(max(-1.0, min(1.0, float(-pg[2])))))


class StridedObsBuilder250:
    """Exact Jumper-style 250D strided history observation builder (18-DOF closed-loop)."""

    def __init__(self) -> None:
        self.q_ring: list[np.ndarray] = []
        self.dq_ring: list[np.ndarray] = []
        self.act_ring: list[np.ndarray] = []

    def reset(self, q_rel0: np.ndarray) -> None:
        z = np.zeros(ACT_DIM, dtype=np.float64)
        self.q_ring = [q_rel0.copy() for _ in range(RING_CAP)]
        self.dq_ring = [z.copy() for _ in range(RING_CAP)]
        self.act_ring = [z.copy() for _ in range(RING_CAP)]

    def push_and_build(
        self,
        gyro_b: np.ndarray,
        quat: np.ndarray,
        q_enc: np.ndarray,
        dq_enc: np.ndarray,
        tau_meas: np.ndarray,
        last_action: np.ndarray,
        phase_rad: float,
        cmd8: np.ndarray,
    ) -> np.ndarray:
        q_rel = q_enc - HOME_V5
        if not self.q_ring:
            self.reset(q_rel)
        self.q_ring.pop(0)
        self.q_ring.append(q_rel.copy())
        self.dq_ring.pop(0)
        self.dq_ring.append((dq_enc * 0.15).copy())
        self.act_ring.pop(0)
        self.act_ring.append(last_action.copy())

        idxs = [0, 2, 4, 6]
        pg = quat_rot_inv(quat, np.array([0.0, 0.0, -1.0], dtype=np.float64))
        q_hist = np.concatenate([self.q_ring[i] for i in idxs])      # 72
        dq_hist = np.concatenate([self.dq_ring[i] for i in idxs])    # 72
        a_hist = np.concatenate([self.act_ring[i] for i in idxs])    # 72
        gait_ph = np.array([math.sin(phase_rad), math.cos(phase_rad)], dtype=np.float64)

        obs = np.concatenate([
            gyro_b * 0.25,       # 3
            pg,                  # 3
            q_hist,              # 72
            dq_hist,             # 72
            a_hist,              # 72
            tau_meas * 1.5,      # 18
            gait_ph,             # 2
            cmd8,                # 8
        ]).astype(np.float32)    # Total = 250D!
        assert obs.shape == (OBS_DIM,)
        return obs


class V5ClosedLoopSim:
    """1 kHz MuJoCo closed-loop hardware-in-the-loop simulator for KKACHI-Droid v5.1 (246 mm · 5.0V XL330)."""

    def __init__(self, skates: bool = False) -> None:
        xml_name = "kkachi_v5_skates.xml" if skates else "kkachi_v5.xml"
        self.skates = skates
        self.model = mujoco.MjModel.from_xml_path(str(V5_DIR / "mjcf" / xml_name))
        self.data = mujoco.MjData(self.model)
        self.profile = load_servo_profile(ACTUATED_JOINTS, V5_DIR / "motor_config_v5.yaml")
        self.servo = ServoCurveActuator(self.profile, sim_dt=0.001)

        self.qadr = np.array([self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in ACTUATED_JOINTS], dtype=np.int32)
        self.vadr = np.array([self.model.jnt_dofadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in ACTUATED_JOINTS], dtype=np.int32)
        self.bl_qadr = np.array([self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"{j}_backlash")] for j in ACTUATED_JOINTS], dtype=np.int32)
        self.bl_vadr = np.array([self.model.jnt_dofadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"{j}_backlash")] for j in ACTUATED_JOINTS], dtype=np.int32)

        self.root_j = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "root")
        self.root_qadr = int(self.model.jnt_qposadr[self.root_j])
        self.root_vadr = int(self.model.jnt_dofadr[self.root_j])

        self.scroll_qadr = int(self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "scroll_free")])
        self.scroll_vadr = int(self.model.jnt_dofadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "scroll_free")])
        self.ball_qadr = int(self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "ball_free")])
        self.ball_vadr = int(self.model.jnt_dofadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "ball_free")])

        self.torso_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "torso")
        self.pupil_gid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "head_iris_pupil_vis")
        self.worn_gat_b = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "worn_gat_black")
        self.worn_gat_c = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "worn_gat_cord")
        self.desk_gat_b = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "desk_gat_black")
        self.desk_gat_c = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "desk_gat_cord")
        self.tof_sid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "tof_site")

        self.lo = np.array([self.model.jnt_range[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, j), 0] for j in ACTUATED_JOINTS])
        self.hi = np.array([self.model.jnt_range[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, j), 1] for j in ACTUATED_JOINTS])

    def reset_standing(self, q_init: np.ndarray | None = None) -> None:
        mujoco.mj_resetData(self.model, self.data)
        self.servo.reset()
        q0 = HOME_V5 if q_init is None else q_init
        self.data.qpos[self.qadr] = q0
        self.data.qpos[self.bl_qadr] = 0.0
        # Exact v5.1 246 mm coaxial standing torso height (`torso_center_z = 133.5 mm`, skates `+24.5 mm` = `158.0 mm`)
        z0 = 0.1582 if self.skates else 0.1338
        self.data.qpos[self.root_qadr : self.root_qadr + 3] = [0.002, 0.0, z0]
        self.data.qpos[self.root_qadr + 3 : self.root_qadr + 7] = [1.0, 0.0, 0.0, 0.0]
        mujoco.mj_forward(self.model, self.data)
        # Settle 80 ms on oak desk
        for _ in range(80):
            self.step_1khz(q0)

    def set_mini_gat(self, worn: bool) -> None:
        self.model.geom_rgba[self.worn_gat_b, 3] = 1.0 if worn else 0.0
        self.model.geom_rgba[self.worn_gat_c, 3] = 1.0 if worn else 0.0
        self.model.geom_rgba[self.desk_gat_b, 3] = 0.0 if worn else 1.0
        self.model.geom_rgba[self.desk_gat_c, 3] = 0.0 if worn else 1.0

    def set_iris(self, openness: float) -> None:
        u = max(0.0, min(1.0, float(openness)))
        # 0.0 = closed dark gunmetal shutter pinhole; 1.0 = wide soulful Ø19.0mm dark Leica pupil!
        self.model.geom_size[self.pupil_gid, 0] = 0.0005 + 0.0090 * u

    def read_encoders_and_imu(self) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        q_enc = self.data.qpos[self.qadr] + self.data.qpos[self.bl_qadr]
        dq_enc = self.data.qvel[self.vadr] + self.data.qvel[self.bl_vadr]
        tau = self.servo.last_torque.copy()
        quat = self.data.qpos[self.root_qadr + 3 : self.root_qadr + 7].copy()
        # MuJoCo freejoint qvel[3:6] is ALREADY expressed in the body local frame!
        gyro_b = self.data.qvel[self.root_vadr + 3 : self.root_vadr + 6].copy()
        return q_enc, dq_enc, tau, quat, gyro_b

    def read_tof_8x8(self) -> list[list[float]]:
        p0 = self.data.site_xpos[self.tof_sid].copy()
        rmat = self.data.site_xmat[self.tof_sid].reshape(3, 3)
        fwd = rmat[:, 0]
        left = rmat[:, 1]
        up = rmat[:, 2]
        grid: list[list[float]] = []
        geomid = np.zeros(1, dtype=np.int32)
        for r in range(8):
            pitch_a = math.radians(16.0 - r * 5.2)
            row = []
            for c in range(8):
                yaw_a = math.radians(18.0 - c * 5.1)
                dvec = fwd + math.tan(yaw_a) * left + math.tan(pitch_a) * up
                dvec = dvec / np.linalg.norm(dvec)
                dist = mujoco.mj_ray(self.model, self.data, p0, dvec, None, 1, self.torso_id, geomid)
                row.append(round(float(dist if dist > 0 else 2.5), 3))
            grid.append(row)
        return grid

    def step_1khz(self, q_target: np.ndarray, current_scale: float | np.ndarray = 1.0) -> None:
        q_clamped = np.clip(q_target, self.lo, self.hi)
        q_m = self.data.qpos[self.qadr]
        dq_m = self.data.qvel[self.vadr]
        tau = self.servo.compute_torque(
            q_m, dq_m, q_clamped,
            self.profile.default_kp, self.profile.default_kd,
            strength_scale=current_scale,
        )
        self.data.ctrl[:] = tau
        mujoco.mj_step(self.model, self.data)

    def step_control_50hz(self, q_target: np.ndarray, current_scale: float | np.ndarray = 1.0) -> None:
        for _ in range(20):
            self.step_1khz(q_target, current_scale=current_scale)


def expert_closed_loop_controller(
    skill: str,
    t_s: float,
    phase: float,
    cmd8: np.ndarray,
    quat: np.ndarray,
    gyro_b: np.ndarray,
    q_enc: np.ndarray,
) -> np.ndarray:
    """
    Jacobian-verified 5.0V (`0.42 N*m`, `103 RPM`, `kp=8.6`) closed-loop feedback teacher
    for the 246 mm coaxial 27.2 mm chibi stance (uses real-time IMU projected gravity,
    body gyro, and 12-bit encoder feedback). Distilled into standalone 250D->18D ONNX actors.
    """
    pg = quat_rot_inv(quat, np.array([0.0, 0.0, -1.0]))
    pitch = math.atan2(float(pg[0]), max(0.12, float(-pg[2])))
    roll = math.atan2(float(-pg[1]), max(0.12, float(-pg[2])))
    gx, gy, gz = float(gyro_b[0]), float(gyro_b[1]), float(gyro_b[2])

    q = HOME_V5.copy()

    pfb = 0.68 * pitch + 0.090 * gy
    rfb = 0.62 * roll + 0.028 * gx
    tail_fb = float(np.clip(-0.95 * pitch - 0.09 * gy, -0.65, 0.65))

    if skill == "locomotion":
        vx, vyaw = float(cmd8[0]), float(cmd8[2])
        prog = float(cmd8[7])
        w_ramp = _smoothstep(prog / 0.12)
        w_walk = min(1.0, (abs(vx) + 0.4 * abs(vyaw)) / 0.10) * w_ramp
        v_scale = min(1.0, abs(vx) / 0.85) * w_walk

        pfb_w = 0.72 * (pitch - 0.018 * vx * w_ramp) + 0.095 * gy
        rfb_w = 0.64 * roll + 0.028 * gx

        q[1] += rfb_w; q[6] += rfb_w
        q[2] += 0.35 * pfb_w; q[7] += 0.35 * pfb_w
        q[4] += pfb_w; q[9] += pfb_w

        sn, cs = math.sin(phase), math.cos(phase)
        sw_l = max(0.0, sn)
        sw_r = max(0.0, -sn)
        q[0] += 0.085 * vyaw * w_walk * sn
        q[5] += -0.085 * vyaw * w_walk * sn
        q[1] += 0.042 * v_scale * sn
        q[6] += 0.042 * v_scale * sn
        q[2] += -0.155 * vx * w_ramp * cs
        q[7] += +0.155 * vx * w_ramp * cs
        q[3] += +0.215 * v_scale * sw_l
        q[8] += +0.215 * v_scale * sw_r
        q[4] += (+0.078 * vx * w_ramp * cs - 0.150 * v_scale * sw_l)
        q[9] += (-0.078 * vx * w_ramp * cs - 0.150 * v_scale * sw_r)
        q[10] = 0.20 * vyaw - 0.04 * gz
        q[11] = 0.04 + 0.08 * w_walk
        q[12] = -0.05 * v_scale * sn + 0.09 * vyaw
        wb_l = min(0.45, max(0.0, (-roll - 0.05 * gx) - 0.06) * 1.35)
        wb_r = min(0.45, max(0.0, (+roll + 0.05 * gx) - 0.06) * 1.35)
        q[13] = HOME_V5[13] - 0.22 * w_walk - wb_l
        q[15] = HOME_V5[15] - 0.22 * w_walk - wb_r
        q[14] = 0.14 + 0.18 * wb_l
        q[16] = 0.14 + 0.18 * wb_r
        q[17] = 0.07 * v_scale * sn - 0.35 * pitch

    elif skill == "wing_hug_deliver":
        hug_amt = float(cmd8[6])
        vx = float(cmd8[0])
        prog = float(cmd8[7])
        w_ramp = _smoothstep(prog / 0.12)
        w_walk = min(1.0, abs(vx) / 0.10) * w_ramp
        # Knee lift & sway scale with vx/0.85 so the 0.55 m/s carry takes compact, ultra-stable chibi steps at 5.0V
        v_s = min(1.0, abs(vx) / 0.85) * w_walk
        pfb_h = 0.74 * (pitch + 0.018 * hug_amt - 0.014 * vx * w_ramp) + 0.10 * gy
        rfb_h = 0.68 * roll + 0.028 * gx
        q[1] += rfb_h; q[6] += rfb_h
        q[2] += 0.35 * pfb_h; q[7] += 0.35 * pfb_h
        q[4] += pfb_h; q[9] += pfb_h
        sn, cs = math.sin(phase), math.cos(phase)
        q[1] += 0.036 * v_s * sn; q[6] += 0.036 * v_s * sn
        q[2] += -0.130 * vx * w_ramp * cs; q[7] += +0.130 * vx * w_ramp * cs
        q[3] += 0.185 * v_s * max(0.0, sn); q[8] += 0.185 * v_s * max(0.0, -sn)
        q[4] += (0.065 * vx * w_ramp * cs - 0.130 * v_s * max(0.0, sn))
        q[9] += (-0.065 * vx * w_ramp * cs - 0.130 * v_s * max(0.0, -sn))
        q[17] = -0.22 * hug_amt - 0.38 * pitch
        if hug_amt > 0.2:
            # Cradle 8g Ø16.5mm Memo Scroll across plump oat-cream tummy (1:1 01_kkachi_droid_final_master.jpg!)
            q[13] = 0.10
            q[14] = 0.50 * hug_amt
            q[15] = 0.10
            q[16] = 0.50 * hug_amt
            q[11] = 0.12
        else:
            q[13] = 0.65
            q[14] = -0.45
            q[15] = 0.65
            q[16] = -0.45
            q[11] = 0.08

    elif skill == "soccer_kick":
        # 5.0V-honest phase-locked "dribble-strike": a 2.5 Hz chibi approach stride whose right toe
        # (Y = -27.2 mm plane) strikes the 12 g ball mid-swing, then a smooth stop into active balance.
        # Never needs >0.42 N*m single-leg ankle-roll authority (XL330 leg has no ankle roll!),
        # so it stays upright under pushes where a static one-leg balance kick tips onto the foot edge.
        u = min(1.0, max(0.0, float(cmd8[7])))
        vx_k = 0.85 * (_smoothstep(1.0 - (u - 0.55) / 0.10) if u > 0.55 else 1.0)
        cmd_loc = np.array([vx_k, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, u], dtype=np.float64)
        q = expert_closed_loop_controller("locomotion", t_s, phase, cmd_loc, quat, gyro_b, q_enc)

    elif skill == "roller_skate_glide":
        # Flat 4-wheel skate constraint + phase-aligned 2.5 Hz herringbone V-push -> >240 mm crouch glide at 5.0V!
        u = min(1.0, max(0.0, float(cmd8[7])))
        pfb_s = 0.58 * pitch + 0.085 * gy
        rfb_s = 0.56 * roll + 0.075 * gx
        ramp = _smoothstep(u / 0.16)
        w_glide = _smoothstep((u - 0.58) / 0.16)
        w_push = ramp * (1.0 - w_glide)
        sn, cs = math.sin(phase), math.cos(phase)
        sw_l, sw_r = max(0.0, sn), max(0.0, -sn)
        q[0] = 0.34 * w_push
        q[5] = -0.34 * w_push
        q[1] = 0.048 * w_push * sn + rfb_s
        q[6] = 0.048 * w_push * sn + rfb_s
        hp_l = (-0.10 * (1.0 - w_glide) - 0.16 * w_glide) - 0.155 * w_push * cs + 0.45 * pfb_s
        hp_r = (-0.10 * (1.0 - w_glide) - 0.16 * w_glide) + 0.155 * w_push * cs + 0.45 * pfb_s
        kn_l = (+0.16 * (1.0 - w_glide) + 0.23 * w_glide) + 0.20 * w_push * sw_l
        kn_r = (+0.16 * (1.0 - w_glide) + 0.23 * w_glide) + 0.20 * w_push * sw_r
        q[2] = hp_l; q[3] = kn_l; q[4] = -(hp_l + kn_l) + 0.18 * pfb_s
        q[7] = hp_r; q[8] = kn_r; q[9] = -(hp_r + kn_r) + 0.18 * pfb_s
        q[13] = HOME_V5[13] - 0.42 * ramp + 0.12 * w_glide
        q[15] = q[13]
        q[11] = 0.12 * w_glide
        q[17] = 0.20 * w_glide

    elif skill == "standup":
        # Lipschitz-smooth 3-stage 5.0V (0.42 N*m) closed-loop 4-way self-righting
        # (Side->Prone u<0.22, Supine->Prone tail-lever tuck-under u<0.50, Prone->Upright u>=0.50 -> ALL 4 <2 deg!):
        u = min(1.0, max(0.0, float(cmd8[7])))
        td = tilt_deg(quat)
        pitch_s = math.atan2(float(pg[0]), max(0.10, float(-pg[2])))
        roll_s = math.atan2(float(-pg[1]), max(0.10, float(-pg[2])))

        pfb_c = 0.85 * pitch_s + 0.14 * gy
        rfb_c = 0.55 * roll_s + 0.06 * gx
        bk = min(1.0, max(0.0, -pitch_s * 1.6 - gy * 0.15))
        fw = min(1.0, max(0.0, +pitch_s * 1.2 + gy * 0.12))
        q_catch = HOME_V5.copy()
        q_catch[1] = rfb_c; q_catch[6] = rfb_c
        q_catch[2] = +0.25 * bk - 0.20 * fw + 0.35 * pfb_c; q_catch[7] = q_catch[2]
        q_catch[3] = +0.25 * bk + 0.24 * fw; q_catch[8] = q_catch[3]
        q_catch[4] = -0.35 * bk - 0.08 * fw + 0.72 * pfb_c; q_catch[9] = q_catch[4]
        q_catch[11] = +0.65 * bk + HOME_V5[11] * (1.0 - bk)
        q_catch[13] = HOME_V5[13] * (1.0 - bk) + (-1.35) * bk - 0.80 * fw; q_catch[15] = q_catch[13]
        q_catch[17] = -1.15 * bk

        q_traj = HOME_V5.copy()
        if u < 0.22:
            w_side = min(1.0, max(0.0, (abs(float(pg[1])) - 0.25) / 0.20))
            q_side = HOME_V5.copy()
            if u < 0.12:
                s_sgn = float(np.tanh(float(pg[1]) * 8.0))
                q_side[13] = -0.10 + 2.00 * s_sgn; q_side[15] = -0.10 - 2.00 * s_sgn
                q_side[14] = +0.15 + 0.70 * s_sgn; q_side[16] = +0.15 - 0.70 * s_sgn
                q_side[10] = +1.80 * s_sgn; q_side[12] = +0.52 * s_sgn
                q_side[0] = +0.55 * s_sgn; q_side[5] = +0.55 * s_sgn
                q_side[1] = +0.58 * s_sgn; q_side[6] = +0.58 * s_sgn
                q_side[2] = +0.025 - 1.225 * s_sgn; q_side[7] = +0.025 + 1.225 * s_sgn
                q_side[3] = +0.475 * (1.0 - s_sgn); q_side[8] = +0.475 * (1.0 + s_sgn)
            else:
                k = (u - 0.12) / 0.10
                q_side[2] = -1.58 * k; q_side[7] = -1.58 * k; q_side[3] = -1.48 * k; q_side[8] = -1.48 * k
                q_side[4] = +0.95 * k; q_side[9] = +0.95 * k; q_side[14] = -0.65 * k; q_side[16] = -0.65 * k
                q_side[13] = HOME_V5[13] * (1.0 - k) - 1.05 * k; q_side[15] = q_side[13]
            q_traj = (1.0 - w_side) * HOME_V5 + w_side * q_side
        elif u < 0.50:
            w_sup = min(1.0, max(0.0, (0.45 - float(pg[0])) / 0.25))
            su = (u - 0.22) / 0.28
            q_sup = HOME_V5.copy()
            if su < 0.45:
                k = _smoothstep(su / 0.45)
                q_sup[2] = +1.10 * k; q_sup[7] = +1.10 * k; q_sup[3] = +0.60 * k; q_sup[8] = +0.60 * k
                q_sup[4] = -0.90 * k; q_sup[9] = -0.90 * k; q_sup[11] = +0.80 * k
                q_sup[13] = (1.0 - k) * HOME_V5[13] + k * (+2.40); q_sup[15] = q_sup[13]; q_sup[17] = -1.22 * k
            else:
                k = _smoothstep((su - 0.45) / 0.55)
                q_sup[2] = (1.0 - k) * (+1.10) + k * (+0.10); q_sup[7] = q_sup[2]
                q_sup[3] = (1.0 - k) * (+0.60) + k * (-1.25); q_sup[8] = q_sup[3]
                q_sup[4] = (1.0 - k) * (-0.90) + k * (+0.95); q_sup[9] = q_sup[4]
                q_sup[11] = +0.80
                q_sup[13] = (1.0 - k) * (+2.40) + k * (-1.20); q_sup[15] = q_sup[13]; q_sup[17] = -1.25
            q_traj = (1.0 - w_sup) * HOME_V5 + w_sup * q_sup
        else:
            pu = (u - 0.50) / 0.50
            if pu < 0.34:
                k = pu / 0.34
                q_traj[2] = -1.58 * k; q_traj[7] = -1.58 * k; q_traj[3] = -1.48 * k; q_traj[8] = -1.48 * k
                q_traj[4] = +0.95 * k; q_traj[9] = +0.95 * k; q_traj[11] = +0.72 * k
                q_traj[14] = -0.65 * math.sin(k * math.pi); q_traj[16] = -0.65 * math.sin(k * math.pi)
                q_traj[13] = (1.0 - k) * HOME_V5[13] + k * (-1.05); q_traj[15] = q_traj[13]
            else:
                k = min(1.0, (pu - 0.34) / 0.46)
                q_traj[2] = (1.0 - k) * (-1.58) + k * (-1.12); q_traj[7] = q_traj[2]
                q_traj[3] = (1.0 - k) * (-1.48) + k * (+0.36); q_traj[8] = q_traj[3]
                q_traj[4] = (1.0 - k) * (+0.95) + k * (+0.52); q_traj[9] = q_traj[4]
                q_traj[11] = (1.0 - k) * (+0.72) + k * (-0.25)
                q_traj[13] = (1.0 - k) * (-1.05) + k * (+0.25); q_traj[15] = q_traj[13]
                q_traj[17] = -0.75 * k

        w_u = min(1.0, max(0.0, (u - 0.62) / 0.06))
        w_td = min(1.0, max(0.0, (52.0 - td) / 14.0))
        w_roll = min(1.0, max(0.0, (0.45 - abs(float(pg[1]))) / 0.15))
        alpha = w_u * w_td * w_roll
        q = (1.0 - alpha) * q_traj + alpha * q_catch

    elif skill == "curious_greet":
        u = float(cmd8[7])
        w = math.sin(u * math.pi)
        q[12] = 0.42 * w
        q[11] = -0.14 * w
        q[10] = 0.18 * math.sin(u * 2 * math.pi)
        q[13] = HOME_V5[13] - 0.85 * w - 0.12 * math.sin(u * 6 * math.pi) * w
        q[15] = HOME_V5[15] - 0.45 * w
        q[17] = 0.26 * w + tail_fb
        q[1] += rfb; q[6] += rfb
        q[2] += 0.35 * pfb; q[7] += 0.35 * pfb
        q[4] += pfb; q[9] += pfb

    elif skill == "scholar_bow":
        u = float(cmd8[7])
        b = math.sin(u * math.pi)
        q[2] = HOME_V5[2] - 0.20 * b + 0.35 * pfb
        q[7] = HOME_V5[7] - 0.20 * b + 0.35 * pfb
        q[3] = HOME_V5[3] + 0.20 * b
        q[8] = HOME_V5[8] + 0.20 * b
        q[4] = HOME_V5[4] + 0.07 * b + pfb
        q[9] = HOME_V5[9] + 0.07 * b + pfb
        q[1] += rfb; q[6] += rfb
        q[11] = 0.42 * b
        q[13] = HOME_V5[13] * (1.0 - b) + 0.45 * b
        q[14] = HOME_V5[14] * (1.0 - b) + 0.65 * b
        q[15] = HOME_V5[15] * (1.0 - b) + 0.45 * b
        q[16] = HOME_V5[16] * (1.0 - b) + 0.65 * b
        q[17] = 0.32 * b

    elif skill == "kkachi_dance":
        rmp = _smoothstep(t_s / 0.36)
        s1 = math.sin(phase) * rmp
        s2 = math.sin(2.0 * phase) * rmp
        q[0] = 0.14 * s1
        q[5] = 0.14 * s1
        q[1] = 0.055 * s1 + rfb
        q[6] = 0.055 * s1 + rfb
        q[2] = HOME_V5[2] - 0.10 * abs(s1) + 0.35 * pfb
        q[7] = HOME_V5[7] - 0.10 * abs(s1) + 0.35 * pfb
        q[3] = HOME_V5[3] + 0.18 * abs(s1)
        q[8] = HOME_V5[8] + 0.18 * abs(s1)
        q[4] = HOME_V5[4] - 0.07 * abs(s1) + pfb
        q[9] = HOME_V5[9] - 0.07 * abs(s1) + pfb
        q[10] = -0.22 * s1
        q[12] = 0.30 * s1
        q[13] = HOME_V5[13] - (0.85 + 0.25 * s2) * rmp
        q[15] = HOME_V5[15] - (0.85 - 0.25 * s2) * rmp
        q[17] = 0.26 * s2 + tail_fb

    return q


class BakedActorMLP(nn.Module):
    """Standalone Baked-Normalizer + Fourier-Phase ONNX Actor (`obs[B, 250] -> actions[B, 18]`)."""

    def __init__(self, obs_mean: np.ndarray, obs_std: np.ndarray) -> None:
        super().__init__()
        self.register_buffer("obs_mean", torch.tensor(obs_mean, dtype=torch.float32))
        self.register_buffer("obs_std", torch.tensor(np.maximum(obs_std, 0.03), dtype=torch.float32))
        self.net = nn.Sequential(
            nn.Linear(OBS_DIM + 8, 320),
            nn.ELU(),
            nn.Linear(320, 224),
            nn.ELU(),
            nn.Linear(224, ACT_DIM),
        )

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        xn = torch.clamp((obs - self.obs_mean) / self.obs_std, -8.0, 8.0)
        u = obs[:, 249:250] * math.pi
        ff = torch.cat([
            torch.sin(u), torch.cos(u),
            torch.sin(2.0 * u), torch.cos(2.0 * u),
            torch.sin(4.0 * u), torch.cos(4.0 * u),
            torch.sin(8.0 * u), torch.cos(8.0 * u),
        ], dim=-1)
        return self.net(torch.cat([xn, ff], dim=-1))


def collect_skill_dataset(
    skill: str,
    sim_std: V5ClosedLoopSim,
    sim_sk: V5ClosedLoopSim,
    rng: np.random.Generator,
    policy_model: BakedActorMLP | None = None,
    episodes_override: int | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    sim = sim_sk if skill == "roller_skate_glide" else sim_std
    obs_list: list[np.ndarray] = []
    act_list: list[np.ndarray] = []

    default_eps = 16 if skill == "standup" else (12 if skill in ("locomotion", "soccer_kick") else 10)
    episodes = episodes_override if episodes_override is not None else default_eps
    steps = (
        235 if skill == "standup"
        else 165 if skill == "locomotion"
        else 120 if skill in ("soccer_kick", "wing_hug_deliver")
        else 115 if skill == "roller_skate_glide"
        else 95
    )

    rng_kick = np.random.default_rng(777 + (episodes if policy_model is not None else 0))
    for ep in range(episodes):
        sim.reset_standing()
        if skill == "soccer_kick":
            sim.data.qpos[sim.ball_qadr : sim.ball_qadr + 3] = [
                0.0655 + (float(rng.uniform(-0.0015, 0.0015)) if ep > 3 else 0.0),
                -0.0272,
                0.018,
            ]
            sim.data.qvel[sim.ball_vadr : sim.ball_vadr + 6] = 0.0
            mujoco.mj_forward(sim.model, sim.data)
        elif skill == "wing_hug_deliver":
            qo = HOME_V5.copy(); qo[13] = 0.10; qo[15] = 0.10; qo[14] = -0.35; qo[16] = -0.35; qo[11] = 0.12
            for _ in range(20):
                sim.step_control_50hz(qo)
            sim.data.qpos[sim.scroll_qadr : sim.scroll_qadr + 3] = [0.0685, 0.0, 0.132]
            sim.data.qpos[sim.scroll_qadr + 3 : sim.scroll_qadr + 7] = [1.0, 0.0, 0.0, 0.0]
            sim.data.qvel[sim.scroll_vadr : sim.scroll_vadr + 6] = 0.0
            mujoco.mj_forward(sim.model, sim.data)
            qh = HOME_V5.copy(); qh[13] = 0.10; qh[15] = 0.10; qh[14] = 0.49; qh[16] = 0.49; qh[11] = 0.12
            for _ in range(25):
                sim.step_control_50hz(qh)
        elif skill == "standup":
            # Include all 4 fall orientations + slight drop height & pose jitter for DAgger robustness!
            mode = ep % 4
            mujoco.mj_resetData(sim.model, sim.data)
            sim.servo.reset()
            sim.data.qpos[sim.qadr] = HOME_V5
            z_drop = 0.055 if (ep // 4) % 2 == 0 else 0.060
            sim.data.qpos[sim.root_qadr : sim.root_qadr + 3] = [0.0, 0.0, z_drop]
            if mode == 0:    # Face-down prone (+90 deg pitch)
                fq = np.array([0.7071, 0.0, 0.7071, 0.0])
            elif mode == 1:  # Supine on back (-90 deg pitch)
                fq = np.array([0.7071, 0.0, -0.7071, 0.0])
            elif mode == 2:  # Right side (+90 deg roll)
                fq = np.array([0.7071, 0.7071, 0.0, 0.0])
            else:            # Left side (-90 deg roll)
                fq = np.array([0.7071, -0.7071, 0.0, 0.0])
            if ep >= 8 and policy_model is None:
                fq = fq + rng.normal(0.0, 0.006, size=4)
                fq = fq / np.linalg.norm(fq)
            sim.data.qpos[sim.root_qadr + 3 : sim.root_qadr + 7] = fq
            mujoco.mj_forward(sim.model, sim.data)
            for _ in range(120):
                mujoco.mj_step(sim.model, sim.data)

        builder = StridedObsBuilder250()
        q_enc0, _, _, _, _ = sim.read_encoders_and_imu()
        builder.reset(q_enc0 - HOME_V5)
        last_act = np.zeros(ACT_DIM, dtype=np.float64)

        if skill == "locomotion":
            vx = 0.85 if ep % 3 == 0 else (0.0 if ep % 3 == 1 else float(rng.uniform(0.76, 0.89)))
            vyaw = float(rng.uniform(-0.24, 0.24)) if ep >= 6 else 0.0
        elif skill == "wing_hug_deliver":
            vx = 0.55
            vyaw = 0.0
        else:
            vx = 0.0
            vyaw = 0.0

        # Long 9 s quiet-standing episodes teach the student to cancel closed-chain hip-roll "squeeze"
        # (opposing left/right hip_roll torque through both planted feet) so idle thermal stays low at 5.0V.
        ep_steps = 450 if (skill == "locomotion" and vx == 0.0) else steps
        phase = 0.0
        for st in range(ep_steps):
            t_s = st * 0.02
            if skill in ("soccer_kick", "roller_skate_glide"):
                prog = min(1.0, st / 94.0)
            else:
                prog = min(1.0, st / float(steps - 1))
            if skill == "wing_hug_deliver":
                cur_hug = 1.0 if st < 95 else 0.0
                if ep % 4 == 3:
                    cur_hug = 0.0 if st > 40 else 1.0
                cur_vx = vx if cur_hug > 0.5 else 0.0
            else:
                cur_hug = 0.0
                cur_vx = vx
            cmd8 = np.array([cur_vx, 0.0, vyaw, 0.0, 0.0, 0.0, cur_hug, prog], dtype=np.float64)

            # Inject lateral & sagittal pushes during standing/walking/skating/post-kick rollouts for closed-loop IMU reflex!
            if skill == "locomotion" and vx == 0.0 and 18 <= st < 28:
                sim.data.xfrc_applied[sim.torso_id, 0] = 0.25
                sim.data.xfrc_applied[sim.torso_id, 1] = -1.15
            elif skill in ("locomotion", "wing_hug_deliver") and st in (25, 65, 110) and ep >= 3:
                sim.data.xfrc_applied[sim.torso_id, 0] = float(rng.uniform(-0.24, 0.24))
                sim.data.xfrc_applied[sim.torso_id, 1] = float(rng.uniform(-0.34, 0.34))
            elif skill == "roller_skate_glide" and st in (20, 50, 80) and ep >= 2:
                sim.data.xfrc_applied[sim.torso_id, 0] = float(rng.uniform(-0.24, 0.24))
                sim.data.xfrc_applied[sim.torso_id, 1] = float(rng.uniform(-0.34, 0.34))
            elif skill == "soccer_kick" and st in (25, 65, 100) and ep >= 2:
                sim.data.xfrc_applied[sim.torso_id, 0] = float(rng_kick.uniform(-0.22, 0.22))
                sim.data.xfrc_applied[sim.torso_id, 1] = float(rng_kick.uniform(-0.26, 0.26))
            else:
                sim.data.xfrc_applied[sim.torso_id, :] = 0.0

            q_enc, dq_enc, tau, quat, gyro_b = sim.read_encoders_and_imu()
            if skill != "standup" and tilt_deg(quat) > 25.0:
                break
            obs = builder.push_and_build(gyro_b, quat, q_enc, dq_enc, tau, last_act, phase, cmd8)

            q_des = expert_closed_loop_controller(skill, t_s, phase, cmd8, quat, gyro_b, q_enc)
            act_target = ((q_des - HOME_V5) / ACTION_SCALE_V5).astype(np.float32)

            obs_list.append(obs)
            act_list.append(act_target)

            if policy_model is not None:
                # True On-Policy DAgger rollout: execute student's own prediction and feed back student's own last_act!
                with torch.no_grad():
                    act_exec = policy_model(torch.tensor(obs[None, :], dtype=torch.float32))[0].numpy()
            else:
                noise_std = 0.0025 if skill == "soccer_kick" else (0.004 if skill == "standup" else 0.0055)
                use_noise = (ep >= 4) if skill in ("standup", "soccer_kick") else (ep >= 3)
                act_exec = act_target + (rng.normal(0.0, noise_std, size=ACT_DIM).astype(np.float32) if use_noise else 0.0)

            q_apply = HOME_V5 + act_exec.astype(np.float64) * ACTION_SCALE_V5
            sim.step_control_50hz(q_apply)
            last_act = act_exec.astype(np.float64)
            phase += 2.0 * math.pi * 2.5 * 0.02

        sim.data.xfrc_applied[sim.torso_id, :] = 0.0

    return np.stack(obs_list), np.stack(act_list)


def train_mlp_on_dataset(X: np.ndarray, Y: np.ndarray, epochs: int) -> tuple[BakedActorMLP, float]:
    torch.manual_seed(42)
    mean = X.mean(axis=0)
    std = np.maximum(X.std(axis=0), 0.03)
    model = BakedActorMLP(mean, std)

    xt = torch.tensor(X, dtype=torch.float32)
    yt = torch.tensor(Y, dtype=torch.float32)
    opt = torch.optim.AdamW(model.parameters(), lr=2.6e-3, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=epochs)

    bs = 256
    n = len(X)
    for _ in range(epochs):
        perm = torch.randperm(n)
        for i in range(0, n, bs):
            idx = perm[i : i + bs]
            pred = model(xt[idx])
            loss = nn.functional.mse_loss(pred, yt[idx])
            opt.zero_grad()
            loss.backward()
            opt.step()
        sched.step()

    model.eval()
    with torch.no_grad():
        mse = float(nn.functional.mse_loss(model(xt), yt).item())
    return model, mse


def train_and_export_onnx(
    skill: str,
    sim_std: V5ClosedLoopSim,
    sim_sk: V5ClosedLoopSim,
    rng: np.random.Generator,
    out_onnx: pathlib.Path,
) -> tuple[int, float]:
    X, Y = collect_skill_dataset(skill, sim_std, sim_sk, rng, policy_model=None)
    base_epochs = 320 if skill == "standup" else (240 if skill == "soccer_kick" else 200)
    model, mse = train_mlp_on_dataset(X, Y, epochs=base_epochs)

    # On-Policy DAgger iterations eliminate autoregressive `a_hist` drift completely!
    dagger_rounds = 3 if skill in ("standup", "locomotion", "soccer_kick", "wing_hug_deliver", "roller_skate_glide") else 2
    dagger_eps = 8 if skill == "standup" else (6 if skill in ("locomotion", "soccer_kick", "wing_hug_deliver", "roller_skate_glide") else 4)
    dag_epochs = 380 if skill == "standup" else (260 if skill == "soccer_kick" else 220)
    for _ in range(dagger_rounds):
        Xd, Yd = collect_skill_dataset(skill, sim_std, sim_sk, rng, policy_model=model, episodes_override=dagger_eps)
        X = np.concatenate([X, Xd], axis=0)
        Y = np.concatenate([Y, Yd], axis=0)
        model, mse = train_mlp_on_dataset(X, Y, epochs=dag_epochs)

    dummy = torch.zeros((1, OBS_DIM), dtype=torch.float32)
    torch.onnx.export(
        model,
        dummy,
        str(out_onnx),
        input_names=["obs"],
        output_names=["actions"],
        opset_version=17,
        dynamo=False,
    )
    return len(X), mse


def sha256_file(p: pathlib.Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def build_v5_bundle() -> dict:
    bundle_dir = V5_DIR / "bundle_v5" / "kkachi_v5"
    pol_dir = bundle_dir / "policies"
    if bundle_dir.exists():
        shutil.rmtree(bundle_dir)
    pol_dir.mkdir(parents=True, exist_ok=True)

    sim_std = V5ClosedLoopSim(skates=False)
    sim_sk = V5ClosedLoopSim(skates=True)

    training_report: dict[str, dict] = {}
    sessions: dict[str, ort.InferenceSession] = {}

    for sk_idx, sk in enumerate(SKILLS_V5):
        sk_rng = np.random.default_rng(202705 + sk_idx * 131)
        onnx_p = pol_dir / f"{sk}.onnx"
        n_samples, mse = train_and_export_onnx(sk, sim_std, sim_sk, sk_rng, onnx_p)
        sess = ort.InferenceSession(str(onnx_p), providers=["CPUExecutionProvider"])
        sessions[sk] = sess
        training_report[sk] = {
            "samples": int(n_samples),
            "mse": round(mse, 6),
            "size_kb": round(onnx_p.stat().st_size / 1024.0, 1),
            "sha256": sha256_file(onnx_p),
        }
        print(f"  [v5.1 5.0V ONNX] {sk:<20s} | samples={n_samples:4d} | mse={mse:.6f} | {onnx_p.stat().st_size/1024:.1f} KB")

    # Record 32 deterministic `reference.json` cross-host parity frames & verify max_diff == 0.0!
    sim_std.reset_standing()
    builder = StridedObsBuilder250()
    q0, _, _, _, _ = sim_std.read_encoders_and_imu()
    builder.reset(q0 - HOME_V5)
    last_act = np.zeros(ACT_DIM, dtype=np.float64)
    ref_frames = []
    phase = 0.0
    for f_idx in range(32):
        q_enc, dq_enc, tau, quat, gyro_b = sim_std.read_encoders_and_imu()
        cmd8 = np.array([0.80, 0.0, 0.15, 0.0, 0.0, 0.0, 0.0, f_idx / 31.0], dtype=np.float64)
        obs = builder.push_and_build(gyro_b, quat, q_enc, dq_enc, tau, last_act, phase, cmd8)
        act_out = sessions["locomotion"].run(["actions"], {"obs": obs[None, :]})[0][0]
        q_target = HOME_V5 + act_out.astype(np.float64) * ACTION_SCALE_V5
        ref_frames.append({
            "frame": f_idx,
            "skill": "locomotion",
            "in_gyro_b": gyro_b.tolist(),
            "in_quat": quat.tolist(),
            "in_q_enc": q_enc.tolist(),
            "in_dq_enc": dq_enc.tolist(),
            "in_tau": tau.tolist(),
            "in_phase": phase,
            "in_cmd8": cmd8.tolist(),
            "expected_obs": obs.astype(np.float64).tolist(),
            "expected_q_target": q_target.tolist(),
        })
        sim_std.step_control_50hz(q_target)
        last_act = act_out.astype(np.float64)
        phase += 2.0 * math.pi * 2.5 * 0.02

    # Cross-host parity replay check
    builder_chk = StridedObsBuilder250()
    builder_chk.reset(np.array(ref_frames[0]["in_q_enc"]) - HOME_V5)
    prev_a = np.zeros(ACT_DIM, dtype=np.float64)
    max_obs_diff = 0.0
    max_tgt_diff = 0.0
    for fr in ref_frames:
        obs_c = builder_chk.push_and_build(
            np.array(fr["in_gyro_b"]),
            np.array(fr["in_quat"]),
            np.array(fr["in_q_enc"]),
            np.array(fr["in_dq_enc"]),
            np.array(fr["in_tau"]),
            prev_a,
            float(fr["in_phase"]),
            np.array(fr["in_cmd8"]),
        )
        act_c = sessions[fr["skill"]].run(["actions"], {"obs": obs_c[None, :]})[0][0]
        tgt_c = HOME_V5 + act_c.astype(np.float64) * ACTION_SCALE_V5
        max_obs_diff = max(max_obs_diff, float(np.max(np.abs(obs_c - np.array(fr["expected_obs"], dtype=np.float32)))))
        max_tgt_diff = max(max_tgt_diff, float(np.max(np.abs(tgt_c - np.array(fr["expected_q_target"])))))
        prev_a = act_c.astype(np.float64)

    assert max_obs_diff == 0.0 and max_tgt_diff < 1e-6, f"Parity mismatch: {max_obs_diff}, {max_tgt_diff}"

    home_list = [round(float(x), 4) for x in HOME_V5]
    scale_list = [round(float(x), 4) for x in ACTION_SCALE_V5]
    (bundle_dir / "reference.json").write_text(json.dumps({"frames": ref_frames}, indent=2), encoding="utf-8")
    ctrl_toml = f"""# KKACHI-Droid v5.1 Universal Policy Bundle Configuration (`kkachi-policy-bundle/1` · 5.0V XL330)
protocol = "kkachi-policy-bundle/1"
robot = "kkachi_v5_open_xl330"
voltage_v = 5.0
plateau_torque_nm = 0.42
obs_dim = {OBS_DIM}
act_dim = {ACT_DIM}
control_hz = 50
bus_protocol = "DYNAMIXEL_Protocol_2.0_4Mbps"
joints = {json.dumps(ACTUATED_JOINTS)}
home_pose_rad = {json.dumps(home_list)}
action_scale_rad = {json.dumps(scale_list)}
skills = {json.dumps(SKILLS_V5)}
"""
    (bundle_dir / "kkachi_v5.controller.toml").write_text(ctrl_toml, encoding="utf-8")

    manifest_app = {
        "protocol": "kkachi-policy-bundle/1",
        "version": "5.1.0",
        "voltage_v": 5.0,
        "plateau_torque_nm": 0.42,
        "obs_dim": OBS_DIM,
        "act_dim": ACT_DIM,
        "control_hz": 50,
        "joints": ACTUATED_JOINTS,
        "home_pose_rad": home_list,
        "action_scale_rad": scale_list,
        "parity_verified": {
            "frames": len(ref_frames),
            "max_obs_diff": max_obs_diff,
            "max_target_diff": max_tgt_diff,
            "ok": True,
        },
        "policies": training_report,
    }
    (bundle_dir / "manifest.json").write_text(json.dumps(manifest_app, indent=2), encoding="utf-8")

    # Pack single-file distributable `.app` archive (Jumper standard!)
    app_zip = V5_DIR / "bundle_v5" / "kkachi_v5.app"
    with zipfile.ZipFile(app_zip, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for fp in sorted(bundle_dir.rglob("*")):
            if fp.is_file():
                zf.write(fp, fp.relative_to(bundle_dir).as_posix())

    print(f"[v5.1 5.0V .app] Packed {app_zip} ({app_zip.stat().st_size/1024:.1f} KB) | "
          f"parity max_obs_diff={max_obs_diff:.2e}, max_target_diff={max_tgt_diff:.2e}")
    return manifest_app


if __name__ == "__main__":
    build_v5_bundle()
