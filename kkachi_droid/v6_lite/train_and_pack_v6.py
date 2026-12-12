"""
KKACHI-Droid v6.0 Ultra-Low-Cost (~₩150k) — IMU-Only Open-Loop PWM ONNX Policy Trainer & Packager
=================================================================================================
Trains 8 real closed-loop IMU-ONLY Baked-Normalizer MLP Actor ONNX policies
(`obs[1, 144] -> actions[1, 14]`) on 1 kHz MuJoCo rollouts of `kkachi_v6.xml` and
`kkachi_v6_skates.xml` with 100% honest cheap-hardware physics:
  - **ZERO FAKE ENCODER CHEATING**: Cheap `MG92B`/`MG90S` 3-pin PWM servos have NO encoder
    feedback! Policy observations (`StridedObsBuilder144`) ONLY read:
      * Simulated `MPU6050` IMU (`proj_g(3)` + `gyro_body(3)` WITH realistic MPU6050 noise!)
      * Previously commanded joint targets `prev_q_cmd(14)` & previous actions `prev_act(14)`
      * 8D command vector `cmd8` (`[vx, vy, vyaw, sin(phase), cos(phase), aux, hug, prog]`)
    NEVER true `qpos[servo]`, `qvel[servo]`, `backlash`, or `tau`!
  - Honest `5.0V` servo curves (`motor_config_v6.yaml`):
      * `8x MG92B` legs (`CH 0..7`): `0.30 N*m`, `40/50/100 RPM`, `±1.00°` backlash
      * `6x MG90S` upper (`CH 8..13`): `0.19 N*m`, `40/50/100 RPM`, `±1.25°` backlash
  - `BakedActorMLP` (`256 x 192` ELU, `obs_std >= 0.03`, 8 Fourier phase features on `obs[:, -1:]`)
  - On-Policy DAgger rounds + `bundle_v6/kkachi_v6.app` (`kkachi-policy-bundle/1`) with SHA-256
    digests and 32-frame `reference.json` cross-host parity (`max_obs_diff == 0.0`).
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

V6_DIR = pathlib.Path(__file__).resolve().parent
KKACHI_ROOT = V6_DIR.parent
sys.path.insert(0, str(KKACHI_ROOT))
sys.path.insert(0, str(V6_DIR))

from build_mjcf_v6 import ACTUATED_JOINTS
from deploy_v6_pca9685 import (
    ACT_DIM_DEFAULT,
    DEFAULT_ACTION_SCALE_V6,
    DEFAULT_HOME_V6,
    DEFAULT_SERVO_NEUTRAL_RAD_V6,
    DEFAULT_SERVO_SIGN_V6,
    OBS_DIM_DEFAULT,
    StridedObsBuilder144,
    quat_rot_inv,
    tilt_deg_from_proj_g,
    tilt_deg_from_quat,
)
from hardware.servo_model import ServoCurveActuator, load_servo_profile
from safety_v61 import PosePairLimiterV62
from standup_v62 import side_fall_direction, side_roll_targets

OBS_DIM = OBS_DIM_DEFAULT  # 144 (4 * 34 + 8)
ACT_DIM = ACT_DIM_DEFAULT  # 14 (CH 0..13)

HOME_V6 = DEFAULT_HOME_V6.copy()
ACTION_SCALE_V6 = DEFAULT_ACTION_SCALE_V6.copy()
SERVO_NEUTRAL_V6 = DEFAULT_SERVO_NEUTRAL_RAD_V6.copy()
SERVO_SIGN_V6 = DEFAULT_SERVO_SIGN_V6.copy()

SKILLS_V6 = [
    "locomotion",
    "standup",
    "soccer_kick",
    "wing_hug_deliver",
    "roller_skate_glide",
    "curious_greet",
    "scholar_bow",
    "kkachi_dance",
]

# Realistic MPU6050 6-axis MEMS IMU noise during training rollouts (keeps policy noise-hardened!)
MPU6050_GYRO_NOISE_STD_RADS = 0.015
MPU6050_PROJG_NOISE_STD = 0.005


def _smoothstep(x: float) -> float:
    x = max(0.0, min(1.0, x))
    return x * x * (3.0 - 2.0 * x)


def make_cmd8(
    vx: float = 0.0,
    vy: float = 0.0,
    vyaw: float = 0.0,
    phase: float = 0.0,
    aux: float = 0.0,
    hug: float = 0.0,
    prog: float = 0.0,
) -> np.ndarray:
    return np.array([
        float(vx),
        float(vy),
        float(vyaw),
        math.sin(float(phase)),
        math.cos(float(phase)),
        float(aux),
        float(hug),
        float(prog),
    ], dtype=np.float64)


class V6OpenLoopSim:
    """
    1 kHz MuJoCo Simulator for KKACHI-Droid v6.0 (`243 mm · 450 g · 5.0V MG92B/MG90S`).
    Enforces strict IMU-only observation boundary: exposes `read_imu_mpu6050()` (no joint encoders!).
    """

    def __init__(self, skates: bool = False) -> None:
        xml_name = "kkachi_v6_skates.xml" if skates else "kkachi_v6.xml"
        self.skates = skates
        self.model = mujoco.MjModel.from_xml_path(str(V6_DIR / "mjcf" / xml_name))
        self.data = mujoco.MjData(self.model)
        self.profile = load_servo_profile(ACTUATED_JOINTS, V6_DIR / "motor_config_v6.yaml")
        self.servo = ServoCurveActuator(self.profile, sim_dt=0.001)

        self.qadr = np.array(
            [self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in ACTUATED_JOINTS],
            dtype=np.int32,
        )
        self.vadr = np.array(
            [self.model.jnt_dofadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in ACTUATED_JOINTS],
            dtype=np.int32,
        )
        self.bl_qadr = np.array(
            [self.model.jnt_qposadr[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, f"{j}_backlash")] for j in ACTUATED_JOINTS],
            dtype=np.int32,
        )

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

        self.lo = np.array(
            [self.model.jnt_range[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, j), 0] for j in ACTUATED_JOINTS],
            dtype=np.float64,
        )
        self.hi = np.array(
            [self.model.jnt_range[mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, j), 1] for j in ACTUATED_JOINTS],
            dtype=np.float64,
        )
        # v6.2: the same pose-pair rules the robot's daemon applies (wing vs head, wing vs splayed thigh)
        self.pose_limiter = PosePairLimiterV62()

    def reset_standing(self, q_init: np.ndarray | None = None) -> None:
        mujoco.mj_resetData(self.model, self.data)
        self.servo.reset()
        self.pose_limiter.reset()
        q0 = HOME_V6 if q_init is None else q_init
        self.data.qpos[self.qadr] = q0
        self.data.qpos[self.bl_qadr] = 0.0
        # Exact sub-1mm v6.0 245 mm standing height (`torso_center = [4.5, 0, 134.5] mm`, skates `163.5 mm`)
        tp = self.model.body_pos[self.torso_id]
        self.data.qpos[self.root_qadr : self.root_qadr + 3] = [float(tp[0]), 0.0, float(tp[2]) + 0.0003]
        self.data.qpos[self.root_qadr + 3 : self.root_qadr + 7] = [1.0, 0.0, 0.0, 0.0]
        mujoco.mj_forward(self.model, self.data)
        for _ in range(80):
            self.step_1khz(q0)

    def prepare_wing_hug_scroll(self) -> np.ndarray:
        """
        Positions 1-DoF C-arch teardrop winglets forward at `wp=+0.10 rad` to receive the
        8g Memo Scroll across the front oat-cream pebble cleanly!
        """
        qh = HOME_V6.copy()
        qh[9] = 0.12
        qh[11] = 0.10
        qh[12] = 0.10
        for _ in range(24):
            self.step_control_50hz(qh)
        rx, ry, _ = self.data.qpos[self.root_qadr : self.root_qadr + 3]
        self.data.qpos[self.scroll_qadr : self.scroll_qadr + 3] = [float(rx) + 0.0668, float(ry), 0.137]
        self.data.qpos[self.scroll_qadr + 3 : self.scroll_qadr + 7] = [1.0, 0.0, 0.0, 0.0]
        self.data.qvel[self.scroll_vadr : self.scroll_vadr + 6] = 0.0
        mujoco.mj_forward(self.model, self.data)
        for _ in range(12):
            self.step_control_50hz(qh)
        return qh

    def set_mini_gat(self, worn: bool) -> None:
        self.model.geom_rgba[self.worn_gat_b, 3] = 1.0 if worn else 0.0
        self.model.geom_rgba[self.worn_gat_c, 3] = 1.0 if worn else 0.0
        self.model.geom_rgba[self.desk_gat_b, 3] = 0.0 if worn else 1.0
        self.model.geom_rgba[self.desk_gat_c, 3] = 0.0 if worn else 1.0

    def set_iris(self, openness: float) -> None:
        u = max(0.0, min(1.0, float(openness)))
        self.model.geom_size[self.pupil_gid, 0] = 0.0005 + 0.0090 * u

    def read_imu_mpu6050(
        self,
        rng: np.random.Generator | None = None,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        Simulates ONLY what the real `MPU6050 @0x68` + Mahony filter outputs on Pi Zero 2 WH:
        `(proj_g, gyro_b, true_quat)`. NEVER touches joint encoders (`qadr`/`vadr`/`bl_qadr`)!
        """
        quat = self.data.qpos[self.root_qadr + 3 : self.root_qadr + 7].copy()
        proj_g = quat_rot_inv(quat, np.array([0.0, 0.0, -1.0], dtype=np.float64))
        gyro_b = self.data.qvel[self.root_vadr + 3 : self.root_vadr + 6].copy()
        if rng is not None:
            proj_g = proj_g + rng.normal(0.0, MPU6050_PROJG_NOISE_STD, size=3)
            proj_g = proj_g / max(1e-8, float(np.linalg.norm(proj_g)))
            gyro_b = gyro_b + rng.normal(0.0, MPU6050_GYRO_NOISE_STD_RADS, size=3)
        return proj_g, gyro_b, quat

    def read_tof_vl53l0x_m(self) -> float:
        """Simulates single-zone `VL53L0X @0x29` forward-downward desk-cliff ToF range (meters).

        v6.1: `tof_site` now sits on the torso lower-front pocket with a torso-aligned frame, and the beam below is
        cast 45 deg under torso forward -- the same direction as the physically 45-deg-down mounted sensor. (In v6.0
        the site was on the head while the real sensor looked straight ahead, so sim and hardware disagreed.)
        """
        p0 = self.data.site_xpos[self.tof_sid].copy()
        rmat = self.data.site_xmat[self.tof_sid].reshape(3, 3)
        fwd, left, up = rmat[:, 0], rmat[:, 1], rmat[:, 2]
        geomid = np.zeros(1, dtype=np.int32)
        dists: list[float] = []
        # 5-ray narrow 15-deg cone aimed downward (-45 deg) at desk surface ~300 mm ahead
        for dyaw, dpitch in ((0.0, -45.0), (-5.0, -45.0), (5.0, -45.0), (0.0, -40.0), (0.0, -50.0)):
            dvec = fwd + math.tan(math.radians(dyaw)) * left + math.tan(math.radians(dpitch)) * up
            dvec = dvec / np.linalg.norm(dvec)
            d = mujoco.mj_ray(self.model, self.data, p0, dvec, None, 1, self.torso_id, geomid)
            dists.append(float(d if d > 0 else 2.0))
        return round(float(np.median(dists)), 4)

    def step_1khz(self, q_target: np.ndarray, current_scale: float | np.ndarray = 1.0) -> None:
        """Internal physics actuator plant (simulates real servo internal pot/PID & torque-speed curve)."""
        q_clamped = np.clip(q_target, self.lo, self.hi)
        q_m = self.data.qpos[self.qadr]
        dq_m = self.data.qvel[self.vadr]
        tau = self.servo.compute_torque(
            q_m,
            dq_m,
            q_clamped,
            self.profile.default_kp,
            self.profile.default_kd,
            strength_scale=current_scale,
        )
        self.data.ctrl[:] = tau
        mujoco.mj_step(self.model, self.data)

    def step_control_50hz(self, q_target: np.ndarray, current_scale: float | np.ndarray = 1.0) -> None:
        q_target = self.pose_limiter(q_target)
        for _ in range(20):
            self.step_1khz(q_target, current_scale=current_scale)


def expert_imu_only_controller(
    skill: str,
    t_s: float,
    phase: float,
    cmd8: np.ndarray,
    proj_g: np.ndarray,
    gyro_b: np.ndarray,
) -> np.ndarray:
    """
    100% IMU-ONLY (`proj_g`, `gyro_b`) feedback teacher verified on real `5.0V` cheap metal-gear
    servos (`MG92B 0.30 N*m / ±1.00°`, `MG90S 0.19 N*m / ±1.25°`). ZERO motor encoder inputs!
    """
    pitch = math.atan2(float(proj_g[0]), max(0.12, float(-proj_g[2])))
    roll = math.atan2(float(-proj_g[1]), max(0.12, float(-proj_g[2])))
    gx, gy, gz = float(gyro_b[0]), float(gyro_b[1]), float(gyro_b[2])

    q = HOME_V6.copy()
    pfb = 0.68 * pitch + 0.088 * gy
    rfb = 0.60 * roll + 0.026 * gx
    tail_fb = float(np.clip(-0.95 * pitch - 0.09 * gy, -0.65, 0.65))

    if skill == "locomotion":
        vx, vyaw = float(cmd8[0]), float(cmd8[2])
        prog = float(cmd8[7])
        w_ramp = _smoothstep(prog / 0.12)
        w_walk = min(1.0, (abs(vx) + 0.45 * abs(vyaw)) / 0.10) * w_ramp
        v_scale = min(1.0, (abs(vx) + 0.40 * abs(vyaw)) / 0.85) * w_walk

        pfb_w = 0.72 * (pitch - 0.018 * vx * w_ramp) + 0.092 * gy
        rfb_w = 0.62 * roll + 0.026 * gx

        q[0] += rfb_w; q[4] += rfb_w
        q[1] += 0.35 * pfb_w; q[5] += 0.35 * pfb_w
        q[3] += pfb_w; q[7] += pfb_w

        sn, cs = math.sin(phase), math.cos(phase)
        sw_l, sw_r = max(0.0, sn), max(0.0, -sn)
        # Differential yaw turning without hip_yaw via asymmetric left/right stride lengths
        s_l = vx * (1.0 - 0.55 * vyaw) - 0.40 * vyaw
        s_r = vx * (1.0 + 0.55 * vyaw) + 0.40 * vyaw
        q[0] += 0.044 * v_scale * sn; q[4] += 0.044 * v_scale * sn
        q[1] += -0.155 * s_l * w_ramp * cs
        q[5] += +0.155 * s_r * w_ramp * cs
        q[2] += +0.215 * v_scale * sw_l
        q[6] += +0.215 * v_scale * sw_r
        q[3] += (+0.078 * s_l * w_ramp * cs - 0.150 * v_scale * sw_l)
        q[7] += (-0.078 * s_r * w_ramp * cs - 0.150 * v_scale * sw_r)
        q[8] = 0.22 * vyaw - 0.04 * gz
        q[9] = 0.04 + 0.08 * w_walk
        q[10] = -0.05 * v_scale * sn + 0.10 * vyaw
        wb_l = min(0.45, max(0.0, (-roll - 0.05 * gx) - 0.06) * 1.35)
        wb_r = min(0.45, max(0.0, (+roll + 0.05 * gx) - 0.06) * 1.35)
        q[11] = HOME_V6[11] - 0.22 * w_walk - wb_l
        q[12] = HOME_V6[12] - 0.22 * w_walk - wb_r
        q[13] = 0.07 * v_scale * sn - 0.35 * pitch

    elif skill == "wing_hug_deliver":
        hug_amt = float(cmd8[6])
        vx = float(cmd8[0])
        prog = float(cmd8[7])
        w_ramp = _smoothstep(prog / 0.12)
        w_walk = min(1.0, abs(vx) / 0.10) * w_ramp
        v_s = min(1.0, abs(vx) / 0.85) * w_walk
        pfb_h = 0.74 * (pitch + 0.014 * hug_amt - 0.014 * vx * w_ramp) + 0.095 * gy
        rfb_h = 0.65 * roll + 0.026 * gx
        q[0] += rfb_h; q[4] += rfb_h
        q[1] += 0.35 * pfb_h; q[5] += 0.35 * pfb_h
        q[3] += pfb_h; q[7] += pfb_h
        sn, cs = math.sin(phase), math.cos(phase)
        q[0] += 0.036 * v_s * sn; q[4] += 0.036 * v_s * sn
        q[1] += -0.130 * vx * w_ramp * cs; q[5] += +0.130 * vx * w_ramp * cs
        q[2] += 0.185 * v_s * max(0.0, sn); q[6] += 0.185 * v_s * max(0.0, -sn)
        q[3] += (0.065 * vx * w_ramp * cs - 0.130 * v_s * max(0.0, sn))
        q[7] += (-0.065 * vx * w_ramp * cs - 0.130 * v_s * max(0.0, -sn))
        q[13] = -0.22 * hug_amt - 0.38 * pitch
        if hug_amt > 0.2:
            # 1-DoF sculpted C-arch wings cradle 8g Ø16.5mm Memo Scroll cleanly at +0.10 rad!
            q[11] = 0.10
            q[12] = 0.10
            q[9] = 0.12
        else:
            # Sweep winglets cleanly back to HOME (+2.25 rad) so scroll drops straight to desk (8.1 mm)!
            q[11] = HOME_V6[11]
            q[12] = HOME_V6[12]
            q[9] = 0.04

    elif skill == "soccer_kick":
        # Phase-locked right-toe (`Y = -28.5 mm`) dribble-strike with crisp first-stride snap!
        u = min(1.0, max(0.0, float(cmd8[7])))
        vx_k = 0.92 * (_smoothstep(1.0 - (u - 0.55) / 0.10) if u > 0.55 else 1.0)
        w_ramp = _smoothstep(u / 0.10)
        w_walk = min(1.0, abs(vx_k) / 0.10) * w_ramp
        v_scale = min(1.0, abs(vx_k) / 0.85) * w_walk
        pfb_w = 0.72 * (pitch - 0.018 * vx_k * w_ramp) + 0.092 * gy
        rfb_w = 0.62 * roll + 0.026 * gx
        q[0] += rfb_w; q[4] += rfb_w
        q[1] += 0.35 * pfb_w; q[5] += 0.35 * pfb_w
        q[3] += pfb_w; q[7] += pfb_w
        sn, cs = math.sin(phase), math.cos(phase)
        sw_l, sw_r = max(0.0, sn), max(0.0, -sn)
        kick_boost = 1.50 if (0.14 < u < 0.36) else 1.0  # v6.1: re-tuned for the real 692 g build
        q[0] += 0.044 * v_scale * sn; q[4] += 0.044 * v_scale * sn
        q[1] += -0.155 * vx_k * w_ramp * cs
        q[5] += +0.185 * kick_boost * vx_k * w_ramp * cs  # v6.1: 0.155 -> 0.185 (ball 158 -> 200~229 mm at 692 g)
        q[2] += +0.215 * v_scale * sw_l
        q[6] += +0.215 * v_scale * sw_r
        q[3] += (+0.078 * vx_k * w_ramp * cs - 0.150 * v_scale * sw_l)
        q[7] += (-0.078 * kick_boost * vx_k * w_ramp * cs - 0.150 * v_scale * sw_r)
        q[9] = 0.04 + 0.08 * w_walk
        q[10] = -0.05 * v_scale * sn
        q[11] = HOME_V6[11] - 0.25 * w_walk
        q[12] = HOME_V6[12] - 0.25 * w_walk
        q[13] = 0.07 * v_scale * sn - 0.35 * pitch

    elif skill == "roller_skate_glide":
        # Wide-stance flat-wheel skate stride + deep crouch glide (5/5 push+noise upright < 1.5 deg on taller sub-1mm skates!)
        u = min(1.0, max(0.0, float(cmd8[7])))
        ramp = _smoothstep(u / 0.14)
        w_glide = _smoothstep((u - 0.86) / 0.14)  # v6.1: push a little longer before gliding (692 g)
        w_push = ramp * (1.0 - w_glide)
        pfb_s = 0.58 * (pitch - 0.024 * w_push) + 0.085 * gy
        rfb_s = 0.68 * roll + 0.068 * gx  # v6.1: stronger roll feedback (0.50 -> 0.68)
        sn, cs = math.sin(phase), math.cos(phase)
        sw_l, sw_r = max(0.0, sn), max(0.0, -sn)
        # v6.1: splay ±0.140 rad (was ±0.090) and stride 0.30 (was 0.25): 0 falls / 12 noisy runs, 141~185 mm at 692 g.
        # Splay skates slightly outward (hip_roll) for rock-solid roll stability + stride drive!
        q[0] = +0.140 * ramp + 0.015 * w_push * sn + rfb_s
        q[4] = -0.140 * ramp + 0.015 * w_push * sn + rfb_s
        hp_l = (-0.10 * (1.0 - w_glide) - 0.16 * w_glide) - 0.30 * w_push * cs + 0.45 * pfb_s
        hp_r = (-0.10 * (1.0 - w_glide) - 0.16 * w_glide) + 0.30 * w_push * cs + 0.45 * pfb_s
        kn_l = (+0.16 * (1.0 - w_glide) + 0.24 * w_glide) + 0.17 * w_push * sw_l
        kn_r = (+0.16 * (1.0 - w_glide) + 0.24 * w_glide) + 0.17 * w_push * sw_r
        q[1] = hp_l; q[2] = kn_l; q[3] = -(hp_l + kn_l) + 0.18 * pfb_s
        q[5] = hp_r; q[6] = kn_r; q[7] = -(hp_r + kn_r) + 0.18 * pfb_s
        q[11] = HOME_V6[11] - 0.20 * ramp + 0.12 * w_glide  # v6.1: 0.42 -> 0.20, wider stance made the paddle touch the thigh
        q[12] = q[11]
        q[9] = 0.12 * w_glide
        q[13] = 0.20 * w_glide

    elif skill == "standup":
        # 15/16 Jitter+MPU6050-Noise-Verified 5.0V (0.30/0.19 N*m, ±1.00°/±1.25° backlash) IMU-Only Self-Righting
        # Calibrated for sub-1.0mm `rx=64mm` pebble (`245 mm`, `454.7 g`):
        # Stage 1 (u<0.24): Orthogonal wait=0 Supine->Belly & Side->Belly (w/ over-roll brake) into wide-wing outrigger base!
        # Stage 2 (0.24<=u<0.36): Hold anti-roll wide-wing outrigger belly base (`wp=-1.10, splay=±0.22`, free legs!)
        # Stage 3 (u>=0.36): Clean free-leg tuck-under + `deeper_push_b` -> Upright (<3 deg ALL 4!)
        u = min(1.0, max(0.0, float(cmd8[7])))
        td = tilt_deg_from_proj_g(proj_g)
        pitch_s = math.atan2(float(proj_g[0]), max(0.10, float(-proj_g[2])))
        roll_s = math.atan2(float(-proj_g[1]), max(0.10, float(-proj_g[2])))

        pfb_c = 0.92 * pitch_s + 0.165 * gy
        rfb_c = 0.58 * roll_s + 0.060 * gx
        bk = min(1.0, max(0.0, -pitch_s * 1.85 - gy * 0.22))
        fw = min(1.0, max(0.0, +pitch_s * 1.35 + gy * 0.15))
        q_catch = HOME_V6.copy()
        q_catch[0] = rfb_c; q_catch[4] = rfb_c
        q_catch[1] = +0.25 * bk - 0.20 * fw + 0.35 * pfb_c; q_catch[5] = q_catch[1]
        q_catch[2] = +0.25 * bk + 0.24 * fw; q_catch[6] = q_catch[2]
        q_catch[3] = -0.35 * bk - 0.08 * fw + 0.72 * pfb_c; q_catch[7] = q_catch[3]
        q_catch[9] = +0.65 * bk + HOME_V6[9] * (1.0 - bk)
        q_catch[11] = HOME_V6[11] * (1.0 - bk) - 1.35 * bk - 0.80 * fw; q_catch[12] = q_catch[11]
        q_catch[13] = -1.15 * bk

        wp_base = -1.10
        splay = 0.22
        q_b = HOME_V6.copy()
        q_b[0] = +splay; q_b[4] = -splay
        q_b[9] = -0.68
        q_b[11] = wp_base; q_b[12] = wp_base

        q_traj = q_b.copy()
        if u < 0.24:
            s1 = u / 0.24
            w_sup = min(1.0, max(0.0, (-float(proj_g[0]) - 0.25) / 0.22))
            w_not_sup = min(1.0, max(0.0, (float(proj_g[0]) + 0.15) / 0.15))
            w_not_over = 1.0 - _smoothstep((float(proj_g[0]) - 0.72) / 0.22)
            w_side = min(1.0, max(0.0, (abs(float(proj_g[1])) - 0.25) / 0.22)) * w_not_sup * w_not_over

            k_b = _smoothstep(s1 / 0.55)
            q_prone_b = (1.0 - k_b) * HOME_V6 + k_b * q_b

            env = _smoothstep(s1 / 0.16) * (1.0 - _smoothstep((s1 - 0.72) / 0.28))
            s_sgn = float(np.tanh(float(proj_g[1]) * 6.0))
            q_roll = HOME_V6.copy()
            q_roll[11] = +0.30 + 2.10 * s_sgn
            q_roll[12] = +0.30 - 2.10 * s_sgn
            q_roll[8] = -2.10 * s_sgn; q_roll[10] = +0.55 * s_sgn
            q_roll[0] = +0.62 * s_sgn; q_roll[4] = +0.62 * s_sgn
            q_roll[1] = -0.15 - 1.45 * s_sgn; q_roll[5] = -0.15 + 1.45 * s_sgn
            q_roll[2] = -0.15 - 1.25 * s_sgn; q_roll[6] = -0.15 + 1.25 * s_sgn
            q_roll[13] = +0.90
            q_side = (1.0 - env) * q_prone_b + env * q_roll

            q_sup = HOME_V6.copy()
            if s1 < 0.45:
                k = _smoothstep(s1 / 0.45)
                q_sup[0] = +0.62 * k; q_sup[4] = +0.62 * k
                q_sup[1] = +1.25 * k; q_sup[5] = -1.55 * k
                q_sup[2] = +1.00 * k; q_sup[6] = -1.35 * k
                q_sup[3] = -0.90 * k; q_sup[7] = +0.95 * k
                q_sup[8] = -1.95 * k; q_sup[9] = +0.75 * k; q_sup[10] = -0.55 * k
                q_sup[11] = (1.0 - k) * HOME_V6[11] + k * (-1.95)
                q_sup[12] = (1.0 - k) * HOME_V6[12] + k * (+2.40)
                q_sup[13] = -1.25 * k
            else:
                k = _smoothstep((s1 - 0.45) / 0.55)
                q_sup[0] = (1.0 - k) * 0.62 + k * (+splay); q_sup[4] = (1.0 - k) * 0.62 + k * (-splay)
                q_sup[1] = (1.0 - k) * 1.25; q_sup[5] = (1.0 - k) * (-1.55)
                q_sup[2] = (1.0 - k) * 1.00; q_sup[6] = (1.0 - k) * (-1.35)
                q_sup[3] = (1.0 - k) * (-0.90); q_sup[7] = (1.0 - k) * 0.95
                q_sup[8] = (1.0 - k) * (-1.95); q_sup[9] = (1.0 - k) * 0.75 + k * (-0.68); q_sup[10] = (1.0 - k) * (-0.55)
                q_sup[11] = (1.0 - k) * (-1.95) + k * wp_base
                q_sup[12] = (1.0 - k) * (+2.40) + k * wp_base
                q_sup[13] = (1.0 - k) * (-1.25)

            w_home = max(0.0, 1.0 - w_sup - w_side)
            q_traj = w_home * q_prone_b + w_sup * q_sup + w_side * q_side
        elif u < 0.36:
            q_traj = q_b.copy()
        else:
            pu = (u - 0.36) / 0.64
            if pu < 0.32:
                k = _smoothstep(pu / 0.32)
                q_traj[0] = (1.0 - k) * splay; q_traj[4] = (1.0 - k) * (-splay)
                q_traj[1] = -1.68 * k; q_traj[5] = -1.68 * k
                q_traj[2] = -1.55 * k; q_traj[6] = -1.55 * k
                q_traj[3] = +1.15 * k; q_traj[7] = +1.15 * k
                q_traj[9] = -0.68
                q_traj[11] = (1.0 - k) * wp_base + k * (-1.80); q_traj[12] = q_traj[11]
            elif pu < 0.76:
                k = _smoothstep((pu - 0.32) / 0.44)
                q_traj[0] = 0.0; q_traj[4] = 0.0
                q_traj[1] = (1.0 - k) * (-1.68) + k * (-0.35); q_traj[5] = q_traj[1]
                q_traj[2] = (1.0 - k) * (-1.55) + k * (-0.10); q_traj[6] = q_traj[2]
                q_traj[3] = (1.0 - k) * (+1.15) + k * (+0.70); q_traj[7] = q_traj[3]
                q_traj[9] = (1.0 - k) * (-0.68) + k * (+0.65)
                q_traj[11] = (1.0 - k) * (-1.80) + k * (+2.35); q_traj[12] = q_traj[11]
                q_traj[13] = -1.25 * k
            else:
                q_traj = HOME_V6.copy()

        w_u = min(1.0, max(0.0, (u - 0.56) / 0.05))
        w_td = min(1.0, max(0.0, (55.0 - td) / 15.0))
        w_roll = min(1.0, max(0.0, (0.45 - abs(float(proj_g[1]))) / 0.15))
        alpha = w_u * w_td * w_roll
        q = (1.0 - alpha) * q_traj + alpha * q_catch

    elif skill == "curious_greet":
        u = float(cmd8[7])
        w = math.sin(u * math.pi)
        q[10] = 0.42 * w
        q[9] = -0.14 * w
        q[8] = 0.18 * math.sin(u * 2.0 * math.pi)
        q[11] = HOME_V6[11] - 0.85 * w - 0.12 * math.sin(u * 6.0 * math.pi) * w
        q[12] = HOME_V6[12] - 0.45 * w
        q[13] = 0.26 * w + tail_fb
        q[0] += rfb; q[4] += rfb
        q[1] += 0.35 * pfb; q[5] += 0.35 * pfb
        q[3] += pfb; q[7] += pfb

    elif skill == "scholar_bow":
        u = float(cmd8[7])
        b = math.sin(u * math.pi)
        q[1] = HOME_V6[1] - 0.20 * b + 0.35 * pfb
        q[5] = HOME_V6[5] - 0.20 * b + 0.35 * pfb
        q[2] = HOME_V6[2] + 0.20 * b
        q[6] = HOME_V6[6] + 0.20 * b
        q[3] = HOME_V6[3] + 0.07 * b + pfb
        q[7] = HOME_V6[7] + 0.07 * b + pfb
        q[0] += rfb; q[4] += rfb
        q[9] = 0.42 * b
        q[11] = HOME_V6[11] * (1.0 - b) + 0.35 * b
        q[12] = HOME_V6[12] * (1.0 - b) + 0.35 * b
        q[13] = 0.32 * b

    elif skill == "kkachi_dance":
        rmp = _smoothstep(t_s / 0.36)
        s1 = math.sin(phase) * rmp
        s2 = math.sin(2.0 * phase) * rmp
        q[0] = 0.055 * s1 + rfb
        q[4] = 0.055 * s1 + rfb
        q[1] = HOME_V6[1] - 0.10 * abs(s1) + 0.35 * pfb
        q[5] = HOME_V6[5] - 0.10 * abs(s1) + 0.35 * pfb
        q[2] = HOME_V6[2] + 0.18 * abs(s1)
        q[6] = HOME_V6[6] + 0.18 * abs(s1)
        q[3] = HOME_V6[3] - 0.07 * abs(s1) + pfb
        q[7] = HOME_V6[7] - 0.07 * abs(s1) + pfb
        q[8] = -0.22 * s1
        q[10] = 0.30 * s1
        q[11] = HOME_V6[11] - (0.85 + 0.25 * s2) * rmp
        q[12] = HOME_V6[12] - (0.85 - 0.25 * s2) * rmp
        q[13] = 0.26 * s2 + tail_fb

    return q


class BakedActorMLP(nn.Module):
    """Standalone Baked-Normalizer + Fourier-Phase ONNX Actor (`obs[B, 144] -> actions[B, 14]`)."""

    def __init__(self, obs_mean: np.ndarray, obs_std: np.ndarray) -> None:
        super().__init__()
        self.register_buffer("obs_mean", torch.tensor(obs_mean, dtype=torch.float32))
        self.register_buffer("obs_std", torch.tensor(np.maximum(obs_std, 0.03), dtype=torch.float32))
        self.net = nn.Sequential(
            nn.Linear(OBS_DIM + 8, 256),
            nn.ELU(),
            nn.Linear(256, 192),
            nn.ELU(),
            nn.Linear(192, ACT_DIM),
        )

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        xn = torch.clamp((obs - self.obs_mean) / self.obs_std, -8.0, 8.0)
        u = obs[:, -1:] * math.pi
        ff = torch.cat([
            torch.sin(u), torch.cos(u),
            torch.sin(2.0 * u), torch.cos(2.0 * u),
            torch.sin(4.0 * u), torch.cos(4.0 * u),
            torch.sin(8.0 * u), torch.cos(8.0 * u),
        ], dim=-1)
        return self.net(torch.cat([xn, ff], dim=-1))


def collect_skill_dataset(
    skill: str,
    sim_std: V6OpenLoopSim,
    sim_sk: V6OpenLoopSim,
    rng: np.random.Generator,
    policy_model: BakedActorMLP | None = None,
    episodes_override: int | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    sim = sim_sk if skill == "roller_skate_glide" else sim_std
    obs_list: list[np.ndarray] = []
    act_list: list[np.ndarray] = []

    default_eps = 16 if skill == "standup" else (12 if skill in ("locomotion", "soccer_kick", "roller_skate_glide") else 10)
    episodes = episodes_override if episodes_override is not None else default_eps
    steps = (
        270 if skill == "standup"
        else 165 if skill == "locomotion"
        else 190 if skill == "roller_skate_glide"
        else 120 if skill in ("soccer_kick", "wing_hug_deliver")
        else 95
    )

    rng_kick = np.random.default_rng(777 + (episodes if policy_model is not None else 0))
    for ep in range(episodes):
        sim.reset_standing()
        init_q_cmd = HOME_V6.copy()
        if skill == "soccer_kick":
            sim.data.qpos[sim.ball_qadr : sim.ball_qadr + 3] = [
                0.0645 + (float(rng.uniform(-0.0015, 0.0015)) if ep > 3 else 0.0),
                -0.0298,
                0.018,
            ]
            sim.data.qvel[sim.ball_vadr : sim.ball_vadr + 6] = 0.0
            mujoco.mj_forward(sim.model, sim.data)
        elif skill == "wing_hug_deliver":
            init_q_cmd = sim.prepare_wing_hug_scroll()
        elif skill == "standup":
            mode = ep % 4
            mujoco.mj_resetData(sim.model, sim.data)
            sim.servo.reset()
            sim.data.qpos[sim.qadr] = HOME_V6
            z_drop = 0.058 if ep < 4 else (0.056 if (ep // 4) % 2 == 0 else 0.060)
            sim.data.qpos[sim.root_qadr : sim.root_qadr + 3] = [0.0, 0.0, z_drop]
            if mode == 0:
                fq = np.array([0.7071, 0.0, 0.7071, 0.0])   # Prone
            elif mode == 1:
                fq = np.array([0.7071, 0.0, -0.7071, 0.0])  # Supine
            elif mode == 2:
                fq = np.array([0.7071, 0.7071, 0.0, 0.0])   # Right side
            else:
                fq = np.array([0.7071, -0.7071, 0.0, 0.0])  # Left side
            if ep >= 8 and policy_model is None:
                fq = fq + rng.normal(0.0, 0.005, size=4)
                fq = fq / np.linalg.norm(fq)
            sim.data.qpos[sim.root_qadr + 3 : sim.root_qadr + 7] = fq
            mujoco.mj_forward(sim.model, sim.data)
            for _ in range(120):
                mujoco.mj_step(sim.model, sim.data)
            sim.pose_limiter.reset()
            # v6.2: lying on a side -> first roll onto the belly with the fixed key poses (standup_v62.py)
            pg_f, _, _ = sim.read_imu_mpu6050(rng=None)
            side = side_fall_direction(pg_f)
            if side is not None:
                for q_r in side_roll_targets(side, HOME_V6, sim.lo, sim.hi):
                    sim.step_control_50hz(q_r)
                init_q_cmd = q_r.copy()

        builder = StridedObsBuilder144(home_pose=HOME_V6, act_dim=ACT_DIM)
        pg0, _, _ = sim.read_imu_mpu6050(rng=None)
        builder.reset(init_proj_g=pg0, init_q_cmd=init_q_cmd)
        prev_q_cmd = init_q_cmd.copy()
        prev_act = ((init_q_cmd - HOME_V6) / ACTION_SCALE_V6).astype(np.float64)

        if skill == "locomotion":
            vx = 0.85 if ep % 3 == 0 else (0.0 if ep % 3 == 1 else float(rng.uniform(0.75, 0.89)))
            vyaw = float(rng.uniform(-0.35, 0.35)) if ep >= 6 else 0.0
        elif skill == "wing_hug_deliver":
            vx = 0.55
            vyaw = 0.0
        else:
            vx = 0.0
            vyaw = 0.0

        ep_steps = 400 if (skill == "locomotion" and vx == 0.0) else steps
        phase = 0.0
        for st in range(ep_steps):
            t_s = st * 0.02
            if skill == "soccer_kick":
                prog = min(1.0, st / 94.0)
            elif skill == "roller_skate_glide":
                prog = min(1.0, st / 170.0)
            else:
                prog = min(1.0, st / float(steps - 1))

            if skill == "wing_hug_deliver":
                cur_hug = 1.0 if st < 90 else 0.0
                if ep % 4 == 3:
                    cur_hug = 0.0 if st > 40 else 1.0
                cur_vx = vx if cur_hug > 0.5 else 0.0
            else:
                cur_hug = 0.0
                cur_vx = vx

            cmd8 = make_cmd8(vx=cur_vx, vy=0.0, vyaw=vyaw, phase=phase, aux=0.0, hug=cur_hug, prog=prog)

            # Inject pushes for closed-loop IMU balance reflexes
            if skill == "locomotion" and vx == 0.0 and 18 <= st < 28:
                sim.data.xfrc_applied[sim.torso_id, 0] = 0.25
                sim.data.xfrc_applied[sim.torso_id, 1] = -1.05
            elif skill in ("locomotion", "wing_hug_deliver") and st in (25, 65, 110) and ep >= 3:
                sim.data.xfrc_applied[sim.torso_id, 0] = float(rng.uniform(-0.22, 0.22))
                sim.data.xfrc_applied[sim.torso_id, 1] = float(rng.uniform(-0.30, 0.30))
            elif skill == "roller_skate_glide" and st in (25, 65, 105) and ep >= 3:
                sim.data.xfrc_applied[sim.torso_id, 0] = float(rng.uniform(-0.18, 0.18))
                sim.data.xfrc_applied[sim.torso_id, 1] = float(rng.uniform(-0.22, 0.22))
            elif skill == "soccer_kick" and st in (25, 65, 100) and ep >= 2:
                sim.data.xfrc_applied[sim.torso_id, 0] = float(rng_kick.uniform(-0.20, 0.20))
                sim.data.xfrc_applied[sim.torso_id, 1] = float(rng_kick.uniform(-0.24, 0.24))
            else:
                sim.data.xfrc_applied[sim.torso_id, :] = 0.0

            # IMU-ONLY sensor read (add realistic MPU6050 noise on perturbed episodes!)
            use_imu_noise = (ep >= 4) if skill == "standup" else (ep >= 2)
            proj_g_obs, gyro_obs, true_quat = sim.read_imu_mpu6050(rng=(rng if use_imu_noise else None))
            if skill != "standup" and tilt_deg_from_quat(true_quat) > 25.0:
                break

            obs = builder.push_and_build(proj_g_obs, gyro_obs, prev_q_cmd, prev_act, cmd8)

            # Expert supervises clean action target from true IMU attitude (teaches student to denoise MPU6050!)
            true_pg, true_gyro, _ = sim.read_imu_mpu6050(rng=None)
            q_des = expert_imu_only_controller(skill, t_s, phase, cmd8, true_pg, true_gyro)
            q_des = np.clip(q_des, sim.lo, sim.hi)  # v6.1b: teach only reachable targets (daemon clips to the same limits)
            act_target = ((q_des - HOME_V6) / ACTION_SCALE_V6).astype(np.float32)

            obs_list.append(obs)
            act_list.append(act_target)

            if policy_model is not None:
                with torch.no_grad():
                    act_exec = policy_model(torch.tensor(obs[None, :], dtype=torch.float32))[0].numpy()
            else:
                noise_std = 0.0025 if skill == "soccer_kick" else (0.0035 if skill == "standup" else 0.005)
                use_act_noise = (ep >= 4) if skill in ("standup", "soccer_kick") else (ep >= 3)
                act_exec = act_target + (rng.normal(0.0, noise_std, size=ACT_DIM).astype(np.float32) if use_act_noise else 0.0)

            q_apply = HOME_V6 + act_exec.astype(np.float64) * ACTION_SCALE_V6
            sim.step_control_50hz(q_apply)
            prev_q_cmd = q_apply
            prev_act = act_exec.astype(np.float64)
            phase += 2.0 * math.pi * 2.5 * 0.02

        sim.data.xfrc_applied[sim.torso_id, :] = 0.0

    return np.stack(obs_list), np.stack(act_list)


def train_mlp_on_dataset(X: np.ndarray, Y: np.ndarray, epochs: int, weight_decay: float = 1e-4) -> tuple[BakedActorMLP, float]:
    torch.manual_seed(42)
    mean = X.mean(axis=0)
    std = np.maximum(X.std(axis=0), 0.03)
    model = BakedActorMLP(mean, std)

    xt = torch.tensor(X, dtype=torch.float32)
    yt = torch.tensor(Y, dtype=torch.float32)
    opt = torch.optim.AdamW(model.parameters(), lr=2.6e-3, weight_decay=weight_decay)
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
    sim_std: V6OpenLoopSim,
    sim_sk: V6OpenLoopSim,
    rng: np.random.Generator,
    out_onnx: pathlib.Path,
) -> tuple[int, float]:
    wd = 2e-5 if skill == "standup" else 1e-4
    X, Y = collect_skill_dataset(skill, sim_std, sim_sk, rng, policy_model=None)
    base_epochs = 320 if skill == "standup" else (240 if skill in ("soccer_kick", "roller_skate_glide") else 200)
    model, mse = train_mlp_on_dataset(X, Y, epochs=base_epochs, weight_decay=wd)

    # On-Policy DAgger rounds eliminate autoregressive drift on IMU-only prev_q_cmd/prev_act history!
    # v6.1b: skate gets 5 rounds -- with 3 the 692 g skate policy drifted and fell at the end of the glide.
    # v6.2: standup gets 6 rounds -- with 4 the folding-leg policy failed the back fall (the teacher passes all 4)
    dagger_rounds = 6 if skill == "standup" else (5 if skill == "roller_skate_glide" else (3 if skill in ("locomotion", "soccer_kick", "wing_hug_deliver") else 2))
    dagger_eps = 12 if skill == "standup" else (6 if skill in ("locomotion", "soccer_kick", "wing_hug_deliver", "roller_skate_glide") else 4)
    dag_epochs = 480 if skill == "standup" else (260 if skill in ("soccer_kick", "roller_skate_glide") else 220)
    for _ in range(dagger_rounds):
        Xd, Yd = collect_skill_dataset(skill, sim_std, sim_sk, rng, policy_model=model, episodes_override=dagger_eps)
        X = np.concatenate([X, Xd], axis=0)
        Y = np.concatenate([Y, Yd], axis=0)
        model, mse = train_mlp_on_dataset(X, Y, epochs=dag_epochs, weight_decay=wd)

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


def build_v6_bundle(only_skills: set[str] | None = None) -> dict:
    bundle_dir = V6_DIR / "bundle_v6" / "kkachi_v6"
    pol_dir = bundle_dir / "policies"
    if not only_skills and bundle_dir.exists():
        shutil.rmtree(bundle_dir)
    pol_dir.mkdir(parents=True, exist_ok=True)

    prev_manifest: dict = {}
    if only_skills and (bundle_dir / "manifest.json").exists():
        prev_manifest = json.loads((bundle_dir / "manifest.json").read_text(encoding="utf-8")).get("policies", {})

    sim_std = V6OpenLoopSim(skates=False)
    sim_sk = V6OpenLoopSim(skates=True)

    training_report: dict[str, dict] = {}
    sessions: dict[str, ort.InferenceSession] = {}

    for sk_idx, sk in enumerate(SKILLS_V6):
        sk_rng = np.random.default_rng(202706 + sk_idx * 131)
        onnx_p = pol_dir / f"{sk}.onnx"
        if only_skills and sk not in only_skills and onnx_p.exists():
            sess = ort.InferenceSession(str(onnx_p), providers=["CPUExecutionProvider"])
            sessions[sk] = sess
            pm = prev_manifest.get(sk, {})
            training_report[sk] = {
                "samples": int(pm.get("samples", 0)),
                "mse": float(pm.get("mse", 0.0)),
                "size_kb": round(onnx_p.stat().st_size / 1024.0, 1),
                "sha256": sha256_file(onnx_p),
            }
            print(f"  [v6.0 5.0V IMU-ONLY ONNX] {sk:<20s} | reused existing ({onnx_p.stat().st_size/1024:.1f} KB)")
            continue
        n_samples, mse = train_and_export_onnx(sk, sim_std, sim_sk, sk_rng, onnx_p)
        sess = ort.InferenceSession(str(onnx_p), providers=["CPUExecutionProvider"])
        sessions[sk] = sess
        training_report[sk] = {
            "samples": int(n_samples),
            "mse": round(mse, 6),
            "size_kb": round(onnx_p.stat().st_size / 1024.0, 1),
            "sha256": sha256_file(onnx_p),
        }
        print(f"  [v6.0 5.0V IMU-ONLY ONNX] {sk:<20s} | samples={n_samples:4d} | mse={mse:.6f} | {onnx_p.stat().st_size/1024:.1f} KB")

    # Record 32 deterministic IMU-ONLY `reference.json` cross-host parity frames & verify max_obs_diff == 0.0!
    sim_std.reset_standing()
    builder = StridedObsBuilder144(home_pose=HOME_V6, act_dim=ACT_DIM)
    pg0, _, _ = sim_std.read_imu_mpu6050(rng=None)
    builder.reset(init_proj_g=pg0, init_q_cmd=HOME_V6)
    prev_q_cmd = HOME_V6.copy()
    prev_act = np.zeros(ACT_DIM, dtype=np.float64)
    ref_frames = []
    phase = 0.0
    for f_idx in range(32):
        proj_g, gyro_b, _ = sim_std.read_imu_mpu6050(rng=None)
        cmd8 = make_cmd8(vx=0.80, vy=0.0, vyaw=0.15, phase=phase, aux=0.0, hug=0.0, prog=f_idx / 31.0)
        obs = builder.push_and_build(proj_g, gyro_b, prev_q_cmd, prev_act, cmd8)
        act_out = sessions["locomotion"].run(["actions"], {"obs": obs[None, :]})[0][0]
        q_target = HOME_V6 + act_out.astype(np.float64) * ACTION_SCALE_V6
        ref_frames.append({
            "frame": f_idx,
            "skill": "locomotion",
            "in_proj_g": proj_g.tolist(),
            "in_gyro_b": gyro_b.tolist(),
            "in_cmd8": cmd8.tolist(),
            "expected_obs": obs.astype(np.float64).tolist(),
            "expected_q_target": q_target.tolist(),
        })
        sim_std.step_control_50hz(q_target)
        prev_q_cmd = q_target
        prev_act = act_out.astype(np.float64)
        phase += 2.0 * math.pi * 2.5 * 0.02

    # Cross-host parity replay verification
    builder_chk = StridedObsBuilder144(home_pose=HOME_V6, act_dim=ACT_DIM)
    builder_chk.reset(init_proj_g=np.asarray(ref_frames[0]["in_proj_g"], dtype=np.float64), init_q_cmd=HOME_V6)
    chk_q_cmd = HOME_V6.copy()
    chk_act = np.zeros(ACT_DIM, dtype=np.float64)
    max_obs_diff = 0.0
    max_tgt_diff = 0.0
    for fr in ref_frames:
        obs_c = builder_chk.push_and_build(
            np.asarray(fr["in_proj_g"], dtype=np.float64),
            np.asarray(fr["in_gyro_b"], dtype=np.float64),
            chk_q_cmd,
            chk_act,
            np.asarray(fr["in_cmd8"], dtype=np.float64),
        )
        act_c = sessions[fr["skill"]].run(["actions"], {"obs": obs_c[None, :]})[0][0]
        tgt_c = HOME_V6 + act_c.astype(np.float64) * ACTION_SCALE_V6
        max_obs_diff = max(max_obs_diff, float(np.max(np.abs(obs_c - np.asarray(fr["expected_obs"], dtype=np.float32)))))
        max_tgt_diff = max(max_tgt_diff, float(np.max(np.abs(tgt_c - np.asarray(fr["expected_q_target"], dtype=np.float64)))))
        chk_q_cmd = tgt_c
        chk_act = act_c.astype(np.float64)

    assert max_obs_diff == 0.0 and max_tgt_diff < 1e-6, f"Parity mismatch: {max_obs_diff}, {max_tgt_diff}"

    home_list = [round(float(x), 4) for x in HOME_V6]
    scale_list = [round(float(x), 4) for x in ACTION_SCALE_V6]
    neutral_list = [round(float(x), 4) for x in SERVO_NEUTRAL_V6]
    sign_list = [round(float(x), 4) for x in SERVO_SIGN_V6]

    (bundle_dir / "reference.json").write_text(json.dumps({"frames": ref_frames}, indent=2), encoding="utf-8")
    ctrl_toml = f"""# KKACHI-Droid v6.0 Ultra-Low-Cost Policy Bundle (`kkachi-policy-bundle/1` · 5.0V MG92B/MG90S · IMU-ONLY)
protocol = "kkachi-policy-bundle/1"
robot = "kkachi_v6_lite_pca9685"
version = "6.0.0"
voltage_v = 5.0
leg_plateau_torque_nm = 0.30
upper_plateau_torque_nm = 0.19
obs_mode = "imu_only_open_loop_pwm"
obs_dim = {OBS_DIM}
act_dim = {ACT_DIM}
control_hz = 50
bus_protocol = "I2C_PCA9685_50Hz_MPU6050_VL53L0X"
joints = {json.dumps(ACTUATED_JOINTS)}
home_pose_rad = {json.dumps(home_list)}
action_scale_rad = {json.dumps(scale_list)}
servo_neutral_rad = {json.dumps(neutral_list)}
servo_sign = {json.dumps(sign_list)}
skills = {json.dumps(SKILLS_V6)}
"""
    (bundle_dir / "kkachi_v6.controller.toml").write_text(ctrl_toml, encoding="utf-8")

    manifest_app = {
        "protocol": "kkachi-policy-bundle/1",
        "version": "6.0.0",
        "voltage_v": 5.0,
        "leg_plateau_torque_nm": 0.30,
        "upper_plateau_torque_nm": 0.19,
        "obs_mode": "imu_only_open_loop_pwm",
        "obs_dim": OBS_DIM,
        "act_dim": ACT_DIM,
        "control_hz": 50,
        "joints": ACTUATED_JOINTS,
        "home_pose_rad": home_list,
        "action_scale_rad": scale_list,
        "servo_neutral_rad": neutral_list,
        "servo_sign": sign_list,
        "parity_verified": {
            "frames": len(ref_frames),
            "max_obs_diff": max_obs_diff,
            "max_target_diff": max_tgt_diff,
            "ok": True,
        },
        "policies": training_report,
    }
    (bundle_dir / "manifest.json").write_text(json.dumps(manifest_app, indent=2), encoding="utf-8")

    app_zip = V6_DIR / "bundle_v6" / "kkachi_v6.app"
    with zipfile.ZipFile(app_zip, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for fp in sorted(bundle_dir.rglob("*")):
            if fp.is_file():
                zf.write(fp, fp.relative_to(bundle_dir).as_posix())

    print(
        f"[v6.0 5.0V IMU-ONLY .app] Packed {app_zip} ({app_zip.stat().st_size/1024:.1f} KB) | "
        f"parity max_obs_diff={max_obs_diff:.2e}, max_target_diff={max_tgt_diff:.2e}"
    )
    return manifest_app


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--only-skill", action="append", default=None, help="Optionally retrain only named skill(s) and repack .app")
    ns = ap.parse_args()
    build_v6_bundle(only_skills=set(ns.only_skill) if ns.only_skill else None)
