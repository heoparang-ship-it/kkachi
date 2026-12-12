"""
KKACHI-Droid v6.0 Ultra-Low-Cost (~₩150k) — 50 Hz Plug-and-Play I2C Hardware Daemon
===================================================================================
Complete zero-solder 50 Hz IMU-only closed-loop runtime & beginner assembly toolkit for
`Raspberry Pi Zero 2 WH` connected via I2C Bus 1 (pins 3/5) + 5.0V 8A UBEC + `WAGO 221-412` to:
  - `PCA9685 @0x40` 16-Channel 12-Bit 50 Hz PWM Driver (`PRESCALE = 121`, `500..2500 us`):
      * `CH 0..3`:  Left Leg  (`4x MG92B`: `left_hip_roll`, `left_hip_pitch`, `left_knee`, `left_ankle`)
      * `CH 4..7`:  Right Leg (`4x MG92B`: `right_hip_roll`, `right_hip_pitch`, `right_knee`, `right_ankle`)
      * `CH 8..10`: Neck      (`3x MG90S`: `neck_yaw`, `neck_pitch`, `head_roll`)
      * `CH 11..12`: Wings    (`2x MG90S`: `wing_left_pitch`, `wing_right_pitch`)
      * `CH 13`:    Tail      (`1x MG90S`: `tail_pitch`)
      * `CH 14`:    SK16 Iris (`1x GH-S37D`, `900..2100 us` physical 10-blade metal shutter!)
  - `MPU6050 @0x68` 6-Axis IMU + 50 Hz Mahony Complementary Quaternion Filter
      -> Provides `(proj_g, gyro_b)` for genuine IMU-only + prev-command ONNX policies
         (ZERO fake encoder assumptions on cheap open-loop PWM servos!)
      -> Automatic Fall-Detector (`tilt > 48 deg` for `250 ms` -> `standup` -> recovers `< 15 deg`)
  - `VL53L0X @0x29` I2C ToF Distance Sensor
      -> Desk-Cliff Emergency Walk-Inhibit Brake (`vx <= 0.0` when desk edge drops off!)
  - `GPIO26` pre-wired 3mm Emerald status LED heartbeat

Beginner Zero-Solder CLI Modes:
  python3 deploy_v6_pca9685.py --center-servos
  python3 deploy_v6_pca9685.py --test-channel 0
  python3 deploy_v6_pca9685.py --check-wiring
  python3 deploy_v6_pca9685.py --self-test
  python3 deploy_v6_pca9685.py --loopback-test
  python3 deploy_v6_pca9685.py --i2c-bus 1 --app bundle_v6/kkachi_v6.app
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import pathlib
import shutil
import signal
import struct
import sys
import tempfile
import time
import zipfile
from dataclasses import dataclass, field
from typing import Any, Callable, Protocol

import numpy as np
import onnxruntime as ort

try:
    import tomllib  # Python 3.11+ stdlib
except ImportError:  # pragma: no cover
    tomllib = None  # type: ignore[assignment]

V6_DIR = pathlib.Path(__file__).resolve().parent
if str(V6_DIR) not in sys.path:
    sys.path.insert(0, str(V6_DIR))

from eye_ai_v6 import EyeTelemetry, UnstillOpticalEyeEngineV6, apply_cliff_walk_inhibit
from standup_v62 import side_fall_direction, side_roll_targets
from safety_v61 import (
    PosePairLimiterV62,
    collision_safe_lo_hi,
    DEFAULT_CALIBRATION_PATH,
    EXPECTED_MOTION_KO,
    MIRROR_SIGN_FROM_CAD_V61,
    PARK_DELTA_V61,
    I2CFault,
    RetryingI2CBus,
    ServoCalibration,
    VL53L0XFullDriver,
    measure_pwm_period_us_gpio,
    osc_hz_from_measured_period,
)

# ======================================================================================
# 1. Hardware Constants, Exact I2C Register Maps & 15-Channel Wiring Table
# ======================================================================================

I2C_ADDR_PCA9685 = 0x40
I2C_ADDR_MPU6050 = 0x68
I2C_ADDR_VL53L0X = 0x29
GPIO_PIN_EMERALD_LED = 26  # BCM GPIO26 (Physical Pin 37)

# PCA9685 12-Bit PWM Controller Registers (NXP Datasheet)
PCA9685_MODE1 = 0x00
PCA9685_MODE2 = 0x01
PCA9685_LED0_ON_L = 0x06
PCA9685_ALL_LED_ON_L = 0xFA
PCA9685_ALL_LED_ON_H = 0xFB
PCA9685_ALL_LED_OFF_L = 0xFC
PCA9685_ALL_LED_OFF_H = 0xFD
PCA9685_PRESCALE = 0xFE

PCA9685_MODE1_SLEEP = 0x10
PCA9685_MODE1_AI = 0x20
PCA9685_MODE1_RESTART = 0x80
PCA9685_MODE2_OUTDRV = 0x04
PCA9685_FULL_OFF_BIT = 0x10

PCA9685_OSC_HZ = 25_000_000.0
PCA9685_PWM_HZ = 50.0
PCA9685_PRESCALE_50HZ = 121  # round(25_000_000 / (4096 * 50)) - 1 == 121
PCA9685_PERIOD_US = 20_000.0

SERVO_MIN_US = 500.0
SERVO_CENTER_US = 1500.0
SERVO_MAX_US = 2500.0
SERVO_US_PER_RAD = 2000.0 / math.pi  # 180 deg (pi rad) across 500..2500 us

IRIS_CHANNEL = 14
IRIS_MIN_US = 900.0
IRIS_CENTER_US = 1500.0
IRIS_MAX_US = 2100.0

# MPU6050 6-Axis IMU Registers (InvenSense Register Map)
MPU6050_SMPLRT_DIV = 0x19
MPU6050_CONFIG = 0x1A
MPU6050_GYRO_CONFIG = 0x1B
MPU6050_ACCEL_CONFIG = 0x1C
MPU6050_ACCEL_XOUT_H = 0x3B
MPU6050_PWR_MGMT_1 = 0x6B
MPU6050_WHO_AM_I = 0x75
MPU6050_WHO_AM_I_EXPECTED = 0x68
MPU6050_ACCEL_LSB_PER_G = 8192.0      # ±4g full scale (ACCEL_CONFIG = 0x08)
MPU6050_GYRO_LSB_PER_DPS = 65.5       # ±500 deg/s full scale (GYRO_CONFIG = 0x08)

# VL53L0X Single-Zone I2C ToF Registers (ST Datasheet)
VL53L0X_REG_SYSRANGE_START = 0x00
VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR = 0x0B
VL53L0X_REG_RESULT_INTERRUPT_STATUS = 0x13
VL53L0X_REG_RESULT_RANGE_STATUS = 0x14
VL53L0X_REG_IDENTIFICATION_MODEL_ID = 0xC0
VL53L0X_MODEL_ID_EXPECTED = 0xEE

# Automatic IMU Fall-Detector & Self-Righting Supervisor Thresholds
FALL_TILT_TRIGGER_DEG = 48.0   # > 48 deg sustained for >= 250 ms triggers "standup"
FALL_TRIGGER_HOLD_S = 0.250
RECOVERY_UPRIGHT_DEG = 15.0    # < 15 deg returns from "standup" to "locomotion"

# IMU-Only + Prev-Command Observation Geometry (`4 * (3 + 3 + 14 + 14) + 8 = 144`)
OBS_DIM_DEFAULT = 144
ACT_DIM_DEFAULT = 14
HIST_LEN = 4
HIST_STRIDE = 2
RING_CAP = HIST_STRIDE * (HIST_LEN - 1) + 1  # 7 frames -> indices [0, 2, 4, 6]

ACTUATED_JOINTS_V6: list[str] = [
    "left_hip_roll",     # CH 0  (MG92B)
    "left_hip_pitch",    # CH 1  (MG92B)
    "left_knee",         # CH 2  (MG92B)
    "left_ankle",        # CH 3  (MG92B)
    "right_hip_roll",    # CH 4  (MG92B)
    "right_hip_pitch",   # CH 5  (MG92B)
    "right_knee",        # CH 6  (MG92B)
    "right_ankle",       # CH 7  (MG92B)
    "neck_yaw",          # CH 8  (MG90S)
    "neck_pitch",        # CH 9  (MG90S)
    "head_roll",         # CH 10 (MG90S)
    "wing_left_pitch",   # CH 11 (MG90S)
    "wing_right_pitch",  # CH 12 (MG90S)
    "tail_pitch",        # CH 13 (MG90S)
]

CHANNEL_TABLE_V6: list[dict[str, Any]] = [
    {"ch": 0,  "joint": "left_hip_roll",    "servo": "MG92B (0.30 N·m)", "group": "Left Leg",  "min_us": 500, "max_us": 2500},
    {"ch": 1,  "joint": "left_hip_pitch",   "servo": "MG92B (0.30 N·m)", "group": "Left Leg",  "min_us": 500, "max_us": 2500},
    {"ch": 2,  "joint": "left_knee",        "servo": "MG92B (0.30 N·m)", "group": "Left Leg",  "min_us": 500, "max_us": 2500},
    {"ch": 3,  "joint": "left_ankle",       "servo": "MG92B (0.30 N·m)", "group": "Left Leg",  "min_us": 500, "max_us": 2500},
    {"ch": 4,  "joint": "right_hip_roll",   "servo": "MG92B (0.30 N·m)", "group": "Right Leg", "min_us": 500, "max_us": 2500},
    {"ch": 5,  "joint": "right_hip_pitch",  "servo": "MG92B (0.30 N·m)", "group": "Right Leg", "min_us": 500, "max_us": 2500},
    {"ch": 6,  "joint": "right_knee",       "servo": "MG92B (0.30 N·m)", "group": "Right Leg", "min_us": 500, "max_us": 2500},
    {"ch": 7,  "joint": "right_ankle",      "servo": "MG92B (0.30 N·m)", "group": "Right Leg", "min_us": 500, "max_us": 2500},
    {"ch": 8,  "joint": "neck_yaw",         "servo": "MG90S (0.19 N·m)", "group": "Neck",      "min_us": 500, "max_us": 2500},
    {"ch": 9,  "joint": "neck_pitch",       "servo": "MG90S (0.19 N·m)", "group": "Neck",      "min_us": 500, "max_us": 2500},
    {"ch": 10, "joint": "head_roll",        "servo": "MG90S (0.19 N·m)", "group": "Neck",      "min_us": 500, "max_us": 2500},
    {"ch": 11, "joint": "wing_left_pitch",  "servo": "MG90S (0.19 N·m)", "group": "Wing L",    "min_us": 500, "max_us": 2500},
    {"ch": 12, "joint": "wing_right_pitch", "servo": "MG90S (0.19 N·m)", "group": "Wing R",    "min_us": 500, "max_us": 2500},
    {"ch": 13, "joint": "tail_pitch",       "servo": "MG90S (0.19 N·m)", "group": "Tail",      "min_us": 500, "max_us": 2500},
    {"ch": 14, "joint": "sk16_iris",        "servo": "GH-S37D (3.7g)",   "group": "Optics",    "min_us": 900, "max_us": 2100},
]

DEFAULT_HOME_V6 = np.array([
    0.00, 0.00, 0.00, 0.00,   # CH 0..3  Left leg
    0.00, 0.00, 0.00, 0.00,   # CH 4..7  Right leg
    0.00, 0.04, 0.00,         # CH 8..10 Neck (yaw, pitch, head_roll)
    2.25, 2.25,               # CH 11..12 Swept-back teardrop winglets flush against pebble
    0.00,                     # CH 13 Tail pitch
], dtype=np.float64)

DEFAULT_ACTION_SCALE_V6 = np.array([
    0.45, 0.85, 1.05, 0.85,   # Left leg
    0.45, 0.85, 1.05, 0.85,   # Right leg
    0.95, 0.65, 0.50,         # Neck
    2.35, 2.35,               # Wings
    0.85,                     # Tail
], dtype=np.float64)

# Mechanical midpoint (1500 us) in MJCF radians: wings are mounted centered at +1.10 rad so
# [0.00 .. +2.25 rad] fits comfortably inside [800 .. 2230 us] without hitting 180-deg servo stops!
DEFAULT_SERVO_NEUTRAL_RAD_V6 = np.array([
    0.00, 0.00, 0.00, 0.00,
    0.00, 0.00, 0.00, 0.00,
    0.00, 0.00, 0.00,
    1.10, 1.10,
    0.00,
], dtype=np.float64)

# v6.1: 좌우 거울 배치 서보의 상대 회전 방향(설계 축 방향에서 도출). 절대 방향은 실물에서 확인 후
# `servo_calibration.json`에 저장한다(`--set-sign`). 런타임은 보정 파일 값을 우선한다.
DEFAULT_SERVO_SIGN_V6 = np.asarray(MIRROR_SIGN_FROM_CAD_V61, dtype=np.float64)

# v6.1 안전장치 상수
SOFT_START_STAGGER_S = 0.12      # 채널마다 0.12 s 간격으로 하나씩 켜서 동시 기동 전류를 줄임
SOFT_START_HOLD_S = 1.5          # 모두 켠 뒤 1.5 s 대기
PARK_RAMP_S = 1.0                # 안전 정지 시 앉는 자세로 1 s 동안 천천히 이동
STANDUP_MAX_ATTEMPTS = 2         # 일어서기 2회 실패하면 모든 서보 힘을 끔
STANDUP_SETTLE_TICKS = 50        # 일어서기 동작이 끝난 뒤 1 s 동안 똑바로 서지 못하면 실패
GYRO_BIAS_SAMPLES = 100          # 시작 시 2 s 동안 가만히 두고 자이로 영점 평균


# ======================================================================================
# 2. Quaternion Math, Mahony Filter & IMU-Only 144D Observation Builder (ZERO Encoders!)
# ======================================================================================

def quat_rot_inv(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Rotate world-frame vector `v` into body local frame using unit quaternion `q = [w, x, y, z]`."""
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    qv = np.array([x, y, z], dtype=np.float64)
    t = 2.0 * np.cross(qv, v)
    return v - w * t + np.cross(qv, t)


def tilt_deg_from_proj_g(proj_g: np.ndarray) -> float:
    """Body tilt from vertical (deg) computed purely from projected gravity unit vector."""
    n = float(np.linalg.norm(proj_g))
    if n < 1e-8:
        return 0.0
    gz = float(-proj_g[2]) / n
    return math.degrees(math.acos(max(-1.0, min(1.0, gz))))


def tilt_deg_from_quat(q: np.ndarray) -> float:
    pg = quat_rot_inv(q, np.array([0.0, 0.0, -1.0], dtype=np.float64))
    return tilt_deg_from_proj_g(pg)


class MahonyAHRSFilter:
    """50 Hz Mahony Complementary Filter fusing MPU6050 accelerometer + gyroscope -> (quat, proj_g)."""

    def __init__(self, kp: float = 2.4, ki: float = 0.04) -> None:
        self.kp = float(kp)
        self.ki = float(ki)
        self.q = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self.e_int = np.zeros(3, dtype=np.float64)

    def reset(self, quat_wxyz: np.ndarray | None = None) -> None:
        if quat_wxyz is None:
            self.q = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        else:
            q = np.asarray(quat_wxyz, dtype=np.float64).copy()
            n = float(np.linalg.norm(q))
            self.q = q / n if n > 1e-8 else np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self.e_int[:] = 0.0

    def update(self, accel_g: np.ndarray, gyro_rads: np.ndarray, dt: float) -> tuple[np.ndarray, np.ndarray]:
        """Update quaternion with 3-axis accel (in g, upright=[0,0,+1]) and gyro (rad/s)."""
        ax, ay, az = float(accel_g[0]), float(accel_g[1]), float(accel_g[2])
        a_norm = math.sqrt(ax * ax + ay * ay + az * az)
        omega = np.asarray(gyro_rads, dtype=np.float64).copy()

        if a_norm > 0.15:
            # Proper acceleration at rest points UP (+z), opposite to gravity vector `proj_g` (-z)
            g_meas = np.array([-ax / a_norm, -ay / a_norm, -az / a_norm], dtype=np.float64)
            g_est = quat_rot_inv(self.q, np.array([0.0, 0.0, -1.0], dtype=np.float64))
            err = np.cross(g_meas, g_est)
            self.e_int += err * dt
            omega = omega + self.kp * err + self.ki * self.e_int

        w, x, y, z = float(self.q[0]), float(self.q[1]), float(self.q[2]), float(self.q[3])
        ox, oy, oz = float(omega[0]), float(omega[1]), float(omega[2])
        dq = 0.5 * np.array([
            -x * ox - y * oy - z * oz,
            +w * ox + y * oz - z * oy,
            +w * oy - x * oz + z * ox,
            +w * oz + x * oy - y * ox,
        ], dtype=np.float64)
        self.q = self.q + dq * dt
        n = float(np.linalg.norm(self.q))
        if n > 1e-12:
            self.q /= n
        else:
            self.q = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)

        proj_g = quat_rot_inv(self.q, np.array([0.0, 0.0, -1.0], dtype=np.float64))
        return self.q.copy(), proj_g


class StridedObsBuilder144:
    """
    Honest Open-Loop PWM + MPU6050 IMU-ONLY 144D Observation Builder (`ACT_DIM = 14`).
    ZERO motor encoders, ZERO joint velocity sensors, ZERO torque sensors!
    Per-frame feature vector (34D):
      - `proj_g` (3):         MPU6050 projected gravity unit vector in body frame
      - `gyro_b * 0.25` (3):  MPU6050 scaled body angular velocity
      - `prev_q_cmd_rel` (14): Previously commanded target relative to home pose (known by Pi Zero!)
      - `prev_act` (14):      Previous normalized policy action (known by Pi Zero!)
    Strided ring buffer (`HIST_LEN = 4`, `HIST_STRIDE = 2`, indices `[0, 2, 4, 6]`): `4 * 34 = 136`
    Plus `cmd8` (8): `[vx, vy, vyaw, sin(phase), cos(phase), aux, hug, prog]` -> **Total = 144D**.
    """

    def __init__(
        self,
        home_pose: np.ndarray | None = None,
        act_dim: int = ACT_DIM_DEFAULT,
    ) -> None:
        self.act_dim = int(act_dim)
        self.home_pose = (
            DEFAULT_HOME_V6.copy()
            if home_pose is None
            else np.asarray(home_pose, dtype=np.float64).copy()
        )
        self.frame_ring: list[np.ndarray] = []

    def reset(
        self,
        init_proj_g: np.ndarray | None = None,
        init_q_cmd: np.ndarray | None = None,
    ) -> None:
        pg0 = (
            np.array([0.0, 0.0, -1.0], dtype=np.float64)
            if init_proj_g is None
            else np.asarray(init_proj_g, dtype=np.float64).copy()
        )
        q_rel0 = (
            np.zeros(self.act_dim, dtype=np.float64)
            if init_q_cmd is None
            else (np.asarray(init_q_cmd, dtype=np.float64) - self.home_pose)
        )
        z_gyro = np.zeros(3, dtype=np.float64)
        z_act = np.zeros(self.act_dim, dtype=np.float64)
        f0 = np.concatenate([pg0, z_gyro, q_rel0, z_act])
        self.frame_ring = [f0.copy() for _ in range(RING_CAP)]

    def push_and_build(
        self,
        proj_g: np.ndarray,
        gyro_b: np.ndarray,
        prev_q_cmd: np.ndarray,
        prev_act: np.ndarray,
        cmd8: np.ndarray,
    ) -> np.ndarray:
        if not self.frame_ring:
            self.reset(init_proj_g=proj_g, init_q_cmd=prev_q_cmd)
        frame = np.concatenate([
            np.asarray(proj_g, dtype=np.float64),
            np.asarray(gyro_b, dtype=np.float64) * 0.25,
            np.asarray(prev_q_cmd, dtype=np.float64) - self.home_pose,
            np.asarray(prev_act, dtype=np.float64),
        ])
        self.frame_ring.pop(0)
        self.frame_ring.append(frame)

        idxs = (0, 2, 4, 6)
        hist = np.concatenate([self.frame_ring[i] for i in idxs])  # 4 * 34 = 136
        obs = np.concatenate([hist, np.asarray(cmd8, dtype=np.float64)]).astype(np.float32)
        if obs.shape != (OBS_DIM_DEFAULT,):
            raise ValueError(f"Expected obs shape ({OBS_DIM_DEFAULT},), got {obs.shape}")
        return obs


# ======================================================================================
# 3. `.app` Policy Bundle Loader & Cross-Host Parity Gate (`max_obs_diff == 0.0`)
# ======================================================================================

def _parse_controller_toml_text(text: str) -> dict[str, Any]:
    if tomllib is not None:
        return tomllib.loads(text)
    out: dict[str, Any] = {}
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].strip()
        if "=" not in line:
            continue
        k, v = [p.strip() for p in line.split("=", 1)]
        try:
            out[k] = json.loads(v)
        except json.JSONDecodeError:
            out[k] = v.strip('"')
    return out


def verify_and_load_app(app_path: pathlib.Path) -> tuple[dict[str, ort.InferenceSession], dict[str, Any]]:
    """
    Unpacks `kkachi_v6.app`, loads `kkachi_v6.controller.toml` & `manifest.json`, verifies SHA-256
    digests of all 8 ONNX policies, and replays `reference.json` through `StridedObsBuilder144`
    (`max_obs_diff < 1e-5`, `max_target_diff < 1e-5`) BEFORE enabling PCA9685 servo PWM!
    """
    app_path = pathlib.Path(app_path)
    if not app_path.exists():
        raise FileNotFoundError(f"KKACHI v6 .app policy bundle not found: {app_path}")

    tmp = pathlib.Path(tempfile.mkdtemp(prefix="kkachi_v6_app_"))
    try:
        with zipfile.ZipFile(app_path, "r") as zf:
            zf.extractall(tmp)

        manifest = json.loads((tmp / "manifest.json").read_text(encoding="utf-8"))
        ref = json.loads((tmp / "reference.json").read_text(encoding="utf-8"))

        toml_cfg: dict[str, Any] = {}
        toml_path = tmp / "kkachi_v6.controller.toml"
        if not toml_path.exists():
            cands = sorted(tmp.glob("*.controller.toml"))
            if cands:
                toml_path = cands[0]
        if toml_path.exists():
            toml_cfg = _parse_controller_toml_text(toml_path.read_text(encoding="utf-8"))

        home_pose_rad = np.asarray(
            toml_cfg.get("home_pose_rad", manifest.get("home_pose_rad", DEFAULT_HOME_V6.tolist())),
            dtype=np.float64,
        )
        action_scale_rad = np.asarray(
            toml_cfg.get("action_scale_rad", manifest.get("action_scale_rad", DEFAULT_ACTION_SCALE_V6.tolist())),
            dtype=np.float64,
        )
        servo_neutral_rad = np.asarray(
            toml_cfg.get("servo_neutral_rad", manifest.get("servo_neutral_rad", DEFAULT_SERVO_NEUTRAL_RAD_V6.tolist())),
            dtype=np.float64,
        )
        servo_sign = np.asarray(
            toml_cfg.get("servo_sign", manifest.get("servo_sign", DEFAULT_SERVO_SIGN_V6.tolist())),
            dtype=np.float64,
        )
        joints = list(toml_cfg.get("joints", manifest.get("joints", ACTUATED_JOINTS_V6)))
        control_hz = int(toml_cfg.get("control_hz", manifest.get("control_hz", 50)))
        obs_dim = int(toml_cfg.get("obs_dim", manifest.get("obs_dim", OBS_DIM_DEFAULT)))
        act_dim = int(toml_cfg.get("act_dim", manifest.get("act_dim", ACT_DIM_DEFAULT)))
        config_source = toml_path.name if toml_cfg else "manifest.json"

        sessions: dict[str, ort.InferenceSession] = {}
        warmup_obs = np.zeros((1, obs_dim), dtype=np.float32)
        for sk, pol_meta in manifest["policies"].items():
            onnx_file = tmp / "policies" / f"{sk}.onnx"
            if isinstance(pol_meta, dict) and "sha256" in pol_meta:
                digest = hashlib.sha256(onnx_file.read_bytes()).hexdigest()
                if digest != pol_meta["sha256"]:
                    raise RuntimeError(f"ONNX SHA-256 mismatch on {sk}.onnx: {digest} != {pol_meta['sha256']}")
            sess = ort.InferenceSession(str(onnx_file), providers=["CPUExecutionProvider"])
            sess.run(["actions"], {"obs": warmup_obs})
            sessions[sk] = sess

        # Mandatory pre-PWM IMU-only cross-host parity gate (`max_obs_diff == 0.0`)
        builder = StridedObsBuilder144(home_pose=home_pose_rad, act_dim=act_dim)
        frames = ref["frames"]
        builder.reset(
            init_proj_g=np.asarray(frames[0]["in_proj_g"], dtype=np.float64),
            init_q_cmd=home_pose_rad,
        )
        prev_q_cmd = home_pose_rad.copy()
        prev_act = np.zeros(act_dim, dtype=np.float64)
        max_obs_d = 0.0
        max_tgt_d = 0.0
        for fr in frames:
            obs = builder.push_and_build(
                np.asarray(fr["in_proj_g"], dtype=np.float64),
                np.asarray(fr["in_gyro_b"], dtype=np.float64),
                prev_q_cmd,
                prev_act,
                np.asarray(fr["in_cmd8"], dtype=np.float64),
            )
            if obs.shape != (obs_dim,):
                raise RuntimeError(f"Unexpected obs shape {obs.shape}, expected ({obs_dim},)")
            act = sessions[fr["skill"]].run(["actions"], {"obs": obs[None, :]})[0][0]
            tgt = home_pose_rad + act.astype(np.float64) * action_scale_rad
            max_obs_d = max(max_obs_d, float(np.max(np.abs(obs - np.asarray(fr["expected_obs"], dtype=np.float32)))))
            max_tgt_d = max(max_tgt_d, float(np.max(np.abs(tgt - np.asarray(fr["expected_q_target"], dtype=np.float64)))))
            prev_q_cmd = tgt
            prev_act = act.astype(np.float64)

        if max_obs_d > 1e-5 or max_tgt_d > 1e-5:
            raise RuntimeError(f"Refusing to enable PCA9685 PWM: parity drift ({max_obs_d}, {max_tgt_d})")

        bundle_info: dict[str, Any] = {
            "max_obs_diff": max_obs_d,
            "max_target_diff": max_tgt_d,
            "skills": list(sessions.keys()),
            "control_hz": control_hz,
            "obs_dim": obs_dim,
            "act_dim": act_dim,
            "joints": joints,
            "home_pose_rad": home_pose_rad.tolist(),
            "action_scale_rad": action_scale_rad.tolist(),
            "servo_neutral_rad": servo_neutral_rad.tolist(),
            "servo_sign": servo_sign.tolist(),
            "config_source": config_source,
        }
        return sessions, bundle_info
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


# ======================================================================================
# 4. I2C Bus Abstraction (`SMBusI2CAdapter` + Byte-Accurate `VirtualI2CBus` Emulator)
# ======================================================================================

class I2CBusInterface(Protocol):
    is_virtual: bool
    def probe(self, addr: int) -> bool: ...
    def read_byte_data(self, addr: int, reg: int) -> int: ...
    def write_byte_data(self, addr: int, reg: int, val: int) -> None: ...
    def read_i2c_block_data(self, addr: int, reg: int, length: int) -> list[int]: ...
    def write_i2c_block_data(self, addr: int, reg: int, data: list[int]) -> None: ...
    def close(self) -> None: ...


class SMBusI2CAdapter:
    """Real Linux `/dev/i2c-<bus>` hardware adapter via `smbus2` (or `smbus`)."""

    is_virtual = False

    def __init__(self, bus_num: int = 1) -> None:
        self.bus_num = int(bus_num)
        dev_path = f"/dev/i2c-{self.bus_num}"
        if not os.path.exists(dev_path):
            raise FileNotFoundError(
                f"I2C device {dev_path} not found. Enable I2C (`sudo raspi-config` -> Interface Options -> I2C) "
                "or run `--self-test` / `--loopback-test` on a desktop host."
            )
        try:
            import smbus2  # type: ignore
            self._bus = smbus2.SMBus(self.bus_num)
        except ImportError:
            import smbus  # type: ignore
            self._bus = smbus.SMBus(self.bus_num)

    def probe(self, addr: int) -> bool:
        try:
            self._bus.read_byte(addr)
            return True
        except OSError:
            try:
                self._bus.write_quick(addr)
                return True
            except OSError:
                return False

    def read_byte_data(self, addr: int, reg: int) -> int:
        return int(self._bus.read_byte_data(addr, reg)) & 0xFF

    def write_byte_data(self, addr: int, reg: int, val: int) -> None:
        self._bus.write_byte_data(addr, reg, int(val) & 0xFF)

    def read_i2c_block_data(self, addr: int, reg: int, length: int) -> list[int]:
        return [int(b) & 0xFF for b in self._bus.read_i2c_block_data(addr, reg, length)]

    def write_i2c_block_data(self, addr: int, reg: int, data: list[int]) -> None:
        self._bus.write_i2c_block_data(addr, reg, [int(b) & 0xFF for b in data])

    def close(self) -> None:
        try:
            self._bus.close()
        except Exception:
            pass


class VirtualPCA9685Device:
    """Byte-accurate NXP PCA9685 16-channel 12-bit PWM register emulator @0x40."""

    def __init__(self) -> None:
        self.regs = bytearray(256)
        self.regs[PCA9685_MODE1] = 0x11   # Power-on default: SLEEP=1, ALLCALL=1
        self.regs[PCA9685_MODE2] = 0x04   # OUTDRV=1
        self.regs[PCA9685_PRESCALE] = 30  # Power-on default ~200 Hz
        self.register_errors = 0
        self.channel_write_count = 0
        self.channel_pulses_us: list[float] = [0.0] * 16
        self.channel_full_off: list[bool] = [True] * 16

    def read_byte(self, reg: int) -> int:
        return int(self.regs[reg & 0xFF])

    def write_byte(self, reg: int, val: int) -> None:
        r = reg & 0xFF
        v = val & 0xFF
        if r == PCA9685_PRESCALE:
            if not (self.regs[PCA9685_MODE1] & PCA9685_MODE1_SLEEP):
                # NXP hardware ignores PRESCALE writes unless SLEEP=1!
                self.register_errors += 1
                return
            self.regs[r] = max(3, v)
            return
        if r == PCA9685_MODE1:
            # Writing RESTART=1 clears RESTART bit internally once oscillator wakes
            if v & PCA9685_MODE1_RESTART:
                v = v & ~PCA9685_MODE1_RESTART
            self.regs[r] = v
            return
        self.regs[r] = v
        self._sync_channel_shadow(r)

    def read_block(self, reg: int, length: int) -> list[int]:
        ai = bool(self.regs[PCA9685_MODE1] & PCA9685_MODE1_AI)
        return [int(self.regs[(reg + (i if ai else 0)) & 0xFF]) for i in range(length)]

    def write_block(self, reg: int, data: list[int]) -> None:
        if len(data) > 1 and not (self.regs[PCA9685_MODE1] & PCA9685_MODE1_AI):
            self.register_errors += 1
        for i, b in enumerate(data):
            self.write_byte((reg + i) & 0xFF, b)

    def _sync_channel_shadow(self, r: int) -> None:
        if r == PCA9685_ALL_LED_OFF_H:
            off_flag = bool(self.regs[PCA9685_ALL_LED_OFF_H] & PCA9685_FULL_OFF_BIT)
            for ch in range(16):
                base = PCA9685_LED0_ON_L + 4 * ch
                self.regs[base : base + 4] = self.regs[PCA9685_ALL_LED_ON_L : PCA9685_ALL_LED_OFF_H + 1]
                self.channel_full_off[ch] = off_flag
                if off_flag:
                    self.channel_pulses_us[ch] = 0.0
            return
        if PCA9685_LED0_ON_L <= r < PCA9685_LED0_ON_L + 64:
            ch = (r - PCA9685_LED0_ON_L) // 4
            if (r - PCA9685_LED0_ON_L) % 4 == 3:
                base = PCA9685_LED0_ON_L + 4 * ch
                on_cnt = self.regs[base] | ((self.regs[base + 1] & 0x0F) << 8)
                off_cnt = self.regs[base + 2] | ((self.regs[base + 3] & 0x0F) << 8)
                full_off = bool(self.regs[base + 3] & PCA9685_FULL_OFF_BIT)
                self.channel_full_off[ch] = full_off
                if full_off:
                    self.channel_pulses_us[ch] = 0.0
                else:
                    ticks = (off_cnt - on_cnt) & 0x0FFF
                    freq_hz = PCA9685_OSC_HZ / (4096.0 * (self.regs[PCA9685_PRESCALE] + 1.0))
                    period_us = 1_000_000.0 / freq_hz
                    self.channel_pulses_us[ch] = ticks * period_us / 4096.0
                self.channel_write_count += 1

    @property
    def pwm_freq_hz(self) -> float:
        return PCA9685_OSC_HZ / (4096.0 * (self.regs[PCA9685_PRESCALE] + 1.0))

    @property
    def all_outputs_disabled(self) -> bool:
        return all(self.channel_full_off[ch] for ch in range(15))


class VirtualMPU6050Device:
    """Byte-accurate InvenSense MPU6050 6-axis IMU register emulator @0x68."""

    def __init__(self) -> None:
        self.regs = bytearray(256)
        self.regs[MPU6050_PWR_MGMT_1] = 0x40  # Power-on default: SLEEP=1
        self.regs[MPU6050_WHO_AM_I] = MPU6050_WHO_AM_I_EXPECTED
        self.register_errors = 0
        self.read_count = 0
        self.quat = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self.gyro_b = np.zeros(3, dtype=np.float64)
        self.temp_c = 29.5
        self._pack_sensor_regs()

    def set_motion_state(self, quat_wxyz: np.ndarray, gyro_b: np.ndarray) -> None:
        q = np.asarray(quat_wxyz, dtype=np.float64)
        self.quat = q / max(1e-12, float(np.linalg.norm(q)))
        self.gyro_b = np.asarray(gyro_b, dtype=np.float64).copy()
        self._pack_sensor_regs()

    def _pack_sensor_regs(self) -> None:
        # Proper acceleration in g when upright is [0, 0, +1] = -proj_g
        accel_g = -quat_rot_inv(self.quat, np.array([0.0, 0.0, -1.0], dtype=np.float64))
        gyro_dps = np.degrees(self.gyro_b)
        raw_vals = [
            int(np.clip(round(accel_g[0] * MPU6050_ACCEL_LSB_PER_G), -32768, 32767)),
            int(np.clip(round(accel_g[1] * MPU6050_ACCEL_LSB_PER_G), -32768, 32767)),
            int(np.clip(round(accel_g[2] * MPU6050_ACCEL_LSB_PER_G), -32768, 32767)),
            int(np.clip(round((self.temp_c - 36.53) * 340.0), -32768, 32767)),
            int(np.clip(round(gyro_dps[0] * MPU6050_GYRO_LSB_PER_DPS), -32768, 32767)),
            int(np.clip(round(gyro_dps[1] * MPU6050_GYRO_LSB_PER_DPS), -32768, 32767)),
            int(np.clip(round(gyro_dps[2] * MPU6050_GYRO_LSB_PER_DPS), -32768, 32767)),
        ]
        packed = struct.pack(">hhhhhhh", *raw_vals)
        self.regs[MPU6050_ACCEL_XOUT_H : MPU6050_ACCEL_XOUT_H + 14] = packed

    def read_byte(self, reg: int) -> int:
        return int(self.regs[reg & 0xFF])

    def write_byte(self, reg: int, val: int) -> None:
        self.regs[reg & 0xFF] = val & 0xFF

    def read_block(self, reg: int, length: int) -> list[int]:
        if reg == MPU6050_ACCEL_XOUT_H:
            if self.regs[MPU6050_PWR_MGMT_1] & 0x40:
                self.register_errors += 1
            self.read_count += 1
        return [int(self.regs[(reg + i) & 0xFF]) for i in range(length)]

    def write_block(self, reg: int, data: list[int]) -> None:
        for i, b in enumerate(data):
            self.write_byte((reg + i) & 0xFF, b)


class VirtualVL53L0XDevice:
    """Byte-accurate ST VL53L0X single-zone ToF register emulator @0x29."""

    def __init__(self, initial_mm: int = 255) -> None:
        self.regs = bytearray(256)
        self.regs[VL53L0X_REG_IDENTIFICATION_MODEL_ID] = VL53L0X_MODEL_ID_EXPECTED
        self.regs[VL53L0X_REG_RESULT_INTERRUPT_STATUS] = 0x04  # New sample ready
        self.register_errors = 0
        self.read_count = 0
        self.set_range_mm(initial_mm)

    def set_range_mm(self, mm: int) -> None:
        mm_c = max(0, min(8190, int(mm)))
        self.regs[VL53L0X_REG_RESULT_RANGE_STATUS] = 0x58  # Valid range status
        self.regs[VL53L0X_REG_RESULT_RANGE_STATUS + 10] = (mm_c >> 8) & 0xFF
        self.regs[VL53L0X_REG_RESULT_RANGE_STATUS + 11] = mm_c & 0xFF

    def read_byte(self, reg: int) -> int:
        return int(self.regs[reg & 0xFF])

    def write_byte(self, reg: int, val: int) -> None:
        r = reg & 0xFF
        if r in (0x00, 0x80, 0xFF, 0x91, 0x92, 0xB0, 0xB1, 0xB2, 0xB3, 0xB4, 0xB5) and r != VL53L0X_REG_SYSRANGE_START:
            self.paged_writes = getattr(self, "paged_writes", 0) + 1  # page/control registers: not modelled
            if r in (0xB0, 0xB1, 0xB2, 0xB3, 0xB4, 0xB5):
                self.regs[r] = val & 0xFF
            return
        if r == VL53L0X_REG_SYSRANGE_START:
            self.sysrange_writes = getattr(self, "sysrange_writes", 0) + 1
            if val & 0x03:
                self.regs[VL53L0X_REG_RESULT_INTERRUPT_STATUS] = 0x07
            return
        if r == VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR:
            return  # keep "sample ready" so the emulator always serves the latest range
        self.regs[r] = val & 0xFF

    def read_byte(self, reg: int) -> int:
        r = reg & 0xFF
        if r == 0x83:
            return 0x01  # SPAD info ready
        if r == 0x92:
            return 0x08  # 8 reference SPADs, non-aperture
        if r == 0x91:
            return 0x3C  # stop variable
        return int(self.regs[r])

    def read_block(self, reg: int, length: int) -> list[int]:
        r = reg & 0xFF
        if r in (VL53L0X_REG_RESULT_RANGE_STATUS, VL53L0X_REG_RESULT_RANGE_STATUS + 10):
            self.read_count += 1
        if r == 0xB0 and not getattr(self, "_spad_seeded", False):
            self._spad_seeded = True
            for i in range(6):
                self.regs[0xB0 + i] = 0xFF
        return [int(self.regs[(r + i) & 0xFF]) for i in range(length)]

    def write_block(self, reg: int, data: list[int]) -> None:
        for i, b in enumerate(data):
            self.write_byte((reg + i) & 0xFF, b)


class VirtualI2CBus:
    """Full in-memory I2C Bus 1 emulator hosting PCA9685 @0x40, MPU6050 @0x68, VL53L0X @0x29."""

    is_virtual = True

    def __init__(self) -> None:
        self.pca9685 = VirtualPCA9685Device()
        self.mpu6050 = VirtualMPU6050Device()
        self.vl53l0x = VirtualVL53L0XDevice(initial_mm=255)
        self.devices: dict[int, Any] = {
            I2C_ADDR_PCA9685: self.pca9685,
            I2C_ADDR_MPU6050: self.mpu6050,
            I2C_ADDR_VL53L0X: self.vl53l0x,
        }
        self.i2c_errors = 0
        self.transactions = 0

    def _dev(self, addr: int) -> Any:
        if addr not in self.devices:
            self.i2c_errors += 1
            raise OSError(f"Virtual I2C NACK at 0x{addr:02X}")
        self.transactions += 1
        return self.devices[addr]

    def probe(self, addr: int) -> bool:
        return addr in self.devices

    def read_byte_data(self, addr: int, reg: int) -> int:
        return self._dev(addr).read_byte(reg)

    def write_byte_data(self, addr: int, reg: int, val: int) -> None:
        self._dev(addr).write_byte(reg, val)

    def read_i2c_block_data(self, addr: int, reg: int, length: int) -> list[int]:
        return self._dev(addr).read_block(reg, length)

    def write_i2c_block_data(self, addr: int, reg: int, data: list[int]) -> None:
        self._dev(addr).write_block(reg, data)

    @property
    def total_register_errors(self) -> int:
        return (
            self.pca9685.register_errors
            + self.mpu6050.register_errors
            + self.vl53l0x.register_errors
        )

    def close(self) -> None:
        pass


# ======================================================================================
# 5. Hardware Drivers: PCA9685 @0x40, MPU6050 @0x68, VL53L0X @0x29, GPIO26 LED
# ======================================================================================

def pulse_us_to_pca9685_ticks(pulse_us: float, period_us: float = PCA9685_PERIOD_US) -> int:
    ticks = int(round(float(pulse_us) * 4096.0 / float(period_us)))
    return max(0, min(4095, ticks))


def rad_to_pulse_us(
    q_rad: float,
    neutral_rad: float = 0.0,
    sign: float = 1.0,
    min_us: float = SERVO_MIN_US,
    max_us: float = SERVO_MAX_US,
    trim_us: float = 0.0,
) -> float:
    us = SERVO_CENTER_US + float(trim_us) + float(sign) * (float(q_rad) - float(neutral_rad)) * SERVO_US_PER_RAD
    return max(min_us, min(max_us, us))


class PCA9685Driver:
    """Exact 12-bit 50 Hz PCA9685 I2C Servo Driver (`MODE1 0x00`, `PRESCALE 0xFE = 121`, `LED0_ON_L 0x06..`)."""

    def __init__(
        self,
        bus: I2CBusInterface,
        addr: int = I2C_ADDR_PCA9685,
        neutral_rad: np.ndarray | None = None,
        servo_sign: np.ndarray | None = None,
        calib: ServoCalibration | None = None,
    ) -> None:
        self.bus = bus
        self.addr = int(addr)
        self.calib = calib if calib is not None else ServoCalibration()
        self.safe_lo, self.safe_hi = collision_safe_lo_hi()
        self.prescale = self.calib.prescale_for(PCA9685_PWM_HZ)
        self.period_us = self.calib.actual_period_us(self.prescale)
        if servo_sign is None:
            servo_sign = np.asarray(self.calib.sign, dtype=np.float64)
        self.neutral_rad = (
            DEFAULT_SERVO_NEUTRAL_RAD_V6.copy()
            if neutral_rad is None
            else np.asarray(neutral_rad, dtype=np.float64).copy()
        )
        self.servo_sign = (
            DEFAULT_SERVO_SIGN_V6.copy()
            if servo_sign is None
            else np.asarray(servo_sign, dtype=np.float64).copy()
        )
        self.prescale_verified = False
        self.last_pulse_us: list[float] = [0.0] * 16

    def initialize(self, prescale: int | None = None) -> int:
        if prescale is None:
            prescale = self.prescale
        self.prescale = int(prescale)
        self.period_us = self.calib.actual_period_us(self.prescale)
        old_mode = self.bus.read_byte_data(self.addr, PCA9685_MODE1)
        sleep_mode = (old_mode & ~PCA9685_MODE1_RESTART) | PCA9685_MODE1_SLEEP | PCA9685_MODE1_AI
        self.bus.write_byte_data(self.addr, PCA9685_MODE1, sleep_mode)
        self.bus.write_byte_data(self.addr, PCA9685_PRESCALE, prescale)
        self.bus.write_byte_data(self.addr, PCA9685_MODE2, PCA9685_MODE2_OUTDRV)
        wake_mode = (sleep_mode & ~PCA9685_MODE1_SLEEP) | PCA9685_MODE1_AI
        self.bus.write_byte_data(self.addr, PCA9685_MODE1, wake_mode)
        if not self.bus.is_virtual:
            time.sleep(0.001)
        self.bus.write_byte_data(self.addr, PCA9685_MODE1, wake_mode | PCA9685_MODE1_RESTART)
        actual_prescale = self.bus.read_byte_data(self.addr, PCA9685_PRESCALE)
        if actual_prescale != prescale:
            raise RuntimeError(f"PCA9685 PRESCALE verify failed: wrote {prescale}, read {actual_prescale}")
        self.prescale_verified = True
        return actual_prescale

    def set_channel_pulse_us(self, ch: int, pulse_us: float) -> int:
        if not (0 <= ch <= 15):
            raise ValueError(f"Invalid PCA9685 channel {ch} (expected 0..15)")
        lo, hi = (IRIS_MIN_US, IRIS_MAX_US) if ch == IRIS_CHANNEL else (SERVO_MIN_US, SERVO_MAX_US)
        clamped = max(lo, min(hi, float(pulse_us)))
        off_ticks = pulse_us_to_pca9685_ticks(clamped, self.period_us)
        base_reg = PCA9685_LED0_ON_L + 4 * ch
        self.bus.write_i2c_block_data(
            self.addr,
            base_reg,
            [0x00, 0x00, off_ticks & 0xFF, (off_ticks >> 8) & 0x0F],
        )
        self.last_pulse_us[ch] = clamped
        return off_ticks

    def write_all_joints_and_iris(self, q_rad: np.ndarray, iris_pwm_us: float) -> list[float]:
        # v6.1: never command a joint into a measured part-on-part collision (safety_v61.COLLISION_SAFE_LIMITS_V61)
        q_rad = np.clip(np.asarray(q_rad, dtype=np.float64), self.safe_lo, self.safe_hi)
        pulses: list[float] = []
        for ch in range(ACT_DIM_DEFAULT):
            us = rad_to_pulse_us(float(q_rad[ch]), self.neutral_rad[ch], self.servo_sign[ch], trim_us=self.calib.trim_us[ch])
            self.set_channel_pulse_us(ch, us)
            pulses.append(us)
        iris_clamped = max(IRIS_MIN_US, min(IRIS_MAX_US, float(iris_pwm_us) + self.calib.trim_us[IRIS_CHANNEL]))
        self.set_channel_pulse_us(IRIS_CHANNEL, iris_clamped)
        pulses.append(iris_clamped)
        return pulses

    def write_one_joint(self, ch: int, q_rad: float) -> float:
        q_rad = float(np.clip(q_rad, self.safe_lo[ch], self.safe_hi[ch]))
        us = rad_to_pulse_us(float(q_rad), self.neutral_rad[ch], self.servo_sign[ch], trim_us=self.calib.trim_us[ch])
        self.set_channel_pulse_us(ch, us)
        return us

    def disable_all_outputs(self) -> None:
        self.bus.write_i2c_block_data(
            self.addr,
            PCA9685_ALL_LED_ON_L,
            [0x00, 0x00, 0x00, PCA9685_FULL_OFF_BIT],
        )
        for ch in range(16):
            self.last_pulse_us[ch] = 0.0


class MPU6050Driver:
    """Real MPU6050 @0x68 I2C driver + 50 Hz Mahony Complementary Quaternion Filter."""

    def __init__(self, bus: I2CBusInterface, addr: int = I2C_ADDR_MPU6050) -> None:
        self.bus = bus
        self.addr = int(addr)
        self.mahony = MahonyAHRSFilter(kp=2.4, ki=0.04)
        self.who_am_i = 0
        self.axis_map = np.eye(3, dtype=np.float64)   # chip axes -> robot torso axes (x fwd, y left, z up)
        self.gyro_bias = np.zeros(3, dtype=np.float64)

    def initialize(self) -> int:
        who = self.bus.read_byte_data(self.addr, MPU6050_WHO_AM_I)
        self.who_am_i = who
        if who != MPU6050_WHO_AM_I_EXPECTED:
            raise RuntimeError(f"MPU6050 WHO_AM_I mismatch: expected 0x68, got 0x{who:02X}")
        self.bus.write_byte_data(self.addr, MPU6050_PWR_MGMT_1, 0x01)    # Wake + PLL X-gyro clock
        self.bus.write_byte_data(self.addr, MPU6050_SMPLRT_DIV, 0x04)    # 200 Hz internal sample rate
        self.bus.write_byte_data(self.addr, MPU6050_CONFIG, 0x03)        # 44 Hz DLPF
        self.bus.write_byte_data(self.addr, MPU6050_GYRO_CONFIG, 0x08)   # ±500 deg/s
        self.bus.write_byte_data(self.addr, MPU6050_ACCEL_CONFIG, 0x08)  # ±4g
        self.mahony.reset()
        return who

    def read_raw_imu(self) -> tuple[np.ndarray, np.ndarray, float]:
        raw = bytes(self.bus.read_i2c_block_data(self.addr, MPU6050_ACCEL_XOUT_H, 14))
        ax, ay, az, temp_raw, gx, gy, gz = struct.unpack(">hhhhhhh", raw)
        accel_g = np.array([
            ax / MPU6050_ACCEL_LSB_PER_G,
            ay / MPU6050_ACCEL_LSB_PER_G,
            az / MPU6050_ACCEL_LSB_PER_G,
        ], dtype=np.float64)
        gyro_rads = np.radians(np.array([
            gx / MPU6050_GYRO_LSB_PER_DPS,
            gy / MPU6050_GYRO_LSB_PER_DPS,
            gz / MPU6050_GYRO_LSB_PER_DPS,
        ], dtype=np.float64))
        temp_c = temp_raw / 340.0 + 36.53
        accel_g = self.axis_map @ accel_g
        gyro_rads = self.axis_map @ gyro_rads - self.gyro_bias
        return accel_g, gyro_rads, temp_c

    def calibrate_gyro_bias(self, samples: int = GYRO_BIAS_SAMPLES, dt: float = 0.02) -> dict[str, Any]:
        """로봇을 가만히 둔 상태에서 자이로 영점(치우침)을 평균. 흔들림이 크면 보정하지 않는다."""
        self.gyro_bias = np.zeros(3, dtype=np.float64)
        vals = []
        for _ in range(int(samples)):
            _, g, _ = self.read_raw_imu()
            vals.append(g)
            if not self.bus.is_virtual:
                time.sleep(dt)
        arr = np.asarray(vals)
        std_dps = float(np.degrees(arr.std(axis=0)).max())
        if std_dps < 1.5:
            self.gyro_bias = arr.mean(axis=0)
            return {"ok": True, "bias_dps": np.degrees(self.gyro_bias).round(3).tolist(), "std_dps": round(std_dps, 3)}
        return {"ok": False, "reason": "robot moved during gyro calibration", "std_dps": round(std_dps, 3)}

    def step_mahony(self, dt: float = 0.02) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
        accel_g, gyro_rads, temp_c = self.read_raw_imu()
        quat, proj_g = self.mahony.update(accel_g, gyro_rads, dt)
        return quat, proj_g, gyro_rads, temp_c


class VL53L0XDriver(VL53L0XFullDriver):
    """v6.1: ST 공식 전체 초기화(SPAD·튜닝·기준 보정)를 하는 VL53L0X 드라이버(`safety_v61.VL53L0XFullDriver`)."""


class EmeraldLEDDriver:
    """BCM GPIO26 3mm Emerald status LED heartbeat driver (supports Pi Zero & virtual test host)."""

    def __init__(self, pin: int = GPIO_PIN_EMERALD_LED, virtual: bool = False) -> None:
        self.pin = int(pin)
        self.state = False
        self.toggle_count = 0
        self.backend = "virtual"
        self._gpio = None
        if not virtual:
            try:
                import RPi.GPIO as GPIO  # type: ignore
                GPIO.setwarnings(False)
                GPIO.setmode(GPIO.BCM)
                GPIO.setup(self.pin, GPIO.OUT, initial=GPIO.LOW)
                self._gpio = GPIO
                self.backend = "RPi.GPIO"
            except Exception:
                self.backend = "virtual-fallback"

    def set(self, on: bool) -> None:
        on_b = bool(on)
        if on_b != self.state:
            self.toggle_count += 1
        self.state = on_b
        if self._gpio is not None:
            self._gpio.output(self.pin, self._gpio.HIGH if on_b else self._gpio.LOW)

    def blink(self, count: int = 3, period_s: float = 0.08, fast: bool = False) -> None:
        for _ in range(count):
            self.set(True)
            if not fast:
                time.sleep(period_s * 0.5)
            self.set(False)
            if not fast:
                time.sleep(period_s * 0.5)

    def close(self) -> None:
        self.set(False)
        if self._gpio is not None:
            try:
                self._gpio.cleanup(self.pin)
            except Exception:
                pass


# ======================================================================================
# 6. 50 Hz Closed-Loop IMU-Only ONNX Hardware Runtime
# ======================================================================================

@dataclass
class RuntimeTelemetry:
    cycles_completed: int = 0
    pca9685_prescale: int = 0
    mpu6050_who_am_i: int = 0
    vl53l0x_model_id: int = 0
    i2c_errors: int = 0
    register_errors: int = 0
    fall_recovery_triggered: bool = False
    standup_max_prog: float = 0.0
    standup_recovered_to_locomotion: bool = False
    cliff_brake_triggered: bool = False
    min_cliff_clamped_vx: float = 1.0
    privacy_shutter_locked_seen: bool = False
    min_iris_pwm_us: int = 2100
    max_iris_pwm_us: int = 900
    outputs_disabled_on_exit: bool = False
    mean_compute_ms: float = 0.0
    max_compute_ms: float = 0.0
    skill_trace: list[str] = field(default_factory=list)
    faults: list[str] = field(default_factory=list)
    standup_attempts: int = 0
    standup_gave_up: bool = False
    parked_on_exit: bool = False
    tof_read_failures: int = 0
    i2c_retries: int = 0
    gyro_bias: dict = field(default_factory=dict)
    soft_start_order: list[int] = field(default_factory=list)


class PCA9685HardwareRuntime:
    """50 Hz IMU-Only Open-Loop PWM Runtime connecting `kkachi_v6.app` ONNX to I2C Bus 1.

    v6.1 안전장치: 보정 파일(영점·방향·시계), 채널별 시차 부드러운 시작, I2C 3회 재시도,
    통신 실패·종료 시 앉는 자세로 천천히 정지, 일어서기 2회 실패 시 모든 서보 힘 차단,
    거리 센서 고장 시 전진 금지(로봇은 계속 서 있음).
    """

    def __init__(
        self,
        app_path: pathlib.Path,
        bus: I2CBusInterface,
        led: EmeraldLEDDriver | None = None,
        eye: UnstillOpticalEyeEngineV6 | None = None,
        initial_skill: str = "locomotion",
        cmd_vx: float = 0.0,
        cmd_vyaw: float = 0.0,
        realtime_sleep: bool = True,
        calib: ServoCalibration | None = None,
        soft_start: bool = True,
        allow_standup: bool = True,
    ) -> None:
        self.sessions, self.bundle_info = verify_and_load_app(app_path)
        self.control_hz = int(self.bundle_info["control_hz"])
        self.dt = 1.0 / float(self.control_hz)
        self.home_pose = np.asarray(self.bundle_info["home_pose_rad"], dtype=np.float64)
        self.action_scale = np.asarray(self.bundle_info["action_scale_rad"], dtype=np.float64)
        self.neutral_rad = np.asarray(self.bundle_info["servo_neutral_rad"], dtype=np.float64)
        self.calib = calib if calib is not None else ServoCalibration.load()
        # 보정 파일의 회전 방향이 묶음(.app)에 적힌 값보다 우선한다.
        self.servo_sign = np.asarray(self.calib.sign, dtype=np.float64)

        self.raw_bus = bus
        self.bus = bus if isinstance(bus, RetryingI2CBus) else RetryingI2CBus(bus)
        self.pca = PCA9685Driver(self.bus, neutral_rad=self.neutral_rad, servo_sign=self.servo_sign, calib=self.calib)
        self.imu = MPU6050Driver(self.bus)
        self.imu.axis_map = np.asarray(self.calib.imu_axis_map, dtype=np.float64)
        self.tof = VL53L0XDriver(self.bus)
        self.led = led if led is not None else EmeraldLEDDriver(virtual=bus.is_virtual)
        self.eye = eye if eye is not None else UnstillOpticalEyeEngineV6()

        self.skill = initial_skill if initial_skill in self.sessions else "locomotion"
        self.cmd_vx = float(cmd_vx)
        self.cmd_vyaw = float(cmd_vyaw)
        self.realtime_sleep = bool(realtime_sleep)
        self.soft_start_enabled = bool(soft_start)
        # v6.2: the folding legs let the self-righting motion stay inside the collision-free limits, so it is on by
        # default again (2 tries, then torque off). --no-standup switches a fall straight to torque off.
        self.allow_standup = bool(allow_standup)
        self.safe_lo, self.safe_hi = collision_safe_lo_hi()
        # v6.2: pose-pair rules (wing vs head, wing vs splayed thigh), same code as the simulator
        self.pose_limiter = PosePairLimiterV62()
        self._side_roll: list[np.ndarray] = []
        self._tick_hook: Callable[[int, PCA9685HardwareRuntime], None] | None = None
        self._stop = False
        self.last_q_cmd = self.home_pose.copy()
        self.soft_start_order: list[int] = []

    def set_tick_hook(self, fn: Callable[[int, PCA9685HardwareRuntime], None]) -> None:
        self._tick_hook = fn

    def request_stop(self, *_args: Any) -> None:
        self._stop = True

    def _sleep(self, s: float) -> None:
        if self.realtime_sleep and s > 0.0:
            time.sleep(s)

    def soft_start(self, q_target: np.ndarray, iris_us: float = 1500.0) -> list[int]:
        """채널을 하나씩 0.12 s 간격으로 켜서 14개 서보가 동시에 튀지 않게 한다.
        다리(무게를 받치는 관절)부터 켜고, 마지막에 1.5 s 기다린다."""
        order = [3, 7, 2, 6, 1, 5, 0, 4, 13, 11, 12, 8, 9, 10]
        for ch in order:
            self.pca.write_one_joint(ch, float(q_target[ch]))
            self._sleep(SOFT_START_STAGGER_S)
        self.pca.set_channel_pulse_us(IRIS_CHANNEL, iris_us)
        self._sleep(SOFT_START_HOLD_S)
        self.soft_start_order = order
        return order

    def park(self, from_q: np.ndarray | None = None) -> bool:
        """앉는 자세로 1 s 동안 천천히 이동한 뒤 0.5 s 유지. 서보 보드와 통신이 안 되면 False."""
        q0 = self.last_q_cmd.copy() if from_q is None else np.asarray(from_q, dtype=np.float64).copy()
        q_park = self.home_pose.copy()
        for ch, d in PARK_DELTA_V61.items():
            q_park[ch] = self.home_pose[ch] + d
        n = max(1, int(round(PARK_RAMP_S * self.control_hz)))
        try:
            for i in range(1, n + 1):
                a = i / n
                q = (1.0 - a) * q0 + a * q_park
                for ch in range(ACT_DIM_DEFAULT):
                    self.pca.write_one_joint(ch, float(q[ch]))
                self.last_q_cmd = q
                self._sleep(self.dt)
            self._sleep(0.5)
            return True
        except I2CFault:
            return False

    def run_loop(self, max_ticks: int = 0) -> RuntimeTelemetry:
        tel = RuntimeTelemetry()
        tel.pca9685_prescale = self.pca.initialize()
        tel.mpu6050_who_am_i = self.imu.initialize()
        tof_ok = True
        try:
            tel.vl53l0x_model_id = self.tof.initialize()
        except (I2CFault, RuntimeError, TimeoutError) as e:
            tof_ok = False
            tel.faults.append(f"vl53l0x_init_failed:{e}")
            print(f"[v6.1] 거리 센서 초기화 실패 -> 앞으로 걷기 금지 상태로 동작합니다 ({e})", file=sys.stderr)

        tel.gyro_bias = self.imu.calibrate_gyro_bias()

        builder = StridedObsBuilder144(home_pose=self.home_pose, act_dim=ACT_DIM_DEFAULT)
        _, init_pg, _, _ = self.imu.step_mahony(self.dt)
        builder.reset(init_proj_g=init_pg, init_q_cmd=self.home_pose)
        prev_q_cmd = self.home_pose.copy()
        prev_act = np.zeros(ACT_DIM_DEFAULT, dtype=np.float64)

        if self.soft_start_enabled:
            tel.soft_start_order = self.soft_start(self.home_pose)
        self.last_q_cmd = self.home_pose.copy()

        phase = 0.0
        step_in_skill = 0
        fall_ticks = 0
        upright_ticks = 0
        standup_attempts = 0
        upright_since_recovery = 0
        fall_hold_ticks = max(1, int(round(FALL_TRIGGER_HOLD_S * self.control_hz)))
        compute_ms_list: list[float] = []
        last_recorded_skill = ""
        park_on_exit = True

        try:
            tick = 0
            while not self._stop and (max_ticks <= 0 or tick < max_ticks):
                t0 = time.perf_counter()
                if self._tick_hook is not None:
                    self._tick_hook(tick, self)

                # 1. IMU (실패 시 I2CFault -> 아래 except에서 앉는 자세로 정지)
                _, proj_g, gyro_b, _ = self.imu.step_mahony(self.dt)
                # 거리 센서는 실패해도 멈추지 않고 "낭떠러지"로 간주(전진 금지)
                if tof_ok:
                    try:
                        tof_m = self.tof.read_distance_m()
                    except I2CFault:
                        tel.tof_read_failures += 1
                        tof_m = 2.0
                else:
                    tof_m = 2.0
                tilt_now = tilt_deg_from_proj_g(proj_g)

                # 2. 넘어짐 감지 -> 일어서기 (최대 2회, 실패 시 서보 힘 차단)
                if self.skill != "standup":
                    if tilt_now > FALL_TILT_TRIGGER_DEG:
                        fall_ticks += 1
                        if fall_ticks >= fall_hold_ticks and not self.allow_standup:
                            tel.faults.append("fallen:standup_disabled")
                            tel.fall_recovery_triggered = True
                            park_on_exit = False  # 넘어진 상태: 앉기 동작 없이 바로 서보 힘을 끔
                            break
                        if fall_ticks >= fall_hold_ticks:
                            self.skill = "standup"
                            step_in_skill = 0
                            # v6.2: lying on a side -> roll onto the belly first (fixed key poses), then the policy
                            side = side_fall_direction(proj_g)
                            self._side_roll = (
                                side_roll_targets(side, self.last_q_cmd, self.safe_lo, self.safe_hi) if side else []
                            )
                            if side:
                                tel.skill_trace.append(f"t{tick}:side_roll_{side}")
                            fall_ticks = 0
                            upright_ticks = 0
                            standup_attempts += 1
                            tel.standup_attempts = max(tel.standup_attempts, standup_attempts)
                            tel.fall_recovery_triggered = True
                    else:
                        fall_ticks = 0
                        upright_since_recovery += 1
                        if upright_since_recovery >= 10 * self.control_hz:
                            standup_attempts = 0  # 10 s 동안 잘 서 있으면 시도 횟수 초기화
                else:
                    if tilt_now < RECOVERY_UPRIGHT_DEG and step_in_skill >= 15:
                        upright_ticks += 1
                        if upright_ticks >= 5:
                            self.skill = "locomotion"
                            step_in_skill = 0
                            upright_ticks = 0
                            upright_since_recovery = 0
                            tel.standup_recovered_to_locomotion = True
                    else:
                        upright_ticks = 0
                    if step_in_skill >= 269 + STANDUP_SETTLE_TICKS:
                        if standup_attempts >= STANDUP_MAX_ATTEMPTS:
                            tel.faults.append(f"standup_failed_x{standup_attempts}")
                            tel.standup_gave_up = True
                            park_on_exit = False  # 넘어진 상태에서는 앉기 동작 없이 바로 힘을 끔
                            break
                        standup_attempts += 1
                        tel.standup_attempts = max(tel.standup_attempts, standup_attempts)
                        step_in_skill = 0
                        side = side_fall_direction(proj_g)
                        self._side_roll = (
                            side_roll_targets(side, self.last_q_cmd, self.safe_lo, self.safe_hi) if side else []
                        )

                if self.skill != last_recorded_skill:
                    tel.skill_trace.append(f"t{tick}:{self.skill}")
                    last_recorded_skill = self.skill

                # 3. Eye AI & VL53L0X Desk-Cliff Emergency Walk-Inhibit Brake
                eye_tel: EyeTelemetry = self.eye.step(
                    dt=self.dt,
                    t_s=tick * self.dt,
                    cmd_vx=self.cmd_vx,
                    cmd_vyaw=self.cmd_vyaw,
                    active_skill=self.skill,
                    tof_dist_m=tof_m,
                )
                eff_vx = apply_cliff_walk_inhibit(self.cmd_vx, eye_tel.cliff_inhibit)
                if eye_tel.cliff_inhibit:
                    tel.cliff_brake_triggered = True
                    tel.min_cliff_clamped_vx = min(tel.min_cliff_clamped_vx, eff_vx)
                if eye_tel.privacy_shutter_locked:
                    tel.privacy_shutter_locked_seen = True
                tel.min_iris_pwm_us = min(tel.min_iris_pwm_us, eye_tel.pwm_pulse_us)
                tel.max_iris_pwm_us = max(tel.max_iris_pwm_us, eye_tel.pwm_pulse_us)

                # 3b. v6.2 side roll (open loop, no policy): play the key poses, then restart the observation history
                if self.skill == "standup" and self._side_roll:
                    q_roll = self._side_roll.pop(0)
                    self.pca.write_all_joints_and_iris(self.pose_limiter(q_roll), eye_tel.pwm_pulse_us)
                    self.last_q_cmd = q_roll
                    prev_q_cmd = q_roll
                    prev_act = (q_roll - self.home_pose) / self.action_scale
                    if not self._side_roll:
                        builder.reset(init_proj_g=proj_g, init_q_cmd=q_roll)
                    tick += 1
                    compute_ms_list.append((time.perf_counter() - t0) * 1000.0)
                    if self.realtime_sleep:
                        rem = self.dt - (time.perf_counter() - t0)
                        if rem > 0.0:
                            time.sleep(rem)
                    continue

                # 4. Build IMU-Only + Prev-Command 144D Observation & Run ONNX Inference
                if self.skill == "standup":
                    prog = min(1.0, step_in_skill / 269.0)
                    tel.standup_max_prog = max(tel.standup_max_prog, prog)
                    eff_vx_cmd = 0.0
                    eff_vyaw_cmd = 0.0
                elif self.skill == "soccer_kick":
                    prog = min(1.0, step_in_skill / 94.0)
                    eff_vx_cmd = 0.0
                    eff_vyaw_cmd = 0.0
                elif self.skill == "roller_skate_glide":
                    prog = min(1.0, step_in_skill / 170.0)
                    eff_vx_cmd = 0.0
                    eff_vyaw_cmd = 0.0
                else:
                    prog = min(1.0, step_in_skill / 164.0)
                    eff_vx_cmd = eff_vx
                    eff_vyaw_cmd = self.cmd_vyaw

                hug = 1.0 if (self.skill == "wing_hug_deliver" and (step_in_skill % 120) < 90) else 0.0
                cmd8 = np.array([
                    eff_vx_cmd,
                    0.0,
                    eff_vyaw_cmd,
                    math.sin(phase),
                    math.cos(phase),
                    0.0,
                    hug,
                    prog,
                ], dtype=np.float64)

                obs = builder.push_and_build(proj_g, gyro_b, prev_q_cmd, prev_act, cmd8)
                act = self.sessions[self.skill].run(["actions"], {"obs": obs[None, :]})[0][0]
                q_target = self.home_pose + act.astype(np.float64) * self.action_scale

                # 5. Write all 14 Motion PWM Channels (CH 0..13) + CH 14 to PCA9685 (v6.2: through the pose-pair rules)
                self.pca.write_all_joints_and_iris(self.pose_limiter(q_target), eye_tel.pwm_pulse_us)
                self.last_q_cmd = q_target
                self.led.set((tick // 25) % 2 == 0)

                prev_q_cmd = q_target
                prev_act = act.astype(np.float64)
                phase += 2.0 * math.pi * 2.5 * self.dt
                step_in_skill += 1
                tick += 1

                elapsed_ms = (time.perf_counter() - t0) * 1000.0
                compute_ms_list.append(elapsed_ms)
                if self.realtime_sleep:
                    rem = self.dt - (time.perf_counter() - t0)
                    if rem > 0.0:
                        time.sleep(rem)
        except I2CFault as e:
            tel.faults.append(f"i2c_fault:{e}")
            if e.addr == I2C_ADDR_PCA9685:
                park_on_exit = False  # 서보 보드와 통신이 안 되면 앉기 명령도 못 보냄
        finally:
            if park_on_exit:
                tel.parked_on_exit = self.park()
            try:
                self.pca.disable_all_outputs()
                tel.outputs_disabled_on_exit = True
            except I2CFault as e:
                tel.faults.append(f"disable_failed:{e}")
            self.led.set(False)

        tel.cycles_completed = len(compute_ms_list)
        tel.i2c_retries = self.bus.retry_count
        if compute_ms_list:
            tel.mean_compute_ms = round(float(np.mean(compute_ms_list)), 4)
            tel.max_compute_ms = round(float(np.max(compute_ms_list)), 4)
        if isinstance(self.raw_bus, VirtualI2CBus):
            tel.i2c_errors = self.raw_bus.i2c_errors
            tel.register_errors = self.raw_bus.total_register_errors
        return tel


# ======================================================================================
# 7. Beginner Zero-Solder CLI Tools (`--center-servos`, `--test-channel`, `--check-wiring`)
# ======================================================================================

def run_center_servos(bus: I2CBusInterface, hold_s: float = 0.0, quiet: bool = False,
                      calib: ServoCalibration | None = None) -> dict[str, Any]:
    """Sets ALL 15 channels `CH 0..14` to `1500 us` (+ saved trim) BEFORE bolting any servo horns!"""
    pca = PCA9685Driver(bus, calib=calib)
    prescale = pca.initialize()
    centered: dict[int, float] = {}
    for row in CHANNEL_TABLE_V6:
        ch = int(row["ch"])
        us = SERVO_CENTER_US + pca.calib.trim_us[ch]
        pca.set_channel_pulse_us(ch, us)
        centered[ch] = us
    if not quiet:
        print(f"[v6.0 --center-servos] PCA9685 @0x40 initialized (PRESCALE={prescale}, 50.0 Hz)")
        print("  ALL 15 channels (CH 0..14) locked to 1500 us (0 deg mechanical center):")
        for row in CHANNEL_TABLE_V6:
            print(f"    CH {row['ch']:2d} | {row['joint']:<18s} | {row['servo']:<18s} | 1500 us")
        print("  -> 이제 서보 혼을 끼우세요. 다리·목·꼬리는 '똑바로 선 자세' 위치로 끼웁니다.")
        print("  !! 날개(CH 11, 12)는 1500 us가 시뮬레이션 기준 +1.10 rad(약 63°) 위치입니다.")
        print("     날개를 몸통 옆에 붙인 자세(+2.25 rad)에서 66° 앞쪽으로 돌린 위치로 혼을 끼우세요.")
    if hold_s > 0.0 and not bus.is_virtual:
        try:
            time.sleep(hold_s)
        except KeyboardInterrupt:
            pass
    return {"ok": True, "prescale": prescale, "channels_centered": len(centered), "pulse_us": SERVO_CENTER_US}


def run_test_channel(bus: I2CBusInterface, ch: int, quiet: bool = False,
                     calib: ServoCalibration | None = None) -> dict[str, Any]:
    """v6.1: 한 채널을 '+15°' 한쪽 방향으로만 1.5 s 움직였다가 돌아온다. 화면에 나온 기대 동작과
    반대로 움직이면 `--set-sign CH -1` 로 방향을 뒤집어 저장한다(좌우 거울 서보 확인용)."""
    if not (0 <= ch <= 14):
        raise ValueError(f"--test-channel must be 0..14, got {ch}")
    row = CHANNEL_TABLE_V6[ch]
    pca = PCA9685Driver(bus, calib=calib)
    prescale = pca.initialize()
    if ch == IRIS_CHANNEL:
        seq = [IRIS_CENTER_US, IRIS_CENTER_US + 300.0, IRIS_CENTER_US]
        for us in seq:
            pca.set_channel_pulse_us(ch, us + pca.calib.trim_us[ch])
            if not bus.is_virtual:
                time.sleep(1.5)
    else:
        q0 = DEFAULT_SERVO_NEUTRAL_RAD_V6[ch]
        seq = [pca.write_one_joint(ch, q0), pca.write_one_joint(ch, q0 + math.radians(15.0))]
        if not bus.is_virtual:
            time.sleep(1.5)
        seq.append(pca.write_one_joint(ch, q0))
    expected = EXPECTED_MOTION_KO.get(ch, "")
    if not quiet:
        print(f"[v6.1 --test-channel {ch}] Joint={row['joint']} | Servo={row['servo']} | sign={pca.calib.sign[ch] if ch < 14 else 1:+.0f}")
        print(f"    펄스 순서: {[round(x, 1) for x in seq]} us")
        print(f"    기대 동작: {expected}")
        print(f"    반대로 움직였다면: python3 deploy_v6_pca9685.py --set-sign {ch} {-int(pca.calib.sign[ch]) if ch < 14 else -1}")
    return {
        "ok": True,
        "channel": ch,
        "joint": row["joint"],
        "servo": row["servo"],
        "prescale": prescale,
        "wiggle_sequence_us": seq,
        "expected_motion": expected,
    }


def run_check_wiring(
    bus: I2CBusInterface,
    led: EmeraldLEDDriver | None = None,
    quiet: bool = False,
) -> dict[str, Any]:
    """Scans I2C bus 1 for 0x40/0x68/0x29, prints CH 0..14 table, sweeps CH 14 SK16 iris, blinks GPIO26 LED!"""
    found_pca = bus.probe(I2C_ADDR_PCA9685)
    found_mpu = bus.probe(I2C_ADDR_MPU6050)
    found_tof = bus.probe(I2C_ADDR_VL53L0X)

    prescale = None
    who_am_i = None
    model_id = None
    tof_mm = None
    tilt_now = None
    iris_sweep_us: list[int] = []

    if found_pca:
        pca = PCA9685Driver(bus)
        prescale = pca.initialize()
        for us in (900, 1500, 2100, 1500):
            pca.set_channel_pulse_us(IRIS_CHANNEL, us)
            iris_sweep_us.append(us)
            if not bus.is_virtual:
                time.sleep(0.18)
        pca.disable_all_outputs()

    if found_mpu:
        mpu = MPU6050Driver(bus)
        who_am_i = mpu.initialize()
        _, pg, _, _ = mpu.step_mahony(0.02)
        tilt_now = round(tilt_deg_from_proj_g(pg), 2)

    if found_tof:
        tof = VL53L0XDriver(bus)
        model_id = tof.initialize()
        if not bus.is_virtual:
            time.sleep(0.1)
        tof_mm = int(round(tof.read_distance_m() * 1000.0))

    led_drv = led if led is not None else EmeraldLEDDriver(virtual=bus.is_virtual)
    led_drv.blink(count=3, period_s=0.10, fast=bus.is_virtual)

    ok = bool(found_pca and found_mpu and found_tof and prescale is not None)
    report = {
        "ok": ok,
        "i2c_devices": {
            "PCA9685_0x40": {"detected": found_pca, "prescale": prescale, "freq_hz": 50.0 if prescale is not None else None},
            "MPU6050_0x68": {"detected": found_mpu, "who_am_i": f"0x{who_am_i:02X}" if who_am_i is not None else None, "tilt_deg": tilt_now},
            "VL53L0X_0x29": {"detected": found_tof, "model_id": f"0x{model_id:02X}" if model_id is not None else None, "range_mm": tof_mm},
        },
        "channel_table": CHANNEL_TABLE_V6,
        "sk16_iris_ch14_sweep_us": iris_sweep_us,
        "gpio26_led_toggles": led_drv.toggle_count,
    }
    if not quiet:
        print("=== KKACHI-Droid v6.0 Zero-Solder Wiring Check ===")
        print(f"  I2C 0x40 PCA9685 : {'OK' if found_pca else 'MISSING'} (PRESCALE={prescale})")
        print(f"  I2C 0x68 MPU6050 : {'OK' if found_mpu else 'MISSING'} (WHO_AM_I={report['i2c_devices']['MPU6050_0x68']['who_am_i']}, tilt={tilt_now} deg)")
        print(f"  I2C 0x29 VL53L0X : {'OK' if found_tof else 'MISSING'} (MODEL_ID={report['i2c_devices']['VL53L0X_0x29']['model_id']}, range={tof_mm} mm)")
        print(f"  CH 14 SK16 Iris  : swept {iris_sweep_us} us | GPIO26 LED blinked ({led_drv.toggle_count} edges)")
        print("  Channel-to-Joint Map (CH 0..14):")
        for row in CHANNEL_TABLE_V6:
            print(f"    CH {row['ch']:2d} | {row['group']:<9s} | {row['joint']:<18s} | {row['servo']:<18s} | {row['min_us']}..{row['max_us']} us")
    return report


# ======================================================================================
# 8. Self-Test & 120-Cycle Virtual I2C Bus Closed-Loop ONNX Loopback Test
# ======================================================================================

def run_self_test(app_path: pathlib.Path, quiet: bool = False) -> dict[str, Any]:
    """Verifies PCA9685/MPU6050/VL53L0X drivers, Mahony filter, CLI tools, and `.app` parity."""
    vbus = VirtualI2CBus()
    led = EmeraldLEDDriver(virtual=True)

    # 1. Verify CLI helpers over Virtual I2C Bus
    center_res = run_center_servos(vbus, quiet=True)
    assert center_res["ok"] and center_res["prescale"] == 121
    for ch in range(15):
        assert abs(vbus.pca9685.channel_pulses_us[ch] - 1500.0) < 12.0, f"CH {ch} not centered!"

    test_ch0 = run_test_channel(vbus, 0, quiet=True)
    test_ch14 = run_test_channel(vbus, 14, quiet=True)
    assert test_ch0["ok"] and test_ch14["ok"]

    wiring_res = run_check_wiring(vbus, led=led, quiet=True)
    assert wiring_res["ok"]
    assert wiring_res["sk16_iris_ch14_sweep_us"] == [900, 1500, 2100, 1500]
    assert vbus.pca9685.all_outputs_disabled

    # 2. Verify Mahony filter accuracy across pitched & rolled orientations (< 1.5 deg error)
    mpu = MPU6050Driver(vbus)
    mpu.initialize()
    pitch_rad = math.radians(32.0)
    q_pitch = np.array([math.cos(pitch_rad * 0.5), 0.0, math.sin(pitch_rad * 0.5), 0.0])
    vbus.mpu6050.set_motion_state(q_pitch, np.zeros(3))
    for _ in range(180):
        _, pg_est, _, _ = mpu.step_mahony(0.02)
    mahony_tilt_err_deg = abs(tilt_deg_from_proj_g(pg_est) - 32.0)
    assert mahony_tilt_err_deg < 1.5, f"Mahony filter tilt error too large: {mahony_tilt_err_deg:.2f} deg"

    # 3. Verify VL53L0X Desk-Cliff Emergency Walk-Inhibit Brake
    tof = VL53L0XDriver(vbus)
    tof.initialize()
    eye = UnstillOpticalEyeEngineV6()
    vbus.vl53l0x.set_range_mm(250)
    t_safe = eye.step(0.02, 0.02, 0.85, 0.0, "locomotion", tof_dist_m=tof.read_distance_m())
    assert not t_safe.cliff_inhibit and apply_cliff_walk_inhibit(0.85, t_safe.cliff_inhibit) == 0.85
    vbus.vl53l0x.set_range_mm(690)
    t_cliff = eye.step(0.02, 0.04, 0.85, 0.0, "locomotion", tof_dist_m=tof.read_distance_m())
    assert t_cliff.cliff_inhibit and apply_cliff_walk_inhibit(0.85, t_cliff.cliff_inhibit) == 0.0

    # 4. Verify `.app` ONNX Bundle SHA-256 + 32-frame IMU-only reference parity
    _, bundle_info = verify_and_load_app(app_path)
    # v6.1: 컴퓨터마다 부동소수점 반올림이 달라 정확히 0.0을 요구하지 않음(구동 허용치와 같은 1e-5)
    assert bundle_info["max_obs_diff"] < 1e-5, f"Obs parity drift: {bundle_info['max_obs_diff']}"
    assert bundle_info["max_target_diff"] < 1e-5, f"Target parity drift: {bundle_info['max_target_diff']}"
    assert vbus.i2c_errors == 0 and vbus.total_register_errors == 0

    # 5. v6.1 안전장치 점검
    v61 = run_v61_safety_checks(app_path)

    report = {
        "self_test_ok": True,
        "v61_safety": v61,
        "pca9685_prescale_50hz": 121,
        "center_servos_15ch_ok": True,
        "test_channel_cli_ok": True,
        "check_wiring_cli_ok": True,
        "mahony_tilt_err_deg": round(mahony_tilt_err_deg, 3),
        "vl53l0x_cliff_brake_ok": True,
        "i2c_errors": vbus.i2c_errors,
        "register_errors": vbus.total_register_errors,
        "app_parity": {
            "skills": len(bundle_info["skills"]),
            "obs_dim": bundle_info["obs_dim"],
            "act_dim": bundle_info["act_dim"],
            "max_obs_diff": bundle_info["max_obs_diff"],
            "max_target_diff": bundle_info["max_target_diff"],
        },
    }
    if not quiet:
        print(json.dumps(report, indent=2))
    return report


class _FlakyBus:
    """시험용: 지정한 주소에 대해 처음 n번의 통신을 실패시키는 가상 버스 래퍼."""

    def __init__(self, inner: VirtualI2CBus, addr: int, fail_first: int) -> None:
        self.inner = inner
        self.addr = addr
        self.remaining = fail_first
        self.is_virtual = True

    def _maybe_fail(self, addr: int) -> None:
        if addr == self.addr and self.remaining != 0:
            if self.remaining > 0:
                self.remaining -= 1
            raise OSError(121, "Remote I/O error (simulated)")

    def probe(self, addr: int) -> bool:
        return self.inner.probe(addr)

    def read_byte_data(self, addr: int, reg: int) -> int:
        self._maybe_fail(addr)
        return self.inner.read_byte_data(addr, reg)

    def write_byte_data(self, addr: int, reg: int, val: int) -> None:
        self._maybe_fail(addr)
        self.inner.write_byte_data(addr, reg, val)

    def read_i2c_block_data(self, addr: int, reg: int, length: int) -> list[int]:
        self._maybe_fail(addr)
        return self.inner.read_i2c_block_data(addr, reg, length)

    def write_i2c_block_data(self, addr: int, reg: int, data: list[int]) -> None:
        self._maybe_fail(addr)
        self.inner.write_i2c_block_data(addr, reg, data)

    def close(self) -> None:
        pass


def run_v61_safety_checks(app_path: pathlib.Path) -> dict[str, Any]:
    """감사 항목(방향·영점·시계·부드러운 시작·재시도·안전 정지·일어서기 제한·거리 센서 초기화) 자동 점검."""
    out: dict[str, Any] = {}

    # (a) 좌우 거울 방향: 같은 관절 명령에 오른쪽 앞뒤 관절 펄스가 1500을 기준으로 반대쪽에 있어야 함
    vb = VirtualI2CBus()
    pca = PCA9685Driver(vb, calib=ServoCalibration())
    pca.initialize()
    q = DEFAULT_SERVO_NEUTRAL_RAD_V6.copy()
    q[[1, 2, 3, 5, 6, 7]] += 0.2
    q[[11, 12]] += 0.2
    pulses = pca.write_all_joints_and_iris(q, 1500.0)
    for l, r in ((1, 5), (2, 6), (3, 7), (11, 12)):
        assert (pulses[l] - 1500.0) * (pulses[r] - 1500.0) < 0.0, f"CH {l}/{r} not mirrored"
    out["mirror_sign_ok"] = True

    # (b) 영점·시계 보정이 펄스에 반영되는지
    c = ServoCalibration()
    c.trim_us[0] = 40.0
    c.pca9685_osc_hz = 26_000_000.0
    vb2 = VirtualI2CBus()
    pca2 = PCA9685Driver(vb2, calib=c)
    pre = pca2.initialize()
    assert pre == c.prescale_for(50.0) == 126
    pca2.write_one_joint(0, 0.0)
    ticks = vb2.pca9685.regs[PCA9685_LED0_ON_L + 2] | (vb2.pca9685.regs[PCA9685_LED0_ON_L + 3] << 8)
    actual_us = ticks * c.actual_period_us(pre) / 4096.0
    assert abs(actual_us - 1540.0) < 6.0, f"trim/osc not applied: {actual_us}"
    assert abs(osc_hz_from_measured_period(c.actual_period_us(pre), pre) - 26_000_000.0) < 1.0
    out["trim_and_osc_ok"] = True

    # (c) I2C 재시도: 2번 실패 후 성공
    vb3 = VirtualI2CBus()
    rb = RetryingI2CBus(_FlakyBus(vb3, I2C_ADDR_MPU6050, fail_first=2))
    assert rb.read_byte_data(I2C_ADDR_MPU6050, MPU6050_WHO_AM_I) == 0x68 and rb.retry_count == 2
    out["i2c_retry_ok"] = True

    # (d) IMU 통신이 끝내 끊기면: 앉는 자세로 천천히 정지 후 출력 차단
    vb4 = VirtualI2CBus()
    flaky = _FlakyBus(vb4, I2C_ADDR_MPU6050, fail_first=0)
    rt = PCA9685HardwareRuntime(app_path, flaky, led=EmeraldLEDDriver(virtual=True), realtime_sleep=False)

    def _kill_imu(tick: int, _rt: PCA9685HardwareRuntime) -> None:
        if tick == 20:
            flaky.remaining = -1  # 영구 실패
    rt.set_tick_hook(_kill_imu)
    tel = rt.run_loop(max_ticks=60)
    assert any(f.startswith("i2c_fault") for f in tel.faults), tel.faults
    assert tel.parked_on_exit and tel.outputs_disabled_on_exit and vb4.pca9685.all_outputs_disabled
    assert tel.soft_start_order[:2] == [3, 7]
    out["imu_fault_park_ok"] = True
    out["soft_start_order"] = tel.soft_start_order

    # (e) 일어서기 2회 실패 시 힘 차단 (가상 IMU를 계속 넘어진 상태로 둠)
    vb5 = VirtualI2CBus()
    rt5 = PCA9685HardwareRuntime(app_path, vb5, led=EmeraldLEDDriver(virtual=True), realtime_sleep=False, allow_standup=True)
    ang = math.radians(80.0)
    q_down = np.array([math.cos(ang * 0.5), 0.0, math.sin(ang * 0.5), 0.0])

    def _stay_down(tick: int, _rt: PCA9685HardwareRuntime) -> None:
        vb5.mpu6050.set_motion_state(q_down, np.zeros(3))
        if tick == 0:
            _rt.imu.mahony.reset(q_down)
    rt5.set_tick_hook(_stay_down)
    tel5 = rt5.run_loop(max_ticks=2000)
    assert tel5.standup_gave_up and tel5.standup_attempts == STANDUP_MAX_ATTEMPTS, (tel5.standup_attempts, tel5.faults)
    assert vb5.pca9685.all_outputs_disabled and not tel5.parked_on_exit
    assert tel5.cycles_completed < 2000
    out["standup_limit_ok"] = True
    out["standup_gave_up_after_ticks"] = tel5.cycles_completed

    # (e2) --no-standup: 넘어지면 바로 서보 힘 차단
    vb5b = VirtualI2CBus()
    rt5b = PCA9685HardwareRuntime(app_path, vb5b, led=EmeraldLEDDriver(virtual=True), realtime_sleep=False,
                                  allow_standup=False)

    def _stay_down_b(tick: int, _rt: PCA9685HardwareRuntime) -> None:
        vb5b.mpu6050.set_motion_state(q_down, np.zeros(3))
        if tick == 0:
            _rt.imu.mahony.reset(q_down)
    rt5b.set_tick_hook(_stay_down_b)
    tel5b = rt5b.run_loop(max_ticks=600)
    assert "fallen:standup_disabled" in tel5b.faults and tel5b.standup_attempts == 0, tel5b.faults
    assert vb5b.pca9685.all_outputs_disabled and not tel5b.parked_on_exit
    out["fall_default_torque_off_ok"] = True

    # (e3) 부품 충돌 각도 제한: 무릎 -1.5 rad 명령은 안전 하한(-1.11 rad)으로 잘린다
    vb5c = VirtualI2CBus()
    drv = PCA9685Driver(vb5c)
    drv.initialize()
    q_bad = np.zeros(ACT_DIM_DEFAULT)
    q_bad[2] = -1.5
    p_bad = drv.write_all_joints_and_iris(q_bad, 1500.0)
    q_ok = np.zeros(ACT_DIM_DEFAULT)
    q_ok[2] = drv.safe_lo[2]
    p_ok = drv.write_all_joints_and_iris(q_ok, 1500.0)
    assert abs(p_bad[2] - p_ok[2]) < 1e-9
    out["collision_safe_clip_ok"] = True

    # (f) 거리 센서 전체 초기화 절차 실행 확인
    vb6 = VirtualI2CBus()
    tof = VL53L0XDriver(vb6)
    tof.initialize()
    assert tof.init_ok and tof.spad_count == 8 and getattr(vb6.vl53l0x, "sysrange_writes", 0) >= 5
    vb6.vl53l0x.set_range_mm(150)
    assert abs(tof.read_distance_m() - 0.150) < 1e-6
    out["vl53l0x_full_init_ok"] = True

    # (g) 거리 센서가 없거나 고장이면 전진 금지로 동작(로봇은 멈추지 않음)
    vb7 = VirtualI2CBus()
    flaky7 = _FlakyBus(vb7, I2C_ADDR_VL53L0X, fail_first=-1)
    rt7 = PCA9685HardwareRuntime(app_path, flaky7, led=EmeraldLEDDriver(virtual=True), cmd_vx=0.8, realtime_sleep=False)
    tel7 = rt7.run_loop(max_ticks=30)
    assert tel7.cycles_completed == 30 and tel7.cliff_brake_triggered and tel7.min_cliff_clamped_vx <= 0.0
    out["tof_failure_inhibits_walk_ok"] = True

    # (h) 보정 파일 저장/불러오기
    with tempfile.TemporaryDirectory() as td:
        cp = pathlib.Path(td) / "cal.json"
        c2 = ServoCalibration()
        c2.sign[5] = 1.0
        c2.trim_us[3] = -25.0
        c2.save(cp)
        c3 = ServoCalibration.load(cp)
        assert c3.sign[5] == 1.0 and c3.trim_us[3] == -25.0
    out["calibration_roundtrip_ok"] = True
    return out


def run_park_and_shutdown(bus: I2CBusInterface, app_path: pathlib.Path, poweroff: bool = True,
                          calib: ServoCalibration | None = None) -> dict[str, Any]:
    """서 있는 자세 -> 앉는 자세로 천천히 내려앉힌 뒤 서보 힘을 끄고 라즈베리파이를 종료한다.
    초록 LED가 꺼지고 10초 뒤 배터리 커넥터(XT30)를 뽑으면 메모리카드가 안전하다."""
    rt = PCA9685HardwareRuntime(app_path, bus, led=EmeraldLEDDriver(virtual=bus.is_virtual),
                                realtime_sleep=not bus.is_virtual, calib=calib)
    rt.pca.initialize()
    parked = rt.park(rt.home_pose)
    rt.pca.disable_all_outputs()
    rt.led.set(False)
    res = {"parked": parked, "outputs_disabled": True, "poweroff": bool(poweroff and not bus.is_virtual)}
    print("[v6.1] 앉기 완료, 서보 힘 끔.", "라즈베리파이 종료 중... LED가 꺼지고 10초 뒤 XT30을 뽑으세요." if res["poweroff"] else "")
    if res["poweroff"]:
        os.system("sudo shutdown -h now")
    return res


def run_loopback_test(app_path: pathlib.Path, quiet: bool = False) -> dict[str, Any]:
    """
    Runs 120 50 Hz closed-loop IMU-only ONNX cycles over the full Virtual I2C Bus Emulator
    (`PCA9685 @0x40` + `MPU6050 @0x68` + `VL53L0X @0x29` + `GPIO26`), verifying:
      - `0` I2C/register errors across 120 cycles
      - Valid `CH 0..13` (`500..2500 us`) & `CH 14` (`900..2100 us`) PWM register writes
      - Simulated `>48 deg` fall triggering automatic `standup` & recovery `<15 deg` back to `locomotion`
      - Simulated `VL53L0X` desk cliff triggering `WALK_INHIBIT` (`vx <= 0.0`)
      - Physical `SK16` metal shutter lock (`CH 14 == 900 us`)
      - Clean full-off PWM disable on exit & `< 1.0 ms` mean compute time!
    """
    vbus = VirtualI2CBus()
    led = EmeraldLEDDriver(virtual=True)
    eye = UnstillOpticalEyeEngineV6()
    rt = PCA9685HardwareRuntime(
        app_path=app_path,
        bus=vbus,
        led=led,
        eye=eye,
        initial_skill="locomotion",
        cmd_vx=0.80,
        cmd_vyaw=0.0,
        realtime_sleep=False,
        allow_standup=True,
    )

    ch_pulse_min = [1e9] * 15
    ch_pulse_max = [-1e9] * 15

    def _tick_hook(tick: int, runtime: PCA9685HardwareRuntime) -> None:
        # Ticks 0..15: normal upright walking
        # Ticks 16..48: simulated 72-deg fall -> Mahony crosses >48 deg -> triggers automatic `standup`!
        # Ticks 49..74: robot rights itself back upright -> Mahony < 15 deg -> recovers to `locomotion`!
        # Ticks 75..92: VL53L0X detects desk-edge cliff drop (720 mm) -> `WALK_INHIBIT` clamps vx <= 0!
        # Ticks 104..119: SK16 metal privacy shutter lock engaged -> CH 14 drops to 900 us!
        if 16 <= tick <= 48:
            ang = math.radians(74.0)
            q_fall = np.array([math.cos(ang * 0.5), 0.0, math.sin(ang * 0.5), 0.0])
            vbus.mpu6050.set_motion_state(q_fall, np.array([0.0, 1.2 if tick < 22 else 0.0, 0.0]))
            # Accelerate virtual fall attitude convergence just like real fast-gyro impact
            if tick == 16:
                runtime.imu.mahony.reset(q_fall)
        elif tick == 49:
            q_up = np.array([1.0, 0.0, 0.0, 0.0])
            vbus.mpu6050.set_motion_state(q_up, np.zeros(3))
            runtime.imu.mahony.reset(q_up)
        else:
            vbus.mpu6050.set_motion_state(np.array([1.0, 0.0, 0.0, 0.0]), np.zeros(3))

        if 75 <= tick <= 92:
            vbus.vl53l0x.set_range_mm(720)
        else:
            vbus.vl53l0x.set_range_mm(255)

        if tick == 104:
            runtime.eye.set_privacy_lock(True)

        if tick > 0:
            for ch in range(15):
                p = vbus.pca9685.channel_pulses_us[ch]
                if p > 0.0:
                    ch_pulse_min[ch] = min(ch_pulse_min[ch], p)
                    ch_pulse_max[ch] = max(ch_pulse_max[ch], p)

    rt.set_tick_hook(_tick_hook)
    tel = rt.run_loop(max_ticks=120)

    all_motion_in_range = all(490.0 <= ch_pulse_min[c] <= ch_pulse_max[c] <= 2510.0 for c in range(14))
    iris_in_range = 890.0 <= ch_pulse_min[14] <= ch_pulse_max[14] <= 2110.0

    assert tel.cycles_completed == 120, f"Expected 120 cycles, got {tel.cycles_completed}"
    assert tel.pca9685_prescale == 121, f"Expected PRESCALE=121, got {tel.pca9685_prescale}"
    assert tel.parked_on_exit, "v6.1: did not park before disabling outputs"
    assert tel.i2c_errors == 0 and tel.register_errors == 0, f"I2C/reg errors: {tel.i2c_errors}/{tel.register_errors}"
    expected_writes = 120 * 15 + 15 + int(round(PARK_RAMP_S * 50)) * 14  # loop + soft start + park ramp
    assert vbus.pca9685.channel_write_count == expected_writes, f"Unexpected channel writes: {vbus.pca9685.channel_write_count} != {expected_writes}"
    assert all_motion_in_range and iris_in_range, "PWM pulse out of physical servo bounds!"
    assert tel.fall_recovery_triggered, "MPU6050 >48 deg fall detector did not trigger standup!"
    assert tel.standup_recovered_to_locomotion, "Did not recover from standup back to locomotion!"
    assert tel.cliff_brake_triggered and tel.min_cliff_clamped_vx <= 0.0, "VL53L0X cliff brake failed!"
    assert tel.privacy_shutter_locked_seen and tel.min_iris_pwm_us == 900, "CH 14 SK16 900us shutter lock failed!"
    assert tel.outputs_disabled_on_exit and vbus.pca9685.all_outputs_disabled, "PCA9685 outputs not disabled on exit!"
    assert tel.mean_compute_ms < 1.0, f"Mean compute latency {tel.mean_compute_ms} ms >= 1.0 ms!"

    report = {
        "loopback_test_ok": True,
        "cycles_completed": tel.cycles_completed,
        "pca9685_prescale": tel.pca9685_prescale,
        "pca9685_freq_hz": round(vbus.pca9685.pwm_freq_hz, 2),
        "pca9685_channel_writes": vbus.pca9685.channel_write_count,
        "mpu6050_reads": vbus.mpu6050.read_count,
        "vl53l0x_reads": vbus.vl53l0x.read_count,
        "i2c_errors": tel.i2c_errors,
        "register_errors": tel.register_errors,
        "ch0_13_pwm_range_ok": all_motion_in_range,
        "ch14_sk16_iris_range_ok": iris_in_range,
        "ch14_sk16_shutter_900us_ok": tel.privacy_shutter_locked_seen and tel.min_iris_pwm_us == 900,
        "mpu6050_fall_triggered_standup": tel.fall_recovery_triggered,
        "mpu6050_recovered_to_locomotion": tel.standup_recovered_to_locomotion,
        "vl53l0x_cliff_brake_ok": tel.cliff_brake_triggered and tel.min_cliff_clamped_vx <= 0.0,
        "clean_all_outputs_disabled_on_exit": vbus.pca9685.all_outputs_disabled,
        "gpio26_led_toggles": led.toggle_count,
        "skill_transition_trace": tel.skill_trace,
        "mean_cycle_compute_ms": tel.mean_compute_ms,
        "max_cycle_compute_ms": tel.max_compute_ms,
    }
    if not quiet:
        print(json.dumps(report, indent=2))
    return report


# ======================================================================================
# 9. Main CLI Entrypoint
# ======================================================================================

def main() -> None:
    ap = argparse.ArgumentParser(
        description="KKACHI-Droid v6.0 Ultra-Low-Cost 50 Hz PCA9685 + MPU6050 + VL53L0X Daemon & Beginner Toolkit"
    )
    ap.add_argument("--app", type=pathlib.Path, default=V6_DIR / "bundle_v6" / "kkachi_v6.app")
    ap.add_argument("--i2c-bus", type=int, default=1, help="Linux I2C bus number (default: 1 on Pi Zero 2 WH)")
    ap.add_argument("--virtual", action="store_true", help="Use in-memory Virtual I2C Bus Emulator for CLI checks")
    ap.add_argument("--center-servos", action="store_true",
                    help="Set ALL 15 channels (CH 0..14) to 1500 us (0 deg) BEFORE bolting any servo horns")
    ap.add_argument("--test-channel", type=int, default=None, metavar="CH",
                    help="Gently wiggle a single PCA9685 channel (0..14) ±15 deg to verify wiring")
    ap.add_argument("--check-wiring", action="store_true",
                    help="Scan I2C 0x40/0x68/0x29, print CH 0..14 table, sweep CH 14 SK16 iris, blink GPIO26 LED")
    ap.add_argument("--self-test", action="store_true",
                    help="Run full Virtual I2C Bus driver, Mahony, cliff-brake, CLI, and .app parity self-test")
    ap.add_argument("--loopback-test", action="store_true",
                    help="Run 120-cycle 50 Hz Virtual I2C Bus closed-loop IMU-only ONNX loopback test")
    ap.add_argument("--skill", type=str, default="locomotion")
    ap.add_argument("--vx", type=float, default=0.0)
    ap.add_argument("--vyaw", type=float, default=0.0)
    ap.add_argument("--max-ticks", type=int, default=0)
    ap.add_argument("--privacy-lock", action="store_true")
    # v6.1 보정·안전 명령
    ap.add_argument("--calib", type=pathlib.Path, default=DEFAULT_CALIBRATION_PATH,
                    help="servo_calibration.json 경로 (영점 trim_us, 방향 sign, PCA9685 시계 osc_hz)")
    ap.add_argument("--set-trim", nargs=2, metavar=("CH", "US"), help="채널 영점 보정값(us)을 저장, 예: --set-trim 3 -20")
    ap.add_argument("--set-sign", nargs=2, metavar=("CH", "SIGN"), help="채널 회전 방향(+1/-1)을 저장, 예: --set-sign 5 -1")
    ap.add_argument("--set-osc", type=float, metavar="HZ", help="PCA9685 실제 내부 시계(Hz)를 저장")
    ap.add_argument("--measure-osc", type=int, metavar="GPIO",
                    help="CH 15 신호 핀을 이 GPIO(BCM 번호)에 듀폰선으로 연결하고 실제 시계를 재서 저장")
    ap.add_argument("--park-and-shutdown", action="store_true", help="천천히 앉힌 뒤 서보 힘을 끄고 라즈베리파이를 종료")
    ap.add_argument("--no-poweroff", action="store_true", help="--park-and-shutdown 에서 라즈베리파이는 끄지 않음")
    ap.add_argument("--no-soft-start", action="store_true", help="(시험용) 부드러운 시작을 끔")
    ap.add_argument("--allow-standup", action="store_true",
                    help="(v6.2부터 기본값이라 생략 가능) 넘어졌을 때 일어서기 시도")
    ap.add_argument("--no-standup", action="store_true",
                    help="넘어졌을 때 일어서지 않고 바로 서보 힘을 끔")
    args = ap.parse_args()

    if args.set_trim or args.set_sign or args.set_osc:
        cal = ServoCalibration.load(args.calib)
        if args.set_trim:
            ch, us = int(args.set_trim[0]), float(args.set_trim[1])
            cal.trim_us[ch] = us
        if args.set_sign:
            ch, sg = int(args.set_sign[0]), float(args.set_sign[1])
            cal.sign[ch] = 1.0 if sg > 0 else -1.0
            cal.sign_bench_verified[ch] = True
        if args.set_osc:
            cal.pca9685_osc_hz = float(args.set_osc)
        print(f"[v6.1] saved {cal.save(args.calib)}")
        return

    if args.self_test or args.loopback_test:
        if args.self_test and args.loopback_test:
            st = run_self_test(args.app, quiet=True)
            lb = run_loopback_test(args.app, quiet=True)
            print(json.dumps({"self_test": st, "loopback_test": lb}, indent=2))
        elif args.self_test:
            run_self_test(args.app)
        else:
            run_loopback_test(args.app)
        return

    bus: I2CBusInterface = VirtualI2CBus() if args.virtual else SMBusI2CAdapter(args.i2c_bus)
    led = EmeraldLEDDriver(virtual=bus.is_virtual)
    cal = ServoCalibration.load(args.calib)
    try:
        if args.measure_osc is not None:
            pca = PCA9685Driver(bus, calib=ServoCalibration())  # 25 MHz 가정으로 설정 후 측정
            pre = pca.initialize()
            # 비어 있는 CH 15에 50% 듀티 신호를 내보내고 그 신호 핀을 GPIO로 잰다
            bus.write_i2c_block_data(I2C_ADDR_PCA9685, PCA9685_LED0_ON_L + 4 * 15, [0x00, 0x00, 0x00, 0x08])
            period = measure_pwm_period_us_gpio(args.measure_osc)
            cal.pca9685_osc_hz = osc_hz_from_measured_period(period, pre)
            print(f"[v6.1] measured period {period:.1f} us -> osc {cal.pca9685_osc_hz/1e6:.3f} MHz; saved {cal.save(args.calib)}")
            return
        if args.park_and_shutdown:
            run_park_and_shutdown(bus, args.app, poweroff=not args.no_poweroff, calib=cal)
            return
        if args.center_servos:
            run_center_servos(bus, hold_s=0.0 if args.virtual else 30.0, calib=cal)
            return
        if args.test_channel is not None:
            run_test_channel(bus, args.test_channel, calib=cal)
            return
        if args.check_wiring:
            rep = run_check_wiring(bus, led=led)
            if not rep["ok"]:
                sys.exit(1)
            return

        eye = UnstillOpticalEyeEngineV6()
        if args.privacy_lock:
            eye.set_privacy_lock(True)
        rt = PCA9685HardwareRuntime(
            app_path=args.app,
            bus=bus,
            led=led,
            eye=eye,
            initial_skill=args.skill,
            cmd_vx=args.vx,
            cmd_vyaw=args.vyaw,
            realtime_sleep=not bus.is_virtual,
            calib=cal,
            soft_start=not args.no_soft_start,
            allow_standup=not args.no_standup,
        )
        signal.signal(signal.SIGINT, rt.request_stop)
        signal.signal(signal.SIGTERM, rt.request_stop)
        print(
            f"[v6.0 Hardware] Loaded {args.app.name} ({rt.control_hz} Hz, obs={rt.bundle_info['obs_dim']}D IMU-only) | "
            f"Parity=({rt.bundle_info['max_obs_diff']:.2e}, {rt.bundle_info['max_target_diff']:.2e}) | "
            f"I2C={'virtual' if bus.is_virtual else f'/dev/i2c-{args.i2c_bus}'} | LED={led.backend}"
        )
        tel = rt.run_loop(max_ticks=args.max_ticks)
        print(
            f"[v6.0 Shutdown Clean] {tel.cycles_completed} ticks | mean={tel.mean_compute_ms:.3f} ms | "
            "All 15 PCA9685 PWM outputs disabled."
        )
    finally:
        led.close()
        bus.close()


if __name__ == "__main__":
    main()
