"""
KKACHI-Droid v2.0 — Jumper-Grade Servo Torque-Speed & Thermal Actuator Model
============================================================================
Loads exact torque-speed + first-order winding thermal derating parameters from
`kkachi_droid/hardware/motor_config.yaml` (no duplicated hardcoded constants!).
"""

from __future__ import annotations

import math
import pathlib
from dataclasses import dataclass

import numpy as np
import yaml

ROOT_DIR = pathlib.Path(__file__).resolve().parent.parent
MOTOR_CONFIG_PATH = ROOT_DIR / "hardware" / "motor_config.yaml"


@dataclass(frozen=True)
class JointServoProfile:
    plateau: np.ndarray        # [16] N*m
    corner: np.ndarray         # [16] rad/s
    decay: np.ndarray          # [16] rad/s
    cutoff: np.ndarray         # [16] rad/s
    continuous: np.ndarray     # [16] N*m
    thermal_tau: np.ndarray    # [16] s
    default_kp: np.ndarray     # [16] N*m/rad
    default_kd: np.ndarray     # [16] N*m*s/rad
    ramp_kp: np.ndarray        # [16] N*m/rad
    ramp_kd: np.ndarray        # [16] N*m*s/rad


def load_servo_profile(
    joint_names: list[str],
    config_path: pathlib.Path = MOTOR_CONFIG_PATH,
) -> JointServoProfile:
    doc = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    motors = doc["motors"]
    rpm = 2.0 * math.pi / 60.0

    # Map each joint name -> motor block
    by_joint: dict[str, dict] = {}
    for _, block in motors.items():
        for j in block["applies_to"]:
            by_joint[j] = block

    n = len(joint_names)
    plateau = np.zeros(n, dtype=np.float64)
    corner = np.zeros(n, dtype=np.float64)
    decay = np.zeros(n, dtype=np.float64)
    cutoff = np.zeros(n, dtype=np.float64)
    continuous = np.zeros(n, dtype=np.float64)
    thermal_tau = np.zeros(n, dtype=np.float64)
    default_kp = np.zeros(n, dtype=np.float64)
    default_kd = np.zeros(n, dtype=np.float64)
    ramp_kp = np.zeros(n, dtype=np.float64)
    ramp_kd = np.zeros(n, dtype=np.float64)

    for i, jname in enumerate(joint_names):
        if jname not in by_joint:
            raise ValueError(f"{config_path}: no motor block covers joint '{jname}'")
        blk = by_joint[jname]
        ts = blk["torque_speed"]
        ctrl = blk["control"]
        if ts.get("model") != "exp_decay_with_cutoff":
            raise ValueError(f"{config_path}: unsupported torque_speed.model={ts.get('model')!r}")
        p = float(ts["plateau_torque_nm"])
        c = float(ts["thermal_continuous_torque_nm"])
        pdur = float(ts["peak_duration_s"])
        plateau[i] = p
        corner[i] = float(ts["corner_speed_rpm"]) * rpm
        decay[i] = float(ts["decay_speed_rpm"]) * rpm
        cutoff[i] = float(ts["cutoff_speed_rpm"]) * rpm
        continuous[i] = c
        thermal_tau[i] = pdur / math.log(1.0 / (1.0 - (c / p) ** 2))
        default_kp[i] = float(ctrl["sim_stiffness_nm_per_rad"])
        default_kd[i] = float(ctrl["sim_damping_nm_s_per_rad"])
        ramp_kp[i] = float(ctrl["ramp_kp"])
        ramp_kd[i] = float(ctrl["ramp_kd"])

    return JointServoProfile(
        plateau=plateau,
        corner=corner,
        decay=decay,
        cutoff=cutoff,
        continuous=continuous,
        thermal_tau=thermal_tau,
        default_kp=default_kp,
        default_kd=default_kd,
        ramp_kp=ramp_kp,
        ramp_kd=ramp_kd,
    )


class ServoCurveActuator:
    """Stateful 500 Hz PD + measured torque-speed curve + first-order thermal derater."""

    def __init__(self, profile: JointServoProfile, sim_dt: float = 0.002) -> None:
        self.profile = profile
        self.sim_dt = float(sim_dt)
        self.thermal = np.zeros_like(profile.plateau)
        self.last_torque = np.zeros_like(profile.plateau)
        self.last_saturated = np.zeros(len(profile.plateau), dtype=bool)

    def reset(self) -> None:
        self.thermal[:] = 0.0
        self.last_torque[:] = 0.0
        self.last_saturated[:] = False

    def compute_torque(
        self,
        q: np.ndarray,
        qd: np.ndarray,
        q_target: np.ndarray,
        kp: np.ndarray,
        kd: np.ndarray,
        strength_scale: np.ndarray | float = 1.0,
    ) -> np.ndarray:
        p = self.profile
        tau_pd = kp * (q_target - q) - kd * qd

        w = np.abs(qd)
        excess = np.maximum(0.0, w - p.corner)
        curve_lim = p.plateau * np.exp(-excess / p.decay)
        curve_lim = np.where(w >= p.cutoff, 0.0, curve_lim)

        # Thermal trip point at theta >= 1.0 derates peak plateau down to continuous rating
        hot_cap = np.where(self.thermal >= 1.0, p.continuous, p.plateau)
        lim = np.minimum(curve_lim, hot_cap) * strength_scale

        tau = np.clip(tau_pd, -lim, lim)
        self.last_saturated = np.abs(tau_pd) > (lim + 1e-6)
        self.last_torque = tau

        steady = (tau / p.continuous) ** 2
        self.thermal += (steady - self.thermal) * (self.sim_dt / p.thermal_tau)
        np.maximum(self.thermal, 0.0, out=self.thermal)
        return tau
