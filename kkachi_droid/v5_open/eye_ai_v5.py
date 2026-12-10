"""
KKACHI-Droid v5.1 — On-Device Optical Eye Intelligence (`UNSTILL-Optics` M2 + `SafeEdge` M4)
============================================================================================
Drives the real Ø26.0mm SK16 10-blade metal mechanical iris (`GPIO13` 50 Hz hardware PWM),
3-DOF anticipatory Gaze Cueing (`neck_yaw`, `neck_pitch`, `head_roll`), 8x8 `VL53L8CX`
desk-cliff hardware brake (`WALK_INHIBIT`), and 0-Byte local privacy wellness estimation.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence


@dataclass
class EyeTelemetry:
    iris_openness: float          # 0.0 (100% physical metal shutter locked!) .. 1.0 (f/1.6 wide open)
    pwm_pulse_us: int             # 900 us (closed lock) .. 2100 us (wide open) for GH-S37D on GPIO13
    privacy_shutter_locked: bool  # True = physical metal blades block 100% of photons
    cliff_inhibit: bool           # True = 8x8 ToF detected desk drop > 65 mm -> immediate brake!
    gaze_lead_rad: tuple[float, float, float]  # (neck_yaw, neck_pitch, head_roll) anticipatory cue
    wellness_posture_ok: bool     # Local 8x8 ToF + PiCam3 non-identifying posture state (0-Byte cloud)


def apply_cliff_walk_inhibit(cmd_vx: float, cliff_inhibit: bool) -> float:
    """Emergency Desk-Cliff Walk-Inhibit Brake: clamps forward velocity vx <= 0.0 on cliff drop."""
    if cliff_inhibit:
        return min(0.0, float(cmd_vx))
    return float(cmd_vx)


class UnstillOpticalEyeEngine:
    """Deterministic 50-100 Hz controller shared 1:1 between simulation studio and Radxa/Pi Zero."""

    PWM_CLOSED_US = 900
    PWM_OPEN_US = 2100
    CLIFF_DROP_THRESHOLD_M = 0.42  # Normal forward-downward desk plane range ~0.22-0.34m

    def __init__(self) -> None:
        self.iris_pos = 0.72
        self.privacy_locked = False
        self.blink_timer = 0.0
        self.next_blink_s = 3.4

    def set_privacy_lock(self, locked: bool) -> None:
        self.privacy_locked = bool(locked)

    @staticmethod
    def clamp_vx_for_cliff(cmd_vx: float, cliff_inhibit: bool) -> float:
        return apply_cliff_walk_inhibit(cmd_vx, cliff_inhibit)

    def step(
        self,
        dt: float,
        t_s: float,
        cmd_vx: float,
        cmd_vyaw: float,
        active_skill: str,
        voice_envelope: float = 0.0,
        ambient_lux: float = 280.0,
        tof_8x8_m: Sequence[Sequence[float]] | None = None,
    ) -> EyeTelemetry:
        # 1. 8x8 VL53L8CX Desk-Cliff Interlock (bottom two rows scan desk surface ahead)
        cliff = False
        posture_ok = True
        if tof_8x8_m is not None and len(tof_8x8_m) == 8:
            bottom_rows = [float(d) for row in tof_8x8_m[6:8] for d in row]
            if bottom_rows and (sum(1 for d in bottom_rows if d > self.CLIFF_DROP_THRESHOLD_M) >= 4):
                cliff = True
            center_zone = [float(tof_8x8_m[r][c]) for r in (2, 3, 4) for c in (2, 3, 4, 5)]
            mean_user_d = sum(center_zone) / max(1, len(center_zone))
            posture_ok = bool(not (0.12 < mean_user_d < 0.32))  # alerts turtle-neck leaning too close

        # 2. SK16 10-Blade Metal Mechanical Iris Target (Physical Privacy + HDR + Optical Lip-Sync)
        if self.privacy_locked:
            target_iris = 0.0
        else:
            # Ambient HDR base aperture (smaller in harsh sunlight, wider indoors)
            hdr_base = max(0.32, min(0.85, 0.92 - 0.14 * math.log10(max(10.0, ambient_lux))))
            # Skill emotional dilation
            emo_delta = {
                "curious_greet": +0.18,
                "soccer_kick": +0.14,
                "roller_skate_glide": +0.12,
                "scholar_bow": -0.15,
                "wing_hug_deliver": +0.10,
                "standup": +0.20,
            }.get(active_skill, 0.0)
            # Optical Lip-Sync: real metal iris breathes with voice synth amplitude!
            lipsync = 0.22 * max(0.0, min(1.0, voice_envelope)) * (0.6 + 0.4 * math.sin(24.0 * t_s))
            # Natural organic blink every ~3.4 s
            self.blink_timer += dt
            blink_mul = 1.0
            if self.blink_timer >= self.next_blink_s:
                phase = (self.blink_timer - self.next_blink_s) / 0.14
                if phase < 1.0:
                    blink_mul = abs(2.0 * phase - 1.0)
                else:
                    self.blink_timer = 0.0
                    self.next_blink_s = 2.9 + 0.9 * abs(math.sin(t_s * 1.7))
            target_iris = max(0.08, min(1.0, (hdr_base + emo_delta + lipsync) * blink_mul))
            if cliff:
                target_iris = 1.0  # Startled wide-eye dilation on cliff stop!

        # 120 ms fast mechanical iris slew limit
        max_step = dt / 0.11
        err = target_iris - self.iris_pos
        self.iris_pos += max(-max_step, min(max_step, err))
        self.iris_pos = max(0.0, min(1.0, self.iris_pos))

        pwm_us = int(round(self.PWM_CLOSED_US + self.iris_pos * (self.PWM_OPEN_US - self.PWM_CLOSED_US)))
        pwm_us = max(self.PWM_CLOSED_US, min(self.PWM_OPEN_US, pwm_us))

        # 3. Active 3-DOF Gaze Cueing (robot looks where it intends to move 180ms BEFORE body turns!)
        if self.privacy_locked:
            gaze = (0.0, 0.32, 0.0)  # Polite downward sleep bow when shutter locked
        elif cliff:
            gaze = (0.0, 0.42, 0.22)  # Looks straight down at the cliff edge!
        else:
            lead_yaw = max(-0.65, min(0.65, 0.55 * cmd_vyaw))
            lead_pitch = -0.10 * cmd_vx + 0.04 * math.sin(2.2 * t_s)
            # Signature cute Korean Magpie head_roll curiosity tilt!
            lead_roll = 0.24 * cmd_vyaw + 0.06 * math.sin(1.6 * t_s)
            gaze = (lead_yaw, lead_pitch, lead_roll)

        return EyeTelemetry(
            iris_openness=round(self.iris_pos, 4),
            pwm_pulse_us=pwm_us,
            privacy_shutter_locked=bool(self.iris_pos <= 0.02 and self.privacy_locked),
            cliff_inhibit=bool(cliff),
            gaze_lead_rad=gaze,
            wellness_posture_ok=posture_ok,
        )
