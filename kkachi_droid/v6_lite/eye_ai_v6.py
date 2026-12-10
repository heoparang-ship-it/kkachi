"""
KKACHI-Droid v6.0 Ultra-Low-Cost — On-Device Optical Eye Intelligence (`UNSTILL-Optics` + `SafeEdge`)
=====================================================================================================
Drives the real Ø26.0mm SK16 10-blade metal mechanical iris via `PCA9685 CH 14` (`900..2100 us`
50 Hz hardware PWM -> `GH-S37D` 3.7g micro servo), 3-DOF anticipatory Gaze Cueing (`neck_yaw`,
`neck_pitch`, `head_roll`), `VL53L0X @0x29` I2C ToF Desk-Cliff Emergency Walk-Inhibit Brake
(`WALK_INHIBIT`), and 0-Byte local privacy shutter lock.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class EyeTelemetry:
    iris_openness: float          # 0.0 (100% physical metal shutter locked!) .. 1.0 (f/1.6 wide open)
    pwm_pulse_us: int             # 900 us (closed lock) .. 2100 us (wide open) on PCA9685 CH 14
    pca9685_channel: int          # 14 (GH-S37D -> SK16 10-blade metal iris)
    privacy_shutter_locked: bool  # True = physical metal blades block 100% of photons
    cliff_inhibit: bool           # True = VL53L0X detected desk edge drop -> immediate vx <= 0 brake!
    tof_dist_mm: int              # Latest VL53L0X single-zone forward-downward ToF reading (mm)
    gaze_lead_rad: tuple[float, float, float]  # (neck_yaw, neck_pitch, head_roll) anticipatory cue
    wellness_posture_ok: bool     # Local non-identifying range proximity indicator (0-Byte cloud)


def apply_cliff_walk_inhibit(cmd_vx: float, cliff_inhibit: bool) -> float:
    """Emergency Desk-Cliff Walk-Inhibit Brake: clamps forward velocity vx <= 0.0 on cliff drop."""
    if cliff_inhibit:
        return min(0.0, float(cmd_vx))
    return float(cmd_vx)


class UnstillOpticalEyeEngineV6:
    """Deterministic 50 Hz optical eye & cliff-brake controller shared 1:1 between sim and Pi Zero 2 WH."""

    PCA9685_IRIS_CH = 14
    PWM_CLOSED_US = 900
    PWM_OPEN_US = 2100
    CLIFF_DROP_THRESHOLD_M = 0.42   # Normal forward-downward desk plane range ~0.20-0.34 m
    CLIFF_RELEASE_THRESHOLD_M = 0.38  # Hysteresis release threshold

    def __init__(self) -> None:
        self.iris_pos = 0.74
        self.privacy_locked = False
        self.blink_timer = 0.0
        self.next_blink_s = 3.4
        self._cliff_latched = False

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
        tof_dist_m: float | None = None,
    ) -> EyeTelemetry:
        # 1. VL53L0X @0x29 Desk-Cliff Emergency Walk-Inhibit Interlock
        if tof_dist_m is not None:
            d_m = float(tof_dist_m)
            if d_m > self.CLIFF_DROP_THRESHOLD_M:
                self._cliff_latched = True
            elif d_m < self.CLIFF_RELEASE_THRESHOLD_M:
                self._cliff_latched = False
            tof_mm = int(round(max(0.0, min(8190.0, d_m * 1000.0))))
            posture_ok = bool(not (0.06 < d_m < 0.14))
        else:
            self._cliff_latched = False
            tof_mm = 260
            posture_ok = True

        cliff = self._cliff_latched

        # 2. SK16 10-Blade Metal Mechanical Iris Target (Physical Privacy + HDR + Optical Lip-Sync)
        if self.privacy_locked:
            target_iris = 0.0
        else:
            hdr_base = max(0.32, min(0.86, 0.92 - 0.14 * math.log10(max(10.0, ambient_lux))))
            emo_delta = {
                "curious_greet": +0.18,
                "soccer_kick": +0.14,
                "roller_skate_glide": +0.12,
                "scholar_bow": -0.15,
                "wing_hug_deliver": +0.10,
                "standup": +0.20,
                "kkachi_dance": +0.10,
            }.get(active_skill, 0.0)
            lipsync = 0.22 * max(0.0, min(1.0, voice_envelope)) * (0.6 + 0.4 * math.sin(24.0 * t_s))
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

        # 110 ms fast mechanical iris slew limit
        max_step = dt / 0.11
        err = target_iris - self.iris_pos
        self.iris_pos += max(-max_step, min(max_step, err))
        self.iris_pos = max(0.0, min(1.0, self.iris_pos))

        pwm_us = int(round(self.PWM_CLOSED_US + self.iris_pos * (self.PWM_OPEN_US - self.PWM_CLOSED_US)))
        pwm_us = max(self.PWM_CLOSED_US, min(self.PWM_OPEN_US, pwm_us))

        # 3. Active 3-DOF Gaze Cueing
        if self.privacy_locked:
            gaze = (0.0, 0.32, 0.0)
        elif cliff:
            gaze = (0.0, 0.42, 0.22)
        else:
            lead_yaw = max(-0.65, min(0.65, 0.55 * cmd_vyaw))
            lead_pitch = -0.10 * cmd_vx + 0.04 * math.sin(2.2 * t_s)
            lead_roll = 0.24 * cmd_vyaw + 0.06 * math.sin(1.6 * t_s)
            gaze = (lead_yaw, lead_pitch, lead_roll)

        return EyeTelemetry(
            iris_openness=round(self.iris_pos, 4),
            pwm_pulse_us=pwm_us,
            pca9685_channel=self.PCA9685_IRIS_CH,
            privacy_shutter_locked=bool(self.iris_pos <= 0.02 and self.privacy_locked),
            cliff_inhibit=bool(cliff),
            tof_dist_mm=tof_mm,
            gaze_lead_rad=gaze,
            wellness_posture_ok=posture_ok,
        )


# Backwards-friendly alias
UnstillOpticalEyeEngine = UnstillOpticalEyeEngineV6
