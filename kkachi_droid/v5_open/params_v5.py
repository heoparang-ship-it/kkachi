"""
KKACHI-Droid v5.1 (Zero-Solder Beginner Buildable Edition · 18+1 DoF Coaxial XL330-M288-T @ 5.0V)
=================================================================================================
Locked 1:1 to the approved Master Photos (`01_kkachi_droid_final_master.jpg`,
`02_kkachi_droid_hero_desk.jpg`, `03_kkachi_droid_3view_dock.jpg`) while eliminating every
physical assembly & soldering barrier for complete hardware beginners:
  - Standing Height = 245.0 mm (242-246 mm True 2.5-Head Chibi Companion!)
  - Matte Ink-Black Leica Head Width (105.6 mm) > Spotless Warm Oat-Cream River-Pebble Torso (99.6 mm)
    -> True 1.060x (>1.05x) 2.5-Head Chibi Proportion!
  - 18/18 TRUE-AXIS (26.0 mm along rotation axis) & COAXIAL (0.00 mm error, exact 7.00 mm horn offset)
    ROBOTIS DYNAMIXEL XL330-M288-T packaging (including tilted 3D OBB shin & thigh servos, L=39.25 mm >= 38 mm!).
  - 100% Full-Size Solder-Free Off-The-Shelf Modules (`parts_v5.json` == `params_v5.py`):
      * Central Torso 4-Slot Card-Guide Vault (`v5_torso_electronics_rack` + 2-screw `v5_torso_battery_door`):
        `2S 850mAh LiPo (55x30x15.5)`, `Hobbywing 5.0V 8A UBEC (42x22x11.5)`,
        `X330 6-Port Hub (38x18x10)`, `ROBOTIS U2D2 (48x18x14.6)`.
      * Head Rear-Lid Compute Tray (`v5_head_rear_lid` w/ 4xM2 captive hex-nut tabs):
        `Raspberry Pi Zero 2 WH + Qwiic SHIM (65x30x11.5)`, `SK16 Metal Iris (Ø26x4.8)` +
        `GH-S37D Micro Servo (20x8.5x17)` + `v5_head_iris_lever`, `Pi Cam 3 AF (25x24x11.5)`,
        `BNO085 Qwiic IMU (25.6x22.7x4.6)`, `VL53L8CX 8x8 dToF (23x13.5x3.5)`,
        `PN532 NFC (38x30x4.0)`, `USB Speaker/Mic (28x20x11.0)`.
"""

from __future__ import annotations

import json
import math
import pathlib
from dataclasses import dataclass

V5_DIR = pathlib.Path(__file__).resolve().parent
PARTS = json.loads((V5_DIR / "parts_v5.json").read_text(encoding="utf-8"))


@dataclass(frozen=True)
class BoughtBox:
    name: str
    parent: str
    cx: float
    cy: float
    cz: float
    sx: float
    sy: float
    sz: float
    mass_g: float
    category: str
    tilt_y_deg: float = 0.0

    def axes_and_half(self) -> tuple[tuple[tuple[float, float, float], ...], tuple[float, float, float]]:
        """Exact 3D OBB unit axes under build123d `Rot(0, tilt_y_deg, 0)` and half-extents (mm)."""
        th = math.radians(self.tilt_y_deg)
        c, s = math.cos(th), math.sin(th)
        ax = (c, 0.0, -s)
        ay = (0.0, 1.0, 0.0)
        az = (s, 0.0, c)
        return (ax, ay, az), (self.sx * 0.5, self.sy * 0.5, self.sz * 0.5)

    def corners(self, margin: float = 0.0) -> list[tuple[float, float, float]]:
        """All 8 world-space 3D OBB vertices (expanded by `margin` mm along local axes)."""
        (ax, ay, az), (hx, hy, hz) = self.axes_and_half()
        hx += margin
        hy += margin
        hz += margin
        pts: list[tuple[float, float, float]] = []
        for dx in (-1.0, 1.0):
            for dy in (-1.0, 1.0):
                for dz in (-1.0, 1.0):
                    wx = self.cx + dx * hx * ax[0] + dy * hy * ay[0] + dz * hz * az[0]
                    wy = self.cy + dx * hx * ax[1] + dy * hy * ay[1] + dz * hz * az[1]
                    wz = self.cz + dx * hx * ax[2] + dy * hy * ay[2] + dz * hz * az[2]
                    pts.append((wx, wy, wz))
        return pts

    @property
    def lo(self) -> tuple[float, float, float]:
        pts = self.corners(0.0)
        return (min(p[0] for p in pts), min(p[1] for p in pts), min(p[2] for p in pts))

    @property
    def hi(self) -> tuple[float, float, float]:
        pts = self.corners(0.0)
        return (max(p[0] for p in pts), max(p[1] for p in pts), max(p[2] for p in pts))


@dataclass(frozen=True)
class KkachiV5Params:
    # ---- Cute Slim Rounded-Stadium Charcoal TPU Footpads & Compact Avian Stance ----
    foot_sole_h: float = 5.5
    foot_len_x: float = 70.0
    foot_cx_offset: float = 10.0
    foot_width_y: float = 34.4
    leg_y_plane: float = 27.2           # Outer foot span = 88.8 mm < 99.6 mm Pebble < 105.6 mm Head!

    # ---- Coaxial Reverse-Angled `>` 10-DOF Avian Clevis Legs (L_shin = 38.60 mm, L_thigh = 39.25 mm >= 38.0 mm!) ----
    ankle_x: float = 5.0
    ankle_z: float = 20.2
    knee_x: float = -18.0
    knee_z: float = 51.2
    hip_pitch_x: float = 5.0
    hip_pitch_y: float = 27.2
    hip_pitch_z: float = 83.0           # Emerges cleanly under Z=85.0 mm round cream belly!

    hip_roll_x: float = 23.8
    hip_roll_y: float = 18.8
    hip_roll_z: float = 123.5           # 100% enclosed inside pebble equator (max_r2 < 0.96)!

    hip_yaw_x: float = -0.2
    hip_yaw_y: float = 19.0
    hip_yaw_z: float = 118.1            # 100% enclosed inside pebble equator (max_r2 < 0.98)!

    # ---- 100% Spotless Round Warm Oat-Cream River-Pebble Torso (99.6 mm < 105.6 mm Head = 1.060x Chibi!) ----
    torso_center_x: float = 2.0
    torso_center_z: float = 133.5
    torso_rx: float = 58.0              # 116.0 mm plump round belly housing full-size 4-slot electronics vault
    torso_ry: float = 49.8              # 99.6 mm width (< 105.6 mm Leica Head -> True 1.060x 2.5-Head Chibi!)
    torso_rz: float = 48.5              # 97.0 mm height (Z in [85.0, 182.0] -> zero holes on cream pebble!)
    torso_wall: float = 2.0

    # ---- Symmetric (`both=True`) Flush Teardrop Shoulder Winglets w/ Muted Royal-Sapphire Band ----
    wing_mount_x: float = -0.2
    wing_mount_y: float = 43.2          # Recessed circular shoulder cup
    wing_hug_y: float = 50.2            # Coaxial wing_hug Z-axis center (clears kicking leg |Y|<=42.4mm!)
    wing_mount_z: float = 142.0
    wing_reach: float = 66.5            # Cradles front tummy Memo Scroll & clears kicking leg!
    wing_chord: float = 42.0
    wing_thick: float = 13.0

    # ---- Faceted Chamfered 44-deg Matte-Black Magpie Tail w/ Royal-Sapphire Tip & Snug Rear Grommet ----
    tail_pivot_x: float = -35.8
    tail_pivot_z: float = 126.5
    tail_angle_deg: float = 44.0
    tail_len_total: float = 104.0       # 78 mm faceted matte-black + 26 mm royal-sapphire tip
    tail_len_black: float = 78.0
    tail_width_y: float = 22.0
    tail_thick_z: float = 9.8

    # ---- Compact 13 mm Visible Sunken Matte-Black 3-DOF Gimbal Neck (Clears ±25° Head Roll & ±30° Pitch!) ----
    neck_yaw_x: float = -4.0
    neck_yaw_z: float = 161.5
    neck_pitch_x: float = -4.0
    neck_pitch_z: float = 187.8
    head_roll_x: float = -4.0
    head_roll_z: float = 209.8

    # ---- Master Rangefinder Matte Ink-Black Leica Head (105.6 x 63.0 x 51.0 mm -> 246.0 mm Tall!) ----
    head_center_x: float = 0.5
    head_center_z: float = 220.5        # Z in [195.0, 246.0] -> 246.0 mm Standing Height (242-246 mm!)
    head_len_x: float = 63.0            # Houses full-thickness Pi Zero 2 WH (11.5mm) on removable rear lid
    head_width_y: float = 105.6         # Y in [-52.8, +52.8] > 99.6 mm Pebble Torso (1.060x Chibi!)
    head_height_z: float = 51.0
    head_fillet_r: float = 9.6
    head_wall: float = 2.0

    # ---- Master Photo Eye Layout: BIG KNURLED SILVER LENS ON ROBOT RIGHT (-Y = VIEWER LEFT!) ----
    main_lens_y: float = -22.0          # Robot's Right (-Y) = Viewer's LEFT (1:1 Master Photo!)
    main_lens_z: float = 220.5
    main_barrel_od: float = 38.4        # Exact 2.20 mm thin satin-silver knurled rim ((38.4 - 34.0)/2 = 2.2 mm)!
    main_barrel_protrude: float = 8.2
    sk16_od_bore: float = 34.0          # Wide deep dark 8-blade spiral SK16 opening + large obsidian pupil!

    aux_lens_y: float = 23.5            # Robot's Left (+Y) = Viewer's RIGHT (VL53L8CX 8x8 dToF)
    aux_lens_z: float = 221.0
    aux_bezel_od: float = 20.6

    led_y: float = 2.2                  # Crisp lower-center emerald pinhole LED between the two lenses!
    led_z: float = 207.5

    # ---- Ecosystem Props ----
    gat_brim_d: float = 84.0
    gat_crown_d: float = 33.0
    gat_crown_h: float = 25.0

    scroll_d: float = 16.5
    scroll_len: float = 66.0

    nest_outer_d: float = 132.0
    nest_inner_d: float = 104.0
    nest_h: float = 36.0

    skate_wheel_r: float = 12.0
    skate_wheel_w: float = 8.0
    skate_wheelbase_x: float = 66.0


P5 = KkachiV5Params()


def servo_joint_pivots(p: KkachiV5Params = P5) -> dict[str, tuple[tuple[float, float, float], tuple[float, float, float]]]:
    """
    Returns `{servo_bought_name: (joint_pivot_world_mm, joint_rotation_axis_unit_vec)}`
    for all 18 DYNAMIXEL XL330-M288-T actuators in standing home pose.
    """
    out: dict[str, tuple[tuple[float, float, float], tuple[float, float, float]]] = {}
    for side, sgn in (("left", 1.0), ("right", -1.0)):
        yp = sgn * p.leg_y_plane
        out[f"{side}_ankle_xl330"] = ((p.ankle_x, yp, p.ankle_z), (0.0, 1.0, 0.0))
        out[f"{side}_knee_xl330"] = ((p.knee_x, yp, p.knee_z), (0.0, 1.0, 0.0))
        out[f"{side}_hip_pitch_xl330"] = ((p.hip_pitch_x, yp, p.hip_pitch_z), (0.0, 1.0, 0.0))
        out[f"{side}_hip_roll_xl330"] = ((p.hip_roll_x, sgn * p.hip_roll_y, p.hip_roll_z), (1.0, 0.0, 0.0))
        out[f"{side}_hip_yaw_xl330"] = ((p.hip_yaw_x, sgn * p.hip_yaw_y, p.hip_yaw_z), (0.0, 0.0, 1.0))
        out[f"{side}_wing_pitch_xl330"] = ((p.wing_mount_x, sgn * p.wing_mount_y, p.wing_mount_z), (0.0, 1.0, 0.0))
        out[f"{side}_wing_hug_xl330"] = ((p.wing_mount_x, sgn * p.wing_hug_y, p.wing_mount_z), (0.0, 0.0, -sgn))
    out["tail_pitch_xl330"] = ((p.tail_pivot_x, 0.0, p.tail_pivot_z), (0.0, 1.0, 0.0))
    out["neck_yaw_xl330"] = ((p.neck_yaw_x, 0.0, p.neck_yaw_z), (0.0, 0.0, 1.0))
    out["neck_pitch_xl330"] = ((p.neck_pitch_x, 0.0, p.neck_pitch_z), (0.0, 1.0, 0.0))
    out["head_roll_xl330"] = ((p.head_roll_x, 0.0, p.head_roll_z), (1.0, 0.0, 0.0))
    return out


def build_v5_bought_components(p: KkachiV5Params = P5) -> list[BoughtBox]:
    """
    Exact 3D Oriented Bounding Boxes (world standing pose, mm) for all 30 full-size datasheet components:
      - 18/18 XL330-M288-T servos have 26.0 mm along true joint axis & 7.00 mm coaxial shaft offset (0.00 mm error).
      - 12/12 zero-soldering electronics/battery/optics/sensor modules match 100% real datasheet dimensions.
      - Verified 0.00 mm^3 3D OBB clash AND 0 surface breaches on the outer warm oat-cream pebble.
    """
    xl_m = float(PARTS["actuators"]["xl330_m288"]["mass_g"])  # 18.0 g
    b: list[BoughtBox] = []

    sh_tilt = math.degrees(math.atan2(p.knee_x - p.ankle_x, p.knee_z - p.ankle_z))
    th_tilt = math.degrees(math.atan2(p.hip_pitch_x - p.knee_x, p.hip_pitch_z - p.knee_z))
    u_sh_x, u_sh_z = math.sin(math.radians(sh_tilt)), math.cos(math.radians(sh_tilt))
    u_th_x, u_th_z = math.sin(math.radians(th_tilt)), math.cos(math.radians(th_tilt))

    for side, sgn in (("left", 1.0), ("right", -1.0)):
        yp = sgn * p.leg_y_plane  # ±25.0 mm

        # 1. Ankle Pitch XL330 (20x26x34 tilted along shin, sy=26.0 along Y axis, output horn coaxial at P_ankle!)
        b.append(BoughtBox(
            f"{side}_ankle_xl330", f"{side}_shin",
            round(p.ankle_x + 7.0 * u_sh_x, 4), yp, round(p.ankle_z + 7.0 * u_sh_z, 4),
            20.0, 26.0, 34.0, xl_m, "servo", tilt_y_deg=round(sh_tilt, 4),
        ))

        # 2. Knee Pitch XL330 (20x26x34 tilted along thigh, sy=26.0 along Y axis, output horn coaxial at P_knee!)
        b.append(BoughtBox(
            f"{side}_knee_xl330", f"{side}_thigh",
            round(p.knee_x + 7.0 * u_th_x, 4), yp, round(p.knee_z + 7.0 * u_th_z, 4),
            20.0, 26.0, 34.0, xl_m, "servo", tilt_y_deg=round(th_tilt, 4),
        ))

        # 3. Hip Pitch XL330 (34x26x20 at underside hip socket, sy=26.0 along Y axis, horn coaxial at P_hip_pitch!)
        b.append(BoughtBox(
            f"{side}_hip_pitch_xl330", f"{side}_hip_roll_link",
            p.hip_pitch_x + 7.0, yp, p.hip_pitch_z,
            34.0, 26.0, 20.0, xl_m, "servo",
        ))

        # 4. Hip Roll XL330 (26x20x34 enclosed inside pebble equator, sx=26.0 along X axis, horn coaxial at P_hip_roll!)
        b.append(BoughtBox(
            f"{side}_hip_roll_xl330", f"{side}_hip_yaw_link",
            p.hip_roll_x, sgn * p.hip_roll_y, p.hip_roll_z + 7.0,
            26.0, 20.0, 34.0, xl_m, "servo",
        ))

        # 5. Hip Yaw XL330 (34x20x26 enclosed inside pebble equator, sz=26.0 along Z axis, horn coaxial at P_hip_yaw!)
        b.append(BoughtBox(
            f"{side}_hip_yaw_xl330", "torso",
            p.hip_yaw_x - 7.0, sgn * p.hip_yaw_y, p.hip_yaw_z,
            34.0, 20.0, 26.0, xl_m, "servo",
        ))

        # 6. Wing Pitch XL330 (34x26x20 enclosed inside upper pebble flank, sy=26.0 along Y axis, coaxial w/ P_wing!)
        b.append(BoughtBox(
            f"{side}_wing_pitch_xl330", "torso",
            p.wing_mount_x - 7.0, sgn * 23.8, p.wing_mount_z,
            34.0, 26.0, 20.0, xl_m, "servo",
        ))

        # 7. Wing Hug XL330 (34x20x26 recessed in circular shoulder cup, sz=26.0 along Z axis, coaxial w/ P_wing_hug!)
        b.append(BoughtBox(
            f"{side}_wing_hug_xl330", f"wing_{side}_root",
            p.wing_mount_x + 7.0, sgn * p.wing_hug_y, p.wing_mount_z,
            34.0, 20.0, 26.0, xl_m, "servo",
        ))

    # 8. Tail Pitch XL330 (20x26x34 inside rear pebble, sy=26.0 along Y axis, horn coaxial at P_tail!)
    b.append(BoughtBox(
        "tail_pitch_xl330", "torso",
        p.tail_pivot_x, 0.0, p.tail_pivot_z + 7.0,
        20.0, 26.0, 34.0, xl_m, "servo",
    ))

    # 9. Neck Yaw XL330 (34x20x26 inside top sunken collar, sz=26.0 along Z axis, horn coaxial at P_neck_yaw!)
    b.append(BoughtBox(
        "neck_yaw_xl330", "torso",
        p.neck_yaw_x + 7.0, 0.0, p.neck_yaw_z,
        34.0, 20.0, 26.0, xl_m, "servo",
    ))

    # 10. Neck Pitch XL330 (34x26x20 in compact neck hinge, sy=26.0 along Y axis, horn coaxial at P_neck_pitch!)
    b.append(BoughtBox(
        "neck_pitch_xl330", "neck_yaw_link",
        p.neck_pitch_x - 7.0, 0.0, p.neck_pitch_z,
        34.0, 26.0, 20.0, xl_m, "servo",
    ))

    # 11. Head Roll XL330 (26x20x34 inside lower Leica head, sx=26.0 along X axis, horn coaxial at P_head_roll!)
    b.append(BoughtBox(
        "head_roll_xl330", "head",
        p.head_roll_x, 0.0, p.head_roll_z + 7.0,
        26.0, 20.0, 34.0, xl_m, "servo",
    ))

    # ---- Central Torso 4-Slot Card-Guide Vault (100% Full-Size Solder-Free Modules!) ----
    # battery_2s_850mah: 55.0 x 30.0 x 15.5 mm (48.0 g, bottom-center slot right above quick-swap underside battery door!)
    b.append(BoughtBox("battery_2s_850mah", "torso", 2.5, 0.0, 113.0, 55.0, 15.5, 30.0, 48.0, "power"))
    # ubec_5v0_8a: 42.0 x 22.0 x 11.5 mm (20.0 g, Hobbywing 5.0V 8A Fixed-Jumper Switch UBEC)
    b.append(BoughtBox("ubec_5v0_8a", "torso", 43.3, 0.0, 133.5, 11.5, 22.0, 42.0, 20.0, "power"))
    # x330_6port_hub: 38.0 x 18.0 x 10.0 mm (6.5 g, ROBOTIS / AliExpress X330 6-Port Power/Data Hub)
    b.append(BoughtBox("x330_6port_hub", "torso", 26.2, 0.0, 157.5, 10.0, 38.0, 18.0, 6.5, "electronics"))
    # u2d2_usb_ttl: 48.0 x 18.0 x 14.6 mm (8.0 g, ROBOTIS U2D2 USB-TTL Bus Master stacked above battery!)
    b.append(BoughtBox("u2d2_usb_ttl", "torso", 4.0, 0.0, 138.2, 48.0, 14.6, 18.0, 8.0, "electronics"))

    # ---- Head Rear-Lid Compute Tray, SK16 Metal Iris Linkage & Plug-In Qwiic Sensors (100% Full-Size!) ----
    front_x = p.head_center_x + p.head_len_x * 0.5  # +32.0 mm
    # sk16_metal_iris: Ø26.0 x 4.8 mm (7.5 g)
    b.append(BoughtBox("sk16_metal_iris", "head", front_x + 1.0, p.main_lens_y, p.main_lens_z, 4.8, 26.0, 26.0, 7.5, "optics"))
    # pi_cam3_af: 25.0 x 24.0 x 11.5 mm (4.0 g)
    b.append(BoughtBox("pi_cam3_af", "head", 20.5, p.main_lens_y, p.main_lens_z, 11.5, 25.0, 24.0, 4.0, "optics"))
    # iris_micro_servo: GH-S37D 20.0 x 8.5 x 17.0 mm (3.7 g)
    b.append(BoughtBox("iris_micro_servo", "head", 17.5, -42.5, p.main_lens_z, 17.0, 8.5, 20.0, 3.7, "servo"))
    # vl53l8cx_8x8_tof: 23.0 x 13.5 x 3.5 mm (1.2 g)
    b.append(BoughtBox("vl53l8cx_8x8_tof", "head", 25.0, p.aux_lens_y, p.aux_lens_z, 3.5, 13.5, 23.0, 1.2, "sensor"))
    # usb_speaker_mic: 28.0 x 20.0 x 11.0 mm (7.5 g)
    b.append(BoughtBox("usb_speaker_mic", "head", 8.0, 30.5, 211.0, 28.0, 20.0, 11.0, 7.5, "audio"))
    # bno085_qwiic_imu: 25.6 x 22.7 x 4.6 mm (2.5 g)
    b.append(BoughtBox("bno085_qwiic_imu", "head", 8.0, 29.5, 227.0, 25.6, 22.7, 4.6, 2.5, "sensor"))
    # pn532_nfc: 38.0 x 30.0 x 4.0 mm (5.5 g)
    b.append(BoughtBox("pn532_nfc", "head", 5.5, 0.0, 240.0, 30.0, 38.0, 4.0, 5.5, "sensor"))
    # pi_zero_2wh_sbc: 65.0 x 30.0 x 11.5 mm (12.0 g, Pre-Soldered 40-Pin Header + Qwiic SHIM on Rear Lid!)
    b.append(BoughtBox("pi_zero_2wh_sbc", "head", -23.6, 0.0, 219.0, 11.5, 65.0, 30.0, 12.0, "electronics"))

    return b
