"""
KKACHI-Droid v6.0 (Ultra-Low-Cost Zero-Solder Edition · ~150k KRW · Sub-1.0mm Assembly Verified)
================================================================================================
Locked 1:1 to the approved Master Photo (`01_kkachi_droid_final_master.jpg`) while passing ALL 6
sub-1.0mm real-world physical assembly checks (real servo mounting flanges & exact M2 bolt holes,
+4.5mm/+3.5mm horn stackups, >=3.5mm non-punch-through MR52ZZ idler ears, >=8.5x3.6mm JR plug wire
slots, plugged-in PCA9685/PiZero/LiPo-XT30/WAGO connector envelopes, 0.00mm^3 mating overlaps,
unobstructed Ø4.5mm screwdriver access, and 0-clash linear 3D insertion sweeps!):
  - Standing Height = 244.0 mm (238-244.5 mm True 2.5-Head Chibi Companion!)
  - Matte Ink-Black Leica Head Width (105.6 mm) > Spotless Warm Oat-Cream River-Pebble Torso (99.6 mm)
    -> True 1.060x (>1.05x) 2.5-Head Chibi Proportion!
  - 14/14 TRUE-AXIS & COAXIAL (`0.00 mm` error) Plug-and-Play 3-Pin PWM Metal-Gear Servos + 1x GH-S37D Iris:
      * 8x `TowerPro MG92B` (`22.8 x 12.0 x 31.0 mm` body, `32.5 mm` flange, `27.8 mm` M2 holes, `+4.5 mm` horn)
      * 6x `MG90S` (`22.5 x 12.0 x 29.0 mm` body, `32.0 mm` flange, `27.5 mm` M2 holes, `+4.5 mm` horn)
      * 1x `GH-S37D` (`20.0 x 8.5 x 17.0 mm` body, `28.0 mm` flange, `24.0 mm` M2 holes, `+3.5 mm` horn)
"""

from __future__ import annotations

import json
import math
import pathlib
from dataclasses import dataclass

V6_DIR = pathlib.Path(__file__).resolve().parent
PARTS = json.loads((V6_DIR / "parts_v6.json").read_text(encoding="utf-8"))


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
class ServoRealEnvelope:
    """Complete real-world physical envelope for one servo: body, mounting flanges, exact M2 holes, & horn."""
    name: str
    model: str                      # "mg92b", "mg90s", "ghs37d"
    host_stl: str                   # Printed STL that bolts onto the servo mounting flanges
    driven_stl: str                 # Printed STL bolted to the servo output horn (+ optional idler)
    body: BoughtBox
    flange: BoughtBox
    horn: BoughtBox
    hole_a_world: tuple[float, float, float]
    hole_b_world: tuple[float, float, float]
    bolt_axis_world: tuple[float, float, float]  # Unit vector pointing from bottom toward horn (+H)
    flange_seat_h: float            # Signed offset along bolt_axis from body center to underside of flange
    horn_tip_world: tuple[float, float, float]   # Center of outer face of +4.5/+3.5mm horn
    idler_face_world: tuple[float, float, float] # Center of opposite bottom face (on spline axis)


@dataclass(frozen=True)
class KkachiV6Params:
    # ---- Slim Rounded-Stadium Charcoal TPU Footpads & Compact Avian Stance ----
    foot_sole_h: float = 5.5
    foot_len_x: float = 70.0
    foot_cx_offset: float = 10.0
    foot_width_y: float = 42.0          # Frames real +4.5mm horn + 3.55mm MR52ZZ leg clevis (42.0mm wide!)
    leg_y_plane: float = 29.8           # Inboard leg gap = 17.6mm (>15.5mm LiPo!), outer span = 101.6mm < 105.6mm Head!
    servo_leg_y: float = 28.25          # Shifted -1.55mm inboard along pitch axis -> centers asymmetric horn/idler clevis!

    # ---- Coaxial Reverse-Angled `>` 8-DOF Avian Clevis Legs (4-DoF x 2, NO hip_yaw! L_shin = L_thigh = 36.35 mm!) ----
    ankle_x: float = 5.0
    ankle_z: float = 20.5
    knee_x: float = -18.0
    knee_z: float = 48.65
    hip_pitch_x: float = 5.0
    hip_pitch_y: float = 29.8
    hip_pitch_z: float = 76.8

    hip_roll_x: float = -8.0            # Rearward inside lower pebble -> opens full front vault for PCA9685 + 20mm JR plugs!
    hip_roll_y: float = 24.5
    hip_roll_z: float = 113.0

    # ---- 100% Spotless Round Warm Oat-Cream River-Pebble Torso (99.6 mm < 105.6 mm Head = 1.060x Chibi!) ----
    torso_center_x: float = 4.5
    torso_center_z: float = 134.5
    torso_rx: float = 64.0              # 128.0 mm plump front-back pebble housing full-size PCA9685 + 20mm JR plugs + XT30 + WAGO + UBEC!
    torso_ry: float = 49.8              # 99.6 mm width (< 105.6 mm Leica Head -> True 1.060x 2.5-Head Chibi!)
    torso_rz: float = 48.8              # 97.6 mm height (Z in [85.7, 183.3] -> zero holes on pebble + full ±30° neck & -10° kick clearance!)
    torso_wall: float = 1.0   # v6.2 lightweight (self-righting): 2.0 -> 1.0 mm

    # ---- 1-DoF Symmetric (`both=True`) Sculpted C-Arch Teardrop Shoulder Winglets w/ Royal-Sapphire Band ----
    wing_mount_x: float = -6.0
    wing_mount_y: float = 44.25         # Clears MG90S body (|Y|<=39.5) + real +4.5mm horn (<=44.0) w/ 0.25mm play!
    wing_mount_z: float = 143.0
    wing_reach: float = 73.0            # Sweeps flush to flanks at HOME (+2.25 rad) & cradles tummy scroll at hug (+0.10 rad)!
    wing_chord: float = 42.0
    wing_thick: float = 13.0

    # ---- Faceted Chamfered 44-deg Matte-Black Magpie Tail w/ Royal-Sapphire Tip & Root Horn Coupler ----
    tail_pivot_x: float = -41.5
    tail_pivot_z: float = 127.0
    tail_angle_deg: float = 44.0
    tail_len_total: float = 104.0
    tail_len_black: float = 78.0
    tail_width_y: float = 22.0
    tail_thick_z: float = 9.8

    # ---- Compact Sunken Matte-Black 3-DOF Gimbal Neck (3x MG90S w/ Real +4.5mm Horn + 3.5mm MR52ZZ Ears!) ----
    neck_yaw_x: float = 0.8
    neck_yaw_z: float = 158.0
    neck_pitch_x: float = 0.8
    neck_pitch_z: float = 189.2
    head_roll_x: float = 0.8
    head_roll_z: float = 210.2

    # ---- Master Rangefinder Matte Ink-Black Leica Head (105.6 x 64.0 x 50.6 mm -> 245.0 mm Tall!) ----
    head_center_x: float = 0.5
    head_center_z: float = 219.7        # Z in [194.4, 245.0] -> 245.0 mm Standing Height (46.6mm inner Z fits Pi Zero + 16mm OTG!)
    head_len_x: float = 64.0            # Inner X in [-29.5, +30.5]
    head_width_y: float = 105.6         # Y in [-52.8, +52.8] > 99.6 mm Pebble Torso (1.060x Chibi!)
    head_height_z: float = 50.6
    head_fillet_r: float = 9.4
    head_wall: float = 1.0    # v6.2 lightweight: 2.0 -> 1.0 mm

    # ---- Master Photo Eye Layout: BIG KNURLED SILVER LENS ON ROBOT RIGHT (-Y = VIEWER LEFT!) ----
    main_lens_y: float = -22.0          # Robot's Right (-Y) = Viewer's LEFT (1:1 Master Photo!)
    main_lens_z: float = 219.7
    main_barrel_od: float = 38.4        # Exact 2.20 mm thin satin-silver knurled rim
    main_barrel_protrude: float = 8.2
    sk16_od_bore: float = 34.0

    aux_lens_y: float = 23.5            # Robot's Left (+Y) = Viewer's RIGHT (VL53L0X ToF Cliff Sensor)
    aux_lens_z: float = 220.2
    aux_bezel_od: float = 20.6

    led_y: float = 2.2                  # Crisp lower-center emerald pinhole LED (GPIO26)
    led_z: float = 206.2

    # ---- Ecosystem Props ----
    gat_brim_d: float = 84.0
    gat_crown_d: float = 33.0
    gat_crown_h: float = 25.0

    scroll_d: float = 16.5
    scroll_len: float = 98.0            # Spans neatly between 1-DoF wing inner TPU tips (`|Y| ~ 52mm`)!

    nest_outer_d: float = 132.0
    nest_inner_d: float = 104.0
    nest_h: float = 36.0

    skate_wheel_r: float = 12.0
    skate_wheel_w: float = 8.0
    skate_wheelbase_x: float = 66.0


P6 = KkachiV6Params()

# Exact 4 underside-accessible torso clamshell vertical M2x12 screw coordinates (world X, Y mm):
# Verified 100% clear of PCA9685, UBEC, WAGO, LiPo, all 6 torso servos, rack +Z drop & both legs!
TORSO_CLAMSHELL_XY_WORLD: tuple[tuple[float, float], ...] = (
    (47.5, 18.5),
    (47.5, -18.5),
    (-31.5, 18.5),
    (-31.5, -18.5),
)

# Exact 2 coaxial rack-to-lower-bowl M2 anchoring bosses (world X, Y mm, inside lower_bowl bottom!):
RACK_ANCHOR_XY_WORLD: tuple[tuple[float, float], ...] = (
    (48.0, 10.5),
    (48.0, -10.5),
)

# Exact 2 underside battery-door M2 screw tabs (world X mm at Y=0):
BATTERY_DOOR_TAB_X_WORLD: tuple[float, float] = (-30.3, 46.3)

# Exact 4 head rear-lid M2 corner screw coords (local Y, Z mm relative to head center):
# Shifted cleanly outboard of Pi Zero 2 WH 22-pin CSI FFC ribbon bend (`Y in [-40.5, -32.5], Z in [222.0, 233.5]`)!
HEAD_LID_TABS_YZ: tuple[tuple[float, float], ...] = (
    (45.0, 16.8),
    (45.0, -16.8),
    (-45.0, 16.8),
    (-45.0, -16.8),
)


def servo_joint_pivots(p: KkachiV6Params = P6) -> dict[str, tuple[tuple[float, float, float], tuple[float, float, float], str]]:
    """
    Returns `{servo_bought_name: (joint_pivot_world_mm, joint_rotation_axis_unit_vec, servo_model)}`
    for all 14 motion PWM actuators (8x MG92B legs + 6x MG90S upper body) in standing home pose.
    """
    out: dict[str, tuple[tuple[float, float, float], tuple[float, float, float], str]] = {}
    for side, sgn in (("left", 1.0), ("right", -1.0)):
        yp = sgn * p.leg_y_plane
        out[f"{side}_ankle_mg92b"] = ((p.ankle_x, yp, p.ankle_z), (0.0, 1.0, 0.0), "mg92b")
        out[f"{side}_knee_mg92b"] = ((p.knee_x, yp, p.knee_z), (0.0, 1.0, 0.0), "mg92b")
        out[f"{side}_hip_pitch_mg92b"] = ((p.hip_pitch_x, yp, p.hip_pitch_z), (0.0, 1.0, 0.0), "mg92b")
        out[f"{side}_hip_roll_mg92b"] = ((p.hip_roll_x, sgn * p.hip_roll_y, p.hip_roll_z), (1.0, 0.0, 0.0), "mg92b")
        out[f"{side}_wing_pitch_mg90s"] = ((p.wing_mount_x, sgn * p.wing_mount_y, p.wing_mount_z), (0.0, 1.0, 0.0), "mg90s")
    out["tail_pitch_mg90s"] = ((p.tail_pivot_x, 0.0, p.tail_pivot_z), (0.0, 1.0, 0.0), "mg90s")
    out["neck_yaw_mg90s"] = ((p.neck_yaw_x, 0.0, p.neck_yaw_z), (0.0, 0.0, 1.0), "mg90s")
    out["neck_pitch_mg90s"] = ((p.neck_pitch_x, 0.0, p.neck_pitch_z), (0.0, 1.0, 0.0), "mg90s")
    out["head_roll_mg90s"] = ((p.head_roll_x, 0.0, p.head_roll_z), (1.0, 0.0, 0.0), "mg90s")
    return out


def _make_servo_spec(
    name: str,
    parent: str,
    host_stl: str,
    driven_stl: str,
    cx: float,
    cy: float,
    cz: float,
    sx: float,
    sy: float,
    sz: float,
    mass_g: float,
    model: str,
    axis_dir: str,      # e.g. "+y", "-y", "+x", "+z" (direction toward horn)
    spline_dir: str,    # e.g. "-z", "+x", "-x", "+z" (direction from box center to spline)
    tilt_y_deg: float = 0.0,
) -> ServoRealEnvelope:
    body = BoughtBox(name, parent, cx, cy, cz, sx, sy, sz, mass_g, "servo", tilt_y_deg=tilt_y_deg)
    sign = 1.0 if axis_dir[0] == "+" else -1.0
    ax = axis_dir[1]
    sp_sign = 1.0 if spline_dir[0] == "+" else -1.0
    sp_ax = spline_dir[1]

    if model == "mg92b":
        fl_span, hole_sp, fl_t, fl_from_bot, horn_h = 32.5, 27.8, 2.5, 19.5, 4.5
        body_w, body_h, sp_off = 12.0, 31.0, 5.40
    elif model == "mg90s":
        fl_span, hole_sp, fl_t, fl_from_bot, horn_h = 32.0, 27.5, 2.5, 18.0, 4.5
        body_w, body_h, sp_off = 12.0, 29.0, 5.25
    else:  # ghs37d
        fl_span, hole_sp, fl_t, fl_from_bot, horn_h = 28.0, 24.0, 1.8, 11.0, 3.5
        body_w, body_h, sp_off = 8.5, 17.0, 4.50

    fl_h = fl_from_bot - body_h * 0.5  # offset from body center along +axis_dir
    seat_h = fl_h - fl_t * 0.5         # underside of flange (mating face of host bracket)

    idx_map = {"x": 0, "y": 1, "z": 2}
    ia, is_ = idx_map[ax], idx_map[sp_ax]
    iw = 3 - ia - is_

    th = math.radians(tilt_y_deg)
    c, s = math.cos(th), math.sin(th)

    def loc_to_world(v: list[float]) -> tuple[float, float, float]:
        return (
            round(cx + v[0] * c + v[2] * s, 4),
            round(cy + v[1], 4),
            round(cz - v[0] * s + v[2] * c, 4),
        )

    def dir_to_world(v: list[float]) -> tuple[float, float, float]:
        return (
            round(v[0] * c + v[2] * s, 6),
            round(v[1], 6),
            round(-v[0] * s + v[2] * c, 6),
        )

    fl_sz = [0.0, 0.0, 0.0]
    fl_sz[ia], fl_sz[is_], fl_sz[iw] = fl_t, fl_span, body_w
    fl_loc = [0.0, 0.0, 0.0]
    fl_loc[ia] = sign * fl_h
    fx, fy, fz = loc_to_world(fl_loc)
    flange = BoughtBox(f"{name}__flange", parent, fx, fy, fz, fl_sz[0], fl_sz[1], fl_sz[2], 0.0, "servo_flange", tilt_y_deg=tilt_y_deg)

    hn_sz = [0.0, 0.0, 0.0]
    hn_sz[ia], hn_sz[is_], hn_sz[iw] = horn_h, 12.0, min(10.0, body_w)
    hn_loc = [0.0, 0.0, 0.0]
    hn_loc[ia] = sign * (body_h * 0.5 + horn_h * 0.5)
    hn_loc[is_] = sp_sign * sp_off
    hx_, hy_, hz_ = loc_to_world(hn_loc)
    horn = BoughtBox(f"{name}__horn", parent, hx_, hy_, hz_, hn_sz[0], hn_sz[1], hn_sz[2], 0.0, "servo_horn", tilt_y_deg=tilt_y_deg)

    ha_loc = [0.0, 0.0, 0.0]
    ha_loc[ia] = sign * fl_h
    ha_loc[is_] = hole_sp * 0.5
    hb_loc = [0.0, 0.0, 0.0]
    hb_loc[ia] = sign * fl_h
    hb_loc[is_] = -hole_sp * 0.5

    b_ax_loc = [0.0, 0.0, 0.0]
    b_ax_loc[ia] = sign

    htip_loc = [0.0, 0.0, 0.0]
    htip_loc[ia] = sign * (body_h * 0.5 + horn_h)
    htip_loc[is_] = sp_sign * sp_off

    idler_loc = [0.0, 0.0, 0.0]
    idler_loc[ia] = -sign * (body_h * 0.5)
    idler_loc[is_] = sp_sign * sp_off

    return ServoRealEnvelope(
        name=name,
        model=model,
        host_stl=host_stl,
        driven_stl=driven_stl,
        body=body,
        flange=flange,
        horn=horn,
        hole_a_world=loc_to_world(ha_loc),
        hole_b_world=loc_to_world(hb_loc),
        bolt_axis_world=dir_to_world(b_ax_loc),
        flange_seat_h=seat_h,
        horn_tip_world=loc_to_world(htip_loc),
        idler_face_world=loc_to_world(idler_loc),
    )


def build_v6_servo_specs(p: KkachiV6Params = P6) -> list[ServoRealEnvelope]:
    """Exact real-world envelopes (body + mounting flanges + M2 hole coords + horn stackup) for all 15 servos."""
    mg92b_m = float(PARTS["actuators"]["mg92b_metal_servo"]["mass_g"])
    mg90s_m = float(PARTS["actuators"]["mg90s_metal_servo"]["mass_g"])
    sg90_m = float(PARTS["actuators"]["sg90_plastic_servo"]["mass_g"])  # v6.2: neck x3 + tail (MG90S housing)

    sh_tilt = round(math.degrees(math.atan2(p.knee_x - p.ankle_x, p.knee_z - p.ankle_z)), 4)
    th_tilt = round(math.degrees(math.atan2(p.hip_pitch_x - p.knee_x, p.hip_pitch_z - p.knee_z)), 4)
    u_sh_x, u_sh_z = math.sin(math.radians(sh_tilt)), math.cos(math.radians(sh_tilt))
    u_th_x, u_th_z = math.sin(math.radians(th_tilt)), math.cos(math.radians(th_tilt))

    specs: list[ServoRealEnvelope] = []
    for side, sgn in (("left", 1.0), ("right", -1.0)):
        sy_leg = sgn * p.servo_leg_y
        ax_out = "+y" if sgn > 0 else "-y"
        # v6.2 folding leg: the ankle servo moved from the shin onto the foot (body lies flat, pointing forward), so
        # the shin is a light double clevis and the knee can fold ~64 deg further for self-righting.
        specs.append(_make_servo_spec(
            f"{side}_ankle_mg92b", f"{side}_foot", f"v6_{side}_ankle_clevis", f"v6_{side}_shin_mech",
            p.ankle_x + 5.4, sy_leg, p.ankle_z,
            22.8, 31.0, 12.0, mg92b_m, "mg92b", ax_out, "-x",
        ))
        specs.append(_make_servo_spec(
            f"{side}_knee_mg92b", f"{side}_thigh", f"v6_{side}_thigh_mech", f"v6_{side}_shin_mech",
            round(p.knee_x + 5.4 * u_th_x, 4), sy_leg, round(p.knee_z + 5.4 * u_th_z, 4),
            12.0, 31.0, 22.8, mg92b_m, "mg92b", ax_out, "-z", tilt_y_deg=th_tilt,
        ))
        # v6.2 folding leg: hip-pitch servo body now points BACKWARD from the hip axis so the thigh can swing ~96 deg forward.
        specs.append(_make_servo_spec(
            f"{side}_hip_pitch_mg92b", f"{side}_hip_roll_link", f"v6_{side}_hip_roll_clevis", f"v6_{side}_thigh_mech",
            p.hip_pitch_x - 5.4, sy_leg, p.hip_pitch_z,
            22.8, 31.0, 12.0, mg92b_m, "mg92b", ax_out, "+x",
        ))
        specs.append(_make_servo_spec(
            f"{side}_hip_roll_mg92b", "torso", "v6_torso_electronics_rack", f"v6_{side}_hip_roll_clevis",
            p.hip_roll_x, sgn * p.hip_roll_y, p.hip_roll_z + 5.4,
            31.0, 12.0, 22.8, mg92b_m, "mg92b", "+x", "-z",
        ))
        specs.append(_make_servo_spec(
            f"{side}_wing_pitch_mg90s", "torso", "v6_torso_electronics_rack", f"v6_wing_{side}_hub",
            p.wing_mount_x - 5.25, sgn * 25.0, p.wing_mount_z,
            22.5, 29.0, 12.0, mg90s_m, "mg90s", ax_out, "+x",
        ))

    specs.append(_make_servo_spec(
        "tail_pitch_mg90s", "torso", "v6_torso_electronics_rack", "v6_tail_black_bar",
        p.tail_pivot_x, 0.0, p.tail_pivot_z + 5.25,
        12.0, 29.0, 22.5, sg90_m, "mg90s", "+y", "-z",
    ))
    specs.append(_make_servo_spec(
        "neck_yaw_mg90s", "torso", "v6_torso_upper_dome", "v6_neck_pitch_clevis",
        p.neck_yaw_x - 5.25, 0.0, p.neck_yaw_z,
        22.5, 12.0, 29.0, sg90_m, "mg90s", "+z", "+x",
    ))
    specs.append(_make_servo_spec(
        "neck_pitch_mg90s", "neck_yaw_link", "v6_neck_pitch_clevis", "v6_neck_roll_bridge",
        p.neck_pitch_x - 5.25, 0.0, p.neck_pitch_z,
        22.5, 29.0, 12.0, sg90_m, "mg90s", "+y", "+x",
    ))
    specs.append(_make_servo_spec(
        "head_roll_mg90s", "head", "v6_head_front_shell", "v6_neck_roll_bridge",
        p.head_roll_x, 0.0, p.head_roll_z + 5.25,
        29.0, 12.0, 22.5, sg90_m, "mg90s", "+x", "-z",
    ))
    # v6.2: GH-S37D iris servo and SK16 metal iris removed (weight for self-righting).
    return specs


def build_v6_connector_envelopes(p: KkachiV6Params = P6) -> list[BoughtBox]:
    """Real plugged-in cable, connector, and lever-open clearance envelopes inside torso & head."""
    return [
        # 15x 3-pin JR plugs (+14mm) + 6mm cable bend facing -X into open torso center vault!
        BoughtBox("pca9685_16ch_pwm__jr_plugs", "torso", 21.2, 0.0, 137.0, 20.0, 56.0, 22.0, 0.0, "connector"),
        # PCA9685 green power screw terminal wire entry (+10mm on -Y end facing -X toward WAGO bay!)
        BoughtBox("pca9685_16ch_pwm__green_term_wires", "torso", 26.2, -26.0, 144.0, 10.0, 10.0, 10.0, 0.0, "connector"),
        # 2S LiPo XT30 plug + 18AWG loop bay (+14mm at front +X end of battery!)
        BoughtBox("battery_2s_450mah__xt30_loop", "torso", 36.0, 0.0, 110.5, 14.0, 15.5, 22.0, 0.0, "connector"),
        # WAGO 221-412 lifted orange levers (+8mm +Z)
        BoughtBox("wago_221_412_bay__open_levers", "torso", 21.6, 0.0, 164.75, 18.8, 26.0, 8.0, 0.0, "connector"),
        # Pi Zero 2 WH Micro-USB OTG plug (+16mm pointing -Z inside 46.6mm tall head cavity!)
        BoughtBox("pi_zero_2wh_sbc__micro_usb_otg", "head", -23.75, -14.0, 204.7, 10.0, 22.0, 16.0, 0.0, "connector"),
        # Pi Zero 2 WH 40-pin Dupont female jumpers + bend (+20mm pointing +X along top GPIO header!)
        BoughtBox("pi_zero_2wh_sbc__dupont_40p", "head", -8.0, 0.0, 238.7, 20.0, 52.0, 7.0, 0.0, "connector"),
        # Pi Zero 2 WH 22-pin CSI FFC camera ribbon bend exiting -Y narrow edge (`Y=[-40.5,-32.5], Z=[222.0,233.5]`)!
        BoughtBox("pi_zero_2wh_sbc__csi_22p_bend", "head", -23.5, -36.5, 227.75, 11.0, 8.0, 11.5, 0.0, "connector"),
    ]


def build_v6_bought_components(p: KkachiV6Params = P6) -> list[BoughtBox]:
    """
    Exact 3D Oriented Bounding Boxes (world standing pose, mm) for all 25 full-size datasheet components:
      - 8/8 TowerPro MG92B leg servos (31.0 mm axis, 5.40 mm spline offset, 0.00 mm coaxial error).
      - 6/6 MG90S upper-body servos (29.0 mm axis, 5.25 mm spline offset, 0.00 mm coaxial error).
      - 1x GH-S37D iris micro servo + 10 full-size zero-solder electronics/power/optics/sensor modules.
    """
    b: list[BoughtBox] = [s.body for s in build_v6_servo_specs(p)]

    # ---- Central Torso Zero-Solder Vault (4 Full-Size Modules, Non-Overlapping Vertical Drop-In!) ----
    # v6.2: 2S 450mAh pack (real <= 55x30x10 mm, 32 g) in the unchanged 55x15.5x30 bay with a foam spacer.
    b.append(BoughtBox("battery_2s_450mah", "torso", 1.0, 0.0, 110.5, 55.0, 15.5, 30.0, 32.0, "power"))
    b.append(BoughtBox("pca9685_16ch_pwm", "torso", 37.7, 0.0, 137.0, 13.0, 62.0, 25.4, 12.0, "electronics"))
    # v6.2: Pololu D36V50F6 6V 5.5A regulator (25.4x25.4x9.5 mm + 0.5 mm foam, 7 g) lies flat on the right upper
    # shelf, x kept <= 11.2 so it clears the WAGO bay; replaces the 21 g UBEC. Servo rail = 6V.
    b.append(BoughtBox("reg_6v_d36v50f6", "torso", -1.5, -21.5, 157.4, 25.9, 25.9, 10.0, 7.0, "power"))
    b.append(BoughtBox("wago_221_412_bay", "torso", 21.6, 0.0, 156.5, 18.8, 26.0, 8.5, 4.0, "power"))

    # ---- Head Rear-Lid Compute Tray, SK16 Metal Iris & Zero-Solder I2C Sensors (100% Full-Size!) ----
    b.append(BoughtBox("ov5647_mini_cam", "head", 22.0, p.main_lens_y, p.main_lens_z, 9.0, 25.0, 24.0, 3.0, "optics"))
    # v6.1: VL53L0X in the torso lower-front pocket, tilted 45 deg down (the trained desk-edge beam), board 0.9 mm
    # behind the inner wall at the point where the pebble normal itself points 45 deg down.
    b.append(BoughtBox("vl53l0x_tof", "torso", 52.28, 0.0, 108.02, 3.0, 10.5, 13.3, 0.8, "sensor", tilt_y_deg=45.0))
    # v6.2: speaker/mic removed; its +Y tray now holds the Pi-only 5V regulator (fed from the battery via WAGO).
    b.append(BoughtBox("reg_5v_pi_d24v10f5", "head", 9.0, 37.0, 209.05, 18.3, 13.2, 4.1, 1.0, "power"))
    # v6.1: MPU6050 at the torso centre (all 8 policies were trained on a torso-frame IMU; a head IMU tips the robot).
    b.append(BoughtBox("mpu6050_imu", "torso", -0.5, 0.0, 129.75, 21.0, 16.0, 3.5, 1.8, "sensor"))
    b.append(BoughtBox("pi_zero_2wh_sbc", "head", -23.75, 0.0, 227.7, 11.5, 65.0, 30.0, 12.0, "electronics"))

    return b
