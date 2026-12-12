"""
KKACHI-Droid v6.0 (Ultra-Low-Cost Zero-Solder Edition · ~150k KRW) — Calibrated 1 kHz MuJoCo MJCF Builder
=========================================================================================================
Generates two 100% datasheet-mass (`~435-450 g`) MuJoCo models from `cad_v6_manifest.json`:
  1. `mjcf/kkachi_v6.xml`        — Standard oval-foot mode w/ warm oak desk (`warm_oak_wood.png`),
                                   movable 8g Memo Scroll, movable 12g Mini Soccer Ball,
                                   magnetic Mini-Gat & Warm-Stone Nest Bowl.
  2. `mjcf/kkachi_v6_skates.xml` — `CLICK!` Snap-On Mini Roller-Skate mode w/ 4 real rolling
                                   wheel hinge joints for push-stride & deep-crouch gliding!

Physics Fidelity:
  - Standing Height = 243.0 mm (105.6 mm Leica Head > 99.6 mm Oat-Cream Pebble Torso = 1.060x Chibi!)
  - Exact 14 actuated joints in PCA9685 channel order (`CH 0..13`):
      CH 0..3 : left_hip_roll, left_hip_pitch, left_knee, left_ankle         (`MG92B`, ±1.00° backlash)
      CH 4..7 : right_hip_roll, right_hip_pitch, right_knee, right_ankle     (`MG92B`, ±1.00° backlash)
      CH 8..10: neck_yaw, neck_pitch, head_roll                              (`MG90S`, ±1.25° backlash)
      CH 11..12: wing_left_pitch, wing_right_pitch (1-DoF sculpted C-arch!)  (`MG90S`, ±1.25° backlash)
      CH 13   : tail_pitch                                                   (`MG90S`, ±1.25° backlash)
  - Open-loop PWM servos with realistic passive gear-train backlash (`<joint>_backlash`)!
"""

from __future__ import annotations

import json
import math
import pathlib
import sys

import mujoco
import numpy as np
from PIL import Image

V6_DIR = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(V6_DIR))
from params_v6 import P6, build_v6_bought_components
from safety_v61 import COLLISION_SAFE_LIMITS_V61

MJCF_DIR = V6_DIR / "mjcf"
MJCF_DIR.mkdir(parents=True, exist_ok=True)
ASSETS_DIR = V6_DIR / "assets"
ASSETS_DIR.mkdir(parents=True, exist_ok=True)


def generate_warm_oak_texture() -> None:
    """Procedural seamless brushed European natural oak desk plank texture (1:1 Master Photo desk!)."""
    rng = np.random.default_rng(2027)
    h, w = 512, 512
    y = np.linspace(0.0, 1.0, h, endpoint=False)[:, None]
    x = np.linspace(0.0, 1.0, w, endpoint=False)[None, :]

    wave = (
        0.45 * np.sin(2.0 * math.pi * (7.0 * y + 0.35 * np.sin(2.0 * math.pi * 1.0 * x)))
        + 0.30 * np.sin(2.0 * math.pi * (19.0 * y + 0.22 * np.cos(2.0 * math.pi * 2.0 * x)))
        + 0.25 * np.sin(2.0 * math.pi * (47.0 * y + 0.15 * np.sin(2.0 * math.pi * 3.0 * x)))
    )
    noise_raw = rng.normal(0.0, 1.0, (h, w // 16))
    pores = np.repeat(noise_raw, 16, axis=1)
    pores = 0.5 * pores + 0.25 * np.roll(pores, 1, axis=1) + 0.25 * np.roll(pores, -1, axis=1)

    plank_id = (np.arange(h) // 128)[:, None]
    plank_tone = np.array([0.0, -0.025, 0.018, -0.012])[plank_id % 4]
    seam = ((np.arange(h) % 128) == 0)[:, None].astype(np.float64) * (-0.10)

    g = 0.045 * wave + 0.018 * pores + plank_tone + seam
    base_rgb = np.array([0.74, 0.58, 0.40])[None, None, :]
    grain_rgb = np.array([0.85, 0.72, 0.54])[None, None, :]
    rgb = np.clip(base_rgb + g[:, :, None] * grain_rgb, 0.0, 1.0)
    Image.fromarray((rgb * 255.0).astype(np.uint8)).save(ASSETS_DIR / "warm_oak_wood.png")


# Exact PCA9685 Channel Order CH 0..13!
ACTUATED_JOINTS: list[str] = [
    "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
    "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle",
    "neck_yaw", "neck_pitch", "head_roll",
    "wing_left_pitch", "wing_right_pitch",
    "tail_pitch",
]

GROUND_BIT = 1
LEFT_LEG_BIT = 1 << 1
RIGHT_LEG_BIT = 1 << 2
TORSO_BIT = 1 << 3
WING_BIT = 1 << 4
PROP_BIT = 1 << 11


def mm(v: float) -> float:
    return v * 0.001


def g_to_kg(v: float) -> float:
    return v * 0.001


def box_inertia(mass_kg: float, dx: float, dy: float, dz: float) -> str:
    ixx = max(1e-6, mass_kg * (dy * dy + dz * dz) / 12.0)
    iyy = max(1e-6, mass_kg * (dx * dx + dz * dz) / 12.0)
    izz = max(1e-6, mass_kg * (dx * dx + dy * dy) / 12.0)
    return f"{ixx:.7e} {iyy:.7e} {izz:.7e}"


def _wrap_backlash(
    joint_name: str,
    axis: str,
    j_range: str,
    body_name: str,
    pos: str,
    inner_content: str,
    backlash_deg: float = 1.00,
    armature: float = 0.00034,
    damping: float = 0.012,
    frictionloss: float = 0.0022,
) -> str:
    # v6.1: use the measured collision-free range instead of the nominal one (see safety_v61.py)
    if joint_name in COLLISION_SAFE_LIMITS_V61:
        lo_j, hi_j = COLLISION_SAFE_LIMITS_V61[joint_name]
        j_range = f"{lo_j:.3f} {hi_j:.3f}"
    bl = math.radians(backlash_deg)
    return f"""
        <body name="{body_name}_rotor" pos="{pos}">
          <inertial pos="0 0 0" mass="0.0004" diaginertia="1e-7 1e-7 1e-7"/>
          <joint name="{joint_name}" type="hinge" axis="{axis}" range="{j_range}"
                 limited="true" armature="{armature:.5f}" damping="{damping:.5f}" frictionloss="{frictionloss:.5f}"/>
          <body name="{body_name}" pos="0 0 0">
            <joint name="{joint_name}_backlash" type="hinge" axis="{axis}"
                   range="{-bl:.5f} {bl:.5f}" limited="true"
                   damping="0.0007" stiffness="0" frictionloss="0.0002"
                   solreflimit="0.004 1.0" solimplimit="0.95 0.99 0.001"/>
            {inner_content}
          </body>
        </body>"""


def build_mjcf_xml(with_skates: bool = False) -> str:
    manifest = json.loads((V6_DIR / "cad_v6_manifest.json").read_text(encoding="utf-8"))
    bought_items = build_v6_bought_components(P6)

    # Exact world positions (mm) of each kinematic body frame in standing home pose
    body_origins_mm: dict[str, tuple[float, float, float]] = {
        "torso": (P6.torso_center_x, 0.0, P6.torso_center_z),
        "neck_yaw_link": (P6.neck_yaw_x, 0.0, P6.neck_yaw_z),
        "neck_pitch_link": (P6.neck_pitch_x, 0.0, P6.neck_pitch_z),
        "head": (P6.head_roll_x, 0.0, P6.head_roll_z),
        "tail_link": (P6.tail_pivot_x, 0.0, P6.tail_pivot_z),
    }
    for side, sgn in (("left", 1.0), ("right", -1.0)):
        yp = sgn * P6.leg_y_plane
        body_origins_mm[f"wing_{side}_link"] = (P6.wing_mount_x, sgn * P6.wing_mount_y, P6.wing_mount_z)
        body_origins_mm[f"{side}_hip_roll_link"] = (P6.hip_roll_x, sgn * P6.hip_roll_y, P6.hip_roll_z)
        body_origins_mm[f"{side}_thigh"] = (P6.hip_pitch_x, yp, P6.hip_pitch_z)
        body_origins_mm[f"{side}_shin"] = (P6.knee_x, yp, P6.knee_z)
        body_origins_mm[f"{side}_foot"] = (P6.ankle_x, yp, P6.ankle_z)

    # Compute exact calibrated link masses directly from `parts_v6.json` + `cad_v6_manifest.json`!
    body_mass_g: dict[str, float] = {k: 0.0 for k in body_origins_mm}
    for it in bought_items:
        if it.parent in body_mass_g:
            body_mass_g[it.parent] += it.mass_g
    # Fasteners, 10x MR52ZZ bearings (2g), M2 screws/hex nuts & Dupont servo harness (~18g distributed)
    body_mass_g["torso"] += 12.0
    body_mass_g["head"] += 2.0
    for side in ("left", "right"):
        body_mass_g[f"{side}_thigh"] += 1.0
        body_mass_g[f"{side}_shin"] += 1.0

    by_parent: dict[str, list[str]] = {k: [] for k in body_origins_mm}
    for part in manifest["parts"]:
        pb = part["parent_body"]
        if pb not in by_parent:
            continue
        body_mass_g[pb] += float(part["est_mass_g_each"])
        bx, by, bz = body_origins_mm[pb]
        ox, oy, oz = part["local_origin_world_mm"]
        r, g, b, a = part["rgba"]
        by_parent[pb].append(
            f'<geom type="mesh" mesh="{part["name"]}" '
            f'pos="{mm(ox-bx):.5f} {mm(oy-by):.5f} {mm(oz-bz):.5f}" '
            f'rgba="{r:.3f} {g:.3f} {b:.3f} {a:.3f}" contype="0" conaffinity="0" group="2"/>'
        )

    # Coaxial matte-black MG90S/MG92B servo body visual cores inside neck, hip, thigh & shin clevises!
    ny_bx, _, ny_bz = body_origins_mm["neck_yaw_link"]
    by_parent["neck_yaw_link"].append(
        f'<geom type="box" pos="{mm(P6.neck_pitch_x - 3.0 - ny_bx):.5f} 0 {mm(P6.neck_pitch_z - ny_bz):.5f}" '
        f'size="0.0108 0.0142 0.0058" rgba="0.08 0.09 0.11 1" contype="0" conaffinity="0" group="2"/>'
    )
    by_parent["neck_yaw_link"].append(
        f'<geom type="cylinder" pos="{mm(P6.neck_pitch_x - ny_bx):.5f} 0 {mm(P6.neck_pitch_z - ny_bz):.5f}" '
        f'euler="1.5707963 0 0" size="0.0020 0.0172" rgba="0.46 0.48 0.52 1" contype="0" conaffinity="0" group="2"/>'
    )

    sh_tilt_rad = math.atan2(P6.knee_x - P6.ankle_x, P6.knee_z - P6.ankle_z)
    th_tilt_rad = math.atan2(P6.hip_pitch_x - P6.knee_x, P6.hip_pitch_z - P6.knee_z)
    u_sh_x, u_sh_z = math.sin(sh_tilt_rad), math.cos(sh_tilt_rad)
    u_th_x, u_th_z = math.sin(th_tilt_rad), math.cos(th_tilt_rad)

    for side, sgn in (("left", 1.0), ("right", -1.0)):
        hr_bx, hr_by, hr_bz = body_origins_mm[f"{side}_hip_roll_link"]
        by_parent[f"{side}_hip_roll_link"].append(
            f'<geom type="box" pos="{mm(P6.hip_pitch_x + 5.4 - hr_bx):.5f} {mm(sgn*P6.servo_leg_y - hr_by):.5f} {mm(P6.hip_pitch_z - hr_bz):.5f}" '
            f'size="0.0112 0.0152 0.0058" rgba="0.08 0.09 0.11 1" contype="0" conaffinity="0" group="2"/>'
        )
        th_bx, _, th_bz = body_origins_mm[f"{side}_thigh"]
        kn_cx = P6.knee_x + 5.4 * u_th_x - th_bx
        kn_cz = P6.knee_z + 5.4 * u_th_z - th_bz
        by_parent[f"{side}_thigh"].append(
            f'<geom type="box" pos="{mm(kn_cx):.5f} {mm(sgn*(P6.servo_leg_y - P6.leg_y_plane)):.5f} {mm(kn_cz):.5f}" euler="0 {th_tilt_rad:.5f} 0" '
            f'size="0.0058 0.0152 0.0112" rgba="0.08 0.09 0.11 1" contype="0" conaffinity="0" group="2"/>'
        )
        sh_bx, _, sh_bz = body_origins_mm[f"{side}_shin"]
        ak_cx = P6.ankle_x + 5.4 * u_sh_x - sh_bx
        ak_cz = P6.ankle_z + 5.4 * u_sh_z - sh_bz
        by_parent[f"{side}_shin"].append(
            f'<geom type="box" pos="{mm(ak_cx):.5f} {mm(sgn*(P6.servo_leg_y - P6.leg_y_plane)):.5f} {mm(ak_cz):.5f}" euler="0 {sh_tilt_rad:.5f} 0" '
            f'size="0.0058 0.0152 0.0112" rgba="0.08 0.09 0.11 1" contype="0" conaffinity="0" group="2"/>'
        )

    def rel_pos(child_key: str, parent_key: str) -> str:
        cx, cy, cz = body_origins_mm[child_key]
        px, py, pz = body_origins_mm[parent_key]
        return f"{mm(cx-px):.5f} {mm(cy-py):.5f} {mm(cz-pz):.5f}"

    def build_leg_xml(side: str, sgn: float) -> str:
        my_bit = LEFT_LEG_BIT if side == "left" else RIGHT_LEG_BIT
        other_bit = RIGHT_LEG_BIT if side == "left" else LEFT_LEG_BIT
        ct = GROUND_BIT | my_bit
        # v6.2: legs also collide with the torso shell and the wings (self-righting folds the legs up against them)
        ca = other_bit | PROP_BIT | TORSO_BIT | WING_BIT

        m_foot_g = max(8.0, body_mass_g[f"{side}_foot"]) + (20.0 if with_skates else 0.0)
        m_shin_g = max(14.0, body_mass_g[f"{side}_shin"])
        m_thigh_g = max(14.0, body_mass_g[f"{side}_thigh"])
        m_hr_g = max(14.0, body_mass_g[f"{side}_hip_roll_link"])

        f_cx_rel = mm(P6.foot_cx_offset - P6.ankle_x)
        skate_xml = ""
        if with_skates:
            wb_half = mm(P6.skate_wheelbase_x * 0.5)
            wr = mm(P6.skate_wheel_r)
            ww = mm(P6.skate_wheel_w * 0.5)
            skate_xml = f"""
            <geom type="mesh" mesh="v6_prop_skate_{side}_frame"
                  pos="{mm(-P6.ankle_x):.5f} 0 {mm(-P6.ankle_z - 3.5):.5f}"
                  rgba="0.14 0.32 0.76 1" contype="0" conaffinity="0" group="2"/>
            <body name="{side}_wheel_front_body" pos="{f_cx_rel + wb_half:.5f} 0 {mm(-P6.ankle_z - 17.0):.5f}">
              <inertial pos="0 0 0" mass="0.004" diaginertia="2e-7 3e-7 2e-7"/>
              <joint name="{side}_wheel_front" type="hinge" axis="0 1 0" damping="0.000012" frictionloss="0.00002"/>
              <geom type="capsule" size="{wr:.5f} {ww*0.75:.5f}" euler="1.5707963 0 0"
                    rgba="0.15 0.16 0.19 1" contype="{ct}" conaffinity="{ca}"
                    condim="3" friction="1.15 0.002 0.001"/>
            </body>
            <body name="{side}_wheel_rear_body" pos="{f_cx_rel - wb_half:.5f} 0 {mm(-P6.ankle_z - 17.0):.5f}">
              <inertial pos="0 0 0" mass="0.004" diaginertia="2e-7 3e-7 2e-7"/>
              <joint name="{side}_wheel_rear" type="hinge" axis="0 1 0" damping="0.000012" frictionloss="0.00002"/>
              <geom type="capsule" size="{wr:.5f} {ww*0.75:.5f}" euler="1.5707963 0 0"
                    rgba="0.15 0.16 0.19 1" contype="{ct}" conaffinity="{ca}"
                    condim="3" friction="1.15 0.002 0.001"/>
            </body>"""
            foot_col_xml = ""
        else:
            foot_col_xml = f"""
            <geom name="{side}_foot_col" type="box"
                  pos="{f_cx_rel:.5f} 0 {mm(-P6.ankle_z + 5.0):.5f}"
                  size="{mm(P6.foot_len_x*0.48):.5f} {mm(P6.foot_width_y*0.47):.5f} {mm(5.0):.5f}"
                  rgba="0 0 0 0" contype="{ct}" conaffinity="{ca}" group="1"
                  priority="1" condim="3" friction="1.30 0.015 0.012"
                  solref="0.016 1.0" solimp="0.85 0.95 0.0015"/>
            <geom name="{side}_foot_col_servo" type="box"
                  pos="{mm(5.4):.5f} {mm(-sgn*1.55):.5f} 0"
                  size="{mm(11.6):.5f} {mm(15.7):.5f} {mm(6.2):.5f}"
                  rgba="0 0 0 0" contype="{ct}" conaffinity="{ca}" group="1"/>"""

        foot_inner = f"""
          <inertial pos="{f_cx_rel:.5f} 0 {mm(-P6.ankle_z + 4.0):.5f}"
                    mass="{g_to_kg(m_foot_g):.5f}" diaginertia="{box_inertia(g_to_kg(m_foot_g), 0.070, 0.038, 0.016)}"/>
          {" ".join(by_parent[f"{side}_foot"])}
          {foot_col_xml}
          {skate_xml}
          <site name="{side}_foot_site" pos="{f_cx_rel:.5f} 0 {mm(-P6.ankle_z):.5f}" size="0.003" rgba="0 0 0 0"/>
        """
        foot_b = _wrap_backlash(
            f"{side}_ankle", "0 1 0", "-1.15 1.15",
            f"{side}_foot", rel_pos(f"{side}_foot", f"{side}_shin"), foot_inner,
            backlash_deg=1.00,
        )

        sh_dx_m = mm((P6.ankle_x - P6.knee_x) * 0.85)
        sh_dz_m = mm((P6.ankle_z - P6.knee_z) * 0.85)
        shin_inner = f"""
          <inertial pos="{sh_dx_m*0.45:.5f} 0 {sh_dz_m*0.45:.5f}" mass="{g_to_kg(m_shin_g):.5f}"
                    diaginertia="{box_inertia(g_to_kg(m_shin_g), 0.022, 0.032, 0.036)}"/>
          {" ".join(by_parent[f"{side}_shin"])}
          <geom name="{side}_shin_col" type="capsule" fromto="0 0 0 {sh_dx_m:.5f} 0 {sh_dz_m:.5f}" size="0.0085"
                rgba="0 0 0 0" contype="{ct}" conaffinity="{ca}" group="1"/>
          {foot_b}
        """
        shin_b = _wrap_backlash(
            f"{side}_knee", "0 1 0", "-1.55 1.15",
            f"{side}_shin", rel_pos(f"{side}_shin", f"{side}_thigh"), shin_inner,
            backlash_deg=1.00,
        )

        th_dx_m = mm((P6.knee_x - P6.hip_pitch_x) * 0.85)
        th_dz_m = mm((P6.knee_z - P6.hip_pitch_z) * 0.85)
        thigh_inner = f"""
          <inertial pos="{th_dx_m*0.45:.5f} 0 {th_dz_m*0.45:.5f}" mass="{g_to_kg(m_thigh_g):.5f}"
                    diaginertia="{box_inertia(g_to_kg(m_thigh_g), 0.022, 0.032, 0.036)}"/>
          {" ".join(by_parent[f"{side}_thigh"])}
          <geom name="{side}_thigh_col" type="capsule" fromto="0 0 0 {th_dx_m:.5f} 0 {th_dz_m:.5f}" size="0.0085"
                rgba="0 0 0 0" contype="{ct}" conaffinity="{ca}" group="1"/>
          {shin_b}
        """
        thigh_b = _wrap_backlash(
            f"{side}_hip_pitch", "0 1 0", "-1.68 1.35",
            f"{side}_thigh", rel_pos(f"{side}_thigh", f"{side}_hip_roll_link"), thigh_inner,
            backlash_deg=1.00,
        )

        hr_inner = f"""
          <inertial pos="0.004 {mm(sgn*(P6.leg_y_plane - P6.hip_roll_y)):.5f} -0.024" mass="{g_to_kg(m_hr_g):.5f}"
                    diaginertia="{box_inertia(g_to_kg(m_hr_g), 0.026, 0.032, 0.028)}"/>
          {" ".join(by_parent[f"{side}_hip_roll_link"])}
          {thigh_b}
        """
        return _wrap_backlash(
            f"{side}_hip_roll", "1 0 0", "-0.62 0.62",
            f"{side}_hip_roll_link", rel_pos(f"{side}_hip_roll_link", "torso"), hr_inner,
            backlash_deg=1.00,
        )

    def build_wing_xml(side: str, sgn: float) -> str:
        m_wing_g = max(6.0, body_mass_g[f"wing_{side}_link"])
        wing_inner = f"""
          <inertial pos="0.032 {mm(sgn*10.0):.5f} 0.0" mass="{g_to_kg(m_wing_g):.5f}"
                    diaginertia="{box_inertia(g_to_kg(m_wing_g), 0.070, 0.016, 0.038)}"/>
          {" ".join(by_parent[f"wing_{side}_link"])}
          <geom name="wing_{side}_mid_d_col" type="capsule"
                fromto="0.022 {mm(sgn*12.0):.5f} -0.012 0.052 {mm(sgn*10.0):.5f} -0.010" size="0.0048"
                rgba="0 0 0 0" contype="{GROUND_BIT | WING_BIT}" conaffinity="{PROP_BIT}" group="1"
                condim="3" friction="1.65 0.02 0.01" solref="0.014 1.0"/>
          <geom name="wing_{side}_mid_u_col" type="capsule"
                fromto="0.022 {mm(sgn*12.0):.5f} 0.012 0.052 {mm(sgn*10.0):.5f} 0.010" size="0.0048"
                rgba="0 0 0 0" contype="{GROUND_BIT | WING_BIT}" conaffinity="{PROP_BIT}" group="1"
                condim="3" friction="1.65 0.02 0.01" solref="0.014 1.0"/>
          <geom name="wing_{side}_tip_d_col" type="capsule"
                fromto="0.055 {mm(sgn*12.0):.5f} -0.009 0.076 {mm(sgn*8.0):.5f} -0.008" size="0.0050"
                rgba="0 0 0 0" contype="{GROUND_BIT | WING_BIT}" conaffinity="{PROP_BIT}" group="1"
                condim="3" friction="1.95 0.03 0.02" solref="0.012 1.0"/>
          <geom name="wing_{side}_tip_m_col" type="capsule"
                fromto="0.055 {mm(sgn*12.0):.5f} 0.000 0.076 {mm(sgn*8.0):.5f} 0.000" size="0.0054"
                rgba="0 0 0 0" contype="{GROUND_BIT | WING_BIT}" conaffinity="{PROP_BIT}" group="1"
                condim="3" friction="1.95 0.03 0.02" solref="0.012 1.0"/>
          <geom name="wing_{side}_tip_u_col" type="capsule"
                fromto="0.055 {mm(sgn*12.0):.5f} 0.009 0.076 {mm(sgn*8.0):.5f} 0.008" size="0.0050"
                rgba="0 0 0 0" contype="{GROUND_BIT | WING_BIT}" conaffinity="{PROP_BIT}" group="1"
                condim="3" friction="1.95 0.03 0.02" solref="0.012 1.0"/>
        """
        return _wrap_backlash(
            f"wing_{side}_pitch", "0 1 0", "-2.45 2.45",
            f"wing_{side}_link", rel_pos(f"wing_{side}_link", "torso"), wing_inner,
            backlash_deg=1.25, armature=0.00024, damping=0.009,
        )

    # Head + 3-DOF Neck (3x MG90S, ±1.25° backlash) + Dynamic SK16 Pupil + Onboard Leica Cam + Magnetic Mini-Gat
    m_head_g = max(55.0, body_mass_g["head"])
    m_neck_yaw_g = max(14.0, body_mass_g["neck_yaw_link"])
    m_neck_pitch_g = max(2.5, body_mass_g["neck_pitch_link"])
    m_tail_g = max(4.5, body_mass_g["tail_link"])
    m_torso_g = max(180.0, body_mass_g["torso"])

    hx_rel = mm(P6.head_center_x - P6.head_roll_x)
    hz_rel = mm(P6.head_center_z - P6.head_roll_z)
    barrel_front_x = P6.head_center_x + P6.head_len_x * 0.5 - 1.2 + P6.main_barrel_protrude
    pupil_x = mm((barrel_front_x - 2.75) - P6.head_roll_x)
    pupil_y = mm(P6.main_lens_y)
    pupil_z = mm(P6.main_lens_z - P6.head_roll_z)
    gat_z = mm((P6.head_center_z + P6.head_height_z * 0.5 + 0.5) - P6.head_roll_z)
    _bought_by_name = {b.name: b for b in build_v6_bought_components(P6)}
    _imu = _bought_by_name["mpu6050_imu"]
    _tof = _bought_by_name["vl53l0x_tof"]

    head_inner = f"""
          <inertial pos="{hx_rel:.5f} 0 {hz_rel:.5f}" mass="{g_to_kg(m_head_g):.5f}"
                    diaginertia="{box_inertia(g_to_kg(m_head_g), mm(P6.head_len_x), mm(P6.head_width_y), mm(P6.head_height_z))}"/>
          {" ".join(by_parent["head"])}
          <geom name="head_iris_pupil_vis" type="cylinder"
                pos="{pupil_x:.5f} {pupil_y:.5f} {pupil_z:.5f}" euler="0 1.5707963 0"
                size="0.0095 0.0008" rgba="0.015 0.018 0.028 1" contype="0" conaffinity="0" group="2"/>
          <geom name="worn_gat_black" type="mesh" mesh="v6_prop_gat_black"
                pos="{hx_rel:.5f} 0 {gat_z:.5f}" rgba="0.09 0.10 0.12 0" contype="0" conaffinity="0" group="2"/>
          <geom name="worn_gat_cord" type="mesh" mesh="v6_prop_gat_cord"
                pos="{hx_rel:.5f} 0 {gat_z:.5f}" rgba="0.12 0.30 0.72 0" contype="0" conaffinity="0" group="2"/>
          <geom name="head_col" type="box" pos="{hx_rel:.5f} 0 {hz_rel:.5f}"
                size="{mm(P6.head_len_x*0.48):.5f} {mm(P6.head_width_y*0.48):.5f} {mm(P6.head_height_z*0.48):.5f}"
                rgba="0 0 0 0" contype="{GROUND_BIT | TORSO_BIT}" conaffinity="{PROP_BIT}" group="1"/>
          <camera name="leica_cam" pos="{pupil_x + 0.004:.5f} {pupil_y:.5f} {pupil_z:.5f}"
                  xyaxes="0 -1 0 0 0 1" fovy="58"/>
          <site name="head_imu_site" pos="{mm(10.0 - P6.head_roll_x):.5f} 0.029 {mm(225.0 - P6.head_roll_z):.5f}" size="0.002"/>
    """
    head_b = _wrap_backlash(
        "head_roll", "1 0 0", "-0.55 0.55",
        "head", rel_pos("head", "neck_pitch_link"), head_inner,
        backlash_deg=1.25, armature=0.00022, damping=0.008,
    )
    np_inner = f"""
          <inertial pos="0 0 0.010" mass="{g_to_kg(m_neck_pitch_g):.5f}"
                    diaginertia="{box_inertia(g_to_kg(m_neck_pitch_g), 0.020, 0.034, 0.020)}"/>
          {" ".join(by_parent["neck_pitch_link"])}
          {head_b}
    """
    np_b = _wrap_backlash(
        "neck_pitch", "0 1 0", "-0.68 0.82",
        "neck_pitch_link", rel_pos("neck_pitch_link", "neck_yaw_link"), np_inner,
        backlash_deg=1.25, armature=0.00022, damping=0.008,
    )
    ny_inner = f"""
          <inertial pos="0 0 0.012" mass="{g_to_kg(m_neck_yaw_g):.5f}"
                    diaginertia="{box_inertia(g_to_kg(m_neck_yaw_g), 0.024, 0.032, 0.024)}"/>
          {" ".join(by_parent["neck_yaw_link"])}
          {np_b}
    """
    ny_b = _wrap_backlash(
        "neck_yaw", "0 0 1", "-2.20 2.20",
        "neck_yaw_link", rel_pos("neck_yaw_link", "torso"), ny_inner,
        backlash_deg=1.25, armature=0.00022, damping=0.008,
    )

    tail_inner = f"""
          <inertial pos="-0.038 0 0.036" mass="{g_to_kg(m_tail_g):.5f}"
                    diaginertia="{box_inertia(g_to_kg(m_tail_g), 0.075, 0.022, 0.065)}"/>
          {" ".join(by_parent["tail_link"])}
          <geom name="tail_col" type="capsule" fromto="-0.014 0 0.013 -0.074 0 0.071" size="0.0085"
                rgba="0 0 0 0" contype="{GROUND_BIT | TORSO_BIT}" conaffinity="{PROP_BIT}" group="1"/>
    """
    tail_b = _wrap_backlash(
        "tail_pitch", "0 1 0", "-1.25 1.05",
        "tail_link", rel_pos("tail_link", "torso"), tail_inner,
        backlash_deg=1.25, armature=0.00020, damping=0.008,
    )

    meshes_xml = "\n    ".join(f'<mesh name="{p["name"]}" file="{p["name"]}.stl"/>' for p in manifest["parts"])
    acts_xml = "\n    ".join(
        f'<motor name="{j}_act" joint="{j}" gear="1" ctrllimited="true" ctrlrange="-0.45 0.45"/>'
        for j in ACTUATED_JOINTS
    )

    z_lift = mm(17.0 + P6.skate_wheel_r) if with_skates else 0.0
    torso_pos_str = f"{mm(P6.torso_center_x):.5f} 0 {mm(P6.torso_center_z) + z_lift:.5f}"

    return f"""<mujoco model="kkachi_v6_lite">
  <compiler angle="radian" meshdir="../assets" texturedir="../assets" autolimits="true"/>
  <option timestep="0.001" gravity="0 0 -9.81" integrator="implicitfast" cone="elliptic" impratio="5"/>

  <visual>
    <global fovy="31" offwidth="1440" offheight="960"/>
    <headlight ambient="0.25 0.24 0.23" diffuse="0.34 0.33 0.31" specular="0.14 0.14 0.15"/>
    <quality shadowsize="4096"/>
    <map znear="0.01" zfar="8.0"/>
  </visual>

  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.93 0.91 0.87" rgb2="0.84 0.81 0.76" width="256" height="256"/>
    <texture name="oak_tex" type="2d" file="warm_oak_wood.png"/>
    <material name="oak_desk" texture="oak_tex" texrepeat="6 6" reflectance="0.04" shininess="0.18" specular="0.10"/>
    {meshes_xml}
  </asset>

  <worldbody>
    <light name="key_sun" pos="0.60 -0.95 1.15" dir="-0.42 0.58 -0.68" diffuse="0.88 0.85 0.79" specular="0.24 0.24 0.25" castshadow="true"/>
    <light name="fill_window" pos="-0.75 0.70 0.95" dir="0.50 -0.45 -0.60" diffuse="0.36 0.38 0.42" castshadow="false"/>

    <!-- Warm Natural Oak Wood Desk Surface -->
    <geom name="desk_floor" type="plane" size="1.5 1.5 0.05" material="oak_desk"
          contype="0" conaffinity="{GROUND_BIT | PROP_BIT}" condim="3" friction="1.25 0.012 0.008"/>

    <!-- Warm-Stone Ceramic Nest Resting Bowl & Resting Magnetic Mini-Gat on Desk (1:1 Master Photo Layout!) -->
    <geom name="nest_dock_vis" type="mesh" mesh="v6_prop_nest_dock" pos="-0.125 -0.125 0"
          rgba="0.72 0.68 0.61 1" contype="0" conaffinity="0" group="2"/>
    <geom name="desk_gat_black" type="mesh" mesh="v6_prop_gat_black" pos="-0.038 -0.158 0.001"
          rgba="0.09 0.10 0.12 1" contype="0" conaffinity="0" group="2"/>
    <geom name="desk_gat_cord" type="mesh" mesh="v6_prop_gat_cord" pos="-0.038 -0.158 0.001"
          rgba="0.15 0.28 0.60 1" contype="0" conaffinity="0" group="2"/>

    <!-- Real 8.0g Physical Rolled Memo Scroll (for 1-DoF Wing-Hug Carry & Drop!) -->
    <body name="memo_scroll" pos="0.240 -0.120 {mm(P6.scroll_d*0.5):.5f}">
      <freejoint name="scroll_free"/>
      <inertial pos="0 0 0" mass="0.008" diaginertia="4.2e-6 4.0e-7 4.2e-6"/>
      <geom type="mesh" mesh="v6_prop_scroll_ivory" rgba="0.89 0.85 0.77 1" contype="0" conaffinity="0" group="2"/>
      <geom type="mesh" mesh="v6_prop_scroll_band" rgba="0.15 0.28 0.60 1" contype="0" conaffinity="0" group="2"/>
      <geom name="scroll_col" type="cylinder" size="{mm(P6.scroll_d*0.5):.5f} {mm(P6.scroll_len*0.51):.5f}" euler="1.5707963 0 0"
            rgba="0 0 0 0" contype="{PROP_BIT}" conaffinity="{GROUND_BIT | TORSO_BIT | WING_BIT}" group="1"
            condim="3" friction="1.85 0.03 0.02" solref="0.012 1.0"/>
    </body>

    <!-- Real 12.0g Ø36mm Mini Desk Soccer Ball (for Closed-Loop Single-Leg KICK! Benchmark) -->
    <body name="soccer_ball" pos="0.250 0.140 0.018">
      <freejoint name="ball_free"/>
      <inertial pos="0 0 0" mass="0.012" diaginertia="1.6e-6 1.6e-6 1.6e-6"/>
      <geom name="ball_vis" type="sphere" size="0.018" rgba="0.96 0.46 0.14 1"
            contype="{PROP_BIT}" conaffinity="{GROUND_BIT | LEFT_LEG_BIT | RIGHT_LEG_BIT}"
            condim="3" friction="0.65 0.0008 0.0004" solref="0.006 0.42"/>
    </body>

    <!-- KKACHI-Droid v6.0 (243.0 mm · True 1.060x 2.5-Head Chibi · Zero-Solder 8x MG92B + 6x MG90S on PCA9685 @ 5.0V) -->
    <body name="torso" pos="{torso_pos_str}">
      <freejoint name="root"/>
      <inertial pos="0.0075 0 -0.004" mass="{g_to_kg(m_torso_g):.5f}"
                diaginertia="{box_inertia(g_to_kg(m_torso_g), 0.105, 0.095, 0.088)}"/>
      {" ".join(by_parent["torso"])}
      <geom name="torso_chest_cradle_col" type="ellipsoid" pos="0 0 0"
            size="{mm(P6.torso_rx):.5f} {mm(P6.torso_ry):.5f} {mm(P6.torso_rz):.5f}"
            rgba="0 0 0 0" contype="{GROUND_BIT | TORSO_BIT}" conaffinity="{PROP_BIT}" group="1"
            condim="3" friction="1.65 0.02 0.01"/>
      <!-- v6.1: real sensor positions. MPU6050 at the torso centre, VL53L0X in the lower-front pocket.
           The tof_site frame stays torso-aligned; the simulated beam is cast 45 deg below torso forward,
           which is exactly the physical 45-deg-down mounting. -->
      <site name="imu_site" pos="{mm(_imu.cx - P6.torso_center_x):.5f} 0 {mm(_imu.cz - P6.torso_center_z):.5f}" size="0.003"/>
      <site name="tof_site" pos="{mm(_tof.cx - P6.torso_center_x):.5f} 0 {mm(_tof.cz - P6.torso_center_z):.5f}" size="0.002"/>

      {ny_b}
      {tail_b}
      {build_wing_xml("left", 1.0)}
      {build_wing_xml("right", -1.0)}
      {build_leg_xml("left", 1.0)}
      {build_leg_xml("right", -1.0)}
    </body>
  </worldbody>

  <actuator>
    {acts_xml}
  </actuator>
</mujoco>
"""


def main() -> None:
    generate_warm_oak_texture()
    p_std = MJCF_DIR / "kkachi_v6.xml"
    p_sk = MJCF_DIR / "kkachi_v6_skates.xml"
    p_std.write_text(build_mjcf_xml(with_skates=False), encoding="utf-8")
    p_sk.write_text(build_mjcf_xml(with_skates=True), encoding="utf-8")

    m1 = mujoco.MjModel.from_xml_path(str(p_std))
    m2 = mujoco.MjModel.from_xml_path(str(p_sk))
    robot_mass_std = (sum(m1.body_mass[1:]) - 0.008 - 0.012) * 1000.0
    robot_mass_sk = (sum(m2.body_mass[1:]) - 0.008 - 0.012) * 1000.0
    print(f"[v6.0 MJCF] Standard: nq={m1.nq}, nv={m1.nv}, nu={m1.nu}, robot_mass={robot_mass_std:.1f}g (total incl props={sum(m1.body_mass[1:])*1000:.1f}g)")
    print(f"[v6.0 MJCF] Skates  : nq={m2.nq}, nv={m2.nv}, nu={m2.nu}, robot_mass={robot_mass_sk:.1f}g (total incl skates+props={sum(m2.body_mass[1:])*1000:.1f}g)")


if __name__ == "__main__":
    main()
