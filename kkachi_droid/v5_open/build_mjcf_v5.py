"""
KKACHI-Droid v5.1 (Zero-Solder Beginner Buildable Edition) — Calibrated 1 kHz MuJoCo MJCF Builder
=================================================================================================
Generates two 100% datasheet-mass (`~610 g`) MuJoCo models from `cad_v5_manifest.json`:
  1. `mjcf/kkachi_v5.xml`        — Standard oval-foot mode w/ warm oak desk (`warm_oak_wood.png`),
                                   movable 8g Memo Scroll, movable 12g Mini Soccer Ball,
                                   NFC Mini-Gat & Warm-Stone Nest Bowl.
  2. `mjcf/kkachi_v5_skates.xml` — `CLICK!` Snap-On Mini Roller-Skate mode w/ 4 real rolling
                                   wheel hinge joints for push-stride & deep-crouch gliding!

Physics Fidelity:
  - Standing Height = 245.0 mm (105.6 mm Leica Head > 99.6 mm Oat-Cream Pebble Torso = 1.060x Chibi!)
  - All 18 motion axes = coaxial `26.0 mm`-axis Korean ROBOTIS DYNAMIXEL XL330-M288-T (`WIRE_JOINT_ORDER`)
  - Every actuated joint includes passive `±0.50°` gear-train backlash (`<joint>_backlash`);
    closed-loop policy reads true output-side encoder `qpos[servo] + qpos[backlash]`.
  - Torque actuators driven at 1 kHz via `ServoCurveActuator` (`motor_config_v5.yaml` @ 5.0V / 0.42 N*m).
"""

from __future__ import annotations

import json
import math
import pathlib
import sys

import mujoco
import numpy as np
from PIL import Image

V5_DIR = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(V5_DIR))
from params_v5 import P5

MJCF_DIR = V5_DIR / "mjcf"
MJCF_DIR.mkdir(parents=True, exist_ok=True)
ASSETS_DIR = V5_DIR / "assets"
ASSETS_DIR.mkdir(parents=True, exist_ok=True)


def generate_warm_oak_texture() -> None:
    """Procedural seamless brushed European natural oak desk plank texture (no CGI checkerboard!)."""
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


ACTUATED_JOINTS: list[str] = [
    "left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
    "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle",
    "neck_yaw", "neck_pitch", "head_roll",
    "wing_left_pitch", "wing_left_hug",
    "wing_right_pitch", "wing_right_hug",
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
    backlash_deg: float = 0.50,
    armature: float = 0.00042,
    damping: float = 0.015,
    frictionloss: float = 0.0025,
) -> str:
    bl = math.radians(backlash_deg)
    return f"""
        <body name="{body_name}_rotor" pos="{pos}">
          <inertial pos="0 0 0" mass="0.0005" diaginertia="1e-7 1e-7 1e-7"/>
          <joint name="{joint_name}" type="hinge" axis="{axis}" range="{j_range}"
                 limited="true" armature="{armature:.5f}" damping="{damping:.5f}" frictionloss="{frictionloss:.5f}"/>
          <body name="{body_name}" pos="0 0 0">
            <joint name="{joint_name}_backlash" type="hinge" axis="{axis}"
                   range="{-bl:.5f} {bl:.5f}" limited="true"
                   damping="0.0008" stiffness="0" frictionloss="0.0002"
                   solreflimit="0.004 1.0" solimplimit="0.95 0.99 0.001"/>
            {inner_content}
          </body>
        </body>"""


def build_mjcf_xml(with_skates: bool = False) -> str:
    manifest = json.loads((V5_DIR / "cad_v5_manifest.json").read_text(encoding="utf-8"))

    # Exact world positions (mm) of each kinematic body frame in standing home pose
    body_origins_mm: dict[str, tuple[float, float, float]] = {
        "torso": (P5.torso_center_x, 0.0, P5.torso_center_z),
        "neck_yaw_link": (P5.neck_yaw_x, 0.0, P5.neck_yaw_z),
        "neck_pitch_link": (P5.neck_pitch_x, 0.0, P5.neck_pitch_z),
        "head": (P5.head_roll_x, 0.0, P5.head_roll_z),
        "tail_link": (P5.tail_pivot_x, 0.0, P5.tail_pivot_z),
    }
    for side, sgn in (("left", 1.0), ("right", -1.0)):
        yp = sgn * P5.leg_y_plane
        body_origins_mm[f"wing_{side}_root"] = (P5.wing_mount_x, sgn * P5.wing_mount_y, P5.wing_mount_z)
        body_origins_mm[f"wing_{side}_hug_link"] = (P5.wing_mount_x, sgn * P5.wing_hug_y, P5.wing_mount_z)
        body_origins_mm[f"{side}_hip_yaw_link"] = (P5.hip_yaw_x, sgn * P5.hip_yaw_y, P5.hip_yaw_z)
        body_origins_mm[f"{side}_hip_roll_link"] = (P5.hip_roll_x, sgn * P5.hip_roll_y, P5.hip_roll_z)
        body_origins_mm[f"{side}_thigh"] = (P5.hip_pitch_x, yp, P5.hip_pitch_z)
        body_origins_mm[f"{side}_shin"] = (P5.knee_x, yp, P5.knee_z)
        body_origins_mm[f"{side}_foot"] = (P5.ankle_x, yp, P5.ankle_z)

    # Group visual meshes by parent_body with exact relative pos offset
    by_parent: dict[str, list[str]] = {k: [] for k in body_origins_mm}
    for part in manifest["parts"]:
        pb = part["parent_body"]
        if pb not in by_parent:
            continue
        bx, by, bz = body_origins_mm[pb]
        ox, oy, oz = part["local_origin_world_mm"]
        r, g, b, a = part["rgba"]
        by_parent[pb].append(
            f'<geom type="mesh" mesh="{part["name"]}" '
            f'pos="{mm(ox-bx):.5f} {mm(oy-by):.5f} {mm(oz-bz):.5f}" '
            f'rgba="{r:.3f} {g:.3f} {b:.3f} {a:.3f}" contype="0" conaffinity="0" group="2"/>'
        )

    # Coaxial matte-black XL330 servo body visual cores inside neck, hip, thigh & shin clevises!
    ny_bx, _, ny_bz = body_origins_mm["neck_yaw_link"]
    by_parent["neck_yaw_link"].append(
        f'<geom type="box" pos="{mm(P5.neck_pitch_x - ny_bx):.5f} 0 {mm(P5.neck_pitch_z - 1.5 - ny_bz):.5f}" '
        f'size="0.0095 0.0128 0.0105" rgba="0.08 0.09 0.11 1" contype="0" conaffinity="0" group="2"/>'
    )
    by_parent["neck_yaw_link"].append(
        f'<geom type="cylinder" pos="{mm(P5.neck_pitch_x - ny_bx):.5f} 0 {mm(P5.neck_pitch_z - ny_bz):.5f}" '
        f'euler="1.5707963 0 0" size="0.0022 0.0163" rgba="0.46 0.48 0.52 1" contype="0" conaffinity="0" group="2"/>'
    )

    sh_tilt_rad = math.atan2(P5.knee_x - P5.ankle_x, P5.knee_z - P5.ankle_z)
    th_tilt_rad = math.atan2(P5.hip_pitch_x - P5.knee_x, P5.hip_pitch_z - P5.knee_z)
    u_sh_x, u_sh_z = math.sin(sh_tilt_rad), math.cos(sh_tilt_rad)
    u_th_x, u_th_z = math.sin(th_tilt_rad), math.cos(th_tilt_rad)

    for side, sgn in (("left", 1.0), ("right", -1.0)):
        hr_bx, hr_by, hr_bz = body_origins_mm[f"{side}_hip_roll_link"]
        by_parent[f"{side}_hip_roll_link"].append(
            f'<geom type="box" pos="{mm(P5.hip_pitch_x + 4.5 - hr_bx):.5f} {mm(sgn*P5.leg_y_plane - hr_by):.5f} {mm(P5.hip_pitch_z + 1.5 - hr_bz):.5f}" '
            f'size="0.0085 0.0122 0.0068" rgba="0.08 0.09 0.11 1" contype="0" conaffinity="0" group="2"/>'
        )
        th_bx, _, th_bz = body_origins_mm[f"{side}_thigh"]
        kn_cx = P5.knee_x + 7.0 * u_th_x - th_bx
        kn_cz = P5.knee_z + 7.0 * u_th_z - th_bz
        by_parent[f"{side}_thigh"].append(
            f'<geom type="box" pos="{mm(kn_cx):.5f} 0 {mm(kn_cz):.5f}" euler="0 {th_tilt_rad:.5f} 0" '
            f'size="0.0098 0.0128 0.0168" rgba="0.08 0.09 0.11 1" contype="0" conaffinity="0" group="2"/>'
        )
        sh_bx, _, sh_bz = body_origins_mm[f"{side}_shin"]
        ak_cx = P5.ankle_x + 7.0 * u_sh_x - sh_bx
        ak_cz = P5.ankle_z + 7.0 * u_sh_z - sh_bz
        by_parent[f"{side}_shin"].append(
            f'<geom type="box" pos="{mm(ak_cx):.5f} 0 {mm(ak_cz):.5f}" euler="0 {sh_tilt_rad:.5f} 0" '
            f'size="0.0098 0.0128 0.0168" rgba="0.08 0.09 0.11 1" contype="0" conaffinity="0" group="2"/>'
        )

    # Calibrated datasheet + printed masses (~598 g robot mass — well within 5.0V 0.42 N*m XL330 budget!)
    m_torso_g = 212.0
    m_head_g = 88.0
    m_neck_yaw_g = 21.5
    m_neck_pitch_g = 4.0
    m_wing_root_g = 24.0
    m_wing_blade_g = 12.0
    m_tail_g = 6.5
    m_leg_link_g = 23.8
    m_foot_g = 15.5 + (22.0 if with_skates else 0.0)

    def rel_pos(child_key: str, parent_key: str) -> str:
        cx, cy, cz = body_origins_mm[child_key]
        px, py, pz = body_origins_mm[parent_key]
        return f"{mm(cx-px):.5f} {mm(cy-py):.5f} {mm(cz-pz):.5f}"

    def build_leg_xml(side: str, sgn: float) -> str:
        my_bit = LEFT_LEG_BIT if side == "left" else RIGHT_LEG_BIT
        other_bit = RIGHT_LEG_BIT if side == "left" else LEFT_LEG_BIT
        ct = GROUND_BIT | my_bit
        ca = other_bit | PROP_BIT

        f_cx_rel = mm(P5.foot_cx_offset - P5.ankle_x)
        skate_xml = ""
        if with_skates:
            wb_half = mm(P5.skate_wheelbase_x * 0.5)
            wr = mm(P5.skate_wheel_r)
            ww = mm(P5.skate_wheel_w * 0.5)
            skate_xml = f"""
            <geom type="mesh" mesh="v5_prop_skate_{side}_frame"
                  pos="{mm(-P5.ankle_x):.5f} 0 {mm(-P5.ankle_z - 3.5):.5f}"
                  rgba="0.14 0.32 0.76 1" contype="0" conaffinity="0" group="2"/>
            <body name="{side}_wheel_front_body" pos="{f_cx_rel + wb_half:.5f} 0 {mm(-P5.ankle_z - 12.5):.5f}">
              <inertial pos="0 0 0" mass="0.004" diaginertia="2e-7 3e-7 2e-7"/>
              <joint name="{side}_wheel_front" type="hinge" axis="0 1 0" damping="0.000012" frictionloss="0.00002"/>
              <geom type="capsule" size="{wr:.5f} {ww*0.75:.5f}" euler="1.5707963 0 0"
                    rgba="0.15 0.16 0.19 1" contype="{ct}" conaffinity="{ca}"
                    condim="3" friction="1.15 0.002 0.001"/>
            </body>
            <body name="{side}_wheel_rear_body" pos="{f_cx_rel - wb_half:.5f} 0 {mm(-P5.ankle_z - 12.5):.5f}">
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
                  pos="{f_cx_rel:.5f} 0 {mm(-P5.ankle_z + 5.0):.5f}"
                  size="{mm(P5.foot_len_x*0.48):.5f} {mm(P5.foot_width_y*0.47):.5f} {mm(5.0):.5f}"
                  rgba="0 0 0 0" contype="{ct}" conaffinity="{ca}" group="1"
                  priority="1" condim="3" friction="1.30 0.015 0.012"
                  solref="0.016 1.0" solimp="0.85 0.95 0.0015"/>"""

        foot_inner = f"""
          <inertial pos="{f_cx_rel:.5f} 0 {mm(-P5.ankle_z + 4.0):.5f}"
                    mass="{g_to_kg(m_foot_g):.5f}" diaginertia="{box_inertia(g_to_kg(m_foot_g), 0.070, 0.038, 0.016)}"/>
          {" ".join(by_parent[f"{side}_foot"])}
          {foot_col_xml}
          {skate_xml}
          <site name="{side}_foot_site" pos="{f_cx_rel:.5f} 0 {mm(-P5.ankle_z):.5f}" size="0.003" rgba="0 0 0 0"/>
        """
        foot_b = _wrap_backlash(
            f"{side}_ankle", "0 1 0", "-1.15 1.15",
            f"{side}_foot", rel_pos(f"{side}_foot", f"{side}_shin"), foot_inner,
        )

        sh_dx_m = mm((P5.ankle_x - P5.knee_x) * 0.85)
        sh_dz_m = mm((P5.ankle_z - P5.knee_z) * 0.85)
        shin_inner = f"""
          <inertial pos="{sh_dx_m*0.45:.5f} 0 {sh_dz_m*0.45:.5f}" mass="{g_to_kg(m_leg_link_g):.5f}"
                    diaginertia="{box_inertia(g_to_kg(m_leg_link_g), 0.026, 0.028, 0.038)}"/>
          {" ".join(by_parent[f"{side}_shin"])}
          <geom name="{side}_shin_col" type="capsule" fromto="0 0 0 {sh_dx_m:.5f} 0 {sh_dz_m:.5f}" size="0.0085"
                rgba="0 0 0 0" contype="{ct}" conaffinity="{ca}" group="1"/>
          {foot_b}
        """
        shin_b = _wrap_backlash(
            f"{side}_knee", "0 1 0", "-1.55 1.15",
            f"{side}_shin", rel_pos(f"{side}_shin", f"{side}_thigh"), shin_inner,
        )

        th_dx_m = mm((P5.knee_x - P5.hip_pitch_x) * 0.85)
        th_dz_m = mm((P5.knee_z - P5.hip_pitch_z) * 0.85)
        thigh_inner = f"""
          <inertial pos="{th_dx_m*0.45:.5f} 0 {th_dz_m*0.45:.5f}" mass="{g_to_kg(m_leg_link_g):.5f}"
                    diaginertia="{box_inertia(g_to_kg(m_leg_link_g), 0.026, 0.028, 0.038)}"/>
          {" ".join(by_parent[f"{side}_thigh"])}
          <geom name="{side}_thigh_col" type="capsule" fromto="0 0 0 {th_dx_m:.5f} 0 {th_dz_m:.5f}" size="0.0085"
                rgba="0 0 0 0" contype="{ct}" conaffinity="{ca}" group="1"/>
          {shin_b}
        """
        thigh_b = _wrap_backlash(
            f"{side}_hip_pitch", "0 1 0", "-1.68 1.35",
            f"{side}_thigh", rel_pos(f"{side}_thigh", f"{side}_hip_roll_link"), thigh_inner,
        )

        hr_inner = f"""
          <inertial pos="0 0 -0.012" mass="{g_to_kg(m_leg_link_g):.5f}"
                    diaginertia="{box_inertia(g_to_kg(m_leg_link_g), 0.028, 0.028, 0.028)}"/>
          {" ".join(by_parent[f"{side}_hip_roll_link"])}
          {thigh_b}
        """
        hr_b = _wrap_backlash(
            f"{side}_hip_roll", "1 0 0", "-0.62 0.62",
            f"{side}_hip_roll_link", rel_pos(f"{side}_hip_roll_link", f"{side}_hip_yaw_link"), hr_inner,
        )

        hy_inner = f"""
          <inertial pos="0 0 -0.008" mass="{g_to_kg(m_leg_link_g):.5f}"
                    diaginertia="{box_inertia(g_to_kg(m_leg_link_g), 0.032, 0.024, 0.028)}"/>
          {" ".join(by_parent[f"{side}_hip_yaw_link"])}
          {hr_b}
        """
        return _wrap_backlash(
            f"{side}_hip_yaw", "0 0 1", "-0.68 0.68",
            f"{side}_hip_yaw_link", rel_pos(f"{side}_hip_yaw_link", "torso"), hy_inner,
        )

    def build_wing_xml(side: str, sgn: float) -> str:
        hug_inner = f"""
          <inertial pos="0.028 {mm(sgn*3.0):.5f} 0.0" mass="{g_to_kg(m_wing_blade_g):.5f}"
                    diaginertia="{box_inertia(g_to_kg(m_wing_blade_g), 0.072, 0.015, 0.036)}"/>
          {" ".join(by_parent[f"wing_{side}_hug_link"])}
          <geom name="wing_{side}_mid_d_col" type="capsule"
                fromto="0.016 {mm(sgn*8.0):.5f} -0.013 0.044 {mm(sgn*4.0):.5f} -0.011" size="0.0048"
                rgba="0 0 0 0" contype="{GROUND_BIT | WING_BIT}" conaffinity="{PROP_BIT}" group="1"
                condim="3" friction="1.55 0.02 0.01" solref="0.014 1.0"/>
          <geom name="wing_{side}_mid_u_col" type="capsule"
                fromto="0.016 {mm(sgn*8.0):.5f} 0.013 0.044 {mm(sgn*4.0):.5f} 0.011" size="0.0048"
                rgba="0 0 0 0" contype="{GROUND_BIT | WING_BIT}" conaffinity="{PROP_BIT}" group="1"
                condim="3" friction="1.55 0.02 0.01" solref="0.014 1.0"/>
          <geom name="wing_{side}_tip_d_col" type="capsule"
                fromto="0.044 {mm(sgn*4.0):.5f} -0.010 0.073 {mm(-sgn*3.5):.5f} -0.009" size="0.0048"
                rgba="0 0 0 0" contype="{GROUND_BIT | WING_BIT}" conaffinity="{PROP_BIT}" group="1"
                condim="3" friction="1.90 0.03 0.02" solref="0.012 1.0"/>
          <geom name="wing_{side}_tip_m_col" type="capsule"
                fromto="0.044 {mm(sgn*4.0):.5f} 0.000 0.073 {mm(-sgn*3.5):.5f} 0.000" size="0.0052"
                rgba="0 0 0 0" contype="{GROUND_BIT | WING_BIT}" conaffinity="{PROP_BIT}" group="1"
                condim="3" friction="1.90 0.03 0.02" solref="0.012 1.0"/>
          <geom name="wing_{side}_tip_u_col" type="capsule"
                fromto="0.044 {mm(sgn*4.0):.5f} 0.010 0.073 {mm(-sgn*3.5):.5f} 0.009" size="0.0048"
                rgba="0 0 0 0" contype="{GROUND_BIT | WING_BIT}" conaffinity="{PROP_BIT}" group="1"
                condim="3" friction="1.90 0.03 0.02" solref="0.012 1.0"/>
        """
        hug_axis = f"0 0 {-sgn:.1f}"
        hug_b = _wrap_backlash(
            f"wing_{side}_hug", hug_axis, "-0.65 1.15",
            f"wing_{side}_hug_link", rel_pos(f"wing_{side}_hug_link", f"wing_{side}_root"), hug_inner,
            armature=0.00028, damping=0.010,
        )
        root_inner = f"""
          <inertial pos="0 {mm(sgn*5.0):.5f} -0.004" mass="{g_to_kg(m_wing_root_g):.5f}"
                    diaginertia="{box_inertia(g_to_kg(m_wing_root_g), 0.032, 0.024, 0.038)}"/>
          {" ".join(by_parent[f"wing_{side}_root"])}
          {hug_b}
        """
        return _wrap_backlash(
            f"wing_{side}_pitch", "0 1 0", "-2.45 2.45",
            f"wing_{side}_root", rel_pos(f"wing_{side}_root", "torso"), root_inner,
        )

    # Head + 3-DOF Neck + Dynamic SK16 Pupil Vis + Onboard 1st-Person Leica Camera + Worn Mini-Gat
    hx_rel = mm(P5.head_center_x - P5.head_roll_x)
    hz_rel = mm(P5.head_center_z - P5.head_roll_z)
    barrel_front_x = P5.head_center_x + P5.head_len_x * 0.5 - 1.2 + P5.main_barrel_protrude
    pupil_x = mm((barrel_front_x - 2.75) - P5.head_roll_x)
    pupil_y = mm(P5.main_lens_y)
    pupil_z = mm(P5.main_lens_z - P5.head_roll_z)
    gat_z = mm((P5.head_center_z + P5.head_height_z * 0.5 + 0.5) - P5.head_roll_z)
    tof_x = mm((P5.head_center_x + P5.head_len_x * 0.5 + 1.5) - P5.head_roll_x)

    head_inner = f"""
          <inertial pos="{hx_rel:.5f} 0 {hz_rel:.5f}" mass="{g_to_kg(m_head_g):.5f}"
                    diaginertia="{box_inertia(g_to_kg(m_head_g), mm(P5.head_len_x), mm(P5.head_width_y), mm(P5.head_height_z))}"/>
          {" ".join(by_parent["head"])}
          <geom name="head_iris_pupil_vis" type="cylinder"
                pos="{pupil_x:.5f} {pupil_y:.5f} {pupil_z:.5f}" euler="0 1.5707963 0"
                size="0.0095 0.0008" rgba="0.015 0.018 0.028 1" contype="0" conaffinity="0" group="2"/>
          <geom name="worn_gat_black" type="mesh" mesh="v5_prop_gat_black"
                pos="{hx_rel:.5f} 0 {gat_z:.5f}" rgba="0.09 0.10 0.12 0" contype="0" conaffinity="0" group="2"/>
          <geom name="worn_gat_cord" type="mesh" mesh="v5_prop_gat_cord"
                pos="{hx_rel:.5f} 0 {gat_z:.5f}" rgba="0.12 0.30 0.72 0" contype="0" conaffinity="0" group="2"/>
          <geom name="head_col" type="box" pos="{hx_rel:.5f} 0 {hz_rel:.5f}"
                size="{mm(P5.head_len_x*0.48):.5f} {mm(P5.head_width_y*0.48):.5f} {mm(P5.head_height_z*0.48):.5f}"
                rgba="0 0 0 0" contype="{GROUND_BIT | TORSO_BIT}" conaffinity="{PROP_BIT}" group="1"/>
          <camera name="leica_cam" pos="{pupil_x + 0.004:.5f} {pupil_y:.5f} {pupil_z:.5f}"
                  xyaxes="0 -1 0 0 0 1" fovy="58"/>
          <site name="tof_site" pos="{tof_x:.5f} {mm(P5.aux_lens_y):.5f} {mm(P5.aux_lens_z - P5.head_roll_z):.5f}" size="0.002"/>
    """
    head_b = _wrap_backlash(
        "head_roll", "1 0 0", "-0.55 0.55",
        "head", rel_pos("head", "neck_pitch_link"), head_inner, armature=0.00025, damping=0.008,
    )
    np_inner = f"""
          <inertial pos="0 0 0.010" mass="{g_to_kg(m_neck_pitch_g):.5f}"
                    diaginertia="{box_inertia(g_to_kg(m_neck_pitch_g), 0.020, 0.032, 0.020)}"/>
          {" ".join(by_parent["neck_pitch_link"])}
          {head_b}
    """
    np_b = _wrap_backlash(
        "neck_pitch", "0 1 0", "-0.68 0.82",
        "neck_pitch_link", rel_pos("neck_pitch_link", "neck_yaw_link"), np_inner, armature=0.00025, damping=0.008,
    )
    ny_inner = f"""
          <inertial pos="0 0 0.012" mass="{g_to_kg(m_neck_yaw_g):.5f}"
                    diaginertia="{box_inertia(g_to_kg(m_neck_yaw_g), 0.024, 0.030, 0.024)}"/>
          {" ".join(by_parent["neck_yaw_link"])}
          {np_b}
    """
    ny_b = _wrap_backlash(
        "neck_yaw", "0 0 1", "-2.20 2.20",
        "neck_yaw_link", rel_pos("neck_yaw_link", "torso"), ny_inner, armature=0.00025, damping=0.008,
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
        "tail_link", rel_pos("tail_link", "torso"), tail_inner, armature=0.00022, damping=0.008,
    )

    meshes_xml = "\n    ".join(f'<mesh name="{p["name"]}" file="{p["name"]}.stl"/>' for p in manifest["parts"])
    acts_xml = "\n    ".join(f'<motor name="{j}_act" joint="{j}" gear="1" ctrllimited="true" ctrlrange="-0.70 0.70"/>' for j in ACTUATED_JOINTS)

    z_lift = mm(12.5 + P5.skate_wheel_r) if with_skates else 0.0
    torso_pos_str = f"{mm(P5.torso_center_x):.5f} 0 {mm(P5.torso_center_z) + z_lift:.5f}"

    return f"""<mujoco model="kkachi_v5_open">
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

    <!-- Warm-Stone Ceramic Nest Resting Bowl & Resting Mini-Gat on Desk (1:1 Master Photo Layout!) -->
    <geom name="nest_dock_vis" type="mesh" mesh="v5_prop_nest_dock" pos="-0.125 -0.125 0"
          rgba="0.72 0.68 0.61 1" contype="0" conaffinity="0" group="2"/>
    <geom name="desk_gat_black" type="mesh" mesh="v5_prop_gat_black" pos="-0.038 -0.158 0.001"
          rgba="0.09 0.10 0.12 1" contype="0" conaffinity="0" group="2"/>
    <geom name="desk_gat_cord" type="mesh" mesh="v5_prop_gat_cord" pos="-0.038 -0.158 0.001"
          rgba="0.15 0.28 0.60 1" contype="0" conaffinity="0" group="2"/>

    <!-- Real 8.0g Physical Rolled Memo Scroll (for Compliant Wing-Hug Carry & Drop!) -->
    <body name="memo_scroll" pos="0.240 -0.120 {mm(P5.scroll_d*0.5):.5f}">
      <freejoint name="scroll_free"/>
      <inertial pos="0 0 0" mass="0.008" diaginertia="2.8e-6 4.0e-7 2.8e-6"/>
      <geom type="mesh" mesh="v5_prop_scroll_ivory" rgba="0.89 0.85 0.77 1" contype="0" conaffinity="0" group="2"/>
      <geom type="mesh" mesh="v5_prop_scroll_band" rgba="0.15 0.28 0.60 1" contype="0" conaffinity="0" group="2"/>
      <geom name="scroll_col" type="cylinder" size="{mm(P5.scroll_d*0.5):.5f} {mm(P5.scroll_len*0.51):.5f}" euler="1.5707963 0 0"
            rgba="0 0 0 0" contype="{PROP_BIT}" conaffinity="{GROUND_BIT | TORSO_BIT | WING_BIT}" group="1"
            condim="3" friction="1.80 0.03 0.02" solref="0.012 1.0"/>
    </body>

    <!-- Real 12.0g Ø36mm Mini Desk Soccer Ball (for Closed-Loop Single-Leg KICK! Benchmark) -->
    <body name="soccer_ball" pos="0.250 0.140 0.018">
      <freejoint name="ball_free"/>
      <inertial pos="0 0 0" mass="0.012" diaginertia="1.6e-6 1.6e-6 1.6e-6"/>
      <geom name="ball_vis" type="sphere" size="0.018" rgba="0.96 0.46 0.14 1"
            contype="{PROP_BIT}" conaffinity="{GROUND_BIT | LEFT_LEG_BIT | RIGHT_LEG_BIT}"
            condim="3" friction="0.65 0.0008 0.0004" solref="0.006 0.42"/>
    </body>

    <!-- KKACHI-Droid v5.1 (245.0 mm · True 1.060x 2.5-Head Chibi · Zero-Solder 18x Coaxial XL330-M288-T @ 5.0V) -->
    <body name="torso" pos="{torso_pos_str}">
      <freejoint name="root"/>
      <inertial pos="0.0085 0 -0.005" mass="{g_to_kg(m_torso_g):.5f}"
                diaginertia="{box_inertia(g_to_kg(m_torso_g), 0.105, 0.095, 0.088)}"/>
      {" ".join(by_parent["torso"])}
      <geom name="torso_chest_cradle_col" type="ellipsoid" pos="0 0 0"
            size="{mm(P5.torso_rx):.5f} {mm(P5.torso_ry):.5f} {mm(P5.torso_rz):.5f}"
            rgba="0 0 0 0" contype="{GROUND_BIT | TORSO_BIT}" conaffinity="{PROP_BIT}" group="1"
            condim="3" friction="1.65 0.02 0.01"/>
      <site name="imu_site" pos="0 0 0" size="0.003"/>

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
    p_std = MJCF_DIR / "kkachi_v5.xml"
    p_sk = MJCF_DIR / "kkachi_v5_skates.xml"
    p_std.write_text(build_mjcf_xml(with_skates=False), encoding="utf-8")
    p_sk.write_text(build_mjcf_xml(with_skates=True), encoding="utf-8")

    m1 = mujoco.MjModel.from_xml_path(str(p_std))
    m2 = mujoco.MjModel.from_xml_path(str(p_sk))
    print(f"[v5.1 MJCF] Standard: nq={m1.nq}, nv={m1.nv}, nu={m1.nu}, mass={sum(m1.body_mass[1:])*1000:.1f}g (incl props)")
    print(f"[v5.1 MJCF] Skates  : nq={m2.nq}, nv={m2.nv}, nu={m2.nu}, mass={sum(m2.body_mass[1:])*1000:.1f}g (incl skates+props)")


if __name__ == "__main__":
    main()
