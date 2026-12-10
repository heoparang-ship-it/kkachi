#!/usr/bin/env python3
"""
KKACHI-Droid v5.1 Interactive Hardware Atlas — Asset & Manifest Generator
=========================================================================
Generates all verified data & publication-grade orthographic/isometric visual assets
directly from the real watertight B-Rep STLs (`stl_print_mm/*.stl`, 58 parts) and
exact datasheet components (`params_v5.py`, `parts_v5.json`, `bought_solids/*.stl`,
`BOM_v5_OPEN_SOURCE.csv`):

  1. `atlas_v5/data/atlas_manifest.json`
  2. `atlas_v5/assets/knolling_parts.png`     (2200x1250 px, #F6F5F0, 100 MM bar)
  3. `atlas_v5/assets/knolling_fasteners.png` (2200x420 px,  #F6F5F0, 10 MM bar)
  4. `atlas_v5/assets/steps/step_01.png` .. `step_30.png` (900x640 px RGBA, iso CAD)

Run:
  /Users/pr/Documents/오리/.venv/bin/python render_atlas_assets.py --all
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import pathlib
import sys
import time
from typing import Any

import mujoco
import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFilter, ImageFont
from scipy.ndimage import binary_dilation, gaussian_filter

ATLAS_DIR = pathlib.Path(__file__).resolve().parent
V5_DIR = ATLAS_DIR.parent
STL_DIR = V5_DIR / "stl_print_mm"
BOUGHT_DIR = V5_DIR / "bought_solids"
DATA_DIR = ATLAS_DIR / "data"
ASSETS_DIR = ATLAS_DIR / "assets"
STEPS_DIR = ASSETS_DIR / "steps"

sys.path.insert(0, str(V5_DIR))
from params_v5 import P5, BoughtBox, build_v5_bought_components, servo_joint_pivots

PAPER_HEX = "#F6F5F0"
PAPER_RGB = (246, 245, 240)
INK_RGB = (24, 24, 22)
SUBTLE_INK_RGB = (102, 100, 94)
SAPPHIRE_RGB = (35, 75, 158)

# ======================================================================================
# 1. Ground-Truth Metadata Tables (Matched 1:1 to params_v5.py, deploy_v5_dynamixel.py,
#    build_mjcf_v5.py, and ASSEMBLY_GUIDE_KO.md)
# ======================================================================================

SERVO_DXL_ID: dict[str, int] = {
    "left_hip_yaw_xl330": 1,
    "left_hip_roll_xl330": 2,
    "left_hip_pitch_xl330": 3,
    "left_knee_xl330": 4,
    "left_ankle_xl330": 5,
    "right_hip_yaw_xl330": 6,
    "right_hip_roll_xl330": 7,
    "right_hip_pitch_xl330": 8,
    "right_knee_xl330": 9,
    "right_ankle_xl330": 10,
    "neck_yaw_xl330": 11,
    "neck_pitch_xl330": 12,
    "head_roll_xl330": 13,
    "left_wing_pitch_xl330": 14,
    "left_wing_hug_xl330": 15,
    "right_wing_pitch_xl330": 16,
    "right_wing_hug_xl330": 17,
    "tail_pitch_xl330": 18,
}

# Exact joint metadata matched to build_mjcf_v5.py & deploy_v5_dynamixel.py HUB_BRANCH_HINTS
JOINT_SPECS: list[dict[str, Any]] = [
    # Left Leg -> Hub Port 2
    {"id": 1, "servo": "left_hip_yaw_xl330", "name": "left_hip_yaw", "label_ko": "좌측 골반 요", "label_en": "Left Hip Yaw",
     "rom_rad": (-0.68, 0.68), "home_rad": 0.0, "mode": "Position Mode 3", "hub_port": "Port 2 (Left Leg)", "cable_len_mm": 100},
    {"id": 2, "servo": "left_hip_roll_xl330", "name": "left_hip_roll", "label_ko": "좌측 골반 롤", "label_en": "Left Hip Roll",
     "rom_rad": (-0.62, 0.62), "home_rad": 0.0, "mode": "Position Mode 3", "hub_port": "Port 2 (Left Leg)", "cable_len_mm": 60},
    {"id": 3, "servo": "left_hip_pitch_xl330", "name": "left_hip_pitch", "label_ko": "좌측 고관절 피치", "label_en": "Left Hip Pitch",
     "rom_rad": (-1.68, 1.35), "home_rad": 0.0, "mode": "Position Mode 3", "hub_port": "Port 2 (Left Leg)", "cable_len_mm": 60},
    {"id": 4, "servo": "left_knee_xl330", "name": "left_knee", "label_ko": "좌측 무릎 역관절", "label_en": "Left Knee Pitch",
     "rom_rad": (-1.55, 1.15), "home_rad": 0.0, "mode": "Position Mode 3", "hub_port": "Port 2 (Left Leg)", "cable_len_mm": 100},
    {"id": 5, "servo": "left_ankle_xl330", "name": "left_ankle", "label_ko": "좌측 발목 피치", "label_en": "Left Ankle Pitch",
     "rom_rad": (-1.15, 1.15), "home_rad": 0.0, "mode": "Position Mode 3", "hub_port": "Port 2 (Left Leg)", "cable_len_mm": 100},
    # Right Leg -> Hub Port 3
    {"id": 6, "servo": "right_hip_yaw_xl330", "name": "right_hip_yaw", "label_ko": "우측 골반 요", "label_en": "Right Hip Yaw",
     "rom_rad": (-0.68, 0.68), "home_rad": 0.0, "mode": "Position Mode 3", "hub_port": "Port 3 (Right Leg)", "cable_len_mm": 100},
    {"id": 7, "servo": "right_hip_roll_xl330", "name": "right_hip_roll", "label_ko": "우측 골반 롤", "label_en": "Right Hip Roll",
     "rom_rad": (-0.62, 0.62), "home_rad": 0.0, "mode": "Position Mode 3", "hub_port": "Port 3 (Right Leg)", "cable_len_mm": 60},
    {"id": 8, "servo": "right_hip_pitch_xl330", "name": "right_hip_pitch", "label_ko": "우측 고관절 피치", "label_en": "Right Hip Pitch",
     "rom_rad": (-1.68, 1.35), "home_rad": 0.0, "mode": "Position Mode 3", "hub_port": "Port 3 (Right Leg)", "cable_len_mm": 60},
    {"id": 9, "servo": "right_knee_xl330", "name": "right_knee", "label_ko": "우측 무릎 역관절", "label_en": "Right Knee Pitch",
     "rom_rad": (-1.55, 1.15), "home_rad": 0.0, "mode": "Position Mode 3", "hub_port": "Port 3 (Right Leg)", "cable_len_mm": 100},
    {"id": 10, "servo": "right_ankle_xl330", "name": "right_ankle", "label_ko": "우측 발목 피치", "label_en": "Right Ankle Pitch",
     "rom_rad": (-1.15, 1.15), "home_rad": 0.0, "mode": "Position Mode 3", "hub_port": "Port 3 (Right Leg)", "cable_len_mm": 100},
    # 3-DOF Neck & Head -> Hub Port 4
    {"id": 11, "servo": "neck_yaw_xl330", "name": "neck_yaw", "label_ko": "목 도리도리 요", "label_en": "Neck Yaw",
     "rom_rad": (-2.20, 2.20), "home_rad": 0.0, "mode": "Compliant Mode 5 · 350mA", "hub_port": "Port 4 (Neck & Head)", "cable_len_mm": 100},
    {"id": 12, "servo": "neck_pitch_xl330", "name": "neck_pitch", "label_ko": "목 끄덕임 피치", "label_en": "Neck Pitch",
     "rom_rad": (-0.68, 0.82), "home_rad": 0.0, "mode": "Compliant Mode 5 · 350mA", "hub_port": "Port 4 (Neck & Head)", "cable_len_mm": 60},
    {"id": 13, "servo": "head_roll_xl330", "name": "head_roll", "label_ko": "헤드 갸우뚱 롤", "label_en": "Head Roll",
     "rom_rad": (-0.55, 0.55), "home_rad": 0.0, "mode": "Compliant Mode 5 · 350mA", "hub_port": "Port 4 (Neck & Head)", "cable_len_mm": 100},
    # Left Wing -> Hub Port 5 (chained after Tail ID 18)
    {"id": 14, "servo": "left_wing_pitch_xl330", "name": "wing_left_pitch", "label_ko": "좌측 날개 피치", "label_en": "Left Wing Pitch",
     "rom_rad": (-2.45, 2.45), "home_rad": 2.30, "mode": "Position Mode 3", "hub_port": "Port 5 (Tail + Left Wing)", "cable_len_mm": 100},
    {"id": 15, "servo": "left_wing_hug_xl330", "name": "wing_left_hug", "label_ko": "좌측 날개 허그", "label_en": "Left Wing Hug",
     "rom_rad": (-0.65, 1.15), "home_rad": 0.14, "mode": "Compliant Mode 5 · 350mA", "hub_port": "Port 5 (Tail + Left Wing)", "cable_len_mm": 60},
    # Right Wing -> Hub Port 6
    {"id": 16, "servo": "right_wing_pitch_xl330", "name": "wing_right_pitch", "label_ko": "우측 날개 피치", "label_en": "Right Wing Pitch",
     "rom_rad": (-2.45, 2.45), "home_rad": 2.30, "mode": "Position Mode 3", "hub_port": "Port 6 (Right Wing)", "cable_len_mm": 100},
    {"id": 17, "servo": "right_wing_hug_xl330", "name": "wing_right_hug", "label_ko": "우측 날개 허그", "label_en": "Right Wing Hug",
     "rom_rad": (-0.65, 1.15), "home_rad": 0.14, "mode": "Compliant Mode 5 · 350mA", "hub_port": "Port 6 (Right Wing)", "cable_len_mm": 60},
    # Magpie Tail -> Hub Port 5
    {"id": 18, "servo": "tail_pitch_xl330", "name": "tail_pitch", "label_ko": "까치 꼬리 피치", "label_en": "Magpie Tail Pitch",
     "rom_rad": (-1.25, 1.05), "home_rad": 0.0, "mode": "Compliant Mode 5 · 350mA", "hub_port": "Port 5 (Tail + Left Wing)", "cable_len_mm": 60},
]

BOUGHT_CALLOUTS: dict[str, tuple[str, str]] = {
    "pi_zero_2wh_sbc": ("PI ZERO 2 WH", "65×30×11.5 mm · Factory 40-pin WH + Qwiic SHIM"),
    "u2d2_usb_ttl": ("ROBOTIS U2D2", "48×18×14.6 mm · 4 Mbps Half-Duplex TTL Master"),
    "x330_6port_hub": ("X330 6-PORT HUB", "38×18×10.0 mm · P1 U2D2 · P2–P6 Servos · 5V PWR IN"),
    "ubec_5v0_8a": ("HOBBYWING 5.0V 8A UBEC", "42×22×11.5 mm · Fixed 5.0V Jumper · 15A Peak"),
    "battery_2s_850mah": ("2S 850mAh LiPo", "55×30×15.5 mm · 7.4V 45C · Underside XT30 Bay"),
    "sk16_metal_iris": ("SK16 METAL IRIS", "Ø26×4.8 mm · 10 Blued-Steel Blades · <120 ms Shutter"),
    "pi_cam3_af": ("PI CAMERA MODULE 3", "25×24×11.5 mm · Sony IMX708 12MP HDR AF · 22→15p CSI"),
    "iris_micro_servo": ("GH-S37D IRIS SERVO", "20×8.5×17 mm · 3.7g PWM · GPIO13 Pin 33"),
    "vl53l8cx_8x8_tof": ("VL53L8CX 8×8 dToF", "23×13.5×3.5 mm · I2C 0x29 · Desk-Cliff Brake"),
    "bno085_qwiic_imu": ("BNO085 9-DOF IMU", "25.6×22.7×4.6 mm · I2C 0x4A · Auto-Standup"),
    "pn532_nfc": ("PN532 NFC READER", "38×30×4.0 mm · I2C 0x24 (DIP 1/0) · Mini-Gat Hat"),
    "usb_speaker_mic": ("USB SPEAKER + MIC", "28×20×11.0 mm · Driverless UAC 1.0 OTG Audio"),
}


def classify_printed_part(name: str, material: str, parent: str) -> tuple[str, str, str, list[float]]:
    """Returns (subsystem, role, chapter_group, explode_vec_mm) for each of the 58 printed STLs."""
    # Subsystem
    if name.startswith("v5_prop_"):
        subsystem = "props"
    elif name.startswith("v5_head_"):
        subsystem = "head"
    elif name.startswith("v5_neck_") or name == "v5_torso_neck_collar":
        subsystem = "neck"
    elif name.startswith("v5_torso_"):
        subsystem = "torso"
    elif name.startswith("v5_wing_"):
        subsystem = "wings"
    elif name.startswith("v5_tail_"):
        subsystem = "tail"
    elif name.startswith("v5_left_"):
        subsystem = "left_leg"
    elif name.startswith("v5_right_"):
        subsystem = "right_leg"
    else:
        subsystem = "torso"

    # Role
    if name.startswith("v5_prop_"):
        role = "prop"
    elif material in ("PETG_WARM_OAT_CREAM",):
        role = "shell_cream"
    elif material in ("PETG_DEEP_SAPPHIRE", "PETG_ROYAL_SAPPHIRE"):
        role = "accent_sapphire"
    elif material in ("ALUMINUM_SATIN_SILVER", "SATIN_SILVER_M2"):
        role = "silver_lens"
    elif material == "TPU_85A_CHARCOAL":
        role = "tpu_sole"
    elif material == "BRASS_GOLD_BUSHING":
        role = "brass"
    elif material == "EMERALD_LED":
        role = "led_emerald"
    elif material in ("ANODIZED_BLACK", "GUNMETAL_IRIS_DARK", "OPTICAL_GLASS_DEEP", "SPECULAR_GLINT", "GUNMETAL_DARK", "TOF_IR_GLASS"):
        role = "optical_dark"
    elif name in (
        "v5_torso_electronics_rack",
        "v5_head_iris_lever",
        "v5_left_hip_yaw_yoke",
        "v5_right_hip_yaw_yoke",
        "v5_left_hip_roll_clevis",
        "v5_right_hip_roll_clevis",
    ):
        role = "internal_dfm"
    else:
        role = "shell_black"

    # Chapter group
    if name in ("v5_head_front_shell", "v5_head_faceplate"):
        chapter_group = "head_shell"
    elif name == "v5_head_rear_lid":
        chapter_group = "head_lid"
    elif name.startswith("v5_head_"):
        chapter_group = "head_optics"
    elif name == "v5_torso_upper_dome":
        chapter_group = "torso_upper"
    elif name == "v5_torso_lower_bowl":
        chapter_group = "torso_lower"
    elif name == "v5_torso_electronics_rack":
        chapter_group = "torso_rack"
    elif name == "v5_torso_battery_door":
        chapter_group = "torso_door"
    elif subsystem == "neck":
        chapter_group = "neck"
    elif subsystem == "wings":
        chapter_group = "wings"
    elif subsystem == "tail":
        chapter_group = "tail"
    elif subsystem in ("left_leg", "right_leg"):
        chapter_group = "legs"
    else:
        chapter_group = "props"

    # Clean non-overlapping 3D explosion vectors (mm) for Chapter 10 & subsystem chapters
    exp_map: dict[str, list[float]] = {
        "v5_head_front_shell": [16.0, 0.0, 74.0],
        "v5_head_rear_lid": [-56.0, 0.0, 74.0],
        "v5_head_faceplate": [38.0, 0.0, 74.0],
        "v5_head_lens_barrel": [62.0, -8.0, 74.0],
        "v5_head_lens_inner_hood": [74.0, -8.0, 74.0],
        "v5_head_iris_blades": [82.0, -8.0, 74.0],
        "v5_head_lens_glass": [90.0, -8.0, 74.0],
        "v5_head_lens_glint": [94.0, -8.0, 74.0],
        "v5_head_iris_lever": [48.0, -24.0, 74.0],
        "v5_head_aux_bezel": [60.0, 10.0, 74.0],
        "v5_head_aux_glass": [70.0, 10.0, 74.0],
        "v5_head_power_led": [56.0, 2.0, 68.0],
        "v5_torso_upper_dome": [0.0, 0.0, 36.0],
        "v5_torso_lower_bowl": [0.0, 0.0, -24.0],
        "v5_torso_battery_door": [0.0, 0.0, -64.0],
        "v5_torso_electronics_rack": [0.0, 0.0, 4.0],
        "v5_torso_neck_collar": [0.0, 0.0, 26.0],
        "v5_neck_pitch_clevis": [0.0, 0.0, 38.0],
        "v5_neck_roll_bridge": [0.0, 0.0, 50.0],
        "v5_wing_left_hub": [0.0, 32.0, 4.0],
        "v5_wing_left_paddle_black": [6.0, 62.0, 4.0],
        "v5_wing_left_sapphire_band": [12.0, 82.0, 4.0],
        "v5_wing_left_grip_tpu": [22.0, 74.0, 2.0],
        "v5_wing_right_hub": [0.0, -32.0, 4.0],
        "v5_wing_right_paddle_black": [6.0, -62.0, 4.0],
        "v5_wing_right_sapphire_band": [12.0, -82.0, 4.0],
        "v5_wing_right_grip_tpu": [22.0, -74.0, 2.0],
        "v5_tail_black_bar": [-52.0, 0.0, 26.0],
        "v5_tail_sapphire_tip": [-80.0, 0.0, 48.0],
        "v5_prop_gat_black": [0.0, 0.0, 118.0],
        "v5_prop_gat_cord": [0.0, 0.0, 128.0],
        "v5_prop_nest_dock": [-35.0, -30.0, -20.0],
        "v5_prop_scroll_ivory": [75.0, 0.0, 0.0],
        "v5_prop_scroll_band": [86.0, 0.0, 0.0],
        "v5_prop_skate_left_frame": [0.0, 28.0, -118.0],
        "v5_prop_skate_left_wheel": [0.0, 36.0, -132.0],
        "v5_prop_skate_right_frame": [0.0, -28.0, -118.0],
        "v5_prop_skate_right_wheel": [0.0, -36.0, -132.0],
    }
    if name in exp_map:
        return subsystem, role, chapter_group, exp_map[name]

    sgn = 1.0 if "left" in name else -1.0
    if "hip_yaw_yoke" in name:
        ev = [0.0, sgn * 16.0, -18.0]
    elif "hip_roll_clevis" in name:
        ev = [0.0, sgn * 22.0, -32.0]
    elif "thigh_mech" in name:
        ev = [0.0, sgn * 26.0, -44.0]
    elif "thigh_pivot_trim" in name:
        ev = [0.0, sgn * 36.0, -44.0]
    elif "knee_brass_bushing" in name:
        ev = [0.0, sgn * 38.0, -52.0]
    elif "shin_mech" in name:
        ev = [0.0, sgn * 26.0, -64.0]
    elif "shin_screws_trim" in name:
        ev = [0.0, sgn * 36.0, -64.0]
    elif "ankle_clevis" in name:
        ev = [0.0, sgn * 26.0, -80.0]
    elif "foot_screw_trim" in name:
        ev = [0.0, sgn * 36.0, -80.0]
    elif "foot_oval_tpu" in name:
        ev = [0.0, sgn * 26.0, -96.0]
    else:
        ev = [0.0, 0.0, 0.0]
    return subsystem, role, chapter_group, ev


def bought_explode_vec(b: BoughtBox) -> list[float]:
    explicit: dict[str, list[float]] = {
        "pi_zero_2wh_sbc": [-34.0, 0.0, 74.0],
        "pn532_nfc": [0.0, 0.0, 96.0],
        "bno085_qwiic_imu": [12.0, 26.0, 84.0],
        "usb_speaker_mic": [12.0, 30.0, 62.0],
        "vl53l8cx_8x8_tof": [38.0, 14.0, 74.0],
        "pi_cam3_af": [26.0, -10.0, 74.0],
        "sk16_metal_iris": [46.0, -10.0, 74.0],
        "iris_micro_servo": [28.0, -36.0, 74.0],
        "battery_2s_850mah": [0.0, 0.0, -42.0],
        "ubec_5v0_8a": [42.0, 0.0, 4.0],
        "x330_6port_hub": [24.0, 0.0, 18.0],
        "u2d2_usb_ttl": [-32.0, 0.0, 6.0],
        "neck_yaw_xl330": [0.0, 0.0, 24.0],
        "neck_pitch_xl330": [0.0, 0.0, 38.0],
        "head_roll_xl330": [0.0, 0.0, 56.0],
        "tail_pitch_xl330": [-32.0, 0.0, 12.0],
    }
    if b.name in explicit:
        return explicit[b.name]
    sgn = 1.0 if b.name.startswith("left_") else -1.0
    if "wing_pitch" in b.name:
        return [0.0, sgn * 18.0, 8.0]
    if "wing_hug" in b.name:
        return [0.0, sgn * 44.0, 4.0]
    if "hip_yaw" in b.name:
        return [0.0, sgn * 12.0, -14.0]
    if "hip_roll" in b.name:
        return [0.0, sgn * 18.0, -24.0]
    if "hip_pitch" in b.name:
        return [0.0, sgn * 24.0, -34.0]
    if "knee" in b.name:
        return [0.0, sgn * 26.0, -52.0]
    if "ankle" in b.name:
        return [0.0, sgn * 26.0, -70.0]
    return [0.0, 0.0, 0.0]


# ======================================================================================
# 2. Exact 30-Step Assembly Specification (Aligned to ASSEMBLY_GUIDE_KO.md & Board #24)
# ======================================================================================

STEPS_DATA: list[dict[str, Any]] = [
    {
        "step": 1, "code": "01",
        "phase_ko": "벤치 세팅", "phase_en": "Bench Setup",
        "title_ko": "서보 1개씩 ID (1..18) 및 4 Mbps 부여",
        "title_en": "Assign Servo IDs (1–18) & 4 Mbps One by One",
        "instruction_ko": "Hobbywing UBEC의 5.0V 점퍼를 확인한 뒤 X330 허브 5V PWR IN과 U2D2(Port 1)를 연결하고, 새 XL330-M288-T 서보를 딱 1개씩만 꽂아 `--set-id 1..18`을 실행한 뒤 번호 스티커(#1~#18)를 붙입니다.",
        "instruction_en": "Verify the UBEC 5.0V jumper, connect U2D2 to X330 Hub Port 1 and UBEC Output #1 to 5V PWR IN, then plug one XL330-M288-T at a time to flash ID 1..18 at 4 Mbps and label each housing.",
        "parts_used": ["ubec_5v0_8a", "x330_6port_hub", "u2d2_usb_ttl", "left_hip_yaw_xl330"],
        "fasteners": ["Convertible 3P U2D2 Cable ×1", "5V Dupont-to-X330 Cable ×1", "X330 3P Test Lead ×1"],
        "servo_ids": list(range(1, 19)),
        "cli_cmd": "python3 deploy_v5_dynamixel.py --set-id 1 --port /dev/ttyACM0",
    },
    {
        "step": 2, "code": "02",
        "phase_ko": "벤치 세팅", "phase_en": "Bench Setup",
        "title_ko": "5.0V 전압 확인 및 18축 혼 영점(2048) 정렬",
        "title_en": "5.0V Rail Check & Center All 18 Horns (2048)",
        "instruction_ko": "ID 1~18을 모두 부여한 서보를 허브에 데이지 체인으로 연결하고 `--center-horns`를 실행해 4.6–5.5V 안전 전압을 자동 확인한 뒤 18개 혼을 정중앙 2048(0.000 rad)에 맞춥니다.",
        "instruction_en": "Chain all 18 labeled servos to the X330 Hub and run `--center-horns` to verify the 4.6–5.5V rail and gently drive every output horn to center tick 2048 (0.000 rad).",
        "parts_used": ["ubec_5v0_8a", "x330_6port_hub", "u2d2_usb_ttl"],
        "fasteners": ["5.0V Fixed Jumper Verified"],
        "servo_ids": list(range(1, 19)),
        "cli_cmd": "python3 deploy_v5_dynamixel.py --center-horns --port /dev/ttyACM0",
    },
    {
        "step": 3, "code": "03",
        "phase_ko": "벤치 준비", "phase_en": "Bench Prep",
        "title_ko": "MR63ZZ 베어링 8개 압입 및 M2 육각 너트 장착",
        "title_en": "Press-Fit 8× MR63ZZ Bearings & Seat M2 Hex Nuts",
        "instruction_ko": "좌·우 다리(6곳)와 목 짐벌 브릿지(2곳)의 Ø6.15×2.6 mm 시트에 MR63ZZ 볼베어링을 엄지로 압입하고, 4.2 mm 육각 포켓에 M2 육각 너트를 미리 안착시킵니다(열가공 인서트 제로).",
        "instruction_en": "Thumb-press 8× MR63ZZ bearings into Ø6.15×2.6 mm opposite-ear seats (6 leg pitch joints + 2 neck gimbal ears) and drop 4.0 mm M2 hex nuts into captive 4.2 mm pockets.",
        "parts_used": ["v5_left_ankle_clevis", "v5_left_shin_mech", "v5_left_thigh_mech", "v5_neck_roll_bridge"],
        "fasteners": ["MR63ZZ Bearing ×8 (+2 spares)", "M2 Hex Nut (4.0mm AF) ×20"],
        "servo_ids": [],
    },
    {
        "step": 4, "code": "04",
        "phase_ko": "좌측 다리", "phase_en": "Left Leg",
        "title_ko": "좌측 TPU 발바닥 + 발목 클레비스 + ID 5 결합",
        "title_en": "Mate Left TPU Foot, Ankle Clevis & ID 5",
        "instruction_ko": "v5_left_foot_oval_tpu 바닥 육각 포켓에 M2 너트 2개를 넣고 v5_left_ankle_clevis를 M2×8로 체결한 뒤, ID 5(left_ankle) 혼과 반대편 MR63ZZ 베어링에 동축 결합합니다.",
        "instruction_en": "Seat 2× M2 nuts in v5_left_foot_oval_tpu, bolt v5_left_ankle_clevis with M2×8, then coaxially mount left_ankle_xl330 (ID 5) between horn and MR63ZZ idler ear.",
        "parts_used": ["v5_left_foot_oval_tpu", "v5_left_ankle_clevis", "v5_left_foot_screw_trim", "left_ankle_xl330"],
        "fasteners": ["M2×8 ×3", "M2×6 ×2", "M2 Hex Nut ×2", "MR63ZZ ×1"],
        "servo_ids": [5],
    },
    {
        "step": 5, "code": "05",
        "phase_ko": "좌측 다리", "phase_en": "Left Leg",
        "title_ko": "좌측 정강이(L=38.6mm) 체결 & 무릎 ID 4 장착",
        "title_en": "Bolt Left Shin onto ID 5 & Insert Knee ID 4",
        "instruction_ko": "v5_left_shin_mech 하단 슬롯에 ID 5를 고정하고 반대편 MR63ZZ 귀를 M2×8 아이들러 볼트로 체결한 뒤, 상단 슬롯에 ID 4(left_knee)를 장착하고 v5_left_shin_screws_trim을 끼웁니다.",
        "instruction_en": "Clamp ID 5 inside v5_left_shin_mech (L=38.60 mm), fasten the MR63ZZ idler bolt, seat left_knee_xl330 (ID 4) in the upper clevis, and add the satin trim.",
        "parts_used": ["v5_left_shin_mech", "v5_left_shin_screws_trim", "left_knee_xl330"],
        "fasteners": ["M2×8 ×4", "M2×12 ×2", "M2 Hex Nut ×4", "MR63ZZ ×1"],
        "servo_ids": [4, 5],
    },
    {
        "step": 6, "code": "06",
        "phase_ko": "좌측 다리", "phase_en": "Left Leg",
        "title_ko": "좌측 허벅지(L=39.25mm) + 브라스 부싱 + ID 3",
        "title_en": "Bolt Left Thigh & Brass Bushing onto ID 4, Insert ID 3",
        "instruction_ko": "v5_left_thigh_mech를 ID 4 혼·MR63ZZ에 역관절(`>`) 각도로 결합하고 v5_left_knee_brass_bushing과 피벗 트림을 장착한 뒤, 상단에 ID 3(left_hip_pitch)을 끼웁니다.",
        "instruction_en": "Mate v5_left_thigh_mech (L=39.25 mm) in reverse-avian (`>`) alignment onto ID 4, fit v5_left_knee_brass_bushing and pivot trim, and seat left_hip_pitch_xl330 (ID 3).",
        "parts_used": ["v5_left_thigh_mech", "v5_left_knee_brass_bushing", "v5_left_thigh_pivot_trim", "left_hip_pitch_xl330"],
        "fasteners": ["M2×8 ×4", "M2×12 ×2", "M2 Hex Nut ×4", "MR63ZZ ×1"],
        "servo_ids": [3, 4],
    },
    {
        "step": 7, "code": "07",
        "phase_ko": "좌측 다리", "phase_en": "Left Leg",
        "title_ko": "좌측 고관절 롤(ID 2) & 골반 요(ID 1) 적층",
        "title_en": "Assemble Left Hip Roll (ID 2) & Hip Yaw (ID 1)",
        "instruction_ko": "v5_left_hip_roll_clevis로 ID 3과 ID 2(left_hip_roll) 혼을 직교 결합하고, 상단에 v5_left_hip_yaw_yoke를 통해 ID 1(left_hip_yaw) 출력 혼을 체결합니다.",
        "instruction_en": "Join ID 3 to left_hip_roll_xl330 (ID 2) via v5_left_hip_roll_clevis, then bolt v5_left_hip_yaw_yoke onto left_hip_yaw_xl330 (ID 1).",
        "parts_used": ["v5_left_hip_roll_clevis", "left_hip_roll_xl330", "v5_left_hip_yaw_yoke", "left_hip_yaw_xl330"],
        "fasteners": ["M2×6 ×4", "M2×8 ×4", "M2 Hex Nut ×2"],
        "servo_ids": [1, 2, 3],
    },
    {
        "step": 8, "code": "08",
        "phase_ko": "좌측 다리", "phase_en": "Left Leg",
        "title_ko": "좌측 다리 3P X330 데이지 체인 배선 (Port 2)",
        "title_en": "Route Left Leg 3P X330 Daisy Chain (Hub Port 2)",
        "instruction_ko": "ID 5→ID 4(100mm), ID 4→ID 3(100mm), ID 3→ID 2(60mm), ID 2→ID 1(60mm) 순으로 5.5×4.0 mm 채널에 배선하고 ID 1 상단에 허브 Port 2행 100mm 리드를 꽂아 둡니다.",
        "instruction_en": "Thread X330 3P cables through the 5.5×4.0 mm leg channels: ID 5→4 (100 mm) → ID 3 (100 mm) → ID 2 (60 mm) → ID 1 (60 mm), plus a 100 mm lead to Hub Port 2.",
        "parts_used": ["v5_left_shin_mech", "v5_left_thigh_mech", "left_ankle_xl330", "left_knee_xl330", "left_hip_pitch_xl330", "left_hip_roll_xl330", "left_hip_yaw_xl330"],
        "fasteners": ["X330 3P 100mm ×3", "X330 3P 60mm ×2"],
        "servo_ids": [1, 2, 3, 4, 5],
    },
    {
        "step": 9, "code": "09",
        "phase_ko": "우측 다리", "phase_en": "Right Leg",
        "title_ko": "우측 TPU 발바닥 + 발목 클레비스 + ID 10 결합",
        "title_en": "Mate Right TPU Foot, Ankle Clevis & ID 10",
        "instruction_ko": "좌측 04단계와 완전 대칭으로 v5_right_foot_oval_tpu, v5_right_ankle_clevis, MR63ZZ 베어링, ID 10(right_ankle), 트림을 동축 체결합니다.",
        "instruction_en": "Mirror Step 04 on the right side: mate v5_right_foot_oval_tpu, v5_right_ankle_clevis, MR63ZZ bearing, right_ankle_xl330 (ID 10), and trim.",
        "parts_used": ["v5_right_foot_oval_tpu", "v5_right_ankle_clevis", "v5_right_foot_screw_trim", "right_ankle_xl330"],
        "fasteners": ["M2×8 ×3", "M2×6 ×2", "M2 Hex Nut ×2", "MR63ZZ ×1"],
        "servo_ids": [10],
    },
    {
        "step": 10, "code": "10",
        "phase_ko": "우측 다리", "phase_en": "Right Leg",
        "title_ko": "우측 정강이(L=38.6mm) 체결 & 무릎 ID 9 장착",
        "title_en": "Bolt Right Shin onto ID 10 & Insert Knee ID 9",
        "instruction_ko": "05단계 대칭으로 v5_right_shin_mech를 ID 10에 양단 지지 체결하고 상단 슬롯에 ID 9(right_knee)와 트림을 고정합니다.",
        "instruction_en": "Mirror Step 05: bolt v5_right_shin_mech onto ID 10 + MR63ZZ, seat right_knee_xl330 (ID 9), and fit v5_right_shin_screws_trim.",
        "parts_used": ["v5_right_shin_mech", "v5_right_shin_screws_trim", "right_knee_xl330"],
        "fasteners": ["M2×8 ×4", "M2×12 ×2", "M2 Hex Nut ×4", "MR63ZZ ×1"],
        "servo_ids": [9, 10],
    },
    {
        "step": 11, "code": "11",
        "phase_ko": "우측 다리", "phase_en": "Right Leg",
        "title_ko": "우측 허벅지(L=39.25mm) + 브라스 부싱 + ID 8",
        "title_en": "Bolt Right Thigh & Brass Bushing onto ID 9, Insert ID 8",
        "instruction_ko": "06단계 대칭으로 v5_right_thigh_mech, v5_right_knee_brass_bushing, 피벗 트림을 ID 9에 역관절 결합하고 상단에 ID 8(right_hip_pitch)을 장착합니다.",
        "instruction_en": "Mirror Step 06: mount v5_right_thigh_mech, v5_right_knee_brass_bushing, and trim onto ID 9, then insert right_hip_pitch_xl330 (ID 8).",
        "parts_used": ["v5_right_thigh_mech", "v5_right_knee_brass_bushing", "v5_right_thigh_pivot_trim", "right_hip_pitch_xl330"],
        "fasteners": ["M2×8 ×4", "M2×12 ×2", "M2 Hex Nut ×4", "MR63ZZ ×1"],
        "servo_ids": [8, 9],
    },
    {
        "step": 12, "code": "12",
        "phase_ko": "우측 다리", "phase_en": "Right Leg",
        "title_ko": "우측 고관절(ID 7, ID 6) 결합 & Port 3 배선",
        "title_en": "Assemble Right Hip Roll/Yaw (ID 7, 6) & Port 3 Harness",
        "instruction_ko": "07–08단계 대칭으로 v5_right_hip_roll_clevis(ID 7)와 v5_right_hip_yaw_yoke(ID 6)를 체결하고 ID 10→6 체인(100/100/60/60/100mm)을 Port 3 리드로 뽑아 올립니다.",
        "instruction_en": "Mirror Steps 07–08: assemble right_hip_roll_xl330 (ID 7) & right_hip_yaw_xl330 (ID 6), and route the 5-cable Port 3 daisy chain through the clevis channels.",
        "parts_used": ["v5_right_hip_roll_clevis", "right_hip_roll_xl330", "v5_right_hip_yaw_yoke", "right_hip_yaw_xl330"],
        "fasteners": ["M2×6 ×4", "M2×8 ×4", "X330 3P 100mm ×3", "X330 3P 60mm ×2"],
        "servo_ids": [6, 7, 8, 9, 10],
    },
    {
        "step": 13, "code": "13",
        "phase_ko": "날개·꼬리", "phase_en": "Wings & Tail",
        "title_ko": "좌측 물방울 날개 + 사파이어 밴드 (ID 14, 15)",
        "title_en": "Assemble Left Teardrop Wing & Sapphire Band (ID 14, 15)",
        "instruction_ko": "v5_wing_left_paddle_black에 v5_wing_left_sapphire_band와 v5_wing_left_grip_tpu를 끼우고, ID 15(wing_left_hug)와 v5_wing_left_hub(Ø8mm 배선 홀, 60mm 케이블)를 ID 14에 결합합니다.",
        "instruction_en": "Snap v5_wing_left_sapphire_band and v5_wing_left_grip_tpu onto v5_wing_left_paddle_black, bolt to ID 15, and route a 60 mm X330 lead through v5_wing_left_hub to ID 14.",
        "parts_used": ["v5_wing_left_hub", "v5_wing_left_paddle_black", "v5_wing_left_sapphire_band", "v5_wing_left_grip_tpu", "left_wing_pitch_xl330", "left_wing_hug_xl330"],
        "fasteners": ["M2×6 ×4", "M2×8 ×4", "X330 3P 60mm ×1"],
        "servo_ids": [14, 15],
    },
    {
        "step": 14, "code": "14",
        "phase_ko": "날개·꼬리", "phase_en": "Wings & Tail",
        "title_ko": "우측 물방울 날개 + 사파이어 밴드 (ID 16, 17)",
        "title_en": "Assemble Right Teardrop Wing & Sapphire Band (ID 16, 17)",
        "instruction_ko": "13단계와 대칭으로 v5_wing_right_paddle_black, 사파이어 밴드, TPU 그립 패드, ID 17(wing_right_hug), v5_wing_right_hub 및 ID 16(wing_right_pitch)을 조립합니다.",
        "instruction_en": "Mirror Step 13 for the right wing: assemble paddle, sapphire band, TPU grip, ID 17, v5_wing_right_hub, 60 mm X330 lead, and ID 16.",
        "parts_used": ["v5_wing_right_hub", "v5_wing_right_paddle_black", "v5_wing_right_sapphire_band", "v5_wing_right_grip_tpu", "right_wing_pitch_xl330", "right_wing_hug_xl330"],
        "fasteners": ["M2×6 ×4", "M2×8 ×4", "X330 3P 60mm ×1"],
        "servo_ids": [16, 17],
    },
    {
        "step": 15, "code": "15",
        "phase_ko": "날개·꼬리", "phase_en": "Wings & Tail",
        "title_ko": "44° 각면 까치 꼬리 + 사파이어 팁 (ID 18)",
        "title_en": "Assemble 44° Faceted Magpie Tail (ID 18)",
        "instruction_ko": "v5_tail_black_bar 끝단에 v5_tail_sapphire_tip을 맞물려 결합하고, 하단 44° 마운트를 tail_pitch_xl330(ID 18) 영점 혼에 M2×6 나사로 체결합니다.",
        "instruction_en": "Join v5_tail_sapphire_tip onto v5_tail_black_bar and bolt the root flange onto the centered horn of tail_pitch_xl330 (ID 18).",
        "parts_used": ["v5_tail_black_bar", "v5_tail_sapphire_tip", "tail_pitch_xl330"],
        "fasteners": ["M2×6 ×4", "X330 3P 60mm ×1"],
        "servo_ids": [18],
    },
    {
        "step": 16, "code": "16",
        "phase_ko": "조약돌 몸통", "phase_en": "Pebble Torso",
        "title_ko": "하부 오트 크림 보울에 좌·우 다리(ID 1, 6) 결합",
        "title_en": "Bolt Left & Right Legs into Lower Pebble Bowl",
        "instruction_ko": "완성된 좌측(ID 1..5)과 우측(ID 6..10) 다리를 v5_torso_lower_bowl 하부 소켓으로 끼워 넣고 내부 골반 육각 너트 포켓에 M2×12 볼트로 견고하게 체결합니다.",
        "instruction_en": "Seat both completed legs through the underside hip openings of v5_torso_lower_bowl and bolt ID 1 & ID 6 into the captive M2 pelvis nut pockets.",
        "parts_used": ["v5_torso_lower_bowl", "left_hip_yaw_xl330", "right_hip_yaw_xl330"],
        "fasteners": ["M2×12 ×8", "M2 Hex Nut ×8"],
        "servo_ids": [1, 6],
    },
    {
        "step": 17, "code": "17",
        "phase_ko": "조약돌 몸통", "phase_en": "Pebble Torso",
        "title_ko": "4슬롯 전자 랙 장착 & UBEC·허브·U2D2 슬라이드",
        "title_en": "Mount Torso Rack & Slide In UBEC, Hub & U2D2",
        "instruction_ko": "v5_torso_electronics_rack을 하부 보울 중앙에 볼트 고정한 뒤 5.0V 8A UBEC(5.0V 점퍼·내장 스위치 ON 고정, XT30 어댑터 아래로 인출), X330 6포트 허브, U2D2를 카드 가이드에 밀어 넣습니다.",
        "instruction_en": "Fasten v5_torso_electronics_rack inside the lower bowl, then slide in the 5.0V 8A UBEC (5.0V jumper confirmed, built-in switch left ON, XT30 Male dropped to bay), X330 Hub, and U2D2.",
        "parts_used": ["v5_torso_electronics_rack", "ubec_5v0_8a", "x330_6port_hub", "u2d2_usb_ttl"],
        "fasteners": ["M2×8 ×2", "M2 Hex Nut ×2", "XT30 Male Adapter (PWR-04) ×1"],
        "servo_ids": [],
    },
    {
        "step": 18, "code": "18",
        "phase_ko": "조약돌 몸통", "phase_en": "Pebble Torso",
        "title_ko": "X330 6포트 허브 전 포트 & 5V PWR IN 배선",
        "title_en": "Wire X330 6-Port Hub (P1–P6) & 5V PWR IN",
        "instruction_ko": "허브 별도 5V PWR IN 헤더에 UBEC 출력 #1을 꽂고, P1=U2D2 업링크, P2=좌측 다리(1→5), P3=우측 다리(6→10), P4=목·헤드(11→13), P5=꼬리+좌날개(18→14→15), P6=우날개(16→17) 순으로 연결합니다.",
        "instruction_en": "Feed UBEC Output #1 into the dedicated 5V PWR IN header, then plug P1=U2D2 uplink, P2=Left Leg (1→5), P3=Right Leg (6→10), P4=Neck/Head (11→13), P5=Tail+Left Wing (18→14→15), P6=Right Wing (16→17).",
        "parts_used": ["x330_6port_hub", "u2d2_usb_ttl", "ubec_5v0_8a", "v5_torso_electronics_rack"],
        "fasteners": ["Convertible 3P U2D2 Cable ×1", "5V Dupont-to-X330 Cable ×1", "15cm Micro-USB Cable ×1"],
        "servo_ids": list(range(1, 19)),
    },
    {
        "step": 19, "code": "19",
        "phase_ko": "조약돌 몸통", "phase_en": "Pebble Torso",
        "title_ko": "몸통 코어에 좌·우 날개(ID 14,16) & 꼬리(ID 18) 장착",
        "title_en": "Mount Wings (ID 14, 16) & Tail (ID 18) to Torso Core",
        "instruction_ko": "몸통 좌·우 어깨 마운트에 ID 14/16 날개 어셈블리를, 후면 그로밋 마운트에 ID 18 꼬리 어셈블리를 고정하고 Hub Port 5(꼬리 60mm→좌날개 100mm)와 Port 6(우날개 100mm)에 꽂습니다.",
        "instruction_en": "Mount the Left Wing (ID 14/15), Right Wing (ID 16/17), and Tail (ID 18) assemblies onto the torso brackets and plug them into Hub Port 5 and Port 6.",
        "parts_used": ["v5_wing_left_paddle_black", "v5_wing_right_paddle_black", "v5_tail_black_bar", "left_wing_pitch_xl330", "right_wing_pitch_xl330", "tail_pitch_xl330"],
        "fasteners": ["M2×8 ×8", "X330 3P 100mm ×2", "X330 3P 60mm ×1"],
        "servo_ids": [14, 15, 16, 17, 18],
    },
    {
        "step": 20, "code": "20",
        "phase_ko": "3축 목", "phase_en": "3-DOF Neck",
        "title_ko": "3축 이중 지지 짐벌 목 (ID 11, 12, 13) 조립",
        "title_en": "Assemble 3-DOF Double-Supported Neck Gimbal (ID 11–13)",
        "instruction_ko": "v5_torso_neck_collar 아래 ID 11(neck_yaw)을 장착하고, v5_neck_pitch_clevis → ID 12(neck_pitch) → MR63ZZ 2개가 압입된 v5_neck_roll_bridge → ID 13(head_roll)을 동축 적층합니다.",
        "instruction_en": "Stack neck_yaw (ID 11) under v5_torso_neck_collar, bolt v5_neck_pitch_clevis + neck_pitch (ID 12), mate v5_neck_roll_bridge (2× MR63ZZ), and mount head_roll (ID 13).",
        "parts_used": ["v5_torso_neck_collar", "neck_yaw_xl330", "v5_neck_pitch_clevis", "neck_pitch_xl330", "v5_neck_roll_bridge", "head_roll_xl330"],
        "fasteners": ["M2×6 ×8", "M2×8 ×4", "MR63ZZ ×2", "X330 3P 60mm ×1", "X330 3P 100mm ×2"],
        "servo_ids": [11, 12, 13],
    },
    {
        "step": 21, "code": "21",
        "phase_ko": "라이카 헤드", "phase_en": "Leica Head",
        "title_ko": "전면 페이스플레이트 · 라이카 배럴 · SK16 조리개 장착",
        "title_en": "Seat Leica Faceplate, Barrel, SK16 Iris & Emerald LED",
        "instruction_ko": "v5_head_front_shell 전면에 v5_head_faceplate, 좌측(로봇 우안 -Y) v5_head_lens_barrel + 내측 암실 후드 + SK16 10매 금속 조리개, 우측 v5_head_aux_bezel, 하단 3mm 에메랄드 LED를 안착합니다.",
        "instruction_en": "Fit v5_head_faceplate, left satin lens barrel + inner hood + SK16 10-blade metal iris, right VL53L8CX aux bezel, and lower-center 3mm emerald LED into v5_head_front_shell.",
        "parts_used": ["v5_head_front_shell", "v5_head_faceplate", "v5_head_lens_barrel", "v5_head_lens_inner_hood", "sk16_metal_iris", "v5_head_aux_bezel", "v5_head_power_led"],
        "fasteners": ["3mm Emerald LED w/ 2P Dupont ×1"],
        "servo_ids": [],
    },
    {
        "step": 22, "code": "22",
        "phase_ko": "라이카 헤드", "phase_en": "Leica Head",
        "title_ko": "GH-S37D 조리개 포크 레버 연결 & Pi Cam 3 장착",
        "title_en": "Link GH-S37D Iris Fork Lever & Mount Pi Cam 3",
        "instruction_ko": "GH-S37D 마이크로 서보를 SK16 옆 마운트에 고정하고 v5_head_iris_lever 포크 슬롯을 SK16 측면 핀에 걸친 뒤, 바로 뒤에 22→15p 리본을 연결한 Pi Camera Module 3를 고정합니다.",
        "instruction_en": "Mount GH-S37D micro servo beside SK16, engage v5_head_iris_lever's U-fork onto the SK16 actuation pin, and mount Pi Camera Module 3 (with 15p end of 22→15p ribbon latched) behind the iris.",
        "parts_used": ["v5_head_front_shell", "sk16_metal_iris", "iris_micro_servo", "v5_head_iris_lever", "pi_cam3_af"],
        "fasteners": ["M2×6 ×5", "22→15p CSI Ribbon (15cm) ×1"],
        "servo_ids": [],
    },
    {
        "step": 23, "code": "23",
        "phase_ko": "라이카 헤드", "phase_en": "Leica Head",
        "title_ko": "Qwiic 센서 3종 (0x29·0x4A·0x24) & USB 오디오 장착",
        "title_en": "Install Qwiic Sensors (ToF/IMU/NFC) & USB Speaker+Mic",
        "instruction_ko": "헤드 내부에 VL53L8CX(0x29), BNO085(0x4A, 수평), PN532(0x24, DIP CH1=ON/CH2=OFF), USB 스피커+마이크를 안착시키고 Qwiic 4핀 케이블 3개(50/50/100mm)를 딸깍 직결합니다.",
        "instruction_en": "Seat VL53L8CX (0x29), BNO085 (0x4A, flat), PN532 (0x24, DIP 1/0), and USB Speaker+Mic inside the head cavity, then click the 3× Qwiic JST-SH 4P daisy-chain cables.",
        "parts_used": ["v5_head_front_shell", "vl53l8cx_8x8_tof", "bno085_qwiic_imu", "pn532_nfc", "usb_speaker_mic"],
        "fasteners": ["Qwiic-Qwiic 50mm ×2", "Qwiic-Dupont 100mm ×1", "M2×6 ×4"],
        "servo_ids": [],
    },
    {
        "step": 24, "code": "24",
        "phase_ko": "라이카 헤드", "phase_en": "Leica Head",
        "title_ko": "후면 리드 Pi Zero 2 WH + Qwiic SHIM + CSI 연결",
        "title_en": "Slide Pi Zero 2 WH onto Rear Lid & Push On Qwiic SHIM",
        "instruction_ko": "공장 40핀 헤더 장착형 Pi Zero 2 WH(MicroSD 삽입)의 Pin 1~6에 Qwiic Pi SHIM을 꾹 눌러 끼우고 22핀 CSI 리본을 잠근 뒤 v5_head_rear_lid 내부 카드 레일에 밀어 넣습니다.",
        "instruction_en": "Press the Qwiic Pi SHIM onto Pi Zero 2 WH GPIO Pins 1–6 (factory-header WH model with 64GB MicroSD), latch the narrow 22p CSI end, and slide the SBC into v5_head_rear_lid rails.",
        "parts_used": ["v5_head_rear_lid", "pi_zero_2wh_sbc"],
        "fasteners": ["Qwiic Pi SHIM ×1", "64GB MicroSD ×1"],
        "servo_ids": [],
    },
    {
        "step": 25, "code": "25",
        "phase_ko": "최종 통합", "phase_en": "Integration",
        "title_ko": "헤드-목 결합 & GPIO13·GPIO26·5V·USB OTG 직결",
        "title_en": "Mate Head to Neck (ID 13) & Plug GPIO / USB OTG",
        "instruction_ko": "헤드를 ID 13(head_roll)과 v5_neck_roll_bridge에 볼트 결합한 뒤, 목 통로로 올라온 5.0V(Pin 4/6)·U2D2 USB(OTG Port A)와 스피커(Port B)·조리개(Pin 33/2/34)·LED(Pin 37/39)를 꽂습니다.",
        "instruction_en": "Bolt the head onto ID 13 + MR63ZZ neck bridge, then plug UBEC 5.0V (Pin 4/6), Micro-USB OTG Hub (U2D2 + Audio), GH-S37D iris (Pin 33/2/34), and LED (Pin 37/39).",
        "parts_used": ["v5_head_front_shell", "v5_head_rear_lid", "v5_neck_roll_bridge", "head_roll_xl330", "pi_zero_2wh_sbc"],
        "fasteners": ["Micro-USB OTG 2P Hub ×1", "1-Pin M-F Jumpers ×5", "M2×8 ×4"],
        "servo_ids": [11, 12, 13],
    },
    {
        "step": 26, "code": "26",
        "phase_ko": "악세서리", "phase_en": "Accessories",
        "title_ko": "미니 갓(NFC)·둥지 독·두루마리·CLICK! 롤러스케이트",
        "title_en": "Press N52 Magnets into Mini-Gat, Nest, Scroll & Skates",
        "instruction_ko": "Mini-Gat(N52 자석+NTAG215 스티커+사파이어 갓끈), 둥지 독, 두루마리 메모, CLICK! 롤러스케이트(TPU 바퀴 4개 + M2×16 축 볼트 + N52 스냅 자석)를 조립합니다.",
        "instruction_en": "Press Ø6×2 mm N52 magnets and NTAG215 sticker into Mini-Gat, fit the sapphire scroll band, assemble the Nest Dock, and bolt 4× TPU wheels onto CLICK! roller-skate frames.",
        "parts_used": ["v5_prop_gat_black", "v5_prop_gat_cord", "v5_prop_nest_dock", "v5_prop_scroll_ivory", "v5_prop_scroll_band", "v5_prop_skate_left_frame", "v5_prop_skate_left_wheel", "v5_prop_skate_right_frame", "v5_prop_skate_right_wheel"],
        "fasteners": ["Ø6×2mm N52 Magnet ×20", "NTAG215 Coin ×1", "M2×16 ×4", "M2 Hex Nut ×4"],
        "servo_ids": [],
    },
    {
        "step": 27, "code": "27",
        "phase_ko": "폐쇄 전 진단", "phase_en": "Pre-Close Test",
        "title_ko": "쉘 닫기 전 필수! `--check-wiring` 전수 자가진단",
        "title_en": "Run `--check-wiring` BEFORE Closing Outer Shells",
        "instruction_ko": "상부 돔과 후면 리드를 닫기 전에 임시 전원을 켜 `--check-wiring`을 실행해 18/18 서보(4.6–5.5V), I2C 3종(0x4A/0x29/0x24), SK16 조리개 스윕, 에메랄드 LED 점멸을 전부 [OK]로 확인합니다.",
        "instruction_en": "Before closing the dome and rear lid, run `--check-wiring` to confirm 18/18 servos (4.6–5.5V), all 3 Qwiic I2C sensors (0x4A/0x29/0x24), SK16 iris sweep, and GPIO26 LED blink.",
        "parts_used": ["v5_torso_lower_bowl", "v5_torso_electronics_rack", "v5_head_front_shell", "pi_zero_2wh_sbc", "x330_6port_hub"],
        "fasteners": ["All 18 Servos + 3 I2C Sensors Verified OK"],
        "servo_ids": list(range(1, 19)),
        "cli_cmd": "python3 deploy_v5_dynamixel.py --check-wiring --port /dev/ttyACM0 --i2c-bus 1",
    },
    {
        "step": 28, "code": "28",
        "phase_ko": "외장 마감", "phase_en": "Shell Closure",
        "title_ko": "무결점 오트 크림 상부 돔 인터로킹 결합",
        "title_en": "Close Spotless Warm Oat-Cream Upper Pebble Dome",
        "instruction_ko": "v5_torso_upper_dome 내부 4개 보스에 M2 육각 너트 4개를 안착시킨 뒤 v5_torso_lower_bowl의 스텝 립에 맞물려 덮고, 하부 숨은 홀에서 M2×12 볼트 4개로 체결합니다(외장 나사 노출 제로!).",
        "instruction_en": "Drop 4× M2 nuts into v5_torso_upper_dome internal bosses, seat its interlocking step lip onto v5_torso_lower_bowl, and fasten 4× M2×12 screws from beneath for a spotless cream pebble.",
        "parts_used": ["v5_torso_upper_dome", "v5_torso_lower_bowl", "v5_torso_neck_collar"],
        "fasteners": ["M2×12 ×4", "M2 Hex Nut ×4"],
        "servo_ids": [],
    },
    {
        "step": 29, "code": "29",
        "phase_ko": "외장 마감", "phase_en": "Shell Closure",
        "title_ko": "라이카 헤드 후면 리드 4볼트 마감",
        "title_en": "Bolt Leica Head Rear Lid (4× M2×8)",
        "instruction_ko": "v5_head_front_shell 후면 네 모서리 측면 침니에 M2 육각 너트 4개를 넣고, Pi Zero 2 WH가 장착된 v5_head_rear_lid를 덮어 M2×8 볼트 4개로 깔끔하게 잠급니다.",
        "instruction_en": "Insert 4× M2 hex nuts into the rear corner chimneys of v5_head_front_shell, close v5_head_rear_lid carrying Pi Zero 2 WH, and secure with 4× M2×8 screws.",
        "parts_used": ["v5_head_front_shell", "v5_head_rear_lid", "pi_zero_2wh_sbc"],
        "fasteners": ["M2×8 ×4", "M2 Hex Nut ×4"],
        "servo_ids": [],
    },
    {
        "step": 30, "code": "30",
        "phase_ko": "전원·첫 부팅", "phase_en": "Battery & Boot",
        "title_ko": "바닥 57.6×16.2mm 배터리 삽입 · XT30 전원 ON · 첫 기립!",
        "title_en": "Insert Underside LiPo Battery Last, Click XT30 & Boot",
        "instruction_ko": "로봇을 눕혀 두 다리 사이 바닥 57.6×16.2 mm 칸에 2S 7.4V 850mAh LiPo를 세워 밀어 넣고 노란 XT30 플러그를 딸깍 꽂아 전원을 켠 뒤, v5_torso_battery_door를 M2×6 볼트 2개로 잠그고 50 Hz ONNX 런타임을 실행합니다!",
        "instruction_en": "Slide the 2S 7.4V 850mAh LiPo vertically into the underside 57.6×16.2 mm bay between the legs, click the yellow XT30 plug ON, close v5_torso_battery_door with 2× M2×6 screws, and launch the 50 Hz ONNX runtime.",
        "parts_used": ["battery_2s_850mah", "v5_torso_battery_door", "v5_torso_lower_bowl"],
        "fasteners": ["M2×6 ×2", "M2 Hex Nut ×2", "Yellow XT30 Plug = Power ON/OFF"],
        "servo_ids": list(range(1, 19)),
        "cli_cmd": "python3 deploy_v5_dynamixel.py --port /dev/ttyACM0 --baud 4000000 --app bundle_v5/kkachi_v5.app",
    },
]


# ======================================================================================
# 3. Manifest Builder (`atlas_v5/data/atlas_manifest.json`)
# ======================================================================================

def build_atlas_manifest() -> dict[str, Any]:
    cad_man = json.loads((V5_DIR / "cad_v5_manifest.json").read_text(encoding="utf-8"))
    bought_list = build_v5_bought_components(P5)
    pivots = servo_joint_pivots(P5)

    # 1. Printed Parts (58) — verify every single STL directly via trimesh
    printed_parts: list[dict[str, Any]] = []
    printed_body_count = 0
    for p in cad_man["parts"]:
        name = p["name"]
        stl_path = STL_DIR / f"{name}.stl"
        assert stl_path.exists(), f"Missing STL: {stl_path}"
        mesh = trimesh.load(stl_path, force="mesh")
        orig = np.array(p["local_origin_world_mm"], dtype=float)
        local_bounds = np.array(mesh.bounds, dtype=float)
        # Verify STL is in local frame: if local_bounds already surrounded orig far from 0, it would be world.
        # We know all 58 STLs are local frame; assert their extents match cad_v5_manifest bbox_mm within 0.2 mm.
        ext_diff = float(np.max(np.abs((local_bounds[1] - local_bounds[0]) - np.array(p["bbox_mm"]))))
        assert ext_diff < 0.25, f"STL bbox mismatch for {name}: {ext_diff}"
        world_lo = local_bounds[0] + orig
        world_hi = local_bounds[1] + orig
        world_center = 0.5 * (world_lo + world_hi)

        subsystem, role, chapter_group, explode_vec = classify_printed_part(name, p["material"], p["parent_body"])
        is_prop = subsystem == "props"
        if not is_prop:
            printed_body_count += 1

        printed_parts.append({
            "name": name,
            "stl_url": f"/stl_print_mm/{name}.stl",
            "stl_is_local": True,
            "origin_mm": [round(float(v), 3) for v in orig],
            "center_mm": [round(float(v), 3) for v in world_center],
            "world_bounds_mm": [
                [round(float(v), 3) for v in world_lo],
                [round(float(v), 3) for v in world_hi],
            ],
            "parent": p["parent_body"],
            "subsystem": subsystem,
            "role": role,
            "rgba": [round(float(v), 4) for v in p["rgba"]],
            "bbox_mm": [round(float(v), 3) for v in p["bbox_mm"]],
            "mass_g": round(float(p["est_mass_g_each"]), 2),
            "material": p["material"],
            "explode_vec_mm": explode_vec,
            "chapter_group": chapter_group,
            "is_prop": is_prop,
        })

    # 2. Bought Parts (30) — verify every bought STL directly
    bought_parts: list[dict[str, Any]] = []
    for b in bought_list:
        stl_path = BOUGHT_DIR / f"{b.name}.stl"
        assert stl_path.exists(), f"Missing bought STL: {stl_path}"
        mesh = trimesh.load(stl_path, force="mesh")
        # Confirm centered at local (0,0,0) and tilt already baked in
        ctr_err = float(np.max(np.abs(mesh.bounds.mean(axis=0))))
        assert ctr_err < 0.05, f"Bought STL {b.name} not centered at origin: {ctr_err}"
        dxl_id = SERVO_DXL_ID.get(b.name)
        if dxl_id is not None:
            j_match = next(j for j in JOINT_SPECS if j["id"] == dxl_id)
            c_title = f"XL330-M288-T · ID {dxl_id:02d}"
            c_sub = f"{j_match['label_en']} · {j_match['hub_port']} · 5.0V 0.42 N·m"
        else:
            c_title, c_sub = BOUGHT_CALLOUTS[b.name]

        bought_parts.append({
            "name": b.name,
            "stl_url": f"/bought_solids/{b.name}.stl",
            "stl_is_local": True,
            "tilt_baked_in_stl": True,
            "center_mm": [round(float(b.cx), 3), round(float(b.cy), 3), round(float(b.cz), 3)],
            "size_mm": [round(float(b.sx), 3), round(float(b.sy), 3), round(float(b.sz), 3)],
            "tilt_y_deg": round(float(b.tilt_y_deg), 3),
            "parent": b.parent,
            "category": b.category,
            "mass_g": round(float(b.mass_g), 2),
            "dxl_id": dxl_id,
            "explode_vec_mm": bought_explode_vec(b),
            "callout_title": c_title,
            "callout_sub": c_sub,
        })

    # 3. Joints (18 XL330 + 19th SK16 Iris)
    joints: list[dict[str, Any]] = []
    for js in JOINT_SPECS:
        piv, ax = pivots[js["servo"]]
        joints.append({
            "id": js["id"],
            "name": js["name"],
            "servo_name": js["servo"],
            "label_ko": js["label_ko"],
            "label_en": js["label_en"],
            "pivot_mm": [round(float(v), 3) for v in piv],
            "axis": [round(float(v), 3) for v in ax],
            "rom_deg": [round(math.degrees(js["rom_rad"][0]), 1), round(math.degrees(js["rom_rad"][1]), 1)],
            "home_deg": round(math.degrees(js["home_rad"]), 1),
            "mode": js["mode"],
            "hub_port": js["hub_port"],
            "cable_len_mm": js["cable_len_mm"],
        })
    # 19th axis: SK16 optical iris via GH-S37D micro servo
    joints.append({
        "id": 19,
        "name": "optical_iris",
        "servo_name": "iris_micro_servo",
        "label_ko": "SK16 10매 금속 광학 조리개",
        "label_en": "SK16 10-Blade Optical Iris",
        "pivot_mm": [round(P5.head_center_x + P5.head_len_x * 0.5 + 1.0, 3), round(P5.main_lens_y, 3), round(P5.main_lens_z, 3)],
        "axis": [1.0, 0.0, 0.0],
        "rom_deg": [0.0, 90.0],
        "home_deg": 70.0,
        "mode": "Hardware PWM · GPIO13 (50Hz · 900–2100µs)",
        "hub_port": "Pi Pin 33 (GPIO13) / Pin 2 (5V) / Pin 34 (GND)",
        "cable_len_mm": 100,
    })

    # 4. BOM Items (26 rows parsed cleanly from BOM_v5_OPEN_SOURCE.csv)
    bom_items: list[dict[str, Any]] = []
    bom_total_krw = 0
    with (V5_DIR / "BOM_v5_OPEN_SOURCE.csv").open("r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            sub = int(row["subtotal_krw"])
            bom_total_krw += sub
            bom_items.append({
                "category": row["category"].strip(),
                "item_id": row["item_id"].strip(),
                "part_name": row["part_name"].strip(),
                "exact_model_or_spec": row["exact_model_or_spec"].strip(),
                "qty_on_robot": int(row["qty_on_robot"]),
                "qty_with_spares": int(row["qty_with_spares"]),
                "unit_mass_g": float(row["unit_mass_g"]),
                "unit_krw": int(row["unit_krw"]),
                "subtotal_krw": sub,
                "sourcing_channel": row["sourcing_channel"].strip(),
                "aliexpress_exact_search_keyword": row["aliexpress_exact_search_keyword"].strip(),
                "plug_and_play_connector_verification": row["plug_and_play_connector_verification"].strip(),
            })

    # 5. Assembly Steps (30)
    steps: list[dict[str, Any]] = []
    for st in STEPS_DATA:
        entry = dict(st)
        entry["image_url"] = f"/atlas_v5/assets/steps/step_{st['code']}.png"
        steps.append(entry)

    manifest: dict[str, Any] = {
        "schema": "kkachi-v5-atlas-manifest/1",
        "meta": {
            "name": "KKACHI-Droid v5.1",
            "edition": "Zero-Solder Beginner Buildable Edition",
            "height_mm": 246.0,
            "head_width_mm": 105.6,
            "torso_width_mm": 99.6,
            "chibi_ratio": 1.06,
            "total_mass_g": 595.8,
            "bought_mass_g": 471.4,
            "printed_mass_g": 124.4,
            "printed_count": len(printed_parts),
            "printed_body_count": printed_body_count,
            "printed_props_count": len(printed_parts) - printed_body_count,
            "bought_count": len(bought_parts),
            "total_parts": len(printed_parts) + len(bought_parts),
            "solder_joints": 0,
            "voltage_v": 5.0,
            "max_torque_nm": 0.42,
            "bom_total_krw": bom_total_krw,
            "bom_item_count": len(bom_items),
            "step_count": len(steps),
            "coordinate_system": {
                "units": "mm",
                "up": "+Z",
                "forward": "+X",
                "left": "+Y",
                "stl_is_local": True,
                "bought_tilt_baked_in_stl": True,
                "note": "Translate printed STLs by origin_mm and bought STLs by center_mm.",
            },
        },
        "printed_parts": printed_parts,
        "bought_parts": bought_parts,
        "joints": joints,
        "bom_items": bom_items,
        "steps": steps,
    }

    DATA_DIR.mkdir(parents=True, exist_ok=True)
    out_path = DATA_DIR / "atlas_manifest.json"
    out_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"[Manifest] Wrote {out_path} ({len(printed_parts)} printed, {len(bought_parts)} bought, {len(joints)} joints, {len(bom_items)} BOM rows = {bom_total_krw:,} KRW, {len(steps)} steps)")
    return manifest


# ======================================================================================
# 4. Detailed Composite MuJoCo XML Primitives for Bought Hardware & Bearings
# ======================================================================================

def _fmt_rgba(rgba: tuple[float, float, float, float]) -> str:
    return f"{rgba[0]:.3f} {rgba[1]:.3f} {rgba[2]:.3f} {rgba[3]:.3f}"


def _box(pos: tuple[float, float, float], size_full: tuple[float, float, float], rgba: tuple[float, float, float, float],
         name: str = "", euler: tuple[float, float, float] | None = None) -> str:
    n_attr = f'name="{name}" ' if name else ""
    e_attr = f'euler="{euler[0]:.5f} {euler[1]:.5f} {euler[2]:.5f}" ' if euler else ""
    return (
        f'<geom {n_attr}type="box" pos="{pos[0]*0.001:.5f} {pos[1]*0.001:.5f} {pos[2]*0.001:.5f}" '
        f'{e_attr}size="{size_full[0]*0.0005:.5f} {size_full[1]*0.0005:.5f} {size_full[2]*0.0005:.5f}" '
        f'rgba="{_fmt_rgba(rgba)}"/>'
    )


def _cyl(pos: tuple[float, float, float], radius_mm: float, height_mm: float, rgba: tuple[float, float, float, float],
         name: str = "", euler: tuple[float, float, float] | None = None) -> str:
    n_attr = f'name="{name}" ' if name else ""
    e_attr = f'euler="{euler[0]:.5f} {euler[1]:.5f} {euler[2]:.5f}" ' if euler else ""
    return (
        f'<geom {n_attr}type="cylinder" pos="{pos[0]*0.001:.5f} {pos[1]*0.001:.5f} {pos[2]*0.001:.5f}" '
        f'{e_attr}size="{radius_mm*0.001:.5f} {height_mm*0.0005:.5f}" '
        f'rgba="{_fmt_rgba(rgba)}"/>'
    )


def bought_detail_xml(
    comp_name: str,
    size_mm: tuple[float, float, float],
    monochrome: bool = False,
    highlight: bool = False,
) -> list[str]:
    """
    Returns local-frame MuJoCo `<geom>` elements (centered at 0,0,0, exact datasheet `size_mm`)
    representing a bought component with authentic CAD mechanical/PCB details.
    Works for BOTH full-color knolling AND monochrome CAD step illustrations!
    """
    sx, sy, sz = size_mm
    geoms: list[str] = []

    if monochrome:
        base_col = (0.70, 0.77, 0.87, 1.0) if highlight else (0.78, 0.78, 0.76, 1.0)
        dark_col = (0.50, 0.56, 0.66, 1.0) if highlight else (0.60, 0.60, 0.59, 1.0)
        light_col = (0.86, 0.90, 0.96, 1.0) if highlight else (0.90, 0.90, 0.88, 1.0)
        accent_col = (0.42, 0.54, 0.74, 1.0) if highlight else (0.55, 0.56, 0.58, 1.0)
    else:
        base_col = (0.14, 0.15, 0.17, 1.0)
        dark_col = (0.07, 0.08, 0.10, 1.0)
        light_col = (0.86, 0.86, 0.85, 1.0)
        accent_col = (0.18, 0.52, 0.30, 1.0)

    # 1. DYNAMIXEL XL330-M288-T (20 x 26 x 34 in arbitrary axis permutation)
    if comp_name.endswith("_xl330") or comp_name == "xl330_generic":
        # Determine which local axis is the 26mm rotation axis, 34mm long axis, 20mm width axis
        dims = [sx, sy, sz]
        ax_26 = int(np.argmin([abs(d - 26.0) for d in dims]))
        ax_34 = int(np.argmin([abs(d - 34.0) for d in dims]))
        ax_20 = 3 - ax_26 - ax_34

        body_col = dark_col if monochrome else (0.12, 0.13, 0.15, 1.0)
        horn_col = light_col if monochrome else (0.28, 0.30, 0.33, 1.0)
        port_col = light_col if monochrome else (0.86, 0.85, 0.81, 1.0)
        screw_col = light_col if monochrome else (0.72, 0.74, 0.76, 1.0)

        # Main servo case (inset slightly along 26mm axis for output horn + rear idler boss)
        case_sz = [sx, sy, sz]
        case_sz[ax_26] = 22.8
        geoms.append(_box((0, 0, 0), tuple(case_sz), body_col))

        # Top/bottom stepped cap bevels
        cap_sz = [sx * 0.94, sy * 0.94, sz * 0.94]
        cap_sz[ax_26] = 24.0
        geoms.append(_box((0, 0, 0), tuple(cap_sz), body_col))

        # Coaxial circular output horn (Ø16.0mm, offset +7.0mm along 34mm axis)
        horn_pos = [0.0, 0.0, 0.0]
        horn_pos[ax_34] = 7.0
        horn_pos[ax_26] = 12.2
        eul = (0.0, 0.0, 0.0)
        if ax_26 == 0:
            eul = (0.0, math.pi * 0.5, 0.0)
        elif ax_26 == 1:
            eul = (math.pi * 0.5, 0.0, 0.0)
        geoms.append(_cyl(tuple(horn_pos), 7.8, 1.6, horn_col, euler=eul))
        # Center screw boss on horn
        horn_ctr = list(horn_pos)
        horn_ctr[ax_26] = 13.0
        geoms.append(_cyl(tuple(horn_ctr), 2.3, 0.6, screw_col, euler=eul))

        # Rear idler hub (on opposite face along ax_26)
        idler_pos = [0.0, 0.0, 0.0]
        idler_pos[ax_34] = 7.0
        idler_pos[ax_26] = -12.0
        geoms.append(_cyl(tuple(idler_pos), 3.6, 1.8, horn_col, euler=eul))

        # White JST X330 3-pin ports at the tail end (-14mm along ax_34)
        for sgn_p in (-1.0, 1.0):
            p_pos = [0.0, 0.0, 0.0]
            p_pos[ax_34] = -14.2
            p_pos[ax_20] = sgn_p * 5.2
            p_pos[ax_26] = 2.0
            p_sz = [3.5, 3.5, 3.5]
            p_sz[ax_20] = 4.6
            p_sz[ax_34] = 4.2
            p_sz[ax_26] = 4.0
            geoms.append(_box(tuple(p_pos), tuple(p_sz), port_col))
        return geoms

    # 2. Raspberry Pi Zero 2 WH (65 x 30 x 11.5)
    if comp_name == "pi_zero_2wh_sbc":
        # Note: in head frame sx=11.5 (thickness), sy=65 (len), sz=30 (width); in knolling we orient flat!
        pcb_col = base_col if monochrome else (0.10, 0.34, 0.19, 1.0)
        hdr_col = dark_col if monochrome else (0.09, 0.10, 0.12, 1.0)
        soc_col = light_col if monochrome else (0.68, 0.69, 0.72, 1.0)
        gold_col = light_col if monochrome else (0.76, 0.61, 0.25, 1.0)
        # Identify thin axis (11.5), long axis (65), mid axis (30)
        dims = [sx, sy, sz]
        ax_t = int(np.argmin(dims))
        ax_l = int(np.argmax(dims))
        ax_w = 3 - ax_t - ax_l
        # PCB board (1.6mm thick, offset toward -ax_t)
        pcb_sz = [sx, sy, sz]
        pcb_sz[ax_t] = 1.8
        pcb_pos = [0.0, 0.0, 0.0]
        pcb_pos[ax_t] = -dims[ax_t] * 0.5 + 0.9
        geoms.append(_box(tuple(pcb_pos), tuple(pcb_sz), pcb_col))
        # 40-pin factory black GPIO header along one edge
        hdr_sz = [0.0, 0.0, 0.0]
        hdr_sz[ax_l] = 51.0
        hdr_sz[ax_w] = 5.2
        hdr_sz[ax_t] = 8.4
        hdr_pos = [0.0, 0.0, 0.0]
        hdr_pos[ax_w] = dims[ax_w] * 0.5 - 3.6
        hdr_pos[ax_t] = pcb_pos[ax_t] + 5.0
        geoms.append(_box(tuple(hdr_pos), tuple(hdr_sz), hdr_col))
        # Gold pins strip on top of header
        pin_sz = list(hdr_sz)
        pin_sz[ax_l] = 49.0
        pin_sz[ax_w] = 3.0
        pin_sz[ax_t] = 1.6
        pin_pos = list(hdr_pos)
        pin_pos[ax_t] += 4.6
        geoms.append(_box(tuple(pin_pos), tuple(pin_sz), gold_col))
        # RP3A0-AU silver SoC package center
        soc_sz = [0.0, 0.0, 0.0]
        soc_sz[ax_l] = 13.0
        soc_sz[ax_w] = 13.0
        soc_sz[ax_t] = 2.0
        soc_pos = [0.0, 0.0, 0.0]
        soc_pos[ax_l] = -2.0
        soc_pos[ax_w] = -2.0
        soc_pos[ax_t] = pcb_pos[ax_t] + 1.8
        geoms.append(_box(tuple(soc_pos), tuple(soc_sz), soc_col))
        # MicroSD slot + Mini-HDMI + 2x Micro-USB along opposite edge
        sd_sz = [0.0, 0.0, 0.0]
        sd_sz[ax_l] = 12.0
        sd_sz[ax_w] = 11.0
        sd_sz[ax_t] = 2.0
        sd_pos = [0.0, 0.0, 0.0]
        sd_pos[ax_l] = -dims[ax_l] * 0.5 + 7.5
        sd_pos[ax_w] = -3.0
        sd_pos[ax_t] = pcb_pos[ax_t] + 1.8
        geoms.append(_box(tuple(sd_pos), tuple(sd_sz), soc_col))
        for lx in (8.0, 21.0):
            usb_sz = [0.0, 0.0, 0.0]
            usb_sz[ax_l] = 7.5
            usb_sz[ax_w] = 5.5
            usb_sz[ax_t] = 2.8
            usb_pos = [0.0, 0.0, 0.0]
            usb_pos[ax_l] = lx
            usb_pos[ax_w] = -dims[ax_w] * 0.5 + 3.0
            usb_pos[ax_t] = pcb_pos[ax_t] + 2.2
            geoms.append(_box(tuple(usb_pos), tuple(usb_sz), soc_col))
        # 22-pin CSI connector at right edge
        csi_sz = [0.0, 0.0, 0.0]
        csi_sz[ax_l] = 4.2
        csi_sz[ax_w] = 17.0
        csi_sz[ax_t] = 2.2
        csi_pos = [0.0, 0.0, 0.0]
        csi_pos[ax_l] = dims[ax_l] * 0.5 - 2.3
        csi_pos[ax_t] = pcb_pos[ax_t] + 1.9
        geoms.append(_box(tuple(csi_pos), tuple(csi_sz), hdr_col))
        return geoms

    # 3. 2S 850mAh LiPo Battery (55 x 30 x 15.5)
    if comp_name == "battery_2s_850mah":
        wrap_col = base_col if monochrome else (0.14, 0.15, 0.18, 1.0)
        stripe_col = accent_col if monochrome else (0.80, 0.58, 0.12, 1.0)
        xt30_col = light_col if monochrome else (0.86, 0.68, 0.14, 1.0)
        dims = [sx, sy, sz]
        ax_l = int(np.argmax(dims))
        ax_t = int(np.argmin(dims))
        ax_w = 3 - ax_l - ax_t
        geoms.append(_box((0, 0, 0), (sx * 0.96, sy * 0.96, sz * 0.96), wrap_col))
        # Yellow label band
        st_sz = [sx * 0.97, sy * 0.97, sz * 0.97]
        st_sz[ax_l] = dims[ax_l] * 0.36
        geoms.append(_box((0, 0, 0), tuple(st_sz), stripe_col))
        # Yellow XT30 plug nub at end
        xt_pos = [0.0, 0.0, 0.0]
        xt_pos[ax_l] = dims[ax_l] * 0.5 + 3.0
        xt_sz = [6.0, 6.0, 6.0]
        xt_sz[ax_l] = 6.5
        xt_sz[ax_w] = 10.2
        xt_sz[ax_t] = 5.4
        geoms.append(_box(tuple(xt_pos), tuple(xt_sz), xt30_col))
        return geoms

    # 4. Hobbywing 5.0V 8A UBEC (42 x 22 x 11.5)
    if comp_name == "ubec_5v0_8a":
        case_col = dark_col if monochrome else (0.16, 0.17, 0.20, 1.0)
        rib_col = base_col if monochrome else (0.28, 0.30, 0.34, 1.0)
        jmp_col = accent_col if monochrome else (0.82, 0.22, 0.18, 1.0)
        dims = [sx, sy, sz]
        ax_l = int(np.argmax(dims))
        ax_t = int(np.argmin(dims))
        ax_w = 3 - ax_l - ax_t
        geoms.append(_box((0, 0, 0), (sx * 0.96, sy * 0.96, sz * 0.85), case_col))
        # Heatsink cooling ribs on top face
        for k in range(-2, 3):
            r_pos = [0.0, 0.0, 0.0]
            r_pos[ax_l] = k * 7.0
            r_pos[ax_t] = dims[ax_t] * 0.44
            r_sz = [0.0, 0.0, 0.0]
            r_sz[ax_l] = 3.2
            r_sz[ax_w] = dims[ax_w] * 0.88
            r_sz[ax_t] = 1.6
            geoms.append(_box(tuple(r_pos), tuple(r_sz), rib_col))
        # 5.0V Red Jumper Cap indicator
        j_pos = [0.0, 0.0, 0.0]
        j_pos[ax_l] = dims[ax_l] * 0.38
        j_pos[ax_w] = dims[ax_w] * 0.24
        j_pos[ax_t] = dims[ax_t] * 0.50
        j_sz = [4.0, 4.0, 4.0]
        j_sz[ax_l] = 5.5
        j_sz[ax_w] = 4.2
        j_sz[ax_t] = 3.0
        geoms.append(_box(tuple(j_pos), tuple(j_sz), jmp_col))
        return geoms

    # 5. X330 6-Port Power & Data Hub (38 x 18 x 10)
    if comp_name == "x330_6port_hub":
        pcb_col = base_col if monochrome else (0.14, 0.36, 0.24, 1.0)
        sock_col = light_col if monochrome else (0.92, 0.91, 0.88, 1.0)
        pwr_col = accent_col if monochrome else (0.18, 0.19, 0.21, 1.0)
        dims = [sx, sy, sz]
        ax_l = int(np.argmax(dims))
        ax_t = int(np.argmin(dims))
        ax_w = 3 - ax_l - ax_t
        pcb_sz = [sx, sy, sz]
        pcb_sz[ax_t] = 2.0
        pcb_pos = [0.0, 0.0, 0.0]
        pcb_pos[ax_t] = -dims[ax_t] * 0.5 + 1.0
        geoms.append(_box(tuple(pcb_pos), tuple(pcb_sz), pcb_col))
        # 6x White JST X330 3-pin ports in 2 rows of 3
        for idx_l in (-11.0, 0.0, 11.0):
            for idx_w in (-4.4, 4.4):
                s_pos = [0.0, 0.0, 0.0]
                s_pos[ax_l] = idx_l
                s_pos[ax_w] = idx_w
                s_pos[ax_t] = pcb_pos[ax_t] + 4.4
                s_sz = [0.0, 0.0, 0.0]
                s_sz[ax_l] = 8.2
                s_sz[ax_w] = 6.2
                s_sz[ax_t] = 6.8
                geoms.append(_box(tuple(s_pos), tuple(s_sz), sock_col))
        # 5V PWR IN header on end
        p_pos = [0.0, 0.0, 0.0]
        p_pos[ax_l] = dims[ax_l] * 0.5 - 2.4
        p_pos[ax_t] = pcb_pos[ax_t] + 4.0
        p_sz = [0.0, 0.0, 0.0]
        p_sz[ax_l] = 4.2
        p_sz[ax_w] = 7.0
        p_sz[ax_t] = 6.0
        geoms.append(_box(tuple(p_pos), tuple(p_sz), pwr_col))
        return geoms

    # 6. ROBOTIS U2D2 (48 x 18 x 14.6)
    if comp_name == "u2d2_usb_ttl":
        shell_col = light_col if monochrome else (0.84, 0.84, 0.82, 1.0)
        stripe_col = accent_col if monochrome else (0.16, 0.28, 0.54, 1.0)
        port_col = dark_col if monochrome else (0.20, 0.21, 0.23, 1.0)
        dims = [sx, sy, sz]
        ax_l = int(np.argmax(dims))
        ax_t = int(np.argmin(dims))
        ax_w = 3 - ax_l - ax_t
        geoms.append(_box((0, 0, 0), (sx * 0.96, sy * 0.96, sz * 0.92), shell_col))
        # Label recess band
        b_sz = [sx * 0.97, sy * 0.97, sz * 0.95]
        b_sz[ax_l] = dims[ax_l] * 0.30
        geoms.append(_box((0, 0, 0), tuple(b_sz), stripe_col))
        # Micro-USB & TTL sockets on opposite ends
        for sgn_e in (-1.0, 1.0):
            ep = [0.0, 0.0, 0.0]
            ep[ax_l] = sgn_e * (dims[ax_l] * 0.48)
            esz = [0.0, 0.0, 0.0]
            esz[ax_l] = 3.0
            esz[ax_w] = 8.0
            esz[ax_t] = 5.5
            geoms.append(_box(tuple(ep), tuple(esz), port_col))
        return geoms

    # 7. SK16 10-Blade Metal Mechanical Optical Iris (Ø26.0 x 4.8)
    if comp_name == "sk16_metal_iris":
        outer_col = dark_col if monochrome else (0.15, 0.17, 0.21, 1.0)
        blade_col = base_col if monochrome else (0.28, 0.31, 0.36, 1.0)
        pin_col = light_col if monochrome else (0.78, 0.78, 0.76, 1.0)
        dims = [sx, sy, sz]
        ax_t = int(np.argmin(dims))
        eul = (0.0, 0.0, 0.0)
        if ax_t == 0:
            eul = (0.0, math.pi * 0.5, 0.0)
        elif ax_t == 1:
            eul = (math.pi * 0.5, 0.0, 0.0)
        geoms.append(_cyl((0, 0, 0), 13.0, dims[ax_t], outer_col, euler=eul))
        geoms.append(_cyl((0, 0, 0), 9.6, dims[ax_t] + 0.4, blade_col, euler=eul))
        geoms.append(_cyl((0, 0, 0), 5.2, dims[ax_t] + 0.8, (0.03, 0.04, 0.06, 1.0) if not monochrome else (0.35, 0.36, 0.38, 1.0), euler=eul))
        # Side actuation pin sticking out radially
        p_pos = [0.0, 0.0, 0.0]
        p_ax = (ax_t + 1) % 3
        p_pos[p_ax] = -14.8
        p_sz = [2.2, 2.2, 2.2]
        p_sz[p_ax] = 4.6
        geoms.append(_box(tuple(p_pos), tuple(p_sz), pin_col))
        return geoms

    # 8. Raspberry Pi Camera Module 3 (25 x 24 x 11.5)
    if comp_name == "pi_cam3_af":
        pcb_col = base_col if monochrome else (0.14, 0.46, 0.26, 1.0)
        lens_col = dark_col if monochrome else (0.11, 0.12, 0.14, 1.0)
        glass_col = light_col if monochrome else (0.05, 0.08, 0.16, 1.0)
        dims = [sx, sy, sz]
        ax_t = int(np.argmin(dims))
        ax_a, ax_b = [i for i in range(3) if i != ax_t]
        pcb_sz = [sx, sy, sz]
        pcb_sz[ax_t] = 1.8
        pcb_pos = [0.0, 0.0, 0.0]
        pcb_pos[ax_t] = -dims[ax_t] * 0.5 + 0.9
        geoms.append(_box(tuple(pcb_pos), tuple(pcb_sz), pcb_col))
        # Autofocus lens cube (12x12x9mm)
        lc_sz = [0.0, 0.0, 0.0]
        lc_sz[ax_a] = 12.0
        lc_sz[ax_b] = 12.0
        lc_sz[ax_t] = 9.0
        lc_pos = [0.0, 0.0, 0.0]
        lc_pos[ax_t] = pcb_pos[ax_t] + 5.2
        geoms.append(_box(tuple(lc_pos), tuple(lc_sz), lens_col))
        # Circular optical glass lens
        eul = (0.0, 0.0, 0.0)
        if ax_t == 0:
            eul = (0.0, math.pi * 0.5, 0.0)
        elif ax_t == 1:
            eul = (math.pi * 0.5, 0.0, 0.0)
        lg_pos = list(lc_pos)
        lg_pos[ax_t] += 4.6
        geoms.append(_cyl(tuple(lg_pos), 4.0, 1.2, glass_col, euler=eul))
        return geoms

    # 9. GH-S37D Micro Iris Servo (20 x 8.5 x 17)
    if comp_name == "iris_micro_servo":
        body_col = dark_col if monochrome else (0.18, 0.20, 0.24, 1.0)
        horn_col = light_col if monochrome else (0.94, 0.94, 0.92, 1.0)
        geoms.append(_box((0, 0, 0), (sx * 0.92, sy * 0.94, sz * 0.92), body_col))
        dims = [sx, sy, sz]
        ax_l = int(np.argmax(dims))
        ax_m = 3 - ax_l - int(np.argmin(dims))
        # White servo arm sticking out slightly
        hp = [0.0, 0.0, 0.0]
        hp[ax_l] = dims[ax_l] * 0.5 + 1.2
        hsz = [3.0, 3.0, 3.0]
        hsz[ax_m] = 10.0
        geoms.append(_box(tuple(hp), tuple(hsz), horn_col))
        return geoms

    # 10. VL53L8CX 8x8 dToF (23 x 13.5 x 3.5)
    if comp_name == "vl53l8cx_8x8_tof":
        pcb_col = accent_col if monochrome else (0.28, 0.16, 0.42, 1.0)
        ic_col = dark_col if monochrome else (0.08, 0.08, 0.10, 1.0)
        qwiic_col = light_col if monochrome else (0.92, 0.91, 0.88, 1.0)
        dims = [sx, sy, sz]
        ax_t = int(np.argmin(dims))
        ax_l = int(np.argmax(dims))
        ax_w = 3 - ax_t - ax_l
        pcb_sz = [sx, sy, sz]
        pcb_sz[ax_t] = 1.6
        geoms.append(_box((0, 0, 0), tuple(pcb_sz), pcb_col))
        ic_sz = [0.0, 0.0, 0.0]
        ic_sz[ax_l] = 6.4
        ic_sz[ax_w] = 3.2
        ic_sz[ax_t] = 1.6
        ic_pos = [0.0, 0.0, 0.0]
        ic_pos[ax_t] = 1.4
        geoms.append(_box(tuple(ic_pos), tuple(ic_sz), ic_col))
        q_pos = [0.0, 0.0, 0.0]
        q_pos[ax_l] = dims[ax_l] * 0.5 - 3.2
        q_pos[ax_t] = 1.6
        q_sz = [0.0, 0.0, 0.0]
        q_sz[ax_l] = 4.2
        q_sz[ax_w] = 6.0
        q_sz[ax_t] = 2.6
        geoms.append(_box(tuple(q_pos), tuple(q_sz), qwiic_col))
        return geoms

    # 11. Adafruit BNO085 9-DOF IMU (25.6 x 22.7 x 4.6)
    if comp_name == "bno085_qwiic_imu":
        pcb_col = dark_col if monochrome else (0.11, 0.12, 0.15, 1.0)
        ic_col = base_col if monochrome else (0.24, 0.25, 0.28, 1.0)
        qwiic_col = light_col if monochrome else (0.92, 0.91, 0.88, 1.0)
        dims = [sx, sy, sz]
        ax_t = int(np.argmin(dims))
        ax_l = int(np.argmax(dims))
        ax_w = 3 - ax_t - ax_l
        pcb_sz = [sx, sy, sz]
        pcb_sz[ax_t] = 1.6
        geoms.append(_box((0, 0, 0), tuple(pcb_sz), pcb_col))
        ic_sz = [0.0, 0.0, 0.0]
        ic_sz[ax_l] = 5.2
        ic_sz[ax_w] = 4.4
        ic_sz[ax_t] = 1.4
        ic_pos = [0.0, 0.0, 0.0]
        ic_pos[ax_t] = 1.3
        geoms.append(_box(tuple(ic_pos), tuple(ic_sz), ic_col))
        for sgn_q in (-1.0, 1.0):
            qp = [0.0, 0.0, 0.0]
            qp[ax_l] = sgn_q * (dims[ax_l] * 0.5 - 3.0)
            qp[ax_t] = 1.8
            qsz = [0.0, 0.0, 0.0]
            qsz[ax_l] = 4.4
            qsz[ax_w] = 6.2
            qsz[ax_t] = 2.8
            geoms.append(_box(tuple(qp), tuple(qsz), qwiic_col))
        return geoms

    # 12. PN532 NFC Reader (38 x 30 x 4.0)
    if comp_name == "pn532_nfc":
        pcb_col = accent_col if monochrome else (0.54, 0.14, 0.16, 1.0)
        trace_col = light_col if monochrome else (0.78, 0.64, 0.30, 1.0)
        ic_col = dark_col if monochrome else (0.10, 0.10, 0.12, 1.0)
        dims = [sx, sy, sz]
        ax_t = int(np.argmin(dims))
        ax_l = int(np.argmax(dims))
        ax_w = 3 - ax_t - ax_l
        pcb_sz = [sx, sy, sz]
        pcb_sz[ax_t] = 1.6
        geoms.append(_box((0, 0, 0), tuple(pcb_sz), pcb_col))
        # Coil antenna perimeter frame
        coil_sz = [sx * 0.84, sy * 0.84, sz * 0.84]
        coil_sz[ax_t] = 0.5
        cp = [0.0, 0.0, 0.0]
        cp[ax_t] = 1.0
        geoms.append(_box(tuple(cp), tuple(coil_sz), trace_col))
        inner_sz = [sx * 0.68, sy * 0.68, sz * 0.68]
        inner_sz[ax_t] = 0.7
        geoms.append(_box(tuple(cp), tuple(inner_sz), pcb_col))
        # Central PN532 QFN IC
        ic_sz = [0.0, 0.0, 0.0]
        ic_sz[ax_l] = 6.5
        ic_sz[ax_w] = 6.5
        ic_sz[ax_t] = 1.4
        ic_pos = [0.0, 0.0, 0.0]
        ic_pos[ax_t] = 1.5
        geoms.append(_box(tuple(ic_pos), tuple(ic_sz), ic_col))
        return geoms

    # 13. USB Speaker + Mic Combo (28 x 20 x 11.0)
    if comp_name == "usb_speaker_mic":
        case_col = dark_col if monochrome else (0.14, 0.15, 0.17, 1.0)
        cone_col = base_col if monochrome else (0.28, 0.30, 0.34, 1.0)
        dims = [sx, sy, sz]
        ax_t = int(np.argmin(dims))
        geoms.append(_box((0, 0, 0), (sx * 0.96, sy * 0.96, sz * 0.90), case_col))
        eul = (0.0, 0.0, 0.0)
        if ax_t == 0:
            eul = (0.0, math.pi * 0.5, 0.0)
        elif ax_t == 1:
            eul = (math.pi * 0.5, 0.0, 0.0)
        sp_pos = [0.0, 0.0, 0.0]
        sp_pos[ax_t] = dims[ax_t] * 0.44
        geoms.append(_cyl(tuple(sp_pos), 7.8, 1.2, cone_col, euler=eul))
        return geoms

    # Fallback
    geoms.append(_box((0, 0, 0), size_mm, base_col))
    return geoms


def mr63zz_bearing_xml(axis: str = "z", monochrome: bool = False, highlight: bool = False) -> list[str]:
    """MR63ZZ miniature double-shielded ball bearing (Ø6.0mm OD x Ø3.0mm ID x 2.5mm thick)."""
    eul = (0.0, 0.0, 0.0)
    if axis == "x":
        eul = (0.0, math.pi * 0.5, 0.0)
    elif axis == "y":
        eul = (math.pi * 0.5, 0.0, 0.0)
    if monochrome:
        outer_c = (0.64, 0.72, 0.84, 1.0) if highlight else (0.76, 0.76, 0.75, 1.0)
        shield_c = (0.48, 0.56, 0.68, 1.0) if highlight else (0.58, 0.58, 0.58, 1.0)
        bore_c = (0.28, 0.29, 0.31, 1.0)
    else:
        outer_c = (0.78, 0.80, 0.83, 1.0)
        shield_c = (0.52, 0.55, 0.59, 1.0)
        bore_c = (0.20, 0.21, 0.23, 1.0)
    return [
        _cyl((0, 0, 0), 3.0, 2.5, outer_c, euler=eul),
        _cyl((0, 0, 0), 2.35, 2.6, shield_c, euler=eul),
        _cyl((0, 0, 0), 1.50, 2.7, bore_c, euler=eul),
    ]


# ======================================================================================
# 5. True-to-Scale Orthographic Parts Knolling (`knolling_parts.png`, 2200x1250 px)
# ======================================================================================

def _mat_to_quat_wxyz(R: np.ndarray) -> tuple[float, float, float, float]:
    """Convert a proper 3x3 rotation matrix (det=+1) to unit quaternion (w, x, y, z) for MuJoCo."""
    tr = float(R[0, 0] + R[1, 1] + R[2, 2])
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif (R[0, 0] > R[1, 1]) and (R[0, 0] > R[2, 2]):
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    n = math.sqrt(w * w + x * x + y * y + z * z)
    return (w / n, x / n, y / n, z / n)


def _knolling_rot_for_printed(name: str, ext: tuple[float, float, float]) -> np.ndarray:
    """
    Returns an exact proper 3x3 rotation matrix (det=+1) laying each printed STL
    flat on its most iconic silhouette face facing +Z (up toward the top-down ortho camera).
    """
    # Map local (x, y, z) -> world (y, z, x): +X (front face!) points UP (+Z), Y (width) horizontal, Z (height) vertical!
    R_front_up = np.array([
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 0.0],
    ], dtype=float)
    # Map local (x, y, z) -> world (x, -z, y): +Y (broad side) points UP (+Z), X horizontal, Z vertical!
    R_side_up = np.array([
        [1.0, 0.0, 0.0],
        [0.0, 0.0, -1.0],
        [0.0, 1.0, 0.0],
    ], dtype=float)
    # Map local (x, y, z) -> world (-y, x, z): 90° Z turn (makes scroll horizontal)
    R_z90 = np.array([
        [0.0, -1.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
    ], dtype=float)
    R_id = np.eye(3, dtype=float)

    if name in (
        "v5_head_front_shell", "v5_head_rear_lid", "v5_head_faceplate",
        "v5_head_lens_barrel", "v5_head_lens_inner_hood", "v5_head_iris_blades",
        "v5_head_lens_glass", "v5_head_lens_glint", "v5_head_aux_bezel",
        "v5_head_aux_glass", "v5_head_power_led", "v5_head_iris_lever",
    ):
        return R_front_up
    if name in (
        "v5_torso_upper_dome", "v5_torso_lower_bowl", "v5_torso_battery_door",
        "v5_torso_neck_collar", "v5_neck_pitch_clevis", "v5_neck_roll_bridge",
    ):
        return R_id
    if name == "v5_torso_electronics_rack":
        return R_side_up
    if "wing_" in name or "tail_" in name:
        return R_side_up
    if "thigh_mech" in name or "shin_mech" in name or "ankle_clevis" in name:
        return R_side_up
    if "trim" in name or "bushing" in name:
        return R_side_up
    if "hip_yaw_yoke" in name or "hip_roll_clevis" in name or "foot_oval_tpu" in name:
        return R_id
    if "prop_gat" in name or "prop_nest" in name or "prop_skate_left_frame" in name or "prop_skate_right_frame" in name:
        return R_id
    if "prop_scroll" in name:
        return R_z90
    if "skate_" in name and "wheel" in name:
        return R_side_up
    min_ax = int(np.argmin(ext))
    if min_ax == 0:
        return R_front_up
    if min_ax == 1:
        return R_side_up
    return R_id


def _studio_knolling_rgba(name: str, material: str, orig_rgba: list[float]) -> tuple[float, float, float, float]:
    """Tuned studio photography PBR colors matching the Master Photos under balanced soft-box light."""
    if material == "PETG_WARM_OAT_CREAM":
        return (0.78, 0.73, 0.65, 1.0)
    if material == "PETG_WARM_OAT_STONE":
        return (0.76, 0.72, 0.64, 1.0)
    if material == "PETG_WARM_IVORY":
        return (0.85, 0.81, 0.74, 1.0)
    if material in ("PETG_DEEP_SAPPHIRE", "PETG_ROYAL_SAPPHIRE"):
        return (0.13, 0.27, 0.56, 1.0)
    if material == "ALUMINUM_SATIN_SILVER":
        return (0.64, 0.65, 0.67, 1.0)
    if material == "SATIN_SILVER_M2":
        return (0.38, 0.40, 0.44, 1.0)
    if material == "BRASS_GOLD_BUSHING":
        return (0.72, 0.56, 0.28, 1.0)
    if material == "EMERALD_LED":
        return (0.14, 0.82, 0.38, 1.0)
    if material == "SPECULAR_GLINT":
        return (0.58, 0.68, 0.82, 1.0)
    if material == "TPU_85A_CHARCOAL":
        return (0.21, 0.23, 0.26, 1.0)
    if material in ("PETG_CHARCOAL_METAL", "GUNMETAL_DARK"):
        return (0.24, 0.25, 0.28, 1.0)
    if material in ("PETG_MATTE_BLACK", "ANODIZED_BLACK", "GUNMETAL_IRIS_DARK"):
        return (0.17, 0.18, 0.20, 1.0)
    if material in ("OPTICAL_GLASS_DEEP", "TOF_IR_GLASS"):
        return (0.05, 0.07, 0.11, 1.0)
    return (orig_rgba[0], orig_rgba[1], orig_rgba[2], 1.0)


def load_mono_font(size_px: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    for fp in (
        "/System/Library/Fonts/SFNSMono.ttf",
        "/System/Library/Fonts/Menlo.ttc",
        "/System/Library/Fonts/Monaco.ttf",
    ):
        if pathlib.Path(fp).exists():
            try:
                return ImageFont.truetype(fp, size=size_px)
            except Exception:
                pass
    return ImageFont.load_default()


def render_knolling_parts(manifest: dict[str, Any]) -> pathlib.Path:
    """
    Renders ALL 58 printed STLs + 18 XL330 servos + 12 off-the-shelf electronics/optics/battery
    modules + 10 MR63ZZ bearings in a single true-to-scale orthographic top-down flat-lay
    (2200x1250 px, #F6F5F0 paper, soft drop shadows, exact 100 MM physical scale bar).
    """
    t0 = time.time()
    out_w, out_h = 2200, 1250
    ss = 2
    rw, rh = out_w * ss, out_h * ss

    # Pre-load all 58 printed STLs to compute exact rotated local 2D bounding boxes (zero overlap!)
    printed_by_name = {p["name"]: p for p in manifest["printed_parts"]}
    stl_items: dict[str, dict[str, Any]] = {}
    for name, p in printed_by_name.items():
        mesh = trimesh.load(STL_DIR / f"{name}.stl", force="mesh")
        R = _knolling_rot_for_printed(name, tuple(p["bbox_mm"]))
        quat = _mat_to_quat_wxyz(R)
        verts_rot = mesh.vertices @ R.T
        lo = verts_rot.min(axis=0)
        hi = verts_rot.max(axis=0)
        ext_rot = hi - lo
        ctr_rot = 0.5 * (lo + hi)
        stl_items[name] = {
            "kind": "printed",
            "name": name,
            "quat": quat,
            "w_mm": float(ext_rot[0]),
            "h_mm": float(ext_rot[1]),
            "z_mm": float(ext_rot[2]),
            "ctr_rot": ctr_rot,
            "rgba": _studio_knolling_rgba(name, p["material"], p["rgba"]),
        }

    # Detailed off-the-shelf modules (flat-laid with smallest dimension along Z, longest along X!)
    def make_bought_flat(name: str, raw_dims: tuple[float, float, float], yaw_deg: float = 0.0) -> dict[str, Any]:
        s = sorted(raw_dims)  # [thick, width, length]
        sz, sy, sx = s[0], s[1], s[2]
        th = math.radians(yaw_deg)
        w_rot = abs(sx * math.cos(th)) + abs(sy * math.sin(th))
        h_rot = abs(sx * math.sin(th)) + abs(sy * math.cos(th))
        return {
            "kind": "bought",
            "name": name,
            "comp": name,
            "size_mm": (sx, sy, sz),
            "yaw_rad": th,
            "w_mm": w_rot,
            "h_mm": h_rot,
            "z_mm": sz,
        }

    # Organized editorial knolling rows (largest shells -> limbs/wings/props -> electronics/optics -> 18 servos -> bearings & micro details)
    row1 = [
        stl_items["v5_prop_nest_dock"],
        stl_items["v5_torso_upper_dome"],
        stl_items["v5_torso_lower_bowl"],
        stl_items["v5_head_front_shell"],
        stl_items["v5_head_rear_lid"],
        stl_items["v5_head_faceplate"],
        stl_items["v5_prop_gat_black"],
    ]
    row2 = [
        stl_items["v5_wing_left_paddle_black"],
        stl_items["v5_wing_right_paddle_black"],
        stl_items["v5_prop_skate_left_frame"],
        stl_items["v5_prop_skate_right_frame"],
        stl_items["v5_left_foot_oval_tpu"],
        stl_items["v5_right_foot_oval_tpu"],
        stl_items["v5_torso_electronics_rack"],
        stl_items["v5_torso_battery_door"],
        stl_items["v5_prop_scroll_ivory"],
        stl_items["v5_tail_black_bar"],
    ]
    row3 = [
        stl_items["v5_left_shin_mech"],
        stl_items["v5_right_shin_mech"],
        stl_items["v5_left_thigh_mech"],
        stl_items["v5_right_thigh_mech"],
        stl_items["v5_left_ankle_clevis"],
        stl_items["v5_right_ankle_clevis"],
        stl_items["v5_neck_roll_bridge"],
        stl_items["v5_torso_neck_collar"],
        stl_items["v5_neck_pitch_clevis"],
        stl_items["v5_head_lens_barrel"],
        stl_items["v5_head_lens_inner_hood"],
        stl_items["v5_head_iris_blades"],
        stl_items["v5_head_lens_glass"],
        stl_items["v5_prop_gat_cord"],
        stl_items["v5_tail_sapphire_tip"],
        stl_items["v5_wing_left_sapphire_band"],
        stl_items["v5_wing_right_sapphire_band"],
        stl_items["v5_wing_left_hub"],
        stl_items["v5_wing_right_hub"],
    ]
    row4 = [
        # 12 off-the-shelf electronics / optics / power modules + remaining medium printed parts
        make_bought_flat("pi_zero_2wh_sbc", (65.0, 30.0, 11.5)),
        make_bought_flat("battery_2s_850mah", (55.0, 30.0, 15.5)),
        make_bought_flat("u2d2_usb_ttl", (48.0, 18.0, 14.6)),
        make_bought_flat("ubec_5v0_8a", (42.0, 22.0, 11.5)),
        make_bought_flat("x330_6port_hub", (38.0, 18.0, 10.0)),
        make_bought_flat("pn532_nfc", (38.0, 30.0, 4.0)),
        make_bought_flat("usb_speaker_mic", (28.0, 20.0, 11.0)),
        make_bought_flat("sk16_metal_iris", (26.0, 26.0, 4.8)),
        make_bought_flat("pi_cam3_af", (25.0, 24.0, 11.5)),
        make_bought_flat("bno085_qwiic_imu", (25.6, 22.7, 4.6)),
        make_bought_flat("vl53l8cx_8x8_tof", (23.0, 13.5, 3.5)),
        make_bought_flat("iris_micro_servo", (20.0, 8.5, 17.0)),
        stl_items["v5_prop_skate_left_wheel"],
        stl_items["v5_prop_skate_right_wheel"],
        stl_items["v5_head_aux_bezel"],
        stl_items["v5_head_aux_glass"],
        stl_items["v5_prop_scroll_band"],
    ]
    # Row 5: Iconic regimented line of all 18 ROBOTIS DYNAMIXEL XL330-M288-T servos tilted uniformly at 10° (Microduck homage!)
    row5 = [
        {
            "kind": "bought",
            "name": f"xl330_knoll_{i:02d}",
            "comp": "xl330_generic",
            "size_mm": (20.0, 34.0, 26.0),  # 26mm horn axis pointing UP (+Z) so horn faces camera!
            "yaw_rad": math.radians(10.0),
            "w_mm": 20.0 * math.cos(math.radians(10.0)) + 34.0 * math.sin(math.radians(10.0)),
            "h_mm": 20.0 * math.sin(math.radians(10.0)) + 34.0 * math.cos(math.radians(10.0)),
            "z_mm": 26.0,
        }
        for i in range(1, 19)
    ]
    # Row 6: All remaining small printed trims/yokes/levers/grips + 10x MR63ZZ bearings!
    row6 = [
        stl_items["v5_left_shin_screws_trim"],
        stl_items["v5_right_shin_screws_trim"],
        stl_items["v5_left_foot_screw_trim"],
        stl_items["v5_right_foot_screw_trim"],
        stl_items["v5_left_thigh_pivot_trim"],
        stl_items["v5_right_thigh_pivot_trim"],
        stl_items["v5_left_hip_yaw_yoke"],
        stl_items["v5_right_hip_yaw_yoke"],
        stl_items["v5_left_hip_roll_clevis"],
        stl_items["v5_right_hip_roll_clevis"],
        stl_items["v5_left_knee_brass_bushing"],
        stl_items["v5_right_knee_brass_bushing"],
        stl_items["v5_wing_left_grip_tpu"],
        stl_items["v5_wing_right_grip_tpu"],
        stl_items["v5_head_iris_lever"],
        stl_items["v5_head_lens_glint"],
        stl_items["v5_head_power_led"],
    ] + [
        {"kind": "bearing", "name": f"mr63zz_{k:02d}", "w_mm": 6.0, "h_mm": 6.0, "z_mm": 2.5}
        for k in range(1, 11)
    ]

    rows = [row1, row2, row3, row4, row5, row6]

    # Verify EVERY SINGLE ONE of the 58 printed STLs is included!
    placed_printed = {it["name"] for r in rows for it in r if it["kind"] == "printed"}
    missing = set(printed_by_name.keys()) - placed_printed
    assert not missing, f"Missing printed STLs in knolling: {missing}"
    assert len(placed_printed) == 58

    # Compute exact centered non-overlapping XY layout in mm
    gap_x = 12.5
    gap_y = 17.5
    row_widths: list[float] = []
    row_heights: list[float] = []
    for r in rows:
        w = sum(it["w_mm"] for it in r) + gap_x * (len(r) - 1)
        h = max(it["h_mm"] for it in r)
        row_widths.append(w)
        row_heights.append(h)

    total_w_mm = max(row_widths)
    total_h_mm = sum(row_heights) + gap_y * (len(rows) - 1)

    # Fit cleanly inside 2200x1250 with gallery margins (extra bottom room for 100 MM scale bar)
    usable_w_px = out_w - 190.0
    usable_h_px = out_h - 210.0
    px_per_mm = min(usable_w_px / total_w_mm, usable_h_px / total_h_mm)
    fovy_mm = out_h / px_per_mm  # exact orthographic height in mm!
    fovx_mm = out_w / px_per_mm

    # Place every item symmetrically centered horizontally, top-to-bottom (higher Y = top of image)
    y_cursor = total_h_mm * 0.5 + 14.0  # slight upward shift to balance bottom-right 100 MM scale bar
    placed_boxes: list[tuple[str, float, float, float, float]] = []
    body_xmls: list[str] = []
    mesh_assets: list[str] = []

    for r_idx, r in enumerate(rows):
        rh_mm = row_heights[r_idx]
        rw_mm = row_widths[r_idx]
        y_center = y_cursor - rh_mm * 0.5
        x_cursor = -rw_mm * 0.5
        for it in r:
            xc = x_cursor + it["w_mm"] * 0.5
            yc = y_center
            # Overlap check
            x0, x1 = xc - it["w_mm"] * 0.5, xc + it["w_mm"] * 0.5
            y0, y1 = yc - it["h_mm"] * 0.5, yc + it["h_mm"] * 0.5
            for oname, ox0, ox1, oy0, oy1 in placed_boxes:
                if (x0 < ox1 - 0.1) and (x1 > ox0 + 0.1) and (y0 < oy1 - 0.1) and (y1 > oy0 + 0.1):
                    raise RuntimeError(f"Knolling overlap: {it['name']} vs {oname}")
            placed_boxes.append((it["name"], x0, x1, y0, y1))

            if it["kind"] == "printed":
                nm = it["name"]
                mesh_assets.append(f'<mesh name="{nm}" file="{nm}.stl" scale="0.001 0.001 0.001"/>')
                qw, qx, qy, qz = it["quat"]
                cx_r, cy_r, cz_r = it["ctr_rot"]
                # Place bottom of mesh at z = 0 -> center at z = z_mm / 2
                zc = it["z_mm"] * 0.5
                px, py, pz = xc - cx_r, yc - cy_r, zc - cz_r
                body_xmls.append(
                    f'<geom name="k_{nm}" type="mesh" mesh="{nm}" '
                    f'pos="{px*0.001:.5f} {py*0.001:.5f} {pz*0.001:.5f}" '
                    f'quat="{qw:.6f} {qx:.6f} {qy:.6f} {qz:.6f}" '
                    f'rgba="{_fmt_rgba(it["rgba"])}" material="studio_satin"/>'
                )
            elif it["kind"] == "bought":
                zc = it["z_mm"] * 0.5
                inner = "\n      ".join(bought_detail_xml(it["comp"], it["size_mm"], monochrome=False))
                body_xmls.append(
                    f'<body name="kb_{it["name"]}" pos="{xc*0.001:.5f} {yc*0.001:.5f} {zc*0.001:.5f}" '
                    f'euler="0 0 {it["yaw_rad"]:.6f}">\n      {inner}\n    </body>'
                )
            elif it["kind"] == "bearing":
                zc = it["z_mm"] * 0.5
                inner = "\n      ".join(mr63zz_bearing_xml("z", monochrome=False))
                body_xmls.append(
                    f'<body name="kb_{it["name"]}" pos="{xc*0.001:.5f} {yc*0.001:.5f} {zc*0.001:.5f}">\n      {inner}\n    </body>'
                )
            x_cursor += it["w_mm"] + gap_x
        y_cursor -= (rh_mm + gap_y)

    xml = f"""<mujoco model="kkachi_knolling">
  <compiler angle="radian" meshdir="{STL_DIR}"/>
  <statistic extent="1.0"/>
  <visual>
    <global offwidth="{rw}" offheight="{rh}"/>
    <headlight ambient="0.22 0.22 0.21" diffuse="0.28 0.27 0.26" specular="0.10 0.10 0.10"/>
    <map znear="0.05" zfar="5.0"/>
  </visual>
  <asset>
    <material name="studio_satin" specular="0.18" shininess="0.30" reflectance="0.01"/>
    {"".join(mesh_assets)}
  </asset>
  <worldbody>
    <camera name="top" pos="0 0 1.2" xyaxes="1 0 0 0 1 0" mode="fixed" projection="orthographic" fovy="{fovy_mm*0.001:.6f}"/>
    <light name="key" pos="-0.70 0.75 1.35" dir="0.38 -0.40 -0.83" diffuse="0.50 0.49 0.47" specular="0.14 0.14 0.15" castshadow="false"/>
    <light name="fill" pos="0.75 -0.55 1.15" dir="-0.45 0.35 -0.82" diffuse="0.22 0.23 0.25" specular="0.05 0.05 0.06" castshadow="false"/>
    <light name="rim" pos="0.0 0.90 0.65" dir="0.0 -0.75 -0.66" diffuse="0.14 0.14 0.16" specular="0.08 0.08 0.08" castshadow="false"/>
    {"".join(body_xmls)}
  </worldbody>
</mujoco>"""

    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    renderer = mujoco.Renderer(model, height=rh, width=rw)
    renderer.update_scene(data, camera="top")
    rgb = renderer.render()
    renderer.enable_depth_rendering()
    dep = renderer.render()
    renderer.disable_depth_rendering()
    renderer.enable_segmentation_rendering()
    seg = renderer.render()
    renderer.close()

    fg = seg[:, :, 0] >= 0

    # Subtle depth-based screen-space ambient occlusion to sculpt pockets & curved domes
    dep_fg = np.where(fg, dep, 1.2)
    dep_blur = gaussian_filter(dep_fg, sigma=5.0)
    # In top-down view, deeper cavities have larger depth than local average -> darken gently
    cavity = np.clip((dep_fg - dep_blur) * 18.0, 0.0, 0.28) * fg
    rgb_f = rgb.astype(np.float32) * (1.0 - cavity[:, :, None])

    # Build clean dual-layer soft studio drop shadow onto exact #F6F5F0 warm paper
    alpha_f = fg.astype(np.float32)
    # Tight contact shadow (+2px, +4px at 2x)
    sh_tight = np.roll(np.roll(alpha_f, 4, axis=0), 2, axis=1)
    sh_tight = gaussian_filter(sh_tight, sigma=4.0) * 0.20
    # Soft key-light directional shadow (+14px down, +10px right at 2x)
    sh_soft = np.roll(np.roll(alpha_f, 15, axis=0), 11, axis=1)
    sh_soft = gaussian_filter(sh_soft, sigma=14.0) * 0.22
    shadow = np.clip(sh_tight + sh_soft, 0.0, 0.36) * (1.0 - alpha_f)

    # Composite onto exact #F6F5F0 warm paper
    paper = np.zeros((rh, rw, 3), dtype=np.float32)
    paper[:, :, 0] = PAPER_RGB[0]
    paper[:, :, 1] = PAPER_RGB[1]
    paper[:, :, 2] = PAPER_RGB[2]
    shadow_tint = np.array([120.0, 117.0, 110.0], dtype=np.float32)
    bg = paper * (1.0 - shadow[:, :, None]) + shadow_tint[None, None, :] * shadow[:, :, None]

    # Subtle crisp edge anti-aliasing via 2x Lanczos downsampling
    comp = np.where(fg[:, :, None], np.clip(rgb_f, 0, 255), bg).astype(np.uint8)
    img = Image.fromarray(comp, mode="RGB").resize((out_w, out_h), Image.Resampling.LANCZOS)

    # Crisp bottom-right `100 MM` physical scale bar (exact 100.0 * px_per_mm pixels!)
    draw = ImageDraw.Draw(img)
    bar_px = round(100.0 * px_per_mm)
    right_margin = int(round((out_w - total_w_mm * px_per_mm) * 0.5))
    right_margin = max(84, min(140, right_margin))
    bar_x2 = out_w - right_margin
    bar_x1 = bar_x2 - bar_px
    bar_y = out_h - 68
    tick_h = 7
    line_col = (115, 112, 105)
    draw.line([(bar_x1, bar_y), (bar_x2, bar_y)], fill=line_col, width=2)
    draw.line([(bar_x1, bar_y - tick_h), (bar_x1, bar_y)], fill=line_col, width=2)
    draw.line([(bar_x2, bar_y - tick_h), (bar_x2, bar_y)], fill=line_col, width=2)

    font = load_mono_font(16)
    label_scale = "100 MM"
    tb = draw.textbbox((0, 0), label_scale, font=font)
    lw, lh = tb[2] - tb[0], tb[3] - tb[1]
    draw.text((bar_x1 - lw - 16, bar_y - lh // 2 - 4), label_scale, fill=SUBTLE_INK_RGB, font=font)

    # Subtle bottom-left technical count caption matching editorial monograph tone
    caption_left = "58 PRINTED STLS · 18 XL330-M288-T · 12 MODULES · 10 MR63ZZ — TRUE 1:1 ORTHOGRAPHIC SCALE"
    draw.text((right_margin, bar_y - lh // 2 - 4), caption_left, fill=(138, 135, 128), font=load_mono_font(14))

    ASSETS_DIR.mkdir(parents=True, exist_ok=True)
    out_path = ASSETS_DIR / "knolling_parts.png"
    img.save(out_path, optimize=True)
    print(f"[Knolling Parts] Saved {out_path} ({out_w}x{out_h}, px_per_mm={px_per_mm:.3f}, 100mm={bar_px}px, {time.time()-t0:.1f}s)")
    return out_path


# ======================================================================================
# 6. True-to-Scale Fasteners & Hardware Knolling (`knolling_fasteners.png`, 2200x420 px)
# ======================================================================================

def _draw_screw_2x(
    canvas: np.ndarray,
    cx: float,
    y_top: float,
    length_mm: float,
    ppm: float,
    finish: str,
) -> None:
    """
    Renders a realistic orthographic side-view M2 button/pan-head screw at high resolution
    with metallic cylindrical shading, helical thread grooves, chamfered head, and soft drop shadow.
    """
    h_img, w_img, _ = canvas.shape
    head_w = 3.6 * ppm
    head_h = 1.45 * ppm
    shaft_w = 2.0 * ppm
    shaft_h = length_mm * ppm

    # Palette (metallic satin silver vs black oxide)
    if finish == "silver":
        c_dark = np.array([108, 112, 118], dtype=np.float32)
        c_mid = np.array([178, 182, 188], dtype=np.float32)
        c_hi = np.array([232, 235, 240], dtype=np.float32)
    else:
        c_dark = np.array([24, 25, 28], dtype=np.float32)
        c_mid = np.array([56, 58, 64], dtype=np.float32)
        c_hi = np.array([108, 112, 122], dtype=np.float32)

    def paint_rect(x0: float, y0: float, x1: float, y1: float, threaded: bool = False, domed: bool = False) -> None:
        ix0 = max(0, int(math.floor(x0)))
        ix1 = min(w_img, int(math.ceil(x1)))
        iy0 = max(0, int(math.floor(y0)))
        iy1 = min(h_img, int(math.ceil(y1)))
        if ix1 <= ix0 or iy1 <= iy0:
            return
        xs = np.arange(ix0, ix1, dtype=np.float32) + 0.5
        ys = np.arange(iy0, iy1, dtype=np.float32) + 0.5
        u = (xs - 0.5 * (x0 + x1)) / max(0.5 * (x1 - x0), 1.0)  # -1..+1 across cylinder
        v = (ys - y0) / max(y1 - y0, 1.0)  # 0..1 top to bottom

        # Cylindrical studio specular lighting (key light from left u = -0.35)
        u_grid, v_grid = np.broadcast_arrays(np.clip(u[None, :], -1.0, 1.0), np.clip(v[:, None], 0.0, 1.0))
        nz = np.sqrt(np.clip(1.0 - u_grid * u_grid, 0.05, 1.0))
        spec = np.exp(-((u_grid + 0.34) / 0.30) ** 2)
        shade = np.clip(0.32 + 0.58 * nz + 0.36 * spec, 0.0, 1.25)

        if domed:
            top_round = np.clip(1.0 - np.maximum(0.0, 0.32 - v_grid) * 0.8 * (u_grid ** 2), 0.0, 1.0)
            shade = shade * (0.75 + 0.25 * (1.0 - v_grid))
            mask = (np.abs(u_grid) <= (0.82 + 0.18 * np.sqrt(np.clip(v_grid * 3.0, 0.0, 1.0)))) & (top_round > 0.1)
        else:
            mask = np.abs(u_grid) <= 1.0

        if threaded:
            pitch_px = 0.42 * ppm
            phase = 2.0 * math.pi * ((ys[:, None] - y0) / max(pitch_px, 1.5) + 0.12 * u_grid)
            thread_mod = 0.84 + 0.16 * np.sin(phase)
            shade = shade * thread_mod

        # Map shade to RGB
        t_low = np.clip(shade / 0.72, 0.0, 1.0)[:, :, None]
        t_hi = np.clip((shade - 0.72) / 0.45, 0.0, 1.0)[:, :, None]
        col = c_dark * (1.0 - t_low) + c_mid * t_low
        col = col * (1.0 - t_hi) + c_hi * t_hi

        # Subtle outline darkening at silhouette edges
        edge = np.clip((np.abs(u_grid) - 0.80) / 0.20, 0.0, 1.0)[:, :, None]
        col = col * (1.0 - 0.28 * edge)

        sub = canvas[iy0:iy1, ix0:ix1]
        canvas[iy0:iy1, ix0:ix1] = np.where(mask[:, :, None], col, sub)

    # Head + threaded shaft
    paint_rect(cx - head_w * 0.5, y_top, cx + head_w * 0.5, y_top + head_h, threaded=False, domed=True)
    paint_rect(cx - shaft_w * 0.5, y_top + head_h - 0.5, cx + shaft_w * 0.5, y_top + head_h + shaft_h, threaded=True, domed=False)


def _draw_hex_nut_2x(canvas: np.ndarray, cx: float, cy: float, ppm: float) -> None:
    """Renders a crisp top-down stainless M2 hex nut (4.0mm across flats, Ø2.0mm threaded bore)."""
    h_img, w_img, _ = canvas.shape
    af = 4.0 * ppm
    r_in = af * 0.5
    r_out = r_in / math.cos(math.pi / 6.0)
    r_bore = 1.0 * ppm
    pad = int(math.ceil(r_out + 2))
    ix0, ix1 = max(0, int(cx - pad)), min(w_img, int(cx + pad + 1))
    iy0, iy1 = max(0, int(cy - pad)), min(h_img, int(cy + pad + 1))
    xs = (np.arange(ix0, ix1, dtype=np.float32) + 0.5 - cx)[None, :]
    ys = (np.arange(iy0, iy1, dtype=np.float32) + 0.5 - cy)[:, None]
    r = np.hypot(xs, ys)
    # Regular hexagon distance (flat top/bottom)
    ax, ay = np.abs(xs), np.abs(ys)
    hex_d = np.maximum(ay, ax * 0.8660254 + ay * 0.5)
    mask = (hex_d <= r_in) & (r >= r_bore)

    # Chamfered metallic silver shading
    lum = 192.0 - 28.0 * (xs + ys) / max(r_out, 1.0)
    chamfer = np.clip((r - r_in * 0.82) / max(r_out - r_in * 0.82, 1.0), 0.0, 1.0)
    lum -= 35.0 * chamfer
    # Inner bore shadow ring
    inner_ring = np.exp(-((r - r_bore * 1.18) / (0.28 * ppm)) ** 2)
    lum -= 52.0 * inner_ring
    lum = np.clip(lum, 55, 238)
    col = np.stack([lum * 0.99, lum * 1.0, lum * 1.02], axis=-1)
    canvas[iy0:iy1, ix0:ix1] = np.where(mask[:, :, None], col, canvas[iy0:iy1, ix0:ix1])


def _draw_bearing_2x(canvas: np.ndarray, cx: float, cy: float, ppm: float) -> None:
    """Renders a top-down MR63ZZ double-shielded chrome ball bearing (Ø6.0mm OD, Ø3.0mm ID)."""
    h_img, w_img, _ = canvas.shape
    r_od = 3.0 * ppm
    r_sh_out = 2.45 * ppm
    r_sh_in = 1.90 * ppm
    r_id = 1.50 * ppm
    pad = int(math.ceil(r_od + 2))
    ix0, ix1 = max(0, int(cx - pad)), min(w_img, int(cx + pad + 1))
    iy0, iy1 = max(0, int(cy - pad)), min(h_img, int(cy + pad + 1))
    xs = (np.arange(ix0, ix1, dtype=np.float32) + 0.5 - cx)[None, :]
    ys = (np.arange(iy0, iy1, dtype=np.float32) + 0.5 - cy)[:, None]
    r = np.hypot(xs, ys)
    ang = np.arctan2(ys, xs)
    mask = (r <= r_od) & (r >= r_id)

    # Anisotropic brushed chrome reflection
    aniso = 22.0 * np.cos(2.0 * (ang + 0.6)) - 18.0 * (xs + ys) / max(r_od, 1.0)
    lum = np.full_like(r, 198.0) + aniso
    # Recessed dark metal shield ring between races
    shield = (r < r_sh_out) & (r > r_sh_in)
    lum = np.where(shield, 126.0 + 0.6 * aniso, lum)
    # Crisp groove seams
    groove = (np.abs(r - r_sh_out) < 0.20 * ppm) | (np.abs(r - r_sh_in) < 0.18 * ppm) | (r > r_od - 0.16 * ppm)
    lum = np.where(groove, 58.0, lum)
    lum = np.clip(lum, 45, 245)
    col = np.stack([lum * 0.98, lum * 1.0, lum * 1.03], axis=-1)
    canvas[iy0:iy1, ix0:ix1] = np.where(mask[:, :, None], col, canvas[iy0:iy1, ix0:ix1])


def _draw_magnet_2x(canvas: np.ndarray, cx: float, cy: float, ppm: float) -> None:
    """Renders a top-down Ø6.0×2.0 mm nickel-plated N52 neodymium disc magnet."""
    h_img, w_img, _ = canvas.shape
    r_od = 3.0 * ppm
    pad = int(math.ceil(r_od + 2))
    ix0, ix1 = max(0, int(cx - pad)), min(w_img, int(cx + pad + 1))
    iy0, iy1 = max(0, int(cy - pad)), min(h_img, int(cy + pad + 1))
    xs = (np.arange(ix0, ix1, dtype=np.float32) + 0.5 - cx)[None, :]
    ys = (np.arange(iy0, iy1, dtype=np.float32) + 0.5 - cy)[:, None]
    r = np.hypot(xs, ys)
    mask = r <= r_od

    # Smooth mirror-nickel gradient + crisp bevel edge
    lum = 212.0 - 26.0 * (xs * 0.8 + ys * 0.9) / max(r_od, 1.0)
    bevel = (r > r_od * 0.84)
    lum = np.where(bevel, lum - 36.0, lum)
    rim = (r > r_od * 0.94)
    lum = np.where(rim, 84.0, lum)
    lum = np.clip(lum, 65, 248)
    col = np.stack([lum * 1.01, lum * 1.0, lum * 0.97], axis=-1)
    canvas[iy0:iy1, ix0:ix1] = np.where(mask[:, :, None], col, canvas[iy0:iy1, ix0:ix1])


def render_knolling_fasteners() -> pathlib.Path:
    """
    Renders true-to-scale orthographic fastener & hardware flat-lay (2200x420 px, #F6F5F0)
    grouped symmetrically in Microduck pyramid rows with exact 10 MM physical scale bar.
    """
    t0 = time.time()
    out_w, out_h = 2200, 420
    ss = 2
    rw, rh = out_w * ss, out_h * ss
    ppm_1x = 4.2  # 10 MM = exact 42 px!
    ppm = ppm_1x * ss

    # Hardware canvas initialized to sentinel (-1) to compute exact drop shadow mask cleanly!
    canvas = np.full((rh, rw, 3), -1.0, dtype=np.float32)

    # Row specs: each row is a list of groups -> (type, count, param, finish)
    # Total = 8 M2x16 + 20 M2x12 + 36 M2x8 + 48 M2x6 = 112 M2 screws + 32 M2 nuts + 10 MR63ZZ + 20 N52 = 174 pcs
    rows_spec = [
        # Row 1 (top narrow crown): 8x M2x16 stainless (skate axles & long bolts)
        [("screw", 4, 16.0, "silver"), ("screw", 4, 16.0, "silver")],
        # Row 2: 20x M2x12 black oxide + 20x M2x8 black oxide
        [("screw", 10, 12.0, "black"), ("screw", 10, 12.0, "black"), ("screw", 16, 8.0, "black")],
        # Row 3 (widest middle): 20x M2x8 black oxide + 48x M2x6 satin silver
        [("screw", 20, 8.0, "black"), ("screw", 24, 6.0, "silver"), ("screw", 24, 6.0, "silver")],
        # Row 4: 32x M2 Hex Nuts (4.0mm AF) + 10x MR63ZZ Bearings (Ø6mm) + 20x N52 Magnets (Ø6mm)
        [("nut", 16, 4.0, "silver"), ("nut", 16, 4.0, "silver"), ("bearing", 10, 6.0, "chrome"), ("magnet", 20, 6.0, "nickel")],
    ]

    item_pitch_mm = {"screw": 4.9, "nut": 5.6, "bearing": 7.8, "magnet": 7.8}
    group_gap_mm = 7.5
    row_heights_mm = [17.5, 13.5, 9.5, 6.4]
    row_gap_mm = 8.2

    total_h_mm = sum(row_heights_mm) + row_gap_mm * (len(rows_spec) - 1)
    y_start_px = (rh - total_h_mm * ppm) * 0.5 - 22.0 * ss

    y_cur = y_start_px
    for r_idx, groups in enumerate(rows_spec):
        # Compute exact row width in mm
        w_mm = 0.0
        for g_i, (kind, cnt, param, fin) in enumerate(groups):
            pitch = item_pitch_mm[kind]
            w_mm += cnt * pitch
            if g_i < len(groups) - 1:
                w_mm += group_gap_mm
        x_cur = (rw - w_mm * ppm) * 0.5
        rh_px = row_heights_mm[r_idx] * ppm
        for g_i, (kind, cnt, param, fin) in enumerate(groups):
            pitch_px = item_pitch_mm[kind] * ppm
            for k in range(cnt):
                cx = x_cur + (k + 0.5) * pitch_px
                if kind == "screw":
                    # Top-align screw heads cleanly along the row!
                    _draw_screw_2x(canvas, cx, y_cur, param, ppm, fin)
                elif kind == "nut":
                    _draw_hex_nut_2x(canvas, cx, y_cur + rh_px * 0.5, ppm)
                elif kind == "bearing":
                    _draw_bearing_2x(canvas, cx, y_cur + rh_px * 0.5, ppm)
                elif kind == "magnet":
                    _draw_magnet_2x(canvas, cx, y_cur + rh_px * 0.5, ppm)
            x_cur += cnt * pitch_px + group_gap_mm * ppm
        y_cur += rh_px + row_gap_mm * ppm

    fg = canvas[:, :, 0] >= 0.0
    alpha_f = fg.astype(np.float32)
    sh = np.roll(np.roll(alpha_f, 5, axis=0), 3, axis=1)
    sh = gaussian_filter(sh, sigma=4.5) * 0.24 * (1.0 - alpha_f)

    paper = np.zeros((rh, rw, 3), dtype=np.float32)
    paper[:, :, 0], paper[:, :, 1], paper[:, :, 2] = PAPER_RGB
    shadow_tint = np.array([124.0, 121.0, 114.0], dtype=np.float32)
    bg = paper * (1.0 - sh[:, :, None]) + shadow_tint[None, None, :] * sh[:, :, None]
    comp = np.where(fg[:, :, None], np.clip(canvas, 0, 255), bg).astype(np.uint8)
    img = Image.fromarray(comp, mode="RGB").resize((out_w, out_h), Image.Resampling.LANCZOS)

    # Crisp bottom-right `10 MM` physical scale bar & hardware breakdown caption
    draw = ImageDraw.Draw(img)
    bar_px = round(10.0 * ppm_1x)  # exact 42 px!
    bar_x2 = out_w - 420
    bar_x1 = bar_x2 - bar_px
    bar_y = out_h - 40
    tick_h = 6
    line_col = (115, 112, 105)
    draw.line([(bar_x1, bar_y), (bar_x2, bar_y)], fill=line_col, width=2)
    draw.line([(bar_x1, bar_y - tick_h), (bar_x1, bar_y)], fill=line_col, width=2)
    draw.line([(bar_x2, bar_y - tick_h), (bar_x2, bar_y)], fill=line_col, width=2)

    font = load_mono_font(15)
    cap_txt = "112 M2 SCREWS · 32 M2 NUTS · 10 MR63ZZ · 20 N52 MAGNETS (174 PCS)    10 MM"
    tb = draw.textbbox((0, 0), cap_txt, font=font)
    lw, lh = tb[2] - tb[0], tb[3] - tb[1]
    draw.text((bar_x1 - lw - 14, bar_y - lh // 2 - 4), cap_txt, fill=SUBTLE_INK_RGB, font=font)

    out_path = ASSETS_DIR / "knolling_fasteners.png"
    img.save(out_path, optimize=True)
    print(f"[Knolling Fasteners] Saved {out_path} ({out_w}x{out_h}, ppm={ppm_1x}, 10mm={bar_px}px, {time.time()-t0:.1f}s)")
    return out_path


# ======================================================================================
# 7. 30 Monochrome Isometric Technical CAD Step Renders (`step_01.png` .. `step_30.png`)
# ======================================================================================

class IsometricCADRenderer:
    """
    Renders clean monochrome technical-manual isometric CAD illustrations (900x640 RGBA)
    directly from `stl_print_mm/*.stl` & datasheet-detailed bought assemblies via
    2x-supersampled MuJoCo orthographic depth/normal/segmentation ink edge extraction,
    plus exact 3D-projected dashed alignment lines and crisp numbered callouts.
    """

    def __init__(self, manifest: dict[str, Any]) -> None:
        self.manifest = manifest
        self.printed_map = {p["name"]: p for p in manifest["printed_parts"]}
        self.bought_map = {b["name"]: b for b in manifest["bought_parts"]}
        self.bought_objs = {b.name: b for b in build_v5_bought_components(P5)}
        self.font_badge = load_mono_font(20)  # rendered at 2x (becomes crisp 10px at 1x)
        self.font_tag = load_mono_font(18)

    def _camera_basis(self, az_deg: float, el_deg: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Returns (view_dir_from_target, right, up) unit vectors for orthographic isometric camera."""
        az = math.radians(az_deg)
        el = math.radians(el_deg)
        # Camera offset direction from lookat target
        view_vec = np.array([
            math.cos(el) * math.cos(az),
            math.cos(el) * math.sin(az),
            math.sin(el),
        ], dtype=float)
        view_vec /= np.linalg.norm(view_vec)
        world_up = np.array([0.0, 0.0, 1.0], dtype=float)
        # Forward looks toward target = -view_vec
        fwd = -view_vec
        right = np.cross(fwd, world_up)
        if np.linalg.norm(right) < 1e-6:
            right = np.array([1.0, 0.0, 0.0])
        right /= np.linalg.norm(right)
        up = np.cross(right, fwd)
        up /= np.linalg.norm(up)
        return view_vec, right, up

    def render_step_scene(
        self,
        out_path: pathlib.Path,
        parts: list[dict[str, Any]],
        dash_lines: list[tuple[np.ndarray, np.ndarray]] | None = None,
        callouts: list[tuple[np.ndarray, str]] | None = None,
        az_deg: float = -38.0,
        el_deg: float = 28.0,
        pad_ratio: float = 0.16,
        custom_cable_paths: list[list[np.ndarray]] | None = None,
    ) -> None:
        """
        `parts` list of dicts:
          - kind: "printed" | "bought" | "bearing" | "bench_xl330" | "bench_bought" | "screw_pin"
          - name: STL or bought name
          - offset_mm: [dx, dy, dz] world explosion offset (defaults [0,0,0])
          - pos_mm: explicit world pos for bench/bearing items
          - new: bool (True -> subtle cool slate/sapphire highlight for incoming part in this step!)
          - dark: bool (True -> darker monochrome tone for contrast, e.g., rubber/servo/lens)
          - axis: for bearing ("x"|"y"|"z")
        """
        out_w, out_h = 900, 640
        ss = 2
        rw, rh = out_w * ss, out_h * ss
        view_vec, right, up = self._camera_basis(az_deg, el_deg)

        # Build XML + collect exact 3D bounding points for auto-framing
        mesh_names: set[str] = set()
        body_xmls: list[str] = []
        pts_3d: list[np.ndarray] = []

        for idx, item in enumerate(parts):
            kind = item["kind"]
            is_new = bool(item.get("new", False))
            is_dark = bool(item.get("dark", False))
            off = np.array(item.get("offset_mm", [0.0, 0.0, 0.0]), dtype=float)

            if kind == "printed":
                nm = item["name"]
                pm = self.printed_map[nm]
                mesh_names.add(nm)
                orig = np.array(pm["origin_mm"], dtype=float) + off
                # Monochrome clay tone: clean light warm-grey for existing, crisp slate-blue-grey for newly added!
                if is_new:
                    rgba = (0.70, 0.77, 0.87, 1.0) if not is_dark else (0.52, 0.60, 0.72, 1.0)
                else:
                    rgba = (0.88, 0.87, 0.85, 1.0) if not is_dark else (0.72, 0.72, 0.71, 1.0)
                body_xmls.append(
                    f'<geom name="p_{idx}_{nm}" type="mesh" mesh="{nm}" '
                    f'pos="{orig[0]*0.001:.5f} {orig[1]*0.001:.5f} {orig[2]*0.001:.5f}" '
                    f'rgba="{_fmt_rgba(rgba)}" material="matte_clay"/>'
                )
                wlo = np.array(pm["world_bounds_mm"][0]) + off
                whi = np.array(pm["world_bounds_mm"][1]) + off
                for x in (wlo[0], whi[0]):
                    for y in (wlo[1], whi[1]):
                        for z in (wlo[2], whi[2]):
                            pts_3d.append(np.array([x, y, z]))

            elif kind == "bought":
                nm = item["name"]
                bo = self.bought_objs[nm]
                ctr = np.array([bo.cx, bo.cy, bo.cz], dtype=float) + off
                tilt_rad = math.radians(bo.tilt_y_deg)
                inner = "\n      ".join(
                    bought_detail_xml(nm, (bo.sx, bo.sy, bo.sz), monochrome=True, highlight=is_new)
                )
                body_xmls.append(
                    f'<body name="b_{idx}_{nm}" pos="{ctr[0]*0.001:.5f} {ctr[1]*0.001:.5f} {ctr[2]*0.001:.5f}" '
                    f'euler="0 {tilt_rad:.6f} 0">\n      {inner}\n    </body>'
                )
                for c_pt in bo.corners(0.0):
                    pts_3d.append(np.array(c_pt) + off)

            elif kind == "bench_bought":
                nm = item["name"]
                ctr = np.array(item["pos_mm"], dtype=float) + off
                sz = tuple(item["size_mm"])
                yaw = math.radians(float(item.get("yaw_deg", 0.0)))
                inner = "\n      ".join(bought_detail_xml(nm, sz, monochrome=True, highlight=is_new))
                body_xmls.append(
                    f'<body name="bb_{idx}_{nm}" pos="{ctr[0]*0.001:.5f} {ctr[1]*0.001:.5f} {ctr[2]*0.001:.5f}" '
                    f'euler="0 0 {yaw:.6f}">\n      {inner}\n    </body>'
                )
                hx, hy, hz = sz[0] * 0.5, sz[1] * 0.5, sz[2] * 0.5
                for dx in (-hx, hx):
                    for dy in (-hy, hy):
                        for dz in (-hz, hz):
                            pts_3d.append(ctr + np.array([dx, dy, dz]))

            elif kind == "bearing":
                ctr = np.array(item["pos_mm"], dtype=float) + off
                ax = item.get("axis", "y")
                inner = "\n      ".join(mr63zz_bearing_xml(ax, monochrome=True, highlight=is_new))
                body_xmls.append(
                    f'<body name="br_{idx}" pos="{ctr[0]*0.001:.5f} {ctr[1]*0.001:.5f} {ctr[2]*0.001:.5f}">\n      {inner}\n    </body>'
                )
                for dx in (-3.2, 3.2):
                    for dy in (-3.2, 3.2):
                        for dz in (-3.2, 3.2):
                            pts_3d.append(ctr + np.array([dx, dy, dz]))

            elif kind == "hex_nut":
                ctr = np.array(item["pos_mm"], dtype=float) + off
                ax = item.get("axis", "z")
                eul = (0.0, 0.0, 0.0)
                if ax == "x":
                    eul = (0.0, math.pi * 0.5, 0.0)
                elif ax == "y":
                    eul = (math.pi * 0.5, 0.0, 0.0)
                col = (0.56, 0.66, 0.80, 1.0) if is_new else (0.72, 0.72, 0.70, 1.0)
                body_xmls.append(
                    f'<body name="nut_{idx}" pos="{ctr[0]*0.001:.5f} {ctr[1]*0.001:.5f} {ctr[2]*0.001:.5f}">'
                    f'{_cyl((0, 0, 0), 2.3, 1.8, col, euler=eul)}'
                    f'{_cyl((0, 0, 0), 1.0, 1.9, (0.32, 0.32, 0.32, 1.0), euler=eul)}</body>'
                )
                pts_3d.append(ctr + np.array([2.5, 2.5, 2.5]))
                pts_3d.append(ctr - np.array([2.5, 2.5, 2.5]))

            elif kind == "magnet":
                ctr = np.array(item["pos_mm"], dtype=float) + off
                ax = item.get("axis", "z")
                eul = (0.0, 0.0, 0.0)
                if ax == "x":
                    eul = (0.0, math.pi * 0.5, 0.0)
                elif ax == "y":
                    eul = (math.pi * 0.5, 0.0, 0.0)
                col = (0.62, 0.72, 0.86, 1.0) if is_new else (0.78, 0.78, 0.77, 1.0)
                body_xmls.append(
                    f'<body name="mag_{idx}" pos="{ctr[0]*0.001:.5f} {ctr[1]*0.001:.5f} {ctr[2]*0.001:.5f}">'
                    f'{_cyl((0, 0, 0), 3.0, 2.0, col, euler=eul)}</body>'
                )
                pts_3d.append(ctr + np.array([3.2, 3.2, 2.0]))
                pts_3d.append(ctr - np.array([3.2, 3.2, 2.0]))

        # Include callout & dash line points in framing so nothing clips
        if dash_lines:
            for p0, p1 in dash_lines:
                pts_3d.append(np.asarray(p0, dtype=float))
                pts_3d.append(np.asarray(p1, dtype=float))
        if callouts:
            for pt, _ in callouts:
                pts_3d.append(np.asarray(pt, dtype=float))

        pts_arr = np.array(pts_3d, dtype=float)
        # Project all 3D points onto (right, up) plane to get exact orthographic bounding box
        u_vals = pts_arr @ right
        v_vals = pts_arr @ up
        w_vals = pts_arr @ view_vec
        u_mid = 0.5 * (u_vals.min() + u_vals.max())
        v_mid = 0.5 * (v_vals.min() + v_vals.max())
        w_mid = 0.5 * (w_vals.min() + w_vals.max())
        span_u = max(u_vals.max() - u_vals.min(), 25.0)
        span_v = max(v_vals.max() - v_vals.min(), 25.0)

        target_mm = u_mid * right + v_mid * up + w_mid * view_vec
        cam_dist_mm = max(650.0, (w_vals.max() - w_vals.min()) * 2.5 + 350.0)
        cam_pos_mm = target_mm + view_vec * cam_dist_mm

        aspect = out_w / out_h
        fovy_mm = max(span_v / (1.0 - 2.0 * pad_ratio), (span_u / aspect) / (1.0 - 2.0 * pad_ratio))

        mesh_assets = [f'<mesh name="{nm}" file="{nm}.stl" scale="0.001 0.001 0.001"/>' for nm in sorted(mesh_names)]
        # Camera lights positioned in camera frame so every view angle gets crisp technical drafting shading
        key_pos = (target_mm + (-0.55 * right + 0.72 * up + 0.85 * view_vec) * 900.0) * 0.001
        key_dir = target_mm * 0.001 - key_pos
        key_dir /= np.linalg.norm(key_dir)
        fill_pos = (target_mm + (0.75 * right - 0.35 * up + 0.65 * view_vec) * 900.0) * 0.001
        fill_dir = target_mm * 0.001 - fill_pos
        fill_dir /= np.linalg.norm(fill_dir)

        xml = f"""<mujoco model="kkachi_step">
  <compiler angle="radian" meshdir="{STL_DIR}"/>
  <statistic extent="1.0"/>
  <visual>
    <global offwidth="{rw}" offheight="{rh}"/>
    <headlight ambient="0.26 0.26 0.26" diffuse="0.34 0.34 0.34" specular="0.03 0.03 0.03"/>
    <map znear="0.05" zfar="5.0"/>
  </visual>
  <asset>
    <material name="matte_clay" specular="0.04" shininess="0.08" reflectance="0.0"/>
    {"".join(mesh_assets)}
  </asset>
  <worldbody>
    <camera name="iso"
            pos="{cam_pos_mm[0]*0.001:.5f} {cam_pos_mm[1]*0.001:.5f} {cam_pos_mm[2]*0.001:.5f}"
            xyaxes="{right[0]:.6f} {right[1]:.6f} {right[2]:.6f} {up[0]:.6f} {up[1]:.6f} {up[2]:.6f}"
            mode="fixed" projection="orthographic" fovy="{fovy_mm*0.001:.6f}"/>
    <light name="key" pos="{key_pos[0]:.4f} {key_pos[1]:.4f} {key_pos[2]:.4f}"
           dir="{key_dir[0]:.4f} {key_dir[1]:.4f} {key_dir[2]:.4f}"
           diffuse="0.48 0.48 0.47" specular="0.03 0.03 0.03" castshadow="false"/>
    <light name="fill" pos="{fill_pos[0]:.4f} {fill_pos[1]:.4f} {fill_pos[2]:.4f}"
           dir="{fill_dir[0]:.4f} {fill_dir[1]:.4f} {fill_dir[2]:.4f}"
           diffuse="0.22 0.22 0.24" specular="0.02 0.02 0.02" castshadow="false"/>
    {"".join(body_xmls)}
  </worldbody>
</mujoco>"""

        model = mujoco.MjModel.from_xml_string(xml)
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        renderer = mujoco.Renderer(model, height=rh, width=rw)
        renderer.update_scene(data, camera="iso")
        rgb = renderer.render()
        renderer.enable_depth_rendering()
        dep = renderer.render()
        renderer.disable_depth_rendering()
        renderer.enable_segmentation_rendering()
        seg = renderer.render()
        renderer.close()

        # --- Technical CAD Ink Edge Extraction (Silhouette + Part Seam + Normal Crease) ---
        seg_id = seg[:, :, 0]
        fg = seg_id >= 0

        # 1. Outer silhouette edge
        fg_pad = np.pad(fg, 1, mode="constant", constant_values=False)
        sil_edge = fg & (
            (~fg_pad[:-2, 1:-1]) | (~fg_pad[2:, 1:-1]) | (~fg_pad[1:-1, :-2]) | (~fg_pad[1:-1, 2:])
        )

        # 2. Part-to-part segmentation seam edge
        s_pad = np.pad(seg_id, 1, mode="edge")
        seam_edge = fg & (
            (seg_id != s_pad[:-2, 1:-1]) | (seg_id != s_pad[2:, 1:-1]) |
            (seg_id != s_pad[1:-1, :-2]) | (seg_id != s_pad[1:-1, 2:])
        )

        # 3. Depth-jump occlusion edge (within same part, e.g. overlapping clevis ears)
        px_mm = fovy_mm / rh
        z_mm = dep * 1000.0
        z_pad = np.pad(z_mm, 1, mode="edge")
        dz_max = np.maximum.reduce([
            np.abs(z_mm - z_pad[:-2, 1:-1]),
            np.abs(z_mm - z_pad[2:, 1:-1]),
            np.abs(z_mm - z_pad[1:-1, :-2]),
            np.abs(z_mm - z_pad[1:-1, 2:]),
        ])
        depth_jump = fg & (dz_max > max(1.3, px_mm * 3.8))

        # 4. Surface-normal crease edge (chamfers, pockets, holes, fillets!)
        # Metric gradient in mm/mm: since orthographic pixel size is px_mm, dz/dx_mm = (z[x+1]-z[x-1]) / (2*px_mm)
        gx = (z_pad[1:-1, 2:] - z_pad[1:-1, :-2]) / (2.0 * px_mm)
        gy = (z_pad[2:, 1:-1] - z_pad[:-2, 1:-1]) / (2.0 * px_mm)
        # Mask out gradients across jumps/seams before computing normal dot products
        invalid = (~fg) | depth_jump | seam_edge
        gx = np.where(invalid, 0.0, gx)
        gy = np.where(invalid, 0.0, gy)
        norm_len = np.sqrt(gx * gx + gy * gy + 1.0)
        nx = -gx / norm_len
        ny = -gy / norm_len
        nz = 1.0 / norm_len

        # Compare adjacent normals (distance 2 px at 2x ss = clean bevel crease detection)
        nx_r = np.roll(nx, -2, axis=1)
        ny_r = np.roll(ny, -2, axis=1)
        nz_r = np.roll(nz, -2, axis=1)
        dot_h = nx * nx_r + ny * ny_r + nz * nz_r

        nx_d = np.roll(nx, -2, axis=0)
        ny_d = np.roll(ny, -2, axis=0)
        nz_d = np.roll(nz, -2, axis=0)
        dot_v = nx * nx_d + ny * ny_d + nz * nz_d

        # Valid interior pairs only (same seg_id & not across depth jump)
        same_h = (seg_id == np.roll(seg_id, -2, axis=1)) & (~invalid) & (~np.roll(invalid, -2, axis=1))
        same_v = (seg_id == np.roll(seg_id, -2, axis=0)) & (~invalid) & (~np.roll(invalid, -2, axis=0))
        crease_edge = (same_h & (dot_h < 0.80)) | (same_v & (dot_v < 0.80))

        # Combine strong silhouette/seam lines (slightly dilated for 2x crisp stroke) & fine crease lines
        strong_ink = binary_dilation(sil_edge | seam_edge | depth_jump, iterations=1)
        fine_ink = crease_edge & (~strong_ink)

        # Gentle SSAO clay polish
        z_fg = np.where(fg, z_mm, z_mm[fg].mean() if fg.any() else 0.0)
        ao = np.clip((z_fg - gaussian_filter(z_fg, sigma=4.5)) * 0.045, 0.0, 0.16) * fg
        shaded = np.clip(rgb.astype(np.float32) * (1.0 - ao[:, :, None]) * 1.06 + 8.0, 0, 255)

        # Composite into RGBA (transparent background -> blends seamlessly onto BOTH #F6F5F0 tiles AND #FFFFFF modals!)
        rgba_out = np.zeros((rh, rw, 4), dtype=np.uint8)
        rgba_out[:, :, :3] = shaded.astype(np.uint8)
        rgba_out[:, :, 3] = np.where(fg, 255, 0).astype(np.uint8)

        # Draw crisp fine creases (#484845) & strong technical outlines (#222220)
        fine_col = np.array([76, 76, 72], dtype=np.float32)
        rgba_out[fine_ink, :3] = (0.42 * shaded[fine_ink] + 0.58 * fine_col).astype(np.uint8)
        rgba_out[fine_ink, 3] = 255

        rgba_out[strong_ink, :3] = np.array([34, 34, 32], dtype=np.uint8)
        rgba_out[strong_ink, 3] = 255

        img_2x = Image.fromarray(rgba_out, mode="RGBA")
        draw = ImageDraw.Draw(img_2x)

        # Helper: EXACT 3D -> 2D projection matching MuJoCo orthographic camera!
        px_per_mm_2x = rh / fovy_mm

        def proj(pt_mm: np.ndarray) -> tuple[float, float]:
            d = np.asarray(pt_mm, dtype=float) - target_mm
            u = float(np.dot(d, right))
            v = float(np.dot(d, up))
            x = rw * 0.5 + u * px_per_mm_2x
            y = rh * 0.5 - v * px_per_mm_2x
            return (x, y)

        # Draw crisp 3D-projected dashed alignment lines (`- - -`)
        if dash_lines:
            for p0, p1 in dash_lines:
                x0, y0 = proj(p0)
                x1, y1 = proj(p1)
                dist = math.hypot(x1 - x0, y1 - y0)
                if dist < 4.0:
                    continue
                dash_len = 12.0
                gap_len = 9.0
                n_steps = int(dist / (dash_len + gap_len)) + 1
                dx, dy = (x1 - x0) / dist, (y1 - y0) / dist
                for k in range(n_steps):
                    s0 = k * (dash_len + gap_len)
                    s1 = min(dist, s0 + dash_len)
                    if s0 >= dist:
                        break
                    draw.line(
                        [(x0 + dx * s0, y0 + dy * s0), (x0 + dx * s1, y0 + dy * s1)],
                        fill=(52, 56, 66, 220),
                        width=3,
                    )
                # Subtle alignment endpoint dots
                for ex, ey in ((x0, y0), (x1, y1)):
                    draw.ellipse([(ex - 4, ey - 4), (ex + 4, ey + 4)], fill=(255, 255, 255, 240), outline=(45, 48, 56, 235), width=2)

        # Draw crisp cable routing / harness paths (for wiring steps 01, 08, 12, 18, 23, 27)
        if custom_cable_paths:
            for path_pts in custom_cable_paths:
                pts_2d = [proj(p) for p in path_pts]
                for a, b in zip(pts_2d[:-1], pts_2d[1:]):
                    # White halo + royal-sapphire technical routing line
                    draw.line([a, b], fill=(255, 255, 255, 220), width=8)
                    draw.line([a, b], fill=(35, 75, 158, 245), width=4)
                for px, py in pts_2d:
                    draw.ellipse([(px - 5, py - 5), (px + 5, py + 5)], fill=(35, 75, 158, 255), outline=(255, 255, 255, 255), width=2)

        # Draw crisp small white-filled numbered callout circles (Microduck Step 18 aesthetic!)
        if callouts:
            for pt, label in callouts:
                cx, cy = proj(pt)
                is_short = len(label) <= 2
                if is_short:
                    rad = 18
                    draw.ellipse([(cx - rad, cy - rad), (cx + rad, cy + rad)], fill=(255, 255, 255, 248), outline=(34, 34, 32, 255), width=3)
                    tb = draw.textbbox((0, 0), label, font=self.font_badge)
                    tw, th = tb[2] - tb[0], tb[3] - tb[1]
                    draw.text((cx - tw * 0.5 - tb[0], cy - th * 0.5 - tb[1]), label, fill=(24, 24, 22, 255), font=self.font_badge)
                else:
                    tb = draw.textbbox((0, 0), label, font=self.font_tag)
                    tw, th = tb[2] - tb[0], tb[3] - tb[1]
                    px_pad, py_pad = 12, 7
                    rx0, ry0 = cx - tw * 0.5 - px_pad, cy - th * 0.5 - py_pad
                    rx1, ry1 = cx + tw * 0.5 + px_pad, cy + th * 0.5 + py_pad
                    draw.rounded_rectangle([(rx0, ry0), (rx1, ry1)], radius=12, fill=(255, 255, 255, 248), outline=(35, 75, 158, 240), width=3)
                    draw.text((cx - tw * 0.5 - tb[0], cy - th * 0.5 - tb[1]), label, fill=(24, 24, 22, 255), font=self.font_tag)

        final = img_2x.resize((out_w, out_h), Image.Resampling.LANCZOS)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        final.save(out_path, optimize=True)


def _p(name: str, off: list[float] | None = None, new: bool = False, dark: bool = False) -> dict[str, Any]:
    return {"kind": "printed", "name": name, "offset_mm": off or [0.0, 0.0, 0.0], "new": new, "dark": dark}


def _b(name: str, off: list[float] | None = None, new: bool = False) -> dict[str, Any]:
    return {"kind": "bought", "name": name, "offset_mm": off or [0.0, 0.0, 0.0], "new": new}


def _bb(name: str, pos_mm: list[float], size_mm: list[float], off: list[float] | None = None,
        new: bool = False, yaw_deg: float = 0.0) -> dict[str, Any]:
    return {"kind": "bench_bought", "name": name, "pos_mm": pos_mm, "size_mm": size_mm,
            "offset_mm": off or [0.0, 0.0, 0.0], "new": new, "yaw_deg": yaw_deg}


def _br(pos_mm: list[float], axis: str = "y", off: list[float] | None = None, new: bool = True) -> dict[str, Any]:
    return {"kind": "bearing", "pos_mm": pos_mm, "axis": axis, "offset_mm": off or [0.0, 0.0, 0.0], "new": new}


def _nut(pos_mm: list[float], axis: str = "z", off: list[float] | None = None, new: bool = True) -> dict[str, Any]:
    return {"kind": "hex_nut", "pos_mm": pos_mm, "axis": axis, "offset_mm": off or [0.0, 0.0, 0.0], "new": new}


def _mag(pos_mm: list[float], axis: str = "z", off: list[float] | None = None, new: bool = True) -> dict[str, Any]:
    return {"kind": "magnet", "pos_mm": pos_mm, "axis": axis, "offset_mm": off or [0.0, 0.0, 0.0], "new": new}


def render_all_30_steps(manifest: dict[str, Any]) -> None:
    t0 = time.time()
    R = IsometricCADRenderer(manifest)
    STEPS_DIR.mkdir(parents=True, exist_ok=True)
    bo = {b.name: b for b in build_v5_bought_components(P5)}

    def bctr(name: str) -> np.ndarray:
        x = bo[name]
        return np.array([x.cx, x.cy, x.cz], dtype=float)

    def leg_parts(side: str, up_to: int) -> list[dict[str, Any]]:
        """Helper returning already-assembled leg parts up to stage 1..4."""
        out: list[dict[str, Any]] = []
        if up_to >= 1:
            out += [_p(f"v5_{side}_foot_oval_tpu", dark=True), _p(f"v5_{side}_ankle_clevis"),
                    _p(f"v5_{side}_foot_screw_trim"), _b(f"{side}_ankle_xl330")]
        if up_to >= 2:
            out += [_p(f"v5_{side}_shin_mech"), _p(f"v5_{side}_shin_screws_trim"), _b(f"{side}_knee_xl330")]
        if up_to >= 3:
            out += [_p(f"v5_{side}_thigh_mech"), _p(f"v5_{side}_knee_brass_bushing"),
                    _p(f"v5_{side}_thigh_pivot_trim"), _b(f"{side}_hip_pitch_xl330")]
        if up_to >= 4:
            out += [_p(f"v5_{side}_hip_roll_clevis"), _b(f"{side}_hip_roll_xl330"),
                    _p(f"v5_{side}_hip_yaw_yoke"), _b(f"{side}_hip_yaw_xl330")]
        return out

    def wing_parts(side: str, off: list[float] | None = None, new: bool = False) -> list[dict[str, Any]]:
        return [
            _p(f"v5_wing_{side}_hub", off, new),
            _p(f"v5_wing_{side}_paddle_black", off, new),
            _p(f"v5_wing_{side}_sapphire_band", off, new, dark=True),
            _p(f"v5_wing_{side}_grip_tpu", off, new, dark=True),
            _b(f"{side}_wing_pitch_xl330", off, new),
            _b(f"{side}_wing_hug_xl330", off, new),
        ]

    def tail_parts(off: list[float] | None = None, new: bool = False) -> list[dict[str, Any]]:
        return [
            _p("v5_tail_black_bar", off, new),
            _p("v5_tail_sapphire_tip", off, new, dark=True),
            _b("tail_pitch_xl330", off, new),
        ]

    def neck_parts(off: list[float] | None = None, new: bool = False) -> list[dict[str, Any]]:
        return [
            _p("v5_torso_neck_collar", off, new),
            _b("neck_yaw_xl330", off, new),
            _p("v5_neck_pitch_clevis", off, new),
            _b("neck_pitch_xl330", off, new),
            _p("v5_neck_roll_bridge", off, new),
            _b("head_roll_xl330", off, new),
        ]

    def head_optics_parts(off: list[float] | None = None, new: bool = False) -> list[dict[str, Any]]:
        return [
            _p("v5_head_front_shell", off, new),
            _p("v5_head_faceplate", off, new, dark=True),
            _p("v5_head_lens_barrel", off, new),
            _p("v5_head_lens_inner_hood", off, new, dark=True),
            _b("sk16_metal_iris", off, new),
            _p("v5_head_aux_bezel", off, new, dark=True),
            _p("v5_head_power_led", off, new),
        ]

    # --- STEP 01: Bench 1-by-1 Servo ID via U2D2 + Hub + 5.0V UBEC ---
    R.render_step_scene(
        STEPS_DIR / "step_01.png",
        parts=[
            _bb("ubec_5v0_8a", [-55, -22, 6], [42, 22, 11.5], new=False),
            _bb("x330_6port_hub", [0, 0, 5], [38, 18, 10.0], new=False),
            _bb("u2d2_usb_ttl", [-55, 26, 7.3], [48, 18, 14.6], new=False),
            _bb("xl330_generic", [62, 0, 13], [20, 34, 26], off=[0, 0, 16], new=True),
        ],
        dash_lines=[
            (np.array([62, 0, 13]), np.array([62, 0, 29])),
        ],
        custom_cable_paths=[
            [np.array([-34, -22, 8]), np.array([-16, -22, 8]), np.array([17, 0, 8])],
            [np.array([-31, 26, 9]), np.array([-12, 26, 9]), np.array([-12, 6, 9])],
            [np.array([16, 0, 9]), np.array([38, 0, 18]), np.array([52, 0, 29])],
        ],
        callouts=[
            (np.array([-55, -22, 22]), "5.0V"),
            (np.array([-55, 26, 24]), "U2D2"),
            (np.array([0, 0, 20]), "P1"),
            (np.array([62, 0, 52]), "ID 1..18"),
        ],
        az_deg=-42, el_deg=32,
    )

    # --- STEP 02: 5.0V UBEC Jumper Check & --center-horns (2048) ---
    s2_parts = [
        _bb("ubec_5v0_8a", [-62, 10, 6], [42, 22, 11.5], new=True),
        _bb("x330_6port_hub", [-12, 10, 5], [38, 18, 10.0], new=False),
    ]
    s2_cables = [[np.array([-41, 10, 8]), np.array([-28, 10, 8])]]
    s2_dashes = []
    for k in range(5):
        xc = 28.0 + k * 25.0
        s2_parts.append(_bb("xl330_generic", [xc, -10, 13], [20, 34, 26], new=(k == 0)))
        s2_dashes.append((np.array([xc, -3, 26]), np.array([xc, -3, 40])))
        if k > 0:
            s2_cables.append([np.array([xc - 25, -24, 15]), np.array([xc, -24, 15])])
    s2_cables.append([np.array([6, 10, 8]), np.array([28, -24, 15])])
    R.render_step_scene(
        STEPS_DIR / "step_02.png",
        parts=s2_parts,
        dash_lines=s2_dashes,
        custom_cable_paths=s2_cables,
        callouts=[
            (np.array([-62, 10, 26]), "5.0V"),
            (np.array([28, -3, 46]), "2048"),
            (np.array([128, -3, 46]), "0.0°"),
        ],
        az_deg=-38, el_deg=32,
    )

    # --- STEP 03: Pre-Press 8x MR63ZZ Bearings & Captive M2 Hex Nuts ---
    # Place 4 representative brackets in a crisp bench line with exploded bearings & nuts
    s3_parts = [
        _p("v5_left_ankle_clevis", off=[0, -27.2, 0]),
        _br([5, 16, 20.2], axis="y", off=[0, 18, 0], new=True),
        _nut([5, 0, 6], axis="z", off=[0, 0, -14], new=True),
        _p("v5_left_shin_mech", off=[54, -27.2, -30]),
        _br([54 - 18, 16, 51.2 - 30], axis="y", off=[0, 18, 0], new=True),
        _p("v5_left_thigh_mech", off=[108, -27.2, -55]),
        _br([108 + 5, 16, 83.0 - 55], axis="y", off=[0, 18, 0], new=True),
        _p("v5_neck_roll_bridge", off=[162, 0, -172]),
        _br([158, -16, 187.8 - 172], axis="y", off=[0, -18, 0], new=True),
        _br([146, 0, 209.8 - 172], axis="x", off=[-18, 0, 0], new=True),
    ]
    R.render_step_scene(
        STEPS_DIR / "step_03.png",
        parts=s3_parts,
        dash_lines=[
            (np.array([5, 16, 20.2]), np.array([5, 34, 20.2])),
            (np.array([5, 0, 6]), np.array([5, 0, -8])),
            (np.array([36, 16, 21.2]), np.array([36, 34, 21.2])),
            (np.array([113, 16, 28.0]), np.array([113, 34, 28.0])),
            (np.array([158, -16, 15.8]), np.array([158, -34, 15.8])),
            (np.array([146, 0, 37.8]), np.array([128, 0, 37.8])),
        ],
        callouts=[
            (np.array([5, 42, 22]), "1"),
            (np.array([5, 0, -16]), "2"),
            (np.array([158, -42, 16]), "MR63ZZ"),
        ],
        az_deg=-35, el_deg=26,
    )

    # --- STEP 04: Left Foot + Ankle Clevis + ID 5 ---
    R.render_step_scene(
        STEPS_DIR / "step_04.png",
        parts=[
            _p("v5_left_foot_oval_tpu", dark=True),
            _nut([12, 27.2, 2], axis="z", off=[0, 0, -12], new=True),
            _p("v5_left_ankle_clevis", off=[0, 0, 18], new=True),
            _br([5, 43.2, 38.2], axis="y", off=[0, 16, 0], new=True),
            _b("left_ankle_xl330", off=[-8, 0, 40], new=True),
            _p("v5_left_foot_screw_trim", off=[0, -18, 18], new=True),
        ],
        dash_lines=[
            (np.array([5, 27.2, 5]), np.array([5, 27.2, 26])),
            (np.array([5, 27.2, 38.2]), np.array([-3, 27.2, 60])),
            (np.array([5, 43.2, 38.2]), np.array([5, 59.2, 38.2])),
            (np.array([5, 16, 38.2]), np.array([5, 2, 38.2])),
        ],
        callouts=[
            (np.array([-10, 27.2, 86]), "ID 5"),
            (np.array([5, 65, 38.2]), "1"),
        ],
        az_deg=-42, el_deg=26,
    )

    # --- STEP 05: Left Shin + Knee ID 4 ---
    R.render_step_scene(
        STEPS_DIR / "step_05.png",
        parts=leg_parts("left", 1) + [
            _p("v5_left_shin_mech", off=[-10, 0, 20], new=True),
            _p("v5_left_shin_screws_trim", off=[-10, -18, 20], new=True),
            _br([-28, 43.2, 71.2], axis="y", off=[0, 16, 0], new=True),
            _b("left_knee_xl330", off=[-14, 0, 44], new=True),
        ],
        dash_lines=[
            (np.array([5, 27.2, 20.2]), np.array([-5, 27.2, 40.2])),
            (np.array([-28, 27.2, 71.2]), np.array([-32, 27.2, 95.2])),
            (np.array([-28, 43.2, 71.2]), np.array([-28, 59.2, 71.2])),
        ],
        callouts=[
            (np.array([-34, 27.2, 122]), "ID 4"),
            (np.array([-28, 65, 71.2]), "1"),
        ],
        az_deg=-42, el_deg=26,
    )

    # --- STEP 06: Left Thigh + Brass Bushing + Hip Pitch ID 3 ---
    R.render_step_scene(
        STEPS_DIR / "step_06.png",
        parts=leg_parts("left", 2) + [
            _p("v5_left_thigh_mech", off=[6, 0, 22], new=True),
            _p("v5_left_knee_brass_bushing", off=[6, -18, 22], new=True),
            _p("v5_left_thigh_pivot_trim", off=[6, -28, 22], new=True),
            _br([11, 43.2, 105.0], axis="y", off=[0, 16, 0], new=True),
            _b("left_hip_pitch_xl330", off=[14, 0, 44], new=True),
        ],
        dash_lines=[
            (np.array([-18, 27.2, 51.2]), np.array([-12, 27.2, 73.2])),
            (np.array([11, 27.2, 105.0]), np.array([19, 27.2, 127.0])),
            (np.array([11, 43.2, 105.0]), np.array([11, 59.2, 105.0])),
        ],
        callouts=[
            (np.array([26, 27.2, 144]), "ID 3"),
            (np.array([6, -4, 74]), "1"),
        ],
        az_deg=-42, el_deg=25,
    )

    # --- STEP 07: Left Hip Roll (ID 2) & Hip Yaw (ID 1) ---
    R.render_step_scene(
        STEPS_DIR / "step_07.png",
        parts=leg_parts("left", 3) + [
            _p("v5_left_hip_roll_clevis", off=[0, 0, 16], new=True),
            _b("left_hip_roll_xl330", off=[16, 0, 26], new=True),
            _p("v5_left_hip_yaw_yoke", off=[0, 0, 42], new=True),
            _b("left_hip_yaw_xl330", off=[-18, 0, 56], new=True),
        ],
        dash_lines=[
            (np.array([5, 27.2, 83.0]), np.array([5, 27.2, 102.0])),
            (np.array([23.8, 18.8, 123.5]), np.array([39.8, 18.8, 149.5])),
            (np.array([-0.2, 19.0, 118.1]), np.array([-18.2, 19.0, 174.1])),
        ],
        callouts=[
            (np.array([52, 18.8, 164]), "ID 2"),
            (np.array([-26, 19.0, 194]), "ID 1"),
        ],
        az_deg=-42, el_deg=24,
    )

    # --- STEP 08: Left Leg 3P X330 Daisy-Chain Harness (Hub Port 2) ---
    R.render_step_scene(
        STEPS_DIR / "step_08.png",
        parts=leg_parts("left", 4),
        custom_cable_paths=[[
            bctr("left_ankle_xl330") + np.array([-10, -14, 0]),
            bctr("left_knee_xl330") + np.array([-14, -14, 0]),
            bctr("left_hip_pitch_xl330") + np.array([-14, -14, 0]),
            bctr("left_hip_roll_xl330") + np.array([0, -14, 0]),
            bctr("left_hip_yaw_xl330") + np.array([0, -14, 14]),
            bctr("left_hip_yaw_xl330") + np.array([12, -16, 36]),
        ]],
        callouts=[
            (bctr("left_ankle_xl330") + np.array([-26, -18, 0]), "ID 5"),
            (bctr("left_knee_xl330") + np.array([-30, -18, 0]), "ID 4"),
            (bctr("left_hip_pitch_xl330") + np.array([-28, -18, 0]), "ID 3"),
            (bctr("left_hip_yaw_xl330") + np.array([14, -18, 44]), "P2"),
        ],
        az_deg=-44, el_deg=22,
    )

    # --- STEP 09: Right Foot + Ankle Clevis + ID 10 (mirror of 04) ---
    R.render_step_scene(
        STEPS_DIR / "step_09.png",
        parts=[
            _p("v5_right_foot_oval_tpu", dark=True),
            _p("v5_right_ankle_clevis", off=[0, 0, 18], new=True),
            _br([5, -43.2, 38.2], axis="y", off=[0, -16, 0], new=True),
            _b("right_ankle_xl330", off=[-8, 0, 40], new=True),
            _p("v5_right_foot_screw_trim", off=[0, 18, 18], new=True),
        ],
        dash_lines=[
            (np.array([5, -27.2, 5]), np.array([5, -27.2, 26])),
            (np.array([5, -27.2, 38.2]), np.array([-3, -27.2, 60])),
            (np.array([5, -43.2, 38.2]), np.array([5, -59.2, 38.2])),
        ],
        callouts=[
            (np.array([-10, -27.2, 86]), "ID 10"),
            (np.array([5, -65, 38.2]), "1"),
        ],
        az_deg=42, el_deg=26,
    )

    # --- STEP 10: Right Shin + Knee ID 9 (mirror of 05) ---
    R.render_step_scene(
        STEPS_DIR / "step_10.png",
        parts=leg_parts("right", 1) + [
            _p("v5_right_shin_mech", off=[-10, 0, 20], new=True),
            _p("v5_right_shin_screws_trim", off=[-10, 18, 20], new=True),
            _br([-28, -43.2, 71.2], axis="y", off=[0, -16, 0], new=True),
            _b("right_knee_xl330", off=[-14, 0, 44], new=True),
        ],
        dash_lines=[
            (np.array([5, -27.2, 20.2]), np.array([-5, -27.2, 40.2])),
            (np.array([-28, -27.2, 71.2]), np.array([-32, -27.2, 95.2])),
            (np.array([-28, -43.2, 71.2]), np.array([-28, -59.2, 71.2])),
        ],
        callouts=[(np.array([-34, -27.2, 122]), "ID 9")],
        az_deg=42, el_deg=26,
    )

    # --- STEP 11: Right Thigh + Brass Bushing + Hip Pitch ID 8 (mirror of 06) ---
    R.render_step_scene(
        STEPS_DIR / "step_11.png",
        parts=leg_parts("right", 2) + [
            _p("v5_right_thigh_mech", off=[6, 0, 22], new=True),
            _p("v5_right_knee_brass_bushing", off=[6, 18, 22], new=True),
            _p("v5_right_thigh_pivot_trim", off=[6, 28, 22], new=True),
            _br([11, -43.2, 105.0], axis="y", off=[0, -16, 0], new=True),
            _b("right_hip_pitch_xl330", off=[14, 0, 44], new=True),
        ],
        dash_lines=[
            (np.array([-18, -27.2, 51.2]), np.array([-12, -27.2, 73.2])),
            (np.array([11, -27.2, 105.0]), np.array([19, -27.2, 127.0])),
            (np.array([11, -43.2, 105.0]), np.array([11, -59.2, 105.0])),
        ],
        callouts=[(np.array([26, -27.2, 144]), "ID 8")],
        az_deg=42, el_deg=25,
    )

    # --- STEP 12: Right Hip Roll/Yaw (ID 7, ID 6) & Port 3 Harness ---
    R.render_step_scene(
        STEPS_DIR / "step_12.png",
        parts=leg_parts("right", 3) + [
            _p("v5_right_hip_roll_clevis", off=[0, 0, 16], new=True),
            _b("right_hip_roll_xl330", off=[16, 0, 26], new=True),
            _p("v5_right_hip_yaw_yoke", off=[0, 0, 42], new=True),
            _b("right_hip_yaw_xl330", off=[-18, 0, 56], new=True),
        ],
        dash_lines=[
            (np.array([5, -27.2, 83.0]), np.array([5, -27.2, 102.0])),
            (np.array([23.8, -18.8, 123.5]), np.array([39.8, -18.8, 149.5])),
            (np.array([-0.2, -19.0, 118.1]), np.array([-18.2, -19.0, 174.1])),
        ],
        custom_cable_paths=[[
            bctr("right_ankle_xl330") + np.array([-10, 14, 0]),
            bctr("right_knee_xl330") + np.array([-14, 14, 0]),
            bctr("right_hip_pitch_xl330") + np.array([-14, 14, 0]),
        ]],
        callouts=[
            (np.array([52, -18.8, 164]), "ID 7"),
            (np.array([-26, -19.0, 194]), "ID 6 · P3"),
        ],
        az_deg=42, el_deg=24,
    )

    # --- STEP 13: Left Wing Assembly (ID 14, 15) ---
    R.render_step_scene(
        STEPS_DIR / "step_13.png",
        parts=[
            _b("left_wing_pitch_xl330", off=[0, -18, 0], new=False),
            _p("v5_wing_left_hub", off=[0, 0, 0], new=True),
            _b("left_wing_hug_xl330", off=[0, 18, 0], new=True),
            _p("v5_wing_left_paddle_black", off=[0, 36, 0], new=True),
            _p("v5_wing_left_sapphire_band", off=[10, 56, 0], new=True, dark=True),
            _p("v5_wing_left_grip_tpu", off=[24, 50, 0], new=True, dark=True),
        ],
        dash_lines=[
            (np.array([-0.2, 18, 142]), np.array([-0.2, 92, 142])),
            (np.array([26, 98, 142]), np.array([36, 116, 142])),
        ],
        callouts=[
            (np.array([-8, 10, 164]), "ID 14"),
            (np.array([8, 68, 166]), "ID 15"),
            (np.array([42, 124, 146]), "1"),
        ],
        az_deg=38, el_deg=26,
    )

    # --- STEP 14: Right Wing Assembly (ID 16, 17) ---
    R.render_step_scene(
        STEPS_DIR / "step_14.png",
        parts=[
            _b("right_wing_pitch_xl330", off=[0, 18, 0], new=False),
            _p("v5_wing_right_hub", off=[0, 0, 0], new=True),
            _b("right_wing_hug_xl330", off=[0, -18, 0], new=True),
            _p("v5_wing_right_paddle_black", off=[0, -36, 0], new=True),
            _p("v5_wing_right_sapphire_band", off=[10, -56, 0], new=True, dark=True),
            _p("v5_wing_right_grip_tpu", off=[24, -50, 0], new=True, dark=True),
        ],
        dash_lines=[
            (np.array([-0.2, -18, 142]), np.array([-0.2, -92, 142])),
            (np.array([26, -98, 142]), np.array([36, -116, 142])),
        ],
        callouts=[
            (np.array([-8, -10, 164]), "ID 16"),
            (np.array([8, -68, 166]), "ID 17"),
        ],
        az_deg=-38, el_deg=26,
    )

    # --- STEP 15: Magpie Tail (ID 18) ---
    R.render_step_scene(
        STEPS_DIR / "step_15.png",
        parts=[
            _b("tail_pitch_xl330", off=[0, 0, 0], new=False),
            _p("v5_tail_black_bar", off=[-20, 0, 18], new=True),
            _p("v5_tail_sapphire_tip", off=[-46, 0, 42], new=True, dark=True),
        ],
        dash_lines=[
            (np.array([-35.8, 0, 126.5]), np.array([-56, 0, 146])),
            (np.array([-98, 0, 188]), np.array([-136, 0, 224])),
        ],
        callouts=[
            (np.array([-30, 16, 120]), "ID 18"),
            (np.array([-148, 0, 248]), "44°"),
        ],
        az_deg=-138, el_deg=24,
    )

    # --- STEP 16: Bolt Left & Right Legs into Lower Pebble Bowl ---
    R.render_step_scene(
        STEPS_DIR / "step_16.png",
        parts=leg_parts("left", 4) + leg_parts("right", 4) + [
            _p("v5_torso_lower_bowl", off=[0, 0, 32], new=True),
        ],
        dash_lines=[
            (np.array([-0.2, 19.0, 122]), np.array([-0.2, 19.0, 152])),
            (np.array([-0.2, -19.0, 122]), np.array([-0.2, -19.0, 152])),
        ],
        callouts=[
            (np.array([2, 0, 178]), "1"),
            (np.array([-20, 44, 108]), "ID 1"),
            (np.array([-20, -44, 108]), "ID 6"),
        ],
        az_deg=-38, el_deg=25,
    )

    # --- STEP 17: Torso Electronics Rack + UBEC, Hub & U2D2 ---
    R.render_step_scene(
        STEPS_DIR / "step_17.png",
        parts=[
            _p("v5_torso_lower_bowl", off=[0, 0, 0], new=False),
            _p("v5_torso_electronics_rack", off=[0, 0, 14], new=True),
            _b("ubec_5v0_8a", off=[32, 0, 34], new=True),
            _b("x330_6port_hub", off=[12, 0, 56], new=True),
            _b("u2d2_usb_ttl", off=[-28, 0, 46], new=True),
        ],
        dash_lines=[
            (bctr("ubec_5v0_8a") + np.array([0, 0, 14]), bctr("ubec_5v0_8a") + np.array([32, 0, 34])),
            (bctr("x330_6port_hub") + np.array([0, 0, 14]), bctr("x330_6port_hub") + np.array([12, 0, 56])),
            (bctr("u2d2_usb_ttl") + np.array([0, 0, 14]), bctr("u2d2_usb_ttl") + np.array([-28, 0, 46])),
        ],
        callouts=[
            (bctr("ubec_5v0_8a") + np.array([42, 0, 62]), "UBEC 5V"),
            (bctr("x330_6port_hub") + np.array([12, 0, 74]), "6P HUB"),
            (bctr("u2d2_usb_ttl") + np.array([-34, 0, 64]), "U2D2"),
        ],
        az_deg=-42, el_deg=32,
    )

    # --- STEP 18: Wire X330 6-Port Hub (P1..P6 + Dedicated 5V PWR IN) ---
    hub_c = bctr("x330_6port_hub")
    ubec_c = bctr("ubec_5v0_8a")
    u2d2_c = bctr("u2d2_usb_ttl")
    R.render_step_scene(
        STEPS_DIR / "step_18.png",
        parts=[
            _p("v5_torso_lower_bowl"),
            _p("v5_torso_electronics_rack"),
            _b("ubec_5v0_8a", new=False),
            _b("u2d2_usb_ttl", new=False),
            _b("x330_6port_hub", off=[0, 0, 12], new=True),
        ],
        dash_lines=[
            (hub_c, hub_c + np.array([0, 0, 12])),
        ],
        custom_cable_paths=[
            [ubec_c + np.array([0, 0, 20]), hub_c + np.array([6, 0, 12])],              # 5V PWR IN
            [u2d2_c + np.array([12, 0, 10]), hub_c + np.array([-4, -10, 12])],         # P1 U2D2
            [hub_c + np.array([0, 14, 12]), np.array([-4, 34, 134])],                  # P2 Left Leg
            [hub_c + np.array([0, -14, 12]), np.array([-4, -34, 134])],                # P3 Right Leg
            [hub_c + np.array([-2, 0, 22]), np.array([-4, 0, 198])],                   # P4 Neck/Head
            [hub_c + np.array([-6, 12, 14]), np.array([-38, 18, 152])],                # P5 Tail+L-Wing
            [hub_c + np.array([-6, -12, 14]), np.array([-6, -42, 152])],               # P6 R-Wing
        ],
        callouts=[
            (ubec_c + np.array([14, 0, 32]), "5V IN"),
            (u2d2_c + np.array([-16, 0, 22]), "P1"),
            (np.array([-4, 42, 134]), "P2"),
            (np.array([-4, -42, 134]), "P3"),
            (np.array([-4, 0, 206]), "P4"),
            (np.array([-46, 22, 156]), "P5"),
            (np.array([-6, -50, 156]), "P6"),
        ],
        az_deg=-40, el_deg=34,
    )

    # --- STEP 19: Mount Wings & Tail onto Torso Core ---
    R.render_step_scene(
        STEPS_DIR / "step_19.png",
        parts=leg_parts("left", 4) + leg_parts("right", 4) + [
            _p("v5_torso_lower_bowl"),
            _p("v5_torso_electronics_rack"),
            _b("ubec_5v0_8a"),
            _b("x330_6port_hub"),
            _b("u2d2_usb_ttl"),
        ] + wing_parts("left", off=[0, 34, 0], new=True)
          + wing_parts("right", off=[0, -34, 0], new=True)
          + tail_parts(off=[-34, 0, 18], new=True),
        dash_lines=[
            (np.array([-0.2, 42, 142]), np.array([-0.2, 76, 142])),
            (np.array([-0.2, -42, 142]), np.array([-0.2, -76, 142])),
            (np.array([-36, 0, 126.5]), np.array([-70, 0, 144.5])),
        ],
        callouts=[
            (np.array([20, 108, 158]), "ID 14/15"),
            (np.array([20, -108, 158]), "ID 16/17"),
            (np.array([-118, 0, 214]), "ID 18"),
        ],
        az_deg=-42, el_deg=26,
    )

    # --- STEP 20: 3-DOF Double-Supported Neck Gimbal (ID 11, 12, 13) ---
    R.render_step_scene(
        STEPS_DIR / "step_20.png",
        parts=[
            _p("v5_torso_neck_collar", off=[0, 0, 0], new=False),
            _b("neck_yaw_xl330", off=[0, 0, -10], new=True),
            _p("v5_neck_pitch_clevis", off=[0, 0, 10], new=True),
            _b("neck_pitch_xl330", off=[0, 0, 24], new=True),
            _p("v5_neck_roll_bridge", off=[0, 0, 50], new=True),
            _br([-4, -22, 237.8], axis="y", off=[0, -16, 0], new=True),
            _br([-24, 0, 259.8], axis="x", off=[-16, 0, 0], new=True),
            _b("head_roll_xl330", off=[0, 0, 74], new=True),
        ],
        dash_lines=[
            (np.array([-4, 0, 148]), np.array([-4, 0, 294])),
            (np.array([-4, -22, 237.8]), np.array([-4, -38, 237.8])),
            (np.array([-24, 0, 259.8]), np.array([-40, 0, 259.8])),
        ],
        callouts=[
            (np.array([28, 0, 152]), "ID 11"),
            (np.array([26, 0, 212]), "ID 12"),
            (np.array([26, 0, 288]), "ID 13"),
        ],
        az_deg=-40, el_deg=24,
    )

    # --- STEP 21: Leica Faceplate, Lens Barrel, SK16 Iris & Emerald LED ---
    R.render_step_scene(
        STEPS_DIR / "step_21.png",
        parts=[
            _p("v5_head_front_shell", off=[0, 0, 0], new=False),
            _p("v5_head_faceplate", off=[16, 0, 0], new=True, dark=True),
            _b("sk16_metal_iris", off=[28, 0, 0], new=True),
            _p("v5_head_lens_barrel", off=[46, 0, 0], new=True),
            _p("v5_head_lens_inner_hood", off=[60, 0, 0], new=True, dark=True),
            _p("v5_head_aux_bezel", off=[42, 0, 0], new=True, dark=True),
            _p("v5_head_power_led", off=[36, 0, 0], new=True),
        ],
        dash_lines=[
            (np.array([28, -22.0, 220.5]), np.array([96, -22.0, 220.5])),
            (np.array([28, 23.5, 221.0]), np.array([76, 23.5, 221.0])),
            (np.array([28, 2.2, 207.5]), np.array([68, 2.2, 207.5])),
        ],
        callouts=[
            (np.array([62, -22, 246]), "SK16"),
            (np.array([84, -22, 246]), "1"),
            (np.array([76, 24, 240]), "2"),
            (np.array([68, 2, 198]), "LED"),
        ],
        az_deg=-36, el_deg=24,
    )

    # --- STEP 22: Iris Micro Servo (GH-S37D), Fork Lever & Pi Cam 3 ---
    R.render_step_scene(
        STEPS_DIR / "step_22.png",
        parts=[
            _p("v5_head_front_shell", off=[0, 0, 0], new=False),
            _p("v5_head_lens_barrel", off=[0, 0, 0], new=False),
            _b("sk16_metal_iris", off=[0, 0, 0], new=False),
            _p("v5_head_iris_lever", off=[-46, 0, 0], new=True),
            _b("iris_micro_servo", off=[-56, 0, 0], new=True),
            _b("pi_cam3_af", off=[-52, 0, 0], new=True),
        ],
        dash_lines=[
            (np.array([28, -38.8, 220.5]), np.array([-18, -38.8, 220.5])),
            (bctr("iris_micro_servo"), bctr("iris_micro_servo") + np.array([-56, 0, 0])),
            (bctr("pi_cam3_af"), bctr("pi_cam3_af") + np.array([-52, 0, 0])),
        ],
        callouts=[
            (bctr("iris_micro_servo") + np.array([-58, -6, 18]), "GH-S37D"),
            (bctr("pi_cam3_af") + np.array([-54, 4, 20]), "PiCam3"),
            (np.array([-20, -38.8, 232]), "1"),
        ],
        az_deg=-148, el_deg=24,
    )

    # --- STEP 23: Qwiic Sensor Daisy-Chain (ToF/IMU/NFC) & USB Speaker+Mic ---
    R.render_step_scene(
        STEPS_DIR / "step_23.png",
        parts=[
            _p("v5_head_front_shell", off=[0, 0, 0], new=False),
            _b("pi_cam3_af", off=[0, 0, 0], new=False),
            _b("vl53l8cx_8x8_tof", off=[-52, 0, 0], new=True),
            _b("bno085_qwiic_imu", off=[-46, 0, 10], new=True),
            _b("pn532_nfc", off=[-48, 0, 22], new=True),
            _b("usb_speaker_mic", off=[-46, 0, -14], new=True),
        ],
        dash_lines=[
            (bctr("vl53l8cx_8x8_tof"), bctr("vl53l8cx_8x8_tof") + np.array([-52, 0, 0])),
            (bctr("bno085_qwiic_imu"), bctr("bno085_qwiic_imu") + np.array([-46, 0, 10])),
            (bctr("pn532_nfc"), bctr("pn532_nfc") + np.array([-48, 0, 22])),
            (bctr("usb_speaker_mic"), bctr("usb_speaker_mic") + np.array([-46, 0, -14])),
        ],
        custom_cable_paths=[[
            bctr("vl53l8cx_8x8_tof") + np.array([-52, 0, 0]),
            bctr("bno085_qwiic_imu") + np.array([-46, 0, 10]),
            bctr("pn532_nfc") + np.array([-48, 0, 22]),
        ]],
        callouts=[
            (bctr("pn532_nfc") + np.array([-50, 0, 34]), "0x24"),
            (bctr("bno085_qwiic_imu") + np.array([-50, 16, 20]), "0x4A"),
            (bctr("vl53l8cx_8x8_tof") + np.array([-58, 14, 0]), "0x29"),
            (bctr("usb_speaker_mic") + np.array([-50, 16, -24]), "AUDIO"),
        ],
        az_deg=148, el_deg=24,
    )

    # --- STEP 24: Compute Rear Lid + Pi Zero 2 WH + Qwiic SHIM ---
    R.render_step_scene(
        STEPS_DIR / "step_24.png",
        parts=[
            _p("v5_head_rear_lid", off=[0, 0, 0], new=False),
            _b("pi_zero_2wh_sbc", off=[28, 0, 0], new=True),
        ],
        dash_lines=[
            (np.array([-25, -24, 219]), np.array([2, -24, 219])),
            (np.array([-25, 24, 219]), np.array([2, 24, 219])),
        ],
        callouts=[
            (np.array([12, 0, 244]), "Pi Zero 2 WH"),
            (np.array([8, 22, 232]), "SHIM"),
        ],
        az_deg=-38, el_deg=24,
    )

    # --- STEP 25: Head-to-Neck Mate (ID 13) & GPIO / USB OTG Plugs ---
    R.render_step_scene(
        STEPS_DIR / "step_25.png",
        parts=leg_parts("left", 4) + leg_parts("right", 4) + [
            _p("v5_torso_lower_bowl"),
            _p("v5_torso_electronics_rack"),
        ] + wing_parts("left") + wing_parts("right") + tail_parts() + neck_parts()
          + head_optics_parts(off=[0, 0, 28], new=True)
          + [_b("pi_zero_2wh_sbc", off=[-32, 0, 28], new=True),
             _p("v5_head_rear_lid", off=[-46, 0, 28], new=True)],
        dash_lines=[
            (np.array([-4, 0, 209.8]), np.array([-4, 0, 238])),
            (np.array([-24, 0, 248]), np.array([-72, 0, 248])),
        ],
        custom_cable_paths=[[
            np.array([12, 0, 152]),
            np.array([-4, 0, 188]),
            np.array([-4, 0, 220]),
            np.array([-54, 0, 246]),
        ]],
        callouts=[
            (np.array([34, -30, 266]), "1"),
            (np.array([-76, 0, 266]), "GPIO"),
        ],
        az_deg=-48, el_deg=22,
    )

    # --- STEP 26: Magnetic Desk Accessories (Mini-Gat, Nest, Scroll, CLICK! Skates) ---
    # Re-position all 4 props compactly into a balanced isometric exploded showcase!
    R.render_step_scene(
        STEPS_DIR / "step_26.png",
        parts=[
            # Nest Dock (rear-left)
            _p("v5_prop_nest_dock", off=[145 - 55, 105 - 10, 0]),
            _mag([-55, -10, 16], axis="z", off=[0, 0, 26], new=True),
            # Mini-Gat (front-left)
            _p("v5_prop_gat_black", off=[-0.5 + 32, 42, -246.5 + 12], new=True),
            _p("v5_prop_gat_cord", off=[-0.5 + 32, 42, -246.5 + 26], new=True, dark=True),
            _mag([32, 42, 4], axis="z", off=[0, 0, -14], new=True),
            # Memo Scroll (front-center)
            _p("v5_prop_scroll_ivory", off=[-78 + 48, -32, 0], new=True),
            _p("v5_prop_scroll_band", off=[-78 + 48, -32, 18], new=True, dark=True),
            # CLICK! Roller-Skates (right)
            _p("v5_prop_skate_left_frame", off=[130 + 18, -38 - 88, -10], new=True, dark=True),
            _p("v5_prop_skate_left_wheel", off=[130 + 18 + 30, -38 - 88, -28], new=True, dark=True),
            _p("v5_prop_skate_right_wheel", off=[130 + 18 - 30, 38 - 88, -28], new=True, dark=True),
        ],
        dash_lines=[
            (np.array([32, 42, 34]), np.array([32, 42, -10])),
            (np.array([48, -32, 14]), np.array([48, -32, 32])),
            (np.array([48, -88, 4]), np.array([48, -88, -16])),
            (np.array([-12, -88, 4]), np.array([-12, -88, -16])),
        ],
        callouts=[
            (np.array([32, 42, 54]), "GAT"),
            (np.array([-55, -10, 52]), "NEST"),
            (np.array([18, -88, 28]), "SKATE"),
        ],
        az_deg=-36, el_deg=30,
    )

    # --- STEP 27: Pre-Close Diagnostic (--check-wiring) While Shells Are Still Open! ---
    R.render_step_scene(
        STEPS_DIR / "step_27.png",
        parts=leg_parts("left", 4) + leg_parts("right", 4) + [
            _p("v5_torso_lower_bowl"),
            _p("v5_torso_electronics_rack"),
            _b("ubec_5v0_8a", new=True),
            _b("x330_6port_hub", new=True),
            _b("u2d2_usb_ttl", new=True),
        ] + wing_parts("left") + wing_parts("right") + tail_parts() + neck_parts()
          + head_optics_parts() + [
            _b("vl53l8cx_8x8_tof", new=True),
            _b("bno085_qwiic_imu", new=True),
            _b("pn532_nfc", new=True),
            _b("pi_zero_2wh_sbc", new=True),
        ],
        custom_cable_paths=[
            [bctr("x330_6port_hub"), bctr("neck_yaw_xl330"), bctr("pi_zero_2wh_sbc")],
            [bctr("x330_6port_hub"), bctr("left_hip_yaw_xl330"), bctr("left_ankle_xl330")],
            [bctr("x330_6port_hub"), bctr("right_hip_yaw_xl330"), bctr("right_ankle_xl330")],
        ],
        callouts=[
            (np.array([42, 42, 232]), "I2C OK"),
            (np.array([56, -32, 162]), "5.0V OK"),
            (np.array([44, 0, 56]), "18/18 OK"),
        ],
        az_deg=-38, el_deg=22,
    )

    # --- STEP 28: Close Spotless Warm Oat-Cream Upper Pebble Dome ---
    R.render_step_scene(
        STEPS_DIR / "step_28.png",
        parts=leg_parts("left", 4) + leg_parts("right", 4) + [
            _p("v5_torso_lower_bowl"),
            _p("v5_torso_electronics_rack"),
            _b("ubec_5v0_8a"),
            _b("x330_6port_hub"),
            _b("u2d2_usb_ttl"),
        ] + wing_parts("left") + wing_parts("right") + tail_parts() + [
            _p("v5_torso_upper_dome", off=[0, 0, 36], new=True),
            _p("v5_torso_neck_collar", off=[0, 0, 48], new=True),
        ],
        dash_lines=[
            (np.array([34, 28, 132]), np.array([34, 28, 168])),
            (np.array([34, -28, 132]), np.array([34, -28, 168])),
            (np.array([-30, 28, 132]), np.array([-30, 28, 168])),
            (np.array([-30, -28, 132]), np.array([-30, -28, 168])),
        ],
        callouts=[
            (np.array([2, 0, 236]), "4× M2×12"),
        ],
        az_deg=-38, el_deg=24,
    )

    # --- STEP 29: Close Leica Head Rear Lid (4x M2x8 into Captive Chimneys) ---
    R.render_step_scene(
        STEPS_DIR / "step_29.png",
        parts=[
            _p("v5_torso_upper_dome"),
            _p("v5_torso_lower_bowl"),
        ] + neck_parts() + head_optics_parts() + [
            _b("pi_zero_2wh_sbc", off=[-28, 0, 0], new=True),
            _p("v5_head_rear_lid", off=[-34, 0, 0], new=True),
        ],
        dash_lines=[
            (np.array([-25, -45, 240]), np.array([-66, -45, 240])),
            (np.array([-25, 45, 240]), np.array([-66, 45, 240])),
            (np.array([-25, -45, 200]), np.array([-66, -45, 200])),
            (np.array([-25, 45, 200]), np.array([-66, 45, 200])),
        ],
        callouts=[
            (np.array([-74, 0, 252]), "4× M2×8"),
        ],
        az_deg=-140, el_deg=24,
    )

    # --- STEP 30: Battery Last (Underside 57.6x16.2mm Bay) + XT30 ON + Boot! ---
    R.render_step_scene(
        STEPS_DIR / "step_30.png",
        parts=leg_parts("left", 4) + leg_parts("right", 4) + [
            _p("v5_torso_lower_bowl"),
            _p("v5_torso_upper_dome"),
            _b("battery_2s_850mah", off=[0, 0, -56], new=True),
            _p("v5_torso_battery_door", off=[0, 0, -96], new=True),
        ] + wing_parts("left") + wing_parts("right") + tail_parts() + neck_parts()
          + head_optics_parts() + [_p("v5_head_rear_lid")],
        dash_lines=[
            (np.array([2.5, 0, 96]), np.array([2.5, 0, -2])),
            (np.array([28, 0, 92]), np.array([28, 0, -2])),
            (np.array([-24, 0, 92]), np.array([-24, 0, -2])),
        ],
        callouts=[
            (np.array([50, 0, 56]), "2S XT30"),
            (np.array([50, 0, -4]), "2× M2×6"),
        ],
        az_deg=-32, el_deg=-22,
    )

    print(f"[Steps] Rendered all 30 monochrome isometric CAD illustrations in {time.time()-t0:.1f}s")


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate KKACHI-Droid v5.1 Atlas Manifest & Visual Assets")
    parser.add_argument("--manifest-only", action="store_true")
    parser.add_argument("--knolling-only", action="store_true")
    parser.add_argument("--steps-only", action="store_true")
    parser.add_argument("--all", action="store_true")
    args = parser.parse_args()

    run_all = args.all or not (args.manifest_only or args.knolling_only or args.steps_only)
    manifest = build_atlas_manifest()

    if run_all or args.knolling_only:
        render_knolling_parts(manifest)
        render_knolling_fasteners()

    if run_all or args.steps_only:
        render_all_30_steps(manifest)


if __name__ == "__main__":
    main()
