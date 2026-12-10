#!/usr/bin/env python3
"""
KKACHI-Droid v6.0 Ultra-Low-Cost Interactive Hardware Atlas — Asset & Manifest Generator
========================================================================================
Generates all verified data & publication-grade orthographic/isometric visual assets
directly from the real watertight B-Rep STLs (`stl_print_mm/*.stl`, 56 parts) and
exact datasheet components (`params_v6.py`, `parts_v6.json`, `bought_solids/*.stl`,
`BOM_v6_LOWCOST.csv`, `BOM_v6_TEST_KIT_STAGE1.csv`):

  1. `atlas_v6/data/atlas_manifest.json`
  2. `atlas_v6/assets/knolling_parts.png`     (2200x1250 px, #F6F5F0, 100 MM bar)
  3. `atlas_v6/assets/knolling_fasteners.png` (2200x420 px,  #F6F5F0, 10 MM bar w/ MR52ZZ & WAGO 221)
  4. `atlas_v6/assets/steps/step_01.png` .. `step_30.png` (900x640 px RGBA, iso CAD)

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
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import binary_dilation, gaussian_filter

ATLAS_DIR = pathlib.Path(__file__).resolve().parent
V6_DIR = ATLAS_DIR.parent
STL_DIR = V6_DIR / "stl_print_mm"
BOUGHT_DIR = V6_DIR / "bought_solids"
DATA_DIR = ATLAS_DIR / "data"
ASSETS_DIR = ATLAS_DIR / "assets"
STEPS_DIR = ASSETS_DIR / "steps"

sys.path.insert(0, str(V6_DIR))
from params_v6 import P6, BoughtBox, build_v6_bought_components, servo_joint_pivots

PAPER_HEX = "#F6F5F0"
PAPER_RGB = (246, 245, 240)
INK_RGB = (24, 24, 22)
SUBTLE_INK_RGB = (102, 100, 94)
SAPPHIRE_RGB = (35, 75, 158)

# ======================================================================================
# 1. Ground-Truth v6.0 Metadata Tables (1:1 with params_v6.py & deploy_v6_pca9685.py)
# ======================================================================================

SERVO_PWM_CH: dict[str, int] = {
    "left_hip_roll_mg92b": 0,
    "left_hip_pitch_mg92b": 1,
    "left_knee_mg92b": 2,
    "left_ankle_mg92b": 3,
    "right_hip_roll_mg92b": 4,
    "right_hip_pitch_mg92b": 5,
    "right_knee_mg92b": 6,
    "right_ankle_mg92b": 7,
    "neck_yaw_mg90s": 8,
    "neck_pitch_mg90s": 9,
    "head_roll_mg90s": 10,
    "left_wing_pitch_mg90s": 11,
    "right_wing_pitch_mg90s": 12,
    "tail_pitch_mg90s": 13,
    "iris_micro_servo": 14,
}

JOINT_SPECS: list[dict[str, Any]] = [
    {"ch": 0, "servo": "left_hip_roll_mg92b", "name": "left_hip_roll", "model": "MG92B", "torque_nm": 0.30,
     "label_ko": "좌측 고관절 롤", "label_en": "Left Hip Roll", "rom_rad": (-0.62, 0.62), "home_rad": 0.0,
     "pulse_us": (500, 2500), "group": "Left Leg", "cable_len_mm": 180},
    {"ch": 1, "servo": "left_hip_pitch_mg92b", "name": "left_hip_pitch", "model": "MG92B", "torque_nm": 0.30,
     "label_ko": "좌측 고관절 피치", "label_en": "Left Hip Pitch", "rom_rad": (-1.68, 1.35), "home_rad": 0.0,
     "pulse_us": (500, 2500), "group": "Left Leg", "cable_len_mm": 180},
    {"ch": 2, "servo": "left_knee_mg92b", "name": "left_knee", "model": "MG92B", "torque_nm": 0.30,
     "label_ko": "좌측 무릎 역관절", "label_en": "Left Knee Pitch", "rom_rad": (-1.55, 1.15), "home_rad": 0.0,
     "pulse_us": (500, 2500), "group": "Left Leg", "cable_len_mm": 220},
    {"ch": 3, "servo": "left_ankle_mg92b", "name": "left_ankle", "model": "MG92B", "torque_nm": 0.30,
     "label_ko": "좌측 발목 피치", "label_en": "Left Ankle Pitch", "rom_rad": (-1.15, 1.15), "home_rad": 0.0,
     "pulse_us": (500, 2500), "group": "Left Leg", "cable_len_mm": 300},
    {"ch": 4, "servo": "right_hip_roll_mg92b", "name": "right_hip_roll", "model": "MG92B", "torque_nm": 0.30,
     "label_ko": "우측 고관절 롤", "label_en": "Right Hip Roll", "rom_rad": (-0.62, 0.62), "home_rad": 0.0,
     "pulse_us": (500, 2500), "group": "Right Leg", "cable_len_mm": 180},
    {"ch": 5, "servo": "right_hip_pitch_mg92b", "name": "right_hip_pitch", "model": "MG92B", "torque_nm": 0.30,
     "label_ko": "우측 고관절 피치", "label_en": "Right Hip Pitch", "rom_rad": (-1.68, 1.35), "home_rad": 0.0,
     "pulse_us": (500, 2500), "group": "Right Leg", "cable_len_mm": 180},
    {"ch": 6, "servo": "right_knee_mg92b", "name": "right_knee", "model": "MG92B", "torque_nm": 0.30,
     "label_ko": "우측 무릎 역관절", "label_en": "Right Knee Pitch", "rom_rad": (-1.55, 1.15), "home_rad": 0.0,
     "pulse_us": (500, 2500), "group": "Right Leg", "cable_len_mm": 220},
    {"ch": 7, "servo": "right_ankle_mg92b", "name": "right_ankle", "model": "MG92B", "torque_nm": 0.30,
     "label_ko": "우측 발목 피치", "label_en": "Right Ankle Pitch", "rom_rad": (-1.15, 1.15), "home_rad": 0.0,
     "pulse_us": (500, 2500), "group": "Right Leg", "cable_len_mm": 300},
    {"ch": 8, "servo": "neck_yaw_mg90s", "name": "neck_yaw", "model": "MG90S", "torque_nm": 0.19,
     "label_ko": "목 도리도리 요", "label_en": "Neck Yaw", "rom_rad": (-2.20, 2.20), "home_rad": 0.0,
     "pulse_us": (500, 2500), "group": "Neck", "cable_len_mm": 160},
    {"ch": 9, "servo": "neck_pitch_mg90s", "name": "neck_pitch", "model": "MG90S", "torque_nm": 0.19,
     "label_ko": "목 끄덕임 피치", "label_en": "Neck Pitch", "rom_rad": (-0.68, 0.82), "home_rad": 0.04,
     "pulse_us": (500, 2500), "group": "Neck", "cable_len_mm": 180},
    {"ch": 10, "servo": "head_roll_mg90s", "name": "head_roll", "model": "MG90S", "torque_nm": 0.19,
     "label_ko": "헤드 갸우뚱 롤", "label_en": "Head Roll", "rom_rad": (-0.55, 0.55), "home_rad": 0.0,
     "pulse_us": (500, 2500), "group": "Neck", "cable_len_mm": 200},
    {"ch": 11, "servo": "left_wing_pitch_mg90s", "name": "wing_left_pitch", "model": "MG90S", "torque_nm": 0.19,
     "label_ko": "좌측 1축 C-아치 날개", "label_en": "Left Wing Pitch", "rom_rad": (-2.45, 2.45), "home_rad": 2.25,
     "pulse_us": (500, 2500), "group": "Wings", "cable_len_mm": 160},
    {"ch": 12, "servo": "right_wing_pitch_mg90s", "name": "wing_right_pitch", "model": "MG90S", "torque_nm": 0.19,
     "label_ko": "우측 1축 C-아치 날개", "label_en": "Right Wing Pitch", "rom_rad": (-2.45, 2.45), "home_rad": 2.25,
     "pulse_us": (500, 2500), "group": "Wings", "cable_len_mm": 160},
    {"ch": 13, "servo": "tail_pitch_mg90s", "name": "tail_pitch", "model": "MG90S", "torque_nm": 0.19,
     "label_ko": "44° 까치 꼬리 피치", "label_en": "Magpie Tail Pitch", "rom_rad": (-1.25, 1.05), "home_rad": 0.0,
     "pulse_us": (500, 2500), "group": "Tail", "cable_len_mm": 160},
]

BOUGHT_CALLOUTS: dict[str, tuple[str, str]] = {
    "pi_zero_2wh_sbc": ("PI ZERO 2 WH", "65×30×11.5 mm · Factory 40-Pin Header · 50 Hz ONNX"),
    "pca9685_16ch_pwm": ("PCA9685 16CH PWM", "62×25.4×13.0 mm · I2C 0x40 · CH 0..14 + Green Screw Terminal"),
    "ubec_5v0_8a": ("HOBBYWING 5.0V 8A UBEC", "42×22×11.5 mm · Fixed 5.0V Jumper · 15A Peak"),
    "wago_221_412_bay": ("2× WAGO 221-412 BAY", "26×18.8×8.5 mm · Tool-Free Orange Lever Power Splice"),
    "battery_2s_850mah": ("2S 850mAh LiPo", "55×30×15.5 mm · 7.4V 45C · Underside XT30 Bay"),
    "sk16_metal_iris": ("SK16 METAL IRIS", "Ø26×4.8 mm · 10 Blued-Steel Blades · <120 ms Shutter"),
    "ov5647_mini_cam": ("OV5647 5MP MINI CAM", "25×24×9.0 mm · Pi Zero 22-Pin CSI Ribbon Included"),
    "iris_micro_servo": ("GH-S37D IRIS SERVO", "20×8.5×17 mm · 3.7g PWM · PCA9685 CH 14 (900–2100 µs)"),
    "vl53l0x_tof": ("VL53L0X LASER ToF", "13.3×10.5×3.0 mm · I2C 0x29 · Desk-Cliff Brake"),
    "mpu6050_imu": ("GY-521 MPU6050 IMU", "21×16×3.5 mm · I2C 0x68 · 50 Hz Mahony IMU-Only AI"),
    "usb_speaker_mic": ("USB SPEAKER + MIC", "28×20×11.0 mm · Driverless UAC 1.0 OTG Audio"),
}


def classify_printed_part(name: str, material: str, parent: str) -> tuple[str, str, str, list[float]]:
    """Returns (subsystem, role, chapter_group, explode_vec_mm) for each of the 56 printed STLs."""
    if name.startswith("v6_prop_"):
        subsystem = "props"
    elif name.startswith("v6_head_"):
        subsystem = "head"
    elif name.startswith("v6_neck_") or name == "v6_torso_neck_collar":
        subsystem = "neck"
    elif name.startswith("v6_torso_"):
        subsystem = "torso"
    elif name.startswith("v6_wing_"):
        subsystem = "wings"
    elif name.startswith("v6_tail_"):
        subsystem = "tail"
    elif name.startswith("v6_left_"):
        subsystem = "left_leg"
    elif name.startswith("v6_right_"):
        subsystem = "right_leg"
    else:
        subsystem = "torso"

    if name.startswith("v6_prop_"):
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
        "v6_torso_electronics_rack",
        "v6_head_iris_lever",
        "v6_left_hip_roll_clevis",
        "v6_right_hip_roll_clevis",
    ):
        role = "internal_dfm"
    else:
        role = "shell_black"

    if name in ("v6_head_front_shell", "v6_head_faceplate"):
        chapter_group = "head_shell"
    elif name == "v6_head_rear_lid":
        chapter_group = "head_lid"
    elif name.startswith("v6_head_"):
        chapter_group = "head_optics"
    elif name == "v6_torso_upper_dome":
        chapter_group = "torso_upper"
    elif name == "v6_torso_lower_bowl":
        chapter_group = "torso_lower"
    elif name == "v6_torso_electronics_rack":
        chapter_group = "torso_rack"
    elif name == "v6_torso_battery_door":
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

    exp_map: dict[str, list[float]] = {
        "v6_head_front_shell": [16.0, 0.0, 74.0],
        "v6_head_rear_lid": [-56.0, 0.0, 74.0],
        "v6_head_faceplate": [38.0, 0.0, 74.0],
        "v6_head_lens_barrel": [62.0, -8.0, 74.0],
        "v6_head_lens_inner_hood": [74.0, -8.0, 74.0],
        "v6_head_iris_blades": [82.0, -8.0, 74.0],
        "v6_head_lens_glass": [90.0, -8.0, 74.0],
        "v6_head_lens_glint": [94.0, -8.0, 74.0],
        "v6_head_iris_lever": [48.0, -24.0, 74.0],
        "v6_head_aux_bezel": [60.0, 10.0, 74.0],
        "v6_head_aux_glass": [70.0, 10.0, 74.0],
        "v6_head_power_led": [56.0, 2.0, 68.0],
        "v6_torso_upper_dome": [0.0, 0.0, 36.0],
        "v6_torso_lower_bowl": [0.0, 0.0, -24.0],
        "v6_torso_battery_door": [0.0, 0.0, -64.0],
        "v6_torso_electronics_rack": [0.0, 0.0, 4.0],
        "v6_torso_neck_collar": [0.0, 0.0, 26.0],
        "v6_neck_pitch_clevis": [0.0, 0.0, 38.0],
        "v6_neck_roll_bridge": [0.0, 0.0, 50.0],
        "v6_wing_left_hub": [0.0, 32.0, 4.0],
        "v6_wing_left_paddle_black": [6.0, 62.0, 4.0],
        "v6_wing_left_sapphire_band": [12.0, 82.0, 4.0],
        "v6_wing_left_grip_tpu": [22.0, 74.0, 2.0],
        "v6_wing_right_hub": [0.0, -32.0, 4.0],
        "v6_wing_right_paddle_black": [6.0, -62.0, 4.0],
        "v6_wing_right_sapphire_band": [12.0, -82.0, 4.0],
        "v6_wing_right_grip_tpu": [22.0, -74.0, 2.0],
        "v6_tail_black_bar": [-52.0, 0.0, 26.0],
        "v6_tail_sapphire_tip": [-80.0, 0.0, 48.0],
        "v6_prop_gat_black": [0.0, 0.0, 118.0],
        "v6_prop_gat_cord": [0.0, 0.0, 128.0],
        "v6_prop_nest_dock": [-35.0, -30.0, -20.0],
        "v6_prop_scroll_ivory": [75.0, 0.0, 0.0],
        "v6_prop_scroll_band": [86.0, 0.0, 0.0],
        "v6_prop_skate_left_frame": [0.0, 28.0, -118.0],
        "v6_prop_skate_left_wheel": [0.0, 36.0, -132.0],
        "v6_prop_skate_right_frame": [0.0, -28.0, -118.0],
        "v6_prop_skate_right_wheel": [0.0, -36.0, -132.0],
    }
    if name in exp_map:
        return subsystem, role, chapter_group, exp_map[name]

    sgn = 1.0 if "left" in name else -1.0
    if "hip_roll_clevis" in name:
        ev = [0.0, sgn * 22.0, -28.0]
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
        "mpu6050_imu": [12.0, 26.0, 84.0],
        "usb_speaker_mic": [12.0, 30.0, 62.0],
        "vl53l0x_tof": [38.0, 14.0, 74.0],
        "ov5647_mini_cam": [26.0, -10.0, 74.0],
        "sk16_metal_iris": [46.0, -10.0, 74.0],
        "iris_micro_servo": [28.0, -36.0, 74.0],
        "battery_2s_850mah": [0.0, 0.0, -42.0],
        "ubec_5v0_8a": [46.0, 0.0, 4.0],
        "pca9685_16ch_pwm": [26.0, 0.0, 10.0],
        "wago_221_412_bay": [34.0, 0.0, 26.0],
        "neck_yaw_mg90s": [0.0, 0.0, 30.0],
        "neck_pitch_mg90s": [0.0, 0.0, 44.0],
        "head_roll_mg90s": [0.0, 0.0, 60.0],
        "tail_pitch_mg90s": [-32.0, 0.0, 14.0],
        "left_wing_pitch_mg90s": [0.0, 28.0, 4.0],
        "right_wing_pitch_mg90s": [0.0, -28.0, 4.0],
    }
    if b.name in explicit:
        return explicit[b.name]
    sgn = 1.0 if b.name.startswith("left_") else -1.0
    if "hip_roll" in b.name:
        return [0.0, sgn * 18.0, -18.0]
    if "hip_pitch" in b.name:
        return [0.0, sgn * 24.0, -34.0]
    if "knee" in b.name:
        return [0.0, sgn * 24.0, -54.0]
    if "ankle" in b.name:
        return [0.0, sgn * 24.0, -72.0]
    return [0.0, 0.0, 0.0]


# ======================================================================================
# 2. 30-Step Assembly Data (1:1 Match with ASSEMBLY_GUIDE_KO.md — ZERO Banned Words!)
# ======================================================================================

STEPS_DATA: list[dict[str, Any]] = [
    {
        "step": 1, "code": "01", "phase_ko": "벤치 세팅", "phase_en": "BENCH SETUP",
        "title_ko": "WAGO 221-412 원터치 전원 결선 & 5.0V 점퍼 확인",
        "title_en": "WAGO 221-412 Lever Splice & 5.0V Jumper Check",
        "instruction_ko": "Hobbywing 8A UBEC 측면 점퍼 캡이 `5.0V` 위치인지 확인한 뒤(6.0V 금지!), `WAGO 221-412` 주황색 레버를 올려 `XT30 Male` 리드와 UBEC 입력선을 빨강-빨강·검정-검정으로 끼우고 딸깍 닫습니다.",
        "instruction_en": "Verify the Hobbywing UBEC jumper sits on 5.0V, then lift the WAGO 221-412 orange levers, insert the XT30 Male lead and UBEC bare input wires (Red+Red, Black+Black), and snap shut.",
        "parts_used": ["wago_221_412_bay", "ubec_5v0_8a", "battery_2s_850mah"],
        "fasteners": ["2× WAGO 221-412", "5.0V 점퍼 캡"], "channels": [], "cli_cmd": None,
    },
    {
        "step": 2, "code": "02", "phase_ko": "벤치 세팅", "phase_en": "BENCH SETUP",
        "title_ko": "PCA9685 전 채널(CH 0..14) 1500 µs 영점 정렬",
        "title_en": "Center All 15 PWM Channels (1500 µs) Before Bolting",
        "instruction_ko": "UBEC 출력 #1을 `PCA9685` 초록 나사 단자대(`V+/GND`)에 M2 드라이버로 고정하고, 15개 서보를 `CH 0..14`에 꽂은 뒤 `--center-servos`로 모두 1500 µs 정중앙에 맞춥니다. `--test-channel`로 채널을 확인하며 #0~#14 라벨을 붙입니다.",
        "instruction_en": "Clamp UBEC Output #1 into the PCA9685 green terminal block with the M2 driver, plug all 15 servos into CH 0..14, and run --center-servos (1500 us) before bolting any horns.",
        "parts_used": ["pca9685_16ch_pwm", "pi_zero_2wh_sbc", "ubec_5v0_8a", "left_hip_roll_mg92b"],
        "fasteners": ["M2 드라이버", "라벨 스티커 #0..#14"], "channels": list(range(15)),
        "cli_cmd": "python3 deploy_v6_pca9685.py --center-servos && python3 deploy_v6_pca9685.py --test-channel 0",
    },
    {
        "step": 3, "code": "03", "phase_ko": "벤치 준비", "phase_en": "BENCH PREP",
        "title_ko": "MR52ZZ (2×5×2.5 mm) 베어링 8개 & M2 너트 압입",
        "title_en": "Hand-Press 8× MR52ZZ Bearings & Captive M2 Hex Nuts",
        "instruction_ko": "양다리 클레비스(6곳)와 목 짐벌 브릿지(2곳)의 `Ø5.15×2.6 mm` 시트에 `MR52ZZ` 베어링을 엄지로 압입해 `M2` 볼트와 0.00 mm 유격으로 밀착시키고, `4.2 mm` 육각 포켓에 `M2` 육각 너트를 미리 넣습니다.",
        "instruction_en": "Thumb-press 8x MR52ZZ (2.0x5.0x2.5mm) bearings into the Ø5.15mm leg/neck clevis seats for zero M2 radial play, and drop 4.0mm M2 hex nuts into the 4.2mm captive pockets.",
        "parts_used": ["v6_left_ankle_clevis", "v6_left_shin_mech", "v6_left_thigh_mech", "v6_neck_roll_bridge"],
        "fasteners": ["8× MR52ZZ (2 spare)", "M2 육각 너트 (4.0mm AF)"], "channels": [], "cli_cmd": None,
    },
    {
        "step": 4, "code": "04", "phase_ko": "좌측 다리", "phase_en": "LEFT LEG",
        "title_ko": "좌측 TPU 발바닥 & 발목 클레비스 (CH 3 MG92B)",
        "title_en": "Left TPU Sole & Ankle Clevis (CH 3 MG92B)",
        "instruction_ko": "`v6_left_foot_oval_tpu` 바닥 너트 포켓에 M2 너트 2개를 넣고 `v6_left_ankle_clevis`를 M2×8 볼트 2개로 체결한 뒤 `CH 3` (`left_ankle`) MG92B 영점 혼과 반대편 `MR52ZZ` 베어링 귀를 동축 결합합니다.",
        "instruction_en": "Bolt v6_left_ankle_clevis onto v6_left_foot_oval_tpu with 2x M2x8 screws and coaxially mate CH 3 (left_ankle MG92B) onto the horn + opposite MR52ZZ ear.",
        "parts_used": ["v6_left_foot_oval_tpu", "v6_left_ankle_clevis", "v6_left_foot_screw_trim", "left_ankle_mg92b"],
        "fasteners": ["M2×8 ×3", "MG92B 혼 나사", "1× MR52ZZ"], "channels": [3], "cli_cmd": None,
    },
    {
        "step": 5, "code": "05", "phase_ko": "좌측 다리", "phase_en": "LEFT LEG",
        "title_ko": "좌측 정강이 (36.35 mm) & 무릎 서보 (CH 2 MG92B)",
        "title_en": "Left Shin (36.35 mm) & Knee Servo (CH 2 MG92B)",
        "instruction_ko": "`v6_left_shin_mech` (`36.35 mm`) 하단에 `CH 3` 서보를 플랜지 M2 홀(`27.8 mm`)로 고정하고, 상단 역관절(`>`) 귀에 `CH 2` (`left_knee`) MG92B와 `3.55 mm` 비관통 `MR52ZZ` 베어링을 동축 결합합니다.",
        "instruction_en": "Mount CH 3 into v6_left_shin_mech (36.35mm) at exact 27.8mm flange holes, route the 3P JR plug up the 9.0x4.2mm slot, and mate CH 2 (left_knee MG92B).",
        "parts_used": ["v6_left_shin_mech", "v6_left_shin_screws_trim", "left_ankle_mg92b", "left_knee_mg92b"],
        "fasteners": ["M2×8 ×4", "1× MR52ZZ"], "channels": [2, 3], "cli_cmd": None,
    },
    {
        "step": 6, "code": "06", "phase_ko": "좌측 다리", "phase_en": "LEFT LEG",
        "title_ko": "좌측 허벅지 (36.35 mm) · 브라스 부싱 & 고관절 피치 (CH 1)",
        "title_en": "Left Thigh (36.35 mm), Brass Bushing & Hip Pitch (CH 1)",
        "instruction_ko": "`v6_left_thigh_mech` (`36.35 mm`) 무릎 외측에 `v6_left_knee_brass_bushing`과 피벗 트림을 끼우고, 상단 귀에 `CH 1` (`left_hip_pitch`) MG92B와 3번째 `MR52ZZ` 베어링을 동축 결합합니다.",
        "instruction_en": "Fit v6_left_knee_brass_bushing onto v6_left_thigh_mech (36.35mm) and mate CH 1 (left_hip_pitch MG92B) with the 3rd MR52ZZ idler bearing.",
        "parts_used": ["v6_left_thigh_mech", "v6_left_knee_brass_bushing", "v6_left_thigh_pivot_trim", "left_knee_mg92b", "left_hip_pitch_mg92b"],
        "fasteners": ["M2×8 ×4", "1× MR52ZZ"], "channels": [1, 2], "cli_cmd": None,
    },
    {
        "step": 7, "code": "07", "phase_ko": "좌측 다리", "phase_en": "LEFT LEG",
        "title_ko": "좌측 고관절 롤 클레비스 & 골반 롤 서보 (CH 0 MG92B)",
        "title_en": "Left Hip Roll Clevis & Servo (CH 0 MG92B)",
        "instruction_ko": "`v6_left_hip_roll_clevis`에 `CH 1` 고관절 피치 서보를 고정한 뒤, 전후 축(X축) 방향의 `CH 0` (`left_hip_roll`) MG92B 혼을 수직 기준 0°로 결합해 4자유도 좌측 다리를 완성합니다.",
        "instruction_en": "Fasten CH 1 to v6_left_hip_roll_clevis and mount CH 0 (left_hip_roll MG92B) along the fore-aft X axis at 0 deg neutral.",
        "parts_used": ["v6_left_hip_roll_clevis", "left_hip_pitch_mg92b", "left_hip_roll_mg92b"],
        "fasteners": ["M2×8 ×4", "M2 육각 너트 ×2"], "channels": [0, 1], "cli_cmd": None,
    },
    {
        "step": 8, "code": "08", "phase_ko": "좌측 다리", "phase_en": "LEFT LEG",
        "title_ko": "좌측 다리 4가닥 PWM 케이블 (CH 0..3) 연장 & 정리",
        "title_en": "Left Leg 4-Channel PWM Routing (CH 0..3)",
        "instruction_ko": "좌측 발목(`CH 3`)과 무릎(`CH 2`) 3핀 JR 플러그에 필요 시 `15 cm` 연장선을 끼워 관절이 완전히 굽혀져도 여유가 있도록 `9.0×4.2 mm` 배선 슬롯으로 올려 묶습니다.",
        "instruction_en": "Snap 15cm 3-pin JR extensions onto lower leg leads as needed, and route all 4 left-leg PWM plugs (CH 0..3) cleanly through the 9.0x4.2mm wire slots.",
        "parts_used": ["v6_left_shin_mech", "v6_left_thigh_mech", "v6_left_hip_roll_clevis", "left_hip_roll_mg92b", "left_ankle_mg92b"],
        "fasteners": ["15cm 3P 연장선 ×2", "라벨 #0..#3"], "channels": [0, 1, 2, 3], "cli_cmd": None,
    },
    {
        "step": 9, "code": "09", "phase_ko": "우측 다리", "phase_en": "RIGHT LEG",
        "title_ko": "우측 TPU 발바닥 & 발목 클레비스 (CH 7 MG92B)",
        "title_en": "Right TPU Sole & Ankle Clevis (CH 7 MG92B)",
        "instruction_ko": "좌측과 좌우 대칭으로 `v6_right_foot_oval_tpu`와 `v6_right_ankle_clevis`를 M2×8 볼트로 조립하고 `CH 7` (`right_ankle`) MG92B와 `MR52ZZ` 베어링을 동축 결합합니다.",
        "instruction_en": "Mirror Step 04 for the right foot: bolt v6_right_ankle_clevis onto v6_right_foot_oval_tpu and mate CH 7 (right_ankle MG92B) with its MR52ZZ ear.",
        "parts_used": ["v6_right_foot_oval_tpu", "v6_right_ankle_clevis", "v6_right_foot_screw_trim", "right_ankle_mg92b"],
        "fasteners": ["M2×8 ×3", "1× MR52ZZ"], "channels": [7], "cli_cmd": None,
    },
    {
        "step": 10, "code": "10", "phase_ko": "우측 다리", "phase_en": "RIGHT LEG",
        "title_ko": "우측 정강이 (36.35 mm) & 무릎 서보 (CH 6 MG92B)",
        "title_en": "Right Shin (36.35 mm) & Knee Servo (CH 6 MG92B)",
        "instruction_ko": "`v6_right_shin_mech` (`36.35 mm`)에 `CH 7` 서보를 장착하고, 상단 역관절(`>`) 귀에 `CH 6` (`right_knee`) MG92B와 `MR52ZZ` 베어링을 결합합니다.",
        "instruction_en": "Fasten CH 7 into v6_right_shin_mech (36.35mm) and coaxially mate CH 6 (right_knee MG92B) in reverse-angled > orientation.",
        "parts_used": ["v6_right_shin_mech", "v6_right_shin_screws_trim", "right_ankle_mg92b", "right_knee_mg92b"],
        "fasteners": ["M2×8 ×4", "1× MR52ZZ"], "channels": [6, 7], "cli_cmd": None,
    },
    {
        "step": 11, "code": "11", "phase_ko": "우측 다리", "phase_en": "RIGHT LEG",
        "title_ko": "우측 허벅지 (36.35 mm) · 브라스 부싱 & 고관절 피치 (CH 5)",
        "title_en": "Right Thigh (36.35 mm), Brass Bushing & Hip Pitch (CH 5)",
        "instruction_ko": "`v6_right_thigh_mech`에 `v6_right_knee_brass_bushing`을 끼우고 상단 귀에 `CH 5` (`right_hip_pitch`) MG92B와 6번째 `MR52ZZ` 베어링을 결합합니다.",
        "instruction_en": "Install v6_right_knee_brass_bushing onto v6_right_thigh_mech and mate CH 5 (right_hip_pitch MG92B) with the 6th MR52ZZ bearing.",
        "parts_used": ["v6_right_thigh_mech", "v6_right_knee_brass_bushing", "v6_right_thigh_pivot_trim", "right_knee_mg92b", "right_hip_pitch_mg92b"],
        "fasteners": ["M2×8 ×4", "1× MR52ZZ"], "channels": [5, 6], "cli_cmd": None,
    },
    {
        "step": 12, "code": "12", "phase_ko": "우측 다리", "phase_en": "RIGHT LEG",
        "title_ko": "우측 고관절 롤 (CH 4) & 우측 다리 케이블 (CH 4..7) 정리",
        "title_en": "Right Hip Roll (CH 4) & CH 4..7 Cable Routing",
        "instruction_ko": "`v6_right_hip_roll_clevis`에 `CH 5`와 `CH 4` (`right_hip_roll`) MG92B를 결합하고, 우측 다리 4가닥 PWM 케이블(`CH 4..7`)을 채널로 정리해 #4~#7 라벨을 확인합니다.",
        "instruction_en": "Complete the right 4-DoF leg by fastening CH 5 and CH 4 to v6_right_hip_roll_clevis and routing CH 4..7 leads cleanly up the leg channel.",
        "parts_used": ["v6_right_hip_roll_clevis", "right_hip_pitch_mg92b", "right_hip_roll_mg92b", "v6_right_thigh_mech"],
        "fasteners": ["M2×8 ×4", "15cm 3P 연장선 ×2", "라벨 #4..#7"], "channels": [4, 5, 6, 7], "cli_cmd": None,
    },
    {
        "step": 13, "code": "13", "phase_ko": "날개·꼬리", "phase_en": "WINGS & TAIL",
        "title_ko": "좌측 1축 C-아치 물방울 날개 & 사파이어 밴드 (CH 11)",
        "title_en": "Left 1-DoF C-Arch Teardrop Wing (CH 11 MG90S)",
        "instruction_ko": "`v6_wing_left_paddle_black`에 `v6_wing_left_sapphire_band`, 내측 `v6_wing_left_grip_tpu`, 원형 `v6_wing_left_hub`를 조립하고 `CH 11` MG90S 영점(`1500 µs`)에서 약 `+63°` (`+1.10 rad`) 각도로 혼을 끼웁니다.",
        "instruction_en": "Assemble v6_wing_left_paddle_black, sapphire band, TPU scroll grip, and hub; seat onto CH 11 MG90S at +1.10 rad midpoint so both swept-back HOME (+2.25) and tummy hug (+0.10) fit inside 180 deg.",
        "parts_used": ["v6_wing_left_hub", "v6_wing_left_paddle_black", "v6_wing_left_sapphire_band", "v6_wing_left_grip_tpu", "left_wing_pitch_mg90s"],
        "fasteners": ["M2×8 ×4", "MG90S 혼 나사"], "channels": [11], "cli_cmd": None,
    },
    {
        "step": 14, "code": "14", "phase_ko": "날개·꼬리", "phase_en": "WINGS & TAIL",
        "title_ko": "우측 1축 C-아치 물방울 날개 & 사파이어 밴드 (CH 12)",
        "title_en": "Right 1-DoF C-Arch Teardrop Wing (CH 12 MG90S)",
        "instruction_ko": "좌측과 정확히 대칭으로 `v6_wing_right_paddle_black`·`v6_wing_right_sapphire_band`·`v6_wing_right_grip_tpu`·`v6_wing_right_hub`를 조립하고 `CH 12` MG90S 중립(`+1.10 rad`)에 결합합니다.",
        "instruction_en": "Mirror Step 13 for the right winglet and seat onto CH 12 MG90S at +1.10 rad neutral midpoint.",
        "parts_used": ["v6_wing_right_hub", "v6_wing_right_paddle_black", "v6_wing_right_sapphire_band", "v6_wing_right_grip_tpu", "right_wing_pitch_mg90s"],
        "fasteners": ["M2×8 ×4", "MG90S 혼 나사"], "channels": [12], "cli_cmd": None,
    },
    {
        "step": 15, "code": "15", "phase_ko": "날개·꼬리", "phase_en": "WINGS & TAIL",
        "title_ko": "44° 각면 까치 꼬리 & 사파이어 팁 (CH 13 MG90S)",
        "title_en": "44° Faceted Magpie Tail & Sapphire Tip (CH 13 MG90S)",
        "instruction_ko": "`v6_tail_black_bar` 끝에 `v6_tail_sapphire_tip`을 결합하고, `CH 13` (`tail_pitch`) MG90S 영점 혼에 장착합니다. 이 꼬리는 후면 낙상 시 지렛대 자가 기립을 지원합니다.",
        "instruction_en": "Attach v6_tail_sapphire_tip to v6_tail_black_bar and mount on CH 13 (tail_pitch MG90S) at 0 deg neutral.",
        "parts_used": ["v6_tail_black_bar", "v6_tail_sapphire_tip", "tail_pitch_mg90s"],
        "fasteners": ["M2×8 ×3", "MG90S 혼 나사"], "channels": [13], "cli_cmd": None,
    },
    {
        "step": 16, "code": "16", "phase_ko": "조약돌 몸통", "phase_en": "PEBBLE TORSO",
        "title_ko": "하부 오트 크림 보울에 좌·우 다리 (CH 0, 4) 고정",
        "title_en": "Mount Left & Right Legs (CH 0, 4) into Lower Pebble Bowl",
        "instruction_ko": "무타공 오트 크림 하부 보울(`v6_torso_lower_bowl`) 내부의 좌·우 골반 롤 마운트에 완성된 양다리의 `CH 0` 및 `CH 4` MG92B를 M2 볼트와 내부 캡티브 너트로 단단히 고정합니다.",
        "instruction_en": "Secure CH 0 (left_hip_roll) and CH 4 (right_hip_roll) inside the spotless oat-cream v6_torso_lower_bowl using M2 screws and internal captive hex nuts.",
        "parts_used": ["v6_torso_lower_bowl", "left_hip_roll_mg92b", "right_hip_roll_mg92b"],
        "fasteners": ["M2×8 ×6", "M2 육각 너트 ×4"], "channels": [0, 4], "cli_cmd": None,
    },
    {
        "step": 17, "code": "17", "phase_ko": "조약돌 몸통", "phase_en": "PEBBLE TORSO",
        "title_ko": "4슬롯 전자 랙 체결 (`Ø5.2 mm` `+Z` 접근홀) & PCA9685·UBEC·WAGO 수납",
        "title_en": "Bolt Torso Rack (`Ø5.2 mm` `+Z` Bores) & Drop In PCA9685 · UBEC · WAGO",
        "instruction_ko": "먼저 `v6_torso_electronics_rack`을 보울 중앙에 놓고 UBEC 선반의 **`Ø5.2 mm` `+Z` 드라이버 접근홀(`(48.0, ±10.5)`)**로 M2×8 볼트 2개를 조여 랙을 고정한 뒤 `PCA9685`, `5.0V UBEC`(스위치 `ON`), `2× WAGO 221-412`를 수직 드롭인 장착합니다.",
        "instruction_en": "Anchor v6_torso_electronics_rack to v6_torso_lower_bowl first through the two Ø5.2mm +Z driver-access bores at (48.0, +-10.5), then drop in PCA9685, 5.0V UBEC (switch ON), and 2x WAGO 221-412.",
        "parts_used": ["v6_torso_lower_bowl", "v6_torso_electronics_rack", "pca9685_16ch_pwm", "ubec_5v0_8a", "wago_221_412_bay"],
        "fasteners": ["M2×8 ×2 (Ø5.2mm +Z 홀)", "수직 드롭인 0.00mm³"], "channels": [], "cli_cmd": None,
    },
    {
        "step": 18, "code": "18", "phase_ko": "조약돌 몸통", "phase_en": "PEBBLE TORSO",
        "title_ko": "PCA9685 5.0V 초록 단자대 체결 & 양다리(CH 0..7)·꼬리(CH 13) 꽂기",
        "title_en": "Wire PCA9685 Green Terminal & Plug CH 0..7 + CH 13",
        "instruction_ko": "`UBEC` 출력 #1이 `PCA9685` 초록 단자대(`V+/GND`)에 단단히 물려 있는지 확인하고, 좌측 다리(`CH 0..3`), 우측 다리(`CH 4..7`), 꼬리(`CH 13`)의 3핀 플러그를 색상에 맞춰 꽂습니다(주황/노랑=PWM 안쪽).",
        "instruction_en": "Verify UBEC Output #1 in the PCA9685 green terminal block and plug Left Leg (CH 0..3), Right Leg (CH 4..7), and Tail (CH 13) 3-pin leads (Yellow/Orange signal inward).",
        "parts_used": ["v6_torso_electronics_rack", "pca9685_16ch_pwm", "ubec_5v0_8a", "wago_221_412_bay", "tail_pitch_mg90s"],
        "fasteners": ["M2 드라이버", "9× 3P JR 플러그"], "channels": [0, 1, 2, 3, 4, 5, 6, 7, 13], "cli_cmd": None,
    },
    {
        "step": 19, "code": "19", "phase_ko": "조약돌 몸통", "phase_en": "PEBBLE TORSO",
        "title_ko": "좌·우 1축 물방울 날개 (CH 11, 12) 몸통 결합",
        "title_en": "Mount Left & Right Winglets (CH 11, 12) to Torso Flanks",
        "instruction_ko": "조약돌 좌·우 어깨 컵 안쪽에 `CH 11`·`CH 12` MG90S를 고정하고, 3핀 플러그를 `PCA9685` `CH 11`·`CH 12`에 꽂은 뒤 날개가 부드럽게 스윙되는지 확인합니다.",
        "instruction_en": "Fasten CH 11 and CH 12 MG90S inside the recessed pebble shoulder cups and plug both 3-pin leads into PCA9685 CH 11 and CH 12.",
        "parts_used": ["v6_torso_lower_bowl", "v6_wing_left_paddle_black", "v6_wing_right_paddle_black", "left_wing_pitch_mg90s", "right_wing_pitch_mg90s"],
        "fasteners": ["M2×8 ×4", "2× 3P JR 플러그"], "channels": [11, 12], "cli_cmd": None,
    },
    {
        "step": 20, "code": "20", "phase_ko": "3축 목", "phase_en": "3-DOF NECK",
        "title_ko": "3축 이중 지지 짐벌 목 (CH 8, 9, 10 + MR52ZZ 2개) 조립",
        "title_en": "Assemble 3-DOF Gimbal Neck (CH 8, 9, 10 + 2× MR52ZZ)",
        "instruction_ko": "`v6_torso_neck_collar`에 `CH 8` (`neck_yaw`)을 넣고, `v6_neck_pitch_clevis`, `CH 9` (`neck_pitch`), `MR52ZZ` 2개가 압입된 `v6_neck_roll_bridge`, `CH 10` (`head_roll`)을 순서대로 적층해 `PCA9685` `CH 8..10`에 꽂습니다.",
        "instruction_en": "Stack v6_torso_neck_collar, CH 8 (neck_yaw), v6_neck_pitch_clevis, CH 9 (neck_pitch), v6_neck_roll_bridge (2x MR52ZZ), and CH 10 (head_roll) and plug into PCA9685 CH 8..10.",
        "parts_used": ["v6_torso_neck_collar", "v6_neck_pitch_clevis", "v6_neck_roll_bridge", "neck_yaw_mg90s", "neck_pitch_mg90s", "head_roll_mg90s"],
        "fasteners": ["2× MR52ZZ", "M2×8 ×6", "3× 3P JR 플러그"], "channels": [8, 9, 10], "cli_cmd": None,
    },
    {
        "step": 21, "code": "21", "phase_ko": "라이카 헤드", "phase_en": "LEICA HEAD",
        "title_ko": "라이카 전면 페이스플레이트 · 실버 배럴 · SK16 조리개 · LED",
        "title_en": "Leica Faceplate, Knurled Silver Barrel, SK16 Iris & LED",
        "instruction_ko": "`v6_head_front_shell`에 `v6_head_faceplate`, `v6_head_lens_barrel`, `v6_head_lens_inner_hood`, `v6_head_aux_bezel`을 조립하고 `SK16` 10매 금속 조리개(`Ø26 mm`)와 `3mm` 에메랄드 LED를 안착시킵니다.",
        "instruction_en": "Assemble v6_head_faceplate, silver knurled lens barrel, inner hood, aux bezel, drop in the Ø26.0mm SK16 10-blade metal iris, and seat the 3mm emerald LED.",
        "parts_used": ["v6_head_front_shell", "v6_head_faceplate", "v6_head_lens_barrel", "v6_head_lens_inner_hood", "v6_head_aux_bezel", "sk16_metal_iris"],
        "fasteners": ["M2×6 ×4", "3mm LED (저항 내장)"], "channels": [], "cli_cmd": None,
    },
    {
        "step": 22, "code": "22", "phase_ko": "라이카 헤드", "phase_en": "LEICA HEAD",
        "title_ko": "GH-S37D (CH 14) 포크 레버 연결 & OV5647 5MP 카메라 장착",
        "title_en": "Mate GH-S37D (CH 14) Iris Lever & Mount OV5647 Camera",
        "instruction_ko": "`SK16` 측면 핀에 `v6_head_iris_lever` 포크 슬롯을 끼워 `GH-S37D` (`CH 14`) 서보 혼과 연결하고, 조리개 바로 뒤에 `OV5647` 5MP Pi Zero 미니 카메라를 고정합니다.",
        "instruction_en": "Slip the SK16 side pin into v6_head_iris_lever driven by GH-S37D (CH 14), then mount the OV5647 5MP mini camera directly behind the iris.",
        "parts_used": ["v6_head_front_shell", "sk16_metal_iris", "v6_head_iris_lever", "iris_micro_servo", "ov5647_mini_cam"],
        "fasteners": ["M2×6 ×4", "GH-S37D 혼 나사"], "channels": [14], "cli_cmd": None,
    },
    {
        "step": 23, "code": "23", "phase_ko": "라이카 헤드", "phase_en": "LEICA HEAD",
        "title_ko": "MPU6050 (0x68) · VL53L0X (0x29) · USB 스피커+마이크 수납",
        "title_en": "Mount MPU6050 IMU, VL53L0X ToF & Mini USB Audio",
        "instruction_ko": "우측 보조 베젤 뒤에 `VL53L0X` (`0x29`), 상단 수평 선반에 `MPU6050` (`0x68`), 하단 칸에 `Mini USB Speaker+Mic`를 넣고 4핀 암-암 듀폰선으로 I2C 스플리터에 연결합니다.",
        "instruction_en": "Seat VL53L0X (0x29) behind the aux bezel, MPU6050 (0x68) on the upper shelf, and Mini USB Speaker+Mic in the lower bay, linking I2C via 2.54mm female Dupont jumpers.",
        "parts_used": ["v6_head_front_shell", "vl53l0x_tof", "mpu6050_imu", "usb_speaker_mic"],
        "fasteners": ["M2×6 ×2", "4P F-F 듀폰 점퍼"], "channels": [], "cli_cmd": None,
    },
    {
        "step": 24, "code": "24", "phase_ko": "라이카 헤드", "phase_en": "LEICA HEAD",
        "title_ko": "후면 리드 `4× M2.5` 스탠드오프에 Pi Zero 2 WH 고정 & 22핀 CSI 결합",
        "title_en": "Mount Pi Zero 2 WH on 4× M2.5 Standoffs & Latch 22-Pin CSI Ribbon",
        "instruction_ko": "`v6_head_rear_lid`의 **`4× 58×23 mm` M2.5 스탠드오프**에 `Raspberry Pi Zero 2 WH` (공장 40핀 헤더)를 장착하고, `OV5647`의 좁은 `22핀` CSI 리본을 `-Y` 전용 굽힘 공간(`0.00 mm³` 간섭 검증)으로 체결합니다.",
        "instruction_en": "Mount Raspberry Pi Zero 2 WH onto the 4x 58x23mm M2.5 standoffs on v6_head_rear_lid and latch the dedicated 22-pin OV5647 CSI ribbon into its clear -Y bend zone.",
        "parts_used": ["v6_head_rear_lid", "pi_zero_2wh_sbc", "ov5647_mini_cam"],
        "fasteners": ["4× M2.5 스탠드오프", "22핀 CSI 리본"], "channels": [], "cli_cmd": None,
    },
    {
        "step": 25, "code": "25", "phase_ko": "최종 통합", "phase_en": "INTEGRATION",
        "title_ko": "헤드-목 결합 & I2C(Pin 1/3/5/6)·5V(Pin 4/9)·LED(Pin 37/39) 직결",
        "title_en": "Mate Head to Neck & Complete Plug-and-Play GPIO Links",
        "instruction_ko": "라이카 헤드를 `CH 10` (`head_roll`) 축에 결합한 뒤, 목 통로로 올라온 `I2C 4가닥(PCA9685 0x40)`·`UBEC #2(Pin 4/9)`·`CH 14 조리개선`·`GPIO26 LED(Pin 37/39)`·`USB OTG 오디오`를 손으로 꽂습니다.",
        "instruction_en": "Bolt the head onto CH 10 (head_roll), then plug I2C (Pins 1/3/5/6), UBEC #2 5.0V (Pins 4/9), CH 14 iris lead, GPIO26 LED (Pins 37/39), and USB OTG audio.",
        "parts_used": ["v6_head_front_shell", "v6_head_rear_lid", "v6_neck_roll_bridge", "pi_zero_2wh_sbc", "head_roll_mg90s"],
        "fasteners": ["M2×8 ×4", "단 8개 GPIO 핀 사용"], "channels": [10, 14], "cli_cmd": None,
    },
    {
        "step": 26, "code": "26", "phase_ko": "책상 소품", "phase_en": "DESK PROPS",
        "title_ko": "미니 갓 · 둥지 독 · 두루마리(98mm) · CLICK! 롤러스케이트 자석 압입",
        "title_en": "Press-Fit Ø6×2 mm N52 Magnets into Desk Ecosystem Props",
        "instruction_ko": "미니 갓(`v6_prop_gat_black`), 둥지 독(`v6_prop_nest_dock`), 두루마리(`98 mm`, `v6_prop_scroll_ivory`), `CLICK!` 인라인 스케이트(`v6_prop_skate_*`)에 `Ø6×2 mm` N52 자석을 극성에 맞춰 손으로 압입합니다.",
        "instruction_en": "Thumb-press Ø6x2mm N52 magnets into Mini-Gat, Nest Dock, 98mm Memo Scroll, and CLICK! snap-on inline roller-skates (4x TPU wheels).",
        "parts_used": ["v6_prop_gat_black", "v6_prop_gat_cord", "v6_prop_nest_dock", "v6_prop_scroll_ivory", "v6_prop_scroll_band", "v6_prop_skate_left_frame", "v6_prop_skate_left_wheel", "v6_prop_skate_right_frame", "v6_prop_skate_right_wheel"],
        "fasteners": ["20× Ø6×2 N52 자석", "M2×16 ×4 (바퀴 축)"], "channels": [], "cli_cmd": None,
    },
    {
        "step": 27, "code": "27", "phase_ko": "폐쇄 전 진단", "phase_en": "PRE-FLIGHT CHECK",
        "title_ko": "쉘 닫기 전 필수! `--check-wiring` I2C 3종·15채널·조리개 진단",
        "title_en": "Pre-Closure Diagnostic: I2C Scan, CH 0..14 & SK16 Shutter",
        "instruction_ko": "외장 쉘을 닫기 전 반드시 `--check-wiring`을 실행해 `PCA9685 (0x40)` · `MPU6050 (0x68)` · `VL53L0X (0x29)` 3개 I2C 인식, 15개 채널 테이블, `CH 14` `SK16` 셔터 개폐, `GPIO26` LED 점멸을 확인합니다.",
        "instruction_en": "Before closing the shells, run --check-wiring to confirm PCA9685 (0x40), MPU6050 (0x68), VL53L0X (0x29), all 15 channels, SK16 iris sweep, and GPIO26 emerald LED blink.",
        "parts_used": ["v6_torso_lower_bowl", "v6_torso_electronics_rack", "pca9685_16ch_pwm", "pi_zero_2wh_sbc", "mpu6050_imu", "vl53l0x_tof", "sk16_metal_iris"],
        "fasteners": ["I2C Bus 1 (0x40/0x68/0x29)"], "channels": list(range(15)),
        "cli_cmd": "python3 deploy_v6_pca9685.py --check-wiring --i2c-bus 1",
    },
    {
        "step": 28, "code": "28", "phase_ko": "외장 마감", "phase_en": "SHELL CLOSURE",
        "title_ko": "무타공 오트 크림 상부 돔 바닥 4개 드라이버 터널 (`M2×12`) 마감",
        "title_en": "Close Spotless Upper Dome via 4 Underside Screwdriver Tunnels",
        "instruction_ko": "`v6_torso_upper_dome`을 적도 인터로킹 립에 맞춰 얹고, 하부 보울 바닥면의 **4개 `Ø4.5 mm` 수직 드라이버 터널(`(47.5, ±18.5)`, `(-31.5, ±18.5)`)**로 `4× M2×12` 볼트를 위로 조여 무타공 외장을 완성합니다.",
        "instruction_en": "Seat v6_torso_upper_dome onto the lower bowl rabbet lip and tighten 4x M2x12 bolts upward through the 4 unobstructed Ø4.5mm underside clamshell tunnels (zero visible pebble holes!).",
        "parts_used": ["v6_torso_upper_dome", "v6_torso_lower_bowl", "v6_torso_neck_collar"],
        "fasteners": ["M2×12 ×4 (바닥 4터널)", "무타공 외장 마감"], "channels": [], "cli_cmd": None,
    },
    {
        "step": 29, "code": "29", "phase_ko": "외장 마감", "phase_en": "SHELL CLOSURE",
        "title_ko": "라이카 헤드 후면 리드 (`v6_head_rear_lid`) `4× M2×12` 마감",
        "title_en": "Close Leica Head Rear Lid (4× M2×12)",
        "instruction_ko": "내부 듀폰 배선과 `-Y` 측 `22핀` CSI 리본 굽힘 공간을 확인한 뒤 `v6_head_rear_lid`를 닫고 외곽 모서리 4곳(`(±45.0, ±16.8)`)에 `M2×12` 볼트를 체결합니다.",
        "instruction_en": "Verify clear 22-pin CSI bend & Dupont routing inside, close v6_head_rear_lid, and fasten 4x M2x12 corner screws at (+-45.0, +-16.8).",
        "parts_used": ["v6_head_front_shell", "v6_head_rear_lid", "pi_zero_2wh_sbc"],
        "fasteners": ["M2×12 ×4"], "channels": [], "cli_cmd": None,
    },
    {
        "step": 30, "code": "30", "phase_ko": "전원·첫 부팅", "phase_en": "FIRST BOOT",
        "title_ko": "바닥 배터리 삽입 · XT30 전원 ON · 도어 마감 · 첫 50Hz 자율 기립!",
        "title_en": "Insert 2S LiPo, Plug XT30 ON, Close Hatch & Launch 50 Hz AI",
        "instruction_ko": "두 다리 사이 바닥 `57.6×16.2 mm` 개구부로 `2S 850mAh LiPo`를 세워 넣고 노란 `XT30` 플러그를 꽂아 전원을 켠 뒤 `v6_torso_battery_door`를 `2× M2×6`으로 닫고 50 Hz IMU-only AI를 실행합니다!",
        "instruction_en": "Slide the 2S 850mAh LiPo into the 57.6x16.2mm underside bay, click yellow XT30 ON, close v6_torso_battery_door with 2x M2x6, and boot the 50 Hz IMU-only ONNX daemon!",
        "parts_used": ["v6_torso_lower_bowl", "v6_torso_battery_door", "battery_2s_850mah", "v6_torso_upper_dome", "v6_head_front_shell"],
        "fasteners": ["M2×6 ×2", "노란 XT30 ON/OFF"], "channels": list(range(15)),
        "cli_cmd": "python3 deploy_v6_pca9685.py --i2c-bus 1 --app bundle_v6/kkachi_v6.app",
    },
]


# ======================================================================================
# 3. Manifest Builder (`atlas_v6/data/atlas_manifest.json`)
# ======================================================================================

def build_atlas_manifest() -> dict[str, Any]:
    cad_man = json.loads((V6_DIR / "cad_v6_manifest.json").read_text(encoding="utf-8"))
    bought_list = build_v6_bought_components(P6)
    pivots = servo_joint_pivots(P6)

    printed_parts: list[dict[str, Any]] = []
    printed_body_count = 0
    for p in cad_man["parts"]:
        name = p["name"]
        stl_path = STL_DIR / f"{name}.stl"
        assert stl_path.exists(), f"Missing STL: {stl_path}"
        mesh = trimesh.load(stl_path, force="mesh")
        orig = np.array(p["local_origin_world_mm"], dtype=float)
        local_bounds = np.array(mesh.bounds, dtype=float)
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

    bought_parts: list[dict[str, Any]] = []
    for b in bought_list:
        stl_path = BOUGHT_DIR / f"{b.name}.stl"
        assert stl_path.exists(), f"Missing bought STL: {stl_path}"
        mesh = trimesh.load(stl_path, force="mesh")
        ctr_err = float(np.max(np.abs(mesh.bounds.mean(axis=0))))
        assert ctr_err < 0.05, f"Bought STL {b.name} not centered: {ctr_err}"
        ch = SERVO_PWM_CH.get(b.name)
        if b.name in BOUGHT_CALLOUTS:
            c_title, c_sub = BOUGHT_CALLOUTS[b.name]
        else:
            j_match = next(j for j in JOINT_SPECS if j["ch"] == ch)
            c_title = f"{j_match['model']} · CH {ch:02d}"
            c_sub = f"{j_match['label_en']} · 5.0V {j_match['torque_nm']:.2f} N·m PWM"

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
            "pwm_ch": ch,
            "explode_vec_mm": bought_explode_vec(b),
            "callout_title": c_title,
            "callout_sub": c_sub,
        })

    joints: list[dict[str, Any]] = []
    for js in JOINT_SPECS:
        piv, ax, _mdl = pivots[js["servo"]]
        joints.append({
            "ch": js["ch"],
            "name": js["name"],
            "servo_name": js["servo"],
            "model": js["model"],
            "torque_nm": js["torque_nm"],
            "label_ko": js["label_ko"],
            "label_en": js["label_en"],
            "pivot_mm": [round(float(v), 3) for v in piv],
            "axis": [round(float(v), 3) for v in ax],
            "rom_deg": [round(math.degrees(js["rom_rad"][0]), 1), round(math.degrees(js["rom_rad"][1]), 1)],
            "home_deg": round(math.degrees(js["home_rad"]), 1),
            "pulse_us": list(js["pulse_us"]),
            "group": js["group"],
            "cable_len_mm": js["cable_len_mm"],
        })
    joints.append({
        "ch": 14,
        "name": "sk16_iris",
        "servo_name": "iris_micro_servo",
        "model": "GH-S37D",
        "torque_nm": 0.06,
        "label_ko": "SK16 10매 금속 광학 조리개",
        "label_en": "SK16 10-Blade Optical Iris",
        "pivot_mm": [round(P6.head_center_x + P6.head_len_x * 0.5 + 1.0, 3), round(P6.main_lens_y, 3), round(P6.main_lens_z, 3)],
        "axis": [1.0, 0.0, 0.0],
        "rom_deg": [0.0, 90.0],
        "home_deg": 70.0,
        "pulse_us": [900, 2100],
        "group": "Optics",
        "cable_len_mm": 220,
    })

    bom_items: list[dict[str, Any]] = []
    bom_robot_krw = 0
    bom_all_in_krw = 0
    bom_stage1_krw = 0
    with (V6_DIR / "BOM_v6_LOWCOST.csv").open("r", encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            sub = int(row["subtotal_krw"])
            s1_sub = int(row["stage1_subtotal_krw"])
            is_rob = row["is_robot_part"].strip().lower() == "true"
            bom_all_in_krw += sub
            if is_rob:
                bom_robot_krw += sub
            bom_stage1_krw += s1_sub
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
                "is_robot_part": is_rob,
                "stage1_qty": int(row["stage1_qty"]),
                "stage1_subtotal_krw": s1_sub,
                "sourcing_channel": row["sourcing_channel"].strip(),
                "aliexpress_exact_search_keyword": row["aliexpress_exact_search_keyword"].strip(),
                "plug_and_play_connector_verification": row["plug_and_play_connector_verification"].strip(),
            })

    steps: list[dict[str, Any]] = []
    for st in STEPS_DATA:
        entry = dict(st)
        entry["image_url"] = f"/atlas_v6/assets/steps/step_{st['code']}.png"
        steps.append(entry)

    manifest: dict[str, Any] = {
        "schema": "kkachi-v6-atlas-manifest/1",
        "meta": {
            "name": "KKACHI-Droid v6.0",
            "edition": "Ultra-Low-Cost Plug-and-Play Edition (~₩155k)",
            "height_mm": 245.0,
            "head_width_mm": 105.6,
            "torso_width_mm": 99.6,
            "chibi_ratio": 1.06,
            "total_mass_g": 444.2,
            "bought_mass_g": 328.6,
            "printed_mass_g": 115.6,
            "printed_count": len(printed_parts),
            "printed_body_count": printed_body_count,
            "printed_props_count": len(printed_parts) - printed_body_count,
            "bought_count": len(bought_parts),
            "total_parts": len(printed_parts) + len(bought_parts),
            "voltage_v": 5.0,
            "leg_torque_nm": 0.30,
            "upper_torque_nm": 0.19,
            "bom_robot_krw": bom_robot_krw,
            "bom_all_in_krw": bom_all_in_krw,
            "bom_stage1_krw": bom_stage1_krw,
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
    print(f"[Manifest] Wrote {out_path} ({len(printed_parts)} printed + {len(bought_parts)} bought = {len(printed_parts)+len(bought_parts)} parts, robot={bom_robot_krw:,} KRW, all-in={bom_all_in_krw:,} KRW, stage1={bom_stage1_krw:,} KRW)")
    return manifest


# ======================================================================================
# 4. Detailed Composite MuJoCo XML Primitives for v6.0 Hardware & MR52ZZ Bearings
# ======================================================================================

def _fmt_rgba(rgba: tuple[float, float, float, float]) -> str:
    return f"{rgba[0]:.4f} {rgba[1]:.4f} {rgba[2]:.4f} {rgba[3]:.4f}"


def _box(pos: tuple[float, float, float], size_full: tuple[float, float, float], rgba: tuple[float, float, float, float]) -> str:
    return (
        f'<geom type="box" pos="{pos[0]*0.001:.5f} {pos[1]*0.001:.5f} {pos[2]*0.001:.5f}" '
        f'size="{size_full[0]*0.0005:.5f} {size_full[1]*0.0005:.5f} {size_full[2]*0.0005:.5f}" '
        f'rgba="{_fmt_rgba(rgba)}"/>'
    )


def _cyl(pos: tuple[float, float, float], radius_mm: float, height_mm: float, rgba: tuple[float, float, float, float],
         euler: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> str:
    return (
        f'<geom type="cylinder" pos="{pos[0]*0.001:.5f} {pos[1]*0.001:.5f} {pos[2]*0.001:.5f}" '
        f'euler="{euler[0]:.6f} {euler[1]:.6f} {euler[2]:.6f}" '
        f'size="{radius_mm*0.001:.5f} {height_mm*0.0005:.5f}" '
        f'rgba="{_fmt_rgba(rgba)}"/>'
    )


def bought_detail_xml(
    comp_name: str,
    size_mm: tuple[float, float, float],
    monochrome: bool = False,
    highlight: bool = False,
) -> list[str]:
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

    # 1. TowerPro MG92B (22.8 x 12.0 x 31.0) & MG90S (22.5 x 12.0 x 29.0) Micro Servos
    if comp_name.endswith("_mg92b") or comp_name == "mg92b_generic" or comp_name.endswith("_mg90s") or comp_name == "mg90s_generic":
        is_92 = ("mg92b" in comp_name)
        axis_target = 31.0 if is_92 else 29.0
        len_target = 22.8 if is_92 else 22.5
        offset_spline = 5.40 if is_92 else 5.25

        dims = [sx, sy, sz]
        ax_s = int(np.argmin([abs(d - axis_target) for d in dims]))
        ax_l = int(np.argmin([abs(d - len_target) if i != ax_s else 999.0 for i, d in enumerate(dims)]))
        ax_w = 3 - ax_s - ax_l

        if monochrome:
            body_col = dark_col
            cap_col = base_col
            horn_col = light_col
            metal_col = light_col
        else:
            body_col = (0.13, 0.14, 0.17, 1.0) if is_92 else (0.13, 0.25, 0.48, 1.0)
            cap_col = (0.20, 0.22, 0.26, 1.0) if is_92 else (0.18, 0.34, 0.62, 1.0)
            horn_col = (0.93, 0.92, 0.89, 1.0)
            metal_col = (0.76, 0.64, 0.32, 1.0) if is_92 else (0.74, 0.76, 0.78, 1.0)

        # Main servo case
        case_sz = [sx, sy, sz]
        case_sz[ax_s] = dims[ax_s] - 5.5
        case_pos = [0.0, 0.0, 0.0]
        case_pos[ax_s] = -2.2
        geoms.append(_box(tuple(case_pos), tuple(case_sz), body_col))

        # Mounting flange ears (protruding along ax_l)
        ear_sz = [sx, sy, sz]
        ear_sz[ax_l] = dims[ax_l] + 6.4
        ear_sz[ax_s] = 2.4
        ear_pos = [0.0, 0.0, 0.0]
        ear_pos[ax_s] = dims[ax_s] * 0.5 - 9.0
        geoms.append(_box(tuple(ear_pos), tuple(ear_sz), cap_col))

        # Gear crown + output spline + white servo horn at +offset_spline
        eul = (0.0, 0.0, 0.0)
        if ax_s == 0:
            eul = (0.0, math.pi * 0.5, 0.0)
        elif ax_s == 1:
            eul = (math.pi * 0.5, 0.0, 0.0)

        crown_pos = [0.0, 0.0, 0.0]
        crown_pos[ax_l] = offset_spline
        crown_pos[ax_s] = dims[ax_s] * 0.5 - 3.4
        geoms.append(_cyl(tuple(crown_pos), 5.6, 3.8, cap_col, euler=eul))

        spl_pos = list(crown_pos)
        spl_pos[ax_s] = dims[ax_s] * 0.5 - 0.8
        geoms.append(_cyl(tuple(spl_pos), 2.5, 2.2, metal_col, euler=eul))

        # White horn hub + arm
        horn_pos = list(crown_pos)
        horn_pos[ax_s] = dims[ax_s] * 0.5 + 0.6
        geoms.append(_cyl(tuple(horn_pos), 4.0, 1.4, horn_col, euler=eul))
        arm_sz = [3.6, 3.6, 3.6]
        arm_sz[ax_l] = 13.5
        arm_sz[ax_w] = 4.6
        arm_sz[ax_s] = 1.4
        arm_pos = list(horn_pos)
        arm_pos[ax_l] = offset_spline - 4.2
        geoms.append(_box(tuple(arm_pos), tuple(arm_sz), horn_col))
        return geoms

    # 2. PCA9685 16-Channel PWM Servo Driver (62.0 x 25.4 x 13.0)
    if comp_name == "pca9685_16ch_pwm":
        pcb_col = base_col if monochrome else (0.12, 0.30, 0.62, 1.0)
        term_col = accent_col if monochrome else (0.14, 0.56, 0.28, 1.0)
        hdr_y = light_col if monochrome else (0.86, 0.72, 0.16, 1.0)
        hdr_r = accent_col if monochrome else (0.78, 0.22, 0.20, 1.0)
        hdr_b = dark_col if monochrome else (0.12, 0.13, 0.15, 1.0)
        cap_col = dark_col if monochrome else (0.16, 0.18, 0.24, 1.0)
        dims = [sx, sy, sz]
        ax_t = int(np.argmin(dims))
        ax_l = int(np.argmax(dims))
        ax_w = 3 - ax_t - ax_l
        pcb_sz = [sx, sy, sz]
        pcb_sz[ax_t] = 1.8
        pcb_pos = [0.0, 0.0, 0.0]
        pcb_pos[ax_t] = -dims[ax_t] * 0.5 + 0.9
        geoms.append(_box(tuple(pcb_pos), tuple(pcb_sz), pcb_col))
        # Iconic Green V+/GND Screw Terminal Block along top edge
        t_sz = [0.0, 0.0, 0.0]
        t_sz[ax_l] = 10.6
        t_sz[ax_w] = 8.2
        t_sz[ax_t] = 9.8
        t_pos = [0.0, 0.0, 0.0]
        t_pos[ax_l] = -10.0
        t_pos[ax_w] = dims[ax_w] * 0.5 - 4.6
        t_pos[ax_t] = pcb_pos[ax_t] + 5.6
        geoms.append(_box(tuple(t_pos), tuple(t_sz), term_col))
        # Electrolytic capacitor cylinder beside terminal
        eul = (0.0, 0.0, 0.0)
        if ax_t == 0:
            eul = (0.0, math.pi * 0.5, 0.0)
        elif ax_t == 1:
            eul = (math.pi * 0.5, 0.0, 0.0)
        c_pos = [0.0, 0.0, 0.0]
        c_pos[ax_l] = 4.0
        c_pos[ax_w] = dims[ax_w] * 0.5 - 5.0
        c_pos[ax_t] = pcb_pos[ax_t] + 5.2
        geoms.append(_cyl(tuple(c_pos), 4.0, 9.0, cap_col, euler=eul))
        # 4x4 groups of 3-pin PWM headers (Yellow PWM / Red V+ / Black GND) along bottom edge
        for row_i, (r_col, w_off) in enumerate(((hdr_y, -1.5), (hdr_r, -4.5), (hdr_b, -7.5))):
            h_sz = [0.0, 0.0, 0.0]
            h_sz[ax_l] = 44.0
            h_sz[ax_w] = 2.4
            h_sz[ax_t] = 7.5
            h_pos = [0.0, 0.0, 0.0]
            h_pos[ax_w] = w_off
            h_pos[ax_t] = pcb_pos[ax_t] + 4.4
            geoms.append(_box(tuple(h_pos), tuple(h_sz), r_col))
        return geoms

    # 3. 2x WAGO 221-412 Transparent-Orange Lever-Nut Splice Bay (26.0 x 18.8 x 8.5)
    if comp_name == "wago_221_412_bay":
        clear_col = light_col if monochrome else (0.76, 0.78, 0.80, 0.85)
        lever_col = accent_col if monochrome else (0.92, 0.44, 0.10, 1.0)
        dims = [sx, sy, sz]
        ax_t = int(np.argmin(dims))
        ax_l = int(np.argmax(dims))
        ax_w = 3 - ax_t - ax_l
        for sgn in (-1.0, 1.0):
            housing_pos = [0.0, 0.0, 0.0]
            housing_pos[ax_l] = sgn * (dims[ax_l] * 0.255)
            h_sz = [0.0, 0.0, 0.0]
            h_sz[ax_l] = dims[ax_l] * 0.46
            h_sz[ax_w] = dims[ax_w] * 0.94
            h_sz[ax_t] = dims[ax_t] * 0.82
            geoms.append(_box(tuple(housing_pos), tuple(h_sz), clear_col))
            # Dual iconic orange lever latches on top face
            for sub in (-0.23, 0.23):
                lp = list(housing_pos)
                lp[ax_l] += sub * h_sz[ax_l]
                lp[ax_w] -= dims[ax_w] * 0.14
                lp[ax_t] += dims[ax_t] * 0.34
                lsz = [0.0, 0.0, 0.0]
                lsz[ax_l] = h_sz[ax_l] * 0.38
                lsz[ax_w] = dims[ax_w] * 0.56
                lsz[ax_t] = 2.6
                geoms.append(_box(tuple(lp), tuple(lsz), lever_col))
        return geoms

    # 4. Raspberry Pi Zero 2 WH (65 x 30 x 11.5)
    if comp_name == "pi_zero_2wh_sbc":
        pcb_col = base_col if monochrome else (0.10, 0.36, 0.20, 1.0)
        hdr_col = dark_col if monochrome else (0.09, 0.10, 0.12, 1.0)
        soc_col = light_col if monochrome else (0.68, 0.69, 0.72, 1.0)
        gold_col = light_col if monochrome else (0.76, 0.61, 0.25, 1.0)
        dims = [sx, sy, sz]
        ax_t = int(np.argmin(dims))
        ax_l = int(np.argmax(dims))
        ax_w = 3 - ax_t - ax_l
        pcb_sz = [sx, sy, sz]
        pcb_sz[ax_t] = 1.8
        pcb_pos = [0.0, 0.0, 0.0]
        pcb_pos[ax_t] = -dims[ax_t] * 0.5 + 0.9
        geoms.append(_box(tuple(pcb_pos), tuple(pcb_sz), pcb_col))
        hdr_sz = [0.0, 0.0, 0.0]
        hdr_sz[ax_l] = 51.0
        hdr_sz[ax_w] = 5.2
        hdr_sz[ax_t] = 8.4
        hdr_pos = [0.0, 0.0, 0.0]
        hdr_pos[ax_w] = dims[ax_w] * 0.5 - 3.6
        hdr_pos[ax_t] = pcb_pos[ax_t] + 5.0
        geoms.append(_box(tuple(hdr_pos), tuple(hdr_sz), hdr_col))
        pin_sz = list(hdr_sz)
        pin_sz[ax_l] = 49.0
        pin_sz[ax_w] = 3.0
        pin_sz[ax_t] = 1.6
        pin_pos = list(hdr_pos)
        pin_pos[ax_t] += 4.6
        geoms.append(_box(tuple(pin_pos), tuple(pin_sz), gold_col))
        soc_sz = [0.0, 0.0, 0.0]
        soc_sz[ax_l] = 13.0
        soc_sz[ax_w] = 13.0
        soc_sz[ax_t] = 2.0
        soc_pos = [0.0, 0.0, 0.0]
        soc_pos[ax_l] = -2.0
        soc_pos[ax_w] = -2.0
        soc_pos[ax_t] = pcb_pos[ax_t] + 1.8
        geoms.append(_box(tuple(soc_pos), tuple(soc_sz), soc_col))
        sd_sz = [0.0, 0.0, 0.0]
        sd_sz[ax_l] = 12.0
        sd_sz[ax_w] = 11.0
        sd_sz[ax_t] = 2.0
        sd_pos = [0.0, 0.0, 0.0]
        sd_pos[ax_l] = -dims[ax_l] * 0.5 + 7.5
        sd_pos[ax_w] = -3.0
        sd_pos[ax_t] = pcb_pos[ax_t] + 1.8
        geoms.append(_box(tuple(sd_pos), tuple(sd_sz), soc_col))
        csi_sz = [0.0, 0.0, 0.0]
        csi_sz[ax_l] = 4.2
        csi_sz[ax_w] = 17.0
        csi_sz[ax_t] = 2.2
        csi_pos = [0.0, 0.0, 0.0]
        csi_pos[ax_l] = dims[ax_l] * 0.5 - 2.3
        csi_pos[ax_t] = pcb_pos[ax_t] + 1.9
        geoms.append(_box(tuple(csi_pos), tuple(csi_sz), hdr_col))
        return geoms

    # 5. 2S 850mAh LiPo Battery (55 x 30 x 15.5)
    if comp_name == "battery_2s_850mah":
        wrap_col = base_col if monochrome else (0.14, 0.15, 0.18, 1.0)
        stripe_col = accent_col if monochrome else (0.16, 0.34, 0.68, 1.0)
        xt30_col = light_col if monochrome else (0.86, 0.68, 0.14, 1.0)
        dims = [sx, sy, sz]
        ax_l = int(np.argmax(dims))
        ax_t = int(np.argmin(dims))
        ax_w = 3 - ax_l - ax_t
        geoms.append(_box((0, 0, 0), (sx * 0.96, sy * 0.96, sz * 0.96), wrap_col))
        st_sz = [sx * 0.97, sy * 0.97, sz * 0.97]
        st_sz[ax_l] = dims[ax_l] * 0.36
        geoms.append(_box((0, 0, 0), tuple(st_sz), stripe_col))
        xt_pos = [0.0, 0.0, 0.0]
        xt_pos[ax_l] = dims[ax_l] * 0.5 + 3.0
        xt_sz = [6.0, 6.0, 6.0]
        xt_sz[ax_l] = 6.5
        xt_sz[ax_w] = 10.2
        xt_sz[ax_t] = 5.4
        geoms.append(_box(tuple(xt_pos), tuple(xt_sz), xt30_col))
        return geoms

    # 6. Hobbywing 5.0V 8A UBEC (42 x 22 x 11.5)
    if comp_name == "ubec_5v0_8a":
        case_col = dark_col if monochrome else (0.16, 0.17, 0.20, 1.0)
        rib_col = base_col if monochrome else (0.28, 0.30, 0.34, 1.0)
        jmp_col = accent_col if monochrome else (0.82, 0.22, 0.18, 1.0)
        dims = [sx, sy, sz]
        ax_l = int(np.argmax(dims))
        ax_t = int(np.argmin(dims))
        ax_w = 3 - ax_l - ax_t
        geoms.append(_box((0, 0, 0), (sx * 0.96, sy * 0.96, sz * 0.85), case_col))
        for k in range(-2, 3):
            r_pos = [0.0, 0.0, 0.0]
            r_pos[ax_l] = k * 7.0
            r_pos[ax_t] = dims[ax_t] * 0.44
            r_sz = [0.0, 0.0, 0.0]
            r_sz[ax_l] = 3.2
            r_sz[ax_w] = dims[ax_w] * 0.88
            r_sz[ax_t] = 1.6
            geoms.append(_box(tuple(r_pos), tuple(r_sz), rib_col))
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
        p_pos = [0.0, 0.0, 0.0]
        p_ax = (ax_t + 1) % 3
        p_pos[p_ax] = -14.8
        p_sz = [2.2, 2.2, 2.2]
        p_sz[p_ax] = 4.6
        geoms.append(_box(tuple(p_pos), tuple(p_sz), pin_col))
        return geoms

    # 8. OV5647 5MP Mini Camera (25 x 24 x 9.0)
    if comp_name == "ov5647_mini_cam":
        pcb_col = base_col if monochrome else (0.13, 0.44, 0.26, 1.0)
        lens_col = dark_col if monochrome else (0.11, 0.12, 0.14, 1.0)
        glass_col = light_col if monochrome else (0.05, 0.08, 0.16, 1.0)
        dims = [sx, sy, sz]
        ax_t = int(np.argmin(dims))
        ax_a, ax_b = [i for i in range(3) if i != ax_t]
        pcb_sz = [sx, sy, sz]
        pcb_sz[ax_t] = 1.6
        pcb_pos = [0.0, 0.0, 0.0]
        pcb_pos[ax_t] = -dims[ax_t] * 0.5 + 0.8
        geoms.append(_box(tuple(pcb_pos), tuple(pcb_sz), pcb_col))
        lc_sz = [0.0, 0.0, 0.0]
        lc_sz[ax_a] = 8.5
        lc_sz[ax_b] = 8.5
        lc_sz[ax_t] = 6.8
        lc_pos = [0.0, 0.0, 0.0]
        lc_pos[ax_t] = pcb_pos[ax_t] + 4.0
        geoms.append(_box(tuple(lc_pos), tuple(lc_sz), lens_col))
        eul = (0.0, 0.0, 0.0)
        if ax_t == 0:
            eul = (0.0, math.pi * 0.5, 0.0)
        elif ax_t == 1:
            eul = (math.pi * 0.5, 0.0, 0.0)
        lg_pos = list(lc_pos)
        lg_pos[ax_t] += 3.5
        geoms.append(_cyl(tuple(lg_pos), 3.4, 1.2, glass_col, euler=eul))
        return geoms

    # 9. GH-S37D Micro Iris Servo (20 x 8.5 x 17)
    if comp_name == "iris_micro_servo":
        body_col = dark_col if monochrome else (0.18, 0.20, 0.24, 1.0)
        horn_col = light_col if monochrome else (0.94, 0.94, 0.92, 1.0)
        geoms.append(_box((0, 0, 0), (sx * 0.92, sy * 0.94, sz * 0.92), body_col))
        dims = [sx, sy, sz]
        ax_l = int(np.argmax(dims))
        ax_m = 3 - ax_l - int(np.argmin(dims))
        hp = [0.0, 0.0, 0.0]
        hp[ax_l] = dims[ax_l] * 0.5 + 1.2
        hsz = [3.0, 3.0, 3.0]
        hsz[ax_m] = 10.0
        geoms.append(_box(tuple(hp), tuple(hsz), horn_col))
        return geoms

    # 10. GY-521 MPU6050 6-Axis IMU (21 x 16 x 3.5)
    if comp_name == "mpu6050_imu":
        pcb_col = accent_col if monochrome else (0.14, 0.34, 0.64, 1.0)
        ic_col = dark_col if monochrome else (0.09, 0.10, 0.12, 1.0)
        pin_col = light_col if monochrome else (0.80, 0.66, 0.24, 1.0)
        dims = [sx, sy, sz]
        ax_t = int(np.argmin(dims))
        ax_l = int(np.argmax(dims))
        ax_w = 3 - ax_t - ax_l
        pcb_sz = [sx, sy, sz]
        pcb_sz[ax_t] = 1.6
        geoms.append(_box((0, 0, 0), tuple(pcb_sz), pcb_col))
        ic_sz = [0.0, 0.0, 0.0]
        ic_sz[ax_l] = 4.2
        ic_sz[ax_w] = 4.2
        ic_sz[ax_t] = 1.2
        ic_pos = [0.0, 0.0, 0.0]
        ic_pos[ax_t] = 1.3
        geoms.append(_box(tuple(ic_pos), tuple(ic_sz), ic_col))
        p_sz = [0.0, 0.0, 0.0]
        p_sz[ax_l] = 19.0
        p_sz[ax_w] = 2.4
        p_sz[ax_t] = 2.2
        p_pos = [0.0, 0.0, 0.0]
        p_pos[ax_w] = -dims[ax_w] * 0.5 + 2.0
        p_pos[ax_t] = 1.6
        geoms.append(_box(tuple(p_pos), tuple(p_sz), pin_col))
        return geoms

    # 11. VL53L0X Laser ToF Sensor (13.3 x 10.5 x 3.0)
    if comp_name == "vl53l0x_tof":
        pcb_col = accent_col if monochrome else (0.36, 0.16, 0.50, 1.0)
        ic_col = dark_col if monochrome else (0.08, 0.08, 0.10, 1.0)
        pin_col = light_col if monochrome else (0.80, 0.66, 0.24, 1.0)
        dims = [sx, sy, sz]
        ax_t = int(np.argmin(dims))
        ax_l = int(np.argmax(dims))
        ax_w = 3 - ax_t - ax_l
        pcb_sz = [sx, sy, sz]
        pcb_sz[ax_t] = 1.5
        geoms.append(_box((0, 0, 0), tuple(pcb_sz), pcb_col))
        ic_sz = [0.0, 0.0, 0.0]
        ic_sz[ax_l] = 4.8
        ic_sz[ax_w] = 2.8
        ic_sz[ax_t] = 1.3
        ic_pos = [0.0, 0.0, 0.0]
        ic_pos[ax_t] = 1.3
        geoms.append(_box(tuple(ic_pos), tuple(ic_sz), ic_col))
        p_sz = [0.0, 0.0, 0.0]
        p_sz[ax_l] = 11.0
        p_sz[ax_w] = 2.2
        p_sz[ax_t] = 1.8
        p_pos = [0.0, 0.0, 0.0]
        p_pos[ax_w] = -dims[ax_w] * 0.5 + 1.8
        p_pos[ax_t] = 1.4
        geoms.append(_box(tuple(p_pos), tuple(p_sz), pin_col))
        return geoms

    # 12. USB Speaker + Mic Combo (28 x 20 x 11.0)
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

    geoms.append(_box((0, 0, 0), size_mm, base_col))
    return geoms


def mr52zz_bearing_xml(axis: str = "z", monochrome: bool = False, highlight: bool = False) -> list[str]:
    """MR52ZZ miniature double-shielded ball bearing (Ø5.0mm OD x Ø2.0mm exact M2 ID x 2.5mm thick)."""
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
        _cyl((0, 0, 0), 2.5, 2.5, outer_c, euler=eul),
        _cyl((0, 0, 0), 1.95, 2.6, shield_c, euler=eul),
        _cyl((0, 0, 0), 1.00, 2.7, bore_c, euler=eul),
    ]


# ======================================================================================
# 5. True-to-Scale Orthographic Parts Knolling (`knolling_parts.png`, 2200x1250 px)
# ======================================================================================

def _mat_to_quat_wxyz(R: np.ndarray) -> tuple[float, float, float, float]:
    tr = float(R[0, 0] + R[1, 1] + R[2, 2])
    if tr > 0.0:
        s = 2.0 * math.sqrt(tr + 1.0)
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    n = math.sqrt(w * w + x * x + y * y + z * z)
    return (w / n, x / n, y / n, z / n)


def _knolling_rot_for_printed(name: str, ext: tuple[float, float, float]) -> np.ndarray:
    rx_p90 = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], dtype=float)
    ry_p90 = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], dtype=float)
    rz_p90 = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], dtype=float)
    ry_m90 = np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0]], dtype=float)
    eye = np.eye(3, dtype=float)

    if name in ("v6_head_front_shell", "v6_head_rear_lid", "v6_head_faceplate",
                "v6_head_lens_barrel", "v6_head_lens_inner_hood", "v6_head_iris_blades",
                "v6_head_lens_glass", "v6_head_lens_glint", "v6_head_aux_bezel",
                "v6_head_aux_glass", "v6_head_power_led", "v6_head_iris_lever"):
        return rz_p90 @ ry_m90
    if name in ("v6_wing_left_paddle_black", "v6_wing_right_paddle_black",
                "v6_wing_left_hub", "v6_wing_right_hub",
                "v6_wing_left_sapphire_band", "v6_wing_right_sapphire_band",
                "v6_wing_left_grip_tpu", "v6_wing_right_grip_tpu",
                "v6_tail_black_bar", "v6_tail_sapphire_tip",
                "v6_prop_skate_left_wheel", "v6_prop_skate_right_wheel"):
        return rx_p90
    if name in ("v6_torso_upper_dome", "v6_torso_lower_bowl", "v6_torso_battery_door",
                "v6_torso_electronics_rack", "v6_torso_neck_collar", "v6_neck_pitch_clevis",
                "v6_neck_roll_bridge", "v6_prop_nest_dock", "v6_prop_gat_black",
                "v6_prop_gat_cord", "v6_prop_scroll_ivory", "v6_prop_scroll_band",
                "v6_left_foot_oval_tpu", "v6_right_foot_oval_tpu",
                "v6_prop_skate_left_frame", "v6_prop_skate_right_frame"):
        if name in ("v6_prop_scroll_ivory", "v6_prop_scroll_band"):
            return rz_p90
        return eye
    if "shin_mech" in name or "thigh_mech" in name or "ankle_clevis" in name or "hip_roll_clevis" in name:
        return rx_p90
    if "trim" in name or "bushing" in name:
        order = np.argsort(ext)
        if order[0] == 0:
            return ry_p90
        if order[0] == 1:
            return rx_p90
        return eye
    return eye


def _studio_knolling_rgba(name: str, material: str, orig_rgba: list[float]) -> tuple[float, float, float, float]:
    if material == "PETG_WARM_OAT_CREAM":
        return (0.85, 0.81, 0.75, 1.0)
    if material == "PETG_WARM_OAT_STONE":
        return (0.84, 0.81, 0.76, 1.0)
    if material == "PETG_WARM_IVORY":
        return (0.91, 0.89, 0.84, 1.0)
    if material in ("PETG_DEEP_SAPPHIRE", "PETG_ROYAL_SAPPHIRE"):
        return (0.14, 0.30, 0.64, 1.0)
    if material == "ALUMINUM_SATIN_SILVER":
        return (0.76, 0.76, 0.74, 1.0)
    if material == "SATIN_SILVER_M2":
        return (0.64, 0.66, 0.70, 1.0)
    if material == "BRASS_GOLD_BUSHING":
        return (0.76, 0.61, 0.32, 1.0)
    if material == "EMERALD_LED":
        return (0.18, 0.86, 0.42, 1.0)
    if material == "TPU_85A_CHARCOAL":
        return (0.20, 0.21, 0.24, 1.0)
    if material in ("PETG_MATTE_BLACK", "PETG_CHARCOAL_METAL", "ANODIZED_BLACK", "GUNMETAL_DARK"):
        return (0.14, 0.15, 0.17, 1.0)
    if material in ("OPTICAL_GLASS_DEEP", "TOF_IR_GLASS", "GUNMETAL_IRIS_DARK"):
        return (0.09, 0.11, 0.15, 1.0)
    return (float(orig_rgba[0]), float(orig_rgba[1]), float(orig_rgba[2]), 1.0)


def load_mono_font(size_px: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = [
        "/System/Library/Fonts/Menlo.ttc",
        "/System/Library/Fonts/SFNSMono.ttf",
        "/System/Library/Fonts/Supplemental/Courier New Bold.ttf",
        "/Library/Fonts/Arial.ttf",
    ]
    for path in candidates:
        if pathlib.Path(path).exists():
            try:
                return ImageFont.truetype(path, size_px)
            except Exception:
                pass
    return ImageFont.load_default()


def render_knolling_parts(manifest: dict[str, Any]) -> pathlib.Path:
    """Renders ALL 56 printed STLs + 14 PWM servos + 11 electronics/optics/WAGO modules + 10 MR52ZZ bearings."""
    t0 = time.time()
    out_w, out_h = 2200, 1250
    ss = 2
    rw, rh = out_w * ss, out_h * ss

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

    def make_bought_flat(name: str, raw_dims: tuple[float, float, float], yaw_deg: float = 0.0) -> dict[str, Any]:
        s = sorted(raw_dims)
        sz, sy, sx = s[0], s[1], s[2]
        th = math.radians(yaw_deg)
        w_rot = abs(sx * math.cos(th)) + abs(sy * math.sin(th))
        h_rot = abs(sx * math.sin(th)) + abs(sy * math.cos(th))
        return {
            "kind": "bought", "name": name, "comp": name, "size_mm": (sx, sy, sz),
            "yaw_rad": th, "w_mm": w_rot, "h_mm": h_rot, "z_mm": sz,
        }

    row1 = [
        stl_items["v6_prop_nest_dock"],
        stl_items["v6_torso_upper_dome"],
        stl_items["v6_torso_lower_bowl"],
        stl_items["v6_head_front_shell"],
        stl_items["v6_head_rear_lid"],
        stl_items["v6_head_faceplate"],
        stl_items["v6_prop_gat_black"],
    ]
    row2 = [
        stl_items["v6_wing_left_paddle_black"],
        stl_items["v6_wing_right_paddle_black"],
        stl_items["v6_prop_skate_left_frame"],
        stl_items["v6_prop_skate_right_frame"],
        stl_items["v6_left_foot_oval_tpu"],
        stl_items["v6_right_foot_oval_tpu"],
        stl_items["v6_torso_electronics_rack"],
        stl_items["v6_torso_battery_door"],
        stl_items["v6_prop_scroll_ivory"],
        stl_items["v6_tail_black_bar"],
    ]
    row3 = [
        stl_items["v6_left_shin_mech"],
        stl_items["v6_right_shin_mech"],
        stl_items["v6_left_thigh_mech"],
        stl_items["v6_right_thigh_mech"],
        stl_items["v6_left_ankle_clevis"],
        stl_items["v6_right_ankle_clevis"],
        stl_items["v6_neck_roll_bridge"],
        stl_items["v6_torso_neck_collar"],
        stl_items["v6_neck_pitch_clevis"],
        stl_items["v6_head_lens_barrel"],
        stl_items["v6_head_lens_inner_hood"],
        stl_items["v6_head_iris_blades"],
        stl_items["v6_head_lens_glass"],
        stl_items["v6_prop_gat_cord"],
        stl_items["v6_tail_sapphire_tip"],
        stl_items["v6_wing_left_sapphire_band"],
        stl_items["v6_wing_right_sapphire_band"],
        stl_items["v6_wing_left_hub"],
        stl_items["v6_wing_right_hub"],
    ]
    row4 = [
        make_bought_flat("pi_zero_2wh_sbc", (65.0, 30.0, 11.5)),
        make_bought_flat("pca9685_16ch_pwm", (62.0, 25.4, 13.0)),
        make_bought_flat("battery_2s_850mah", (55.0, 30.0, 15.5)),
        make_bought_flat("ubec_5v0_8a", (42.0, 22.0, 11.5)),
        make_bought_flat("wago_221_412_bay", (26.0, 18.8, 8.5)),
        make_bought_flat("usb_speaker_mic", (28.0, 20.0, 11.0)),
        make_bought_flat("sk16_metal_iris", (26.0, 26.0, 4.8)),
        make_bought_flat("ov5647_mini_cam", (25.0, 24.0, 9.0)),
        make_bought_flat("mpu6050_imu", (21.0, 16.0, 3.5)),
        make_bought_flat("vl53l0x_tof", (13.3, 10.5, 3.0)),
        make_bought_flat("iris_micro_servo", (20.0, 8.5, 17.0)),
        stl_items["v6_prop_skate_left_wheel"],
        stl_items["v6_prop_skate_right_wheel"],
        stl_items["v6_head_aux_bezel"],
        stl_items["v6_head_aux_glass"],
        stl_items["v6_prop_scroll_band"],
    ]
    # Row 5: Iconic regimented line of 8x MG92B + 6x MG90S servos tilted at 10 deg
    row5 = []
    for i in range(1, 9):
        row5.append({
            "kind": "bought", "name": f"mg92b_knoll_{i:02d}", "comp": "mg92b_generic",
            "size_mm": (22.8, 12.0, 31.0), "yaw_rad": math.radians(10.0),
            "w_mm": 22.8 * math.cos(math.radians(10.0)) + 12.0 * math.sin(math.radians(10.0)) + 6.4,
            "h_mm": 22.8 * math.sin(math.radians(10.0)) + 12.0 * math.cos(math.radians(10.0)) + 4.0,
            "z_mm": 31.0,
        })
    for i in range(1, 7):
        row5.append({
            "kind": "bought", "name": f"mg90s_knoll_{i:02d}", "comp": "mg90s_generic",
            "size_mm": (22.5, 12.0, 29.0), "yaw_rad": math.radians(10.0),
            "w_mm": 22.5 * math.cos(math.radians(10.0)) + 12.0 * math.sin(math.radians(10.0)) + 6.4,
            "h_mm": 22.5 * math.sin(math.radians(10.0)) + 12.0 * math.cos(math.radians(10.0)) + 4.0,
            "z_mm": 29.0,
        })
    row6 = [
        stl_items["v6_left_shin_screws_trim"],
        stl_items["v6_right_shin_screws_trim"],
        stl_items["v6_left_foot_screw_trim"],
        stl_items["v6_right_foot_screw_trim"],
        stl_items["v6_left_thigh_pivot_trim"],
        stl_items["v6_right_thigh_pivot_trim"],
        stl_items["v6_left_hip_roll_clevis"],
        stl_items["v6_right_hip_roll_clevis"],
        stl_items["v6_left_knee_brass_bushing"],
        stl_items["v6_right_knee_brass_bushing"],
        stl_items["v6_wing_left_grip_tpu"],
        stl_items["v6_wing_right_grip_tpu"],
        stl_items["v6_head_iris_lever"],
        stl_items["v6_head_lens_glint"],
        stl_items["v6_head_power_led"],
    ] + [
        {"kind": "bearing", "name": f"mr52zz_{k:02d}", "w_mm": 5.0, "h_mm": 5.0, "z_mm": 2.5}
        for k in range(1, 11)
    ]

    rows = [row1, row2, row3, row4, row5, row6]
    placed_printed = {it["name"] for r in rows for it in r if it["kind"] == "printed"}
    missing = set(printed_by_name.keys()) - placed_printed
    assert not missing, f"Missing printed STLs in knolling: {missing}"
    assert len(placed_printed) == 56

    gap_x = 12.5
    gap_y = 18.0
    row_widths = [sum(it["w_mm"] for it in r) + gap_x * (len(r) - 1) for r in rows]
    row_heights = [max(it["h_mm"] for it in r) for r in rows]
    total_w_mm = max(row_widths)
    total_h_mm = sum(row_heights) + gap_y * (len(rows) - 1)

    usable_w_px = out_w - 190.0
    usable_h_px = out_h - 210.0
    px_per_mm = min(usable_w_px / total_w_mm, usable_h_px / total_h_mm)
    fovy_mm = out_h / px_per_mm

    y_cursor = total_h_mm * 0.5 + 14.0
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
                inner = "\n      ".join(mr52zz_bearing_xml("z", monochrome=False))
                body_xmls.append(
                    f'<body name="kb_{it["name"]}" pos="{xc*0.001:.5f} {yc*0.001:.5f} {zc*0.001:.5f}">\n      {inner}\n    </body>'
                )
            x_cursor += it["w_mm"] + gap_x
        y_cursor -= (rh_mm + gap_y)

    xml = f"""<mujoco model="kkachi_v6_knolling">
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
    dep_fg = np.where(fg, dep, 1.2)
    dep_blur = gaussian_filter(dep_fg, sigma=5.0)
    cavity = np.clip((dep_fg - dep_blur) * 18.0, 0.0, 0.28) * fg
    rgb_f = rgb.astype(np.float32) * (1.0 - cavity[:, :, None])

    alpha_f = fg.astype(np.float32)
    sh_tight = gaussian_filter(np.roll(np.roll(alpha_f, 4, axis=0), 2, axis=1), sigma=4.0) * 0.20
    sh_soft = gaussian_filter(np.roll(np.roll(alpha_f, 15, axis=0), 11, axis=1), sigma=14.0) * 0.22
    shadow = np.clip(sh_tight + sh_soft, 0.0, 0.36) * (1.0 - alpha_f)

    paper = np.zeros((rh, rw, 3), dtype=np.float32)
    paper[:, :, 0], paper[:, :, 1], paper[:, :, 2] = PAPER_RGB
    shadow_tint = np.array([120.0, 117.0, 110.0], dtype=np.float32)
    bg = paper * (1.0 - shadow[:, :, None]) + shadow_tint[None, None, :] * shadow[:, :, None]

    comp = np.where(fg[:, :, None], np.clip(rgb_f, 0, 255), bg).astype(np.uint8)
    img = Image.fromarray(comp, mode="RGB").resize((out_w, out_h), Image.Resampling.LANCZOS)

    draw = ImageDraw.Draw(img)
    bar_px = round(100.0 * px_per_mm)
    right_margin = max(84, min(140, int(round((out_w - total_w_mm * px_per_mm) * 0.5))))
    bar_x2 = out_w - right_margin
    bar_x1 = bar_x2 - bar_px
    bar_y = out_h - 68
    line_col = (115, 112, 105)
    draw.line([(bar_x1, bar_y), (bar_x2, bar_y)], fill=line_col, width=2)
    draw.line([(bar_x1, bar_y - 7), (bar_x1, bar_y)], fill=line_col, width=2)
    draw.line([(bar_x2, bar_y - 7), (bar_x2, bar_y)], fill=line_col, width=2)

    font = load_mono_font(16)
    tb = draw.textbbox((0, 0), "100 MM", font=font)
    lw, lh = tb[2] - tb[0], tb[3] - tb[1]
    draw.text((bar_x1 - lw - 16, bar_y - lh // 2 - 4), "100 MM", fill=SUBTLE_INK_RGB, font=font)
    caption_left = "56 PRINTED STLS · 8 MG92B + 6 MG90S + GH-S37D · 10 MODULES · 10 MR52ZZ — 1:1 SCALE"
    draw.text((right_margin, bar_y - lh // 2 - 4), caption_left, fill=(138, 135, 128), font=load_mono_font(14))

    ASSETS_DIR.mkdir(parents=True, exist_ok=True)
    out_path = ASSETS_DIR / "knolling_parts.png"
    img.save(out_path, optimize=True)
    print(f"[Knolling Parts] Saved {out_path} ({out_w}x{out_h}, px_per_mm={px_per_mm:.3f}, 100mm={bar_px}px, {time.time()-t0:.1f}s)")
    return out_path


# ======================================================================================
# 6. True-to-Scale Fasteners, MR52ZZ & WAGO 221-412 Knolling (`knolling_fasteners.png`)
# ======================================================================================

def _draw_screw_2x(canvas: np.ndarray, cx: float, y_top: float, length_mm: float, ppm: float, finish: str) -> None:
    h_img, w_img, _ = canvas.shape
    head_w = 3.6 * ppm
    head_h = 1.45 * ppm
    shaft_w = 2.0 * ppm
    shaft_h = length_mm * ppm

    if finish == "silver":
        c_dark = np.array([108, 112, 118], dtype=np.float32)
        c_mid = np.array([178, 182, 188], dtype=np.float32)
        c_hi = np.array([232, 235, 240], dtype=np.float32)
    else:
        c_dark = np.array([24, 25, 28], dtype=np.float32)
        c_mid = np.array([56, 58, 64], dtype=np.float32)
        c_hi = np.array([108, 112, 122], dtype=np.float32)

    def paint_rect(x0: float, y0: float, x1: float, y1: float, threaded: bool = False, domed: bool = False) -> None:
        ix0, ix1 = max(0, int(math.floor(x0))), min(w_img, int(math.ceil(x1)))
        iy0, iy1 = max(0, int(math.floor(y0))), min(h_img, int(math.ceil(y1)))
        if ix1 <= ix0 or iy1 <= iy0:
            return
        xs = np.arange(ix0, ix1, dtype=np.float32) + 0.5
        ys = np.arange(iy0, iy1, dtype=np.float32) + 0.5
        u = (xs - 0.5 * (x0 + x1)) / max(0.5 * (x1 - x0), 1.0)
        v = (ys - y0) / max(y1 - y0, 1.0)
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
            shade = shade * (0.84 + 0.16 * np.sin(phase))
        t_low = np.clip(shade / 0.72, 0.0, 1.0)[:, :, None]
        t_hi = np.clip((shade - 0.72) / 0.45, 0.0, 1.0)[:, :, None]
        col = (c_dark * (1.0 - t_low) + c_mid * t_low) * (1.0 - t_hi) + c_hi * t_hi
        edge = np.clip((np.abs(u_grid) - 0.80) / 0.20, 0.0, 1.0)[:, :, None]
        col = col * (1.0 - 0.28 * edge)
        canvas[iy0:iy1, ix0:ix1] = np.where(mask[:, :, None], col, canvas[iy0:iy1, ix0:ix1])

    paint_rect(cx - head_w * 0.5, y_top, cx + head_w * 0.5, y_top + head_h, threaded=False, domed=True)
    paint_rect(cx - shaft_w * 0.5, y_top + head_h - 0.5, cx + shaft_w * 0.5, y_top + head_h + shaft_h, threaded=True, domed=False)


def _draw_hex_nut_2x(canvas: np.ndarray, cx: float, cy: float, ppm: float) -> None:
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
    ax, ay = np.abs(xs), np.abs(ys)
    hex_d = np.maximum(ay, ax * 0.8660254 + ay * 0.5)
    mask = (hex_d <= r_in) & (r >= r_bore)
    lum = 192.0 - 28.0 * (xs + ys) / max(r_out, 1.0)
    chamfer = np.clip((r - r_in * 0.82) / max(r_out - r_in * 0.82, 1.0), 0.0, 1.0)
    lum -= 35.0 * chamfer
    lum -= 52.0 * np.exp(-((r - r_bore * 1.18) / (0.28 * ppm)) ** 2)
    lum = np.clip(lum, 55, 238)
    col = np.stack([lum * 0.99, lum * 1.0, lum * 1.02], axis=-1)
    canvas[iy0:iy1, ix0:ix1] = np.where(mask[:, :, None], col, canvas[iy0:iy1, ix0:ix1])


def _draw_mr52zz_2x(canvas: np.ndarray, cx: float, cy: float, ppm: float) -> None:
    """Renders exact MR52ZZ double-shielded bearing (Ø5.0mm OD x Ø2.0mm exact M2 ID)."""
    h_img, w_img, _ = canvas.shape
    r_od = 2.5 * ppm
    r_sh_out = 2.02 * ppm
    r_sh_in = 1.48 * ppm
    r_id = 1.00 * ppm
    pad = int(math.ceil(r_od + 2))
    ix0, ix1 = max(0, int(cx - pad)), min(w_img, int(cx + pad + 1))
    iy0, iy1 = max(0, int(cy - pad)), min(h_img, int(cy + pad + 1))
    xs = (np.arange(ix0, ix1, dtype=np.float32) + 0.5 - cx)[None, :]
    ys = (np.arange(iy0, iy1, dtype=np.float32) + 0.5 - cy)[:, None]
    r = np.hypot(xs, ys)
    ang = np.arctan2(ys, xs)
    mask = (r <= r_od) & (r >= r_id)
    aniso = 22.0 * np.cos(2.0 * (ang + 0.6)) - 18.0 * (xs + ys) / max(r_od, 1.0)
    lum = np.full_like(r, 198.0) + aniso
    lum = np.where((r < r_sh_out) & (r > r_sh_in), 126.0 + 0.6 * aniso, lum)
    groove = (np.abs(r - r_sh_out) < 0.18 * ppm) | (np.abs(r - r_sh_in) < 0.16 * ppm) | (r > r_od - 0.15 * ppm)
    lum = np.where(groove, 58.0, lum)
    lum = np.clip(lum, 45, 245)
    col = np.stack([lum * 0.98, lum * 1.0, lum * 1.03], axis=-1)
    canvas[iy0:iy1, ix0:ix1] = np.where(mask[:, :, None], col, canvas[iy0:iy1, ix0:ix1])


def _draw_wago221_2x(canvas: np.ndarray, cx: float, cy: float, ppm: float) -> None:
    """Renders exact top-down WAGO 221-412 2-port lever-nut (13.1 x 18.6 mm) w/ clear shell & dual orange levers!"""
    h_img, w_img, _ = canvas.shape
    w_px = 13.1 * ppm
    h_px = 18.6 * ppm
    ix0, ix1 = max(0, int(cx - w_px * 0.5)), min(w_img, int(cx + w_px * 0.5))
    iy0, iy1 = max(0, int(cy - h_px * 0.5)), min(h_img, int(cy + h_px * 0.5))
    if ix1 <= ix0 or iy1 <= iy0:
        return
    # Translucent clear polycarbonate housing
    xs = (np.arange(ix0, ix1, dtype=np.float32) + 0.5 - cx)[None, :]
    ys = (np.arange(iy0, iy1, dtype=np.float32) + 0.5 - cy)[:, None]
    u = xs / (w_px * 0.5)
    v = ys / (h_px * 0.5)
    col = np.zeros((iy1 - iy0, ix1 - ix0, 3), dtype=np.float32)
    # Frosted clear housing base
    base = 216.0 - 16.0 * (u * 0.5 + v * 0.5)
    col[:, :, 0] = base * 0.98
    col[:, :, 1] = base * 0.99
    col[:, :, 2] = base * 1.01
    # Copper busbar visible inside lower half
    copper = (np.abs(u) < 0.74) & (v > 0.18) & (v < 0.70)
    col[copper] = np.array([186.0, 128.0, 82.0], dtype=np.float32)
    # Twin iconic WAGO bright-orange levers in upper 62%
    lever_l = (u > -0.82) & (u < -0.10) & (v > -0.86) & (v < 0.24)
    lever_r = (u > 0.10) & (u < 0.82) & (v > -0.86) & (v < 0.24)
    levers = lever_l | lever_r
    lev_shade = np.clip(1.0 - 0.18 * (v + 0.4), 0.72, 1.08)
    col[:, :, 0] = np.where(levers, np.clip(236.0 * lev_shade, 0, 255), col[:, :, 0])
    col[:, :, 1] = np.where(levers, np.clip(104.0 * lev_shade, 0, 255), col[:, :, 1])
    col[:, :, 2] = np.where(levers, np.clip(28.0 * lev_shade, 0, 255), col[:, :, 2])
    # Crisp perimeter housing outline
    border = (np.abs(u) > 0.92) | (np.abs(v) > 0.94)
    col[border] = np.array([112.0, 110.0, 106.0], dtype=np.float32)
    canvas[iy0:iy1, ix0:ix1] = col


def _draw_magnet_2x(canvas: np.ndarray, cx: float, cy: float, ppm: float) -> None:
    h_img, w_img, _ = canvas.shape
    r_od = 3.0 * ppm
    pad = int(math.ceil(r_od + 2))
    ix0, ix1 = max(0, int(cx - pad)), min(w_img, int(cx + pad + 1))
    iy0, iy1 = max(0, int(cy - pad)), min(h_img, int(cy + pad + 1))
    xs = (np.arange(ix0, ix1, dtype=np.float32) + 0.5 - cx)[None, :]
    ys = (np.arange(iy0, iy1, dtype=np.float32) + 0.5 - cy)[:, None]
    r = np.hypot(xs, ys)
    mask = r <= r_od
    lum = 212.0 - 26.0 * (xs * 0.8 + ys * 0.9) / max(r_od, 1.0)
    lum = np.where(r > r_od * 0.84, lum - 36.0, lum)
    lum = np.where(r > r_od * 0.94, 84.0, lum)
    lum = np.clip(lum, 65, 248)
    col = np.stack([lum * 1.01, lum * 1.0, lum * 0.97], axis=-1)
    canvas[iy0:iy1, ix0:ix1] = np.where(mask[:, :, None], col, canvas[iy0:iy1, ix0:ix1])


def render_knolling_fasteners() -> pathlib.Path:
    t0 = time.time()
    out_w, out_h = 2200, 420
    ss = 2
    rw, rh = out_w * ss, out_h * ss
    ppm_1x = 4.2  # Exact 10 MM = 42 px!
    ppm = ppm_1x * ss

    canvas = np.full((rh, rw, 3), -1.0, dtype=np.float32)

    rows_spec = [
        [("screw", 4, 16.0, "silver"), ("screw", 4, 16.0, "silver"), ("wago", 2, 18.6, "orange")],
        [("screw", 10, 12.0, "black"), ("screw", 10, 12.0, "black"), ("screw", 16, 8.0, "black")],
        [("screw", 20, 8.0, "black"), ("screw", 20, 6.0, "silver"), ("screw", 20, 6.0, "silver")],
        [("nut", 16, 4.0, "silver"), ("nut", 16, 4.0, "silver"), ("bearing", 10, 5.0, "chrome"), ("magnet", 20, 6.0, "nickel")],
    ]

    item_pitch_mm = {"screw": 4.9, "nut": 5.6, "bearing": 7.0, "magnet": 7.8, "wago": 15.8}
    group_gap_mm = 8.0
    row_heights_mm = [18.8, 13.5, 9.5, 6.4]
    row_gap_mm = 7.8

    total_h_mm = sum(row_heights_mm) + row_gap_mm * (len(rows_spec) - 1)
    y_cur = (rh - total_h_mm * ppm) * 0.5 - 20.0 * ss

    for r_idx, groups in enumerate(rows_spec):
        w_mm = sum(cnt * item_pitch_mm[kind] for kind, cnt, _, _ in groups) + group_gap_mm * (len(groups) - 1)
        x_cur = (rw - w_mm * ppm) * 0.5
        rh_px = row_heights_mm[r_idx] * ppm
        for kind, cnt, param, fin in groups:
            pitch_px = item_pitch_mm[kind] * ppm
            for k in range(cnt):
                cx = x_cur + (k + 0.5) * pitch_px
                if kind == "screw":
                    _draw_screw_2x(canvas, cx, y_cur, param, ppm, fin)
                elif kind == "nut":
                    _draw_hex_nut_2x(canvas, cx, y_cur + rh_px * 0.5, ppm)
                elif kind == "bearing":
                    _draw_mr52zz_2x(canvas, cx, y_cur + rh_px * 0.5, ppm)
                elif kind == "magnet":
                    _draw_magnet_2x(canvas, cx, y_cur + rh_px * 0.5, ppm)
                elif kind == "wago":
                    _draw_wago221_2x(canvas, cx, y_cur + rh_px * 0.5, ppm)
            x_cur += cnt * pitch_px + group_gap_mm * ppm
        y_cur += rh_px + row_gap_mm * ppm

    fg = canvas[:, :, 0] >= 0.0
    alpha_f = fg.astype(np.float32)
    sh = gaussian_filter(np.roll(np.roll(alpha_f, 5, axis=0), 3, axis=1), sigma=4.5) * 0.24 * (1.0 - alpha_f)
    paper = np.zeros((rh, rw, 3), dtype=np.float32)
    paper[:, :, 0], paper[:, :, 1], paper[:, :, 2] = PAPER_RGB
    shadow_tint = np.array([124.0, 121.0, 114.0], dtype=np.float32)
    bg = paper * (1.0 - sh[:, :, None]) + shadow_tint[None, None, :] * sh[:, :, None]
    comp = np.where(fg[:, :, None], np.clip(canvas, 0, 255), bg).astype(np.uint8)
    img = Image.fromarray(comp, mode="RGB").resize((out_w, out_h), Image.Resampling.LANCZOS)

    draw = ImageDraw.Draw(img)
    bar_px = round(10.0 * ppm_1x)
    bar_x2 = out_w - 360
    bar_x1 = bar_x2 - bar_px
    bar_y = out_h - 38
    line_col = (115, 112, 105)
    draw.line([(bar_x1, bar_y), (bar_x2, bar_y)], fill=line_col, width=2)
    draw.line([(bar_x1, bar_y - 6), (bar_x1, bar_y)], fill=line_col, width=2)
    draw.line([(bar_x2, bar_y - 6), (bar_x2, bar_y)], fill=line_col, width=2)

    font = load_mono_font(15)
    cap_txt = "104 M2 SCREWS · 32 M2 NUTS · 10 MR52ZZ (2×5mm) · 2 WAGO 221-412 · 20 N52 MAGNETS    10 MM"
    tb = draw.textbbox((0, 0), cap_txt, font=font)
    lw, lh = tb[2] - tb[0], tb[3] - tb[1]
    draw.text((bar_x1 - lw - 14, bar_y - lh // 2 - 4), cap_txt, fill=SUBTLE_INK_RGB, font=font)

    out_path = ASSETS_DIR / "knolling_fasteners.png"
    img.save(out_path, optimize=True)
    print(f"[Knolling Fasteners] Saved {out_path} ({out_w}x{out_h}, 10mm={bar_px}px, {time.time()-t0:.1f}s)")
    return out_path


# ======================================================================================
# 7. 30 Monochrome Isometric Technical CAD Step Renders (`step_01.png` .. `step_30.png`)
# ======================================================================================

class IsometricCADRenderer:
    def __init__(self, manifest: dict[str, Any]) -> None:
        self.manifest = manifest
        self.printed_map = {p["name"]: p for p in manifest["printed_parts"]}
        self.bought_objs = {b.name: b for b in build_v6_bought_components(P6)}
        self.font_badge = load_mono_font(20)
        self.font_tag = load_mono_font(18)

    def _camera_basis(self, az_deg: float, el_deg: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        az, el = math.radians(az_deg), math.radians(el_deg)
        view_vec = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)], dtype=float)
        view_vec /= np.linalg.norm(view_vec)
        fwd = -view_vec
        right = np.cross(fwd, np.array([0.0, 0.0, 1.0]))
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
        out_w, out_h = 900, 640
        ss = 2
        rw, rh = out_w * ss, out_h * ss
        view_vec, right, up = self._camera_basis(az_deg, el_deg)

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
                inner = "\n      ".join(bought_detail_xml(nm, (bo.sx, bo.sy, bo.sz), monochrome=True, highlight=is_new))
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
                inner = "\n      ".join(mr52zz_bearing_xml(item.get("axis", "y"), monochrome=True, highlight=is_new))
                body_xmls.append(f'<body name="br_{idx}" pos="{ctr[0]*0.001:.5f} {ctr[1]*0.001:.5f} {ctr[2]*0.001:.5f}">\n      {inner}\n    </body>')
                pts_3d.extend([ctr + np.array([3.0, 3.0, 3.0]), ctr - np.array([3.0, 3.0, 3.0])])
            elif kind == "hex_nut":
                ctr = np.array(item["pos_mm"], dtype=float) + off
                ax = item.get("axis", "z")
                eul = (0.0, math.pi * 0.5, 0.0) if ax == "x" else ((math.pi * 0.5, 0.0, 0.0) if ax == "y" else (0.0, 0.0, 0.0))
                col = (0.56, 0.66, 0.80, 1.0) if is_new else (0.72, 0.72, 0.70, 1.0)
                body_xmls.append(
                    f'<body name="nut_{idx}" pos="{ctr[0]*0.001:.5f} {ctr[1]*0.001:.5f} {ctr[2]*0.001:.5f}">'
                    f'{_cyl((0, 0, 0), 2.3, 1.8, col, euler=eul)}'
                    f'{_cyl((0, 0, 0), 1.0, 1.9, (0.32, 0.32, 0.32, 1.0), euler=eul)}</body>'
                )
                pts_3d.extend([ctr + np.array([2.5, 2.5, 2.5]), ctr - np.array([2.5, 2.5, 2.5])])
            elif kind == "magnet":
                ctr = np.array(item["pos_mm"], dtype=float) + off
                ax = item.get("axis", "z")
                eul = (0.0, math.pi * 0.5, 0.0) if ax == "x" else ((math.pi * 0.5, 0.0, 0.0) if ax == "y" else (0.0, 0.0, 0.0))
                col = (0.62, 0.72, 0.86, 1.0) if is_new else (0.78, 0.78, 0.77, 1.0)
                body_xmls.append(
                    f'<body name="mag_{idx}" pos="{ctr[0]*0.001:.5f} {ctr[1]*0.001:.5f} {ctr[2]*0.001:.5f}">'
                    f'{_cyl((0, 0, 0), 3.0, 2.0, col, euler=eul)}</body>'
                )
                pts_3d.extend([ctr + np.array([3.2, 3.2, 2.0]), ctr - np.array([3.2, 3.2, 2.0])])

        if dash_lines:
            for p0, p1 in dash_lines:
                pts_3d.extend([np.asarray(p0, dtype=float), np.asarray(p1, dtype=float)])
        if callouts:
            for pt, _ in callouts:
                pts_3d.append(np.asarray(pt, dtype=float))

        pts_arr = np.array(pts_3d, dtype=float)
        u_vals, v_vals, w_vals = pts_arr @ right, pts_arr @ up, pts_arr @ view_vec
        u_mid = 0.5 * (u_vals.min() + u_vals.max())
        v_mid = 0.5 * (v_vals.min() + v_vals.max())
        w_mid = 0.5 * (w_vals.min() + w_vals.max())
        span_u = max(u_vals.max() - u_vals.min(), 25.0)
        span_v = max(v_vals.max() - v_vals.min(), 25.0)

        target_mm = u_mid * right + v_mid * up + w_mid * view_vec
        cam_dist_mm = max(650.0, (w_vals.max() - w_vals.min()) * 2.5 + 350.0)
        cam_pos_mm = target_mm + view_vec * cam_dist_mm
        fovy_mm = max(span_v / (1.0 - 2.0 * pad_ratio), (span_u / (out_w / out_h)) / (1.0 - 2.0 * pad_ratio))

        mesh_assets = [f'<mesh name="{nm}" file="{nm}.stl" scale="0.001 0.001 0.001"/>' for nm in sorted(mesh_names)]
        key_pos = (target_mm + (-0.55 * right + 0.72 * up + 0.85 * view_vec) * 900.0) * 0.001
        key_dir = target_mm * 0.001 - key_pos
        key_dir /= np.linalg.norm(key_dir)
        fill_pos = (target_mm + (0.75 * right - 0.35 * up + 0.65 * view_vec) * 900.0) * 0.001
        fill_dir = target_mm * 0.001 - fill_pos
        fill_dir /= np.linalg.norm(fill_dir)

        xml = f"""<mujoco model="kkachi_v6_step">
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
    <light name="key" pos="{key_pos[0]:.4f} {key_pos[1]:.4f} {key_pos[2]:.4f}" dir="{key_dir[0]:.4f} {key_dir[1]:.4f} {key_dir[2]:.4f}" diffuse="0.48 0.48 0.47" specular="0.03 0.03 0.03" castshadow="false"/>
    <light name="fill" pos="{fill_pos[0]:.4f} {fill_pos[1]:.4f} {fill_pos[2]:.4f}" dir="{fill_dir[0]:.4f} {fill_dir[1]:.4f} {fill_dir[2]:.4f}" diffuse="0.22 0.22 0.24" specular="0.02 0.02 0.02" castshadow="false"/>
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

        seg_id = seg[:, :, 0]
        fg = seg_id >= 0
        fg_pad = np.pad(fg, 1, mode="constant", constant_values=False)
        sil_edge = fg & ((~fg_pad[:-2, 1:-1]) | (~fg_pad[2:, 1:-1]) | (~fg_pad[1:-1, :-2]) | (~fg_pad[1:-1, 2:]))
        s_pad = np.pad(seg_id, 1, mode="edge")
        seam_edge = fg & ((seg_id != s_pad[:-2, 1:-1]) | (seg_id != s_pad[2:, 1:-1]) | (seg_id != s_pad[1:-1, :-2]) | (seg_id != s_pad[1:-1, 2:]))
        px_mm = fovy_mm / rh
        z_mm = dep * 1000.0
        z_pad = np.pad(z_mm, 1, mode="edge")
        dz_max = np.maximum.reduce([
            np.abs(z_mm - z_pad[:-2, 1:-1]), np.abs(z_mm - z_pad[2:, 1:-1]),
            np.abs(z_mm - z_pad[1:-1, :-2]), np.abs(z_mm - z_pad[1:-1, 2:]),
        ])
        depth_jump = fg & (dz_max > max(1.3, px_mm * 3.8))
        gx = (z_pad[1:-1, 2:] - z_pad[1:-1, :-2]) / (2.0 * px_mm)
        gy = (z_pad[2:, 1:-1] - z_pad[:-2, 1:-1]) / (2.0 * px_mm)
        invalid = (~fg) | depth_jump | seam_edge
        gx = np.where(invalid, 0.0, gx)
        gy = np.where(invalid, 0.0, gy)
        nlen = np.sqrt(gx * gx + gy * gy + 1.0)
        nx, ny, nz = -gx / nlen, -gy / nlen, 1.0 / nlen
        dot_h = nx * np.roll(nx, -2, axis=1) + ny * np.roll(ny, -2, axis=1) + nz * np.roll(nz, -2, axis=1)
        dot_v = nx * np.roll(nx, -2, axis=0) + ny * np.roll(ny, -2, axis=0) + nz * np.roll(nz, -2, axis=0)
        same_h = (seg_id == np.roll(seg_id, -2, axis=1)) & (~invalid) & (~np.roll(invalid, -2, axis=1))
        same_v = (seg_id == np.roll(seg_id, -2, axis=0)) & (~invalid) & (~np.roll(invalid, -2, axis=0))
        crease_edge = (same_h & (dot_h < 0.80)) | (same_v & (dot_v < 0.80))

        strong_ink = binary_dilation(sil_edge | seam_edge | depth_jump, iterations=1)
        fine_ink = crease_edge & (~strong_ink)

        z_fg = np.where(fg, z_mm, z_mm[fg].mean() if fg.any() else 0.0)
        ao = np.clip((z_fg - gaussian_filter(z_fg, sigma=4.5)) * 0.045, 0.0, 0.16) * fg
        shaded = np.clip(rgb.astype(np.float32) * (1.0 - ao[:, :, None]) * 1.06 + 8.0, 0, 255)

        rgba_out = np.zeros((rh, rw, 4), dtype=np.uint8)
        rgba_out[:, :, :3] = shaded.astype(np.uint8)
        rgba_out[:, :, 3] = np.where(fg, 255, 0).astype(np.uint8)
        fine_col = np.array([76, 76, 72], dtype=np.float32)
        rgba_out[fine_ink, :3] = (0.42 * shaded[fine_ink] + 0.58 * fine_col).astype(np.uint8)
        rgba_out[fine_ink, 3] = 255
        rgba_out[strong_ink, :3] = np.array([34, 34, 32], dtype=np.uint8)
        rgba_out[strong_ink, 3] = 255

        img_2x = Image.fromarray(rgba_out, mode="RGBA")
        draw = ImageDraw.Draw(img_2x)
        px_per_mm_2x = rh / fovy_mm

        def proj(pt_mm: np.ndarray) -> tuple[float, float]:
            d = np.asarray(pt_mm, dtype=float) - target_mm
            return (rw * 0.5 + float(np.dot(d, right)) * px_per_mm_2x, rh * 0.5 - float(np.dot(d, up)) * px_per_mm_2x)

        if dash_lines:
            for p0, p1 in dash_lines:
                x0, y0 = proj(p0)
                x1, y1 = proj(p1)
                dist = math.hypot(x1 - x0, y1 - y0)
                if dist < 4.0:
                    continue
                dx, dy = (x1 - x0) / dist, (y1 - y0) / dist
                for k in range(int(dist / 21.0) + 1):
                    s0, s1 = k * 21.0, min(dist, k * 21.0 + 12.0)
                    if s0 >= dist:
                        break
                    draw.line([(x0 + dx * s0, y0 + dy * s0), (x0 + dx * s1, y0 + dy * s1)], fill=(52, 56, 66, 220), width=3)
                for ex, ey in ((x0, y0), (x1, y1)):
                    draw.ellipse([(ex - 4, ey - 4), (ex + 4, ey + 4)], fill=(255, 255, 255, 240), outline=(45, 48, 56, 235), width=2)

        if custom_cable_paths:
            for path_pts in custom_cable_paths:
                pts_2d = [proj(p) for p in path_pts]
                for a, b in zip(pts_2d[:-1], pts_2d[1:]):
                    draw.line([a, b], fill=(255, 255, 255, 220), width=8)
                    draw.line([a, b], fill=(35, 75, 158, 245), width=4)
                for px, py in pts_2d:
                    draw.ellipse([(px - 5, py - 5), (px + 5, py + 5)], fill=(35, 75, 158, 255), outline=(255, 255, 255, 255), width=2)

        if callouts:
            for pt, label in callouts:
                cx, cy = proj(pt)
                if len(label) <= 2:
                    draw.ellipse([(cx - 18, cy - 18), (cx + 18, cy + 18)], fill=(255, 255, 255, 248), outline=(34, 34, 32, 255), width=3)
                    tb = draw.textbbox((0, 0), label, font=self.font_badge)
                    draw.text((cx - (tb[2] - tb[0]) * 0.5 - tb[0], cy - (tb[3] - tb[1]) * 0.5 - tb[1]), label, fill=(24, 24, 22, 255), font=self.font_badge)
                else:
                    tb = draw.textbbox((0, 0), label, font=self.font_tag)
                    tw, th = tb[2] - tb[0], tb[3] - tb[1]
                    draw.rounded_rectangle([(cx - tw * 0.5 - 12, cy - th * 0.5 - 7), (cx + tw * 0.5 + 12, cy + th * 0.5 + 7)],
                                           radius=12, fill=(255, 255, 255, 248), outline=(35, 75, 158, 240), width=3)
                    draw.text((cx - tw * 0.5 - tb[0], cy - th * 0.5 - tb[1]), label, fill=(24, 24, 22, 255), font=self.font_tag)

        final = img_2x.resize((out_w, out_h), Image.Resampling.LANCZOS)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        final.save(out_path, optimize=True)


def _p(name: str, off: list[float] | None = None, new: bool = False, dark: bool = False) -> dict[str, Any]:
    return {"kind": "printed", "name": name, "offset_mm": off or [0.0, 0.0, 0.0], "new": new, "dark": dark}


def _b(name: str, off: list[float] | None = None, new: bool = False) -> dict[str, Any]:
    return {"kind": "bought", "name": name, "offset_mm": off or [0.0, 0.0, 0.0], "new": new}


def _bb(name: str, pos_mm: list[float], size_mm: list[float], off: list[float] | None = None, new: bool = False, yaw_deg: float = 0.0) -> dict[str, Any]:
    return {"kind": "bench_bought", "name": name, "pos_mm": pos_mm, "size_mm": size_mm, "offset_mm": off or [0.0, 0.0, 0.0], "new": new, "yaw_deg": yaw_deg}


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
    bo = {b.name: b for b in build_v6_bought_components(P6)}

    def bctr(name: str) -> np.ndarray:
        x = bo[name]
        return np.array([x.cx, x.cy, x.cz], dtype=float)

    def leg_parts(side: str, up_to: int) -> list[dict[str, Any]]:
        out: list[dict[str, Any]] = []
        if up_to >= 1:
            out += [_p(f"v6_{side}_foot_oval_tpu", dark=True), _p(f"v6_{side}_ankle_clevis"),
                    _p(f"v6_{side}_foot_screw_trim"), _b(f"{side}_ankle_mg92b")]
        if up_to >= 2:
            out += [_p(f"v6_{side}_shin_mech"), _p(f"v6_{side}_shin_screws_trim"), _b(f"{side}_knee_mg92b")]
        if up_to >= 3:
            out += [_p(f"v6_{side}_thigh_mech"), _p(f"v6_{side}_knee_brass_bushing"),
                    _p(f"v6_{side}_thigh_pivot_trim"), _b(f"{side}_hip_pitch_mg92b")]
        if up_to >= 4:
            out += [_p(f"v6_{side}_hip_roll_clevis"), _b(f"{side}_hip_roll_mg92b")]
        return out

    def wing_parts(side: str, off: list[float] | None = None, new: bool = False) -> list[dict[str, Any]]:
        return [
            _p(f"v6_wing_{side}_hub", off, new),
            _p(f"v6_wing_{side}_paddle_black", off, new),
            _p(f"v6_wing_{side}_sapphire_band", off, new, dark=True),
            _p(f"v6_wing_{side}_grip_tpu", off, new, dark=True),
            _b(f"{side}_wing_pitch_mg90s", off, new),
        ]

    def tail_parts(off: list[float] | None = None, new: bool = False) -> list[dict[str, Any]]:
        return [_p("v6_tail_black_bar", off, new), _p("v6_tail_sapphire_tip", off, new, dark=True), _b("tail_pitch_mg90s", off, new)]

    def neck_parts(off: list[float] | None = None, new: bool = False) -> list[dict[str, Any]]:
        return [_p("v6_torso_neck_collar", off, new), _b("neck_yaw_mg90s", off, new), _p("v6_neck_pitch_clevis", off, new),
                _b("neck_pitch_mg90s", off, new), _p("v6_neck_roll_bridge", off, new), _b("head_roll_mg90s", off, new)]

    def head_optics_parts(off: list[float] | None = None, new: bool = False) -> list[dict[str, Any]]:
        return [_p("v6_head_front_shell", off, new), _p("v6_head_faceplate", off, new, dark=True), _p("v6_head_lens_barrel", off, new),
                _p("v6_head_lens_inner_hood", off, new, dark=True), _b("sk16_metal_iris", off, new), _p("v6_head_aux_bezel", off, new, dark=True)]

    # STEP 01: WAGO 221-412 Tool-Free Splice + 5.0V UBEC + 2S LiPo
    R.render_step_scene(
        STEPS_DIR / "step_01.png",
        parts=[
            _bb("battery_2s_850mah", [-64, 0, 8], [55, 30, 15.5], new=False),
            _bb("wago_221_412_bay", [0, 0, 6], [26, 18.8, 8.5], off=[0, 0, 10], new=True),
            _bb("ubec_5v0_8a", [56, 0, 6], [42, 22, 11.5], new=True),
        ],
        dash_lines=[(np.array([0, 0, 4]), np.array([0, 0, 16]))],
        custom_cable_paths=[
            [np.array([-34, -5, 8]), np.array([-13, -5, 16])],
            [np.array([-34, 5, 8]), np.array([-13, 5, 16])],
            [np.array([13, -5, 16]), np.array([35, -5, 8])],
            [np.array([13, 5, 16]), np.array([35, 5, 8])],
        ],
        callouts=[
            (np.array([-64, 0, 24]), "XT30"),
            (np.array([0, 0, 28]), "WAGO 221"),
            (np.array([56, 0, 22]), "5.0V"),
        ],
        az_deg=-40, el_deg=34,
    )

    # STEP 02: PCA9685 + Pi Zero 2 WH + --center-servos (CH 0..14 -> 1500 us)
    s2_parts = [
        _bb("pi_zero_2wh_sbc", [-58, 22, 6], [65, 30, 11.5], new=False),
        _bb("pca9685_16ch_pwm", [14, 18, 7], [62, 25.4, 13.0], new=True),
        _bb("ubec_5v0_8a", [-58, -22, 6], [42, 22, 11.5], new=False),
    ]
    s2_cables = [
        [np.array([-26, 22, 10]), np.array([-16, 18, 10])],
        [np.array([-36, -22, 8]), np.array([4, 24, 12])],
    ]
    s2_dashes = []
    for k in range(4):
        xc = -10.0 + k * 24.0
        s2_parts.append(_bb("mg92b_generic" if k < 2 else "mg90s_generic", [xc, -24, 15], [22.8, 12, 31] if k < 2 else [22.5, 12, 29], new=(k == 0)))
        s2_dashes.append((np.array([xc + 5, -24, 31]), np.array([xc + 5, -24, 44])))
        s2_cables.append([np.array([xc, -16, 10]), np.array([xc, 10, 10])])
    R.render_step_scene(
        STEPS_DIR / "step_02.png",
        parts=s2_parts, dash_lines=s2_dashes, custom_cable_paths=s2_cables,
        callouts=[(np.array([14, 18, 26]), "PCA9685"), (np.array([-5, -24, 48]), "1500us")],
        az_deg=-40, el_deg=32,
    )

    # STEP 03: MR52ZZ (2x5x2.5mm) Bearings & Captive M2 Hex Nuts Press-Fit
    R.render_step_scene(
        STEPS_DIR / "step_03.png",
        parts=[
            _p("v6_left_ankle_clevis", [0, 0, 0], new=False),
            _br([P6.ankle_x, P6.leg_y_plane + 28, P6.ankle_z], axis="y", new=True),
            _nut([P6.ankle_x - 6, P6.leg_y_plane, 4], axis="z", off=[0, 0, -14], new=True),
            _nut([P6.ankle_x + 6, P6.leg_y_plane, 4], axis="z", off=[0, 0, -14], new=True),
            _p("v6_neck_roll_bridge", [0, 48, -165], new=False),
            _br([P6.neck_pitch_x, 48 + 26, P6.neck_pitch_z - 165], axis="y", new=True),
        ],
        dash_lines=[
            (np.array([P6.ankle_x, P6.leg_y_plane + 16, P6.ankle_z]), np.array([P6.ankle_x, P6.leg_y_plane + 28, P6.ankle_z])),
            (np.array([P6.ankle_x - 6, P6.leg_y_plane, 4]), np.array([P6.ankle_x - 6, P6.leg_y_plane, -10])),
            (np.array([P6.neck_pitch_x, 48 + 14, P6.neck_pitch_z - 165]), np.array([P6.neck_pitch_x, 48 + 26, P6.neck_pitch_z - 165])),
        ],
        callouts=[
            (np.array([P6.ankle_x, P6.leg_y_plane + 34, P6.ankle_z + 6]), "MR52ZZ"),
            (np.array([P6.ankle_x, P6.leg_y_plane, -18]), "M2 NUT"),
        ],
        az_deg=-42, el_deg=26,
    )

    # STEPS 04..08: Left Leg (CH 3 -> CH 2 -> CH 1 -> CH 0 -> Routing)
    ly = P6.leg_y_plane
    R.render_step_scene(
        STEPS_DIR / "step_04.png",
        parts=[
            _p("v6_left_foot_oval_tpu", dark=True),
            _p("v6_left_ankle_clevis", [0, 0, 14], new=True),
            _p("v6_left_foot_screw_trim", [0, 14, 14], new=True),
            _b("left_ankle_mg92b", [0, 0, 34], new=True),
            _br([P6.ankle_x, ly + 22, P6.ankle_z + 14], axis="y", new=True),
        ],
        dash_lines=[
            (np.array([P6.ankle_x, ly, 5]), np.array([P6.ankle_x, ly, 38])),
            (np.array([P6.ankle_x, ly + 15, P6.ankle_z + 14]), np.array([P6.ankle_x, ly + 22, P6.ankle_z + 14])),
        ],
        callouts=[(bctr("left_ankle_mg92b") + np.array([0, 0, 52]), "CH3")],
        az_deg=-42, el_deg=26,
    )

    R.render_step_scene(
        STEPS_DIR / "step_05.png",
        parts=leg_parts("left", 1) + [
            _p("v6_left_shin_mech", [-12, 0, 16], new=True),
            _p("v6_left_shin_screws_trim", [-12, 12, 16], new=True),
            _b("left_knee_mg92b", [-12, 0, 32], new=True),
            _br([P6.knee_x - 12, ly + 22, P6.knee_z + 16], axis="y", new=True),
        ],
        dash_lines=[(bctr("left_ankle_mg92b"), bctr("left_knee_mg92b") + np.array([-12, 0, 32]))],
        callouts=[(bctr("left_knee_mg92b") + np.array([-12, 0, 52]), "CH2")],
        az_deg=-44, el_deg=25,
    )

    R.render_step_scene(
        STEPS_DIR / "step_06.png",
        parts=leg_parts("left", 2) + [
            _p("v6_left_thigh_mech", [10, 0, 18], new=True),
            _p("v6_left_knee_brass_bushing", [0, 16, 12], new=True),
            _p("v6_left_thigh_pivot_trim", [10, 14, 18], new=True),
            _b("left_hip_pitch_mg92b", [10, 0, 34], new=True),
        ],
        dash_lines=[(np.array([P6.knee_x, ly, P6.knee_z]), np.array([P6.hip_pitch_x + 10, ly, P6.hip_pitch_z + 34]))],
        callouts=[(bctr("left_hip_pitch_mg92b") + np.array([10, 0, 52]), "CH1")],
        az_deg=-44, el_deg=25,
    )

    R.render_step_scene(
        STEPS_DIR / "step_07.png",
        parts=leg_parts("left", 3) + [
            _p("v6_left_hip_roll_clevis", [0, 0, 18], new=True),
            _b("left_hip_roll_mg92b", [0, 0, 34], new=True),
        ],
        dash_lines=[(bctr("left_hip_pitch_mg92b"), bctr("left_hip_roll_mg92b") + np.array([0, 0, 34]))],
        callouts=[(bctr("left_hip_roll_mg92b") + np.array([0, 0, 52]), "CH0")],
        az_deg=-44, el_deg=26,
    )

    R.render_step_scene(
        STEPS_DIR / "step_08.png",
        parts=leg_parts("left", 4),
        custom_cable_paths=[
            [bctr("left_ankle_mg92b") + np.array([8, -14, 0]), bctr("left_knee_mg92b") + np.array([8, -14, 0]),
             bctr("left_hip_pitch_mg92b") + np.array([8, -14, 0]), bctr("left_hip_roll_mg92b") + np.array([0, -14, 12])],
        ],
        callouts=[
            (bctr("left_ankle_mg92b") + np.array([14, 0, 0]), "CH3"),
            (bctr("left_knee_mg92b") + np.array([-16, 0, 0]), "CH2"),
            (bctr("left_hip_pitch_mg92b") + np.array([18, 0, 0]), "CH1"),
            (bctr("left_hip_roll_mg92b") + np.array([0, 0, 22]), "CH0"),
        ],
        az_deg=-48, el_deg=24,
    )

    # STEPS 09..12: Right Leg Mirror (CH 7 -> CH 6 -> CH 5 -> CH 4)
    ry = -P6.leg_y_plane
    R.render_step_scene(
        STEPS_DIR / "step_09.png",
        parts=[
            _p("v6_right_foot_oval_tpu", dark=True),
            _p("v6_right_ankle_clevis", [0, 0, 14], new=True),
            _p("v6_right_foot_screw_trim", [0, -14, 14], new=True),
            _b("right_ankle_mg92b", [0, 0, 34], new=True),
            _br([P6.ankle_x, ry - 22, P6.ankle_z + 14], axis="y", new=True),
        ],
        dash_lines=[(np.array([P6.ankle_x, ry, 5]), np.array([P6.ankle_x, ry, 38]))],
        callouts=[(bctr("right_ankle_mg92b") + np.array([0, 0, 52]), "CH7")],
        az_deg=42, el_deg=26,
    )

    R.render_step_scene(
        STEPS_DIR / "step_10.png",
        parts=leg_parts("right", 1) + [
            _p("v6_right_shin_mech", [-12, 0, 16], new=True),
            _p("v6_right_shin_screws_trim", [-12, -12, 16], new=True),
            _b("right_knee_mg92b", [-12, 0, 32], new=True),
            _br([P6.knee_x - 12, ry - 22, P6.knee_z + 16], axis="y", new=True),
        ],
        dash_lines=[(bctr("right_ankle_mg92b"), bctr("right_knee_mg92b") + np.array([-12, 0, 32]))],
        callouts=[(bctr("right_knee_mg92b") + np.array([-12, 0, 52]), "CH6")],
        az_deg=44, el_deg=25,
    )

    R.render_step_scene(
        STEPS_DIR / "step_11.png",
        parts=leg_parts("right", 2) + [
            _p("v6_right_thigh_mech", [10, 0, 18], new=True),
            _p("v6_right_knee_brass_bushing", [0, -16, 12], new=True),
            _p("v6_right_thigh_pivot_trim", [10, -14, 18], new=True),
            _b("right_hip_pitch_mg92b", [10, 0, 34], new=True),
        ],
        dash_lines=[(np.array([P6.knee_x, ry, P6.knee_z]), np.array([P6.hip_pitch_x + 10, ry, P6.hip_pitch_z + 34]))],
        callouts=[(bctr("right_hip_pitch_mg92b") + np.array([10, 0, 52]), "CH5")],
        az_deg=44, el_deg=25,
    )

    R.render_step_scene(
        STEPS_DIR / "step_12.png",
        parts=leg_parts("right", 3) + [_p("v6_right_hip_roll_clevis", [0, 0, 16], new=True), _b("right_hip_roll_mg92b", [0, 0, 28], new=True)],
        custom_cable_paths=[
            [bctr("right_ankle_mg92b") + np.array([8, 14, 0]), bctr("right_knee_mg92b") + np.array([8, 14, 0]),
             bctr("right_hip_pitch_mg92b") + np.array([8, 14, 0]), bctr("right_hip_roll_mg92b") + np.array([0, 14, 34])],
        ],
        callouts=[(bctr("right_hip_roll_mg92b") + np.array([0, 0, 48]), "CH4")],
        az_deg=44, el_deg=26,
    )

    # STEPS 13..15: Left Wing, Right Wing, 44-deg Tail
    R.render_step_scene(
        STEPS_DIR / "step_13.png",
        parts=[
            _b("left_wing_pitch_mg90s", [0, 0, 0], new=False),
            _p("v6_wing_left_hub", [0, 14, 0], new=True),
            _p("v6_wing_left_paddle_black", [0, 26, 0], new=True),
            _p("v6_wing_left_sapphire_band", [0, 42, 0], new=True, dark=True),
            _p("v6_wing_left_grip_tpu", [12, 34, 0], new=True, dark=True),
        ],
        dash_lines=[(bctr("left_wing_pitch_mg90s"), bctr("left_wing_pitch_mg90s") + np.array([0, 56, 0]))],
        callouts=[(bctr("left_wing_pitch_mg90s") + np.array([0, 0, 18]), "CH11")],
        az_deg=-38, el_deg=26,
    )

    R.render_step_scene(
        STEPS_DIR / "step_14.png",
        parts=[
            _b("right_wing_pitch_mg90s", [0, 0, 0], new=False),
            _p("v6_wing_right_hub", [0, -14, 0], new=True),
            _p("v6_wing_right_paddle_black", [0, -26, 0], new=True),
            _p("v6_wing_right_sapphire_band", [0, -42, 0], new=True, dark=True),
            _p("v6_wing_right_grip_tpu", [12, -34, 0], new=True, dark=True),
        ],
        dash_lines=[(bctr("right_wing_pitch_mg90s"), bctr("right_wing_pitch_mg90s") + np.array([0, -56, 0]))],
        callouts=[(bctr("right_wing_pitch_mg90s") + np.array([0, 0, 18]), "CH12")],
        az_deg=38, el_deg=26,
    )

    R.render_step_scene(
        STEPS_DIR / "step_15.png",
        parts=[
            _b("tail_pitch_mg90s", [0, 0, 0], new=False),
            _p("v6_tail_black_bar", [-18, 0, 16], new=True),
            _p("v6_tail_sapphire_tip", [-36, 0, 32], new=True, dark=True),
        ],
        dash_lines=[(bctr("tail_pitch_mg90s"), bctr("tail_pitch_mg90s") + np.array([-42, 0, 38]))],
        callouts=[(bctr("tail_pitch_mg90s") + np.array([0, 0, 22]), "CH13")],
        az_deg=-135, el_deg=25,
    )

    # STEPS 16..19: Torso Lower Bowl, 4-Slot Rack (PCA9685+UBEC+WAGO), Harness Plug, Wings
    R.render_step_scene(
        STEPS_DIR / "step_16.png",
        parts=[_p("v6_torso_lower_bowl", [0, 0, 26], new=True)] + leg_parts("left", 4) + leg_parts("right", 4),
        dash_lines=[
            (bctr("left_hip_roll_mg92b"), bctr("left_hip_roll_mg92b") + np.array([0, 0, 26])),
            (bctr("right_hip_roll_mg92b"), bctr("right_hip_roll_mg92b") + np.array([0, 0, 26])),
        ],
        callouts=[(np.array([45, 0, 160]), "BOWL")],
        az_deg=-36, el_deg=24,
    )

    R.render_step_scene(
        STEPS_DIR / "step_17.png",
        parts=[
            _p("v6_torso_lower_bowl"),
            _p("v6_torso_electronics_rack", [0, 0, 18], new=True),
            _b("pca9685_16ch_pwm", [0, 0, 46], new=True),
            _b("ubec_5v0_8a", [22, 0, 44], new=True),
            _b("wago_221_412_bay", [0, 0, 68], new=True),
        ],
        dash_lines=[
            (bctr("pca9685_16ch_pwm"), bctr("pca9685_16ch_pwm") + np.array([0, 0, 46])),
            (bctr("ubec_5v0_8a"), bctr("ubec_5v0_8a") + np.array([22, 0, 44])),
            (bctr("wago_221_412_bay"), bctr("wago_221_412_bay") + np.array([0, 0, 68])),
        ],
        callouts=[
            (bctr("pca9685_16ch_pwm") + np.array([0, -34, 48]), "PCA9685"),
            (bctr("ubec_5v0_8a") + np.array([26, 0, 66]), "5.0V UBEC"),
            (bctr("wago_221_412_bay") + np.array([0, 0, 82]), "WAGO 221"),
        ],
        az_deg=-38, el_deg=28,
    )

    R.render_step_scene(
        STEPS_DIR / "step_18.png",
        parts=[
            _p("v6_torso_lower_bowl"), _p("v6_torso_electronics_rack"),
            _b("pca9685_16ch_pwm", new=True), _b("ubec_5v0_8a"), _b("wago_221_412_bay"),
            _b("left_hip_roll_mg92b"), _b("right_hip_roll_mg92b"), _b("tail_pitch_mg90s"),
        ],
        custom_cable_paths=[
            [bctr("wago_221_412_bay"), bctr("ubec_5v0_8a"), bctr("pca9685_16ch_pwm") + np.array([0, -10, 8])],
            [bctr("left_hip_roll_mg92b"), bctr("pca9685_16ch_pwm") + np.array([0, 16, 0])],
            [bctr("right_hip_roll_mg92b"), bctr("pca9685_16ch_pwm") + np.array([0, -16, 0])],
            [bctr("tail_pitch_mg90s"), bctr("pca9685_16ch_pwm") + np.array([-4, 0, 0])],
        ],
        callouts=[
            (bctr("pca9685_16ch_pwm") + np.array([10, 0, 22]), "CH 0..7 + 13"),
            (bctr("wago_221_412_bay") + np.array([0, 0, 16]), "5.0V IN"),
        ],
        az_deg=-36, el_deg=34,
    )

    R.render_step_scene(
        STEPS_DIR / "step_19.png",
        parts=[_p("v6_torso_lower_bowl"), _p("v6_torso_electronics_rack"), _b("pca9685_16ch_pwm")]
        + tail_parts() + wing_parts("left", [0, 26, 0], new=True) + wing_parts("right", [0, -26, 0], new=True),
        dash_lines=[
            (np.array([P6.wing_mount_x, 42, P6.wing_mount_z]), np.array([P6.wing_mount_x, 68, P6.wing_mount_z])),
            (np.array([P6.wing_mount_x, -42, P6.wing_mount_z]), np.array([P6.wing_mount_x, -68, P6.wing_mount_z])),
        ],
        callouts=[(np.array([0, 74, 152]), "CH11"), (np.array([0, -74, 152]), "CH12")],
        az_deg=-34, el_deg=26,
    )

    # STEP 20: 3-DOF Gimbal Neck (CH 8, 9, 10 + 2x MR52ZZ)
    R.render_step_scene(
        STEPS_DIR / "step_20.png",
        parts=[
            _p("v6_torso_neck_collar", [0, 0, 0], new=False),
            _b("neck_yaw_mg90s", [0, 0, 10], new=True),
            _p("v6_neck_pitch_clevis", [0, 0, 24], new=True),
            _b("neck_pitch_mg90s", [0, 0, 36], new=True),
            _p("v6_neck_roll_bridge", [0, 0, 52], new=True),
            _br([P6.neck_pitch_x, 26, P6.neck_pitch_z + 52], axis="y", new=True),
            _b("head_roll_mg90s", [0, 0, 68], new=True),
        ],
        dash_lines=[(np.array([P6.neck_yaw_x, 0, P6.neck_yaw_z]), np.array([P6.head_roll_x, 0, P6.head_roll_z + 68]))],
        callouts=[
            (bctr("neck_yaw_mg90s") + np.array([22, 0, 10]), "CH8"),
            (bctr("neck_pitch_mg90s") + np.array([-24, 0, 36]), "CH9"),
            (bctr("head_roll_mg90s") + np.array([22, 0, 68]), "CH10"),
        ],
        az_deg=-42, el_deg=24,
    )

    # STEPS 21..25: Leica Head Optics, SK16+GH-S37D+OV5647, MPU6050+VL53L0X+Audio, Rear Lid Pi Zero 2 WH, Integration
    R.render_step_scene(
        STEPS_DIR / "step_21.png",
        parts=[
            _p("v6_head_front_shell"),
            _p("v6_head_faceplate", [16, 0, 0], new=True, dark=True),
            _p("v6_head_lens_barrel", [32, 0, 0], new=True),
            _p("v6_head_lens_inner_hood", [46, 0, 0], new=True, dark=True),
            _b("sk16_metal_iris", [24, 0, 0], new=True),
            _p("v6_head_aux_bezel", [32, 0, 0], new=True, dark=True),
            _p("v6_head_power_led", [28, 0, 0], new=True),
        ],
        dash_lines=[(np.array([30, P6.main_lens_y, P6.main_lens_z]), np.array([76, P6.main_lens_y, P6.main_lens_z]))],
        callouts=[(np.array([56, P6.main_lens_y, P6.main_lens_z + 24]), "SK16")],
        az_deg=-36, el_deg=22,
    )

    R.render_step_scene(
        STEPS_DIR / "step_22.png",
        parts=head_optics_parts() + [
            _p("v6_head_iris_lever", [-14, -14, 0], new=True),
            _b("iris_micro_servo", [-22, -24, 0], new=True),
            _b("ov5647_mini_cam", [-28, 0, 0], new=True),
        ],
        dash_lines=[
            (bctr("sk16_metal_iris"), bctr("ov5647_mini_cam") + np.array([-28, 0, 0])),
            (bctr("iris_micro_servo"), bctr("iris_micro_servo") + np.array([-22, -24, 0])),
        ],
        callouts=[
            (bctr("iris_micro_servo") + np.array([-24, -28, 16]), "CH14"),
            (bctr("ov5647_mini_cam") + np.array([-32, 0, 20]), "OV5647"),
        ],
        az_deg=-138, el_deg=26,
    )

    R.render_step_scene(
        STEPS_DIR / "step_23.png",
        parts=head_optics_parts() + [
            _b("ov5647_mini_cam"), _b("iris_micro_servo"),
            _b("vl53l0x_tof", [-16, 12, 0], new=True),
            _b("mpu6050_imu", [-26, 16, 16], new=True),
            _b("usb_speaker_mic", [-26, 18, -14], new=True),
        ],
        dash_lines=[
            (bctr("mpu6050_imu"), bctr("mpu6050_imu") + np.array([-26, 16, 16])),
            (bctr("vl53l0x_tof"), bctr("vl53l0x_tof") + np.array([-16, 12, 0])),
        ],
        callouts=[
            (bctr("mpu6050_imu") + np.array([-28, 16, 28]), "0x68 IMU"),
            (bctr("vl53l0x_tof") + np.array([-16, 22, 12]), "0x29 ToF"),
            (bctr("usb_speaker_mic") + np.array([-28, 22, -28]), "USB AUD"),
        ],
        az_deg=-138, el_deg=26,
    )

    R.render_step_scene(
        STEPS_DIR / "step_24.png",
        parts=[
            _p("v6_head_rear_lid"),
            _b("pi_zero_2wh_sbc", [22, 0, 0], new=True),
            _b("ov5647_mini_cam", [34, 0, 0], new=False),
        ],
        dash_lines=[(bctr("pi_zero_2wh_sbc") + np.array([-4, 0, 0]), bctr("pi_zero_2wh_sbc") + np.array([22, 0, 0]))],
        custom_cable_paths=[[bctr("pi_zero_2wh_sbc") + np.array([22, -28, 0]), bctr("ov5647_mini_cam") + np.array([34, 0, 0])]],
        callouts=[
            (bctr("pi_zero_2wh_sbc") + np.array([22, 0, 26]), "PI ZERO 2 WH"),
            (bctr("ov5647_mini_cam") + np.array([34, 0, 22]), "22P CSI"),
        ],
        az_deg=-44, el_deg=24,
    )

    R.render_step_scene(
        STEPS_DIR / "step_25.png",
        parts=neck_parts() + head_optics_parts([0, 0, 28], new=True) + [
            _b("pi_zero_2wh_sbc", [-18, 0, 28], new=True),
            _p("v6_head_rear_lid", [-32, 0, 28], new=True),
        ],
        dash_lines=[(bctr("head_roll_mg90s"), bctr("head_roll_mg90s") + np.array([0, 0, 28]))],
        custom_cable_paths=[[np.array([0, 0, 155]), np.array([0, 0, 195]), np.array([-18, 0, 232])]],
        callouts=[(np.array([-26, 0, 274]), "I2C+5V+LED")],
        az_deg=-42, el_deg=24,
    )

    # STEP 26: Desk Props & Ø6x2mm N52 Magnets
    R.render_step_scene(
        STEPS_DIR / "step_26.png",
        parts=[
            _p("v6_prop_gat_black", [0, 0, -140], new=False),
            _p("v6_prop_gat_cord", [0, 0, -132], new=True, dark=True),
            _mag([0, 0, 96], axis="z", new=True),
            _p("v6_prop_scroll_ivory", [0, 65, 20], new=False),
            _p("v6_prop_scroll_band", [0, 65, 20], new=True, dark=True),
            _p("v6_prop_skate_left_frame", [140, -10, 0], new=True, dark=True),
            _p("v6_prop_skate_left_wheel", [140, -10, -14], new=True, dark=True),
            _mag([10, 28, 42], axis="z", new=True),
            _p("v6_prop_nest_dock", [140, 120, 0], new=False),
        ],
        dash_lines=[(np.array([0, 0, 102]), np.array([0, 0, 92])), (np.array([10, 28, 30]), np.array([10, 28, 44]))],
        callouts=[(np.array([0, 0, 134]), "GAT"), (np.array([78, 65, 42]), "SCROLL"), (np.array([10, 28, 56]), "N52")],
        az_deg=-38, el_deg=30,
    )

    # STEP 27: Pre-Closure Diagnostic (--check-wiring: open dome + open lid showing PCA9685 + I2C)
    R.render_step_scene(
        STEPS_DIR / "step_27.png",
        parts=leg_parts("left", 4) + leg_parts("right", 4) + [_p("v6_torso_lower_bowl"), _p("v6_torso_electronics_rack")]
        + [_b("pca9685_16ch_pwm", new=True), _b("ubec_5v0_8a"), _b("wago_221_412_bay")]
        + neck_parts() + wing_parts("left") + wing_parts("right") + tail_parts()
        + head_optics_parts() + [_b("pi_zero_2wh_sbc", [-16, 0, 0], new=True), _b("mpu6050_imu", new=True), _b("vl53l0x_tof", new=True)],
        custom_cable_paths=[
            [bctr("pi_zero_2wh_sbc") + np.array([-16, 0, 0]), bctr("mpu6050_imu"), bctr("vl53l0x_tof")],
            [bctr("pi_zero_2wh_sbc") + np.array([-16, 0, 0]), np.array([0, 0, 175]), bctr("pca9685_16ch_pwm")],
        ],
        callouts=[
            (bctr("pca9685_16ch_pwm") + np.array([32, 0, 10]), "0x40"),
            (bctr("mpu6050_imu") + np.array([0, 32, 16]), "0x68"),
            (bctr("vl53l0x_tof") + np.array([28, 12, 14]), "0x29"),
        ],
        az_deg=-36, el_deg=24,
    )

    # STEP 28: Close Spotless Oat-Cream Upper Dome
    R.render_step_scene(
        STEPS_DIR / "step_28.png",
        parts=leg_parts("left", 4) + leg_parts("right", 4) + [_p("v6_torso_lower_bowl"), _p("v6_torso_electronics_rack")]
        + [_b("pca9685_16ch_pwm"), _b("ubec_5v0_8a"), _b("wago_221_412_bay")]
        + wing_parts("left") + wing_parts("right") + tail_parts()
        + [_p("v6_torso_upper_dome", [0, 0, 34], new=True)],
        dash_lines=[
            (np.array([42, 32, 134]), np.array([42, 32, 168])),
            (np.array([-42, -32, 134]), np.array([-42, -32, 168])),
        ],
        callouts=[(np.array([0, 0, 224]), "DOME")],
        az_deg=-38, el_deg=24,
    )

    # STEP 29: Close Leica Head Rear Lid (4x M2x8)
    R.render_step_scene(
        STEPS_DIR / "step_29.png",
        parts=head_optics_parts() + [_b("pi_zero_2wh_sbc"), _b("mpu6050_imu"), _b("vl53l0x_tof"), _b("ov5647_mini_cam")]
        + [_p("v6_head_rear_lid", [-32, 0, 0], new=True)],
        dash_lines=[
            (np.array([-26, 44, 236]), np.array([-58, 44, 236])),
            (np.array([-26, -44, 200]), np.array([-58, -44, 200])),
        ],
        callouts=[(np.array([-62, 0, 248]), "4x M2x8")],
        az_deg=-140, el_deg=24,
    )

    # STEP 30: Underside Battery Insert, XT30 ON, Close Hatch & First 50Hz Boot!
    R.render_step_scene(
        STEPS_DIR / "step_30.png",
        parts=leg_parts("left", 4) + leg_parts("right", 4)
        + [_p("v6_torso_lower_bowl"), _p("v6_torso_upper_dome")]
        + wing_parts("left") + wing_parts("right") + tail_parts() + neck_parts()
        + head_optics_parts() + [_p("v6_head_rear_lid")]
        + [_b("battery_2s_850mah", [0, 0, -52], new=True), _p("v6_torso_battery_door", [0, 0, -78], new=True)],
        dash_lines=[(bctr("battery_2s_850mah") + np.array([0, 0, -52]), bctr("battery_2s_850mah"))],
        callouts=[
            (bctr("battery_2s_850mah") + np.array([34, 0, -52]), "2S XT30"),
            (np.array([0, 0, 260]), "50Hz AI"),
        ],
        az_deg=-32, el_deg=14,
    )
    print(f"[Steps 01..30] Rendered all 30 isometric CAD step PNGs in {time.time()-t0:.1f}s")


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate KKACHI-Droid v6.0 Hardware Atlas assets")
    parser.add_argument("--all", action="store_true")
    parser.add_argument("--manifest", action="store_true")
    parser.add_argument("--knolling", action="store_true")
    parser.add_argument("--fasteners", action="store_true")
    parser.add_argument("--steps", action="store_true")
    args = parser.parse_args()

    if not any((args.all, args.manifest, args.knolling, args.fasteners, args.steps)):
        args.all = True

    manifest = build_atlas_manifest()
    if args.all or args.knolling:
        render_knolling_parts(manifest)
    if args.all or args.fasteners:
        render_knolling_fasteners()
    if args.all or args.steps:
        render_all_30_steps(manifest)


if __name__ == "__main__":
    main()
