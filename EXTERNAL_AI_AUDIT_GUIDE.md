# KKACHI-Droid External AI Independent Audit Guide

> **Purpose:** Cold, zero-spin engineering handoff package for independent AI or human review of **KKACHI-Droid v6.0 Lite** (flagship ~₩154.6k plug-and-play PWM edition) and **KKACHI-Droid v5.1 Open** (DYNAMIXEL XL330-M288-T archive). Every CAD generator, B-Rep STL/STEP file, `manifold3d` assembly auditor, MuJoCo MJCF model, IMU-only ONNX training & `.app` bundle, PCA9685/DYNAMIXEL deployment daemon, BOM CSV, and interactive 3D Hardware Atlas is included in this repository with zero hidden binaries or missing dependencies.
>
> **Preserved Legacy Directory:** Existing [`order_pack/`](./order_pack/) files on this branch remain completely untouched.

---

## 1. Repository Directory Map

```text
.
├── EXTERNAL_AI_AUDIT_GUIDE.md          # This independent audit handoff sheet
├── NOTION_SYNC_READY_v6.md             # Korean executive & engineering sync sheet for Notion
├── order_pack/                         # Existing EVT v3 order pack (untouched)
└── kkachi_droid/
    ├── design_assets/                  # Approved master concept renders for 1:1 visual comparison
    │   ├── 01_kkachi_droid_final_master.jpg
    │   └── 02_kkachi_droid_hero_desk.jpg
    ├── hardware/                       # Shared actuator physics & torque-speed curve module
    │   ├── motor_config.yaml
    │   └── servo_model.py              # Imported by v6_lite & v5_open from parent directory
    ├── v6_lite/                        # ★ FLAGSHIP: ~₩154.6k Ultra-Low-Cost Plug-and-Play (14+1 PWM)
    │   ├── params_v6.py                # Single source of truth for dimensions, OBBs, screws, connectors
    │   ├── parts_v6.json               # Master part registry (56 printed + 25 bought = 81 solids)
    │   ├── build_cad_v6.py             # build123d B-Rep generator -> stl_print_mm/ + step/ + assets/
    │   ├── audit_cad_v6.py             # 6-Gate CAD + sub-1.0mm manifold3d real-world assembly auditor
    │   ├── build_mjcf_v6.py            # 1 kHz MuJoCo MJCF builder (standard desk + roller skates)
    │   ├── motor_config_v6.yaml        # Honest 5.0V MG92B (0.30 N·m) / MG90S (0.19 N·m) parameters
    │   ├── train_and_pack_v6.py        # 144D->14D IMU-only ONNX trainer & kkachi_v6.app packager
    │   ├── verify_v6_all.py            # 9-benchmark 1 kHz MuJoCo + ONNX parity verifier & renderer
    │   ├── deploy_v6_pca9685.py        # Raspberry Pi Zero 2 WH 50 Hz PCA9685/MPU6050/VL53L0X runtime
    │   ├── eye_ai_v6.py                # SK16 mechanical iris (CH 14) + OV5647 vision controller
    │   ├── play_kkachi_v6_server.py    # Live interactive 50 Hz ONNX 3D Physics Studio web server
    │   ├── stl_print_mm/               # 56 watertight B-Rep STLs (47 robot body + 9 optional props)
    │   ├── step/                       # 56 watertight B-Rep STEP solids
    │   ├── bought_solids/              # 25 datasheet-exact off-the-shelf module STLs
    │   ├── assets/                     # Combined 81 STLs for MuJoCo & Atlas
    │   ├── mjcf/                       # kkachi_v6.xml & kkachi_v6_skates.xml
    │   ├── bundle_v6/                  # kkachi_v6.app + unpacked ONNX actors & controller.toml
    │   ├── atlas_v6/                   # Interactive 11-chapter 3D Hardware Atlas (serve_atlas.py)
    │   ├── cad_v6_manifest.json        # Per-part bounding boxes, volumes, watertight flags
    │   ├── audit_cad_v6_report.json    # Machine-readable Gate 1–6 verification output
    │   ├── verify_v6_report.json       # Machine-readable 9/9 MuJoCo ONNX benchmark output
    │   ├── kkachi_v6_4view_master.png  # 4-view master render
    │   ├── kkachi_v6_8skills_showcase.png # 8-skill action showcase render
    │   ├── kkachi_v6_xray_packaging.png   # Internal packaging X-ray render
    │   ├── BOM_v6_LOWCOST.csv          # Complete 22-line BOM (₩154,600 robot / ₩173,000 all-in)
    │   ├── BOM_v6_TEST_KIT_STAGE1.csv  # 11-line Stage-1 verification test cart (₩73,300)
    │   ├── ASSEMBLY_GUIDE_KO.md        # 30-step Korean beginner assembly & wiring manual
    │   ├── NOTION_SYNC_READY_v6.md     # Copy of Korean Notion sync sheet
    │   └── README.md
    └── v5_open/                        # Archive: ₩953k 18-DoF DYNAMIXEL XL330-M288-T + 3D Atlas
        ├── build_cad_v5.py / audit_cad_v5.py / build_mjcf_v5.py
        ├── train_and_pack_v5.py / verify_v5_all.py / deploy_v5_dynamixel.py / eye_ai_v5.py
        ├── play_kkachi_v5_server.py / atlas_v5/
        ├── stl_print_mm/ (58 STLs) / step/ (58 STEPs) / bought_solids/ (30 STLs) / assets/
        ├── mjcf/ / bundle_v5/ / BOM_v5_OPEN_SOURCE.csv / ASSEMBLY_GUIDE_KO.md
        └── audit_cad_v5_report.json / verify_v5_report.json / README.md
```

---

## 2. Exact Copy-Paste Reproduction Commands

Install Python dependencies in a clean Python 3.10+ environment:

```bash
pip install build123d trimesh manifold3d mujoco onnxruntime torch pillow pyyaml numpy
```

Run all audits and interactive viewers from the **repository root**:

```bash
# 1. Re-run 6-Gate CAD + sub-1.0mm manifold3d real-world physical assembly audit (v6.0 Lite)
python3 kkachi_droid/v6_lite/audit_cad_v6.py

# 2. Re-run 9-benchmark 1 kHz 5.0V (0.30/0.19 N·m) IMU-only ONNX closed-loop physics verification
python3 kkachi_droid/v6_lite/verify_v6_all.py

# 3. Re-run 50 Hz virtual I2C loopback self-test (PCA9685 + MPU6050 fall recovery + VL53L0X cliff brake)
python3 kkachi_droid/v6_lite/deploy_v6_pca9685.py --self-test --loopback-test

# 4. Launch Interactive 3D Hardware Atlas Monograph (http://127.0.0.1:8780)
python3 kkachi_droid/v6_lite/atlas_v6/serve_atlas.py --port 8780

# 5. Launch Live 50 Hz ONNX 3D Physics Studio (http://127.0.0.1:8765)
python3 kkachi_droid/v6_lite/play_kkachi_v6_server.py --port 8765
```

Optional full-from-scratch regeneration (CAD B-Rep rebuild -> MJCF -> ONNX retrain):

```bash
python3 kkachi_droid/v6_lite/build_cad_v6.py
python3 kkachi_droid/v6_lite/build_mjcf_v6.py
python3 kkachi_droid/v6_lite/train_and_pack_v6.py
```

Optional v5.1 DYNAMIXEL archive audit commands:

```bash
python3 kkachi_droid/v5_open/audit_cad_v5.py
python3 kkachi_droid/v5_open/verify_v5_all.py
python3 kkachi_droid/v5_open/deploy_v5_dynamixel.py --self-test --loopback-test
```

---

## 3. Verified Ground-Truth Metrics (`kkachi_droid/v6_lite`)

### 3.1 Gate 1–6 CAD & `manifold3d` Sub-1.0mm Assembly Audit (`audit_cad_v6_report.json`)

| Gate | Scope | Verified Result | Status |
|---|---|---|---|
| **Gate 1** | Watertight B-Rep STLs, STEPs & DFM | **`56/56`** watertight single-body STLs (`47` printed robot body parts + `9` optional desk/skate props), `56/56` valid STEPs, `0` disconnected structural parts, `0` missing DFM parts, battery door `75.78 × 15.90 × 13.11 mm` fits `2S 850mAh` LiPo | **PASS** |
| **Gate 1 (Proportions & Mass)** | Master-Photo 2.5-Head Chibi Geometry | Standing height **`245.0 mm`**, head width **`105.6 mm`** > torso width **`99.6 mm`** (`1.0602×` true chibi), `L_thigh = L_shin = 36.35 mm`, total CAD robot mass **`444.2 g`** (`328.6 g` bought + `115.6 g` printed), CoM `[2.16, -0.08, 127.31] mm` | **PASS** |
| **Gate 2** | Static OBB Clashes, Overlaps & Pebble Integrity | **`0`** bought-vs-bought clashes, **`0`** bought-vs-printed overlaps (`0.00 mm³`), **`0`** spotless cream pebble exterior breaches across all `25` bought modules & `47` printed body parts | **PASS** |
| **Gate 3** | 14/14 PWM Motion Servo Coaxial Alignment | **`14/14`** pass (`8/8` `MG92B` @ `31.0 mm` axis / `5.40 mm` spline offset, `6/6` `MG90S` @ `29.0 mm` axis / `5.25 mm` spline offset), **`0.000 mm`** coaxial & width error | **PASS** |
| **Gate 4** | Full-Size Datasheet Module Envelopes | **`25/25`** bought components match exact datasheet dimensions (`Pi Zero 2 WH`, `PCA9685`, `Hobbywing 5.0V 8A UBEC`, `2S 850mAh LiPo`, `WAGO 221-412`, `SK16` iris, `OV5647`, `GH-S37D`, `MPU6050`, `VL53L0X`, `USB Speaker+Mic`, `14` motion servos) | **PASS** |
| **Gate 5** | 12-Pose MuJoCo Dynamic Kinematic Sweep | **`12/12`** poses = **`0`** collisions (`standing_home`, `head_roll ±25°`, `neck_pitch ±30°`, `curious_tilt_combo`, `walk_stride L/R`, `soccer_kick windup/strike`, `scholar_bow`, `wing_hug`; `0` head-vs-torso penetrating points at `±25°`) | **PASS** |
| **Gate 6.1** | Servo Flanges, Horns & MR52ZZ Idler Ears | **`15/15`** servo flange M2 bolt holes (`27.8/27.5/24.0 mm`) + horn tip clearances, **`10/10`** non-punch-through `3.55 mm` `MR52ZZ` idler ears (`0.95 mm` backing lip, `Ø5.15 × 2.6 mm` seat) | **PASS** |
| **Gate 6.2** | Plugged-In Connector & Cable-Bend Envelopes | **`7/7`** real plugged connector envelopes (`PCA9685` JR plugs & green terminal, `XT30` loop, open `WAGO` levers, `Pi Zero` OTG / 40-pin Dupont / 22-pin CSI bend) = **`0.00 mm³`** clash | **PASS** |
| **Gate 6.3** | JR-Plug Wire Routing Pass-Through Slots | **`9/9`** slots pass `8.2 × 3.2 mm` JR-plug prism check at **`0.00 mm³`** (`neck_collar`, `neck_pitch_clevis`, `neck_roll_bridge`, L/R `hip_roll_clevis`, `thigh_mech`, `shin_mech`) | **PASS** |
| **Gate 6.4** | Mating Zero-Overlap, Coaxial Anchors & Linkages | **`19/19`** mating STL pairs `0.00 mm³`, `4/4` skate wheel clearances, `2/2` coaxial rack anchors `(48.0, ±10.5)`, `2/2` open-top battery-door hex-nut pockets, **`4/4`** Pi Zero `58×23 mm` M2.5 standoffs on `v6_head_rear_lid.stl`, `SK16` pin & lever fork verified | **PASS** |
| **Gate 6.5** | Unobstructed `Ø4.5 mm` Screwdriver Access Rays | **`12/12`** continuous rays verified at `0.00 mm³` (`2` `+Z` rack anchors, `4` `-Z` underside torso clamshell tunnels, `4` `-X` head rear-lid screws, `2` `-Z` battery-door screws) | **PASS** |
| **Gate 6.6** | 3D Linear Insertion-Path Sweeps | **`7/7`** multi-step insertion sweeps (`PCA9685`, `UBEC`, `WAGO`, `rack`, `Pi Zero 2 WH`, `upper_dome`, and `2S LiPo + XT30` vertical `-Z` insertion `0..88 mm` between bolted legs) = **`0.00 mm³`** | **PASS** |

> **Audit Note on Sub-Check Counts:** `audit_cad_v6.py` tests `12` exact screwdriver rays (`2 + 4 + 4 + 2`) and `7` distinct linear insertion sweeps (sweeping `8` combined object-target paths including `LiPo+XT30` across `12` leg/torso obstacle meshes). Reviewers can inspect lines `607–938` of [`kkachi_droid/v6_lite/audit_cad_v6.py`](./kkachi_droid/v6_lite/audit_cad_v6.py) directly.

### 3.2 9-Benchmark 1 kHz IMU-Only ONNX Physics Verification (`verify_v6_report.json`)

- **Actuator Physics Envelope:** Honest `5.0 V` rail — Legs (`8× MG92B`) plateau **`0.30 N·m`**, Upper Body (`6× MG90S`) plateau **`0.19 N·m`**, cutoff **`100.0 RPM`**, open-loop PWM observation **`144D -> 14D`** at **`50 Hz`** (IMU orientation/gyro + previous commanded positions only; **zero fake joint-encoder reads**).
- **Cross-Host ONNX Parity:** `max_obs_diff = 0.0`, `max_target_diff = 0.0` across all `8` skills (`locomotion`, `standup`, `soccer_kick`, `wing_hug_deliver`, `roller_skate_glide`, `curious_greet`, `scholar_bow`, `kkachi_dance`).

| # | Benchmark | Key Verified Metrics | Peak Torque | Max Thermal | Status |
|---|---|---|---|---|---|
| 1 | `stand_push_1N` | `dx=+0.9 mm`, `dy=-0.4 mm`, `final_z=133.1 mm`, `final_tilt=0.77°`, `max_tilt=2.16°` | `0.1024 N·m` | `0.3%` | **PASS** |
| 2 | `onnx_chibi_walk` | `dx=+203.2 mm`, `dy=+20.6 mm`, `final_z=139.4 mm`, `final_tilt=3.38°`, `max_tilt=8.14°` | `0.2497 N·m` | `2.9%` | **PASS** |
| 3 | `onnx_soccer_kick` | `ball_travel=256.9 mm`, `dx=+67.6 mm`, `final_z=133.3 mm`, `final_tilt=0.29°` | `0.2078 N·m` | `1.0%` | **PASS** |
| 4 | `onnx_wing_hug_carry` | `scroll_held=96 ticks`, `dropped_z=8.1 mm`, `dx=+18.7 mm`, `final_tilt=0.51°` | `0.1885 N·m` | `1.2%` | **PASS** |
| 5 | `onnx_roller_skate_glide` | `dx=+162.5 mm`, `dy=+9.6 mm`, `final_z=163.8 mm`, `final_tilt=0.83°`, `max_tilt=3.06°` | `0.3000 N·m` | `17.8%` | **PASS** |
| 6 | `onnx_4way_self_righting (front)` | `final_z=136.6 mm`, `final_tilt=0.53°` | `0.3000 N·m` | — | **PASS** |
| 7 | `onnx_4way_self_righting (back)` | `final_z=133.3 mm`, `final_tilt=1.46°` | `0.3000 N·m` | — | **PASS** |
| 8 | `onnx_4way_self_righting (right)` | `final_z=135.6 mm`, `final_tilt=2.80°` | `0.3000 N·m` | — | **PASS** |
| 9 | `onnx_4way_self_righting (left)` | `final_z=133.2 mm`, `final_tilt=0.53°` | `0.3000 N·m` | — | **PASS** |

### 3.3 Exact BOM Totals (KRW)

| BOM File | Scope | Line Items | Total (KRW) |
|---|---|---:|---:|
| [`kkachi_droid/v6_lite/BOM_v6_LOWCOST.csv`](./kkachi_droid/v6_lite/BOM_v6_LOWCOST.csv) | Pure Robot Hardware (`is_robot_part=true`, `ACT/PWR/BUS/CMP/SEN/AUD/LED/OPT/MEC`) | 19 | **`₩154,600`** |
| [`kkachi_droid/v6_lite/BOM_v6_LOWCOST.csv`](./kkachi_droid/v6_lite/BOM_v6_LOWCOST.csv) | **All-In Kit** (Robot + `USB 2S Charger ₩3,200` + `M2 Screwdriver ₩1,800` + `4-Color 700g Mini Filament Bundle ₩13,400`) | 22 | **`₩173,000`** |
| [`kkachi_droid/v6_lite/BOM_v6_TEST_KIT_STAGE1.csv`](./kkachi_droid/v6_lite/BOM_v6_TEST_KIT_STAGE1.csv) | **Stage-1 Beginner Verification Cart** (`2× MG92B`, `PCA9685`, `Dupont/OTG`, `Pi Zero 2 WH`, `32GB MicroSD`, `UBEC`, `WAGO+XT30`, `10× MR52ZZ`, `M2 Kit`, `Driver`, `250g Black Spool`) | 11 | **`₩73,300`** |
| [`kkachi_droid/v5_open/BOM_v5_OPEN_SOURCE.csv`](./kkachi_droid/v5_open/BOM_v5_OPEN_SOURCE.csv) | Archive: 18-DoF DYNAMIXEL XL330-M288-T Reference Build (w/ spares) | 26 | `₩953,000` |

---

## 4. Honest Engineering Caveats & Sim-to-Real Notes

An external auditor should evaluate this release with full transparency about what is **computationally verified** versus what still requires **physical bench validation**:

1. **Not Yet Physically 3D-Printed or Assembled:** Every CAD part, clearance, insertion sweep, and MuJoCo control policy has passed deterministic digital verification (`Gate 1–6`, `9/9` MuJoCo benchmarks, and virtual I2C loopback), **not** a physical bench build. Hardware bring-up should start with [`BOM_v6_TEST_KIT_STAGE1.csv`](./kkachi_droid/v6_lite/BOM_v6_TEST_KIT_STAGE1.csv) (`₩73,300`).
2. **FDM Printer XY Tolerance Test-Print Required First:** Before printing all `56` STLs, print a single leg-joint test piece — specifically [`kkachi_droid/v6_lite/stl_print_mm/v6_left_shin_mech.stl`](./kkachi_droid/v6_lite/stl_print_mm/v6_left_shin_mech.stl) (plus `v6_left_ankle_clevis.stl`) — to verify your printer's actual XY shrinkage/elephant's-foot compensation on the `Ø5.15 × 2.6 mm` `MR52ZZ` press-fit bearing seat, `4.2 mm` captive M2 hex-nut pockets, `Ø2.2 mm` flange holes, and `MG92B` `31.0 mm` clevis width.
3. **Mandatory Pre-Soldered SKU Verification Before Ordering:** To keep assembly strictly zero-solder, buyers **must** verify factory-soldered pin-header SKU photos/variants on all four boards:
   - **`Raspberry Pi Zero 2 WH`** (must end in **`WH`** — factory 40-pin GPIO header installed; do not buy bare `2 W`).
   - **`PCA9685` 16-Channel PWM Board** (must have pre-soldered `16×3`-pin servo headers, 6-pin I2C header, and green `V+/GND` screw terminal).
   - **`GY-521 MPU6050`** and **`VL53L0X`** breakouts (must select the factory-welded `2.54 mm` pin-header option, not loose unsoldered pin strips).
   - **`OV5647` Mini Camera** (must include the narrow `22-pin 0.5 mm` Pi Zero CSI ribbon cable).
   - **`Hobbywing 5.0V/6.0V 8A UBEC`** (physically confirm the jumper cap sits on **`5.0V`**, never `6.0V`, before connecting Pi Zero 2 WH).
4. **Open-Loop `MG92B` / `MG90S` Servo Zero-Trim & Sim-to-Real Calibration:** Hobby PWM servos have no internal joint position feedback, exhibit `±1°–2°` horn spline quantization (`20–25T` spline steps) plus gear backlash, and vary slightly in deadband and pulse-width-to-angle gain across clones. Real hardware bring-up requires:
   - Running `python3 kkachi_droid/v6_lite/deploy_v6_pca9685.py --center-servos` **before** bolting any servo horn.
   - Measuring and storing per-channel microsecond zero-trim offsets (`servo_trim_us`) and verifying joint direction signs on the bench (`--test-channel 0..14`) before attempting bipedal walking or self-righting.
   - Expecting iterative real-world gait/CoM tuning (e.g., ankle pitch trim and TPU sole friction matching) because hobby micro-servo torque curves under `2S LiPo` sag and unmodeled cable stiffness will differ from idealized MuJoCo contacts.
5. **High-Torque Skills (`roller_skate_glide`, `4-way self-righting`) Run at `0.30 N·m` Stall Limit:** As shown in `verify_v6_report.json`, walking (`0.2497 N·m`, `2.9%` thermal) and kicking (`0.2078 N·m`, `1.0%` thermal) operate comfortably below `0.30 N·m`, while `roller_skate_glide` (`0.3000 N·m`, `17.8%` thermal) and `4-way self-righting` (`0.3000 N·m`) touch the `MG92B` stall plateau. Avoid continuous back-to-back self-righting cycles on real hardware to prevent micro-servo overheating or gear wear.
