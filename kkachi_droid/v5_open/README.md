# KKACHI-Droid v5.1 — Plug-and-Play Single-Screwdriver Physical AI Chibi Companion

**KKACHI-Droid v5.1** combines the **1:1 Master Photo 2.5-Head Chibi Design** (`105.6 mm` Matte-Black Leica Rangefinder Head > `99.6 mm` Spotless Warm Oat-Cream River-Pebble Torso, `246.0 mm` standing height, `595.8 g` assembled mass) with a **100% Plug-and-Play Connector & Single-Screwdriver Beginner Hardware Architecture** and honest **`5.0V (0.42 N·m)` closed-loop ONNX Physical AI**.

- **Bill of Materials (AliExpress + Domestic ROBOTIS)**: [`BOM_v5_OPEN_SOURCE.csv`](./BOM_v5_OPEN_SOURCE.csv) (`26` items · `₩953,000` w/ spares)
- **Korean Beginner Step-by-Step Build & Wiring Manual**: [`ASSEMBLY_GUIDE_KO.md`](./ASSEMBLY_GUIDE_KO.md) (`58/58` STLs + `30`-Step Index + Pin-by-Pin Connector Tables)
- **Interactive 3D Hardware Atlas (Web Monograph)**: [`atlas_v5/index.html`](./atlas_v5/index.html) — run `python3 atlas_v5/serve_atlas.py --port 8780` → **`http://127.0.0.1:8780/`** (11-chapter interactive 3D X-ray/exploded scrollytelling of all `88` STLs, to-scale knolling + fastener flat-lays, `10` to-scale module SVGs, `31`-cable proportional harness + `12:1` connector pinout faces, and `30` clickable monochrome isometric CAD assembly tiles!)
- **Live 50 Hz ONNX 3D Physics Studio**: run `python3 play_kkachi_v5_server.py --port 8765` → **`http://127.0.0.1:8765/`**

---

## 1. Verified Hardware & Physical AI Specifications (v5.1)

| Subsystem | Exact Verified Hardware / Architecture |
|---|---|
| **Chibi Proportions & Mass** | **`246.0 mm`** tall · **`595.8 g`** robot mass (`471.4 g` off-the-shelf + `124.4 g` printed body; `52/52` structural STLs print as single connected bodies; `Head 105.6 mm > Spotless Pebble Torso 99.6 mm` = `1.060x` true 2.5-head chibi; `58/58` watertight B-Rep STLs & STEPs, `0` OBB clashes, `0` dynamic pose collisions) |
| **Single-Screwdriver DFM** | `Ø2.2 mm` M2 through-holes + **`4.2 mm` captive M2 hex-nut pockets** + **`Ø6.15 × 2.6 mm` thumb press-fit seats for `10× MR63ZZ (3×6×2.5 mm)` miniature idler ball bearings** + `5.5 × 4.0 mm` smooth X330 plug channels |
| **Motion Actuators (18-DoF)** | **`18× ROBOTIS DYNAMIXEL XL330-M288-T`** (`20.0×34.0×26.0 mm`, `18.0 g`, `18/18` true `26.0 mm` rotation axis at `0.000 mm` coaxial error, honest **`5.0V` spec: `0.42 N·m` stall & `103 RPM`**, `AS5601` 12-bit 4096 magnetic encoder, Mode 3 & compliant `350 mA` Mode 5 on a single `4 Mbps` Protocol 2.0 TTL bus) |
| **10-DoF Coaxial Legs & Skates** | `5-DoF × 2` (`hip_yaw`, `hip_roll`, `hip_pitch`, `knee`, `ankle`) reverse-angled `>` avian clevises (`L_thigh = 39.25 mm`, `L_shin = 38.60 mm`) + charcoal TPU stadium footpads with magnetic **`CLICK!` Snap-On Mini Roller-Skates** & **Nest Dock** |
| **Expressive Upper Body (8-DoF)** | `3-DoF` double-supported gimbal neck (`yaw`, `pitch ±30°`, `head_roll ±25°`) + `2-DoF × 2` symmetric flush teardrop wings (`HOME = 2.30 rad` swept-back flanks + compliant tummy memo-scroll hug + 4-way self-righting) + `1-DoF` `44°` sapphire-tip magpie tail |
| **19th-Axis Leica Optical Eye** | Real **`Ø26.0 mm` `SK16` 10-blade metal mechanical iris** driven via printed forked lever (`v5_head_iris_lever.stl`) & **`GH-S37D` 3.7g PWM servo** (`GPIO13`, `<120 ms` 100% physical privacy shutter) + **Raspberry Pi Camera Module 3** (12MP HDR AF + Zero `22-to-15-pin` CSI ribbon) |
| **Plug-In Compute, Sensors & Power** | **`Raspberry Pi Zero 2 WH`** (factory pre-installed 40-pin GPIO header in `v5_head_rear_lid.stl`) + plug-on **Qwiic / STEMMA QT I2C** sensors (`Adafruit BNO085` `0x4A`, `VL53L8CX` 8×8 dToF `0x29`, `PN532` NFC `0x24`) + driverless **Mini USB Speaker+Mic** + 4-slot torso vault (`v5_torso_electronics_rack.stl` + 2-screw underside `v5_torso_battery_door.stl` with `57.6×16.2 mm` bay housing `2S 7.4V 850mAh XT30 LiPo`; power ON/OFF = plug/unplug `XT30` inside the hatch, zero visible holes on the cream pebble; factory Fixed-Jumper **`5.0V 8A` Hobbywing UBEC**, `X330 6-Port Power Hub`, and `ROBOTIS U2D2`) |
| **Universal 50 Hz Policy Bundle** | **`bundle_v5/kkachi_v5.app`** (`250D -> 18D` closed-loop ONNX actors trained at honest `5.0V / 0.42 N·m`, `<0.4 ms` CPU latency, SHA-256 + `reference.json` cross-host parity check before torque enable, automatic IMU fall-recovery & dToF cliff brake) |

---

## 2. Quick-Start Reproduction & Beginner Hardware Assembly CLI

### A. CAD, 5-Gate DFM Audit, 5.0V Policy Training & Live 3D Studio

```bash
# 1. Generate all 58 watertight B-Rep STLs (stl_print_mm/*.stl) and STEP CAD files
python3 build_cad_v5.py

# 2. Run 5-Gate physical CAD, 18/18 coaxial XL330, full-size module & 12-pose collision audit
python3 audit_cad_v5.py

# 3. Build calibrated 1 kHz MuJoCo scenes (standard oak desk + CLICK! snap-on roller-skates)
python3 build_mjcf_v5.py

# 4. Train closed-loop 5.0V (0.42 N*m) 250D->18D ONNX policies & pack bundle_v5/kkachi_v5.app
python3 train_and_pack_v5.py

# 5. Run full 9-benchmark 1 kHz closed-loop 5.0V ONNX physics verification & master renders
python3 verify_v5_all.py

# 6. Launch Interactive 3D Hardware Atlas Monograph (http://127.0.0.1:8780)
python3 atlas_v5/serve_atlas.py --port 8780

# 7. Launch live interactive 50 Hz ONNX 3D Web Studio (http://127.0.0.1:8765)
python3 play_kkachi_v5_server.py --port 8765
```

### B. Beginner Hardware Setup, Software Voltage/Sensor Check & 50 Hz Runtime

Follow [`ASSEMBLY_GUIDE_KO.md`](./ASSEMBLY_GUIDE_KO.md) for the complete Korean step-by-step build guide, 58-STL 3D printing table, and ASCII GPIO / `X330 6-Port Hub` wiring diagrams:

```bash
# Step 1 (Before bolting brackets!): Plug ONE servo in at a time to assign ID 1..18 + 4 Mbps baud
python3 deploy_v5_dynamixel.py --set-id 1 --port /dev/ttyACM0
# ... repeat for IDs 2 through 18 ...

# Step 2 (Before bolting brackets!): Verify safe 5.0V UBEC rail (4.6V..5.5V) & center all 18 horns to tick 2048
python3 deploy_v5_dynamixel.py --center-horns --port /dev/ttyACM0

# Step 3: Run Protocol 2.0 CRC-16 / byte-stuffing self-test & 120-cycle virtual 18-servo bus loopback test
python3 deploy_v5_dynamixel.py --self-test --loopback-test

# Step 4: Pre-flight diagnostic table (18x XL330 voltage/temp/ticks + Qwiic 0x4A/0x29/0x24 + GPIO13 SK16 iris + GPIO26 LED)
python3 deploy_v5_dynamixel.py --check-wiring --port /dev/ttyACM0 --i2c-bus 1

# Step 5: Launch live 50 Hz closed-loop autonomous runtime on Raspberry Pi Zero 2 WH (Ctrl+C for soft-park)
python3 deploy_v5_dynamixel.py --port /dev/ttyACM0 --baud 4000000 --app bundle_v5/kkachi_v5.app
```
