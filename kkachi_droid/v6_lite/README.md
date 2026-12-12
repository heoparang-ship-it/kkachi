# KKACHI-Droid v6.0 — Ultra-Low-Cost Plug-and-Play Physical AI Chibi Companion (~₩155k)

> **v6.2 update (2026-12-12)** — read [`CHANGELOG_v6.2_KO.md`](./CHANGELOG_v6.2_KO.md) first: lighter build (~530 g), new folding legs (ankle servo on the foot), 6 V servo rail + separate 5 V Pi regulator, iris and speaker removed, self-righting in all 4 directions is back on by default.
>
> **v6.1 update (2026-12-11)** — read [`CHANGELOG_v6.1_KO.md`](./CHANGELOG_v6.1_KO.md) first. Real printed mass is ~357 g (robot ~690 g, not 444 g); UBEC is now the Hobbywing UBEC 5A V2 Air; MPU6050 and VL53L0X moved into the torso; exact-boolean collision audit found and fixed/limited part-on-part hits; self-righting is disabled by default; new BOM total in `BOM_v6_LOWCOST.csv`. Numbers below are the original v6.0 claims.

**KKACHI-Droid v6.0 Ultra-Low-Cost Edition** preserves the exact **1:1 Master Photo 2.5-Head Chibi Design** (`105.6 mm` Matte Ink-Black Leica Rangefinder Head > `99.6 mm` Spotless Warm Oat-Cream River-Pebble Torso = `1.060×`, `245.0 mm` standing height, `444.2 g` assembled mass — ~25% lighter!) while cutting **83%** off the `₩953,000` DYNAMIXEL v5.1 edition with **100% plug-and-play tool-free connectors**, **one M2 screwdriver**, **6-Gate sub-1.0mm real-world assembly verification (`0.00 mm³` interference)**, and honest **`5.0V` IMU-only open-loop PWM Physical AI (`0.30 N·m / ±1.0°` backlash)**!

- **Full Ultra-Low-Cost Bill of Materials (AliExpress Choice / Domestic)**: [`BOM_v6_LOWCOST.csv`](./BOM_v6_LOWCOST.csv) (`22` items · **`₩154,600`** pure robot parts · **`₩173,000`** All-In w/ 4-color mini filament bundle, USB 2S charger & M2 screwdriver kit)
- **Stage-1 Beginner Test Cart (Verify Fit & Electronics First!)**: [`BOM_v6_TEST_KIT_STAGE1.csv`](./BOM_v6_TEST_KIT_STAGE1.csv) (`11` items · **`₩73,300`** — `2× MG92B` + `PCA9685` + `Pi Zero 2 WH` + `UBEC` + `WAGO 221-412` + `MR52ZZ` + M2 kit + `250g` black spool)
- **Korean Beginner Step-by-Step Build & Wiring Manual**: [`ASSEMBLY_GUIDE_KO.md`](./ASSEMBLY_GUIDE_KO.md) (`56/56` STLs + `30`-Step Index + `WAGO 221-412` / `PCA9685` `CH 0..14` / `I2C` ASCII Wiring Diagrams)
- **Interactive 3D Hardware Atlas (Web Monograph)**: [`atlas_v6/index.html`](./atlas_v6/index.html) — run `python3 atlas_v6/serve_atlas.py --port 8780` → **`http://127.0.0.1:8780/`** (11-chapter interactive 3D X-ray/exploded scrollytelling of all `81` STLs, to-scale knolling + fastener/WAGO flat-lays, Stage-1 `₩73,300` BOM filter, `10` to-scale module SVGs, `CH 0..14` proportional harness + `12:1` connector pinout faces, and `30` clickable isometric CAD assembly tiles!)
- **Live 50 Hz ONNX 3D Physics Studio**: run `python3 play_kkachi_v6_server.py --port 8765` → **`http://127.0.0.1:8765/`**

---

## 1. Real-World Hardware Fixes & Verified Specifications (v6.0)

| Subsystem | Exact Verified Hardware / Architecture |
|---|---|
| **3 Real-World Hardware Fixes** | ① **`2× WAGO 221-412` Lever-Nut Connectors + Factory Bare-End `XT30` Male 18AWG Lead** clamp Hobbywing UBEC's input wires with zero tools (lift orange lever → insert → snap shut!). ② **Factory-Pinned `PCA9685` 16ch PWM Board** accepts all `15` servo 3-pin JR/Dupont plugs directly on `CH 0..14` and clamps UBEC 5.0V Output #1 into its built-in green `V+/GND` screw terminal with one M2 driver. ③ **`10× MR52ZZ (2.0 × 5.0 × 2.5 mm)` Bearings** match `M2` bolts (`Ø2.0 mm`) with **0.00 mm radial play** inside `Ø5.15 × 2.6 mm` hand-press clevis seats! |
| **Chibi Proportions & Mass** | **`245.0 mm`** tall · **`444.2 g`** CAD robot mass (`328.6 g` bought/hardware + `115.6 g` printed body; `L_thigh = L_shin = 36.35 mm`; `56/56` watertight single-body STLs & STEPs, `Head 105.6 mm > Spotless Pebble Torso 99.6 mm` = `1.060×`) |
| **Gate-6 Sub-1.0mm Assembly (`0.00 mm³`)** | `15/15` exact servo flange M2 bolt holes (`27.8/27.5/24.0 mm`) & `+4.5/+3.5 mm` horn stackups (`0.25 mm` axial play) · `10/10` non-punch-through `3.55 mm` `MR52ZZ` idler ears (`0.95 mm` backing lip) · `9/9` **`9.0 × 4.2 mm`** JR-plug wire slots · **`4` underside `Ø4.5 mm` clamshell screwdriver tunnels** (`(47.5, ±18.5)`, `(-31.5, ±18.5)`, zero visible holes on pebble!) · **`Ø5.2 mm` `+Z` rack-anchor access bores** at `(48.0, ±10.5)` · **`4/4` Pi Zero `58×23 mm` M2.5 standoffs** on `v6_head_rear_lid.stl` · `0.00 mm³` across all 7 plugged-connector envelopes & 8 linear 3D insertion sweeps! |
| **Motion Actuators (14+1 PWM)** | **`8× TowerPro MG92B`** (`22.8×12.0×31.0 mm`, `13.8 g`, `31.0 mm` axis, `5.40 mm` spline offset, `0.30 N·m @ 5.0V`, `±1.0°` backlash) on 4-DoF × 2 Legs (`CH 0..7`: `hip_roll`, `hip_pitch`, `knee`, `ankle`) + **`6× MG90S`** (`22.5×12.0×29.0 mm`, `13.4 g`, `29.0 mm` axis, `5.25 mm` spline offset, `0.19 N·m @ 5.0V`, `±1.25°` backlash) on Neck (`CH 8..10`), 1-DoF C-Arch Wings (`CH 11..12`), and `44°` Magpie Tail (`CH 13`) + **`1× GH-S37D`** (`CH 14`) driving **`SK16`** Metal Iris |
| **15th-Channel Leica Optical Eye** | Real **`Ø26.0 × 4.8 mm` `SK16` 10-blade blued-steel mechanical iris** driven via printed forked lever (`v6_head_iris_lever.stl`) & **`GH-S37D`** (`PCA9685 CH 14`, `900–2100 µs`, `<120 ms` 100% physical privacy shutter) + **`OV5647` 5MP Pi Zero Mini Camera** (with dedicated `22-pin` CSI ribbon included!) |
| **Torso Vault & Head Compute** | **Torso (`v6_torso_electronics_rack.stl` anchored coaxially at `(48.0, ±10.5)` via `Ø5.2 mm` `+Z` access bores + underside `v6_torso_battery_door.stl` `75.78×15.90×13.11 mm`)**: `PCA9685 16ch` (`I2C 0x40`), `Hobbywing 5.0V 8A UBEC`, `2× WAGO 221-412` bay, and `2S 7.4V 850mAh XT30 LiPo` (`55×30×15.5 mm`, power ON/OFF via `XT30` plug inside underside hatch — zero holes on cream pebble!). **Head (`v6_head_rear_lid.stl` w/ `4×` `58×23 mm` M2.5 standoffs + `v6_head_front_shell.stl`)**: `Raspberry Pi Zero 2 WH` (factory 40-pin header), `MPU6050` IMU (`I2C 0x68`), `VL53L0X` ToF Cliff Sensor (`I2C 0x29`), driverless `Mini USB Speaker+Mic`, and pre-wired `3mm` Emerald LED (`GPIO26` Pin 37/39) |
| **Honest IMU-Only 50 Hz ONNX AI** | **`bundle_v6/kkachi_v6.app`** (`144D -> 14D` IMU-only + prev-command ONNX policies — **ZERO fake servo encoder cheating!** Trained at honest `5.0V` `MG92B`/`MG90S` torque curves & `±1.0°`/`±1.25°` backlash; automatic `MPU6050` `>48°` fall-to-standup & `VL53L0X` desk-cliff emergency walk-inhibit brake) |

---

## 2. Quick-Start Reproduction & Beginner Hardware Assembly CLI

### A. CAD, 5-Gate DFM Audit, IMU-Only Policy Training & Live Servers

```bash
# 1. Generate all 56 watertight B-Rep STLs (stl_print_mm/*.stl) and STEP CAD files
python3 build_cad_v6.py

# 2. Run 6-Gate physical CAD, 14/14 coaxial MG92B/MG90S, sub-1.0mm real-world assembly & 12-pose collision audit
python3 audit_cad_v6.py

# 3. Build calibrated 1 kHz MuJoCo scenes (standard oak desk + CLICK! snap-on roller-skates)
python3 build_mjcf_v6.py

# 4. Train honest IMU-only 5.0V (0.30 N*m / +-1.0 deg backlash) 144D->14D ONNX policies & pack bundle_v6/kkachi_v6.app
python3 train_and_pack_v6.py

# 5. Run full 9-benchmark 1 kHz closed-loop ONNX physics verification & master renders
python3 verify_v6_all.py

# 6. Launch Interactive 3D Hardware Atlas Monograph (http://127.0.0.1:8780)
python3 atlas_v6/serve_atlas.py --port 8780

# 7. Launch live interactive 50 Hz ONNX 3D Web Studio (http://127.0.0.1:8765)
python3 play_kkachi_v6_server.py --port 8765
```

### B. Beginner Bench Setup, Wiring Verification & 50 Hz Runtime

Follow [`ASSEMBLY_GUIDE_KO.md`](./ASSEMBLY_GUIDE_KO.md) for the complete Korean step-by-step build guide, Stage-1 `₩73,300` test-cart workflow, 56-STL printing table, and exact `WAGO 221-412` / `PCA9685` / `I2C` diagrams:

```bash
# Step 1 (CRITICAL — Before bolting any horn!): Center ALL 15 channels (CH 0..14) to 1500 us (0 deg)
python3 deploy_v6_pca9685.py --center-servos

# Step 2 (Bench check): Gently wiggle a single channel (+-15 deg) to verify plug order CH 0..14
python3 deploy_v6_pca9685.py --test-channel 0

# Step 3: Full pre-flight wiring check (I2C scan 0x40/0x68/0x29 + CH 0..14 table + SK16 iris sweep + GPIO26 LED)
python3 deploy_v6_pca9685.py --check-wiring --i2c-bus 1

# Step 4: Virtual I2C loopback self-test on any PC/Mac (PCA9685 + MPU6050 fall recovery + VL53L0X cliff brake)
python3 deploy_v6_pca9685.py --self-test --loopback-test

# Step 5: Launch live 50 Hz IMU-only autonomous runtime on Raspberry Pi Zero 2 WH (Ctrl+C for safe park)
python3 deploy_v6_pca9685.py --i2c-bus 1 --app bundle_v6/kkachi_v6.app
```
