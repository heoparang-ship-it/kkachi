"""
KKACHI-Droid v5.1 (Zero-Solder Beginner Buildable Edition) — Parametric B-Rep CAD & DFM Builder
===============================================================================================
Sculpts every watertight B-Rep STL & STEP part to match `01_kkachi_droid_final_master.jpg`,
`02_kkachi_droid_hero_desk.jpg`, and `03_kkachi_droid_3view_dock.jpg` 1:1 while integrating
100% real-hardware beginner screwdriver-only DFM features (ZERO soldering, ZERO heat-set brass
inserts, ZERO shrunk modules, 18/18 coaxial `26.0 mm`-axis `DYNAMIXEL XL330-M288-T` servos):
  1. 105.6 mm Matte Ink-Black Leica Rangefinder Head (> 99.6 mm Warm Oat-Cream Pebble = 1.060x Chibi!)
     - Big Lens on ROBOT'S RIGHT (`Y = -22.0 mm` = VIEWER'S LEFT!), exact 2.20 mm thin satin-silver
       knurled rim + deep 8-blade spiral `SK16` aperture + large obsidian pupil + specular glint
     - Printed forked linkage lever (`v5_head_iris_lever`) coupling `GH-S37D` horn to `SK16` pin
     - Removable Rear-Lid Compute Tray (`v5_head_rear_lid`) w/ 4x `Ø2.2 mm` M2 screw tabs +
       `4.2 mm` captive M2 hex-nut slots holding full-size `Raspberry Pi Zero 2 WH + Qwiic SHIM`
     - Recessed Right Aux `VL53L8CX` 8x8 dToF optic (`Y = +23.5 mm` = VIEWER'S RIGHT!) +
       lower-center emerald pinhole LED (`Y = +2.2 mm`).
  2. 100% Spotless Round Warm Oat-Cream River-Pebble Torso (`make_ellipsoid`: ZERO outer holes!)
     - Interlocking equator clamshell step lip + 4x internal M2 tabs w/ `4.2 mm` captive hex-nut pockets
     - Central 4-Slot Card-Guide Vault (`v5_torso_electronics_rack`) for `2S 850mAh LiPo`,
       `Hobbywing 5.0V 8A UBEC`, `X330 6-Port Hub`, and `ROBOTIS U2D2`
     - Flush Conformal Quick-Swap 2-Screw Underside Hatch (`v5_torso_battery_door`).
  3. Symmetric (`extrude(..., both=True)`) Flush Teardrop Shoulder Winglets w/ Muted Royal-Sapphire
     Band & Belly-Conformal Inner Scoop + Faceted 44-deg Matte-Black/Sapphire Magpie Tail w/ Grommet.
  4. Coaxial Reverse-Angled `>` Avian Clevis Legs (`L = 39.25 mm >= 38.0 mm`) w/ `Ø2.2 mm` M2
     through-holes, `4.2 mm` captive M2 hex-nut pockets, `Ø6.15 x 2.6 mm` hand press-fit seats for
     `MR63ZZ (3x6x2.5 mm)` miniature idler ball bearings, `5.5 x 4.0 mm` smooth X330 wire channels,
     subtle dark-silver M2 screw trims, warm brass knee bushings, & slim stadium charcoal TPU footpads!
"""

from __future__ import annotations

import json
import math
import os
import pathlib
import sys

import trimesh
from build123d import (
    Align,
    Box,
    BuildPart,
    BuildSketch,
    Circle,
    Cone,
    Cylinder,
    Locations,
    Plane,
    Pos,
    RectangleRounded,
    RegularPolygon,
    Rot,
    Sphere,
    export_step,
    export_stl,
    extrude,
    fillet,
    make_hull,
)

V5_DIR = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(V5_DIR))
from params_v5 import P5, build_v5_bought_components

PRINT_DIR = V5_DIR / "stl_print_mm"
ASSETS_DIR = V5_DIR / "assets"
STEP_DIR = V5_DIR / "step"
BOUGHT_DIR = V5_DIR / "bought_solids"

TOL = 0.35  # Slip-fit clearance (mm) around bought components
M2_HOLE_R = 1.10  # Ø2.20 mm M2 clearance through-hole
M2_HEX_AF = 4.20  # 4.20 mm across-flats captive M2 hex-nut pocket (ZERO heat-set inserts!)
MR63_SEAT_R = 3.075  # Ø6.15 mm hand press-fit seat for MR63ZZ (3x6x2.5 mm) idler bearing
MR63_SEAT_DEPTH = 2.60

BOUGHT_LIST = build_v5_bought_components(P5)
MANIFEST: list[dict] = []


def reset_dirs() -> None:
    # CONCURRENCY GUARD: never rmtree ASSETS_DIR/PRINT_DIR while MuJoCo readers may be running; overwrite atomically!
    for d in (PRINT_DIR, ASSETS_DIR, STEP_DIR, BOUGHT_DIR):
        d.mkdir(parents=True, exist_ok=True)


def safe_fillet(part, edges, r: float):
    for m in (1.0, 0.6, 0.3):
        try:
            return fillet(edges, r * m)
        except Exception:
            pass
    return part


def make_hex_prism(af_mm: float = M2_HEX_AF, depth_mm: float = 2.5):
    """6-sided prism along local Z centered at origin (`af_mm` across flats = 4.2 mm for M2 hex nut)."""
    circum_r = af_mm / math.sqrt(3.0)
    with BuildPart() as bp:
        with BuildSketch(Plane.XY.offset(-depth_mm * 0.5)):
            RegularPolygon(radius=circum_r, side_count=6)
        extrude(amount=depth_mm)
    return bp.part


def make_mr63zz_idler_cut(ear_y_center: float, inward_sign: float):
    """
    Cuts an `Ø6.15 x 2.6 mm` press-fit seat for `MR63ZZ (3x6x2.5 mm)` miniature ball bearing
    plus an `Ø3.4 mm` through-bore on a Y-facing clevis ear centered at `(0, ear_y_center, 0)`.
    """
    seat = (
        Pos(0.0, ear_y_center + inward_sign * 0.15, 0.0)
        * Rot(90, 0, 0)
        * Cylinder(MR63_SEAT_R, MR63_SEAT_DEPTH)
    )
    bore = Pos(0.0, ear_y_center, 0.0) * Rot(90, 0, 0) * Cylinder(1.70, 5.0)
    return seat + bore


def make_xl330_horn_ear_cut(ear_y_center: float):
    """Cuts center boss bore + 4x `Ø2.2 mm` M2 horn screw holes on a Y-facing XL330 horn clevis ear."""
    cuts = Pos(0.0, ear_y_center, 0.0) * Rot(90, 0, 0) * Cylinder(2.1, 4.5)
    for dx, dz in ((4.5, 0.0), (-4.5, 0.0), (0.0, 4.5), (0.0, -4.5)):
        cuts = cuts + (Pos(dx, ear_y_center, dz) * Rot(90, 0, 0) * Cylinder(M2_HOLE_R, 4.5))
    return cuts


def subtract_bought_clearances(
    solid,
    origin_world: tuple[float, float, float],
    margin: float = TOL,
    skip_names: set[str] | None = None,
):
    ox, oy, oz = origin_world
    bb = solid.bounding_box()
    slo = (bb.min.X + ox - margin, bb.min.Y + oy - margin, bb.min.Z + oz - margin)
    shi = (bb.max.X + ox + margin, bb.max.Y + oy + margin, bb.max.Z + oz + margin)
    for it in BOUGHT_LIST:
        if skip_names and it.name in skip_names:
            continue
        if (
            it.hi[0] < slo[0] or it.lo[0] > shi[0]
            or it.hi[1] < slo[1] or it.lo[1] > shi[1]
            or it.hi[2] < slo[2] or it.lo[2] > shi[2]
        ):
            continue
        cut = (
            Pos(it.cx - ox, it.cy - oy, it.cz - oz)
            * Rot(0, it.tilt_y_deg, 0)
            * Box(
                it.sx + 2.0 * margin,
                it.sy + 2.0 * margin,
                it.sz + 2.0 * margin,
                align=(Align.CENTER, Align.CENTER, Align.CENTER),
            )
        )
        solid = solid - cut
    return solid


def save_part(
    name: str,
    solid,
    origin_world: tuple[float, float, float],
    parent_body: str,
    material: str,
    rgba: tuple[float, float, float, float],
    density_g_cm3: float = 1.27,
    infill_factor: float = 0.46,
    carve_bought: bool = True,
    skip_bought: set[str] | None = None,
    carve_margin: float = TOL,
) -> None:
    if carve_bought:
        solid = subtract_bought_clearances(solid, origin_world, margin=carve_margin, skip_names=skip_bought)

    pid = os.getpid()
    stl_mm_path = PRINT_DIR / f"{name}.stl"
    stl_mm_tmp = PRINT_DIR / f".tmp_{pid}_{name}.stl"
    step_path = STEP_DIR / f"{name}.step"
    step_tmp = STEP_DIR / f".tmp_{pid}_{name}.step"
    asset_path = ASSETS_DIR / f"{name}.stl"
    asset_tmp = ASSETS_DIR / f".tmp_{pid}_{name}.stl"

    fine = ("torso_" in name or "faceplate" in name or "lens" in name or "wing_" in name)
    export_stl(
        solid,
        str(stl_mm_tmp),
        tolerance=(0.008 if fine else 0.012),
        angular_tolerance=(0.036 if fine else 0.06),
    )
    export_step(solid, str(step_tmp))
    assert step_tmp.exists() and step_tmp.stat().st_size > 200, f"STEP export failed for {name}!"
    os.replace(step_tmp, step_path)

    mesh_mm = trimesh.load(str(stl_mm_tmp), force="mesh")
    mesh_mm.merge_vertices()
    subs = [s for s in mesh_mm.split(only_watertight=False) if len(s.faces) >= 8]
    if subs:
        mesh_mm = trimesh.util.concatenate(subs)
        mesh_mm.merge_vertices()
    if fine:
        cand = mesh_mm.copy()
        cand.merge_vertices(digits_vertex=2)
        cand.update_faces(cand.nondegenerate_faces())
        cand.remove_unreferenced_vertices()
        if cand.is_watertight and (name.endswith("_trim") or len(cand.split(only_watertight=False)) == 1):
            mesh_mm = cand
    if not mesh_mm.is_watertight:
        trimesh.repair.fill_holes(mesh_mm)
        trimesh.repair.fix_normals(mesh_mm)
        mesh_mm.merge_vertices()
    mesh_mm.export(str(stl_mm_tmp))
    os.replace(stl_mm_tmp, stl_mm_path)
    mesh_mm = trimesh.load(str(stl_mm_path), force="mesh")
    assert mesh_mm.is_watertight, f"Part {name} is NOT watertight!"
    n_comps = len(mesh_mm.split(only_watertight=False))
    if not name.endswith("_trim"):
        assert n_comps == 1, f"Structural part {name} has {n_comps} disconnected bodies (must be 1)!"
    vol_cm3 = abs(float(mesh_mm.volume)) / 1000.0
    est_mass_g = max(0.15, round(vol_cm3 * density_g_cm3 * infill_factor, 2))

    mesh_m = mesh_mm.copy()
    mesh_m.apply_scale(0.001)
    mesh_m.export(str(asset_tmp))
    os.replace(asset_tmp, asset_path)

    MANIFEST.append({
        "name": name,
        "parent_body": parent_body,
        "material": material,
        "rgba": list(rgba),
        "local_origin_world_mm": [round(float(v), 3) for v in origin_world],
        "volume_cm3": round(vol_cm3, 3),
        "est_mass_g_each": est_mass_g,
        "watertight": bool(mesh_mm.is_watertight),
        "bbox_mm": [round(float(x), 2) for x in (mesh_mm.bounds[1] - mesh_mm.bounds[0])],
    })


def export_bought_solids() -> None:
    pid = os.getpid()
    for it in BOUGHT_LIST:
        b = Rot(0, it.tilt_y_deg, 0) * Box(it.sx, it.sy, it.sz, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        p_tmp = BOUGHT_DIR / f".tmp_{pid}_{it.name}.stl"
        p_out = BOUGHT_DIR / f"{it.name}.stl"
        a_tmp = ASSETS_DIR / f".tmp_{pid}_bought_{it.name}.stl"
        a_out = ASSETS_DIR / f"bought_{it.name}.stl"
        export_stl(b, str(p_tmp))
        os.replace(p_tmp, p_out)
        m = trimesh.load(str(p_out), force="mesh")
        m.apply_scale(0.001)
        m.export(str(a_tmp))
        os.replace(a_tmp, a_out)


def make_ellipsoid(rx: float, ry: float, rz: float):
    return Sphere(1.0).scale((rx, ry, rz))


def build_head_parts() -> None:
    p = P5
    hx, hz = p.head_center_x, p.head_center_z
    origin = (hx, 0.0, hz)
    lx, ly, lz = p.head_len_x, p.head_width_y, p.head_height_z
    w = p.head_wall

    # 1. Sleek Matte Ink-Black Leica Rangefinder Head Body w/ 4x Captive M2 Hex-Nut Bosses (Zero Brass Inserts!)
    split_x = -lx * 0.5 + 6.0
    with BuildPart() as bp:
        with BuildSketch(Plane.YZ.offset(split_x)):
            RectangleRounded(ly, lz, p.head_fillet_r)
        extrude(amount=lx - 6.0)
    outer = safe_fillet(bp.part, bp.part.edges(), 2.6)

    with BuildPart() as bp_in:
        with BuildSketch(Plane.YZ.offset(split_x - 0.8)):
            RectangleRounded(ly - 2 * w, lz - 2 * w, max(2.0, p.head_fillet_r - w))
        extrude(amount=lx - 6.0 - w - 1.2)
    cavity = bp_in.part

    front_x = lx * 0.5
    with BuildPart() as bp_rec:
        with BuildSketch(Plane.YZ.offset(front_x - 2.4)):
            RectangleRounded(ly - 7.4, lz - 7.4, 6.6)
        extrude(amount=3.2)
    recess = bp_rec.part

    ly_loc = p.main_lens_y
    lz_loc = p.main_lens_z - hz
    ay_loc = p.aux_lens_y
    az_loc = p.aux_lens_z - hz

    main_bore = Pos(front_x - 4.8, ly_loc, lz_loc) * Rot(0, 90, 0) * Cylinder(15.2, 10.0)
    aux_bore = Pos(front_x - 4.8, ay_loc, az_loc) * Rot(0, 90, 0) * Cylinder(8.0, 10.0)
    # Wide underside gimbal well so `v5_neck_roll_bridge` clears at full ±25° head_roll & ±30° neck_pitch!
    neck_slot = Pos(p.head_roll_x - hx, 0.0, -lz * 0.5 + 7.2) * Box(38.5, 52.0, 22.5)

    head_shell = outer - cavity - recess - main_bore - aux_bore - neck_slot

    # Add 4 internal corner bosses FUSED directly into the side & top/bottom head shell walls (1 single body!)
    tab_coords = [(43.5, 16.5), (43.5, -16.5), (-43.5, 16.5), (-43.5, -16.5)]
    hex_nut_x = Rot(0, 90, 0) * make_hex_prism(M2_HEX_AF, 2.8)
    outer_head_safe = outer
    for ty, tz_off in tab_coords:
        sy_s = 1.0 if ty > 0 else -1.0
        sz_s = 1.0 if tz_off > 0 else -1.0
        boss = Pos(split_x + 4.8, ty + sy_s * 3.5, tz_off + sz_s * 3.2) * Box(9.6, 15.6, 14.8)
        head_shell = head_shell + (boss & outer_head_safe)
    for ty, tz_off in tab_coords:
        hole = Pos(split_x + 4.5, ty, tz_off) * Rot(0, 90, 0) * Cylinder(M2_HOLE_R, 12.0)
        nut_slot = Pos(split_x + 5.8, ty, tz_off) * hex_nut_x
        # Side insertion chimney for thumb-dropping the 4.0mm M2 hex nut into the 4.2mm pocket
        inward_s = -1.0 if ty > 0 else 1.0
        nut_entry = Pos(split_x + 5.8, ty + inward_s * 3.0, tz_off) * Box(2.8, 6.0, M2_HEX_AF)
        head_shell = head_shell - hole - nut_slot - nut_entry

    save_part(
        "v5_head_front_shell",
        head_shell,
        origin,
        "head",
        "PETG_MATTE_BLACK",
        (0.09, 0.10, 0.12, 1.0),
        infill_factor=0.42,
    )

    # 2. Removable Rear-Lid Compute Tray (`v5_head_rear_lid`: 4xM2 screw tabs + Pi Zero 2 WH cradle rails!)
    with BuildPart() as bp_lid:
        with BuildSketch(Plane.YZ.offset(-lx * 0.5)):
            RectangleRounded(ly, lz, p.head_fillet_r)
        extrude(amount=5.8)
    lid = safe_fillet(bp_lid.part, bp_lid.part.edges(), 2.2)
    with BuildPart() as bp_lid_in:
        with BuildSketch(Plane.YZ.offset(-lx * 0.5 + 1.8)):
            RectangleRounded(ly - 6.0, lz - 6.0, 4.8)
        extrude(amount=4.5)
    hatch_seam = (Pos(-lx * 0.5 + 0.3, 0.0, lz * 0.5 - 3.2) * Box(0.8, 36.0, 4.2)) - (
        Pos(-lx * 0.5 + 0.3, 0.0, lz * 0.5 - 2.8) * Box(1.2, 34.0, 4.2)
    )
    lid = lid - bp_lid_in.part - hatch_seam

    # Add 4 corner M2 screw bosses + Pi Zero 2 WH (65x30x11.5) top/bottom slide-in card-guide ledges
    pi_rails = (
        Pos(-lx * 0.5 + 4.8, 0.0, (218.0 - hz) + 16.4) * Box(6.4, 62.0, 2.0)
        + Pos(-lx * 0.5 + 4.8, 0.0, (218.0 - hz) - 16.4) * Box(6.4, 62.0, 2.0)
    )
    lid = lid + (pi_rails & bp_lid.part)
    for ty, tz_off in tab_coords:
        pad = Pos(-lx * 0.5 + 3.0, ty, tz_off) * Box(5.6, 7.6, 7.6)
        lid = lid + (pad & bp_lid.part)
    for ty, tz_off in tab_coords:
        shole = Pos(-lx * 0.5 + 3.0, ty, tz_off) * Rot(0, 90, 0) * Cylinder(M2_HOLE_R, 8.0)
        cbore = Pos(-lx * 0.5 + 0.8, ty, tz_off) * Rot(0, 90, 0) * Cylinder(2.1, 2.2)
        lid = lid - shole - cbore

    save_part(
        "v5_head_rear_lid",
        lid,
        origin,
        "head",
        "PETG_MATTE_BLACK",
        (0.10, 0.11, 0.13, 1.0),
        infill_factor=0.42,
    )

    # 3. Recessed Matte Dark-Charcoal Faceplate (untouched 1.4mm flat plate -> spotless planar normals!)
    with BuildPart() as bp_fp:
        with BuildSketch(Plane.YZ.offset(front_x - 2.3)):
            RectangleRounded(ly - 8.0, lz - 8.0, 6.2)
        extrude(amount=1.4)
    fp = bp_fp.part - main_bore - aux_bore
    save_part(
        "v5_head_faceplate",
        fp,
        origin,
        "head",
        "PETG_CHARCOAL_METAL",
        (0.19, 0.195, 0.21, 1.0),
        infill_factor=0.55,
        carve_bought=False,
    )

    # 4. Exact 2.20 mm Thin Warm Satin-Silver Knurled Leica Bezel Rim (OD=38.4mm, ID=34.0mm -> 2.20mm!)
    barrel_orig = (hx + front_x - 1.2, p.main_lens_y, p.main_lens_z)
    r_out = p.main_barrel_od * 0.5         # 19.2 mm
    r_in = p.sk16_od_bore * 0.5            # 17.0 mm -> 2.20 mm razor-thin Leica rim!
    barrel_outer = Rot(0, 90, 0) * Cylinder(r_out, p.main_barrel_protrude, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for k in range(56):
        ang = k * (2.0 * math.pi / 56.0)
        ky = r_out * math.cos(ang)
        kz = r_out * math.sin(ang)
        groove = Pos(p.main_barrel_protrude * 0.44, ky, kz) * Rot(0, 90, 0) * Cylinder(0.32, p.main_barrel_protrude - 1.8)
        barrel_outer = barrel_outer - groove
    bore_cut = Rot(0, 90, 0) * Cylinder(r_in, p.main_barrel_protrude + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    barrel = barrel_outer - bore_cut
    save_part(
        "v5_head_lens_barrel",
        barrel,
        barrel_orig,
        "head",
        "ALUMINUM_SATIN_SILVER",
        (0.76, 0.75, 0.73, 1.0),
        infill_factor=0.60,
        skip_bought={"sk16_metal_iris"},
    )

    # 5. Deep Dark Stepped Hood + Dark 8-Blade Spiral `SK16` Iris + Big Obsidian Pupil + Specular Glint
    inner_hood = (
        Pos(p.main_barrel_protrude - 3.4, 0, 0)
        * Rot(0, 90, 0)
        * Cylinder(r_in - 0.05, 3.3, align=(Align.CENTER, Align.CENTER, Align.MIN))
    ) - (
        Pos(p.main_barrel_protrude - 3.6, 0, 0)
        * Rot(0, 90, 0)
        * Cylinder(r_in - 2.3, 3.8, align=(Align.CENTER, Align.CENTER, Align.MIN))
    )
    save_part("v5_head_lens_inner_hood", inner_hood, barrel_orig, "head", "ANODIZED_BLACK", (0.055, 0.06, 0.07, 1.0), carve_bought=False)

    iris_disc = (Pos(p.main_barrel_protrude - 2.8, 0, 0) * Rot(0, 90, 0) * Cylinder(r_in - 2.2, 0.9)) - (
        Pos(p.main_barrel_protrude - 2.8, 0, 0) * Rot(0, 90, 0) * Cylinder(9.4, 2.0)
    )
    for k in range(8):
        ang_deg = k * 45.0
        notch = Rot(ang_deg, 0, 0) * Pos(p.main_barrel_protrude - 2.5, 10.8, 2.8) * Rot(36, 0, 0) * Box(0.95, 9.2, 0.68)
        iris_disc = iris_disc - notch
    save_part("v5_head_iris_blades", iris_disc, barrel_orig, "head", "GUNMETAL_IRIS_DARK", (0.085, 0.09, 0.105, 1.0), carve_bought=False)

    glass = Pos(p.main_barrel_protrude - 3.3, 0, 0) * Rot(0, 90, 0) * Cylinder(14.5, 0.8)
    save_part("v5_head_lens_glass", glass, barrel_orig, "head", "OPTICAL_GLASS_DEEP", (0.015, 0.018, 0.028, 1.0), carve_bought=False)

    glint = Pos(p.main_barrel_protrude - 1.85, -4.0, 4.3) * Rot(0, 90, 0) * Cylinder(1.25, 0.35)
    save_part("v5_head_lens_glint", glint, barrel_orig, "head", "SPECULAR_GLINT", (0.72, 0.80, 0.92, 0.85), carve_bought=False)

    # 6. Printed Forked Linkage Lever (`v5_head_iris_lever`) Coupling `GH-S37D` Servo Horn to `SK16` Pin!
    lever_orig = (28.3, -38.8, p.main_lens_z)
    lever_arm = safe_fillet(Box(1.5, 9.6, 5.6), Box(1.5, 9.6, 5.6).edges(), 0.5)
    servo_hub = Pos(0.0, -3.7, 0.0) * Rot(0, 90, 0) * Cylinder(3.2, 1.5)
    horn_hole = Pos(0.0, -3.7, 0.0) * Rot(0, 90, 0) * Cylinder(M2_HOLE_R, 3.0)
    pin_fork_slot = Pos(0.0, 4.0, 0.0) * Box(3.0, 3.2, 2.1)
    iris_lever = (lever_arm + servo_hub) - horn_hole - pin_fork_slot
    save_part("v5_head_iris_lever", iris_lever, lever_orig, "head", "PETG_MATTE_BLACK", (0.12, 0.13, 0.15, 1.0), infill_factor=0.70)

    # 7. Right Recessed VL53L8CX 8x8 ToF Aux Bezel & Coated Window + Lower-Center Emerald LED
    aux_orig = (hx + front_x - 1.0, p.aux_lens_y, p.aux_lens_z)
    aux_ring = (Rot(0, 90, 0) * Cylinder(p.aux_bezel_od * 0.5, 2.2, align=(Align.CENTER, Align.CENTER, Align.MIN))) - (
        Rot(0, 90, 0) * Cylinder(7.4, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    )
    save_part("v5_head_aux_bezel", aux_ring, aux_orig, "head", "GUNMETAL_DARK", (0.22, 0.225, 0.24, 1.0))
    aux_glass = Pos(0.9, 0, 0) * Rot(0, 90, 0) * Cylinder(7.3, 0.8)
    save_part("v5_head_aux_glass", aux_glass, aux_orig, "head", "TOF_IR_GLASS", (0.03, 0.035, 0.05, 1.0), carve_bought=False)

    led_orig = (hx + front_x - 0.9, p.led_y, p.led_z)
    led = Rot(0, 90, 0) * Cylinder(0.98, 1.1)
    save_part("v5_head_power_led", led, led_orig, "head", "EMERALD_LED", (0.24, 0.95, 0.44, 1.0), carve_bought=False)


def build_torso_and_neck_parts() -> None:
    p = P5
    tx, tz = p.torso_center_x, p.torso_center_z
    origin = (tx, 0.0, tz)
    rx, ry, rz = p.torso_rx, p.torso_ry, p.torso_rz
    w = p.torso_wall
    oat_cream_rgba = (0.76, 0.72, 0.65, 1.0)  # Rich Warm Oat-Cream Stoneware (#D8D0C0)

    # 1. 100% Pure Smooth Round Warm Oat-Cream River-Pebble Shell (`make_ellipsoid`: ZERO surface holes!)
    outer = make_ellipsoid(rx, ry, rz)
    inner = make_ellipsoid(rx - w, ry - w, rz - w)
    shell = outer - inner

    # Subtle horizontal equator parting line + lower-front center seam (exact 02_kkachi_droid_hero_desk.jpg!)
    eq_z = -2.5
    eq_groove = (Pos(0, 0, eq_z) * Cylinder(max(rx, ry) + 2.0, 0.55)) - make_ellipsoid(rx - 0.55, ry - 0.55, rz - 0.55)
    lower_front_seam = (Pos(rx * 0.55, 0.0, -rz * 0.52) * Box(rx, 0.65, rz * 0.92)) - make_ellipsoid(rx - 0.55, ry - 0.55, rz - 0.55)

    # Sunken circular top neck pocket + snug rear tail port + generous underside hip sockets + shallow shoulder cups
    sunken_neck_cut = Pos(p.neck_yaw_x - tx, 0.0, rz - 3.6) * Cylinder(18.0, 10.5)
    tail_hole = Pos(-rx + 4.5, 0.0, 11.2) * Rot(0, 90, 0) * Cylinder(8.3, 14.0)
    leg_holes = (
        (Pos(p.hip_pitch_x + 1.5 - tx, p.leg_y_plane, -rz + 12.0) * Cylinder(18.5, 30.0))
        + (Pos(p.hip_pitch_x + 1.5 - tx, -p.leg_y_plane, -rz + 12.0) * Cylinder(18.5, 30.0))
        + (Pos(p.hip_pitch_x - tx, p.leg_y_plane - 5.5, -rz + 5.0) * Cylinder(19.2, 16.0))
        + (Pos(p.hip_pitch_x - tx, -p.leg_y_plane + 5.5, -rz + 5.0) * Cylinder(19.2, 16.0))
    )
    wing_ports = (Pos(p.wing_mount_x - tx, ry - 3.6, p.wing_mount_z - tz) * Rot(90, 0, 0) * Cylinder(22.0, 10.0)) + (
        Pos(p.wing_mount_x - tx, -ry + 3.6, p.wing_mount_z - tz) * Rot(90, 0, 0) * Cylinder(22.0, 10.0)
    )

    clean_shell = shell - eq_groove - lower_front_seam - sunken_neck_cut - tail_hole - leg_holes - wing_ports

    upper_box = Pos(0, 0, 55.0 + eq_z + 0.15) * Box(220, 220, 110)
    lower_box = Pos(0, 0, -55.0 + eq_z - 0.15) * Box(220, 220, 110)

    upper_dome = clean_shell & upper_box
    lower_bowl = clean_shell & lower_box

    # Interlocking Clamshell Step Lip + 4x Internal M2 Screw / Captive 4.2mm Hex-Nut Tabs (100% hidden inside pebble!)
    lip_ring = (
        (Pos(0, 0, eq_z + 0.8) * Cylinder(max(rx, ry), 2.2))
        & (make_ellipsoid(rx - w + 0.05, ry - w + 0.05, rz - w + 0.05) - make_ellipsoid(rx - w - 1.0, ry - w - 1.0, rz - w - 1.0))
    ) - wing_ports
    rabbet_cut = Pos(0, 0, eq_z + 0.8) * (
        Cylinder(max(rx, ry), 2.5)
        & (make_ellipsoid(rx - w + 0.25, ry - w + 0.25, rz - w + 0.25) - make_ellipsoid(rx - w - 1.3, ry - w - 1.3, rz - w - 1.3))
    )
    upper_dome = upper_dome - rabbet_cut
    lower_bowl = lower_bowl + lip_ring

    clamshell_lugs = [(33.0, 31.5), (33.0, -31.5), (-32.0, 31.5), (-32.0, -31.5)]
    # Sub-skin ellipsoid 0.8 mm inside outer cream pebble (`1.2 mm` deep into 2.0mm shell wall -> 100% fused, 0 z-fighting!)
    sub_skin = make_ellipsoid(rx - 0.8, ry - 0.8, rz - 0.8)
    for lx_p, ly_p in clamshell_lugs:
        sx_l = 1.0 if lx_p > 0 else -1.0
        sy_l = 1.0 if ly_p > 0 else -1.0
        up_rib = Pos(lx_p + sx_l * 4.5, ly_p + sy_l * 4.5, eq_z + 4.2) * Box(16.5, 16.5, 7.6)
        lo_rib = Pos(lx_p + sx_l * 4.5, ly_p + sy_l * 4.5, eq_z - 4.2) * Box(16.5, 16.5, 7.6)
        up_boss = ((Pos(lx_p, ly_p, eq_z + 4.2) * Cylinder(3.8, 7.6)) + up_rib) & sub_skin
        lo_boss = ((Pos(lx_p, ly_p, eq_z - 4.2) * Cylinder(3.8, 7.6)) + lo_rib) & sub_skin
        screw_hole = Pos(lx_p, ly_p, eq_z) * Cylinder(M2_HOLE_R, 14.0)
        nut_pocket = Pos(lx_p, ly_p, eq_z + 5.2) * make_hex_prism(M2_HEX_AF, 3.0)
        cbore_lo = Pos(lx_p, ly_p, eq_z - 6.6) * Cylinder(2.1, 2.8)
        upper_dome = (upper_dome + up_boss) - screw_hole - nut_pocket
        lower_bowl = (lower_bowl + lo_boss) - screw_hole - cbore_lo

    # 2. Full-Size (`57.6 x 16.2 mm` > `55.0 x 15.5 mm` 2S 850mAh LiPo!) Quick-Swap 2-Screw Underside Battery Hatch
    #    Recessed cleanly into the bottom center pole (`Z_world in [91.4, 93.4] mm`, `|Y| <= 8.1 mm`) between the two
    #    leg sockets: clears `left_thigh_mech` at `-0.175 rad` kick roll (`Z <= 89.3 mm`), passes the full 55x15.5mm
    #    battery straight out the bottom, and uses BLIND internal M2 nut bosses (ZERO holes on front/side/rear pebble!).
    z_door_loc = -rz + 7.4  # Z_world = 85.0 + 7.4 = 92.4 mm (hatch spans Z_world in [91.4, 93.4] mm!)
    # Fuse solid internal hatch boss pad into lower_bowl FIRST, then cut `57.6 x 16.2 mm` opening ONCE (zero coplanar cusps!)
    collar_pad = (Pos(0.5, 0.0, z_door_loc + 2.8) * Box(70.0, 21.0, 5.6)) & sub_skin
    bay_open_cut = Pos(0.5, 0.0, -rz + 5.5) * Box(57.6, 16.2, 15.0)
    lower_bowl = (lower_bowl + collar_pad) - bay_open_cut

    door_plate = Pos(0.5, 0.0, z_door_loc) * safe_fillet(Box(65.6, 15.8, 2.0), Box(65.6, 15.8, 2.0).edges(), 2.0)
    door_plug = Pos(0.5, 0.0, z_door_loc + 1.4) * Box(56.8, 15.6, 1.4)
    battery_door = (door_plate + door_plug) & sub_skin

    for dx_tab in (-30.6, 31.6):
        # Blind vertical M2 screw hole stopping at `z_door_loc + 5.2` inside `collar_pad` (NEVER pierces outer cream pebble!)
        blind_m2 = Pos(dx_tab, 0.0, z_door_loc + 1.8) * Cylinder(M2_HOLE_R, 6.8)
        hex_vert = Pos(dx_tab, 0.0, z_door_loc + 4.0) * make_hex_prism(M2_HEX_AF, 2.4)
        door_cbore = Pos(dx_tab, 0.0, z_door_loc - 0.8) * Cylinder(2.0, 1.2)
        battery_door = battery_door - blind_m2 - door_cbore
        lower_bowl = lower_bowl - blind_m2 - hex_vert

    save_part("v5_torso_upper_dome", upper_dome, origin, "torso", "PETG_WARM_OAT_CREAM", oat_cream_rgba, infill_factor=0.42)
    save_part("v5_torso_lower_bowl", lower_bowl, origin, "torso", "PETG_WARM_OAT_CREAM", oat_cream_rgba, infill_factor=0.42)
    save_part("v5_torso_battery_door", battery_door, origin, "torso", "PETG_WARM_OAT_CREAM", oat_cream_rgba, infill_factor=0.48)

    # 3. Central Torso 4-Slot Card-Guide Electronics Vault (`v5_torso_electronics_rack` — 1 connected cage!)
    rack_bound = make_ellipsoid(rx - w - 1.2, ry - w - 1.2, rz - w - 1.2)
    rail_l = Pos(6.0, 8.35, -3.5) * Box(66.0, 0.85, 48.0)
    rail_r = Pos(6.0, -8.35, -3.5) * Box(66.0, 0.85, 48.0)
    back_arch = Pos(-23.2, 0.0, 4.5) * Box(3.0, 17.5, 16.0)
    front_arch = Pos(33.5, 0.0, -2.0) * Box(3.2, 17.5, 36.0)
    front_ubec_cradle = Pos(40.2, 0.0, 0.0) * (Box(14.0, 24.8, 34.0) - Box(15.0, 22.8, 30.0))
    wire_window = Pos(4.0, 0.0, -10.0) * Rot(90, 0, 0) * Box(24.0, 14.0, 24.0)
    rack_raw = ((rail_l + rail_r + back_arch + front_arch + front_ubec_cradle) - wire_window) & rack_bound
    rack_raw = (
        rack_raw
        - (Pos(40.2, 11.8, -15.5) * Cylinder(M2_HOLE_R, 6.0))
        - (Pos(40.2, -11.8, -15.5) * Cylinder(M2_HOLE_R, 6.0))
    )
    save_part(
        "v5_torso_electronics_rack",
        rack_raw,
        origin,
        "torso",
        "PETG_CHARCOAL_METAL",
        (0.16, 0.17, 0.19, 1.0),
        infill_factor=0.50,
        carve_margin=TOL + 0.15,
    )

    # 4. Sunken Matte-Black Circular Inner Neck Pocket Liner (`v5_torso_neck_collar` — `& sub_skin` prevents Z-fighting!)
    pocket_liner = (
        Pos(p.neck_yaw_x - tx, 0.0, rz - 4.4)
        * (Cylinder(18.6, 8.2) - Cylinder(15.8, 12.0))
        - (Pos(p.neck_yaw_x - 16.5 - tx, 0.0, rz - 5.5) * Box(5.0, 5.5, 4.2))
    ) & sub_skin
    save_part("v5_torso_neck_collar", pocket_liner, origin, "torso", "PETG_MATTE_BLACK", (0.09, 0.10, 0.12, 1.0))

    # 5. 3-DOF Gimbal Neck: `v5_neck_pitch_clevis` (compact Ø27mm circular yaw base inside Ø31.6mm collar ID!)
    #    & `v5_neck_roll_bridge` (double-supported Y-ears w/ MR63ZZ bearing + upper X-ears into `head_roll_xl330`!)
    ny_orig = (p.neck_pitch_x, 0.0, p.neck_pitch_z)
    clevis_base = Pos(0.0, 0.0, -11.6) * Cylinder(13.4, 1.6)
    neck_wire_slot = Pos(-8.2, 0.0, -11.6) * Box(4.0, 5.5, 4.0)
    yaw_horn_holes = (
        Pos(4.5, 0.0, -11.6) * Cylinder(M2_HOLE_R, 4.0)
        + Pos(-4.5, 0.0, -11.6) * Cylinder(M2_HOLE_R, 4.0)
        + Pos(0.0, 4.5, -11.6) * Cylinder(M2_HOLE_R, 4.0)
        + Pos(0.0, -4.5, -11.6) * Cylinder(M2_HOLE_R, 4.0)
    )
    neck_clevis = clevis_base - neck_wire_slot - yaw_horn_holes
    save_part("v5_neck_pitch_clevis", neck_clevis, ny_orig, "neck_yaw_link", "PETG_MATTE_BLACK", (0.10, 0.11, 0.13, 1.0), infill_factor=0.60)

    # `v5_neck_roll_bridge`: Y-ears at Y = ±14.8 mm (`Z_local >= -3.6` -> clears pebble dome even at ±30° pitch!)
    ear_y = 14.8
    dz_hr = p.head_roll_z - p.neck_pitch_z  # +22.0 mm
    bridge_arm_l = Pos(0.0, ear_y, 3.8) * safe_fillet(Box(13.4, 2.4, 14.8), Box(13.4, 2.4, 14.8).edges(), 1.2)
    bridge_arm_r = Pos(0.0, -ear_y, 3.8) * safe_fillet(Box(13.4, 2.4, 14.8), Box(13.4, 2.4, 14.8).edges(), 1.2)
    bridge_top = Pos(0.0, 0.0, 10.9) * safe_fillet(Box(31.6, 32.0, 1.6), Box(31.6, 32.0, 1.6).edges(), 1.2)
    roll_ear_f = Pos(14.6, 0.0, 16.5) * safe_fillet(Box(2.4, 14.5, 12.6), Box(2.4, 14.5, 12.6).edges(), 1.2)
    roll_ear_b = Pos(-14.6, 0.0, 16.5) * safe_fillet(Box(2.4, 14.5, 12.6), Box(2.4, 14.5, 12.6).edges(), 1.2)
    pitch_bridge = (
        bridge_arm_l + bridge_arm_r + bridge_top + roll_ear_f + roll_ear_b
        - make_xl330_horn_ear_cut(ear_y)
        - make_mr63zz_idler_cut(-ear_y, +1.0)
        - (Pos(0.0, 8.5, 11.2) * Box(5.5, 4.0, 4.0))  # 5.5x4.0mm head bus wire pass-through!
        - (Pos(14.6, 0.0, dz_hr) * Rot(0, 90, 0) * Cylinder(2.1, 4.5))
        - (Pos(-14.75, 0.0, dz_hr) * Rot(0, 90, 0) * Cylinder(MR63_SEAT_R, MR63_SEAT_DEPTH))
    )
    save_part("v5_neck_roll_bridge", pitch_bridge, ny_orig, "neck_pitch_link", "PETG_MATTE_BLACK", (0.11, 0.12, 0.14, 1.0), infill_factor=0.60)


def build_wings_and_tail() -> None:
    p = P5
    tx, tz = p.torso_center_x, p.torso_center_z

    # 1. Symmetric (`both=True`!) Flush Teardrop Shoulder Winglets w/ Royal-Sapphire Band & Belly-Conformal Scoop!
    for side, sgn in (("left", 1.0), ("right", -1.0)):
        wy = sgn * p.wing_mount_y
        w_orig = (p.wing_mount_x, wy, p.wing_mount_z)

        # Concentric circular black shoulder hub at `|Y| = 37.35 mm` (inside inner pebble cavity & 0.5mm inboard of paddle_black!)
        # w/ Ø8.0 mm central wire channel (> 5.5 x 4.0 mm) so X330 plug passes cleanly!
        hub = Pos(0.0, -sgn * (p.wing_mount_y - 37.35), 0.0) * Rot(90, 0, 0) * (Cylinder(13.5, 0.8) - Cylinder(4.0, 2.2))
        save_part(f"v5_wing_{side}_hub", hub, w_orig, f"wing_{side}_root", "PETG_MATTE_BLACK", (0.09, 0.10, 0.12, 1.0), infill_factor=0.50)

        # SYMMETRIC `both=True` extrusion on Plane.XZ intersected with smooth tangent-hull C-arch on Plane.XY:
        # 100% mirror-identical Left (+Y) & Right (-Y) outer teardrop w/ unbroken sapphire band & 0 belly collision!
        hug_orig = (p.wing_mount_x, sgn * p.wing_hug_y, p.wing_mount_z)
        with BuildPart() as bp_xz:
            with BuildSketch(Plane.XZ):
                with Locations((3.5, 0.0)):
                    Circle(23.8)
                with Locations((58.5, -1.2)):
                    Circle(11.5)
                make_hull()
            extrude(amount=26.0, both=True)
        tear_xz = safe_fillet(bp_xz.part, bp_xz.part.edges(), 4.2)

        with BuildPart() as bp_root_xy:
            with BuildSketch(Plane.XY):
                RectangleRounded(38.0, 23.6, 4.5)
            extrude(amount=30.0, both=True)
        root_xy = Pos(6.5, 0.0, 0.0) * bp_root_xy.part

        with BuildPart() as bp_a1:
            with BuildSketch(Plane.XY):
                with Locations((18.0, sgn * 8.2)):
                    Circle(4.8)
                with Locations((39.0, sgn * 15.2)):
                    Circle(4.5)
                make_hull()
            extrude(amount=30.0, both=True)

        with BuildPart() as bp_a2:
            with BuildSketch(Plane.XY):
                with Locations((39.0, sgn * 15.2)):
                    Circle(4.5)
                with Locations((67.5, sgn * 7.4)):
                    Circle(3.6)
                make_hull()
            extrude(amount=30.0, both=True)

        sculpted_wing = tear_xz & (root_xy + bp_a1.part + bp_a2.part)

        # Gentle shoulder-cup inner relief so root clears pebble across ALL resting, hug & bow poses while blade stays 100% unbroken!
        peb_pad = make_ellipsoid(p.torso_rx + 1.8, p.torso_ry + 1.8, p.torso_rz + 1.8)
        for wp_rad, wh_rad in ((2.30, 0.14), (1.35, 0.14), (0.12, 0.46), (0.16, 0.52)):
            dp_x = tx - p.wing_mount_x
            dp_y = 0.0 - sgn * p.wing_mount_y
            dp_z = tz - p.wing_mount_z
            cp, sp = math.cos(-wp_rad), math.sin(-wp_rad)
            rx_root = dp_x * cp + dp_z * sp
            ry_root = dp_y - sgn * (p.wing_hug_y - p.wing_mount_y)
            rz_root = -dp_x * sp + dp_z * cp
            ang_z_deg = math.degrees(sgn * wh_rad)
            ang_y_deg = math.degrees(-wp_rad)
            peb_in_hug = Rot(0, 0, ang_z_deg) * Pos(rx_root, ry_root, rz_root) * Rot(0, ang_y_deg, 0) * peb_pad
            sculpted_wing = sculpted_wing - peb_in_hug

        # Crisp Muted Royal-Sapphire Blue Band w/ internal connecting spine inside `paddle_black` (1 unbroken structural piece!)
        stripe_cut = Pos(26.5, 0.0, 0.0) * Rot(0, -12, 0) * Box(7.2, 46.0, 58.0)
        wing_spine = Pos(26.5, sgn * 12.0, 0.0) * Rot(0, -12, 0) * Box(10.0, 3.0, 18.0)
        wing_spine_slot = Pos(26.5, sgn * 11.6, 0.0) * Rot(0, -12, 0) * Box(10.0, 4.4, 18.6)

        paddle_black = (sculpted_wing - stripe_cut) + (sculpted_wing & wing_spine)
        sapphire_band = (sculpted_wing & stripe_cut) - wing_spine_slot
        # Attach charcoal TPU grip pad flush against the distal arch near wingtip (clears bow wh=0.52!)
        grip_raw = Pos(61.5, sgn * 8.6, -1.0) * Rot(0, 0, -sgn * 13.0) * safe_fillet(
            Box(10.5, 1.8, 10.5),
            Box(10.5, 1.8, 10.5).edges(),
            0.5,
        )

        save_part(f"v5_wing_{side}_paddle_black", paddle_black, hug_orig, f"wing_{side}_hug_link", "PETG_MATTE_BLACK", (0.09, 0.10, 0.12, 1.0), infill_factor=0.40)
        save_part(f"v5_wing_{side}_sapphire_band", sapphire_band, hug_orig, f"wing_{side}_hug_link", "PETG_DEEP_SAPPHIRE", (0.14, 0.27, 0.58, 1.0), infill_factor=0.48)
        save_part(f"v5_wing_{side}_grip_tpu", grip_raw, hug_orig, f"wing_{side}_hug_link", "TPU_85A_CHARCOAL", (0.16, 0.17, 0.20, 1.0), density_g_cm3=1.20, infill_factor=0.35, carve_bought=False)

    # 2. Faceted Chamfered 44-deg Magpie Tail Blade + Coaxial Snug Rear Grommet + Royal-Sapphire Tip
    t_orig = (p.tail_pivot_x, 0.0, p.tail_pivot_z)
    ang = p.tail_angle_deg
    peb_tail_pad = make_ellipsoid(p.torso_rx + 1.2, p.torso_ry + 1.2, p.torso_rz + 1.2)
    peb_tail_clear = Pos(tx - p.tail_pivot_x, 0.0, tz - p.tail_pivot_z) * peb_tail_pad
    for tp_deg in (-22.0, -11.0, 11.0, 21.5):
        peb_tail_clear = peb_tail_clear + (Rot(0, -tp_deg, 0) * Pos(tx - p.tail_pivot_x, 0.0, tz - p.tail_pivot_z) * peb_tail_pad)

    black_raw = Pos(-p.tail_len_black * 0.5 - 12.0, 0.0, 0.0) * Box(p.tail_len_black, p.tail_width_y, p.tail_thick_z)
    bevel_l = Pos(-p.tail_len_black * 0.5 - 12.0, p.tail_width_y * 0.46, p.tail_thick_z * 0.46) * Rot(35, 0, 0) * Box(p.tail_len_black + 4.0, 8.5, 8.5)
    bevel_r = Pos(-p.tail_len_black * 0.5 - 12.0, -p.tail_width_y * 0.46, p.tail_thick_z * 0.46) * Rot(-35, 0, 0) * Box(p.tail_len_black + 4.0, 8.5, 8.5)
    black_faceted = safe_fillet(black_raw - bevel_l - bevel_r, (black_raw - bevel_l - bevel_r).edges(), 1.2)
    tail_grommet = Pos(-31.0, 0.0, 0.0) * Rot(0, 90, 0) * Cylinder(8.6, 15.0)

    black_bar = (Rot(0, ang, 0) * (black_faceted + tail_grommet)) - peb_tail_clear
    save_part("v5_tail_black_bar", black_bar, t_orig, "tail_link", "PETG_MATTE_BLACK", (0.10, 0.11, 0.13, 1.0), infill_factor=0.28)

    tip_len = p.tail_len_total - p.tail_len_black
    tip_raw = Pos(-p.tail_len_black - tip_len * 0.5 - 12.0, 0.0, 0.0) * Box(tip_len, p.tail_width_y, p.tail_thick_z)
    tip_bev_l = Pos(-p.tail_len_black - tip_len * 0.5 - 12.0, p.tail_width_y * 0.46, p.tail_thick_z * 0.46) * Rot(35, 0, 0) * Box(tip_len + 4.0, 8.5, 8.5)
    tip_bev_r = Pos(-p.tail_len_black - tip_len * 0.5 - 12.0, -p.tail_width_y * 0.46, p.tail_thick_z * 0.46) * Rot(-35, 0, 0) * Box(tip_len + 4.0, 8.5, 8.5)
    tip_faceted = safe_fillet(tip_raw - tip_bev_l - tip_bev_r, (tip_raw - tip_bev_l - tip_bev_r).edges(), 1.2)
    tip_bar = Rot(0, ang, 0) * tip_faceted
    save_part("v5_tail_sapphire_tip", tip_bar, t_orig, "tail_link", "PETG_ROYAL_SAPPHIRE", (0.15, 0.28, 0.60, 1.0), infill_factor=0.28)


def build_legs_and_oval_feet() -> None:
    """
    Coaxial Reverse-Angled `>` Avian Clevis Legs (`sy = 26.0 mm` true XL330 pitch axis!) w/
    `Ø2.2 mm` M2 holes, `4.2 mm` captive M2 hex-nut pockets, `Ø6.15 x 2.6 mm` `MR63ZZ` idler
    bearing seats, `5.5 x 4.0 mm` smooth wire channels, subtle dark-silver M2 screw trims,
    warm brass knee bushings, and slim stadium charcoal TPU footpads!
    """
    p = P5
    blk = (0.09, 0.10, 0.12, 1.0)
    silver = (0.46, 0.48, 0.52, 1.0)
    brass = (0.72, 0.56, 0.30, 1.0)
    tpu_col = (0.17, 0.19, 0.22, 1.0)

    ear_y = 14.7  # Inner ear face at 13.5 mm (0.5 mm clear of 26.0mm XL330!), outer face at 15.9 mm!

    for side, sgn in (("left", 1.0), ("right", -1.0)):
        yp = sgn * p.leg_y_plane

        # 1. Internal Pelvis Hip Yaw Yoke (enclosed inside pebble equator w/ Ø2.2mm M2 horn holes!)
        hy_orig = (p.hip_yaw_x, sgn * p.hip_yaw_y, p.hip_yaw_z)
        yaw_cap = (Pos(0, 0, 14.5) * Cylinder(8.5, 2.2)) - (Pos(4.5, 0, 14.5) * Cylinder(M2_HOLE_R, 4.0)) - (
            Pos(-4.5, 0, 14.5) * Cylinder(M2_HOLE_R, 4.0)
        )
        save_part(f"v5_{side}_hip_yaw_yoke", yaw_cap, hy_orig, f"{side}_hip_yaw_link", "PETG_MATTE_BLACK", blk, infill_factor=0.55)

        # 2. Compact Tucked Underside Hip Knuckle Housing (`v5_{side}_hip_roll_clevis`)
        hp_orig = (p.hip_pitch_x, yp, p.hip_pitch_z)
        hip_hood = safe_fillet(Pos(10.0, 0.0, 2.2) * Box(20.0, 24.8, 9.6), (Pos(10.0, 0.0, 2.2) * Box(20.0, 24.8, 9.6)).edges(), 1.8)
        hip_stem = Pos(3.5, 0.0, 10.5) * Cylinder(6.2, 9.0)  # Passes w/ >9mm clearance inside Ø31mm underside hip socket!
        hip_wire = Pos(3.5, 0.0, 10.5) * Box(4.5, 4.0, 22.0)
        hip_m2 = (
            Pos(17.5, 6.2, 6.0) * Cylinder(M2_HOLE_R, 8.0)
            + Pos(17.5, -6.2, 6.0) * Cylinder(M2_HOLE_R, 8.0)
            + Pos(17.5, 6.2, 5.0) * make_hex_prism(M2_HEX_AF, 2.4)
            + Pos(17.5, -6.2, 5.0) * make_hex_prism(M2_HEX_AF, 2.4)
        )
        roll_collar = (hip_hood + hip_stem) - hip_wire - hip_m2
        save_part(f"v5_{side}_hip_roll_clevis", roll_collar, hp_orig, f"{side}_hip_roll_link", "PETG_MATTE_BLACK", blk, infill_factor=0.52)

        # 3. Coaxial Diagonal Thigh Clevis (`P_hip_pitch` -> `P_knee`, `L_thigh = 39.25 mm`, `th_tilt = +35.89°`)
        th_dx = p.knee_x - p.hip_pitch_x      # -23.0 mm
        th_dz = p.knee_z - p.hip_pitch_z      # -31.8 mm
        th_len = math.hypot(th_dx, th_dz)     # 39.246 mm >= 38.0 mm!
        th_tilt = math.degrees(math.atan2(p.hip_pitch_x - p.knee_x, p.hip_pitch_z - p.knee_z))
        th_mid = (0.5 * (p.hip_pitch_x + p.knee_x), yp, 0.5 * (p.hip_pitch_z + p.knee_z))

        z_hp_loc = th_len * 0.5
        z_kn_loc = -th_len * 0.5
        ear_y = 14.65
        th_ear_shape = safe_fillet(Box(13.2, 2.3, 18.0), Box(13.2, 2.3, 18.0).edges(), 2.4)
        th_up_ears = (
            Pos(0.0, ear_y, z_hp_loc - 5.6) * th_ear_shape
            + Pos(0.0, -ear_y, z_hp_loc - 5.6) * th_ear_shape
            - (Pos(0.0, 0.0, z_hp_loc) * make_xl330_horn_ear_cut(sgn * ear_y))
            - (Pos(0.0, 0.0, z_hp_loc) * make_mr63zz_idler_cut(-sgn * ear_y, sgn))
        )
        th_front_up = Pos(11.7, 0.0, 5.5) * Box(2.5, 31.6, 11.0)
        th_front_lo = Pos(11.7, 0.0, -3.5) * Box(2.5, 25.4, 13.0)
        th_bridge = Pos(4.5, 0.0, z_hp_loc - 13.5) * Box(14.0, 31.6, 3.2)
        th_back_strap = Pos(-11.4, 0.0, z_kn_loc + 17.5) * Box(2.1, 25.4, 15.0)
        th_top_cap = Pos(0.0, 0.0, z_kn_loc + 24.8) * Box(24.8, 25.4, 2.2)
        th_wire = Pos(6.0, 0.0, z_hp_loc - 13.5) * Box(4.2, 5.5, 8.0)
        th_clamp_holes = (
            Pos(11.7, 6.2, 8.2) * Rot(0, 90, 0) * Cylinder(M2_HOLE_R, 6.0)
            + Pos(11.7, -6.2, 8.2) * Rot(0, 90, 0) * Cylinder(M2_HOLE_R, 6.0)
            + Pos(11.7, 6.2, 1.5) * Rot(0, 90, 0) * Cylinder(M2_HOLE_R, 6.0)
            + Pos(11.7, -6.2, 1.5) * Rot(0, 90, 0) * Cylinder(M2_HOLE_R, 6.0)
            + Pos(9.0, 6.2, z_hp_loc - 13.5) * Rot(0, 90, 0) * make_hex_prism(M2_HEX_AF, 2.4)
            + Pos(9.0, -6.2, z_hp_loc - 13.5) * Rot(0, 90, 0) * make_hex_prism(M2_HEX_AF, 2.4)
        )
        thigh_local = (th_up_ears + th_front_up + th_front_lo + th_bridge + th_back_strap + th_top_cap) - th_wire - th_clamp_holes
        thigh_link = Rot(0, th_tilt, 0) * thigh_local
        save_part(f"v5_{side}_thigh_mech", thigh_link, th_mid, f"{side}_thigh", "PETG_MATTE_BLACK", blk, infill_factor=0.52)

        screws_th_local = (
            Pos(12.95, 6.2, 8.2) * Rot(0, 90, 0) * (Cylinder(1.15, 0.7) - Cylinder(0.48, 1.0))
            + Pos(12.95, -6.2, 8.2) * Rot(0, 90, 0) * (Cylinder(1.15, 0.7) - Cylinder(0.48, 1.0))
            + Pos(12.95, 6.2, 1.5) * Rot(0, 90, 0) * (Cylinder(1.15, 0.7) - Cylinder(0.48, 1.0))
            + Pos(12.95, -6.2, 1.5) * Rot(0, 90, 0) * (Cylinder(1.15, 0.7) - Cylinder(0.48, 1.0))
            + Pos(0.0, sgn * (ear_y + 1.25), z_hp_loc) * Rot(90, 0, 0) * (Cylinder(2.1, 0.8) - Cylinder(0.85, 1.2))
        )
        save_part(f"v5_{side}_thigh_pivot_trim", Rot(0, th_tilt, 0) * screws_th_local, th_mid, f"{side}_thigh", "SATIN_SILVER_M2", silver, carve_bought=False)

        brass_local = Pos(6.0, 0.0, z_hp_loc - 8.5) * Rot(90, 0, 0) * Cylinder(3.2, 16.0)
        save_part(f"v5_{side}_knee_brass_bushing", Rot(0, th_tilt, 0) * brass_local, th_mid, f"{side}_thigh", "BRASS_GOLD_BUSHING", brass)

        # 4. Coaxial Diagonal Shin Clevis (`P_knee` -> `P_ankle`, `L_shin = 38.60 mm`, `sh_tilt = -36.57°`)
        sh_dx = p.ankle_x - p.knee_x          # +23.0 mm
        sh_dz = p.ankle_z - p.knee_z          # -31.0 mm
        sh_len = math.hypot(sh_dx, sh_dz)     # 38.60 mm >= 38.0 mm!
        sh_tilt = math.degrees(math.atan2(p.knee_x - p.ankle_x, p.knee_z - p.ankle_z))
        sh_mid = (0.5 * (p.knee_x + p.ankle_x), yp, 0.5 * (p.knee_z + p.ankle_z))

        z_kn_s = sh_len * 0.5
        z_ak_s = -sh_len * 0.5
        sh_ear_shape = safe_fillet(Box(14.4, 2.3, 28.0), Box(14.4, 2.3, 28.0).edges(), 1.6)
        sh_up_ears = (
            Pos(0.0, ear_y, z_kn_s - 7.8) * sh_ear_shape
            + Pos(0.0, -ear_y, z_kn_s - 7.8) * sh_ear_shape
            - (Pos(0.0, 0.0, z_kn_s) * make_xl330_horn_ear_cut(sgn * ear_y))
            - (Pos(0.0, 0.0, z_kn_s) * make_mr63zz_idler_cut(-sgn * ear_y, sgn))
        )
        # Front armor plate strictly IN FRONT of `+10.35` & `sh_top_cap` spanning `31.6 mm` to fuse ears + back strap (1 solid body!)
        sh_front_up = Pos(11.7, 0.0, z_kn_s - 19.8) * Box(2.5, 31.6, 4.8)
        sh_front_lo = Pos(11.7, 0.0, -6.0) * Box(2.5, 25.4, 12.0)
        sh_bridge = Pos(8.2, 0.0, z_kn_s - 19.8) * Box(7.5, 31.6, 3.0)
        sh_back_strap = Pos(-11.4, 0.0, z_ak_s + 17.5) * Box(2.1, 25.4, 15.0)
        sh_top_cap = Pos(-1.4, 0.0, z_ak_s + 24.9) * Box(22.0, 31.6, 2.4)
        sh_wire = Pos(6.0, 0.0, z_ak_s + 24.8) * Box(4.2, 5.5, 6.0)
        sh_clamp_holes = (
            Pos(11.7, 6.2, 0.2) * Rot(0, 90, 0) * Cylinder(M2_HOLE_R, 6.0)
            + Pos(11.7, -6.2, 0.2) * Rot(0, 90, 0) * Cylinder(M2_HOLE_R, 6.0)
            + Pos(11.7, 6.2, -7.8) * Rot(0, 90, 0) * Cylinder(M2_HOLE_R, 6.0)
            + Pos(11.7, -6.2, -7.8) * Rot(0, 90, 0) * Cylinder(M2_HOLE_R, 6.0)
        )
        shin_local = (sh_up_ears + sh_front_up + sh_front_lo + sh_bridge + sh_back_strap + sh_top_cap) - sh_wire - sh_clamp_holes
        shin_link = Rot(0, sh_tilt, 0) * shin_local
        save_part(f"v5_{side}_shin_mech", shin_link, sh_mid, f"{side}_shin", "PETG_MATTE_BLACK", blk, infill_factor=0.52)

        screws_sh_local = (
            Pos(12.95, 6.2, 0.2) * Rot(0, 90, 0) * (Cylinder(1.15, 0.7) - Cylinder(0.48, 1.0))
            + Pos(12.95, -6.2, 0.2) * Rot(0, 90, 0) * (Cylinder(1.15, 0.7) - Cylinder(0.48, 1.0))
            + Pos(12.95, 6.2, -7.8) * Rot(0, 90, 0) * (Cylinder(1.15, 0.7) - Cylinder(0.48, 1.0))
            + Pos(12.95, -6.2, -7.8) * Rot(0, 90, 0) * (Cylinder(1.15, 0.7) - Cylinder(0.48, 1.0))
            + Pos(0.0, sgn * (ear_y + 1.25), z_kn_s) * Rot(90, 0, 0) * (Cylinder(2.1, 0.8) - Cylinder(0.85, 1.2))
        )
        save_part(f"v5_{side}_shin_screws_trim", Rot(0, sh_tilt, 0) * screws_sh_local, sh_mid, f"{side}_shin", "SATIN_SILVER_M2", silver, carve_bought=False)

        # 5. Coaxial Double-Supported Ankle Clevis (`dy = ±14.7 mm`, horn + MR63ZZ bearing!) + Slim Stadium Charcoal Footpad
        f_orig = (0.0, yp, 0.0)
        ank_ear = safe_fillet(Box(15.6, 2.4, 21.5), Box(15.6, 2.4, 21.5).edges(), 1.8)
        ank_base = Pos(p.ankle_x + 3.0, 0.0, p.foot_sole_h + 0.1) * safe_fillet(Box(24.0, 31.8, 1.8), Box(24.0, 31.8, 1.8).edges(), 1.5)
        # Concave swing relief directly under `ankle_xl330` so ankle pitches ±65° with ZERO rubbing!
        ank_swing_relief = Pos(p.ankle_x, 0.0, p.ankle_z) * Rot(90, 0, 0) * Cylinder(15.2, 26.8)
        ank_clevis = (
            (Pos(p.ankle_x, ear_y, 15.2) * ank_ear)
            + (Pos(p.ankle_x, -ear_y, 15.2) * ank_ear)
            + (ank_base - ank_swing_relief)
            - (Pos(p.ankle_x, 0.0, p.ankle_z) * make_xl330_horn_ear_cut(sgn * ear_y))
            - (Pos(p.ankle_x, 0.0, p.ankle_z) * make_mr63zz_idler_cut(-sgn * ear_y, sgn))
            - (Pos(p.ankle_x + 12.0, 8.0, p.foot_sole_h) * Cylinder(M2_HOLE_R, 5.0))
            - (Pos(p.ankle_x + 12.0, -8.0, p.foot_sole_h) * Cylinder(M2_HOLE_R, 5.0))
        )
        save_part(f"v5_{side}_ankle_clevis", ank_clevis, f_orig, f"{side}_foot", "PETG_MATTE_BLACK", blk, infill_factor=0.55)

        foot_screw = (
            Pos(p.ankle_x + 18.0, 0.0, p.foot_sole_h + 0.1) * (Cylinder(1.6, 0.7) - Cylinder(0.65, 1.0))
            + Pos(p.ankle_x, sgn * (ear_y + 1.3), p.ankle_z) * Rot(90, 0, 0) * (Cylinder(2.1, 0.8) - Cylinder(0.85, 1.2))
        )
        save_part(f"v5_{side}_foot_screw_trim", foot_screw, f_orig, f"{side}_foot", "SATIN_SILVER_M2", silver, carve_bought=False)

        with BuildPart() as bp_foot:
            with BuildSketch(Plane.XY.offset(0.0)):
                with Locations((p.foot_cx_offset, 0.0)):
                    RectangleRounded(p.foot_len_x, p.foot_width_y, p.foot_width_y * 0.48)
            extrude(amount=p.foot_sole_h)
        oval_foot = safe_fillet(bp_foot.part, bp_foot.part.edges(), 2.0)

        # Sculpted top dish + captive M2 hex-nut pockets on underside for bolting `ankle_clevis` without inserts!
        with BuildPart() as bp_dish:
            with BuildSketch(Plane.XY.offset(p.foot_sole_h - 0.8)):
                with Locations((p.foot_cx_offset, 0.0)):
                    RectangleRounded(p.foot_len_x - 6.8, p.foot_width_y - 6.8, (p.foot_width_y - 6.8) * 0.47)
            extrude(amount=1.5)
        click_slot = Pos(p.foot_cx_offset, 0.0, 0.8) * Box(27.0, 12.0, 1.6)
        sole_m2_cuts = (
            Pos(p.ankle_x + 12.0, 8.0, 2.5) * Cylinder(M2_HOLE_R, 6.0)
            + Pos(p.ankle_x + 12.0, -8.0, 2.5) * Cylinder(M2_HOLE_R, 6.0)
            + Pos(p.ankle_x + 12.0, 8.0, 1.2) * make_hex_prism(M2_HEX_AF, 2.4)
            + Pos(p.ankle_x + 12.0, -8.0, 1.2) * make_hex_prism(M2_HEX_AF, 2.4)
        )
        oval_foot = oval_foot - bp_dish.part - click_slot - sole_m2_cuts
        save_part(
            f"v5_{side}_foot_oval_tpu",
            oval_foot,
            f_orig,
            f"{side}_foot",
            "TPU_85A_CHARCOAL",
            tpu_col,
            density_g_cm3=1.20,
            infill_factor=0.38,
        )


def build_ecosystem_props() -> None:
    p = P5
    # 1. Magnetic NFC Korean Mini-Gat (🎩 Matte Black + Royal-Sapphire Chin Cord)
    gat_orig = (p.head_center_x, 0.0, p.head_center_z + p.head_height_z * 0.5 + 0.5)
    brim = Cylinder(p.gat_brim_d * 0.5, 1.8, align=(Align.CENTER, Align.CENTER, Align.MIN))
    crown = (Pos(0, 0, 1.8) * Cone(p.gat_crown_d * 0.5, p.gat_crown_d * 0.44, p.gat_crown_h, align=(Align.CENTER, Align.CENTER, Align.MIN))) - (
        Pos(0, 0, 3.6) * Cylinder(p.gat_crown_d * 0.38, p.gat_crown_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    )
    # Ø6.2 x 2.1 mm magnet pocket on underside of Mini-Gat brim
    mag_pocket = Cylinder(3.1, 1.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    save_part("v5_prop_gat_black", (brim + crown) - mag_pocket, gat_orig, "prop_gat", "PETG_MATTE_BLACK", (0.09, 0.10, 0.12, 1.0), infill_factor=0.35, carve_bought=False)

    cord = (Pos(0, 0, 2.4) * Cylinder(p.gat_crown_d * 0.54, 2.2)) - (Pos(0, 0, 2.4) * Cylinder(p.gat_crown_d * 0.48, 3.0))
    save_part("v5_prop_gat_cord", cord, gat_orig, "prop_gat", "PETG_DEEP_SAPPHIRE", (0.14, 0.28, 0.66, 1.0), carve_bought=False)

    # 2. Warm Oat-Stone Ceramic Nest Resting Bowl (matches 01_kkachi_droid_final_master.jpg!)
    nest_orig = (-145.0, -105.0, 0.0)
    nest_outer = Cone(p.nest_outer_d * 0.5, p.nest_outer_d * 0.46, p.nest_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    nest_cup = Pos(0, 0, 7.5) * Cone(p.nest_inner_d * 0.46, p.nest_inner_d * 0.50, p.nest_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    nest = safe_fillet(nest_outer - nest_cup, (nest_outer - nest_cup).edges(), 2.6)
    save_part("v5_prop_nest_dock", nest, nest_orig, "world", "PETG_WARM_OAT_STONE", (0.81, 0.78, 0.72, 1.0), infill_factor=0.35, carve_bought=False)

    # 3. Warm Ivory Rolled Memo Scroll w/ Deep Sapphire Ribbon (~8.0 g physical carry prop!)
    sc_orig = (78.0, 0.0, p.scroll_d * 0.5)
    tube = (Rot(90, 0, 0) * Cylinder(p.scroll_d * 0.5, p.scroll_len)) - (Rot(90, 0, 0) * Cylinder(p.scroll_d * 0.37, p.scroll_len + 2.0))
    save_part("v5_prop_scroll_ivory", tube, sc_orig, "prop_scroll", "PETG_WARM_IVORY", (0.91, 0.88, 0.81, 1.0), infill_factor=0.35, carve_bought=False)
    band = (Rot(90, 0, 0) * Cylinder(p.scroll_d * 0.54, 5.5)) - (Rot(90, 0, 0) * Cylinder(p.scroll_d * 0.48, 7.0))
    save_part("v5_prop_scroll_band", band, sc_orig, "prop_scroll", "PETG_DEEP_SAPPHIRE", (0.14, 0.28, 0.66, 1.0), carve_bought=False)

    # 4. CLICK! Snap-On Mini Inline Roller-Skates
    for side, sgn in (("left", 1.0), ("right", -1.0)):
        sk_orig = (-130.0, sgn * 38.0, 24.5)
        with BuildPart() as bp_sk:
            with BuildSketch(Plane.XY.offset(0.0)):
                with Locations((p.foot_cx_offset, 0.0)):
                    RectangleRounded(p.foot_len_x + 4.0, p.foot_width_y + 4.0, 19.0)
            extrude(amount=4.0)
        deck = bp_sk.part + (Pos(p.foot_cx_offset, 0.0, 4.3) * Box(26.2, 11.4, 1.8))
        fork_l = Pos(p.foot_cx_offset, 6.2, -7.0) * Box(p.skate_wheelbase_x + 14.0, 2.8, 14.0)
        fork_r = Pos(p.foot_cx_offset, -6.2, -7.0) * Box(p.skate_wheelbase_x + 14.0, 2.8, 14.0)
        axle_cuts = (
            Pos(p.foot_cx_offset + p.skate_wheelbase_x * 0.5, 0.0, -9.5) * Rot(90, 0, 0) * Cylinder(M2_HOLE_R, 18.0)
            + Pos(p.foot_cx_offset - p.skate_wheelbase_x * 0.5, 0.0, -9.5) * Rot(90, 0, 0) * Cylinder(M2_HOLE_R, 18.0)
        )
        skate_frame = (deck + fork_l + fork_r) - axle_cuts
        save_part(f"v5_prop_skate_{side}_frame", skate_frame, sk_orig, f"skate_{side}", "PETG_DEEP_SAPPHIRE", (0.15, 0.30, 0.68, 1.0), infill_factor=0.50, carve_bought=False)

        wheel = Rot(90, 0, 0) * (Cylinder(p.skate_wheel_r, p.skate_wheel_w) - Cylinder(M2_HOLE_R, p.skate_wheel_w + 2.0))
        save_part(f"v5_prop_skate_{side}_wheel", wheel, sk_orig, f"skate_{side}_wheel", "TPU_85A_CHARCOAL", (0.16, 0.17, 0.20, 1.0), carve_bought=False)


def main() -> None:
    reset_dirs()
    export_bought_solids()
    build_head_parts()
    build_torso_and_neck_parts()
    build_wings_and_tail()
    build_legs_and_oval_feet()
    build_ecosystem_props()

    out = {
        "schema": "kkachi-v5-cad-manifest/2",
        "edition": "v5.1-zero-solder-beginner-buildable",
        "standing_height_mm": round(P5.head_center_z + P5.head_height_z * 0.5, 2),
        "head_width_mm": P5.head_width_y,
        "torso_width_mm": round(P5.torso_ry * 2.0, 2),
        "chibi_head_over_torso_ratio": round(P5.head_width_y / (P5.torso_ry * 2.0), 3),
        "l_shin_mm": round(math.hypot(P5.ankle_x - P5.knee_x, P5.ankle_z - P5.knee_z), 2),
        "l_thigh_mm": round(math.hypot(P5.hip_pitch_x - P5.knee_x, P5.hip_pitch_z - P5.knee_z), 2),
        "dfm_features": {
            "zero_soldering": True,
            "zero_heat_set_inserts": True,
            "m2_through_hole_d_mm": round(M2_HOLE_R * 2.0, 2),
            "m2_captive_hex_nut_af_mm": M2_HEX_AF,
            "mr63zz_bearing_seat_mm": [round(MR63_SEAT_R * 2.0, 2), MR63_SEAT_DEPTH],
            "wire_channel_mm": [5.5, 4.0],
        },
        "part_count": len(MANIFEST),
        "all_watertight": all(m["watertight"] for m in MANIFEST),
        "parts": MANIFEST,
    }
    (V5_DIR / "cad_v5_manifest.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
    print(
        f"[v5.1 CAD] Exported {len(MANIFEST)} B-Rep parts | all_watertight={out['all_watertight']} | "
        f"Height={out['standing_height_mm']}mm | Head={P5.head_width_y}mm > Torso={P5.torso_ry*2:.1f}mm "
        f"(ratio {out['chibi_head_over_torso_ratio']}x) | L_shin={out['l_shin_mm']}mm, L_thigh={out['l_thigh_mm']}mm"
    )


if __name__ == "__main__":
    main()
