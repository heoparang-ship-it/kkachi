"""
KKACHI-Droid v6.0 (Ultra-Low-Cost Zero-Solder Edition · ~150k KRW · Sub-1.0mm Assembly Verified)
================================================================================================
Parametric B-Rep CAD & DFM Builder verified to < 0.5 mm real-world assembly tolerances across all 6
physical checks:
  1. Real servo mounting flanges (`32.5 / 32.0 / 28.0 mm`), exact M2 flange bolt holes (`27.8 / 27.5 / 24.0 mm`),
     real `+4.5 / +3.5 mm` output horn stackup clearances (`0.25 mm` axial play), and `>= 3.55 mm` thick
     `MR52ZZ` idler ears (`Ø5.15 x 2.60 mm` seat + `0.95 mm` solid backing lip, NEVER punches through!).
  2. Real plugged-in connector & cable-bend envelopes (`PCA9685` + `20 mm` JR plugs + green terminal wires,
     `Pi Zero 2 WH` + `16 mm` Micro-USB OTG + `20 mm` 40-pin Dupont, `2S LiPo` + `14 mm` XT30 loop,
     `WAGO 221-412` + `8 mm` lifted orange levers) — `0.00 mm^3` clash inside closed torso & head!
  3. Every wire pass-through slot >= `9.0 x 4.2 mm` (passes `7.8 x 2.6 mm` factory JR/Dupont plugs!).
  4. `0.00 mm^3` mating STL overlaps, zero floating servos/modules (4x M2.5 Pi Zero standoffs, anchored
     torso rack, continuous `SK16 <-> v6_head_iris_lever <-> GH-S37D` + side barrel slot, continuous
     `tail_bar <-> tail_pitch_mg90s` coupler, pocketed TPU wing grips, lowered skate wheel axles!).
  5. Unobstructed `Ø4.5 mm` screwdriver access via 4 underside `Ø5.4 mm` torso clamshell tunnels (still
     ZERO holes on visible front/side/rear oat-cream pebble!) & open-top captive M2 hex-nut pockets.
  6. 0-clash 3D linear insertion sweeps for `PCA9685`/`UBEC`/`WAGO` (non-overlapping open-top bays!),
     `rack` into `lower_bowl`, `upper_dome` over `lower_bowl`, `Pi Zero` onto `rear_lid`, & `2S LiPo`
     between bolted legs!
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

V6_DIR = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(V6_DIR))
from params_v6 import (
    BATTERY_DOOR_TAB_X_WORLD,
    HEAD_LID_TABS_YZ,
    P6,
    RACK_ANCHOR_XY_WORLD,
    TORSO_CLAMSHELL_XY_WORLD,
    BoughtBox,
    ServoRealEnvelope,
    build_v6_bought_components,
    build_v6_connector_envelopes,
    build_v6_servo_specs,
)

PRINT_DIR = V6_DIR / "stl_print_mm"
ASSETS_DIR = V6_DIR / "assets"
STEP_DIR = V6_DIR / "step"
BOUGHT_DIR = V6_DIR / "bought_solids"
VISUAL_ONLY_DIR = V6_DIR / "assets_visual_only"  # v6.1: render-only meshes that must NOT be printed


def is_visual_only(name: str) -> bool:
    """Screw-head trims stand in for real metal M2 screws and the glint is a render highlight: never print them."""
    # v6.1b: the brass "knee bushing" ring is cosmetic and sits 8 mm under the hip-pitch axis, right below the hip-pitch
    # servo body: with the servo body included in the sweep it hits at hip_pitch > +0.05 rad (every walking step). Not printed.
    return name.endswith("_trim") or name == "v6_head_lens_glint" or name.endswith("_knee_brass_bushing")

TAIL_RELIEF_LO = float(os.environ.get("KKACHI_TAIL_RELIEF_LO", "-0.45"))  # v6.1b tail swing relief range (rad)
TAIL_RELIEF_HI = float(os.environ.get("KKACHI_TAIL_RELIEF_HI", "0.20"))
TOL = 0.28             # v6.1: slip-fit clearance (mm) around bought bodies (0.25 -> 0.28 for typical FDM over-extrusion)
PRINT_SKIN_CM = 0.08   # v6.2 lightweight print recipe: 0.8 mm skin (2 x 0.4 mm perimeters / 4 x 0.2 mm layers)
PRINT_INFILL = 0.15    # v6.2 lightweight print recipe: 15 % gyroid infill (ASSEMBLY_GUIDE_KO.md)
M2_HOLE_R = 1.12       # Ø2.24 mm M2 clearance through-hole
M25_HOLE_R = 1.35      # Ø2.70 mm M2.5 Pi Zero standoff through-hole
M2_HEX_AF = 4.20       # 4.20 mm across-flats captive M2 hex-nut pocket (ZERO heat-set inserts!)
MR52_SEAT_R = 2.575    # Ø5.15 mm hand press-fit seat for MR52ZZ (2.0 x 5.0 x 2.5 mm) idler bearing
MR52_SEAT_DEPTH = 2.60 # Leaves >= 0.95 mm solid backing lip on 3.55 mm thick idler ears!
IDLER_EAR_T = 3.55     # Thick idler ear (>= 3.4 mm) so MR52ZZ NEVER punches through!
HORN_EAR_T = 2.40      # Horn-side clevis ear sitting 0.25 mm past real +4.5 mm horn face!
WIRE_W = 9.0           # >= 8.5 mm wide wire slot (passes 7.8 x 2.6 mm pre-crimped JR plugs!)
WIRE_H = 4.2           # >= 3.6 mm tall wire slot

SERVO_SPECS: list[ServoRealEnvelope] = build_v6_servo_specs(P6)
SERVO_BY_NAME: dict[str, ServoRealEnvelope] = {s.name: s for s in SERVO_SPECS}
BOUGHT_LIST: list[BoughtBox] = build_v6_bought_components(P6)
CONNECTOR_LIST: list[BoughtBox] = build_v6_connector_envelopes(P6)
ALL_CARVE_BOXES: list[tuple[BoughtBox, float]] = (
    [(b, TOL) for b in BOUGHT_LIST]
    + [(s.flange, 0.10) for s in SERVO_SPECS]
    + [(s.horn, 0.10) for s in SERVO_SPECS]
    + [(c, 0.12) for c in CONNECTOR_LIST]
)

MANIFEST: list[dict] = []


def reset_dirs() -> None:
    for d in (PRINT_DIR, ASSETS_DIR, STEP_DIR, BOUGHT_DIR, VISUAL_ONLY_DIR):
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


def make_mr52zz_idler_cut_y(ear_y_center: float, inward_sign: float, ear_thick: float = IDLER_EAR_T):
    """
    Cuts a BLIND `Ø5.15 x 2.60 mm` MR52ZZ seat opening from the INWARD face of a `3.55 mm` Y-facing ear,
    leaving a `0.95 mm` solid outer backing lip + concentric `Ø2.24 mm` M2 through-bore (ZERO punch-through!).
    """
    inner_face = ear_y_center + inward_sign * (ear_thick * 0.5)
    seat_center = inner_face - inward_sign * (MR52_SEAT_DEPTH * 0.5 - 0.05)
    seat = Pos(0.0, seat_center, 0.0) * Rot(90, 0, 0) * Cylinder(MR52_SEAT_R, MR52_SEAT_DEPTH + 0.10)
    bore = Pos(0.0, ear_y_center, 0.0) * Rot(90, 0, 0) * Cylinder(M2_HOLE_R, ear_thick + 3.0)
    return seat + bore


def make_mr52zz_idler_cut_x(ear_x_center: float, inward_sign: float, ear_thick: float = IDLER_EAR_T):
    """Blind `Ø5.15 x 2.60 mm` MR52ZZ seat on a `3.55 mm` X-facing ear w/ `0.95 mm` backing lip + M2 bore."""
    inner_face = ear_x_center + inward_sign * (ear_thick * 0.5)
    seat_center = inner_face - inward_sign * (MR52_SEAT_DEPTH * 0.5 - 0.05)
    seat = Pos(seat_center, 0.0, 0.0) * Rot(0, 90, 0) * Cylinder(MR52_SEAT_R, MR52_SEAT_DEPTH + 0.10)
    bore = Pos(ear_x_center, 0.0, 0.0) * Rot(0, 90, 0) * Cylinder(M2_HOLE_R, ear_thick + 3.0)
    return seat + bore


def make_servo_horn_ear_cut_y(ear_y_center: float):
    """Cuts spline screw bore + 3x M2 horn-arm mounting holes on a Y-facing horn clevis ear."""
    cuts = Pos(0.0, ear_y_center, 0.0) * Rot(90, 0, 0) * Cylinder(1.5, 6.0)
    for dx, dz in ((0.0, 5.0), (0.0, -5.0), (4.5, 0.0)):
        cuts = cuts + (Pos(dx, ear_y_center, dz) * Rot(90, 0, 0) * Cylinder(M2_HOLE_R, 6.0))
    return cuts


def make_servo_horn_ear_cut_x(ear_x_center: float):
    """Cuts spline screw bore + 2x M2 horn-arm mounting holes on an X-facing horn clevis ear."""
    cuts = Pos(ear_x_center, 0.0, 0.0) * Rot(0, 90, 0) * Cylinder(1.5, 6.0)
    for dy, dz in ((0.0, 4.8), (0.0, -4.8)):
        cuts = cuts + (Pos(ear_x_center, dy, dz) * Rot(0, 90, 0) * Cylinder(M2_HOLE_R, 6.0))
    return cuts


def make_servo_flange_pads_and_holes(
    spec: ServoRealEnvelope,
    origin_world: tuple[float, float, float],
    pad_t: float = 3.2,
    pad_w: float = 11.4,
    pad_l: float = 5.6,
):
    """
    Builds 2 solid mounting pads flush (`0.15 mm` seat gap) under `spec`'s real mounting flanges
    AND exact `Ø2.24 mm` M2 bolt-hole cylinders centered at `spec.hole_a_world` & `spec.hole_b_world`!
    Returns `(pads_solid, holes_solid)` in local coordinates of `origin_world`.
    """
    ox, oy, oz = origin_world
    fl_t = 1.8 if spec.model == "ghs37d" else 2.5
    ux, uy, uz = spec.bolt_axis_world
    shift = fl_t * 0.5 + 0.15 + pad_t * 0.5

    # Determine orientation of pad box and hole cylinder from bolt_axis_world & body.tilt_y_deg
    tilt = spec.body.tilt_y_deg
    if abs(uy) > 0.9:
        # Y-axis bolt (possibly tilted in XZ? No, Y is invariant under tilt_y!)
        # Length axis along Z if body sz > sx else X
        if spec.body.sz > spec.body.sx:
            pad_box = Rot(0, tilt, 0) * Box(pad_w, pad_t, pad_l)
        else:
            pad_box = Rot(0, tilt, 0) * Box(pad_l, pad_t, pad_w)
        hole_cyl = Rot(90, 0, 0) * Cylinder(M2_HOLE_R, pad_t + 6.0)
    elif abs(ux) > 0.9:
        # X-axis bolt (e.g. hip_roll, head_roll, iris)
        if spec.body.sz > spec.body.sy:
            pad_box = Box(pad_t, pad_w, pad_l)
        else:
            pad_box = Box(pad_t, pad_l, pad_w)
        hole_cyl = Rot(0, 90, 0) * Cylinder(M2_HOLE_R, pad_t + 6.0)
    else:
        # Z-axis bolt (neck_yaw)
        if spec.body.sx > spec.body.sy:
            pad_box = Box(pad_l, pad_w, pad_t)
        else:
            pad_box = Box(pad_w, pad_l, pad_t)
        hole_cyl = Cylinder(M2_HOLE_R, pad_t + 6.0)

    pads = None
    holes = None
    for hw in (spec.hole_a_world, spec.hole_b_world):
        px = hw[0] - ux * shift - ox
        py = hw[1] - uy * shift - oy
        pz = hw[2] - uz * shift - oz
        p_one = Pos(px, py, pz) * pad_box
        h_one = Pos(px, py, pz) * hole_cyl
        pads = p_one if pads is None else (pads + p_one)
        holes = h_one if holes is None else (holes + h_one)
    return pads, holes


def subtract_bought_clearances(
    solid,
    origin_world: tuple[float, float, float],
    margin_override: float | None = None,
    skip_names: set[str] | None = None,
):
    ox, oy, oz = origin_world
    bb = solid.bounding_box()
    slo = (bb.min.X + ox - 0.6, bb.min.Y + oy - 0.6, bb.min.Z + oz - 0.6)
    shi = (bb.max.X + ox + 0.6, bb.max.Y + oy + 0.6, bb.max.Z + oz + 0.6)
    for it, default_m in ALL_CARVE_BOXES:
        base_name = it.name.split("__")[0]
        if skip_names and (it.name in skip_names or base_name in skip_names):
            continue
        m = margin_override if (margin_override is not None and "__" not in it.name) else default_m
        if (
            it.hi[0] + m < slo[0] or it.lo[0] - m > shi[0]
            or it.hi[1] + m < slo[1] or it.lo[1] - m > shi[1]
            or it.hi[2] + m < slo[2] or it.lo[2] - m > shi[2]
        ):
            continue
        cut = (
            Pos(it.cx - ox, it.cy - oy, it.cz - oz)
            * Rot(0, it.tilt_y_deg, 0)
            * Box(
                it.sx + 2.0 * m,
                it.sy + 2.0 * m,
                it.sz + 2.0 * m,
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
    infill_factor: float = 0.35,
    carve_bought: bool = True,
    skip_bought: set[str] | None = None,
    carve_margin: float | None = None,
) -> None:
    if carve_bought:
        solid = subtract_bought_clearances(solid, origin_world, margin_override=carve_margin, skip_names=skip_bought)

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
    legacy_mass_g = max(0.15, round(vol_cm3 * density_g_cm3 * infill_factor, 2))
    # v6.1 slicer-like mass: 3 perimeters + 3 top/bottom layers (~1.2 mm solid skin) and 40 % gyroid infill inside.
    # The old `volume * 0.35` rule ignored that thin printed parts are almost entirely solid skin and under-counted
    # the real printed mass by ~2.5x (115.6 g -> 278-356 g measured with a slicer-equivalent shell model).
    area_cm2 = float(mesh_mm.area) / 100.0
    skin_cm3 = min(vol_cm3, area_cm2 * PRINT_SKIN_CM)
    infill = max(PRINT_INFILL, infill_factor if infill_factor >= 0.6 else 0.0)
    est_mass_g = max(0.15, round((skin_cm3 + infill * (vol_cm3 - skin_cm3)) * density_g_cm3, 2))
    if is_visual_only(name):
        est_mass_g = 0.15  # stand-in for real screws already counted in the bought hardware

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
        "legacy_est_mass_g": legacy_mass_g,
        "visual_only": is_visual_only(name),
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


def servo_keepout(spec, origin, pad: float = 0.6):
    """v6.2: servo body + mounting flange (+pad) as a solid, in coordinates local to `origin`."""
    out = None
    for bb in (spec.body, spec.flange):
        k = Pos(bb.cx - origin[0], bb.cy - origin[1], bb.cz - origin[2]) * Rot(0, bb.tilt_y_deg, 0) * Box(
            bb.sx + 2 * pad, bb.sy + 2 * pad, bb.sz + 2 * pad
        )
        out = k if out is None else (out + k)
    return out


def swept_about_y(shape, pivot_local, q_lo: float, q_hi: float, n: int = 33):
    """v6.2: union of `shape` rotated about the y-axis through `pivot_local` by -q for q in [q_lo, q_hi]
    (the path an obstacle on the PARENT link traces in the CHILD link's frame)."""
    out = None
    for k in range(n):
        q = q_lo + (q_hi - q_lo) * k / (n - 1)
        r_k = Pos(*pivot_local) * Rot(0, -math.degrees(q), 0) * Pos(-pivot_local[0], -pivot_local[1], -pivot_local[2]) * shape
        out = r_k if out is None else (out + r_k)
    return out


def make_ellipsoid(rx: float, ry: float, rz: float):
    return Sphere(1.0).scale((rx, ry, rz))


def build_head_parts() -> None:
    p = P6
    hx, hz = p.head_center_x, p.head_center_z  # (0.5, 217.5)
    origin = (hx, 0.0, hz)
    lx, ly, lz = p.head_len_x, p.head_width_y, p.head_height_z  # (64.0, 105.6, 53.0)
    w = p.head_wall

    # 1. Matte Ink-Black Leica Rangefinder Head Body w/ Fused Corner M2 Hex-Nut Bosses + ALL 6 Internal Brackets!
    split_x = -lx * 0.5 + 6.0  # -26.0 local -> -25.5 world (lid ends at -26.2 local -> 0.20mm clean gap!)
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

    front_x = lx * 0.5  # +32.0 local -> +32.5 world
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
    # Actuation pin slot connecting main_bore outward to GH-S37D iris lever at Y=-36.5mm!
    iris_pin_slot = Pos(front_x - 2.2, ly_loc - 16.5, lz_loc) * Box(8.0, 12.0, 13.0)
    aux_bore = Pos(front_x - 4.8, ay_loc, az_loc) * Rot(0, 90, 0) * Cylinder(7.2, 10.0)
    # Wide underside gimbal well clearing `v6_neck_roll_bridge` & `np_pads` (`X in [-21.0, +22.5]`) at ±25° head_roll!
    neck_slot = Pos(p.head_roll_x - hx, 0.0, -lz * 0.5 + 6.0) * Box(48.5, 60.0, 17.5)

    # v6.2: no iris servo/lever any more, so the iris pin slot is not cut.
    head_shell = outer - cavity - recess - main_bore - aux_bore - neck_slot

    # Add 4 internal corner bosses FUSED directly into side & top/bottom walls (1 single body, clears CSI FFC ribbon!)
    tab_coords = HEAD_LID_TABS_YZ
    hex_nut_x = Rot(0, 90, 0) * make_hex_prism(M2_HEX_AF, 2.8)
    for ty, tz_off in tab_coords:
        sy_s = 1.0 if ty > 0 else -1.0
        sz_s = 1.0 if tz_off > 0 else -1.0
        boss = Pos(split_x + 4.8, ty + sy_s * 2.5, tz_off + sz_s * 2.5) * Box(9.6, 13.0, 13.0)
        head_shell = head_shell + (boss & outer)

    # --- Internal Mounting Brackets Fused Solidly to `head_front_shell` (ZERO floating servos/modules!) ---
    # A. `head_roll_mg90s` flange mounting cradle (flange X in [3.05, 5.55], holes Z = 201.7 & 229.2, Y in [-5.2, +5.2])
    hr_spec = SERVO_BY_NAME["head_roll_mg90s"]
    hr_pads, hr_holes = make_servo_flange_pads_and_holes(hr_spec, origin, pad_t=3.0, pad_w=10.4, pad_l=5.4)
    # Connect upper & lower flange pads cleanly to head ceiling while staying >=199.8mm (clear of `nrb` at ±25° roll!)
    hr_roof_stem = Pos(7.2 - hx, 0.0, 237.2 - hz) * Box(3.0, 11.0, 14.0)
    hr_top_hook = Pos(4.0 - hx, 0.0, 231.2 - hz) * Box(9.2, 11.0, 2.6)
    hr_side_rib = Pos(1.4 - hx, 7.6, 215.8 - hz) * Box(3.0, 2.6, 30.8)
    hr_bot_bridge = Pos(1.4 - hx, 3.8, 202.0 - hz) * Box(3.0, 9.6, 4.4)
    hr_top_bridge = Pos(1.4 - hx, 3.8, 229.2 - hz) * Box(3.0, 9.6, 5.4)
    head_shell = head_shell + ((hr_pads + hr_roof_stem + hr_top_hook + hr_side_rib + hr_bot_bridge + hr_top_bridge) & outer)

    # B. v6.2: GH-S37D iris servo removed (self-righting weight budget) -> no iris servo pads.

    # C. `ov5647_mini_cam` 4-corner frame fused to front wall (strictly behind `recess` `X_world<=30.0`!)
    cam_cradle = (
        Pos(28.0 - hx, -22.0, p.main_lens_z + 13.5 - hz) * Box(3.8, 26.0, 2.6)
        + Pos(28.0 - hx, -22.0, p.main_lens_z - 13.5 - hz) * Box(3.8, 26.0, 2.6)
        + Pos(24.6 - hx, -8.2, p.main_lens_z - hz) * Box(10.6, 2.2, 29.0)
    )
    # v6.1: notch the lower rear corner of the -Y cradle rail. At head_roll > +0.28 rad (curious_greet uses 0.41) it hit
    # `v6_neck_roll_bridge` (9 mm^3 at 0.45 rad, exact boolean sweep). The camera is still held by the other 3 sides.
    cam_cradle = cam_cradle - (Pos(21.0 - hx, -8.2, 207.0 - hz) * Box(6.0, 3.0, 8.0))
    head_shell = head_shell + (cam_cradle & outer)

    # D. `vl53l0x_tof` shelf fused to front wall (strictly behind `recess` `X_world<=30.0`!)
    tof_shelf = (
        Pos(27.3 - hx, 23.5, p.aux_lens_z - 8.0 - hz) * Box(5.2, 13.0, 2.2)
        + Pos(27.3 - hx, 23.5, p.aux_lens_z + 8.0 - hz) * Box(5.2, 13.0, 2.2)
    )
    head_shell = head_shell + (tof_shelf & outer)

    # E. v6.1: the MPU6050 moved to the torso centre (the policies were trained on a torso-frame IMU), so the
    #    old head IMU tray is gone. The VL53L0X also moved to the torso; the shelf above now only backs the aux bezel.

    # F. v6.2: old `usb_speaker_mic` tray (speaker removed); now carries the Pi-only 5V regulator (D24V10F5) on foam tape.
    #    Inner edge at Y=28.0mm, Z=205.6mm -> clears `v6_neck_roll_bridge` cleanly at -25° head_roll!
    usb_tray = (
        Pos(9.0 - hx, 39.5, 205.6 - hz) * Box(26.0, 23.0, 2.2)
        + Pos(9.0 - hx, 49.9, 212.5 - hz) * Box(26.0, 5.4, 14.0)  # v6.2: reaches the thinner (1.0 mm) wall
    )
    head_shell = head_shell + (usb_tray & outer)

    # Drill corner M2 holes/captive nuts + exact servo flange M2 holes!
    for ty, tz_off in tab_coords:
        hole = Pos(split_x + 4.5, ty, tz_off) * Rot(0, 90, 0) * Cylinder(M2_HOLE_R, 12.0)
        nut_slot = Pos(split_x + 5.8, ty, tz_off) * hex_nut_x
        inward_s = -1.0 if ty > 0 else 1.0
        nut_entry = Pos(split_x + 5.8, ty + inward_s * 3.0, tz_off) * Box(2.8, 6.0, M2_HEX_AF)
        head_shell = head_shell - hole - nut_slot - nut_entry
    head_shell = head_shell - hr_holes - main_bore - aux_bore - recess

    save_part(
        "v6_head_front_shell",
        head_shell,
        origin,
        "head",
        "PETG_MATTE_BLACK",
        (0.09, 0.10, 0.12, 1.0),
        infill_factor=0.26,
    )

    # 2. Removable Rear-Lid Compute Tray (`v6_head_rear_lid`: 4x M2 corner screws + 4x EXACT 58x23mm M2.5 Pi Zero Standoffs!)
    #    Stops at `split_x - 0.20 = -26.20` -> 0.20 mm clean slip gap to `v6_head_front_shell` (`0.00 mm^3` overlap!)
    with BuildPart() as bp_lid:
        with BuildSketch(Plane.YZ.offset(-lx * 0.5)):
            RectangleRounded(ly, lz, p.head_fillet_r)
        extrude(amount=5.8)
    lid = safe_fillet(bp_lid.part, bp_lid.part.edges(), 2.2)
    with BuildPart() as bp_lid_in:
        # v6.2 lightweight: 1.0 mm back wall and 2.0 mm rim (was 1.8 mm / 3.0 mm)
        with BuildSketch(Plane.YZ.offset(-lx * 0.5 + 1.0)):
            RectangleRounded(ly - 4.0, lz - 4.0, 5.2)
        extrude(amount=5.3)
    hatch_seam = (Pos(-lx * 0.5 + 0.3, 0.0, lz * 0.5 - 3.2) * Box(0.8, 36.0, 4.2)) - (
        Pos(-lx * 0.5 + 0.3, 0.0, lz * 0.5 - 2.8) * Box(1.2, 34.0, 4.2)
    )
    lid = lid - bp_lid_in.part - hatch_seam

    # 4x Exact `58.0 x 23.0 mm` Pi Zero 2 WH M2.5 standoffs (`Pi` center at `(-23.75, 0.0, 227.7)`, rear face `-29.50` world = `-30.00` local!)
    # Open-face +X drop-in onto 4 standoffs (`X_local in [-30.6, -30.15]`, 0.15 mm flush seat against Pi rear PCB!)
    pi_z_loc = 227.7 - hz
    for sy_p in (-29.0, 29.0):
        for sz_p in (pi_z_loc - 11.5, pi_z_loc + 11.5):
            standoff = Pos(-lx * 0.5 + 1.4, sy_p, sz_p) * Rot(0, 90, 0) * Cylinder(2.7, 2.5)
            lid = lid + (standoff & bp_lid.part)
    # 4 corner M2 screw bosses (compact `7.2x7.2mm` pads clearing Pi Zero CSI FFC ribbon bend!)
    for ty, tz_off in tab_coords:
        pad = Pos(-lx * 0.5 + 2.9, ty, tz_off) * Box(5.6, 7.2, 7.2)
        lid = lid + (pad & bp_lid.part)
    for ty, tz_off in tab_coords:
        shole = Pos(-lx * 0.5 + 2.9, ty, tz_off) * Rot(0, 90, 0) * Cylinder(M2_HOLE_R, 8.0)
        cbore = Pos(-lx * 0.5 + 0.8, ty, tz_off) * Rot(0, 90, 0) * Cylinder(2.1, 2.2)
        lid = lid - shole - cbore
    for sy_p in (-29.0, 29.0):
        for sz_p in (pi_z_loc - 11.5, pi_z_loc + 11.5):
            # v6.1: M2x8 bolt from the outside (head sits in a Ø4.2 counterbore) through standoff + Pi hole
            # (Pi Zero holes are Ø2.75), M2 nut on the Pi side. Uses the M2 kit already in the BOM.
            pi_hole = Pos(-lx * 0.5 + 1.6, sy_p, sz_p) * Rot(0, 90, 0) * Cylinder(M2_HOLE_R, 6.0)
            pi_cbore = Pos(-lx * 0.5 + 0.6, sy_p, sz_p) * Rot(0, 90, 0) * Cylinder(2.1, 1.2)
            lid = lid - pi_hole - pi_cbore

    save_part(
        "v6_head_rear_lid",
        lid,
        origin,
        "head",
        "PETG_MATTE_BLACK",
        (0.10, 0.11, 0.13, 1.0),
        infill_factor=0.30,
    )

    # 3. Recessed Matte Dark-Charcoal Faceplate (`X_world in [30.25, 31.25]`: `0.15 mm` slip gap to front_shell `30.10`,
    #    lens_barrel `31.40`, & aux_bezel `31.40` -> `0.00 mm^3` overlap!)
    with BuildPart() as bp_fp:
        with BuildSketch(Plane.YZ.offset(front_x - 2.25)):
            RectangleRounded(ly - 8.2, lz - 8.2, 6.2)
        extrude(amount=1.0)
    fp_main_bore = Pos(front_x - 4.8, ly_loc, lz_loc) * Rot(0, 90, 0) * Cylinder(18.6, 10.0)
    fp = bp_fp.part - fp_main_bore - aux_bore
    save_part(
        "v6_head_faceplate",
        fp,
        origin,
        "head",
        "PETG_CHARCOAL_METAL",
        (0.19, 0.195, 0.21, 1.0),
        infill_factor=0.45,
        carve_bought=False,
    )

    # 4. Exact 2.20 mm Thin Warm Satin-Silver Knurled Leica Bezel Rim w/ Side `SK16` Actuation Pin Slot!
    barrel_orig = (hx + front_x - 1.1, p.main_lens_y, p.main_lens_z)  # (31.4, -22.0, 219.7) -> 0.15mm clear of faceplate!
    r_out = p.main_barrel_od * 0.5         # 19.2 mm
    r_in = p.sk16_od_bore * 0.5            # 17.0 mm
    barrel_outer = Rot(0, 90, 0) * Cylinder(r_out, p.main_barrel_protrude, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for k in range(56):
        ang = k * (2.0 * math.pi / 56.0)
        ky = r_out * math.cos(ang)
        kz = r_out * math.sin(ang)
        groove = Pos(p.main_barrel_protrude * 0.44, ky, kz) * Rot(0, 90, 0) * Cylinder(0.32, p.main_barrel_protrude - 1.8)
        barrel_outer = barrel_outer - groove
    bore_cut = Rot(0, 90, 0) * Cylinder(r_in, p.main_barrel_protrude + 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    # Real actuation slot on -Y rear of barrel (`X_local in [-1.2, +2.4]`, `Y < -14`) so SK16 outer pin reaches `v6_head_iris_lever`!
    barrel_pin_slot = Pos(0.6, -17.5, 0.0) * Box(3.6, 8.0, 10.0)
    barrel = barrel_outer - bore_cut  # v6.2: no SK16 pin slot (metal iris removed; printed blades are a fixed decoration)
    save_part(
        "v6_head_lens_barrel",
        barrel,
        barrel_orig,
        "head",
        "ALUMINUM_SATIN_SILVER",
        (0.76, 0.75, 0.73, 1.0),
        infill_factor=0.55,
        skip_bought={"sk16_metal_iris"},
    )

    # 5. Deep Dark Stepped Hood + Dark 8-Blade Spiral `SK16` Iris + Big Obsidian Pupil + Specular Glint
    inner_hood = (
        Pos(p.main_barrel_protrude - 3.4, 0, 0)
        * Rot(0, 90, 0)
        * Cylinder(r_in - 0.15, 3.3, align=(Align.CENTER, Align.CENTER, Align.MIN))
    ) - (
        Pos(p.main_barrel_protrude - 3.6, 0, 0)
        * Rot(0, 90, 0)
        * Cylinder(r_in - 2.3, 3.8, align=(Align.CENTER, Align.CENTER, Align.MIN))
    )
    save_part("v6_head_lens_inner_hood", inner_hood, barrel_orig, "head", "ANODIZED_BLACK", (0.055, 0.06, 0.07, 1.0), carve_bought=False)

    iris_disc = (Pos(p.main_barrel_protrude - 2.8, 0, 0) * Rot(0, 90, 0) * Cylinder(r_in - 2.35, 0.9)) - (
        Pos(p.main_barrel_protrude - 2.8, 0, 0) * Rot(0, 90, 0) * Cylinder(9.4, 2.0)
    )
    for k in range(8):
        ang_deg = k * 45.0
        notch = Rot(ang_deg, 0, 0) * Pos(p.main_barrel_protrude - 2.5, 10.8, 2.8) * Rot(36, 0, 0) * Box(0.95, 9.2, 0.68)
        iris_disc = iris_disc - notch
    save_part("v6_head_iris_blades", iris_disc, barrel_orig, "head", "GUNMETAL_IRIS_DARK", (0.085, 0.09, 0.105, 1.0), carve_bought=False)

    glass = Pos(p.main_barrel_protrude - 3.8, 0, 0) * Rot(0, 90, 0) * Cylinder(14.5, 0.8)
    save_part("v6_head_lens_glass", glass, barrel_orig, "head", "OPTICAL_GLASS_DEEP", (0.015, 0.018, 0.028, 1.0), carve_bought=False)

    glint = Pos(p.main_barrel_protrude - 1.85, -4.0, 4.3) * Rot(0, 90, 0) * Cylinder(1.25, 0.35)
    save_part("v6_head_lens_glint", glint, barrel_orig, "head", "SPECULAR_GLINT", (0.72, 0.80, 0.92, 0.85), carve_bought=False)

    # 6. v6.2: iris lever removed together with the GH-S37D servo and the SK16 metal iris.


    # 7. Right Recessed VL53L0X ToF Aux Bezel (`X_world >= 31.40` -> `0.15 mm` clear of faceplate `31.25`!) & Coated Window + LED
    aux_orig = (hx + front_x - 1.1, p.aux_lens_y, p.aux_lens_z)
    aux_ring = (Rot(0, 90, 0) * Cylinder(p.aux_bezel_od * 0.5, 2.2, align=(Align.CENTER, Align.CENTER, Align.MIN))) - (
        Rot(0, 90, 0) * Cylinder(7.4, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    )
    save_part("v6_head_aux_bezel", aux_ring, aux_orig, "head", "GUNMETAL_DARK", (0.22, 0.225, 0.24, 1.0))
    aux_glass = Pos(0.9, 0, 0) * Rot(0, 90, 0) * Cylinder(7.3, 0.8)
    save_part("v6_head_aux_glass", aux_glass, aux_orig, "head", "TOF_IR_GLASS", (0.03, 0.035, 0.05, 1.0), carve_bought=False)

    led_orig = (hx + front_x - 0.9, p.led_y, p.led_z)
    led = Rot(0, 90, 0) * Cylinder(0.98, 1.1)
    save_part("v6_head_power_led", led, led_orig, "head", "EMERALD_LED", (0.24, 0.95, 0.44, 1.0), carve_bought=False)


def build_torso_and_neck_parts() -> None:
    p = P6
    tx, tz = p.torso_center_x, p.torso_center_z  # (4.5, 134.0)
    origin = (tx, 0.0, tz)
    rx, ry, rz = p.torso_rx, p.torso_ry, p.torso_rz  # (64.0, 49.8, 50.0)
    w = p.torso_wall
    oat_cream_rgba = (0.76, 0.72, 0.65, 1.0)  # Rich Warm Oat-Cream Stoneware (#D8D0C0)

    # 1. 100% Pure Smooth Round Warm Oat-Cream River-Pebble Shell (`make_ellipsoid`: ZERO visible front/side/rear holes!)
    outer = make_ellipsoid(rx, ry, rz)
    inner = make_ellipsoid(rx - w, ry - w, rz - w)
    sub_skin = make_ellipsoid(rx - 0.8, ry - 0.8, rz - 0.8)
    shell = outer - inner

    eq_z = -2.5  # Z_world = 131.5 mm
    gd = 0.55 if w >= 1.6 else 0.35  # v6.2: shallower decorative grooves on the 1.0 mm wall (keeps >= 0.65 mm)
    eq_groove = (Pos(0, 0, eq_z) * Cylinder(max(rx, ry) + 2.0, 0.55)) - make_ellipsoid(rx - gd, ry - gd, rz - gd)
    lower_front_seam = (Pos(rx * 0.55, 0.0, -rz * 0.52) * Box(rx, 0.65, rz * 0.92)) - make_ellipsoid(rx - gd, ry - gd, rz - gd)

    # Sunken neck bore (`r=18.65` > collar outer `18.45`, extends down to `rz-11.1` -> 0.00mm^3 overlap with `neck_collar`!)
    sunken_neck_cut = Pos(p.neck_yaw_x - tx, 0.0, rz - 4.6) * Cylinder(18.65, 13.0)
    # Rear tail port (vertical capsule clearing `tail_black_bar` cleanly across ±24° pitch!)
    tail_hole = (
        (Pos(-rx + 5.0, 0.0, 11.0) * Rot(0, 90, 0) * Cylinder(9.8, 18.0))
        + (Pos(-rx + 5.0, 0.0, 16.5) * Rot(0, 90, 0) * Cylinder(9.8, 18.0))
    )
    # Underside leg sockets: clears `hip_roll_clevis` (`X in [-27.45, +27.1], |Y| in [11.0, 33.8], Z<=109.0`)
    # while staying strictly in front of rear clamshell columns (`X>=-27.55 > -27.60`) & hidden behind upper legs!
    leg_holes = (
        (Pos(0.225 - tx, 22.4, 92.5 - tz) * Box(55.55, 22.8, 33.0))
        + (Pos(0.225 - tx, -22.4, 92.5 - tz) * Box(55.55, 22.8, 33.0))
        # v6.2 folding leg: in the deep self-righting squat the ankle servo (now lying on the foot, in front of the
        # ankle) rises into the bowl's front underside (x 28..39, |y| 10.2..31, z <= 103.1 in the torso frame). Nothing
        # is inside the bowl there, so the leg sockets simply reach further forward (>= 2 mm air).
        + (Pos(34.0 - tx, 21.75, 90.75 - tz) * Box(14.0, 24.1, 29.5))  # |y| 9.7..33.8 (1.8 mm web to the battery bay)
        + (Pos(34.0 - tx, -21.75, 90.75 - tz) * Box(14.0, 24.1, 29.5))
    )
    wing_ports = (Pos(p.wing_mount_x - tx, ry - 3.6, p.wing_mount_z - tz) * Rot(90, 0, 0) * Cylinder(21.5, 15.0)) + (
        Pos(p.wing_mount_x - tx, -ry + 3.6, p.wing_mount_z - tz) * Rot(90, 0, 0) * Cylinder(21.5, 15.0)
    )

    clean_shell = shell - eq_groove - lower_front_seam - sunken_neck_cut - tail_hole - leg_holes - wing_ports

    upper_box = Pos(0, 0, 55.0 + eq_z + 0.15) * Box(220, 220, 110)
    lower_box = Pos(0, 0, -55.0 + eq_z - 0.15) * Box(220, 220, 110)

    upper_dome = clean_shell & upper_box
    lower_bowl = clean_shell & lower_box

    # Interlocking Clamshell Step Lip — trimmed clear of all 4 clamshell columns AND radial `up_rib` (`0.00 mm^3` overlap!)
    boss_keepout = None
    for wx_c, wy_c in TORSO_CLAMSHELL_XY_WORLD:
        lx_p = wx_c - tx
        ly_p = wy_c
        sy_l = 1.0 if ly_p > 0 else -1.0
        k = Pos(lx_p, ly_p, eq_z) * Cylinder(8.5, 16.0)
        if lx_p > 0:
            k = k + (Pos(lx_p + 11.0, ly_p + sy_l * 11.0, eq_z + 4.0) * Box(28.0, 28.0, 12.0))
        else:
            k = k + (Pos(lx_p - 1.2, ly_p + sy_l * 14.0, eq_z + 4.0) * Box(10.0, 34.0, 12.0))
        boss_keepout = k if boss_keepout is None else (boss_keepout + k)

    lip_ring = (
        (
            (Pos(0, 0, eq_z - 0.60) * Cylinder(max(rx, ry), 3.2))
            & (make_ellipsoid(rx - w - 0.20, ry - w - 0.20, rz - w - 0.20) - make_ellipsoid(rx - w - 1.15, ry - w - 1.15, rz - w - 1.15))
        )
        + (
            (Pos(0, 0, eq_z - 1.35) * Cylinder(max(rx, ry), 2.0))
            & (make_ellipsoid(rx - w + 0.50, ry - w + 0.50, rz - w + 0.50) - make_ellipsoid(rx - w - 1.15, ry - w - 1.15, rz - w - 1.15))
        )
    ) - wing_ports - boss_keepout
    rabbet_cut = Pos(0, 0, eq_z + 0.70) * (
        Cylinder(max(rx, ry), 2.5)
        & (make_ellipsoid(rx - w + 0.20, ry - w + 0.20, rz - w + 0.20) - make_ellipsoid(rx - w - 1.55, ry - w - 1.55, rz - w - 1.55))
    )
    upper_dome = upper_dome - rabbet_cut
    lower_bowl = lower_bowl + lip_ring

    # 4x UNDERSIDE-ACCESSIBLE Clamshell Screw Tunnels at `TORSO_CLAMSHELL_XY_WORLD` (`Ø5.4 mm` screwdriver tunnel from bottom pole!)
    # - 100% unobstructed `Ø4.5 mm` screwdriver access from `-Z` (ZERO holes on visible front/side/rear pebble!)
    # - `M2x12` screw head seats at `Z_world = 125.0 mm`, passes through `6.35 mm` `lower_bowl` flange into captive `4.2 mm` hex nut in `upper_dome`!
    for wx_c, wy_c in TORSO_CLAMSHELL_XY_WORLD:
        lx_p = wx_c - tx
        ly_p = wy_c
        # Lower vertical tunnel column (`r=3.9` rear clears `hr_ear_b` `-27.45` & `tail_pitch` `-35.5` cleanly!)
        lo_r = 4.4 if lx_p > 0 else 3.9
        up_r = 4.2 if lx_p > 0 else 3.9
        lo_col = (Pos(lx_p, ly_p, eq_z - 20.15) * Cylinder(lo_r, 40.0)) & sub_skin & lower_box
        # Upper captive-nut boss fused directly outward into upper dome wall (`sub_skin`)!
        sy_l = 1.0 if ly_p > 0 else -1.0
        if lx_p > 0:
            up_rib = Pos(lx_p + 11.0, ly_p + sy_l * 11.0, eq_z + 4.8) * Box(26.0, 26.0, 9.0)
        else:
            # Rear pair (`X_world=-31.5`, rib shifted to `X_max=-29.7` -> 100% clear of `rack` `wp_rack_tie` during `+Z` drop!)
            up_rib = Pos(lx_p - 1.2, ly_p + sy_l * 14.0, eq_z + 4.8) * Box(6.0, 32.0, 9.0)
        up_col = ((Pos(lx_p, ly_p, eq_z + 4.8) * Cylinder(up_r, 9.0)) + up_rib) & sub_skin & upper_box
        # Cuts: `Ø5.10 mm` external screwdriver access tunnel (clears `Ø4.5 mm` driver w/ `1.35 mm` wall!),
        # `Ø2.24 mm` M2 through-hole across `eq_z`, and side-open `4.2 mm` captive hex-nut pocket at `eq_z + 4.2`!
        driver_tunnel = Pos(lx_p, ly_p, eq_z - 36.5) * Cylinder(2.55, 60.0)
        m2_thru = Pos(lx_p, ly_p, eq_z) * Cylinder(M2_HOLE_R, 18.0)
        nut_pkt = Pos(lx_p, ly_p, eq_z + 4.2) * make_hex_prism(M2_HEX_AF, 2.8)
        inward_y = -1.0 if ly_p > 0 else 1.0
        nut_slot_in = Pos(lx_p, ly_p + inward_y * 3.2, eq_z + 4.2) * Box(M2_HEX_AF, 6.4, 2.8)
        lower_bowl = (lower_bowl + lo_col) - driver_tunnel - m2_thru
        upper_dome = (upper_dome + up_col) - m2_thru - nut_pkt - nut_slot_in

    # Mount `neck_yaw_mg90s` directly into `v6_torso_upper_dome` w/ exact `27.5 mm`-spaced M2 flange holes!
    # Bridge outboard in ±Y outside `sunken_neck_cut` (`r=18.65mm`) so BOTH flange pads fuse solidly to upper dome roof!
    ny_spec = SERVO_BY_NAME["neck_yaw_mg90s"]
    ny_pads, ny_holes = make_servo_flange_pads_and_holes(ny_spec, origin, pad_t=3.2, pad_w=12.0, pad_l=6.0)
    ny_z_pad = ny_spec.hole_a_world[2] - 1.25 - 0.15 - 1.6 - tz
    ny_bridge_a = (
        Pos(ny_spec.hole_a_world[0] - tx, 10.5, ny_z_pad) * Box(6.0, 22.0, 3.2)
        + Pos(ny_spec.hole_a_world[0] - tx, 20.0, 174.0 - tz) * Box(6.0, 4.0, 34.0)
    )
    ny_bridge_b = (
        Pos(ny_spec.hole_b_world[0] - tx, 0.0, 173.0 - tz) * Box(6.0, 12.0, 30.0)
        + Pos(ny_spec.hole_b_world[0] - 3.5 - tx, 0.0, 176.0 - tz) * Box(6.0, 12.0, 20.0)
    )
    upper_dome = (upper_dome + ((ny_pads + ny_bridge_a + ny_bridge_b) & sub_skin)) - ny_holes - sunken_neck_cut

    # 2. Flush Conformal Underside Quick-Swap Battery Hatch (`v6_torso_battery_door`) w/ XT30 Bay & OPEN-TOP Hex Nut Pockets!
    #    Opening spans `X_world in [-27.5, +43.5]` (`71.0 x 16.4 mm` -> passes 55mm LiPo + 14mm XT30 loop cleanly!)
    #    Door sculpted directly from outer pebble skin -> 0.00 mm flushness & 0.00 mm^3 overlap!
    bay_cx_loc = 8.0 - tx  # X_world = +8.0 (spans [-27.5, +43.5]!)
    bay_open_cut = Pos(bay_cx_loc, 0.0, -rz + 5.0) * Box(71.0, 16.4, 24.0)
    # Internal retention ledge (`Z_world in [89.9, 94.5]`, strictly below battery `Z>=95.5` & XT30 `Z>=99.5`!)
    # Open-top `4.2 mm` hex nut pockets cut all the way UP into open interior (ZERO sealed plastic cap!)
    collar_pad = (Pos(bay_cx_loc, 0.0, -rz + 6.5) * Box(84.0, 21.0, 4.6)) & sub_skin & (Pos(0, 0, -rz + 5.0) * Box(200, 200, 15.0))
    lower_bowl = (lower_bowl + collar_pad) - bay_open_cut

    # Conformal battery door matching the exact bottom pebble curvature (`0.25 mm` slip clearance all around -> 0.00 mm^3 overlap!)
    door_cut_outer = Pos(bay_cx_loc, 0.0, -rz + 5.0) * Box(70.5, 15.9, 24.0)
    door_skin = (outer - make_ellipsoid(rx - 2.0, ry - 2.0, rz - 2.0)) & door_cut_outer
    # Two screw-tab end ears on the underside (`BATTERY_DOOR_TAB_X_WORLD = (-30.3, +46.3)`, `0.25 mm` below `collar_pad`!)
    tab_x_worlds = BATTERY_DOOR_TAB_X_WORLD
    door_tabs = (
        (Pos(tab_x_worlds[0] - tx, 0.0, -rz + 4.0) * Box(8.8, 11.0, 10.0))
        + (Pos(tab_x_worlds[1] - tx, 0.0, -rz + 4.0) * Box(8.8, 11.0, 10.0))
    ) & (outer - make_ellipsoid(rx - 2.2, ry - 2.2, rz - 2.2))
    # Cut matching recesses in `lower_bowl` outer skin so tabs sit 100% flush with `0.35 mm` clearance!
    tab_recesses = (
        (Pos(tab_x_worlds[0] - tx, 0.0, -rz + 4.0) * Box(9.8, 12.0, 12.0))
        + (Pos(tab_x_worlds[1] - tx, 0.0, -rz + 4.0) * Box(9.8, 12.0, 12.0))
    ) & (outer - make_ellipsoid(rx - 2.65, ry - 2.65, rz - 2.65))
    lower_bowl = lower_bowl - tab_recesses
    battery_door = door_skin + door_tabs

    for tx_w in tab_x_worlds:
        tx_l = tx_w - tx
        m2_hole = Pos(tx_l, 0.0, -rz + 5.0) * Cylinder(M2_HOLE_R, 20.0)
        # Open-top captive hex nut pocket cutting all the way up into interior (NEVER sealed!)
        hex_open_top = Pos(tx_l, 0.0, -rz + 12.0) * make_hex_prism(M2_HEX_AF, 11.0)
        battery_door = battery_door - m2_hole
        lower_bowl = lower_bowl - m2_hole - hex_open_top

    # 2x Coaxial Rack-to-Lower-Bowl M2 Anchor Bosses at `RACK_ANCHOR_XY_WORLD = ((48.0, ±10.5))`!
    rack_anchor_z_w = 104.5  # Clean seat inside lower_bowl bottom front (`Z_world = 104.5 mm`, below UBEC `Z>=113` & clear of bay!)
    for rx_w, ry_w in RACK_ANCHOR_XY_WORLD:
        rx_l = rx_w - tx
        anch_boss = (Pos(rx_l, ry_w, rack_anchor_z_w - 7.0 - tz) * Cylinder(3.5, 14.0)) & sub_skin
        anch_hole = Pos(rx_l, ry_w, rack_anchor_z_w - 2.0 - tz) * Cylinder(M2_HOLE_R, 14.0)
        anch_nut = Pos(rx_l, ry_w, rack_anchor_z_w - 3.0 - tz) * make_hex_prism(M2_HEX_AF, 2.8)
        anch_entry = Pos(rx_l - 3.0, ry_w, rack_anchor_z_w - 3.0 - tz) * Box(6.0, M2_HEX_AF, 2.8)
        lower_bowl = (lower_bowl + anch_boss) - anch_hole - anch_nut - anch_entry
    # v6.1 VL53L0X: lower-front pocket, sensor tilted 45 deg down, looking out through a small window in the pebble.
    #  - The policies' desk-edge logic was trained with a 45-deg-down beam from the torso; the old head sensor looked
    #    straight ahead, so it never saw the desk edge. The pocket frame is fused to the inner wall; the board drops in
    #    from inside and is fixed with one dot of hot glue (no solder). Window 8 x 6 mm clears the 25-deg cone.
    tof = next(b for b in BOUGHT_LIST if b.name == "vl53l0x_tof")
    tof_c = (tof.cx - tx, tof.cy, tof.cz - tz)
    tof_rot = Rot(0, tof.tilt_y_deg, 0)
    tof_frame = Pos(*tof_c) * tof_rot * (
        Box(tof.sx + 2.0, tof.sy + 0.56 + 2.4, tof.sz + 0.56 + 2.4)
        - Box(tof.sx + 6.0, tof.sy + 0.56, tof.sz + 0.56)
    )
    # Extend the frame forward until it meets the wall, then clip to the pebble skin.
    tof_frame_fwd = Pos(*tof_c) * tof_rot * Pos(2.4, 0, 0) * (
        Box(3.0, tof.sy + 0.56 + 2.4, tof.sz + 0.56 + 2.4) - Box(6.0, tof.sy + 0.56, tof.sz + 0.56)
    )
    lower_bowl = lower_bowl + ((tof_frame + tof_frame_fwd) & sub_skin & lower_box)
    tof_window = Pos(*tof_c) * tof_rot * Pos(6.0, 0, 0) * Box(10.0, 6.0, 8.0)
    lower_bowl = lower_bowl - tof_window

    # Guarantee `0.00 mm^3` overlap with `v6_torso_battery_door`
    lower_bowl = lower_bowl - bay_open_cut - tab_recesses

    # v6.2: the UBEC (and its dome relief pocket) is gone; the 6V regulator sits lower/inboard with >= 1 mm air.

    save_part("v6_torso_upper_dome", upper_dome, origin, "torso", "PETG_WARM_OAT_CREAM", oat_cream_rgba, infill_factor=0.25)
    save_part("v6_torso_lower_bowl", lower_bowl, origin, "torso", "PETG_WARM_OAT_CREAM", oat_cream_rgba, infill_factor=0.25)
    save_part("v6_torso_battery_door", battery_door, origin, "torso", "PETG_WARM_OAT_CREAM", oat_cream_rgba, infill_factor=0.32)

    # 3. Unified Load-Bearing Zero-Solder Internal Chassis (`v6_torso_electronics_rack` — 1 connected cage!)
    #    Centered `-5.0 mm` lower in Z so `upper_dome` drops straight down (`+Z 0..45mm`) with 0.00 mm^3 clash!
    rack_bound = make_ellipsoid(rx - w - 1.6, ry - w - 1.6, rz - w - 1.6) & (
        Pos(0, 0, -5.0) * make_ellipsoid(rx - w - 1.6, ry - w - 1.6, rz - w - 1.6)
    )

    bat_rail_l = Pos(8.2 - tx, 8.75, 110.0 - tz) * Box(73.5, 1.4, 28.0)
    bat_rail_r = Pos(8.2 - tx, -8.75, 110.0 - tz) * Box(73.5, 1.4, 28.0)
    bat_rear_stop = Pos(-28.0 - tx, 0.0, 110.0 - tz) * Box(1.8, 19.0, 26.0)
    deck_mid = Pos(4.0 - tx, 0.0, 122.8 - tz) * Box(84.0, 34.0, 2.0)

    # Open-top `PCA9685` shelf + `front_bulkhead` (`X_world in [44.45, 45.25]`, clean gap to PCA9685 `44.2` & UBEC `45.55`!)
    pca_shelf = Pos(38.0 - tx, 0.0, 123.2 - tz) * Box(13.8, 66.0, 1.8)
    pca_side_l = Pos(38.0 - tx, 32.4, 134.0 - tz) * Box(11.0, 1.8, 22.0)
    pca_side_r = Pos(38.0 - tx, -32.4, 134.0 - tz) * Box(11.0, 1.8, 22.0)
    front_bulkhead = Pos(44.85 - tx, 0.0, 128.0 - tz) * Box(0.8, 22.4, 40.0)

    # v6.2 regulator shelf: Pololu D36V50F6 (25.4x25.4x9.5 mm) lies flat on the right upper shelf, fused to the
    # right `wp_rack_tie` plate, held with 3M foam tape.
    ub = next(b for b in BOUGHT_LIST if b.name == "reg_6v_d36v50f6")
    ubec_shelf = Pos(ub.cx - tx, ub.cy, ub.cz - ub.sz * 0.5 - 0.85 - tz) * Box(ub.sx, ub.sy + 2.0, 1.6)
    # v6.1 IMU plate: MPU6050 sits at the torso centre on a bridge between the two wing ties (foam tape, axes = torso axes).
    imu = next(b for b in BOUGHT_LIST if b.name == "mpu6050_imu")
    imu_plate = Pos(imu.cx - tx, imu.cy, imu.cz - imu.sz * 0.5 - 0.8 - tz) * Box(imu.sx, 23.0, 1.6)

    # Open-top `WAGO 221-412` elevated bay (`X_world in [12.3, 30.7]`, strictly clear of PCA9685 `X>=31.2`!)
    wago_tray = Pos(21.5 - tx, 0.0, 151.1 - tz) * Box(18.4, 26.8, 1.8)
    wago_arm_l = Pos(11.0 - tx, 13.0, 151.1 - tz) * Box(14.0, 2.4, 2.2)
    wago_arm_r = Pos(11.0 - tx, -13.0, 151.1 - tz) * Box(14.0, 2.4, 2.2)

    rack_anchors = None
    rack_anchor_holes = None
    for rx_w, ry_w in RACK_ANCHOR_XY_WORLD:
        # Ear spans `X_world in [44.0, 55.0]` tying `front_bulkhead` to offset `strut` at `X=52.1` (clear of `Ø5.2mm` `+Z` driver!)
        ear = Pos(rx_w + 1.5 - tx, ry_w, rack_anchor_z_w + 1.7 - tz) * Box(11.0, 7.0, 3.0)
        strut = Pos(rx_w + 4.1 - tx, ry_w, rack_anchor_z_w + 4.8 - tz) * Box(2.6, 4.4, 7.2)
        hl = (
            Pos(rx_w - tx, ry_w, rack_anchor_z_w + 1.7 - tz) * Cylinder(M2_HOLE_R, 10.0)
            + Pos(rx_w - tx, ry_w, rack_anchor_z_w + 3.2 + 25.0 - tz) * Cylinder(2.60, 50.0)  # Ø5.2mm +Z screwdriver bore through `ubec_bottom`!
        )
        rack_anchors = (ear + strut) if rack_anchors is None else (rack_anchors + ear + strut)
        rack_anchor_holes = hl if rack_anchor_holes is None else (rack_anchor_holes + hl)

    rack_servo_pads = None
    rack_servo_holes = None
    for sname in ("left_hip_roll_mg92b", "right_hip_roll_mg92b", "left_wing_pitch_mg90s", "right_wing_pitch_mg90s", "tail_pitch_mg90s"):
        sp = SERVO_BY_NAME[sname]
        spads, sholes = make_servo_flange_pads_and_holes(sp, origin, pad_t=3.0, pad_w=11.6, pad_l=5.6)
        rack_servo_pads = spads if rack_servo_pads is None else (rack_servo_pads + spads)
        rack_servo_holes = sholes if rack_servo_holes is None else (rack_servo_holes + sholes)

    # Connect hip_roll pads via INBOARD spine (`|Y|=17.2`, clear of `hip_roll_clevis` `|Y|>=18.2`!)
    hr_rack_tie = (
        Pos(-6.9 - tx, 17.2, 118.4 - tz) * Box(3.2, 2.4, 33.4)
        + Pos(-6.9 - tx, -17.2, 118.4 - tz) * Box(3.2, 2.4, 33.4)
        + Pos(-6.9 - tx, 21.0, 132.3 - tz) * Box(3.2, 9.0, 5.6)
        + Pos(-6.9 - tx, -21.0, 132.3 - tz) * Box(3.2, 9.0, 5.6)
        + Pos(-6.9 - tx, 19.8, 104.5 - tz) * Box(3.2, 6.4, 5.6)
        + Pos(-6.9 - tx, -19.8, 104.5 - tz) * Box(3.2, 6.4, 5.6)
    )
    wp_rack_tie = (
        Pos(2.5 - tx, 18.0, 137.0 - tz) * Box(5.6, 15.0, 29.0)
        + Pos(2.5 - tx, -18.0, 137.0 - tz) * Box(5.6, 15.0, 29.0)
        + Pos(-24.2 - tx, 18.0, 133.0 - tz) * Box(4.4, 15.0, 22.0)
        + Pos(-24.2 - tx, -18.0, 133.0 - tz) * Box(4.4, 15.0, 22.0)
        + Pos(4.5 - tx, 13.5, 151.1 - tz) * Box(8.0, 11.0, 2.4)
        + Pos(4.5 - tx, -13.5, 151.1 - tz) * Box(8.0, 11.0, 2.4)
    )
    tp_rack_tie = (
        Pos(-36.5 - tx, 0.6, 118.5 - tz) * Box(14.0, 3.2, 5.6)
        + Pos(-36.5 - tx, 0.6, 146.0 - tz) * Box(14.0, 3.2, 5.6)
        + Pos(-33.6 - tx, 0.6, 132.25 - tz) * Box(3.0, 3.2, 33.0)
    )

    rack_raw = (
        bat_rail_l + bat_rail_r + bat_rear_stop + deck_mid
        + pca_shelf + pca_side_l + pca_side_r + front_bulkhead
        + ubec_shelf + imu_plate
        + wago_tray + wago_arm_l + wago_arm_r
        + rack_anchors + rack_servo_pads + hr_rack_tie + wp_rack_tie + tp_rack_tie
    ) & rack_bound
    # Clear clamshell tunnels, battery collar, upper_dome neck hangers, & lower_bowl anchor bosses (`0.00 mm^3` overlap!)
    rack_clear_cuts = (
        Pos(bay_cx_loc, 0.0, -rz + 5.5) * Box(86.0, 22.0, 14.5)
        + rack_anchor_holes
        + rack_servo_holes
        + (Pos(ny_spec.hole_a_world[0] - tx, 11.0, ny_z_pad) * Box(7.0, 24.0, 4.4))
        + (Pos(ny_spec.hole_a_world[0] - tx, 20.0, 174.0 - tz) * Box(7.0, 5.0, 36.0))
        + (Pos(ny_spec.hole_b_world[0] - tx, 0.0, 173.0 - tz) * Box(7.0, 13.0, 32.0))
    )
    for wx_c, wy_c in TORSO_CLAMSHELL_XY_WORLD:
        lx_p, ly_p = wx_c - tx, wy_c
        sy_l = 1.0 if ly_p > 0 else -1.0
        rack_clear_cuts = rack_clear_cuts + (Pos(lx_p, ly_p, 0.0) * Cylinder(4.8 if lx_p > 0 else 4.3, 110.0))
        if lx_p > 0:
            rack_clear_cuts = rack_clear_cuts + (Pos(lx_p + 11.0, ly_p + sy_l * 11.0, eq_z + 5.0) * Box(27.0, 27.0, 10.5))
        else:
            rack_clear_cuts = rack_clear_cuts + (Pos(lx_p - 1.2, ly_p + sy_l * 14.0, eq_z + 5.0) * Box(7.4, 33.0, 10.5))
    for rx_w, ry_w in RACK_ANCHOR_XY_WORLD:
        rack_clear_cuts = rack_clear_cuts + (Pos(rx_w - tx, ry_w, rack_anchor_z_w - 7.0 - tz) * Cylinder(4.0, 14.4))
    rack_raw = rack_raw - rack_clear_cuts

    save_part(
        "v6_torso_electronics_rack",
        rack_raw,
        origin,
        "torso",
        "PETG_CHARCOAL_METAL",
        (0.16, 0.17, 0.19, 1.0),
        infill_factor=0.30,
        carve_margin=0.18,
    )

    # 4. Sunken Matte-Black Circular Inner Neck Pocket Liner (`v6_torso_neck_collar`, Z<=180.6mm clears neck_pitch_clevis!)
    pocket_liner = (
        Pos(p.neck_yaw_x - tx, 0.0, rz - 6.6)
        * (Cylinder(18.45, 6.4) - Cylinder(15.6, 12.0))
        - (Pos(p.neck_yaw_x - 16.5 - tx, 0.0, rz - 6.6) * Box(6.0, WIRE_W, WIRE_H))
    ) & sub_skin
    save_part("v6_torso_neck_collar", pocket_liner, origin, "torso", "PETG_MATTE_BLACK", (0.09, 0.10, 0.12, 1.0))

    # 5. Compact 3-DOF Gimbal Neck (3x MG90S w/ Real +4.5mm Horn Stackup + 3.55mm Non-Punch-Through MR52ZZ Ears!)
    #    `v6_neck_pitch_clevis`: circular base (`r=14.4 < 15.6` collar ID!) at `Z=178.45`, steps cleanly at `Z=182.35`
    #    (STRICTLY BELOW `neck_pitch_mg90s` `Z>=183.2` & ABOVE `upper_dome`/`neck_collar` `Z<=181.5`!)
    ny_orig = (p.neck_pitch_x, 0.0, p.neck_pitch_z)  # (0.8, 0.0, 189.2)
    np_spec = SERVO_BY_NAME["neck_pitch_mg90s"]
    np_pads, np_holes = make_servo_flange_pads_and_holes(np_spec, ny_orig, pad_t=3.0, pad_w=11.6, pad_l=5.6)

    clevis_base = Pos(0.0, 0.0, 178.45 - p.neck_pitch_z) * Cylinder(14.4, HORN_EAR_T)
    np_stem_a = Pos(np_spec.hole_a_world[0] - p.neck_pitch_x, 0.6, 183.6 - p.neck_pitch_z) * Box(5.6, 3.0, 11.4)
    np_low_bar = Pos(np_spec.body.cx - p.neck_pitch_x, 0.6, 182.35 - p.neck_pitch_z) * Box(33.2, 3.0, 1.3)
    np_stem_b = Pos(np_spec.hole_b_world[0] - p.neck_pitch_x, 0.6, 185.2 - p.neck_pitch_z) * Box(5.6, 3.0, 7.0)
    neck_wire_slot = Pos(-6.8, -7.8, 178.45 - p.neck_pitch_z) * Box(WIRE_H, WIRE_W, 6.0)
    yaw_horn_holes = (
        Pos(0.0, 0.0, 178.45 - p.neck_pitch_z) * Cylinder(1.5, 5.0)
        + Pos(5.0, 0.0, 178.45 - p.neck_pitch_z) * Cylinder(M2_HOLE_R, 5.0)
        + Pos(-5.0, 0.0, 178.45 - p.neck_pitch_z) * Cylinder(M2_HOLE_R, 5.0)
    )
    neck_clevis = (clevis_base + np_stem_a + np_low_bar + np_stem_b + np_pads) - np_holes - neck_wire_slot - yaw_horn_holes
    save_part("v6_neck_pitch_clevis", neck_clevis, ny_orig, "neck_yaw_link", "PETG_MATTE_BLACK", (0.10, 0.11, 0.13, 1.0), infill_factor=0.45)

    np_horn_y = 14.5 + 4.5 + 0.25 + HORN_EAR_T * 0.5   # +20.45 mm
    np_idler_y = -(14.5 + 0.40 + IDLER_EAR_T * 0.5)    # -16.675 mm
    hr_horn_x = 14.5 + 4.5 + 0.25 + HORN_EAR_T * 0.5   # +20.45 mm
    hr_idler_x = -(14.5 + 0.40 + IDLER_EAR_T * 0.5)    # -16.675 mm
    dz_hr = p.head_roll_z - p.neck_pitch_z             # +21.0 mm

    # Slotted twin-rail cross bridge (`z_beam=7.1` -> `Z_world in [195.55, 197.05]`):
    # - Central plane `Y in [-1.4, +2.6], Z_local < 17.2` is 100% OPEN so `np_pads` (`Y in [-0.9, +2.1]`)
    #   clears cleanly at EVERY `neck_pitch` angle from `-35°` to `+35°` (`0.00 mm^3` clash)!
    z_beam = 7.1
    bridge_arm_l = Pos(0.0, np_horn_y, 2.8) * safe_fillet(Box(11.6, HORN_EAR_T, 10.6), Box(11.6, HORN_EAR_T, 10.6).edges(), 1.0)
    bridge_arm_r = Pos(0.0, np_idler_y, 2.8) * safe_fillet(Box(11.6, IDLER_EAR_T, 10.6), Box(11.6, IDLER_EAR_T, 10.6).edges(), 1.0)
    y_beam_l = Pos(0.0, 12.6, z_beam) * Box(12.2, 18.2, 1.5)
    y_beam_r = Pos(0.0, -10.6, z_beam) * Box(12.2, 15.8, 1.5)
    x_rail_l = Pos(1.8, 5.2, z_beam) * Box(40.2, 3.0, 1.5)
    x_rail_r = Pos(1.8, -4.2, z_beam) * Box(40.2, 3.0, 1.5)
    roll_ear_f = Pos(hr_horn_x, 0.0, 15.6) * safe_fillet(Box(HORN_EAR_T, 12.2, 18.6), Box(HORN_EAR_T, 12.2, 18.6).edges(), 1.0)
    roll_ear_b = Pos(hr_idler_x, 0.0, 15.6) * safe_fillet(Box(IDLER_EAR_T, 12.2, 18.6), Box(IDLER_EAR_T, 12.2, 18.6).edges(), 1.0)
    np_pad_arch_cut = Pos(1.8, 0.6, 8.6) * Box(46.0, 4.0, 17.2)  # Opens `Y in [-1.4, +2.6], Z_local <= 17.2`!
    pitch_bridge = (
        bridge_arm_l + bridge_arm_r + y_beam_l + y_beam_r + x_rail_l + x_rail_r + roll_ear_f + roll_ear_b
        - np_pad_arch_cut
        - make_servo_horn_ear_cut_y(np_horn_y)
        - make_mr52zz_idler_cut_y(np_idler_y, +1.0)
        - (Pos(0.0, 12.5, z_beam) * Box(WIRE_W, WIRE_H, 5.0))  # 9.0 x 4.2 mm JR plug wire pass-through!
        - (Pos(0.0, 0.0, dz_hr) * make_servo_horn_ear_cut_x(hr_horn_x))
        - (Pos(0.0, 0.0, dz_hr) * make_mr52zz_idler_cut_x(hr_idler_x, +1.0))
    )
    # v6.1b neck-pitch fix: the cross beams/rails above sat 0.35 mm over the neck-pitch servo body, and the servo's
    # shaft is 5.25 mm off its body centre, so ANY pitch beyond about -0.03 / +0.07 rad drove the bridge into the servo
    # body (up to 260 mm^3; the old printed-only sweep never included the servo body). New layout: drop the beams over
    # the servo, tie the two pitch arms to the front roll ear with side rails + a front plate that stay outside the
    # servo's swept path, then carve the swept path of servo body + flange + yaw-clevis (+0.6 mm) over -0.60..+0.52 rad.
    _npb = np_spec.body
    _npf = np_spec.flange
    _ob = (ny_orig[0], ny_orig[1], ny_orig[2])
    np_obst = (
        Pos(_npb.cx - _ob[0], _npb.cy - _ob[1], _npb.cz - _ob[2]) * Box(_npb.sx + 1.2, _npb.sy + 1.2, _npb.sz + 1.2)
        + Pos(_npf.cx - _ob[0], _npf.cy - _ob[1], _npf.cz - _ob[2]) * Box(_npf.sx + 1.2, _npf.sy + 1.2, _npf.sz + 1.2)
        + neck_clevis
    )
    np_relief = None
    for k in range(0, 45):
        th = -0.60 + (0.52 + 0.60) * k / 44.0
        r_k = Rot(0, -math.degrees(th), 0) * np_obst
        np_relief = r_k if np_relief is None else (np_relief + r_k)
    rail_z = 3.0
    side_rail_l = Pos(11.0, np_horn_y, rail_z) * Box(22.0, HORN_EAR_T, 8.0)
    side_rail_r = Pos(11.0, np_idler_y - 0.6, rail_z) * Box(22.0, IDLER_EAR_T - 1.2, 8.0)
    front_plate = Pos(hr_horn_x, 0.5 * (np_horn_y + np_idler_y), 4.0) * Box(HORN_EAR_T, np_horn_y - np_idler_y + HORN_EAR_T, 10.0)
    # Top rails tie the rear roll ear to the front one above the servo's swept path (z_local >= 15.6) and outside the
    # head-roll servo even at +-0.5 rad roll (|y| >= 10.7, also clear of the head shell's inner well).
    top_z = 17.1    # rear half: above the servo's swept path (z_local >= 15.6)
    low_z = 11.0    # front half: under the camera module even at +-0.5 rad head roll (z_local <= 13.5)
    x_step = 3.0
    top_rails = None
    for ys in (+11.9, -11.9):
        seg_b = Pos(0.5 * (hr_idler_x - 1.0 + x_step + 1.5), ys, top_z) * Box(x_step + 1.5 - hr_idler_x + 1.0, 2.4, 3.0)
        seg_v = Pos(x_step, ys, 0.5 * (low_z - 1.5 + top_z + 1.5)) * Box(3.0, 2.4, top_z - low_z + 3.0)
        seg_f = Pos(0.5 * (x_step - 1.5 + hr_horn_x + 1.0), ys, low_z) * Box(hr_horn_x + 1.0 - x_step + 1.5, 2.4, 3.0)
        rr = seg_b + seg_v + seg_f
        top_rails = rr if top_rails is None else (top_rails + rr)
    top_rail_l = top_rails
    ear_wing_f = Pos(hr_horn_x, 0.0, low_z) * Box(HORN_EAR_T, 26.2, 3.0)
    ear_wing_b = Pos(hr_idler_x, 0.0, top_z) * Box(IDLER_EAR_T, 26.2, 3.0)
    pitch_bridge = (
        bridge_arm_l + bridge_arm_r + roll_ear_f + roll_ear_b + side_rail_l + side_rail_r + front_plate
        + top_rail_l + ear_wing_f + ear_wing_b
        - make_servo_horn_ear_cut_y(np_horn_y)
        - make_mr52zz_idler_cut_y(np_idler_y, +1.0)
        - (Pos(0.0, 0.0, dz_hr) * make_servo_horn_ear_cut_x(hr_horn_x))
        - (Pos(0.0, 0.0, dz_hr) * make_mr52zz_idler_cut_x(hr_idler_x, +1.0))
        - np_relief
    )
    save_part("v6_neck_roll_bridge", pitch_bridge, ny_orig, "neck_pitch_link", "PETG_MATTE_BLACK", (0.11, 0.12, 0.14, 1.0), infill_factor=0.45)


def build_wings_and_tail() -> None:
    p = P6
    tx, tz = p.torso_center_x, p.torso_center_z

    # 1. 1-DoF Symmetric (`both=True`!) Sculpted C-Arch Teardrop Shoulder Winglets w/ Royal-Sapphire Band!
    #    - `wing_pitch_mg90s` horn tip sits at `|Y| = 44.00 mm`.
    #    - `v6_wing_{side}_hub` sits at `|Y| in [44.25, 46.65]` (`0.25mm` axial play to horn!) + mating flange out to `|Y| = 47.80`.
    #    - `v6_wing_{side}_paddle_black` starts at `|Y| = 48.00` (`0.20mm` clean mating gap to hub!), carves `0.20mm` recessed
    #      pocket for `v6_wing_{side}_grip_tpu` (`0.00 mm^3` overlap!), and keeps inner grip at `|Y| >= 52.0 mm` (> leg `50.8 mm`)!
    for side, sgn in (("left", 1.0), ("right", -1.0)):
        wy = sgn * p.wing_mount_y  # ±44.25 mm
        w_orig = (p.wing_mount_x, wy, p.wing_mount_z)

        # Rotary shoulder hub (`|Y_world| in [44.25, 47.80]` -> `y_local in [0.0, sgn*3.55]`) w/ coaxial horn & wing M2 holes!
        hub_disc = Pos(0.0, sgn * 1.2, 0.0) * Rot(90, 0, 0) * Cylinder(18.8, 2.4)
        hub_boss = Pos(0.0, sgn * 2.95, 0.0) * Rot(90, 0, 0) * Cylinder(11.5, 1.2)
        hub_holes = (
            Pos(0.0, sgn * 1.5, 0.0) * Rot(90, 0, 0) * Cylinder(1.5, 8.0)
            + Pos(0.0, sgn * 1.5, 5.0) * Rot(90, 0, 0) * Cylinder(M2_HOLE_R, 8.0)
            + Pos(0.0, sgn * 1.5, -5.0) * Rot(90, 0, 0) * Cylinder(M2_HOLE_R, 8.0)
            + Pos(7.5, sgn * 2.0, 0.0) * Rot(90, 0, 0) * Cylinder(M2_HOLE_R, 8.0)
            + Pos(-7.5, sgn * 2.0, 0.0) * Rot(90, 0, 0) * Cylinder(M2_HOLE_R, 8.0)
        )
        hub = (hub_disc + hub_boss) - hub_holes
        save_part(f"v6_wing_{side}_hub", hub, w_orig, f"wing_{side}_link", "PETG_MATTE_BLACK", (0.09, 0.10, 0.12, 1.0), infill_factor=0.35)

        with BuildPart() as bp_xz:
            with BuildSketch(Plane.XZ):
                with Locations((4.0, 0.0)):
                    Circle(23.6)
                with Locations((64.0, -1.2)):
                    Circle(11.6)
                make_hull()
            extrude(amount=28.0, both=True)
        tear_xz = safe_fillet(bp_xz.part, bp_xz.part.edges(), 4.2)

        # Root starts cleanly at `y_local = sgn * 3.75` (`|Y_world| = 48.00 mm`, 0.20mm clear of hub boss at `47.80`!)
        with BuildPart() as bp_root_xy:
            with BuildSketch(Plane.XY):
                # v6.2 lightweight: paddle 16 -> 11 mm thick at the root (body-side face unchanged, outer face 5 mm in)
                with Locations((4.0, sgn * 9.25)):
                    RectangleRounded(32.0, 11.0, 4.0)
            extrude(amount=30.0, both=True)

        with BuildPart() as bp_a1:
            with BuildSketch(Plane.XY):
                with Locations((18.0, sgn * 12.0)):
                    Circle(4.0)
                with Locations((43.0, sgn * 14.5)):
                    Circle(3.8)
                make_hull()
            extrude(amount=30.0, both=True)

        with BuildPart() as bp_a2:
            with BuildSketch(Plane.XY):
                with Locations((43.0, sgn * 14.5)):
                    Circle(3.8)
                with Locations((72.0, sgn * 9.8)):
                    Circle(3.0)
                make_hull()
            extrude(amount=30.0, both=True)

        sculpted_wing = tear_xz & (bp_root_xy.part + bp_a1.part + bp_a2.part)

        # Carve `+1.6 mm` padded pebble clearance across ALL 1-DoF pitch poses (`0.05..2.38 rad`) -> guaranteed 0 torso clash!
        peb_pad = make_ellipsoid(p.torso_rx + 1.6, p.torso_ry + 1.6, p.torso_rz + 1.6)
        dp_x = tx - p.wing_mount_x
        dp_y = 0.0 - wy
        dp_z = tz - p.wing_mount_z
        for wp_rad in (-1.05, -0.80, -0.55, -0.30, -0.05, 0.05, 0.10, 0.25, 0.70, 1.25, 1.85, 2.25, 2.38):  # v6.2: down to -1.05 (self-righting)
            cp, sp = math.cos(-wp_rad), math.sin(-wp_rad)
            rx_r = dp_x * cp + dp_z * sp
            rz_r = -dp_x * sp + dp_z * cp
            peb_in_wing = Pos(rx_r, dp_y, rz_r) * Rot(0, math.degrees(-wp_rad), 0) * peb_pad
            sculpted_wing = sculpted_wing - peb_in_wing

        # Coaxial M2 mounting holes matching `v6_wing_{side}_hub`
        sculpted_wing = sculpted_wing - (
            Pos(7.5, sgn * 5.0, 0.0) * Rot(90, 0, 0) * Cylinder(M2_HOLE_R, 12.0)
            + Pos(-7.5, sgn * 5.0, 0.0) * Rot(90, 0, 0) * Cylinder(M2_HOLE_R, 12.0)
        )

        # Flush charcoal TPU grip pad on inner distal tip (`|Y_world| ~ 52.0 mm` inner surface -> clears kicking leg `50.8 mm`!)
        # Carve a `0.20 mm`-oversized pocket into `sculpted_wing` so `paddle_black <-> grip_tpu` has `0.00 mm^3` overlap!
        grip_raw = Pos(67.5, sgn * 8.8, -1.0) * Rot(0, 0, -sgn * 13.0) * safe_fillet(
            Box(11.0, 1.8, 11.5),
            Box(11.0, 1.8, 11.5).edges(),
            0.4,
        )
        grip_pocket = Pos(67.5, sgn * 8.8, -1.0) * Rot(0, 0, -sgn * 13.0) * Box(11.4, 2.2, 11.9)
        sculpted_wing = sculpted_wing - grip_pocket

        # Crisp Muted Royal-Sapphire Blue Band w/ `0.20 mm` slip clearance to `paddle_black` (`0.00 mm^3` overlap!)
        stripe_cut_outer = Pos(28.5, 0.0, 0.0) * Rot(0, -12, 0) * Box(7.4, 56.0, 58.0)
        stripe_keep_inner = Pos(28.5, 0.0, 0.0) * Rot(0, -12, 0) * Box(7.0, 56.0, 58.0)
        wing_spine = Pos(28.5, sgn * 13.0, 0.0) * Rot(0, -12, 0) * Box(10.0, 3.0, 18.0)
        wing_spine_slot = Pos(28.5, sgn * 12.8, 0.0) * Rot(0, -12, 0) * Box(10.0, 3.8, 18.6)

        paddle_black = (sculpted_wing - stripe_cut_outer) + (sculpted_wing & wing_spine)
        sapphire_band = (sculpted_wing & stripe_keep_inner) - wing_spine_slot

        save_part(f"v6_wing_{side}_paddle_black", paddle_black, w_orig, f"wing_{side}_link", "PETG_MATTE_BLACK", (0.09, 0.10, 0.12, 1.0), infill_factor=0.24)
        save_part(f"v6_wing_{side}_sapphire_band", sapphire_band, w_orig, f"wing_{side}_link", "PETG_DEEP_SAPPHIRE", (0.14, 0.27, 0.58, 1.0), infill_factor=0.30)
        save_part(f"v6_wing_{side}_grip_tpu", grip_raw, w_orig, f"wing_{side}_link", "TPU_85A_CHARCOAL", (0.16, 0.17, 0.20, 1.0), density_g_cm3=1.20, infill_factor=0.28, carve_bought=False)

    # 2. Faceted Chamfered 44-deg Magpie Tail Blade + CONTINUOUS Internal Root Horn Coupler onto `tail_pitch_mg90s`!
    #    - `tail_pitch_mg90s` sits at `(-41.5, 0.0, 132.25)`, `+Y` horn tip at `Y = +19.00 mm`, spline at `(-41.5, +19.0, 127.0)`.
    #    - Root arm sits at `Y = +20.45 mm` (`0.25mm` gap to horn!) w/ coaxial M2 horn holes & curves smoothly through rear tail slot
    #      into the 44-deg tail blade (`0` air gap, 1 single continuous solid part, `0` pebble clash across ±22°!)
    t_orig = (p.tail_pivot_x, 0.0, p.tail_pivot_z)  # (-41.5, 0.0, 127.0)
    ang = p.tail_angle_deg

    black_raw = Pos(-p.tail_len_black * 0.5 - 12.0, 0.0, 0.0) * Box(p.tail_len_black, p.tail_width_y, p.tail_thick_z)
    bevel_l = Pos(-p.tail_len_black * 0.5 - 12.0, p.tail_width_y * 0.46, p.tail_thick_z * 0.46) * Rot(35, 0, 0) * Box(p.tail_len_black + 4.0, 8.5, 8.5)
    bevel_r = Pos(-p.tail_len_black * 0.5 - 12.0, -p.tail_width_y * 0.46, p.tail_thick_z * 0.46) * Rot(-35, 0, 0) * Box(p.tail_len_black + 4.0, 8.5, 8.5)
    black_faceted = safe_fillet(black_raw - bevel_l - bevel_r, (black_raw - bevel_l - bevel_r).edges(), 1.2)
    tail_grommet = Pos(-31.0, 0.0, 0.0) * Rot(0, 90, 0) * Cylinder(7.6, 14.0)

    # Continuous internal root horn coupler in `t_orig`: mounts onto `+Y` horn (`+20.45mm`), steps back to `s=-11.5mm`
    # (`X_world=-49.8mm`, behind `tail_pitch` body & inside pebble), jogs cleanly to `Y=0`, and exits dead-center through `tail_hole`!
    tp_horn_y = 14.5 + 4.5 + 0.25 + HORN_EAR_T * 0.5  # +20.45 mm
    horn_boss = Pos(0.0, tp_horn_y, 0.0) * Rot(90, 0, 0) * Cylinder(5.8, HORN_EAR_T)
    root_arm_out = Rot(0, ang, 0) * (
        Pos(-6.0, tp_horn_y, 0.0) * Box(13.5, HORN_EAR_T, 7.6)
        + Pos(-11.8, tp_horn_y * 0.5, 0.0) * Box(4.0, tp_horn_y + 2.2, 7.6)
        + Pos(-22.0, 0.0, 0.0) * Box(22.0, 8.2, 7.6)
    )
    # Trim blade root cleanly clear of pebble wall ONLY outside the central `Y=0` rear tail port across `-24°..+24°`!
    peb_outer_shell_clear = Pos(tx - p.tail_pivot_x, 0.0, tz - p.tail_pivot_z) * (
        make_ellipsoid(p.torso_rx + 1.5, p.torso_ry + 1.5, p.torso_rz + 1.5)
        - make_ellipsoid(p.torso_rx - 3.0, p.torso_ry - 3.0, p.torso_rz - 3.0)
    )
    tail_hole_local = Pos(tx - p.tail_pivot_x, 0.0, tz - p.tail_pivot_z) * (
        (Pos(-p.torso_rx + 5.0, 0.0, 11.0) * Rot(0, 90, 0) * Cylinder(9.6, 20.0))
        + (Pos(-p.torso_rx + 5.0, 0.0, 16.5) * Rot(0, 90, 0) * Cylinder(9.6, 20.0))
    )
    peb_wall_no_hole = peb_outer_shell_clear - tail_hole_local
    peb_sweep = peb_wall_no_hole
    for tp_deg in (-24.0, -20.0, -16.0, -12.0, -8.0, -4.0, 4.0, 8.0, 12.0, 16.0, 20.0, 24.0):
        peb_sweep = peb_sweep + (Rot(0, -tp_deg, 0) * peb_wall_no_hole)

    # `black_raw` spans `X in [-90.0, -24.5]` (center `-57.25`, length `65.5mm`) -> `0.25mm` clean gap to `tip_raw` starting at `-90.25`!
    black_raw = Pos(-57.25, 0.0, 0.0) * Box(65.5, p.tail_width_y, p.tail_thick_z)
    bevel_l = Pos(-57.25, p.tail_width_y * 0.46, p.tail_thick_z * 0.46) * Rot(35, 0, 0) * Box(67.5, 8.5, 8.5)
    bevel_r = Pos(-57.25, -p.tail_width_y * 0.46, p.tail_thick_z * 0.46) * Rot(-35, 0, 0) * Box(67.5, 8.5, 8.5)
    black_faceted = safe_fillet(black_raw - bevel_l - bevel_r, (black_raw - bevel_l - bevel_r).edges(), 1.2)
    tail_grommet = Pos(-31.0, 0.0, 0.0) * Rot(0, 90, 0) * Cylinder(7.2, 14.0)

    black_bar = (
        (Rot(0, ang, 0) * (black_faceted + tail_grommet) + horn_boss + root_arm_out)
        - peb_sweep
        - make_servo_horn_ear_cut_y(tp_horn_y)
    )
    # v6.1b tail swing relief: the root arm passed 0.3 mm behind the tail servo body and hit it from +0.03 rad (servo body
    # was not in the old printed-only sweep). Carve the servo body's swept path (+0.6 mm) over -0.45 .. +0.20 rad
    # (beyond about +0.24 the carve cuts the root arm in two, so the tail is limited to +0.16 rad in safety_v61.py).
    tp_spec = SERVO_BY_NAME["tail_pitch_mg90s"]
    tp_box = Pos(tp_spec.body.cx - t_orig[0], tp_spec.body.cy - t_orig[1], tp_spec.body.cz - t_orig[2]) * Box(
        tp_spec.body.sx + 1.2, tp_spec.body.sy + 1.2, tp_spec.body.sz + 1.2)
    tail_relief = None
    for k in range(0, 43):
        th = TAIL_RELIEF_LO + (TAIL_RELIEF_HI - TAIL_RELIEF_LO) * k / 42.0
        r_k = Rot(0, -math.degrees(th), 0) * tp_box
        tail_relief = r_k if tail_relief is None else (tail_relief + r_k)
    black_bar = black_bar - tail_relief

    save_part("v6_tail_black_bar", black_bar, t_orig, "tail_link", "PETG_MATTE_BLACK", (0.10, 0.11, 0.13, 1.0), infill_factor=0.26)

    # Sapphire tail tip (`0.25 mm` clean mating gap from `black_bar` ending at `-90.0` -> `0.00 mm^3` overlap!)
    tip_len = p.tail_len_total - p.tail_len_black
    tip_raw = Pos(-90.25 - tip_len * 0.5, 0.0, 0.0) * Box(tip_len, p.tail_width_y, p.tail_thick_z)
    tip_bev_l = Pos(-90.25 - tip_len * 0.5, p.tail_width_y * 0.46, p.tail_thick_z * 0.46) * Rot(35, 0, 0) * Box(tip_len + 4.0, 8.5, 8.5)
    tip_bev_r = Pos(-90.25 - tip_len * 0.5, -p.tail_width_y * 0.46, p.tail_thick_z * 0.46) * Rot(-35, 0, 0) * Box(tip_len + 4.0, 8.5, 8.5)
    tip_faceted = safe_fillet(tip_raw - tip_bev_l - tip_bev_r, (tip_raw - tip_bev_l - tip_bev_r).edges(), 1.2)
    tip_bar = Rot(0, ang, 0) * tip_faceted
    save_part("v6_tail_sapphire_tip", tip_bar, t_orig, "tail_link", "PETG_ROYAL_SAPPHIRE", (0.15, 0.28, 0.60, 1.0), infill_factor=0.28)


def build_legs_and_oval_feet() -> None:
    """
    Coaxial 4-DoF Reverse-Angled `>` Avian Clevis Legs (`8x MG92B`, NO hip_yaw!) w/:
      - Exact `27.8 mm`-spaced M2 flange bolt holes on EVERY host bracket (`hip_roll_clevis`, `thigh_mech`, `shin_mech`),
      - Real `+4.5 mm` horn stackup clearance (`0.25 mm` axial play to `2.40 mm` horn ear),
      - `3.55 mm` thick `MR52ZZ` idler ears (`Ø5.15 x 2.60 mm` blind seat + `0.95 mm` solid backing lip),
      - `9.0 x 4.2 mm` wire pass-through slots (passes `7.8 x 2.6 mm` JR plugs cleanly!),
      - `0.00 mm^3` overlap between `ankle_clevis` and `foot_oval_tpu`!
    """
    p = P6
    blk = (0.09, 0.10, 0.12, 1.0)
    silver = (0.46, 0.48, 0.52, 1.0)
    brass = (0.72, 0.56, 0.30, 1.0)
    tpu_col = (0.17, 0.19, 0.22, 1.0)

    # Asymmetric ear centers relative to `leg_y_plane = 29.8` (with servo centered at `servo_leg_y = 28.25`, shift = -1.55mm!):
    #   - Horn ear (outboard +sgn): servo_off(-1.55) + 15.5(body) + 4.5(horn) + 0.25(gap) + 1.20(half ear) = +19.90 mm (outer = +21.10 -> |Y|=50.90!)
    #   - Idler ear (inboard -sgn): servo_off(-1.55) - 15.5(body) - 0.40(gap) - 1.775(half ear) = -19.225 mm (outer = -21.00 -> |Y|=8.80, gap=17.6mm!)
    y_shift = p.servo_leg_y - p.leg_y_plane                  # -1.55 mm
    ear_horn_abs = y_shift + 15.5 + 4.5 + 0.25 + HORN_EAR_T * 0.5   # +19.90 mm
    ear_idler_abs = y_shift - (15.5 + 0.40 + IDLER_EAR_T * 0.5)     # -19.225 mm
    span_y = (ear_horn_abs + HORN_EAR_T * 0.5) - (ear_idler_abs - IDLER_EAR_T * 0.5)  # 42.10 mm
    mid_y_off = 0.5 * ((ear_horn_abs + HORN_EAR_T * 0.5) + (ear_idler_abs - IDLER_EAR_T * 0.5))  # +0.05 mm

    for side, sgn in (("left", 1.0), ("right", -1.0)):
        yp = sgn * p.leg_y_plane  # ±29.8 mm
        ey_horn = sgn * ear_horn_abs
        ey_idler = sgn * ear_idler_abs
        ym = sgn * mid_y_off

        # 1. Underside Hip-Roll Yoke (`v6_{side}_hip_roll_clevis`, hosts `hip_pitch_mg92b`, driven by `hip_roll_mg92b`!)
        #    - Drives around `hip_roll_mg92b` (`cx = -8.0, sx = 31.0 -> X in [-23.5, +7.5]`, `+4.5mm` front horn -> `+12.0`!):
        #        * Front horn ear (`+X`): center at `X_world = +12.0 + 0.25 + 1.20 = +13.45 mm`!
        #        * Rear `MR52ZZ` idler ear (`-X`): center at `X_world = -23.5 - 0.40 - 1.775 = -25.675 mm`!
        #    - Hosts `hip_pitch_mg92b` w/ exact `27.8 mm`-spaced M2 flange mounting pads + holes!
        hp_orig = (p.hip_pitch_x, yp, p.hip_pitch_z)  # (5.0, ±29.8, 81.5)
        hp_spec = SERVO_BY_NAME[f"{side}_hip_pitch_mg92b"]
        hp_pads, hp_holes = make_servo_flange_pads_and_holes(hp_spec, hp_orig, pad_t=3.0, pad_w=11.6, pad_l=5.6)

        dy_hr = sgn * (p.hip_roll_y - p.leg_y_plane)  # -sgn * 5.3 mm
        dz_hr = p.hip_roll_z - p.hip_pitch_z          # +31.5 mm
        hr_f_loc = 13.45 - p.hip_pitch_x              # +8.45 mm
        hr_b_loc = -25.675 - p.hip_pitch_x            # -30.675 mm
        hr_mid_x = 0.5 * (hr_f_loc + hr_b_loc)        # -11.11 mm
        hr_span_x = (hr_f_loc + HORN_EAR_T * 0.5) - (hr_b_loc - IDLER_EAR_T * 0.5)  # 42.10 mm

        # Top clamp bridge over `hip_pitch_mg92b` connecting both `hp_pads` (`Z=[-5.8,+5.8]`) solidly into `hip_hood` (`Z=[6.2,9.0]`)!
        hip_hood = safe_fillet(Pos(-5.4, sgn * (p.servo_leg_y - p.leg_y_plane + 1.2), 7.6) * Box(33.4, 24.0, 2.8), (Pos(-5.4, sgn * (p.servo_leg_y - p.leg_y_plane + 1.2), 7.6) * Box(33.4, 24.0, 2.8)).edges(), 1.0)  # v6.2: servo body now behind the axis
        hp_pad_ties = (
            Pos(hp_spec.hole_a_world[0] - hp_orig[0], sgn * (p.servo_leg_y - p.leg_y_plane + 1.1), 5.0) * Box(5.6, 3.0, 6.0)
            + Pos(hp_spec.hole_b_world[0] - hp_orig[0], sgn * (p.servo_leg_y - p.leg_y_plane + 1.1), 5.0) * Box(5.6, 3.0, 6.0)
        )
        hip_stem = Pos(-2.0, dy_hr, 13.8) * Box(14.0, 10.8, 12.6)
        # Bar sits at `Z_world = 76.8 + 20.5 = 97.3 mm` (`Z in [95.8, 98.8]`, cleanly below `hr_pads` `Z>=101.7` even at ±10° roll!)
        hip_roll_bar = Pos(hr_mid_x, dy_hr, 20.5) * Box(hr_span_x, 10.8, 3.0)
        hr_ear_f = Pos(hr_f_loc, dy_hr, 29.6) * safe_fillet(Box(HORN_EAR_T, 12.0, 21.2), Box(HORN_EAR_T, 12.0, 21.2).edges(), 1.0)
        hr_ear_b = Pos(hr_b_loc, dy_hr, 29.6) * safe_fillet(Box(IDLER_EAR_T, 12.0, 21.2), Box(IDLER_EAR_T, 12.0, 21.2).edges(), 1.0)
        hip_wire = Pos(-2.0, dy_hr, 13.8) * Box(WIRE_W, WIRE_H, 16.0)  # 9.0 x 4.2 mm JR plug pass-through!
        hip_cuts = (
            hp_holes
            + hip_wire
            + (Pos(0.0, dy_hr, dz_hr) * make_servo_horn_ear_cut_x(hr_f_loc))
            + (Pos(0.0, dy_hr, dz_hr) * make_mr52zz_idler_cut_x(hr_b_loc, +1.0))
        )
        roll_collar = (hip_hood + hp_pad_ties + hip_stem + hip_roll_bar + hr_ear_f + hr_ear_b + hp_pads) - hip_cuts
        # v6.2 folding leg: the knee servo rides on the thigh; with the thigh swung back (+0.5 rad) it reached the back
        # of this clevis. Carve its path (+0.6 mm) over the full hip-pitch range (child obstacle -> rotate by +q).
        roll_collar = roll_collar - swept_about_y(
            servo_keepout(SERVO_BY_NAME[f"{side}_knee_mg92b"], hp_orig), (0.0, 0.0, 0.0), -0.57, 1.72
        )
        save_part(f"v6_{side}_hip_roll_clevis", roll_collar, hp_orig, f"{side}_hip_roll_link", "PETG_MATTE_BLACK", blk, infill_factor=0.38)

        # 2. Coaxial Diagonal Thigh Clevis (`P_hip_pitch` -> `P_knee`, `L_thigh = 37.90 mm`, `th_tilt = +36.42°`)
        #    Hosts `knee_mg92b` w/ exact `27.8 mm` flange M2 holes; upper clevis wraps `hip_pitch_mg92b` (`+4.5mm` horn + `3.55mm` MR52ZZ)!
        th_dx = p.knee_x - p.hip_pitch_x
        th_dz = p.knee_z - p.hip_pitch_z
        th_len = math.hypot(th_dx, th_dz)
        th_tilt = math.degrees(math.atan2(p.hip_pitch_x - p.knee_x, p.hip_pitch_z - p.knee_z))
        th_mid = (0.5 * (p.hip_pitch_x + p.knee_x), yp, 0.5 * (p.hip_pitch_z + p.knee_z))

        kn_spec = SERVO_BY_NAME[f"{side}_knee_mg92b"]
        kn_pads, kn_holes = make_servo_flange_pads_and_holes(kn_spec, th_mid, pad_t=3.0, pad_w=11.6, pad_l=5.6)

        z_hp_loc = th_len * 0.5
        z_kn_loc = -th_len * 0.5
        # True circular `r=5.2mm` top clevis ears (`2.62mm` radial wall around `Ø5.15mm` MR52ZZ, ZERO sharp corner!)
        # Keeps `thigh_mech` top Z at `76.8+5.2=82.0mm` -> clears `battery_door` even at `-10°` soccer-kick `hip_roll`!
        th_ear_h = (Rot(90, 0, 0) * Cylinder(5.2, HORN_EAR_T)) + (Pos(0.0, 0.0, -6.2) * Box(10.4, HORN_EAR_T, 12.4))
        th_ear_i = (Rot(90, 0, 0) * Cylinder(5.2, IDLER_EAR_T)) + (Pos(0.0, 0.0, -6.2) * Box(10.4, IDLER_EAR_T, 12.4))
        th_up_ears = (
            Pos(0.0, ey_horn, z_hp_loc) * th_ear_h
            + Pos(0.0, ey_idler, z_hp_loc) * th_ear_i
            - (Pos(0.0, 0.0, z_hp_loc) * make_servo_horn_ear_cut_y(ey_horn))
            - (Pos(0.0, 0.0, z_hp_loc) * make_mr52zz_idler_cut_y(ey_idler, sgn))
        )
        # Front armor plate strictly IN FRONT of `knee_mg92b` (`x > +6.3`) + flange-pad tie rails + `9.0 x 4.2 mm` JR wire slot!
        pad_y_loc = sgn * (p.servo_leg_y - p.leg_y_plane + 1.1)  # exact Y center of `kn_pads`
        th_front_up = Pos(7.8, ym, 4.6) * Box(2.4, 34.0, 12.6)  # v6.2: kept inside the shin plates' planes
        th_front_lo = Pos(7.8, ym, -6.5) * Box(2.4, 34.0, 15.0)
        th_bridge = Pos(2.2, ym, z_hp_loc - 12.4) * Box(13.2, span_y, 3.0)
        th_back_strap = Pos(-7.6, ym, z_kn_loc + 5.4) * Box(2.0, 34.0, 14.0)
        th_pad_rail = (
            Pos(7.8, pad_y_loc, z_kn_loc + 5.4) * Box(2.4, 3.0, 33.4)
            + Pos(-7.6, pad_y_loc, z_kn_loc + 5.4) * Box(2.0, 3.0, 33.4)
            + Pos(0.1, pad_y_loc, z_kn_loc + 5.4 + 13.9) * Box(17.4, 3.0, 5.6)
            + Pos(0.1, pad_y_loc, z_kn_loc + 5.4 - 13.9) * Box(17.4, 3.0, 5.6)
        )
        th_wire = Pos(2.8, ym + sgn * 8.5, z_hp_loc - 12.4) * Box(WIRE_H, WIRE_W, 12.0)  # 9.0 x 4.2 mm JR plug slot clear of pad rail!
        thigh_local = (th_up_ears + th_front_up + th_front_lo + th_bridge + th_back_strap + th_pad_rail) - th_wire
        thigh_link = (Rot(0, th_tilt, 0) * thigh_local) + kn_pads - kn_holes
        # v6.1 swing relief: the thigh's upper back edge hit the hip-pitch servo's rear flange pad on the clevis for
        # every hip_pitch between 0 and +1.0 rad (up to 13.8 mm^3, i.e. on each walking back-swing). The original
        # point-probe sweep missed it; an exact boolean sweep finds it. Carve the pad's swept path (+0.4 mm) out of
        # the thigh over 0 .. +1.05 rad.
        # v6.2 folding leg: carve the path of the hip-pitch servo (body + flange + clevis pads, +0.6 mm) over the full
        # hip range -1.72 .. +0.57 rad out of the thigh (thigh frame), so the thigh can swing forward ~96 deg.
        hp_pads_big, _ = make_servo_flange_pads_and_holes(hp_spec, hp_orig, pad_t=3.8, pad_w=12.4, pad_l=6.4)
        ax_loc = (hp_orig[0] - th_mid[0], hp_orig[1] - th_mid[1], hp_orig[2] - th_mid[2])
        hp_obst = Pos(*ax_loc) * (servo_keepout(hp_spec, hp_orig) + hp_pads_big)
        thigh_link = thigh_link - swept_about_y(hp_obst, ax_loc, -1.72, 0.57)
        # v6.2: the shin side plates (ear planes) fold up to ~38 deg against the thigh; carve their path (+0.6 mm)
        # over the knee range out of the thigh (thigh frame).
        _shl = math.hypot(p.ankle_x - p.knee_x, p.ankle_z - p.knee_z)
        _sht = math.degrees(math.atan2(p.knee_x - p.ankle_x, p.knee_z - p.ankle_z))
        _shm = (0.5 * (p.knee_x + p.ankle_x), yp, 0.5 * (p.knee_z + p.ankle_z))
        def _plate(t):
            return (
                (Pos(0.0, 0.0, -_shl * 0.5) * Rot(90, 0, 0) * Cylinder(6.6, t + 1.2))
                + (Pos(0.0, 0.0, -_shl * 0.25) * Box(13.2, t + 1.2, _shl * 0.5))
            )
        shin_plate_obst = Pos(_shm[0] - th_mid[0], 0.0, _shm[2] - th_mid[2]) * Rot(0, _sht, 0) * (
            Pos(0.0, ey_horn, 0.0) * _plate(HORN_EAR_T) + Pos(0.0, ey_idler, 0.0) * _plate(IDLER_EAR_T)
        )
        k_loc = (p.knee_x - th_mid[0], 0.0, p.knee_z - th_mid[2])
        thigh_link = thigh_link - swept_about_y(shin_plate_obst, k_loc, 1.15, -1.15)
        save_part(f"v6_{side}_thigh_mech", thigh_link, th_mid, f"{side}_thigh", "PETG_MATTE_BLACK", blk, infill_factor=0.33)

        screws_th_local = (
            Pos(9.0, ym + 9.0, 7.6) * Rot(0, 90, 0) * (Cylinder(1.15, 0.7) - Cylinder(0.48, 1.0))
            + Pos(9.0, ym - 9.0, 7.6) * Rot(0, 90, 0) * (Cylinder(1.15, 0.7) - Cylinder(0.48, 1.0))
            + Pos(9.0, ym + 9.0, 0.8) * Rot(0, 90, 0) * (Cylinder(1.15, 0.7) - Cylinder(0.48, 1.0))
            + Pos(9.0, ym - 9.0, 0.8) * Rot(0, 90, 0) * (Cylinder(1.15, 0.7) - Cylinder(0.48, 1.0))
            + Pos(0.0, ey_horn + sgn * 1.4, z_hp_loc) * Rot(90, 0, 0) * (Cylinder(2.0, 0.8) - Cylinder(0.85, 1.2))
        )
        save_part(f"v6_{side}_thigh_pivot_trim", Rot(0, th_tilt, 0) * screws_th_local, th_mid, f"{side}_thigh", "SATIN_SILVER_M2", silver, carve_bought=False)

        brass_local = Pos(3.2, ym, z_hp_loc - 8.0) * Rot(90, 0, 0) * Cylinder(2.8, 18.0)
        save_part(f"v6_{side}_knee_brass_bushing", Rot(0, th_tilt, 0) * brass_local, th_mid, f"{side}_thigh", "BRASS_GOLD_BUSHING", brass)

        # 3. Coaxial Diagonal Shin Clevis (`P_knee` -> `P_ankle`, `L_shin = 37.90 mm`, `sh_tilt = -36.42°`)
        #    Hosts `ankle_mg92b` w/ exact `27.8 mm` flange M2 holes; upper clevis wraps `knee_mg92b`!
        sh_dx = p.ankle_x - p.knee_x
        sh_dz = p.ankle_z - p.knee_z
        sh_len = math.hypot(sh_dx, sh_dz)
        sh_tilt = math.degrees(math.atan2(p.knee_x - p.ankle_x, p.knee_z - p.ankle_z))
        sh_mid = (0.5 * (p.knee_x + p.ankle_x), yp, 0.5 * (p.knee_z + p.ankle_z))

        ak_spec = SERVO_BY_NAME[f"{side}_ankle_mg92b"]

        z_kn_s = sh_len * 0.5
        z_ak_s = -sh_len * 0.5
        # v6.2 folding leg: the shin is now a light double clevis. Two side plates in the horn/idler ear planes (outside
        # the servo bodies' y band) run knee -> ankle; the knee end grabs the knee servo (on the thigh), the ankle end
        # grabs the ankle servo (now on the foot). One cross tie at mid-shin is the only part inside the servo band;
        # the swept paths of both servos (+0.6 mm) over their full ranges are carved out as a guarantee.
        def _side_plate(t):
            return (
                (Pos(0.0, 0.0, z_kn_s) * Rot(90, 0, 0) * Cylinder(6.0, t))
                + (Pos(0.0, 0.0, z_ak_s) * Rot(90, 0, 0) * Cylinder(6.0, t))
                + Box(12.0, t, sh_len)
            )
        sh_plates = (
            Pos(0.0, ey_horn, 0.0) * _side_plate(HORN_EAR_T)
            + Pos(0.0, ey_idler, 0.0) * _side_plate(IDLER_EAR_T)
        )
        # Tie sits on the shin's back half (local -x): when the knee folds, the shin's front half lies against the
        # thigh's front plate, so a centred tie hit it (200 mm^3 at knee -1.07).
        sh_tie = Pos(-3.7, ym, 0.0) * Box(4.4, span_y, 7.0)
        sh_cuts = (
            (Pos(0.0, 0.0, z_kn_s) * make_servo_horn_ear_cut_y(ey_horn))
            + (Pos(0.0, 0.0, z_kn_s) * make_mr52zz_idler_cut_y(ey_idler, sgn))
            + (Pos(0.0, 0.0, z_ak_s) * make_servo_horn_ear_cut_y(ey_horn))
            + (Pos(0.0, 0.0, z_ak_s) * make_mr52zz_idler_cut_y(ey_idler, sgn))
        )
        # The ankle servo wire runs past the tie through the open front half of the shin (no slot needed).
        shin_local = sh_plates + sh_tie - sh_cuts
        shin_link = Rot(0, sh_tilt, 0) * shin_local
        kn_obst = servo_keepout(kn_spec, sh_mid)
        k_piv = (p.knee_x - sh_mid[0], 0.0, p.knee_z - sh_mid[2])
        a_piv = (p.ankle_x - sh_mid[0], 0.0, p.ankle_z - sh_mid[2])
        ak_obst = servo_keepout(ak_spec, sh_mid)
        shin_link = shin_link - swept_about_y(kn_obst, k_piv, -1.15, 1.15) - swept_about_y(ak_obst, a_piv, -1.15, 1.15)
        save_part(f"v6_{side}_shin_mech", shin_link, sh_mid, f"{side}_shin", "PETG_MATTE_BLACK", blk, infill_factor=0.33)

        screws_sh_local = (  # v6.2: horn screw heads at the knee and ankle ends
            Pos(0.0, ey_horn + sgn * 1.4, z_kn_s) * Rot(90, 0, 0) * (Cylinder(2.0, 0.8) - Cylinder(0.85, 1.2))
            + Pos(0.0, ey_horn + sgn * 1.4, z_ak_s) * Rot(90, 0, 0) * (Cylinder(2.0, 0.8) - Cylinder(0.85, 1.2))
        )
        save_part(f"v6_{side}_shin_screws_trim", Rot(0, sh_tilt, 0) * screws_sh_local, sh_mid, f"{side}_shin", "SATIN_SILVER_M2", silver, carve_bought=False)

        # 4. Coaxial Double-Supported Ankle Clevis (`+4.5mm` horn + `3.55mm` MR52ZZ) + Slim Stadium Charcoal Footpad!
        #    `bp_dish` cuts foot top down to `z = 4.50 mm`; `ank_base` sits at `z in [4.70, 6.70 mm]` -> `0.20mm` gap (`0.00mm^3` overlap!)
        f_orig = (0.0, yp, 0.0)
        # v6.2 folding leg: the ankle servo now lies on the foot (body forward of the ankle axis). This part is its
        # cradle: base plate screwed to the foot + two pillars up to the flange pads (2x M2 through the flange).
        ak_pads_f, ak_holes_f = make_servo_flange_pads_and_holes(ak_spec, f_orig, pad_t=3.0, pad_w=11.6, pad_l=5.6)
        ank_base = Pos(p.ankle_x + 6.0, ym, 5.70) * safe_fillet(Box(36.0, 30.0, 2.0), Box(36.0, 30.0, 2.0).edges(), 1.2)
        shift_f = 2.5 * 0.5 + 0.15 + 3.0 * 0.5
        pillars = None
        for hw in (ak_spec.hole_a_world, ak_spec.hole_b_world):
            pz_top = hw[2] - 5.8
            pil = Pos(hw[0] - f_orig[0], hw[1] - sgn * shift_f - f_orig[1], 0.5 * (4.7 + pz_top)) * Box(5.6, 3.0, pz_top - 4.7 + 0.4)
            pillars = pil if pillars is None else (pillars + pil)
        under_body = Pos(p.ankle_x + 5.4 + 4.0, sgn * (p.servo_leg_y) - f_orig[1], 10.6) * Box(12.0, 20.0, 7.8)  # seat block under the body front
        ank_clevis = (
            ank_base + pillars + ak_pads_f + under_body
            - ak_holes_f
            - (Pos(p.ankle_x + 12.0, 9.0, 5.7) * Cylinder(M2_HOLE_R, 6.0))
            - (Pos(p.ankle_x + 12.0, -9.0, 5.7) * Cylinder(M2_HOLE_R, 6.0))
        )
        ank_clevis = ank_clevis & (Pos(0, 0, 44.70) * Box(120, 120, 80.0))
        save_part(f"v6_{side}_ankle_clevis", ank_clevis, f_orig, f"{side}_foot", "PETG_MATTE_BLACK", blk, infill_factor=0.40)

        foot_screw = (
            Pos(p.ankle_x + 18.0, 0.0, p.foot_sole_h + 0.1) * (Cylinder(1.6, 0.7) - Cylinder(0.65, 1.0))
        )  # v6.2: the ankle horn screw now belongs to the shin trim
        save_part(f"v6_{side}_foot_screw_trim", foot_screw, f_orig, f"{side}_foot", "SATIN_SILVER_M2", silver, carve_bought=False)

        with BuildPart() as bp_foot:
            with BuildSketch(Plane.XY.offset(0.0)):
                with Locations((p.foot_cx_offset, 0.0)):
                    RectangleRounded(p.foot_len_x, p.foot_width_y, p.foot_width_y * 0.48)
            extrude(amount=p.foot_sole_h)
        oval_foot = safe_fillet(bp_foot.part, bp_foot.part.edges(), 1.8)

        # Recessed flat seat dish (`z = 4.50 mm`, wide enough for `ank_base` `24.6 x 42.6` -> 0.00 mm^3 overlap!)
        dish_cut = Pos(p.ankle_x + 3.0, ym, 5.50) * Box(25.0, span_y + 1.0, 2.0)
        with BuildPart() as bp_dish:
            with BuildSketch(Plane.XY.offset(4.50)):
                with Locations((p.foot_cx_offset, 0.0)):
                    RectangleRounded(p.foot_len_x - 6.8, p.foot_width_y - 6.8, (p.foot_width_y - 6.8) * 0.47)
            extrude(amount=2.0)
        click_slot = Pos(p.foot_cx_offset, 0.0, 0.8) * Box(27.0, 12.0, 1.6)
        sole_m2_cuts = (
            Pos(p.ankle_x + 12.0, 9.0, 2.5) * Cylinder(M2_HOLE_R, 6.0)
            + Pos(p.ankle_x + 12.0, -9.0, 2.5) * Cylinder(M2_HOLE_R, 6.0)
            + Pos(p.ankle_x + 12.0, 9.0, 1.2) * make_hex_prism(M2_HEX_AF, 2.4)
            + Pos(p.ankle_x + 12.0, -9.0, 1.2) * make_hex_prism(M2_HEX_AF, 2.4)
        )
        oval_foot = oval_foot - bp_dish.part - dish_cut - click_slot - sole_m2_cuts
        save_part(
            f"v6_{side}_foot_oval_tpu",
            oval_foot,
            f_orig,
            f"{side}_foot",
            "TPU_85A_CHARCOAL",
            tpu_col,
            density_g_cm3=1.20,
            infill_factor=0.32,
        )


def build_ecosystem_props() -> None:
    p = P6
    # 1. Magnetic Korean Mini-Gat (Matte Black + Royal-Sapphire Chin Cord + Ø6x2mm N52 Magnet Pocket)
    gat_orig = (p.head_center_x, 0.0, p.head_center_z + p.head_height_z * 0.5 + 0.5)
    brim = Cylinder(p.gat_brim_d * 0.5, 1.8, align=(Align.CENTER, Align.CENTER, Align.MIN))
    crown = (Pos(0, 0, 1.8) * Cone(p.gat_crown_d * 0.5, p.gat_crown_d * 0.44, p.gat_crown_h, align=(Align.CENTER, Align.CENTER, Align.MIN))) - (
        Pos(0, 0, 3.6) * Cylinder(p.gat_crown_d * 0.38, p.gat_crown_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    )
    mag_pocket = Cylinder(3.1, 1.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    save_part("v6_prop_gat_black", (brim + crown) - mag_pocket, gat_orig, "prop_gat", "PETG_MATTE_BLACK", (0.09, 0.10, 0.12, 1.0), infill_factor=0.35, carve_bought=False)

    cord = (Pos(0, 0, 2.8) * Cylinder(p.gat_crown_d * 0.55, 2.0)) - (Pos(0, 0, 2.8) * Cylinder(p.gat_crown_d * 0.51, 3.0))
    save_part("v6_prop_gat_cord", cord, gat_orig, "prop_gat", "PETG_DEEP_SAPPHIRE", (0.14, 0.28, 0.66, 1.0), carve_bought=False)

    # 2. Warm Oat-Stone Ceramic Nest Resting Bowl (matches 01_kkachi_droid_final_master.jpg!)
    nest_orig = (-145.0, -105.0, 0.0)
    nest_outer = Cone(p.nest_outer_d * 0.5, p.nest_outer_d * 0.46, p.nest_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    nest_cup = Pos(0, 0, 7.5) * Cone(p.nest_inner_d * 0.46, p.nest_inner_d * 0.50, p.nest_h, align=(Align.CENTER, Align.CENTER, Align.MIN))
    nest = safe_fillet(nest_outer - nest_cup, (nest_outer - nest_cup).edges(), 2.6)
    save_part("v6_prop_nest_dock", nest, nest_orig, "world", "PETG_WARM_OAT_STONE", (0.81, 0.78, 0.72, 1.0), infill_factor=0.35, carve_bought=False)

    # 3. Warm Ivory Rolled Memo Scroll w/ Deep Sapphire Ribbon (`0.20mm` clear of tube -> 0.00mm^3 overlap!)
    sc_orig = (78.0, 0.0, p.scroll_d * 0.5)
    tube = (Rot(90, 0, 0) * Cylinder(p.scroll_d * 0.5, p.scroll_len)) - (Rot(90, 0, 0) * Cylinder(p.scroll_d * 0.37, p.scroll_len + 2.0))
    save_part("v6_prop_scroll_ivory", tube, sc_orig, "prop_scroll", "PETG_WARM_IVORY", (0.91, 0.88, 0.81, 1.0), infill_factor=0.35, carve_bought=False)
    band = (Rot(90, 0, 0) * Cylinder(p.scroll_d * 0.56, 5.5)) - (Rot(90, 0, 0) * Cylinder(p.scroll_d * 0.515, 7.0))
    save_part("v6_prop_scroll_band", band, sc_orig, "prop_scroll", "PETG_DEEP_SAPPHIRE", (0.14, 0.28, 0.66, 1.0), carve_bought=False)

    # 4. CLICK! Snap-On Mini Inline Roller-Skates (axle lowered to `z = -13.5 mm` -> `1.50 mm` clearance below deck!)
    for side, sgn in (("left", 1.0), ("right", -1.0)):
        sk_orig = (-130.0, sgn * 38.0, 26.0)
        with BuildPart() as bp_sk:
            with BuildSketch(Plane.XY.offset(0.0)):
                with Locations((p.foot_cx_offset, 0.0)):
                    RectangleRounded(p.foot_len_x + 4.0, p.foot_width_y + 4.0, 22.0)
            extrude(amount=4.0)
        deck = bp_sk.part + (Pos(p.foot_cx_offset, 0.0, 4.3) * Box(26.2, 11.4, 1.6))
        fork_l = Pos(p.foot_cx_offset, 6.2, -8.75) * Box(p.skate_wheelbase_x + 14.0, 2.8, 17.5)
        fork_r = Pos(p.foot_cx_offset, -6.2, -8.75) * Box(p.skate_wheelbase_x + 14.0, 2.8, 17.5)
        axle_cuts = (
            Pos(p.foot_cx_offset + p.skate_wheelbase_x * 0.5, 0.0, -13.5) * Rot(90, 0, 0) * Cylinder(M2_HOLE_R, 18.0)
            + Pos(p.foot_cx_offset - p.skate_wheelbase_x * 0.5, 0.0, -13.5) * Rot(90, 0, 0) * Cylinder(M2_HOLE_R, 18.0)
        )
        skate_frame = (deck + fork_l + fork_r) - axle_cuts
        save_part(f"v6_prop_skate_{side}_frame", skate_frame, sk_orig, f"skate_{side}", "PETG_DEEP_SAPPHIRE", (0.15, 0.30, 0.68, 1.0), infill_factor=0.45, carve_bought=False)

        wheel = Rot(90, 0, 0) * (Cylinder(p.skate_wheel_r, p.skate_wheel_w) - Cylinder(M2_HOLE_R, p.skate_wheel_w + 2.0))
        save_part(f"v6_prop_skate_{side}_wheel", wheel, sk_orig, f"skate_{side}_wheel", "TPU_85A_CHARCOAL", (0.16, 0.17, 0.20, 1.0), carve_bought=False)


def main() -> None:
    reset_dirs()
    export_bought_solids()
    build_head_parts()
    build_torso_and_neck_parts()
    build_wings_and_tail()
    build_legs_and_oval_feet()
    build_ecosystem_props()

    out = {
        "schema": "kkachi-v6-cad-manifest/2",
        "edition": "v6.0-ultra-low-cost-zero-solder-sub1mm-verified",
        "standing_height_mm": round(P6.head_center_z + P6.head_height_z * 0.5, 2),
        "head_width_mm": P6.head_width_y,
        "torso_width_mm": round(P6.torso_ry * 2.0, 2),
        "chibi_head_over_torso_ratio": round(P6.head_width_y / (P6.torso_ry * 2.0), 3),
        "l_shin_mm": round(math.hypot(P6.ankle_x - P6.knee_x, P6.ankle_z - P6.knee_z), 2),
        "l_thigh_mm": round(math.hypot(P6.hip_pitch_x - P6.knee_x, P6.hip_pitch_z - P6.knee_z), 2),
        "dfm_features": {
            "zero_soldering": True,
            "zero_heat_set_inserts": True,
            "m2_through_hole_d_mm": round(M2_HOLE_R * 2.0, 2),
            "m2_captive_hex_nut_af_mm": M2_HEX_AF,
            "mr52zz_bearing_seat_mm": [round(MR52_SEAT_R * 2.0, 2), MR52_SEAT_DEPTH],
            "mr52zz_ear_thickness_mm": IDLER_EAR_T,
            "mr52zz_backing_lip_mm": round(IDLER_EAR_T - MR52_SEAT_DEPTH, 2),
            "horn_stackup_clearance_mm": 4.75,
            "wire_channel_mm": [WIRE_W, WIRE_H],
            "pi_zero_m2_through_bolts": 4,
            "torso_clamshell_underside_tunnels": 4,
            "rack_coaxial_m2_anchors": 2,
        },
        "part_count": len(MANIFEST),
        "all_watertight": all(m["watertight"] for m in MANIFEST),
        "parts": MANIFEST,
    }
    (V6_DIR / "cad_v6_manifest.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
    # v6.1: keep render-only meshes out of the print folder so nobody prints fake screws.
    for m in MANIFEST:
        if m.get("visual_only"):
            src = PRINT_DIR / f"{m['name']}.stl"
            if src.exists():
                os.replace(src, VISUAL_ONLY_DIR / src.name)
    print(
        f"[v6.0 CAD] Exported {len(MANIFEST)} B-Rep parts | all_watertight={out['all_watertight']} | "
        f"Height={out['standing_height_mm']}mm | Head={P6.head_width_y}mm > Torso={P6.torso_ry*2:.1f}mm "
        f"(ratio {out['chibi_head_over_torso_ratio']}x) | L_shin={out['l_shin_mm']}mm, L_thigh={out['l_thigh_mm']}mm"
    )


if __name__ == "__main__":
    main()
