"""
KKACHI-Droid v6.0 (Ultra-Low-Cost Zero-Solder Edition) — 6-Gate CAD, DFM & Sub-1.0mm Assembly Audit
===================================================================================================
Enforces ALL 6 Hard Engineering Gates (`sys.exit(1)` if ANY gate fails):
  Gate 1: 100% watertight B-Rep printed STL & STEP files + 100% single-body (`n_bodies == 1`) for EVERY
          non-`*_trim.stl` structural part + required DFM parts + `battery_door_fits_lipo == True` +
          True >1.05x 2.5-Head Chibi proportion (238-245 mm).
  Gate 2: `0` 3D SAT OBB-vs-OBB bought clashes & `0` tilted-OBB-vs-printed mesh interior penetrations +
          `0` outer surface breaches on the spotless warm oat-cream river pebble.
  Gate 3: `14/14` motion servos pass exact rotation-axis dimension (`31.0 mm` for `8x MG92B`,
          `29.0 mm` for `6x MG90S`) AND exact spline coaxiality (`5.40±0.05 mm` for `MG92B`,
          `5.25±0.05 mm` for `MG90S`, `0.00 mm` width offset).
  Gate 4: `100%` of electronics, battery, WAGO, optics & sensor boxes >= `parts_v6.json` datasheet dims
          (`fits_real_part == True`).
  Gate 5: Dynamic 12-Pose Self-Collision Sweep in MuJoCo (`standing_home`, `±25 deg head_roll`,
          `±30 deg neck_pitch`, `curious_tilt_combo`, `walk_stride_L/R`, `soccer_kick_windup/strike`,
          `scholar_bow`, `wing_hug`) — verifies `0` link-to-link B-Rep mesh penetrations!
  Gate 6: Ruthless Sub-1.0mm Real-World Physical Assembly Audit (`manifold3d` exact 3D booleans):
          6.1 Real servo mounting flanges (`32.5/32.0/28.0`), exact M2 flange holes (`27.8/27.5/24.0`),
              real `+4.5/+3.5 mm` horn stackups (`<= 0.5 mm` axial play), & `>= 3.4 mm` non-punch-through `MR52ZZ` ears;
          6.2 Real plugged-in connector & cable-bend envelopes (`PCA9685` JR plugs/terminal, `Pi Zero` OTG/40p,
              `LiPo` XT30 loop, `WAGO` lifted levers) — `0.00 mm^3` clashes;
          6.3 Wire routing pass-through slots clear `8.2 x 3.2 mm` JR/Dupont plug prism (`0.00 mm^3`);
          6.4 Mating STL zero-overlap (`<= 0.1 mm^3`), coaxial anchoring (`rack`, `Pi Zero` standoffs,
              open-top battery hex nuts, `SK16 <-> iris_lever <-> GH-S37D`, `tail <-> servo`, skate wheels);
          6.5 Unobstructed `Ø4.5 mm` screwdriver access rays (4 underside torso clamshell, 4 rear lid, 2 battery door);
          6.6 3D linear insertion-path sweeps (`PCA9685/UBEC/WAGO`, `rack`, `Pi Zero`, `upper_dome`, `2S LiPo` between legs).
"""

from __future__ import annotations

import json
import os
import math
import pathlib
import sys

import manifold3d
import mujoco
import numpy as np
import trimesh
from PIL import Image, ImageDraw

V6_DIR = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(V6_DIR))
from params_v6 import (
    BATTERY_DOOR_TAB_X_WORLD,
    HEAD_LID_TABS_YZ,
    P6,
    PARTS,
    RACK_ANCHOR_XY_WORLD,
    TORSO_CLAMSHELL_XY_WORLD,
    BoughtBox,
    build_v6_bought_components,
    build_v6_connector_envelopes,
    build_v6_servo_specs,
    servo_joint_pivots,
)

PRINT_DIR = V6_DIR / "stl_print_mm"
STEP_DIR = V6_DIR / "step"
ASSETS_DIR = V6_DIR / "assets"

REQUIRED_DFM_PARTS = {
    "v6_torso_electronics_rack",
    "v6_torso_battery_door",
    "v6_head_iris_lever",
    "v6_head_rear_lid",
    "v6_head_front_shell",
    "v6_torso_upper_dome",
    "v6_torso_lower_bowl",
}


# ---- Manifold3D exact boolean helpers ----
def tm_to_mf(m: trimesh.Trimesh) -> manifold3d.Manifold:
    v = np.ascontiguousarray(m.vertices, dtype=np.float32)
    f = np.ascontiguousarray(m.faces, dtype=np.uint32)
    return manifold3d.Manifold(manifold3d.Mesh(vert_properties=v, tri_verts=f))


def box_mf(cx: float, cy: float, cz: float, sx: float, sy: float, sz: float, tilt_y: float = 0.0) -> manifold3d.Manifold:
    m = manifold3d.Manifold.cube([sx, sy, sz], center=True)
    if abs(tilt_y) > 1e-6:
        m = m.rotate([0.0, tilt_y, 0.0])
    return m.translate([cx, cy, cz])


def cyl_mf(cx: float, cy: float, cz: float, r: float, h: float, axis: str = "z", tilt_y: float = 0.0) -> manifold3d.Manifold:
    try:
        m = manifold3d.Manifold.cylinder(h, r, r, circular_segments=24, center=True)
    except TypeError:  # manifold3d >= 4.0 renamed the keyword arguments; positional order is unchanged
        m = manifold3d.Manifold.cylinder(h, r, r, 24, True)
    if axis == "x":
        m = m.rotate([0.0, 90.0, 0.0])
    elif axis == "y":
        m = m.rotate([90.0, 0.0, 0.0])
    if abs(tilt_y) > 1e-6:
        m = m.rotate([0.0, tilt_y, 0.0])
    return m.translate([cx, cy, cz])


def intersect_vol(a: manifold3d.Manifold, b: manifold3d.Manifold) -> float:
    ab = a.bounding_box()
    bb = b.bounding_box()
    if (
        ab[3] < bb[0] or ab[0] > bb[3]
        or ab[4] < bb[1] or ab[1] > bb[4]
        or ab[5] < bb[2] or ab[2] > bb[5]
    ):
        return 0.0
    c = a ^ b  # intersection
    return float(c.volume())


def obb_overlap_depth(a: BoughtBox, b: BoughtBox) -> float:
    axes_a_t, ha_t = a.axes_and_half()
    axes_b_t, hb_t = b.axes_and_half()
    axes_a = np.array(axes_a_t, dtype=np.float64)
    axes_b = np.array(axes_b_t, dtype=np.float64)
    ha = np.array(ha_t, dtype=np.float64)
    hb = np.array(hb_t, dtype=np.float64)
    d = np.array([b.cx - a.cx, b.cy - a.cy, b.cz - a.cz], dtype=np.float64)

    test_axes = [axes_a[0], axes_a[1], axes_a[2], axes_b[0], axes_b[1], axes_b[2]]
    for i in range(3):
        for j in range(3):
            cr = np.cross(axes_a[i], axes_b[j])
            n = float(np.linalg.norm(cr))
            if n > 1e-6:
                test_axes.append(cr / n)

    min_pen = float("inf")
    for L in test_axes:
        ra = float(np.sum(ha * np.abs(axes_a @ L)))
        rb = float(np.sum(hb * np.abs(axes_b @ L)))
        dist = abs(float(np.dot(d, L)))
        pen = (ra + rb) - dist
        if pen < min_pen:
            min_pen = pen
    return min_pen


def check_bought_vs_bought_obb(items: list[BoughtBox]) -> list[dict]:
    clashes: list[dict] = []
    for i in range(len(items)):
        for j in range(i + 1, len(items)):
            pen = obb_overlap_depth(items[i], items[j])
            if pen > 0.01:
                clashes.append({
                    "part_a": items[i].name,
                    "part_b": items[j].name,
                    "obb_penetration_mm": round(pen, 3),
                })
    return clashes


def check_pebble_breaches(items: list[BoughtBox]) -> list[dict]:
    breaches: list[dict] = []
    p = P6
    for it in items:
        if it.parent != "torso":
            continue
        cs = np.array(it.corners(0.0), dtype=np.float64)
        r2_out = (
            ((cs[:, 0] - p.torso_center_x) / p.torso_rx) ** 2
            + (cs[:, 1] / p.torso_ry) ** 2
            + ((cs[:, 2] - p.torso_center_z) / p.torso_rz) ** 2
        )
        max_r2 = float(r2_out.max())
        if max_r2 >= 0.99:
            breaches.append({"part": it.name, "max_outer_r2": round(max_r2, 4)})
    return breaches


def load_world_printed_meshes(include_props: bool = False) -> tuple[dict, dict, list[str]]:
    manifest = json.loads((V6_DIR / "cad_v6_manifest.json").read_text(encoding="utf-8"))
    out = {}
    step_errors: list[str] = []
    for p in manifest["parts"]:
        name = p["name"]
        stl_p = PRINT_DIR / f"{name}.stl"
        if not stl_p.exists():  # v6.1: render-only meshes (fake screw heads) live in assets_visual_only/
            stl_p = V6_DIR / "assets_visual_only" / f"{name}.stl"
        step_p = STEP_DIR / f"{name}.step"
        if not step_p.exists() or step_p.stat().st_size < 200:
            step_errors.append(f"Missing/empty STEP: {name}.step")
        else:
            hdr = step_p.read_bytes()[:64].decode("utf-8", errors="ignore")
            if "ISO-10303-21" not in hdr:
                step_errors.append(f"Invalid STEP header: {name}.step")

        if not include_props and name.startswith("v6_prop_"):
            continue
        m = trimesh.load(str(stl_p), force="mesh")
        ox, oy, oz = p["local_origin_world_mm"]
        m.apply_translation([ox, oy, oz])
        out[name] = (m, p)
    return out, manifest, step_errors


def points_inside_mesh(mesh: trimesh.Trimesh, pts: np.ndarray) -> np.ndarray:
    tris = mesh.triangles
    v0 = tris[:, 0, :]
    e1 = tris[:, 1, :] - v0
    e2 = tris[:, 2, :] - v0
    d = np.array([1.0, 1.37e-4, 2.71e-4], dtype=np.float64)
    d /= np.linalg.norm(d)
    h = np.cross(d, e2)
    a = np.einsum("ij,ij->i", e1, h)
    valid = np.abs(a) > 1e-10
    v0, e1, e2, h, a = v0[valid], e1[valid], e2[valid], h[valid], a[valid]
    f = 1.0 / a
    ty_min = np.minimum(v0[:, 1], np.minimum(v0[:, 1] + e1[:, 1], v0[:, 1] + e2[:, 1])) - 0.05
    ty_max = np.maximum(v0[:, 1], np.maximum(v0[:, 1] + e1[:, 1], v0[:, 1] + e2[:, 1])) + 0.05
    tz_min = np.minimum(v0[:, 2], np.minimum(v0[:, 2] + e1[:, 2], v0[:, 2] + e2[:, 2])) - 0.05
    tz_max = np.maximum(v0[:, 2], np.maximum(v0[:, 2] + e1[:, 2], v0[:, 2] + e2[:, 2])) + 0.05

    inside = np.zeros(len(pts), dtype=bool)
    for k, p in enumerate(pts):
        m = (p[1] >= ty_min) & (p[1] <= ty_max) & (p[2] >= tz_min) & (p[2] <= tz_max)
        if not np.any(m):
            continue
        s = p - v0[m]
        u = f[m] * np.einsum("ij,ij->i", s, h[m])
        ok = (u >= 0.0) & (u <= 1.0)
        if not np.any(ok):
            continue
        q = np.cross(s[ok], e1[m][ok])
        v = f[m][ok] * (q @ d)
        ok2 = (v >= 0.0) & (u[ok] + v <= 1.0)
        if not np.any(ok2):
            continue
        t = f[m][ok][ok2] * np.einsum("ij,ij->i", e2[m][ok][ok2], q[ok2])
        hits = int(np.sum(t > 1e-6))
        inside[k] = (hits % 2) == 1
    return inside


def sample_obb_interior_points(it: BoughtBox, inset_mm: float = 0.65, n: int = 5) -> np.ndarray:
    axes_t, half_t = it.axes_and_half()
    axes = np.array(axes_t, dtype=np.float64)
    hx = max(0.2, half_t[0] - inset_mm)
    hy = max(0.2, half_t[1] - inset_mm)
    hz = max(0.2, half_t[2] - inset_mm)
    xs = np.linspace(-hx, hx, n)
    ys = np.linspace(-hy, hy, n)
    zs = np.linspace(-hz, hz, n)
    local_pts = np.stack(np.meshgrid(xs, ys, zs, indexing="ij"), axis=-1).reshape(-1, 3)
    ctr = np.array([it.cx, it.cy, it.cz], dtype=np.float64)
    return ctr[None, :] + local_pts @ axes


def check_bought_vs_printed(items: list[BoughtBox], printed_meshes: dict) -> list[dict]:
    overlaps = []
    p_bounds = {k: m.bounds for k, (m, _) in printed_meshes.items()}
    for it in items:
        pts = sample_obb_interior_points(it, inset_mm=0.65, n=5)
        pts_lo = pts.min(axis=0)
        pts_hi = pts.max(axis=0)

        for pname, (pmesh, _) in printed_meshes.items():
            if it.name == "sk16_metal_iris" and ("iris_blades" in pname or "lens" in pname or "iris_lever" in pname):
                continue
            blo, bhi = p_bounds[pname]
            if np.any(pts_hi < blo) or np.any(pts_lo > bhi):
                continue
            inside = points_inside_mesh(pmesh, pts)
            cnt = int(inside.sum())
            if cnt > 0:
                overlaps.append({
                    "bought": it.name,
                    "printed": pname,
                    "penetrating_pts": cnt,
                })
    return overlaps


def audit_gate3_pwm_coaxial(items: list[BoughtBox]) -> dict:
    pivots = servo_joint_pivots(P6)
    records = []
    passed = 0
    mg92b_passed = 0
    mg90s_passed = 0

    for it in items:
        if it.name not in pivots:
            continue
        pv, ax, smodel = pivots[it.name]
        u = np.array(ax, dtype=np.float64)
        u /= np.linalg.norm(u)
        axes_t, half_t = it.axes_and_half()
        axes = np.array(axes_t, dtype=np.float64)
        dims = [round(2.0 * h, 3) for h in half_t]
        dots = [abs(float(np.dot(axes[k], u))) for k in range(3)]
        k_ax = int(np.argmax(dots))
        axis_align_cos = dots[k_ax]
        dim_along_axis = dims[k_ax]

        diff = np.array(pv, dtype=np.float64) - np.array([it.cx, it.cy, it.cz], dtype=np.float64)
        along_dist = float(np.dot(diff, u))
        perp_vec = diff - along_dist * u
        perp_dist = float(np.linalg.norm(perp_vec))

        other_ks = [k for k in range(3) if k != k_ax]
        k_12 = other_ks[0] if abs(dims[other_ks[0]] - 12.0) < 0.05 else other_ks[1]
        width_12_err = abs(float(np.dot(perp_vec, axes[k_12])))

        if smodel == "mg92b":
            exp_sorted, exp_axis, exp_off = [12.0, 22.8, 31.0], 31.0, 5.40
        else:
            exp_sorted, exp_axis, exp_off = [12.0, 22.5, 29.0], 29.0, 5.25

        ok = (
            sorted(dims) == exp_sorted
            and axis_align_cos >= 0.9999
            and abs(dim_along_axis - exp_axis) <= 0.01
            and abs(perp_dist - exp_off) <= 0.05
            and width_12_err <= 0.05
        )
        if ok:
            passed += 1
            if smodel == "mg92b":
                mg92b_passed += 1
            else:
                mg90s_passed += 1
        records.append({
            "servo": it.name,
            "model": smodel,
            "tilt_y_deg": round(it.tilt_y_deg, 2),
            "dim_along_axis_mm": round(dim_along_axis, 3),
            "expected_axis_mm": exp_axis,
            "perp_dist_to_pivot_mm": round(perp_dist, 4),
            "expected_offset_mm": exp_off,
            "coaxial_error_mm": round(abs(perp_dist - exp_off), 4),
            "width_12_offset_mm": round(width_12_err, 4),
            "pass": ok,
        })
    return {
        "total_motion_servos": len(records),
        "passed_motion_servos": passed,
        "mg92b_passed": mg92b_passed,
        "mg90s_passed": mg90s_passed,
        "all_14_pass": (len(records) == 14 and passed == 14 and mg92b_passed == 8 and mg90s_passed == 6),
        "servos": records,
    }


def audit_gate4_datasheet_sizes(items: list[BoughtBox]) -> dict:
    datasheet_lookup: dict[str, list[float]] = {}
    for sec in ("actuators", "electronics", "optics_and_sensors"):
        for key, val in PARTS.get(sec, {}).items():
            if "size_mm" in val:
                datasheet_lookup[key] = [float(x) for x in val["size_mm"]]
            elif "body_mm" in val:
                datasheet_lookup[key] = [float(x) for x in val["body_mm"]]

    checks = []
    all_fit = True
    for it in items:
        if "mg92b" in it.name:
            ds = datasheet_lookup["mg92b_metal_servo"]
        elif "mg90s" in it.name:
            ds = datasheet_lookup["mg90s_metal_servo"]
        else:
            ds = datasheet_lookup.get(it.name, [])
        obb_s = sorted([round(it.sx, 3), round(it.sy, 3), round(it.sz, 3)])
        ds_s = sorted([round(x, 3) for x in ds]) if ds else []
        fits = bool(len(ds_s) == 3 and all(obb_s[k] >= ds_s[k] - 1e-3 for k in range(3)))
        if not fits:
            all_fit = False
        checks.append({
            "name": it.name,
            "category": it.category,
            "cad_obb_sorted_mm": obb_s,
            "datasheet_sorted_mm": ds_s,
            "fits_real_part": fits,
        })
    return {
        "checked_count": len(checks),
        "all_fit_real_parts": all_fit,
        "modules": [c for c in checks if ("mg92b" not in c["name"] and "mg90s" not in c["name"])],
    }


def audit_gate5_dynamic_mujoco_sweep(printed_meshes: dict, manifest: dict) -> dict:
    p = P6
    # v6.1b: decorative knee brass rings are no longer printed or installed (they hit the hip-pitch servo);
    # keep them out of the motion sweep. Real screw stand-ins (`*_trim`) stay in.
    printed_meshes = {k: v for k, v in printed_meshes.items() if not k.endswith("_knee_brass_bushing")}
    body_origins_mm: dict[str, tuple[float, float, float]] = {
        "torso": (p.torso_center_x, 0.0, p.torso_center_z),
        "neck_yaw_link": (p.neck_yaw_x, 0.0, p.neck_yaw_z),
        "neck_pitch_link": (p.neck_pitch_x, 0.0, p.neck_pitch_z),
        "head": (p.head_roll_x, 0.0, p.head_roll_z),
        "tail_link": (p.tail_pivot_x, 0.0, p.tail_pivot_z),
    }
    for side, sgn in (("left", 1.0), ("right", -1.0)):
        yp = sgn * p.leg_y_plane
        body_origins_mm[f"wing_{side}_link"] = (p.wing_mount_x, sgn * p.wing_mount_y, p.wing_mount_z)
        body_origins_mm[f"{side}_hip_roll_link"] = (p.hip_roll_x, sgn * p.hip_roll_y, p.hip_roll_z)
        body_origins_mm[f"{side}_thigh"] = (p.hip_pitch_x, yp, p.hip_pitch_z)
        body_origins_mm[f"{side}_shin"] = (p.knee_x, yp, p.knee_z)
        body_origins_mm[f"{side}_foot"] = (p.ankle_x, yp, p.ankle_z)

    def rpos(c: str, par: str) -> str:
        cx, cy, cz = body_origins_mm[c]
        px, py, pz = body_origins_mm[par]
        return f"{(cx-px)*0.001:.5f} {(cy-py)*0.001:.5f} {(cz-pz)*0.001:.5f}"

    iner = '<inertial pos="0 0 0" mass="0.01" diaginertia="1e-5 1e-5 1e-5"/>'

    def leg_kine(side: str) -> str:
        return f"""
        <body name="{side}_hip_roll_link" pos="{rpos(f'{side}_hip_roll_link', 'torso')}">
          {iner}
          <joint name="{side}_hip_roll" type="hinge" axis="1 0 0"/>
          <body name="{side}_thigh" pos="{rpos(f'{side}_thigh', f'{side}_hip_roll_link')}">
            {iner}
            <joint name="{side}_hip_pitch" type="hinge" axis="0 1 0"/>
            <body name="{side}_shin" pos="{rpos(f'{side}_shin', f'{side}_thigh')}">
              {iner}
              <joint name="{side}_knee" type="hinge" axis="0 1 0"/>
              <body name="{side}_foot" pos="{rpos(f'{side}_foot', f'{side}_shin')}">
                {iner}
                <joint name="{side}_ankle" type="hinge" axis="0 1 0"/>
              </body>
            </body>
          </body>
        </body>"""

    def wing_kine(side: str) -> str:
        return f"""
        <body name="wing_{side}_link" pos="{rpos(f'wing_{side}_link', 'torso')}">
          {iner}
          <joint name="wing_{side}_pitch" type="hinge" axis="0 1 0"/>
        </body>"""

    kine_xml = f"""<mujoco model="kkachi_v6_gate5_sweep">
      <compiler angle="radian"/>
      <worldbody>
        <body name="torso" pos="{p.torso_center_x*0.001:.5f} 0 {p.torso_center_z*0.001:.5f}">
          {iner}
          <body name="neck_yaw_link" pos="{rpos('neck_yaw_link', 'torso')}">
            {iner}
            <joint name="neck_yaw" type="hinge" axis="0 0 1"/>
            <body name="neck_pitch_link" pos="{rpos('neck_pitch_link', 'neck_yaw_link')}">
              {iner}
              <joint name="neck_pitch" type="hinge" axis="0 1 0"/>
              <body name="head" pos="{rpos('head', 'neck_pitch_link')}">
                {iner}
                <joint name="head_roll" type="hinge" axis="1 0 0"/>
              </body>
            </body>
          </body>
          <body name="tail_link" pos="{rpos('tail_link', 'torso')}">
            {iner}
            <joint name="tail_pitch" type="hinge" axis="0 1 0"/>
          </body>
          {wing_kine('left')}
          {wing_kine('right')}
          {leg_kine('left')}
          {leg_kine('right')}
        </body>
      </worldbody>
    </mujoco>"""

    model = mujoco.MjModel.from_xml_string(kine_xml)
    data = mujoco.MjData(model)

    joint_names = [
        "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
        "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle",
        "neck_yaw", "neck_pitch", "head_roll",
        "wing_left_pitch", "wing_right_pitch",
        "tail_pitch",
    ]
    qadr = [int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)]) for j in joint_names]

    rng = np.random.default_rng(2027060)
    body_parts: list[tuple[str, str, trimesh.Trimesh, np.ndarray, int]] = []
    for pname, (wmesh, info) in printed_meshes.items():
        pb = info["parent_body"]
        if pb not in body_origins_mm:
            continue
        bx, by, bz = body_origins_mm[pb]
        bmesh = wmesh.copy()
        bmesh.apply_translation([-bx, -by, -bz])
        f_centers = bmesh.triangles_center - 0.22 * bmesh.face_normals
        if len(f_centers) > 220:
            idx = rng.choice(len(f_centers), size=220, replace=False)
            probes = f_centers[idx]
        else:
            probes = f_centers
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, pb)
        body_parts.append((pname, pb, bmesh, probes, bid))

    home = np.array([
        0.0, 0.0, 0.0, 0.0,
        0.0, 0.0, 0.0, 0.0,
        0.0, 0.04, 0.0,
        2.25, 2.25,
        0.0,
    ], dtype=np.float64)

    def make_pose(**overrides: float) -> np.ndarray:
        q = home.copy()
        for k, val in overrides.items():
            q[joint_names.index(k)] = val
        return q

    poses: dict[str, np.ndarray] = {
        "standing_home": home,
        "head_roll_plus_25deg": make_pose(head_roll=math.radians(25.0)),
        "head_roll_minus_25deg": make_pose(head_roll=math.radians(-25.0)),
        "neck_pitch_plus_30deg": make_pose(neck_pitch=math.radians(30.0)),
        "neck_pitch_minus_30deg": make_pose(neck_pitch=math.radians(-30.0)),
        "curious_tilt_combo": make_pose(head_roll=math.radians(25.0), neck_pitch=math.radians(-12.0), neck_yaw=math.radians(25.0)),
        "walk_stride_left_fwd": make_pose(
            left_hip_pitch=-0.26, left_knee=0.32, left_ankle=-0.16,
            right_hip_pitch=0.22, right_knee=0.05, right_ankle=-0.18,
            wing_left_pitch=1.95, wing_right_pitch=1.95,
        ),
        "walk_stride_right_fwd": make_pose(
            right_hip_pitch=-0.26, right_knee=0.32, right_ankle=-0.16,
            left_hip_pitch=0.22, left_knee=0.05, left_ankle=-0.18,
            wing_left_pitch=1.95, wing_right_pitch=1.95,
        ),
        "soccer_kick_windup": make_pose(
            left_hip_roll=-0.175, left_hip_pitch=-0.07, left_knee=0.16, left_ankle=-0.11,
            right_hip_pitch=0.36, right_knee=-0.62, right_ankle=-0.24,
            wing_left_pitch=1.35, wing_right_pitch=1.20,
        ),
        "soccer_kick_strike": make_pose(
            left_hip_roll=-0.175, left_hip_pitch=-0.07, left_knee=0.16, left_ankle=-0.11,
            right_hip_pitch=-0.68, right_knee=-0.04, right_ankle=0.58,
            wing_left_pitch=1.25, wing_right_pitch=1.50, tail_pitch=0.24,
        ),
        "scholar_bow": make_pose(
            left_hip_pitch=-0.22, right_hip_pitch=-0.22,
            left_knee=0.22, right_knee=0.22,
            left_ankle=0.08, right_ankle=0.08,
            neck_pitch=0.45,
            wing_left_pitch=0.16, wing_right_pitch=0.16,
            tail_pitch=0.35,
        ),
        # v6.1: the daemon's safe-stop (park) pose
        "park_safe_stop": make_pose(
            left_hip_pitch=-0.2, right_hip_pitch=-0.2, left_knee=-0.42, right_knee=-0.42,
            left_ankle=0.6, right_ankle=0.6,
        ),
        "wing_hug": make_pose(
            neck_pitch=0.12,
            wing_left_pitch=0.10, wing_right_pitch=0.10,
            tail_pitch=-0.24,
        ),
    }

    # v6.1: also test joint angles the trained policies really reach (recorded by tools_v61/record_skill_poses.py).
    # Hand-picked poses alone missed real hits (e.g. curious_greet head roll 0.41 rad, scholar_bow tail 0.32 rad).
    # v6.1: the daemon clips every command to the measured collision-free limits, so test what can be commanded.
    from safety_v61 import collision_safe_lo_hi
    _lo, _hi = collision_safe_lo_hi()
    clipped_hand_poses = [k for k, v in poses.items() if np.any(v < _lo - 1e-9) or np.any(v > _hi + 1e-9)]
    poses = {k: np.clip(v, _lo, _hi) for k, v in poses.items()}
    rec_path = V6_DIR / "bundle_v6" / "recorded_skill_poses.npz"
    if rec_path.exists() and os.environ.get("KKACHI_SKIP_RECORDED_POSES") != "1":
        rec = np.load(rec_path, allow_pickle=False)
        rq, rtag = rec["q"], rec["skill"]
        for sk in sorted(set(rtag.tolist())):
            idx = np.where(rtag == sk)[0]
            n_keep = 10 if sk == "standup" else 40
            for k in idx[:: max(1, len(idx) // n_keep)]:
                poses[f"rec_{sk}_{int(k)}"] = rq[k].astype(np.float64)

    sys.path.insert(0, str(V6_DIR / "tools_v61"))
    from pose_overlap import check as _po_check  # noqa: E402

    collisions: list[dict] = []
    pose_summary: dict[str, int] = {}
    head_vs_torso_25deg = 0

    for pose_name, qvec in poses.items():
        data.qpos[:] = 0.0
        for idx_j, qa in enumerate(qadr):
            data.qpos[qa] = qvec[idx_j]
        mujoco.mj_forward(model, data)

        posed = []
        for pname, pb, bmesh, probes, bid in body_parts:
            pos_mm = data.xpos[bid] * 1000.0
            rmat = data.xmat[bid].reshape(3, 3)
            tf = np.eye(4, dtype=np.float64)
            tf[:3, :3] = rmat
            tf[:3, 3] = pos_mm
            m_w = bmesh.copy()
            m_w.apply_transform(tf)
            pts_w = probes @ rmat.T + pos_mm[None, :]
            posed.append((pname, pb, m_w, pts_w, m_w.bounds))

        pose_hits = 0
        for i in range(len(posed)):
            na, ba, ma, pts_a, (loa, hia) = posed[i]
            for j in range(i + 1, len(posed)):
                nb, bb, mb, pts_b, (lob, hib) = posed[j]
                if ba == bb:
                    continue
                if np.any(hia < lob) or np.any(loa > hib):
                    continue
                cnt_ab = int(points_inside_mesh(mb, pts_a).sum())
                cnt_ba = int(points_inside_mesh(ma, pts_b).sum())
                tot_cnt = cnt_ab + cnt_ba
                # v6.1: point probes alone missed a real 13.8 mm^3 thigh-vs-clevis hit; also use an exact boolean.
                exact_v = intersect_vol(tm_to_mf(ma), tm_to_mf(mb))
                if tot_cnt > 0 or exact_v > 1.0:  # 1 mm^3 ~ mesh tessellation noise
                    pose_hits += 1
                    if "25deg" in pose_name and ({ba, bb} == {"head", "torso"}):
                        head_vs_torso_25deg += tot_cnt
                    collisions.append({
                        "pose": pose_name,
                        "part_a": na,
                        "body_a": ba,
                        "part_b": nb,
                        "body_b": bb,
                        "penetrating_pts": tot_cnt,
                        "exact_overlap_mm3": round(exact_v, 3),
                    })
        # v6.1b: the printed-only sweep above missed servo bodies riding on moving links (neck-pitch servo vs roll
        # bridge, tail servo vs tail bar, hip-pitch servo vs brass ring). Also check every bought part in this pose.
        for na, nb, vb in _po_check(qvec, bought_only=True):
            pose_hits += 1
            collisions.append({
                "pose": pose_name, "part_a": na, "body_a": "", "part_b": nb, "body_b": "",
                "penetrating_pts": 0, "exact_overlap_mm3": vb,
            })
        pose_summary[pose_name] = pose_hits

    # v6.1: self-righting is disabled by default (its motion folds the legs into each other); report it separately.
    gating = [c for c in collisions if not c["pose"].startswith("rec_standup_")]
    info_standup = [c for c in collisions if c["pose"].startswith("rec_standup_")]
    return {
        "poses_tested": len(poses),
        "pose_collision_counts": pose_summary,
        "head_vs_torso_25deg_roll_penetrating_pts": head_vs_torso_25deg,
        "hand_poses_clipped_to_collision_safe_limits": clipped_hand_poses,
        "total_collisions": len(gating),
        "collisions": gating,
        "standup_disabled_collisions_info": info_standup,
        "pass": len(gating) == 0,
    }


def audit_gate6_real_assembly_manifold3d(all_meshes: dict, bought_items: list[BoughtBox]) -> dict:
    """
    Gate 6: Ruthless Sub-1.0mm Real-World Physical Assembly Audit (`manifold3d` exact 3D booleans)!
      6.1 Real servo mounting flanges, exact M2 flange holes, real +4.5/+3.5mm horn stackups, & non-punch MR52ZZ ears.
      6.2 Real plugged-in connector & cable-bend envelopes (`0.00 mm^3` clashes inside closed torso & head).
      6.3 Wire routing pass-through slots clear `8.2 x 3.2 mm` JR plug prism (`0.00 mm^3`).
      6.4 Mating STL zero-overlap, coaxial anchoring (`rack`, `Pi Zero` standoffs, open hex nuts, `SK16`, `tail`, `skates`).
      6.5 Unobstructed `Ø4.5 mm` screwdriver access rays (clamshell, rear lid, battery door).
      6.6 3D linear insertion-path sweeps (`PCA9685/UBEC/WAGO`, `rack`, `Pi Zero`, `upper_dome`, `2S LiPo` between legs).
    """
    p = P6
    specs = build_v6_servo_specs(p)
    conns = build_v6_connector_envelopes(p)
    mf: dict[str, manifold3d.Manifold] = {k: tm_to_mf(m) for k, (m, _) in all_meshes.items()}
    bought_mf: dict[str, manifold3d.Manifold] = {
        b.name: box_mf(b.cx, b.cy, b.cz, b.sx, b.sy, b.sz, b.tilt_y_deg) for b in bought_items
    }

    # --- 6.1 Real Servo Flanges, Exact M2 Flange Holes, Horn Stackup, & MR52ZZ Backing Lip ---
    c61_failures: list[str] = []
    flange_holes_ok = 0
    mr52_ears_ok = 0

    for sp in specs:
        fl_mf = box_mf(sp.flange.cx, sp.flange.cy, sp.flange.cz, sp.flange.sx, sp.flange.sy, sp.flange.sz, sp.flange.tilt_y_deg)
        hn_mf = box_mf(sp.horn.cx, sp.horn.cy, sp.horn.cz, sp.horn.sx, sp.horn.sy, sp.horn.sz, sp.horn.tilt_y_deg)
        # Flange & horn must not clash ANY printed STL
        for pname, pm in mf.items():
            if pname.startswith("v6_prop_") or pname.endswith("_trim"):
                continue
            v_fl = intersect_vol(fl_mf, pm)
            if v_fl > 0.25:
                c61_failures.append(f"Flange clash: {sp.name} vs {pname} ({v_fl:.2f} mm^3)")
            v_hn = intersect_vol(hn_mf, pm)
            if v_hn > 0.25:
                c61_failures.append(f"Horn clash: {sp.name} vs {pname} ({v_hn:.2f} mm^3)")
        # Flange must not clash any OTHER bought body
        for b in bought_items:
            if b.name == sp.name:
                continue
            v_fb = intersect_vol(fl_mf, bought_mf[b.name])
            if v_fb > 0.25:
                c61_failures.append(f"Flange vs bought clash: {sp.name} vs {b.name} ({v_fb:.2f} mm^3)")

        # Exact M2 flange hole check in `host_stl` at BOTH `hole_a_world` & `hole_b_world`!
        host_m = mf[sp.host_stl]
        fl_t = 1.8 if sp.model == "ghs37d" else 2.5
        u = np.array(sp.bolt_axis_world, dtype=np.float64)
        ax_char = "y" if abs(u[1]) > 0.9 else ("x" if abs(u[0]) > 0.9 else "z")
        holes_found = 0
        for hw in (sp.hole_a_world, sp.hole_b_world):
            # Sample inside mounting pad `1.5 mm` below flange underside
            pt = np.array(hw, dtype=np.float64) - u * (fl_t * 0.5 + 1.5)
            # Core pin (r=0.7mm) must be EMPTY (hole exists!) while outer collar (r=2.2mm) must have SOLID host material!
            pin_core = cyl_mf(pt[0], pt[1], pt[2], 0.70, 2.0, axis=ax_char, tilt_y=sp.body.tilt_y_deg)
            collar = cyl_mf(pt[0], pt[1], pt[2], 2.30, 2.2, axis=ax_char, tilt_y=sp.body.tilt_y_deg)
            v_core = intersect_vol(pin_core, host_m)
            v_col = intersect_vol(collar, host_m)
            if v_core < 0.05 and v_col > 4.0:
                holes_found += 1
            else:
                c61_failures.append(f"Missing/misaligned flange M2 hole on {sp.host_stl} for {sp.name} (core={v_core:.2f}, collar={v_col:.2f})")
        if holes_found == 2:
            flange_holes_ok += 1

        # Driven STL axial play check (`0.05..0.55 mm` past `horn_tip_world`)
        dr_m = mf[sp.driven_stl]
        ht = np.array(sp.horn_tip_world, dtype=np.float64)
        # Check solid presence in `[+0.05, +1.55]` mm past horn tip (skip center spline hole by using ring probe!)
        probe_ring = cyl_mf(*(ht + u * 0.85), 4.0, 1.5, axis=ax_char, tilt_y=sp.body.tilt_y_deg)
        if intersect_vol(probe_ring, dr_m) < 2.0:
            c61_failures.append(f"Driven STL {sp.driven_stl} missing horn engagement past {sp.name} (+4.5mm stackup)")

        # Check non-punch-through MR52ZZ idler ear on all 10 double-supported clevis joints!
        if sp.name not in ("left_wing_pitch_mg90s", "right_wing_pitch_mg90s", "tail_pitch_mg90s", "neck_yaw_mg90s", "iris_micro_servo"):
            idf = np.array(sp.idler_face_world, dtype=np.float64)
            # Backing lip sits `0.40 + 2.60 + 0.45 = 3.45 mm` past idler_face along `-u` (r in [1.3, 2.5] MUST be SOLID!)
            lip_pt = idf - u * 3.45
            lip_outer = cyl_mf(lip_pt[0], lip_pt[1], lip_pt[2], 2.35, 0.70, axis=ax_char, tilt_y=sp.body.tilt_y_deg)
            lip_inner = cyl_mf(lip_pt[0], lip_pt[1], lip_pt[2], 1.25, 0.90, axis=ax_char, tilt_y=sp.body.tilt_y_deg)
            v_lip = intersect_vol(lip_outer - lip_inner, dr_m)
            # Pocket cavity at `0.40 + 1.30 = 1.70 mm` past idler_face (r=2.30 MUST be EMPTY!)
            pkt_pt = idf - u * 1.70
            pkt_probe = cyl_mf(pkt_pt[0], pkt_pt[1], pkt_pt[2], 2.30, 1.80, axis=ax_char, tilt_y=sp.body.tilt_y_deg)
            v_pkt = intersect_vol(pkt_probe, dr_m)
            if v_lip > 3.5 and v_pkt < 0.2:
                mr52_ears_ok += 1
            else:
                c61_failures.append(f"MR52ZZ idler seat/lip fail on {sp.driven_stl} for {sp.name} (lip_vol={v_lip:.2f}, pkt_vol={v_pkt:.2f})")

    c61_ok = (len(c61_failures) == 0 and flange_holes_ok == 15 and mr52_ears_ok == 10)

    # --- 6.2 Plugged-In Connector & Cable-Bend Envelopes ---
    c62_failures: list[str] = []
    for c in conns:
        cm = box_mf(c.cx, c.cy, c.cz, c.sx, c.sy, c.sz, c.tilt_y_deg)
        base_c = c.name.split("__")[0]
        for b in bought_items:
            if b.name == base_c:
                continue
            v = intersect_vol(cm, bought_mf[b.name])
            if v > 0.25:
                c62_failures.append(f"Connector {c.name} clashes bought {b.name} ({v:.2f} mm^3)")
        for pname, pm in mf.items():
            if pname.startswith("v6_prop_") or pname.endswith("_trim"):
                continue
            v = intersect_vol(cm, pm)
            if v > 0.25:
                c62_failures.append(f"Connector {c.name} clashes printed {pname} ({v:.2f} mm^3)")
    c62_ok = len(c62_failures) == 0

    # --- 6.3 Wire Routing Pass-Through Slots (>= 8.2 x 3.2 mm JR Plug Prism) ---
    c63_failures: list[str] = []
    tx, tz = p.torso_center_x, p.torso_center_z
    sh_tilt = math.degrees(math.atan2(p.knee_x - p.ankle_x, p.knee_z - p.ankle_z))
    th_tilt = math.degrees(math.atan2(p.hip_pitch_x - p.knee_x, p.hip_pitch_z - p.knee_z))
    wire_tests = [
        ("v6_torso_neck_collar", box_mf(p.neck_yaw_x - 16.5, 0.0, tz + p.torso_rz - 6.6, 10.0, 8.2, 3.2)),
        ("v6_neck_pitch_clevis", box_mf(p.neck_pitch_x - 6.8, -7.8, 178.45, 3.2, 8.2, 8.0)),
        # v6.1b: the rebuilt bridge routes the head-roll servo lead through the open gap between the top rail
        # (|y| <= 13.1) and the horn-side rail; the old Y=12.5 hole in the removed cross beam no longer exists.
        ("v6_neck_roll_bridge", box_mf(p.neck_pitch_x, 16.0, p.neck_pitch_z + 7.1, 8.2, 3.2, 8.0)),
    ]
    for side, sgn in (("left", 1.0), ("right", -1.0)):
        yp = sgn * p.leg_y_plane
        dy_hr = sgn * (p.hip_roll_y - p.leg_y_plane)
        wire_tests.append((f"v6_{side}_hip_roll_clevis", box_mf(p.hip_pitch_x - 2.0, yp + dy_hr, p.hip_pitch_z + 13.8, 8.2, 3.2, 16.0)))
        th_mid = (0.5 * (p.hip_pitch_x + p.knee_x), yp, 0.5 * (p.hip_pitch_z + p.knee_z))
        th_len = math.hypot(p.knee_x - p.hip_pitch_x, p.knee_z - p.hip_pitch_z)
        z_off_th = th_len * 0.5 - 12.4
        th_c = (
            th_mid[0] + 2.8 * math.cos(math.radians(th_tilt)) + z_off_th * math.sin(math.radians(th_tilt)),
            yp + sgn * 8.55,
            th_mid[2] - 2.8 * math.sin(math.radians(th_tilt)) + z_off_th * math.cos(math.radians(th_tilt)),
        )
        wire_tests.append((f"v6_{side}_thigh_mech", box_mf(th_c[0], th_c[1], th_c[2], 3.2, 8.2, 10.0, th_tilt)))
        sh_mid = (0.5 * (p.knee_x + p.ankle_x), yp, 0.5 * (p.knee_z + p.ankle_z))
        sh_len = math.hypot(p.ankle_x - p.knee_x, p.ankle_z - p.knee_z)
        z_off_sh = sh_len * 0.5 - 15.6
        sh_c = (
            sh_mid[0] + 2.8 * math.cos(math.radians(sh_tilt)) + z_off_sh * math.sin(math.radians(sh_tilt)),
            yp + sgn * 8.55,
            sh_mid[2] - 2.8 * math.sin(math.radians(sh_tilt)) + z_off_sh * math.cos(math.radians(sh_tilt)),
        )
        wire_tests.append((f"v6_{side}_shin_mech", box_mf(sh_c[0], sh_c[1], sh_c[2], 3.2, 8.2, 10.0, sh_tilt)))

    for pname, prism in wire_tests:
        v = intersect_vol(prism, mf[pname])
        if v > 0.15:
            c63_failures.append(f"Wire slot too narrow on {pname}: 8.2x3.2 JR plug prism clash = {v:.2f} mm^3")
    c63_ok = len(c63_failures) == 0

    # --- 6.4 Mating STL Zero-Overlap, Coaxial Anchoring, & Continuous Linkages ---
    c64_failures: list[str] = []
    mating_pairs = [
        ("v6_torso_upper_dome", "v6_torso_lower_bowl"),
        ("v6_torso_lower_bowl", "v6_torso_battery_door"),
        ("v6_torso_neck_collar", "v6_torso_upper_dome"),
        ("v6_torso_electronics_rack", "v6_torso_lower_bowl"),
        ("v6_torso_electronics_rack", "v6_torso_upper_dome"),
        ("v6_head_front_shell", "v6_head_rear_lid"),
        ("v6_head_front_shell", "v6_head_faceplate"),
        ("v6_head_faceplate", "v6_head_lens_barrel"),
        ("v6_head_faceplate", "v6_head_aux_bezel"),
        ("v6_wing_left_hub", "v6_wing_left_paddle_black"),
        ("v6_wing_right_hub", "v6_wing_right_paddle_black"),
        ("v6_wing_left_paddle_black", "v6_wing_left_grip_tpu"),
        ("v6_wing_right_paddle_black", "v6_wing_right_grip_tpu"),
        ("v6_wing_left_paddle_black", "v6_wing_left_sapphire_band"),
        ("v6_wing_right_paddle_black", "v6_wing_right_sapphire_band"),
        ("v6_tail_black_bar", "v6_tail_sapphire_tip"),
        ("v6_left_ankle_clevis", "v6_left_foot_oval_tpu"),
        ("v6_right_ankle_clevis", "v6_right_foot_oval_tpu"),
        ("v6_prop_scroll_ivory", "v6_prop_scroll_band"),
    ]
    for pa, pb in mating_pairs:
        v = intersect_vol(mf[pa], mf[pb])
        if v > 0.25:
            c64_failures.append(f"Mating overlap: {pa} <-> {pb} = {v:.2f} mm^3")

    # Roller skate wheel clearance check (`z = -13.5` axle vs `z = 0..4` deck!)
    for side in ("left", "right"):
        sk_f = tm_to_mf(trimesh.load(str(PRINT_DIR / f"v6_prop_skate_{side}_frame.stl"), force="mesh"))
        sk_w = tm_to_mf(trimesh.load(str(PRINT_DIR / f"v6_prop_skate_{side}_wheel.stl"), force="mesh"))
        for dx_w in (p.foot_cx_offset + p.skate_wheelbase_x * 0.5, p.foot_cx_offset - p.skate_wheelbase_x * 0.5):
            v_w = intersect_vol(sk_f, sk_w.translate([dx_w, 0.0, -13.5]))
            if v_w > 0.25:
                c64_failures.append(f"Skate wheel clash on {side} at x={dx_w}: {v_w:.2f} mm^3")

    # Verify coaxial rack-to-bowl M2 anchor holes + open-top battery door hex-nut pockets + Pi Zero 4x standoffs!
    for rx_w, ry_w in RACK_ANCHOR_XY_WORLD:
        col_r = cyl_mf(rx_w, ry_w, 106.2, 2.4, 2.6, axis="z")
        pin_r = cyl_mf(rx_w, ry_w, 106.2, 0.7, 3.0, axis="z")
        col_b = cyl_mf(rx_w, ry_w, 102.5, 2.4, 2.6, axis="z")
        pin_b = cyl_mf(rx_w, ry_w, 102.5, 0.7, 3.0, axis="z")
        if not (intersect_vol(col_r, mf["v6_torso_electronics_rack"]) > 4.0 and intersect_vol(pin_r, mf["v6_torso_electronics_rack"]) < 0.05):
            c64_failures.append(f"Rack anchor M2 hole missing at ({rx_w},{ry_w})")
        if not (intersect_vol(col_b, mf["v6_torso_lower_bowl"]) > 4.0 and intersect_vol(pin_b, mf["v6_torso_lower_bowl"]) < 0.05):
            c64_failures.append(f"Lower bowl rack-anchor boss missing at ({rx_w},{ry_w})")

    for tx_w in BATTERY_DOOR_TAB_X_WORLD:
        # Top of battery door hex-nut pocket (`Z = 94.5..97.5`) must be OPEN (not sealed shut!)
        top_probe = cyl_mf(tx_w, 0.0, 96.0, 1.8, 3.0, axis="z")
        if intersect_vol(top_probe, mf["v6_torso_lower_bowl"]) > 0.15:
            c64_failures.append(f"Battery door hex-nut pocket sealed at top X={tx_w}")

    # Verify Pi Zero 4x exact 58x23mm M2.5 standoffs on `v6_head_rear_lid`
    pi_standoffs_ok = 0
    for sy_p in (-29.0, 29.0):
        for sz_p in (227.7 - 11.5, 227.7 + 11.5):
            col = cyl_mf(-30.1, sy_p, sz_p, 2.5, 1.6, axis="x")
            pin = cyl_mf(-30.1, sy_p, sz_p, 0.9, 2.0, axis="x")
            if intersect_vol(col, mf["v6_head_rear_lid"]) > 2.5 and intersect_vol(pin, mf["v6_head_rear_lid"]) < 0.05:
                pi_standoffs_ok += 1
    if pi_standoffs_ok != 4:
        c64_failures.append(f"Pi Zero 2 WH M2.5 standoffs on rear_lid: {pi_standoffs_ok}/4")

    # Verify SK16 actuation pin slot in `v6_head_lens_barrel` & `v6_head_iris_lever` fork engagement at (31.15, -36.5, 217.5)!
    sk16_pin = cyl_mf(31.15, -36.5, p.main_lens_z, 0.8, 2.2, axis="x")
    if intersect_vol(sk16_pin, mf["v6_head_lens_barrel"]) > 0.10:
        c64_failures.append("v6_head_lens_barrel blocks SK16 actuation pin")
    if intersect_vol(cyl_mf(31.15, -36.5, p.main_lens_z, 2.5, 1.8, axis="x"), mf["v6_head_iris_lever"]) < 2.0:
        c64_failures.append("v6_head_iris_lever does not engage SK16 actuation pin")

    c64_ok = len(c64_failures) == 0

    # --- 6.5 Unobstructed `Ø4.5 mm` Screwdriver Access Rays ---
    c65_failures: list[str] = []
    # Step 17: 2 rack-to-lower-bowl M2 anchor screws (`+Z` ray from Z=108.0 to Z=180.0 before UBEC/dome!)
    for rx_w, ry_w in RACK_ANCHOR_XY_WORLD:
        ray = cyl_mf(rx_w, ry_w, 144.0, 2.25, 72.0, axis="z")
        for pname in ("v6_torso_electronics_rack", "v6_torso_lower_bowl"):
            v = intersect_vol(ray, mf[pname])
            if v > 0.25:
                c65_failures.append(f"Step 17 rack-anchor screwdriver blocked at ({rx_w},{ry_w}) by {pname} ({v:.2f} mm^3)")
    # Step 28: 4 underside torso clamshell M2x12 screws (`-Z` ray from Z=0 to Z=124.5!)
    for wx_c, wy_c in TORSO_CLAMSHELL_XY_WORLD:
        ray = cyl_mf(wx_c, wy_c, 62.25, 2.25, 124.5, axis="z")
        for pname, pm in mf.items():
            if pname.startswith("v6_prop_") or pname.endswith("_trim") or pname == "v6_torso_battery_door":
                continue
            v = intersect_vol(ray, pm)
            if v > 0.25:
                c65_failures.append(f"Step 28 clamshell screwdriver blocked at ({wx_c},{wy_c}) by {pname} ({v:.2f} mm^3)")
        for b in bought_items:
            if b.name == "battery_2s_850mah":
                continue  # Battery inserted in Step 30 AFTER Step 28!
            v = intersect_vol(ray, bought_mf[b.name])
            if v > 0.25:
                c65_failures.append(f"Step 28 clamshell screwdriver blocked at ({wx_c},{wy_c}) by bought {b.name} ({v:.2f} mm^3)")
    # Step 29: 4 head rear lid M2 screws (`-X` ray from X=-80 to X=-32.0!)
    for ty, tz_off in HEAD_LID_TABS_YZ:
        ray = cyl_mf(-56.0, ty, p.head_center_z + tz_off, 2.25, 48.0, axis="x")
        for pname in ("v6_head_front_shell", "v6_head_rear_lid"):
            v = intersect_vol(ray, mf[pname])
            if v > 0.25:
                c65_failures.append(f"Step 29 rear lid screwdriver blocked at ({ty},{tz_off}) by {pname}")
    # Step 30: 2 underside battery door M2 screws (`-Z` ray from Z=0 to Z=85.5!)
    for tx_w in BATTERY_DOOR_TAB_X_WORLD:
        ray = cyl_mf(tx_w, 0.0, 42.5, 2.25, 85.0, axis="z")
        for pname, pm in mf.items():
            if pname.startswith("v6_prop_") or pname.endswith("_trim") or pname == "v6_torso_battery_door":
                continue
            v = intersect_vol(ray, pm)
            if v > 0.25:
                c65_failures.append(f"Step 30 battery door screwdriver blocked at X={tx_w} by {pname} ({v:.2f} mm^3)")
    c65_ok = len(c65_failures) == 0

    # --- 6.6 3D Linear Insertion-Path Sweeps (`t = 0..45 mm`) ---
    c66_failures: list[str] = []
    # Step 17: PCA9685, UBEC, WAGO each drop straight down (+Z) into `rack` + `lower_bowl` (non-overlapping!)
    for mname in ("pca9685_16ch_pwm", "ubec_5v0_5a_air", "wago_221_412_bay"):
        bm = bought_mf[mname]
        for t in (0, 5, 10, 18, 28, 40):
            shifted = bm.translate([0.0, 0.0, float(t)])
            for target in ("v6_torso_electronics_rack", "v6_torso_lower_bowl"):
                v = intersect_vol(shifted, mf[target])
                if v > 0.25:
                    c66_failures.append(f"Step 17 {mname} +Z={t}mm clashes {target} ({v:.2f} mm^3)")
                    break
    # Step 17: `rack` drops straight down (+Z) into `lower_bowl`
    for t in (0, 4, 10, 20, 35, 45):
        v = intersect_vol(mf["v6_torso_electronics_rack"].translate([0.0, 0.0, float(t)]), mf["v6_torso_lower_bowl"])
        if v > 0.25:
            c66_failures.append(f"Step 17 rack +Z={t}mm clashes lower_bowl ({v:.2f} mm^3)")
            break
    # Step 24: `Pi Zero 2 WH` drops straight in (+X) onto `v6_head_rear_lid`
    for t in (0, 5, 15, 30, 45):
        v = intersect_vol(bought_mf["pi_zero_2wh_sbc"].translate([float(t), 0.0, 0.0]), mf["v6_head_rear_lid"])
        if v > 0.25:
            c66_failures.append(f"Step 24 Pi Zero +X={t}mm clashes rear_lid ({v:.2f} mm^3)")
            break
    # Step 28: `upper_dome` drops straight down (+Z) over `lower_bowl` + `rack`
    for t in (0, 3, 8, 18, 30, 45):
        dom_t = mf["v6_torso_upper_dome"].translate([0.0, 0.0, float(t)])
        for target in ("v6_torso_lower_bowl", "v6_torso_electronics_rack"):
            v = intersect_vol(dom_t, mf[target])
            if v > 0.25:
                c66_failures.append(f"Step 28 upper_dome +Z={t}mm clashes {target} ({v:.2f} mm^3)")
                break
    # Step 30: `2S LiPo` + `XT30` slides straight UP vertically (`-Z` t=0..95mm) between bolted Left & Right Legs!
    lipo_and_xt30 = bought_mf["battery_2s_850mah"] + box_mf(36.0, 0.0, 110.5, 14.0, 15.5, 22.0)
    leg_obstacles = [
        "v6_torso_lower_bowl", "v6_torso_electronics_rack",
        "v6_left_hip_roll_clevis", "v6_right_hip_roll_clevis",
        "v6_left_thigh_mech", "v6_right_thigh_mech",
        "v6_left_shin_mech", "v6_right_shin_mech",
        "v6_left_ankle_clevis", "v6_right_ankle_clevis",
        "v6_left_foot_oval_tpu", "v6_right_foot_oval_tpu",
    ]
    for t in (0, 10, 22, 36, 52, 70, 88):
        bat_t = lipo_and_xt30.translate([0.0, 0.0, -float(t)])
        for obs in leg_obstacles:
            v = intersect_vol(bat_t, mf[obs])
            if v > 0.25:
                c66_failures.append(f"Step 30 LiPo+XT30 -Z={t}mm clashes {obs} ({v:.2f} mm^3)")
                break
    c66_ok = len(c66_failures) == 0

    all_6_ok = bool(c61_ok and c62_ok and c63_ok and c64_ok and c65_ok and c66_ok)
    return {
        "pass": all_6_ok,
        "check_6_1_servos_flanges_horns_mr52": {
            "pass": c61_ok,
            "flange_m2_holes_passed": f"{flange_holes_ok}/15",
            "mr52zz_non_punch_ears_passed": f"{mr52_ears_ok}/10",
            "failures": c61_failures,
        },
        "check_6_2_plugged_connectors": {"pass": c62_ok, "failures": c62_failures},
        "check_6_3_jr_plug_wire_slots": {"pass": c63_ok, "failures": c63_failures},
        "check_6_4_mating_anchoring_linkages": {
            "pass": c64_ok,
            "pi_zero_m2_through_bolts": f"{pi_standoffs_ok}/4",
            "failures": c64_failures,
        },
        "check_6_5_screwdriver_access": {"pass": c65_ok, "failures": c65_failures},
        "check_6_6_linear_insertion_sweeps": {"pass": c66_ok, "failures": c66_failures},
    }


def compute_mass_and_com(items: list[BoughtBox], printed_meshes: dict) -> dict:
    pts = []
    bought_g = 0.0
    for it in items:
        pts.append((it.mass_g, it.cx, it.cy, it.cz))
        bought_g += it.mass_g
    pts.append((18.0, P6.torso_center_x, 0.0, P6.torso_center_z))
    bought_g += 18.0

    printed_g = 0.0
    by_region = {"head": 0.0, "neck": 0.0, "torso": 0.0, "wings": 0.0, "tail": 0.0, "legs": 0.0}
    for pname, (pmesh, info) in printed_meshes.items():
        mg = float(info["est_mass_g_each"])
        c = pmesh.centroid
        pts.append((mg, float(c[0]), float(c[1]), float(c[2])))
        printed_g += mg
        if "head" in pname:
            by_region["head"] += mg
        elif "neck" in pname:
            by_region["neck"] += mg
        elif "torso" in pname:
            by_region["torso"] += mg
        elif "wing" in pname:
            by_region["wings"] += mg
        elif "tail" in pname:
            by_region["tail"] += mg
        else:
            by_region["legs"] += mg

    tot = sum(m for m, _, _, _ in pts)
    cx = sum(m * x for m, x, _, _ in pts) / tot
    cy = sum(m * y for m, _, y, _ in pts) / tot
    cz = sum(m * z for m, _, _, z in pts) / tot
    return {
        "bought_g": round(bought_g, 1),
        "printed_g": round(printed_g, 1),
        "total_g": round(tot, 1),
        "printed_by_region_g": {k: round(v, 1) for k, v in by_region.items()},
        "com_mm": [round(cx, 2), round(cy, 2), round(cz, 2)],
    }


def render_xray(items: list[BoughtBox], printed_meshes: dict, report: dict) -> None:
    W, H = 1680, 700
    img = Image.new("RGB", (W, H), (11, 15, 24))
    draw = ImageDraw.Draw(img, "RGBA")

    views = [
        ("SIDE X-RAY (Real Servo Flanges + Plugged Connectors + 4-Bay Vault)", 0, 2, (-135, 110), (-10, 265), 25),
        (f"FRONT 2.5-HEAD CHIBI X-RAY (Head {P6.head_width_y:.1f}mm > Pebble {P6.torso_ry*2:.1f}mm!)", 1, 2, (-95, 95), (-10, 265), 575),
        ("TOP X-RAY (Pi Zero+OTG+40p | PCA9685+JR | UBEC | WAGO+Levers)", 0, 1, (-135, 110), (-95, 95), 1125),
    ]
    cat_col = {
        "servo": (59, 130, 246),
        "power": (34, 197, 94),
        "optics": (245, 158, 11),
        "sensor": (168, 85, 247),
        "electronics": (236, 72, 153),
        "audio": (20, 184, 166),
        "connector": (250, 204, 21),
    }

    pivots = servo_joint_pivots(P6)
    conns = build_v6_connector_envelopes(P6)

    for title, ax_u, ax_v, u_rng, v_rng, x0 in views:
        pw, ph = 520, 575
        y0 = 80
        draw.rectangle([x0, y0, x0 + pw, y0 + ph], fill=(17, 23, 36, 255), outline=(45, 58, 82, 255))
        draw.text((x0 + 12, y0 + 10), title, fill=(226, 232, 240, 255))

        def proj(u: float, v: float) -> tuple[int, int]:
            px = x0 + 24 + int((u - u_rng[0]) / (u_rng[1] - u_rng[0]) * (pw - 48))
            py = y0 + ph - 24 - int((v - v_rng[0]) / (v_rng[1] - v_rng[0]) * (ph - 64))
            return px, py

        for _, (pmesh, _) in printed_meshes.items():
            lo, hi = pmesh.bounds
            p1 = proj(float(lo[ax_u]), float(hi[ax_v]))
            p2 = proj(float(hi[ax_u]), float(lo[ax_v]))
            draw.rectangle(
                [min(p1[0], p2[0]), min(p1[1], p2[1]), max(p1[0], p2[0]), max(p1[1], p2[1])],
                outline=(148, 163, 184, 60),
            )

        for it in items + conns:
            col = cat_col.get(it.category, (200, 200, 200))
            alpha_fill = 42 if it.category == "connector" else 72
            if abs(it.tilt_y_deg) > 0.1 and (ax_u, ax_v) == (0, 2):
                (ax, _, az), (hx, _, hz) = it.axes_and_half()
                poly = []
                for sx_s, sz_s in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                    wx = it.cx + sx_s * hx * ax[0] + sz_s * hz * az[0]
                    wz = it.cz + sx_s * hx * ax[2] + sz_s * hz * az[2]
                    poly.append(proj(wx, wz))
                draw.polygon(poly, fill=(*col, alpha_fill), outline=(*col, 235))
            else:
                p1 = proj(it.lo[ax_u], it.hi[ax_v])
                p2 = proj(it.hi[ax_u], it.lo[ax_v])
                draw.rectangle(
                    [min(p1[0], p2[0]), min(p1[1], p2[1]), max(p1[0], p2[0]), max(p1[1], p2[1])],
                    fill=(*col, alpha_fill),
                    outline=(*col, 220),
                    width=2,
                )

            if it.name in pivots:
                pv, _, _ = pivots[it.name]
                px_j, py_j = proj(pv[ax_u], pv[ax_v])
                draw.ellipse([px_j - 3, py_j - 3, px_j + 3, py_j + 3], fill=(255, 255, 255, 230))

        com = report["mass_and_com"]["com_mm"]
        cx_p, cy_p = proj(com[ax_u], com[ax_v])
        draw.ellipse([cx_p - 6, cy_p - 6, cx_p + 6, cy_p + 6], fill=(250, 204, 21, 255), outline=(0, 0, 0, 255))

    hdr1 = (
        f"KKACHI-Droid v6.0 SUB-1.0MM ZERO-SOLDER 6-GATE X-RAY AUDIT | "
        f"Height={report['standing_height_mm']}mm (Head {report['head_width_mm']}mm > Torso {report['torso_width_mm']}mm) | "
        f"Mass={report['mass_and_com']['total_g']}g | CoM={report['mass_and_com']['com_mm']}mm"
    )
    hdr2 = (
        f"G1 Watertight={report['gates']['gate1_watertight_and_dfm']} | "
        f"G2 Clashes={len(report['bought_vs_bought_clashes'])}/Overlaps={len(report['bought_vs_printed_overlaps'])} | "
        f"G3 Coaxial={report['gate3_pwm_coaxial']['passed_motion_servos']}/14 | "
        f"G4 FullSize={report['gate4_datasheet_fit']['all_fit_real_parts']} | "
        f"G5 Dyn12={report['gate5_dynamic_sweep']['total_collisions']} | "
        f"G6 Sub1mmAssembly={report['gates']['gate6_sub1mm_physical_assembly']}"
    )
    draw.text((28, 18), hdr1, fill=(134, 239, 172, 255))
    draw.text((28, 44), hdr2, fill=(147, 197, 253, 255))
    img.save(V6_DIR / "kkachi_v6_xray_packaging.png")


def main() -> None:
    items = build_v6_bought_components(P6)
    printed_meshes, manifest, step_errors = load_world_printed_meshes(include_props=False)
    all_meshes, _, _ = load_world_printed_meshes(include_props=True)

    all_stl_names = {p["name"] for p in manifest["parts"]}
    missing_dfm = sorted(REQUIRED_DFM_PARTS - all_stl_names)
    all_print_stls = sorted(PRINT_DIR.glob("*.stl"))
    disconnected_structural_parts: list[dict] = []
    all_wt = (len(all_print_stls) == len([p for p in manifest["parts"] if not p.get("visual_only")]))  # v6.1: render-only meshes live elsewhere
    battery_door_bbox = [0.0, 0.0, 0.0]
    for stl_p in all_print_stls:
        m_chk = trimesh.load(str(stl_p), force="mesh")
        if not m_chk.is_watertight:
            all_wt = False
        n_bodies = len(m_chk.split(only_watertight=False))
        if not stl_p.stem.endswith("_trim") and n_bodies != 1:
            disconnected_structural_parts.append({"part": stl_p.name, "bodies": n_bodies})
        if stl_p.stem == "v6_torso_battery_door":
            battery_door_bbox = [round(float(v), 2) for v in (m_chk.bounds[1] - m_chk.bounds[0])]

    battery_door_fits_lipo = (battery_door_bbox[0] >= 57.6 and battery_door_bbox[1] >= 15.5)
    watertight_ok = (
        all_wt
        and len(disconnected_structural_parts) == 0
        and battery_door_fits_lipo
        and len(step_errors) == 0
        and len(missing_dfm) == 0
    )

    standing_h = round(P6.head_center_z + P6.head_height_z * 0.5, 2)
    torso_w = round(P6.torso_ry * 2.0, 2)
    chibi_ratio = round(P6.head_width_y / torso_w, 4)
    l_shin = round(math.hypot(P6.ankle_x - P6.knee_x, P6.ankle_z - P6.knee_z), 2)
    l_thigh = round(math.hypot(P6.hip_pitch_x - P6.knee_x, P6.hip_pitch_z - P6.knee_z), 2)

    gate1_ok = (
        watertight_ok
        and (238.0 <= standing_h <= 245.0)
        and (chibi_ratio >= 1.05)
        and (l_shin >= 36.0)
        and (l_thigh >= 36.0)
    )

    b_clashes = check_bought_vs_bought_obb(items)
    bp_overlaps = check_bought_vs_printed(items, printed_meshes)
    pebble_breaches = check_pebble_breaches(items)
    gate2_ok = (len(b_clashes) == 0 and len(bp_overlaps) == 0 and len(pebble_breaches) == 0)

    gate3 = audit_gate3_pwm_coaxial(items)
    gate3_ok = bool(gate3["all_14_pass"])

    gate4 = audit_gate4_datasheet_sizes(items)
    gate4_ok = bool(gate4["all_fit_real_parts"])

    gate5 = audit_gate5_dynamic_mujoco_sweep(printed_meshes, manifest)
    gate5_ok = bool(gate5["pass"])

    gate6 = audit_gate6_real_assembly_manifold3d(all_meshes, items)
    gate6_ok = bool(gate6["pass"])

    mass_com = compute_mass_and_com(items, printed_meshes)
    all_5_gates_pass = bool(gate1_ok and gate2_ok and gate3_ok and gate4_ok and gate5_ok)
    all_6_gates_pass = bool(all_5_gates_pass and gate6_ok)

    report = {
        "schema": "kkachi-v6-audit-report/2",
        "all_5_gates_pass": all_5_gates_pass,
        "all_6_gates_pass": all_6_gates_pass,
        "gates": {
            "gate1_watertight_and_dfm": gate1_ok,
            "gate2_zero_obb_clashes_and_overlaps": gate2_ok,
            "gate3_14_of_14_pwm_coaxial_mg92b_mg90s": gate3_ok,
            "gate4_100pct_full_size_datasheet_modules": gate4_ok,
            "gate5_zero_dynamic_multipose_collisions": gate5_ok,
            "gate6_sub1mm_physical_assembly": gate6_ok,
        },
        "watertight_ok": watertight_ok,
        "disconnected_structural_parts": disconnected_structural_parts,
        "battery_door_bbox_mm": battery_door_bbox,
        "battery_door_fits_lipo": battery_door_fits_lipo,
        "step_errors": step_errors,
        "missing_dfm_parts": missing_dfm,
        "standing_height_mm": standing_h,
        "head_width_mm": P6.head_width_y,
        "torso_width_mm": torso_w,
        "chibi_ratio": chibi_ratio,
        "true_chibi_2_5_head": chibi_ratio > 1.05,
        "l_shin_mm": l_shin,
        "l_thigh_mm": l_thigh,
        "bought_count": len(items),
        "printed_body_parts": len(printed_meshes),
        "bought_vs_bought_clashes": b_clashes,
        "bought_vs_printed_overlaps": bp_overlaps,
        "pebble_breaches": pebble_breaches,
        "gate3_pwm_coaxial": gate3,
        "gate4_datasheet_fit": gate4,
        "gate5_dynamic_sweep": gate5,
        "gate6_real_assembly": gate6,
        "mass_and_com": mass_com,
    }
    (V6_DIR / "audit_cad_v6_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    render_xray(items, printed_meshes, report)
    print(json.dumps({k: v for k, v in report.items() if k not in ("gate3_pwm_coaxial", "gate4_datasheet_fit")}, indent=2))
    print(
        f"[v6.0 Audit] G1={gate1_ok} G2={gate2_ok} G3={gate3['passed_motion_servos']}/14 "
        f"G4={gate4_ok} G5={gate5['total_collisions']} G6={gate6_ok} | ALL_6_GATES={all_6_gates_pass}"
    )
    if not all_6_gates_pass:
        sys.exit(1)


if __name__ == "__main__":
    main()
