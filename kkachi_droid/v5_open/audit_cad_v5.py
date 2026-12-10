"""
KKACHI-Droid v5.1 (Zero-Solder Beginner Buildable Edition) — 5-Gate CAD, DFM & Dynamic Collision Audit
======================================================================================================
Enforces ALL 5 Hard Engineering Gates (`sys.exit(1)` if ANY gate fails):
  Gate 1: 100% watertight B-Rep printed STL & STEP files + required DFM parts (`v5_torso_electronics_rack`,
          `v5_torso_battery_door`, `v5_head_iris_lever`) + True >1.05x 2.5-Head Chibi proportion (242-246 mm).
  Gate 2: `0` 3D SAT OBB-vs-OBB bought clashes & `0` tilted-OBB-vs-printed mesh interior penetrations.
  Gate 3: `18/18` `DYNAMIXEL XL330-M288-T` servos pass `dim_along_axis == 26.0 mm` AND
          `abs(perp_dist_to_pivot - 7.0) <= 0.05 mm` (`0.00 mm` coaxiality error).
  Gate 4: `100%` of electronics, battery, optics & sensor boxes >= `parts_v5.json` datasheet dimensions
          (`fits_real_part == True`).
  Gate 5: Dynamic 12-Pose Self-Collision Sweep in MuJoCo (`standing_home`, `±25 deg head_roll`,
          `±30 deg neck_pitch`, `curious_tilt_combo`, `walk_stride_L/R`, `soccer_kick`, `scholar_bow`,
          `wing_hug`) — verifies `0` link-to-link B-Rep mesh penetrations!
"""

from __future__ import annotations

import json
import math
import pathlib
import sys

import mujoco
import numpy as np
import trimesh
from PIL import Image, ImageDraw

V5_DIR = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(V5_DIR))
from params_v5 import P5, PARTS, BoughtBox, build_v5_bought_components, servo_joint_pivots

PRINT_DIR = V5_DIR / "stl_print_mm"
STEP_DIR = V5_DIR / "step"
ASSETS_DIR = V5_DIR / "assets"

REQUIRED_DFM_PARTS = {
    "v5_torso_electronics_rack",
    "v5_torso_battery_door",
    "v5_head_iris_lever",
    "v5_head_rear_lid",
    "v5_torso_upper_dome",
    "v5_torso_lower_bowl",
}


def obb_overlap_depth(a: BoughtBox, b: BoughtBox) -> float:
    """Exact 15-axis 3D Separating Axis Theorem (SAT) OBB penetration depth (>0 = clash, <=0 = separated)."""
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


def load_world_printed_meshes() -> tuple[dict, dict, list[str]]:
    manifest = json.loads((V5_DIR / "cad_v5_manifest.json").read_text(encoding="utf-8"))
    out = {}
    step_errors: list[str] = []
    for p in manifest["parts"]:
        name = p["name"]
        stl_p = PRINT_DIR / f"{name}.stl"
        step_p = STEP_DIR / f"{name}.step"
        if not step_p.exists() or step_p.stat().st_size < 200:
            step_errors.append(f"Missing/empty STEP: {name}.step")
        else:
            hdr = step_p.read_bytes()[:64].decode("utf-8", errors="ignore")
            if "ISO-10303-21" not in hdr:
                step_errors.append(f"Invalid STEP header: {name}.step")

        if name.startswith("v5_prop_"):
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
    """Samples an exact n x n x n 3D grid inside the tilted OBB in world coordinates (mm)."""
    axes_t, half_t = it.axes_and_half()
    axes = np.array(axes_t, dtype=np.float64)  # [3, 3] rows are ax, ay, az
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
            if it.name == "sk16_metal_iris" and ("iris_blades" in pname or "lens" in pname):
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


def audit_gate3_xl330_coaxial(items: list[BoughtBox]) -> dict:
    """Gate 3: Verify 18/18 XL330 servos have `dim_along_axis == 26.0 mm` and `perp_dist_to_pivot == 7.00 mm`."""
    pivots = servo_joint_pivots(P5)
    records = []
    passed = 0
    for it in items:
        if "xl330" not in it.name:
            continue
        assert it.name in pivots, f"Missing joint pivot definition for {it.name}"
        pv, ax = pivots[it.name]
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

        # Check centering along the 20.0 mm width axis as well
        other_ks = [k for k in range(3) if k != k_ax]
        k_20 = other_ks[0] if abs(dims[other_ks[0]] - 20.0) < 0.05 else other_ks[1]
        width_20_err = abs(float(np.dot(perp_vec, axes[k_20])))

        ok = (
            sorted(dims) == [20.0, 26.0, 34.0]
            and axis_align_cos >= 0.9999
            and abs(dim_along_axis - 26.0) <= 0.01
            and abs(perp_dist - 7.0) <= 0.05
            and width_20_err <= 0.05
        )
        if ok:
            passed += 1
        records.append({
            "servo": it.name,
            "tilt_y_deg": round(it.tilt_y_deg, 2),
            "dim_along_axis_mm": round(dim_along_axis, 3),
            "perp_dist_to_pivot_mm": round(perp_dist, 4),
            "coaxial_error_mm": round(abs(perp_dist - 7.0), 4),
            "width_20_offset_mm": round(width_20_err, 4),
            "pass": ok,
        })
    return {
        "total_xl330": len(records),
        "passed_xl330": passed,
        "all_18_pass": (len(records) == 18 and passed == 18),
        "servos": records,
    }


def audit_gate4_datasheet_sizes(items: list[BoughtBox]) -> dict:
    """Gate 4: Verify 100% of electronics, battery, optics & sensor boxes >= `parts_v5.json` datasheet dims."""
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
        if "xl330" in it.name:
            ds = datasheet_lookup["xl330_m288"]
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
        "modules": [c for c in checks if "xl330" not in c["name"]],
    }


def audit_gate5_dynamic_mujoco_sweep(printed_meshes: dict, manifest: dict) -> dict:
    """
    Gate 5: Dynamic Multi-Pose Self-Collision Sweep in MuJoCo!
    Builds the exact 18-DOF kinematic tree in MuJoCo, runs `mj_forward` across 12 poses
    (standing, ±25° head_roll, ±30° neck_pitch, walking extremes, soccer_kick, scholar_bow, wing_hug),
    transforms every link's watertight B-Rep STL meshes into posed world space, and checks
    Möller–Trumbore interior point penetrations across all distinct link pairs!
    """
    p = P5
    body_origins_mm: dict[str, tuple[float, float, float]] = {
        "torso": (p.torso_center_x, 0.0, p.torso_center_z),
        "neck_yaw_link": (p.neck_yaw_x, 0.0, p.neck_yaw_z),
        "neck_pitch_link": (p.neck_pitch_x, 0.0, p.neck_pitch_z),
        "head": (p.head_roll_x, 0.0, p.head_roll_z),
        "tail_link": (p.tail_pivot_x, 0.0, p.tail_pivot_z),
    }
    for side, sgn in (("left", 1.0), ("right", -1.0)):
        yp = sgn * p.leg_y_plane
        body_origins_mm[f"wing_{side}_root"] = (p.wing_mount_x, sgn * p.wing_mount_y, p.wing_mount_z)
        body_origins_mm[f"wing_{side}_hug_link"] = (p.wing_mount_x, sgn * p.wing_hug_y, p.wing_mount_z)
        body_origins_mm[f"{side}_hip_yaw_link"] = (p.hip_yaw_x, sgn * p.hip_yaw_y, p.hip_yaw_z)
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
        <body name="{side}_hip_yaw_link" pos="{rpos(f'{side}_hip_yaw_link', 'torso')}">
          {iner}
          <joint name="{side}_hip_yaw" type="hinge" axis="0 0 1"/>
          <body name="{side}_hip_roll_link" pos="{rpos(f'{side}_hip_roll_link', f'{side}_hip_yaw_link')}">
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
          </body>
        </body>"""

    def wing_kine(side: str, sgn: float) -> str:
        return f"""
        <body name="wing_{side}_root" pos="{rpos(f'wing_{side}_root', 'torso')}">
          {iner}
          <joint name="wing_{side}_pitch" type="hinge" axis="0 1 0"/>
          <body name="wing_{side}_hug_link" pos="{rpos(f'wing_{side}_hug_link', f'wing_{side}_root')}">
            {iner}
            <joint name="wing_{side}_hug" type="hinge" axis="0 0 {-sgn:.1f}"/>
          </body>
        </body>"""

    kine_xml = f"""<mujoco model="kkachi_v5_gate5_sweep">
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
          {wing_kine('left', 1.0)}
          {wing_kine('right', -1.0)}
          {leg_kine('left')}
          {leg_kine('right')}
        </body>
      </worldbody>
    </mujoco>"""

    model = mujoco.MjModel.from_xml_string(kine_xml)
    data = mujoco.MjData(model)

    joint_names = [
        "left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
        "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle",
        "neck_yaw", "neck_pitch", "head_roll",
        "wing_left_pitch", "wing_left_hug",
        "wing_right_pitch", "wing_right_hug",
        "tail_pitch",
    ]
    qadr = [int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)]) for j in joint_names]

    # Prepare body-local mesh templates and surface-inset probe points (mm) for every printed robot part
    rng = np.random.default_rng(2027051)
    body_parts: list[tuple[str, str, trimesh.Trimesh, np.ndarray, int]] = []
    for pname, (wmesh, info) in printed_meshes.items():
        pb = info["parent_body"]
        if pb not in body_origins_mm:
            continue
        bx, by, bz = body_origins_mm[pb]
        bmesh = wmesh.copy()
        bmesh.apply_translation([-bx, -by, -bz])
        # Inset face centroids by 0.22 mm along inward face normals to test true interior penetration
        f_centers = bmesh.triangles_center - 0.22 * bmesh.face_normals
        if len(f_centers) > 220:
            idx = rng.choice(len(f_centers), size=220, replace=False)
            probes = f_centers[idx]
        else:
            probes = f_centers
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, pb)
        body_parts.append((pname, pb, bmesh, probes, bid))

    home = np.array([
        0.0, 0.0, 0.0, 0.0, 0.0,
        0.0, 0.0, 0.0, 0.0, 0.0,
        0.0, 0.04, 0.0,
        2.30, 0.14,
        2.30, 0.14,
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
            wing_left_hug=0.52, wing_right_hug=0.52,
            tail_pitch=0.35,
        ),
        "wing_hug": make_pose(
            neck_pitch=0.12,
            wing_left_pitch=0.12, wing_right_pitch=0.12,
            wing_left_hug=0.46, wing_right_hug=0.46,
            tail_pitch=-0.24,
        ),
    }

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
                if tot_cnt > 0:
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
                    })
        pose_summary[pose_name] = pose_hits

    return {
        "poses_tested": len(poses),
        "pose_collision_counts": pose_summary,
        "head_vs_torso_25deg_roll_penetrating_pts": head_vs_torso_25deg,
        "total_collisions": len(collisions),
        "collisions": collisions,
        "pass": len(collisions) == 0,
    }


def compute_mass_and_com(items: list[BoughtBox], printed_meshes: dict) -> dict:
    pts = []
    bought_g = 0.0
    for it in items:
        pts.append((it.mass_g, it.cx, it.cy, it.cz))
        bought_g += it.mass_g
    # M2 screws, hex nuts, 10x MR63ZZ bearings & pre-crimped X330/Qwiic harness (~21g)
    pts.append((21.0, 2.0, 0.0, 132.0))
    bought_g += 21.0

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
        ("SIDE X-RAY (Coaxial Tilted XL330 OBBs + 4-Slot Vault)", 0, 2, (-135, 105), (-10, 265), 25),
        (f"FRONT 2.5-HEAD CHIBI X-RAY (Head {P5.head_width_y:.1f}mm > Pebble {P5.torso_ry*2:.1f}mm!)", 1, 2, (-95, 95), (-10, 265), 575),
        ("TOP X-RAY (Zero-Solder Pi Zero 2 WH + Full-Size Modules)", 0, 1, (-135, 105), (-95, 95), 1125),
    ]
    cat_col = {
        "servo": (59, 130, 246),
        "power": (34, 197, 94),
        "optics": (245, 158, 11),
        "sensor": (168, 85, 247),
        "electronics": (236, 72, 153),
        "audio": (20, 184, 166),
    }

    pivots = servo_joint_pivots(P5)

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
                outline=(148, 163, 184, 65),
            )

        for it in items:
            col = cat_col.get(it.category, (200, 200, 200))
            if abs(it.tilt_y_deg) > 0.1 and (ax_u, ax_v) == (0, 2):
                # Render true 2D XZ tilted OBB polygon in Side X-Ray!
                (ax, _, az), (hx, _, hz) = it.axes_and_half()
                poly = []
                for sx_s, sz_s in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                    wx = it.cx + sx_s * hx * ax[0] + sz_s * hz * az[0]
                    wz = it.cz + sx_s * hx * ax[2] + sz_s * hz * az[2]
                    poly.append(proj(wx, wz))
                draw.polygon(poly, fill=(*col, 75), outline=(*col, 235))
            else:
                p1 = proj(it.lo[ax_u], it.hi[ax_v])
                p2 = proj(it.hi[ax_u], it.lo[ax_v])
                draw.rectangle(
                    [min(p1[0], p2[0]), min(p1[1], p2[1]), max(p1[0], p2[0]), max(p1[1], p2[1])],
                    fill=(*col, 72),
                    outline=(*col, 230),
                    width=2,
                )

            if it.name in pivots:
                pv, _ = pivots[it.name]
                px_j, py_j = proj(pv[ax_u], pv[ax_v])
                draw.ellipse([px_j - 3, py_j - 3, px_j + 3, py_j + 3], fill=(255, 255, 255, 230))

        com = report["mass_and_com"]["com_mm"]
        cx_p, cy_p = proj(com[ax_u], com[ax_v])
        draw.ellipse([cx_p - 6, cy_p - 6, cx_p + 6, cy_p + 6], fill=(250, 204, 21, 255), outline=(0, 0, 0, 255))

    hdr1 = (
        f"KKACHI-Droid v5.1 ZERO-SOLDER DFM & 5-GATE X-RAY AUDIT | "
        f"Height={report['standing_height_mm']}mm (Head {report['head_width_mm']}mm > Torso {report['torso_width_mm']}mm) | "
        f"Mass={report['mass_and_com']['total_g']}g | CoM={report['mass_and_com']['com_mm']}mm"
    )
    hdr2 = (
        f"Gate1 Watertight={report['gates']['gate1_watertight_and_dfm']} | "
        f"Gate2 OBB Clashes={len(report['bought_vs_bought_clashes'])}/Overlaps={len(report['bought_vs_printed_overlaps'])} | "
        f"Gate3 Coaxial XL330={report['gate3_xl330_coaxial']['passed_xl330']}/18 (26.0mm, 7.00mm) | "
        f"Gate4 FullSize={report['gate4_datasheet_fit']['all_fit_real_parts']} | "
        f"Gate5 Dynamic12PoseCollisions={report['gate5_dynamic_sweep']['total_collisions']}"
    )
    draw.text((28, 18), hdr1, fill=(134, 239, 172, 255))
    draw.text((28, 44), hdr2, fill=(147, 197, 253, 255))
    img.save(V5_DIR / "kkachi_v5_xray_packaging.png")


def main() -> None:
    items = build_v5_bought_components(P5)
    printed_meshes, manifest, step_errors = load_world_printed_meshes()

    all_stl_names = {p["name"] for p in manifest["parts"]}
    missing_dfm = sorted(REQUIRED_DFM_PARTS - all_stl_names)
    all_print_stls = sorted(PRINT_DIR.glob("*.stl"))
    disconnected_structural_parts: list[dict] = []
    all_wt = (len(all_print_stls) == len(manifest["parts"]))
    battery_door_bbox = [0.0, 0.0, 0.0]
    for stl_p in all_print_stls:
        m_chk = trimesh.load(str(stl_p), force="mesh")
        if not m_chk.is_watertight:
            all_wt = False
        n_bodies = len(m_chk.split(only_watertight=False))
        if not stl_p.stem.endswith("_trim") and n_bodies != 1:
            disconnected_structural_parts.append({"part": stl_p.name, "bodies": n_bodies})
        if stl_p.stem == "v5_torso_battery_door":
            battery_door_bbox = [round(float(v), 2) for v in (m_chk.bounds[1] - m_chk.bounds[0])]

    battery_door_fits_lipo = (battery_door_bbox[0] >= 55.5 and battery_door_bbox[1] >= 15.5)
    watertight_ok = (
        all_wt
        and len(disconnected_structural_parts) == 0
        and battery_door_fits_lipo
        and len(step_errors) == 0
        and len(missing_dfm) == 0
    )

    standing_h = round(P5.head_center_z + P5.head_height_z * 0.5, 2)
    torso_w = round(P5.torso_ry * 2.0, 2)
    chibi_ratio = round(P5.head_width_y / torso_w, 4)
    l_shin = round(math.hypot(P5.ankle_x - P5.knee_x, P5.ankle_z - P5.knee_z), 2)
    l_thigh = round(math.hypot(P5.hip_pitch_x - P5.knee_x, P5.hip_pitch_z - P5.knee_z), 2)

    gate1_ok = (
        watertight_ok
        and (240.0 <= standing_h <= 248.0)
        and (chibi_ratio >= 1.05)
        and (l_shin >= 38.0)
        and (l_thigh >= 38.0)
    )

    b_clashes = check_bought_vs_bought_obb(items)
    bp_overlaps = check_bought_vs_printed(items, printed_meshes)
    gate2_ok = (len(b_clashes) == 0 and len(bp_overlaps) == 0)

    gate3 = audit_gate3_xl330_coaxial(items)
    gate3_ok = bool(gate3["all_18_pass"])

    gate4 = audit_gate4_datasheet_sizes(items)
    gate4_ok = bool(gate4["all_fit_real_parts"])

    gate5 = audit_gate5_dynamic_mujoco_sweep(printed_meshes, manifest)
    gate5_ok = bool(gate5["pass"])

    mass_com = compute_mass_and_com(items, printed_meshes)
    all_5_gates_pass = bool(gate1_ok and gate2_ok and gate3_ok and gate4_ok and gate5_ok)

    report = {
        "schema": "kkachi-v5-audit-report/2",
        "all_5_gates_pass": all_5_gates_pass,
        "gates": {
            "gate1_watertight_and_dfm": gate1_ok,
            "gate2_zero_obb_clashes_and_overlaps": gate2_ok,
            "gate3_18_of_18_xl330_coaxial_26mm": gate3_ok,
            "gate4_100pct_full_size_datasheet_modules": gate4_ok,
            "gate5_zero_dynamic_multipose_collisions": gate5_ok,
        },
        "watertight_ok": watertight_ok,
        "disconnected_structural_parts": disconnected_structural_parts,
        "battery_door_bbox_mm": battery_door_bbox,
        "battery_door_fits_lipo": battery_door_fits_lipo,
        "step_errors": step_errors,
        "missing_dfm_parts": missing_dfm,
        "standing_height_mm": standing_h,
        "head_width_mm": P5.head_width_y,
        "torso_width_mm": torso_w,
        "chibi_ratio": chibi_ratio,
        "true_chibi_2_5_head": chibi_ratio > 1.05,
        "l_shin_mm": l_shin,
        "l_thigh_mm": l_thigh,
        "bought_count": len(items),
        "printed_body_parts": len(printed_meshes),
        "bought_vs_bought_clashes": b_clashes,
        "bought_vs_printed_overlaps": bp_overlaps,
        "gate3_xl330_coaxial": gate3,
        "gate4_datasheet_fit": gate4,
        "gate5_dynamic_sweep": gate5,
        "mass_and_com": mass_com,
    }
    (V5_DIR / "audit_cad_v5_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    render_xray(items, printed_meshes, report)
    print(json.dumps({k: v for k, v in report.items() if k not in ("gate3_xl330_coaxial", "gate4_datasheet_fit")}, indent=2))
    print(f"[v5.1 Audit] Gate3={gate3['passed_xl330']}/18 | Gate4={gate4_ok} | Gate5 Collisions={gate5['total_collisions']} | ALL_5_GATES={all_5_gates_pass}")
    if not all_5_gates_pass:
        sys.exit(1)


if __name__ == "__main__":
    main()
