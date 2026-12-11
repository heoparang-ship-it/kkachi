"""v6.1b: exact overlap check of ALL physical parts at any joint pose (run from v6_lite/).

Unlike gate 5 of audit_cad_v6.py (printed parts only), this also moves the bought parts that ride on each body:
servo bodies + mounting flanges, battery, boards, sensors. (Servo horns are skipped: the horn turns with the
driven part, but its box is parented to the servo's host.) Parts are posed with the MuJoCo kinematic tree in
mjcf/kkachi_v6.xml, so the joint axes are exactly the simulator's.

    from tools_v61.pose_overlap import check
    hits = check(q14)   # list of (part_a, part_b, overlap_mm3), threshold 1 mm^3
"""
from __future__ import annotations

import json
import pathlib
import sys

import manifold3d as m3
import mujoco
import numpy as np
import trimesh

V6 = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(V6))
import params_v6 as P  # noqa: E402

JOINTS = [
    "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
    "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle",
    "neck_yaw", "neck_pitch", "head_roll", "wing_left_pitch", "wing_right_pitch", "tail_pitch",
]
_model = mujoco.MjModel.from_xml_path(str(V6 / "mjcf" / "kkachi_v6.xml"))
_data = mujoco.MjData(_model)
_qadr = [int(_model.jnt_qposadr[mujoco.mj_name2id(_model, mujoco.mjtObj.mjOBJ_JOINT, j)]) for j in JOINTS]


def _body_T() -> dict[str, np.ndarray]:
    out = {}
    for b in range(_model.nbody):
        M = np.eye(4)
        M[:3, :3] = _data.xmat[b].reshape(3, 3)
        M[:3, 3] = _data.xpos[b] * 1000.0
        out[_model.body(b).name] = M
    return out


mujoco.mj_resetData(_model, _data)
mujoco.mj_forward(_model, _data)
_T0 = _body_T()
_names = set(_T0)


def _load_items() -> list[tuple[str, str, trimesh.Trimesh]]:
    man = json.loads((V6 / "cad_v6_manifest.json").read_text())
    items = []
    for p in man["parts"]:
        if p.get("visual_only") or "prop" in p["name"] or p["parent_body"] not in _names:
            continue
        t = trimesh.load(V6 / "stl_print_mm" / f"{p['name']}.stl")
        t.apply_translation(p["local_origin_world_mm"])
        items.append((p["name"], p["parent_body"], t))
    for b in P.build_v6_bought_components():
        if b.name.endswith("__horn") or b.parent not in _names:
            continue
        t = trimesh.creation.box(extents=[b.sx, b.sy, b.sz])
        if getattr(b, "tilt_y_deg", 0.0):
            t.apply_transform(trimesh.transformations.rotation_matrix(np.radians(b.tilt_y_deg), [0, 1, 0]))
        t.apply_translation([b.cx, b.cy, b.cz])
        items.append(("BOUGHT:" + b.name, b.parent, t))
    return items


ITEMS = _load_items()


def _mf(t: trimesh.Trimesh) -> m3.Manifold:
    return m3.Manifold(m3.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))


def check(q: np.ndarray, thr_mm3: float = 1.0, bodies: set[str] | None = None, bought_only: bool = False) -> list[tuple[str, str, float]]:
    """Overlaps between parts on different bodies. If `bodies` is given, only pairs touching those bodies.
    `bought_only=True` skips printed-vs-printed pairs (audit gate 5 already checks those)."""
    mujoco.mj_resetData(_model, _data)
    for i, a in enumerate(_qadr):
        _data.qpos[a] = float(q[i])
    mujoco.mj_forward(_model, _data)
    T = _body_T()
    posed = []
    for n, b, t in ITEMS:
        tt = t.copy()
        tt.apply_transform(T[b] @ np.linalg.inv(_T0[b]))
        posed.append((n, b, tt))
    hits = []
    for i in range(len(posed)):
        for j in range(i + 1, len(posed)):
            a, b = posed[i], posed[j]
            if a[1] == b[1]:
                continue
            if bodies is not None and a[1] not in bodies and b[1] not in bodies:
                continue
            if bought_only and not (a[0].startswith("BOUGHT:") or b[0].startswith("BOUGHT:")):
                continue
            if not ((a[2].bounds[0] < b[2].bounds[1]).all() and (b[2].bounds[0] < a[2].bounds[1]).all()):
                continue
            v = (_mf(a[2]) ^ _mf(b[2])).volume()
            if v > thr_mm3:
                hits.append((a[0], b[0], round(float(v), 1)))
    return hits
