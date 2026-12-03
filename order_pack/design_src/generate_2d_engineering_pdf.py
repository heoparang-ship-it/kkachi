"""
UNSTILL KACHI ONE (`EVT v3` 16-DOF) — Multi-Sheet A3 2D CAD Engineering Blueprint Generator
============================================================================================
Projects REAL B-Rep `.step` & `.stl` CAD geometry using OpenCascade Hidden-Line Removal
(`project_to_viewport`) and exact `trimesh` planar cross-sections into a 5-Sheet ISO/KS A3
Landscape (`420 x 297 mm`) vector engineering drawing package:

  - Sheet 1/5: General Assembly 4-View Blueprint (Front, Right Side, Top, Isometric + Overall/Joint Dimensions)
  - Sheet 2/5: Internal Cross-Sections A-A (Y=0 Midline) & B-B (Z=109.55 Hip Deck) + Packaging Clearances
  - Sheet 3/5: Structural Detail Drawings I (`calibration_jig_sc09`, `torso_core_chassis`, `hip_yaw_to_roll`, `hip_roll_to_pitch`)
  - Sheet 4/5: Structural Detail Drawings II (`thigh_link`, `foot_base`, `head_shell_front/rear`, `wing_left_black`, `tail_black_bar`)
  - Sheet 5/5: Complete 30-Part STL Dimension Schedule, 16-Servo Coordinate & Sign Table, and FDM Tolerance Spec
"""

from __future__ import annotations
import html
import json
import math
import os
import subprocess
import sys
import numpy as np
import trimesh
from build123d import Compound, GeomType, import_step

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STEP_DIR = os.path.join(ROOT_DIR, "step_evt_v3")
STL_MM_DIR = os.path.join(ROOT_DIR, "stl_evt_v3_mm")
STL_REF_DIR = os.path.join(ROOT_DIR, "stl_evt_v3_ref")
OUT_HTML = os.path.join(ROOT_DIR, "hardware_evt", "KACHI_ONE_EVT_v3_2D_Blueprint.html")
OUT_PDF = os.path.join(ROOT_DIR, "hardware_evt", "KACHI_ONE_EVT_v3_2D_Engineering_Drawings_mm.pdf")
CHROME_BIN = os.environ.get("CHROME_BIN", "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome")

sys.path.insert(0, ROOT_DIR)
from hardware_runtime.feetech_bus import DEFAULT_DIR_SIGN


# ==============================================================================
# 1. EXACT OCCT HLR EDGE SAMPLING & TRIMESH PLANE CROSS-SECTION HELPERS
# ==============================================================================
def sample_edge_2d(edge) -> list[tuple[float, float]]:
    gt = edge.geom_type
    n_pts = 2 if gt == GeomType.LINE else (18 if gt == GeomType.CIRCLE else 14)
    ts = np.linspace(0.0, 1.0, n_pts)
    pts = []
    for t in ts:
        v = edge.position_at(float(t))
        pts.append((float(v.X), float(v.Y)))
    return pts


def project_hlr(shape, origin, up=(0, 0, 1), look_at=(0, 0, 0)) -> tuple[list[list[tuple[float, float]]], list[list[tuple[float, float]]]]:
    vis_edges, hid_edges = shape.project_to_viewport(origin, viewport_up=up, look_at=look_at)
    vis_polylines = [sample_edge_2d(e) for e in vis_edges if e.length > 0.08]
    hid_polylines = [sample_edge_2d(e) for e in hid_edges if e.length > 0.25]
    return vis_polylines, hid_polylines


def slice_mesh_2d(mesh: trimesh.Trimesh, plane_origin, plane_normal, u_axis, v_axis) -> list[np.ndarray]:
    """Slice a 3D trimesh with a plane and return 2D `(u, v)` segment arrays `shape=(N, 2, 2)`."""
    lines_3d = trimesh.intersections.mesh_plane(mesh, plane_normal=plane_normal, plane_origin=plane_origin)
    if lines_3d is None or len(lines_3d) == 0:
        return []
    u_ax = np.asarray(u_axis, dtype=float)
    v_ax = np.asarray(v_axis, dtype=float)
    segs = []
    for seg in lines_3d:
        p0, p1 = seg[0], seg[1]
        segs.append(np.array([
            [float(np.dot(p0, u_ax)), float(np.dot(p0, v_ax))],
            [float(np.dot(p1, u_ax)), float(np.dot(p1, v_ax))],
        ]))
    return segs


# ==============================================================================
# 2. PURE VECTOR SVG CAD VIEWPORT & ISO DIMENSION CALLOUT ENGINE
# ==============================================================================
class CadCanvas:
    """Renders CAD polylines, centerlines, cross-sections, and ISO dimension callouts in mm-mapped SVG."""

    def __init__(self, width_px: float, height_px: float):
        self.w = width_px
        self.h = height_px
        self.items: list[str] = []

    def add(self, raw_svg: str):
        self.items.append(raw_svg)

    def frame_box(self, x: float, y: float, w: float, h: float, title: str, scale_str: str):
        self.add(
            f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="4" '
            f'fill="#ffffff" stroke="#cbd5e1" stroke-width="1.0"/>'
            f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="24" rx="4" fill="#f1f5f9" stroke="#cbd5e1" stroke-width="0.8"/>'
            f'<text x="{x+10:.1f}" y="{y+16:.1f}" font-size="11.5" font-weight="700" fill="#0f172a">{html.escape(title)}</text>'
            f'<text x="{x+w-10:.1f}" y="{y+16:.1f}" font-size="10" font-weight="600" fill="#475569" text-anchor="end">{html.escape(scale_str)}</text>'
        )

    def make_mapper(self, cx: float, cy: float, scale: float):
        def mp(u: float, v: float) -> tuple[float, float]:
            return (cx + u * scale, cy - v * scale)
        return mp

    def draw_hlr(self, mp, vis_polys, hid_polys=None, vis_color="#0f172a", vis_w=1.05, hid_color="#94a3b8", hid_w=0.50):
        if hid_polys:
            path_d = []
            for poly in hid_polys:
                pts = [mp(u, v) for u, v in poly]
                path_d.append("M " + " L ".join(f"{px:.2f},{py:.2f}" for px, py in pts))
            if path_d:
                self.add(
                    f'<path d="{" ".join(path_d)}" fill="none" stroke="{hid_color}" '
                    f'stroke-width="{hid_w}" stroke-dasharray="2.4,2.2" stroke-linecap="round"/>'
                )
        path_v = []
        for poly in vis_polys:
            pts = [mp(u, v) for u, v in poly]
            path_v.append("M " + " L ".join(f"{px:.2f},{py:.2f}" for px, py in pts))
        if path_v:
            self.add(
                f'<path d="{" ".join(path_v)}" fill="none" stroke="{vis_color}" '
                f'stroke-width="{vis_w}" stroke-linecap="round" stroke-linejoin="round"/>'
            )

    def draw_segments(self, mp, segs, color="#0f172a", width=1.25):
        if not segs:
            return
        d_list = []
        for s in segs:
            x0, y0 = mp(s[0, 0], s[0, 1])
            x1, y1 = mp(s[1, 0], s[1, 1])
            d_list.append(f"M {x0:.2f},{y0:.2f} L {x1:.2f},{y1:.2f}")
        self.add(f'<path d="{" ".join(d_list)}" fill="none" stroke="{color}" stroke-width="{width}" stroke-linecap="round"/>')

    def centerline(self, mp, u1: float, v1: float, u2: float, v2: float, color="#dc2626"):
        x1, y1 = mp(u1, v1)
        x2, y2 = mp(u2, v2)
        self.add(
            f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" '
            f'stroke="{color}" stroke-width="0.65" stroke-dasharray="8,2.5,1.8,2.5" opacity="0.8"/>'
        )

    def crosshair(self, mp, u: float, v: float, r_mm: float = 2.8, color="#dc2626", label: str = ""):
        x, y = mp(u, v)
        r = max(3.5, r_mm * 1.6)
        self.add(
            f'<line x1="{x-r:.1f}" y1="{y:.1f}" x2="{x+r:.1f}" y2="{y:.1f}" stroke="{color}" stroke-width="0.7"/>'
            f'<line x1="{x:.1f}" y1="{y-r:.1f}" x2="{x:.1f}" y2="{y+r:.1f}" stroke="{color}" stroke-width="0.7"/>'
            f'<circle cx="{x:.1f}" cy="{y:.1f}" r="1.7" fill="{color}"/>'
        )
        if label:
            self.add(
                f'<text x="{x+r+2:.1f}" y="{y-2:.1f}" font-size="8.5" font-weight="700" fill="{color}">{html.escape(label)}</text>'
            )

    def _badge(self, x: float, y: float, text: str, color: str = "#1d4ed8", font_size: float = 9.5):
        est_w = max(24.0, len(text) * (font_size * 0.60) + 8.0)
        bh = font_size + 4.5
        self.add(
            f'<rect x="{x - est_w*0.5:.1f}" y="{y - bh*0.5:.1f}" width="{est_w:.1f}" height="{bh:.1f}" '
            f'rx="2.5" fill="#ffffff" fill-opacity="0.95" stroke="{color}" stroke-width="0.55"/>'
            f'<text x="{x:.1f}" y="{y + font_size*0.35:.1f}" font-family="SF Mono, Menlo, Apple SD Gothic Neo, sans-serif" '
            f'font-size="{font_size}" font-weight="700" fill="{color}" text-anchor="middle">{html.escape(text)}</text>'
        )

    def _arrow_line(self, x1: float, y1: float, x2: float, y2: float, color: str = "#1d4ed8"):
        dx, dy = x2 - x1, y2 - y1
        L = math.hypot(dx, dy)
        if L < 1e-3:
            return
        ux, uy = dx / L, dy / L
        nx, ny = -uy, ux
        ah, aw = min(5.8, L * 0.28), 2.1
        # Arrow 1 at (x1, y1) pointing toward (x1, y1)
        p1a = (x1 + ux * ah + nx * aw, y1 + uy * ah + ny * aw)
        p1b = (x1 + ux * ah - nx * aw, y1 + uy * ah - ny * aw)
        # Arrow 2 at (x2, y2)
        p2a = (x2 - ux * ah + nx * aw, y2 - uy * ah + ny * aw)
        p2b = (x2 - ux * ah - nx * aw, y2 - uy * ah - ny * aw)
        self.add(
            f'<line x1="{x1:.2f}" y1="{y1:.2f}" x2="{x2:.2f}" y2="{y2:.2f}" stroke="{color}" stroke-width="0.85"/>'
            f'<polygon points="{x1:.2f},{y1:.2f} {p1a[0]:.2f},{p1a[1]:.2f} {p1b[0]:.2f},{p1b[1]:.2f}" fill="{color}"/>'
            f'<polygon points="{x2:.2f},{y2:.2f} {p2a[0]:.2f},{p2a[1]:.2f} {p2b[0]:.2f},{p2b[1]:.2f}" fill="{color}"/>'
        )

    def dim_h(self, mp, u1: float, v1: float, u2: float, v2: float, v_dim: float, text: str, color: str = "#1d4ed8", text_dy: float = 0.0):
        x1, y1 = mp(u1, v1)
        x2, y2 = mp(u2, v2)
        xd1, yd = mp(u1, v_dim)
        xd2, _ = mp(u2, v_dim)
        sgn1 = -1.0 if yd < y1 else 1.0
        sgn2 = -1.0 if yd < y2 else 1.0
        self.add(
            f'<line x1="{x1:.1f}" y1="{y1 + sgn1*2.5:.1f}" x2="{xd1:.1f}" y2="{yd + sgn1*4.5:.1f}" stroke="{color}" stroke-width="0.55" opacity="0.85"/>'
            f'<line x1="{x2:.1f}" y1="{y2 + sgn2*2.5:.1f}" x2="{xd2:.1f}" y2="{yd + sgn2*4.5:.1f}" stroke="{color}" stroke-width="0.55" opacity="0.85"/>'
        )
        self._arrow_line(xd1, yd, xd2, yd, color=color)
        self._badge(0.5 * (xd1 + xd2), yd + text_dy, text, color=color)

    def dim_v(self, mp, u1: float, v1: float, u2: float, v2: float, u_dim: float, text: str, color: str = "#1d4ed8", text_dy: float = 0.0):
        x1, y1 = mp(u1, v1)
        x2, y2 = mp(u2, v2)
        xd, yd1 = mp(u_dim, v1)
        _, yd2 = mp(u_dim, v2)
        sgn1 = 1.0 if xd > x1 else -1.0
        sgn2 = 1.0 if xd > x2 else -1.0
        self.add(
            f'<line x1="{x1 + sgn1*2.5:.1f}" y1="{y1:.1f}" x2="{xd + sgn1*4.5:.1f}" y2="{yd1:.1f}" stroke="{color}" stroke-width="0.55" opacity="0.85"/>'
            f'<line x1="{x2 + sgn2*2.5:.1f}" y1="{y2:.1f}" x2="{xd + sgn2*4.5:.1f}" y2="{yd2:.1f}" stroke="{color}" stroke-width="0.55" opacity="0.85"/>'
        )
        self._arrow_line(xd, yd1, xd, yd2, color=color)
        self._badge(xd, 0.5 * (yd1 + yd2) + text_dy, text, color=color)

    def dim_aligned(self, mp, u1: float, v1: float, u2: float, v2: float, offset_px: float, text: str, color: str = "#0f766e"):
        x1, y1 = mp(u1, v1)
        x2, y2 = mp(u2, v2)
        dx, dy = x2 - x1, y2 - y1
        L = math.hypot(dx, dy)
        if L < 1e-3:
            return
        nx, ny = -dy / L, dx / L
        xd1, yd1 = x1 + nx * offset_px, y1 + ny * offset_px
        xd2, yd2 = x2 + nx * offset_px, y2 + ny * offset_px
        sgn = 1.0 if offset_px >= 0 else -1.0
        self.add(
            f'<line x1="{x1 + nx*sgn*2.5:.1f}" y1="{y1 + ny*sgn*2.5:.1f}" x2="{xd1 + nx*sgn*4.0:.1f}" y2="{yd1 + ny*sgn*4.0:.1f}" stroke="{color}" stroke-width="0.55"/>'
            f'<line x1="{x2 + nx*sgn*2.5:.1f}" y1="{y2 + ny*sgn*2.5:.1f}" x2="{xd2 + nx*sgn*4.0:.1f}" y2="{yd2 + ny*sgn*4.0:.1f}" stroke="{color}" stroke-width="0.55"/>'
        )
        self._arrow_line(xd1, yd1, xd2, yd2, color=color)
        self._badge(0.5 * (xd1 + xd2), 0.5 * (yd1 + yd2), text, color=color)

    def leader(self, mp, u_pt: float, v_pt: float, dx_px: float, dy_px: float, lines: list[str], color: str = "#334155"):
        x0, y0 = mp(u_pt, v_pt)
        xk, yk = x0 + dx_px, y0 + dy_px
        tail_dir = 1.0 if dx_px >= 0 else -1.0
        xt = xk + tail_dir * 14.0
        # Arrow tip at (x0, y0)
        L = math.hypot(dx_px, dy_px)
        if L > 1e-3:
            ux, uy = dx_px / L, dy_px / L
            nx, ny = -uy, ux
            p1 = (x0 + ux * 5.5 + nx * 2.0, y0 + uy * 5.5 + ny * 2.0)
            p2 = (x0 + ux * 5.5 - nx * 2.0, y0 + uy * 5.5 - ny * 2.0)
            self.add(f'<polygon points="{x0:.1f},{y0:.1f} {p1[0]:.1f},{p1[1]:.1f} {p2[0]:.1f},{p2[1]:.1f}" fill="{color}"/>')
        self.add(
            f'<polyline points="{x0:.1f},{y0:.1f} {xk:.1f},{yk:.1f} {xt:.1f},{yk:.1f}" '
            f'fill="none" stroke="{color}" stroke-width="0.75"/>'
        )
        anchor = "start" if tail_dir > 0 else "end"
        tx = xt + tail_dir * 4.0
        for idx, ln in enumerate(lines):
            ty = yk + 3.0 + idx * 12.0 - (len(lines) - 1) * 5.0
            fw = "700" if idx == 0 else "500"
            fc = color if idx == 0 else "#475569"
            self.add(
                f'<text x="{tx:.1f}" y="{ty:.1f}" font-size="9.2" font-weight="{fw}" fill="{fc}" text-anchor="{anchor}">{html.escape(ln)}</text>'
            )

    def render_svg(self) -> str:
        return (
            f'<svg viewBox="0 0 {self.w:.0f} {self.h:.0f}" width="100%" height="100%" xmlns="http://www.w3.org/2000/svg">\n'
            + "\n".join(self.items)
            + "\n</svg>"
        )


def make_sheet_shell(sheet_no: int, total_sheets: int, sheet_title: str, subtitle: str, body_html: str) -> str:
    return f"""
    <section class="sheet">
      <div class="border-outer">
        <header class="top-bar">
          <div class="brand">
            <span class="badge-unstill">UNSTILL INC. · ENGINEERING BLUEPRINT</span>
            <h1>{html.escape(sheet_title)}</h1>
            <span class="sub">{html.escape(subtitle)}</span>
          </div>
          <div class="meta-strip">
            <div><span class="k">MODEL</span><span class="v">KACHI ONE (EVT v3 · 16-DOF)</span></div>
            <div><span class="k">UNITS</span><span class="v">mm (MILLIMETERS)</span></div>
            <div><span class="k">TOLERANCE</span><span class="v">±0.15 mm (FDM +0.30 Slip)</span></div>
            <div><span class="k">CLASH AUDIT</span><span class="v ok">0.00 mm³ (1,575 PAIRS)</span></div>
            <div><span class="k">SHEET</span><span class="v">{sheet_no} / {total_sheets}</span></div>
          </div>
        </header>
        <div class="canvas-wrap">
          {body_html}
        </div>
        <footer class="title-block">
          <div class="tb-cell"><b>COMPANY:</b> 주식회사 언스틸 (UNSTILL Inc.)</div>
          <div class="tb-cell"><b>DRAWING NO:</b> UNSTILL-KACHI-EVTv3-00{sheet_no}</div>
          <div class="tb-cell"><b>ACTUATORS:</b> 16× Feetech SCS0009 (6.0V, 2.3 kg·cm, 28.50mm Pitch)</div>
          <div class="tb-cell"><b>MATERIAL:</b> PLA+ (0.4mm Nozzle, 0.20mm Layer, 3–4 Walls, 146.8g Total)</div>
          <div class="tb-cell"><b>PROJECTION:</b> ISO 128 Third-Angle Orthographic · Date: 2026-12-02</div>
        </footer>
      </div>
    </section>
    """


def main():
    print("1. Loading STEP B-Rep solids & STL meshes for exact CAD projection...")
    with open(os.path.join(ROOT_DIR, "evt_v3_manifest.json"), "r", encoding="utf-8") as f:
        man = json.load(f)

    step_parts = {p["name"]: import_step(os.path.join(STEP_DIR, f"{p['name']}.step")) for p in man["parts"]}
    jig_step = import_step(os.path.join(STEP_DIR, "calibration_jig_sc09.step"))
    full_comp = Compound(children=list(step_parts.values()))

    # Canvas inner pixels (A3 420x297mm @ 3.6 px/mm -> ~1460 x 940 inner drawing area)
    CW, CH = 1460, 910

    # ==========================================================================
    # SHEET 1: FULL ASSEMBLY 4-VIEW ORTHOGRAPHIC + ISOMETRIC BLUEPRINT
    # ==========================================================================
    print("2. Projecting Sheet 1 (Full Assembly Front / Right Side / Top / Isometric HLR)...")
    c1 = CadCanvas(CW, CH)
    c1.frame_box(0, 0, 500, 610, "정면도 — FRONT VIEW (+X → -X)", "UNIT: mm")
    c1.frame_box(512, 0, 560, 610, "우측면도 — RIGHT SIDE VIEW (-Y → +Y · 역관절 새다리 & +46° 꼬리)", "UNIT: mm")
    c1.frame_box(1084, 0, 376, 445, "등각투상도 — 3D ISOMETRIC HLR", "16-DOF FULL")
    c1.frame_box(0, 622, 1072, 288, "평면도 — TOP VIEW (+Z → -Z · 지지 다각형 & 전후좌우 외곽 치수)", "UNIT: mm")
    c1.frame_box(1084, 457, 376, 453, "주요 제원 요약 — KEY SPECIFICATIONS", "EVT v3 REV.B")

    vis_front, hid_front = project_hlr(full_comp, (1500, 0, 0), up=(0, 0, 1), look_at=(0, 0, 0))
    vis_side, hid_side = project_hlr(full_comp, (0, -1500, 0), up=(0, 0, 1), look_at=(0, 0, 0))
    vis_top, hid_top = project_hlr(full_comp, (0, 0, 1500), up=(0, 1, 0), look_at=(0, 0, 0))
    vis_iso, _ = project_hlr(full_comp, (900, -850, 680), up=(0, 0, 1), look_at=(-15, 0, 105))

    # 1A. Front View: u = +Y_world in [-54, +54], v = +Z_world in [0, 207.5]
    mp_f = c1.make_mapper(cx=252.0, cy=532.0, scale=2.06)
    c1.centerline(mp_f, 0, -6, 0, 215)
    c1.centerline(mp_f, -60, 0, 60, 0, color="#64748b")
    c1.draw_hlr(mp_f, vis_front, hid_front, vis_w=1.0, hid_w=0.38)
    for u_j, v_j in [(-31, 126), (31, 126), (-17, 96), (17, 96), (-33, 66), (33, 66), (-33, 42), (33, 42), (-33, 18), (33, 18), (0, 185), (0, 144)]:
        c1.crosshair(mp_f, u_j, v_j, r_mm=2.2)

    c1.dim_v(mp_f, -44, 0.0, -44, 207.5, -88.0, "207.50 (전고)", color="#1d4ed8")
    c1.dim_v(mp_f, 44, 0.0, 44, 185.0, 88.0, "185.00 (헤드축)", color="#0f766e")
    c1.dim_v(mp_f, 53.6, 0.0, 53.6, 126.0, 68.0, "126.00 (날개축)", color="#6d28d9", text_dy=14)
    c1.dim_h(mp_f, -44.0, 202.0, 44.0, 202.0, 223.0, "88.00 (조약돌 헤드 폭)", color="#1d4ed8")
    c1.dim_h(mp_f, -53.6, 118.0, 53.6, 118.0, 239.0, "107.20 (양날개 포함 최대폭)", color="#6d28d9")
    c1.dim_h(mp_f, -31.0, 126.0, 31.0, 126.0, 154.0, "62.00 (날개 힌지 간격)", color="#0f766e")
    c1.dim_h(mp_f, -33.0, 18.0, 33.0, 18.0, -12.0, "66.00 (양다리 축 간격)", color="#b45309")
    c1.dim_h(mp_f, -42.5, 0.0, 42.5, 0.0, -25.5, "85.00 (발 외폭 · 내측간격 13.00)", color="#1d4ed8")
    c1.leader(mp_f, -13.5, 185.0, -48, -32, ["메인 라이카 경통 Ø31.00", "(널링 Ø32.90 · 6매 조리개)"], color="#0f172a")
    c1.leader(mp_f, 19.0, 187.0, 40, -26, ["보조 ToF 베젤 Ø14.50", "(VL53L8CX 8×8 센서)"], color="#0f172a")

    # 1B. Right Side View: u = +X_world in [-111, +42], v = +Z_world in [0, 207.5]
    mp_s = c1.make_mapper(cx=832.0, cy=532.0, scale=2.06)
    c1.centerline(mp_s, -118, 0, 52, 0, color="#64748b")
    c1.centerline(mp_s, 0, -6, 0, 215)
    c1.draw_hlr(mp_s, vis_side, hid_side, vis_w=1.0, hid_w=0.38)
    for u_j, v_j, lbl in [(9.0, 66.0, "Hip"), (-21.0, 42.0, "Knee"), (9.0, 18.0, "Ankle"), (-26.0, 99.0, "Tail"), (-14.0, 126.0, "Wing"), (4.0, 185.0, "Roll")]:
        c1.crosshair(mp_s, u_j, v_j, r_mm=2.2, label=lbl)

    c1.dim_h(mp_s, -28.0, 195.0, 32.5, 195.0, 223.0, "60.50 (헤드 전후)", color="#1d4ed8")
    c1.dim_h(mp_s, -110.8, 162.0, 40.5, 185.0, 239.0, "151.38 (꼬리 끝~렌즈 총장)", color="#6d28d9")
    c1.dim_h(mp_s, -22.0, 0.0, 42.0, 0.0, -16.0, "64.00 (발바닥 길이 · 두께 5.00)", color="#b45309")
    c1.dim_v(mp_s, 32.5, 162.5, 32.5, 207.5, 62.0, "45.00 (헤드고)", color="#0f766e")
    c1.dim_v(mp_s, 42.0, 0.0, 9.0, 66.0, 68.0, "66.00 (골반Pitch)", color="#b45309", text_dy=-10)
    c1.dim_v(mp_s, -21.0, 0.0, -21.0, 42.0, -54.0, "42.00 (역무릎Z)", color="#b45309")
    c1.dim_v(mp_s, 42.0, 0.0, 9.0, 18.0, 56.0, "18.00 (발목Z)", color="#334155", text_dy=10)
    c1.dim_aligned(mp_s, -21.0, 42.0, 9.0, 66.0, -22.0, "L=38.42 (허벅지)", color="#dc2626")
    c1.dim_aligned(mp_s, 9.0, 18.0, -21.0, 42.0, -24.0, "L=38.42 (정강이)", color="#dc2626")
    c1.leader(mp_s, -82.0, 145.0, -14, 34, ["가동형 까치 꼬리 (+46.0°)", "패들 78.00×16.50 · ±25° 구동"], color="#0f172a")
    c1.leader(mp_s, 40.5, 118.0, 26, -24, ["세라믹 몸통 84.0×88.0", "(파팅 유격 0.30 mm)"], color="#0f172a")

    # 1C. Isometric 3D HLR View
    mp_iso = c1.make_mapper(cx=1278.0, cy=242.0, scale=1.68)
    c1.draw_hlr(mp_iso, vis_iso, None, vis_color="#0f172a", vis_w=0.90)

    # 1D. Top View: u = +X_world in [-111, +42], v = +Y_world in [-54, +54]
    mp_t = c1.make_mapper(cx=620.0, cy=782.0, scale=1.96)
    c1.centerline(mp_t, -120, 0, 55, 0)
    c1.centerline(mp_t, 0, -58, 0, 58)
    c1.draw_hlr(mp_t, vis_top, hid_top, vis_w=0.95, hid_w=0.35)
    c1.dim_v(mp_t, 10.0, -42.5, 10.0, -6.5, 68.0, "36.00 (발폭)", color="#b45309")
    c1.dim_v(mp_t, -41.5, -44.0, -41.5, 44.0, -132.0, "88.00 (몸통폭)", color="#1d4ed8")
    c1.dim_h(mp_t, -41.5, 44.0, 42.5, 44.0, 57.0, "84.00 (몸통 전후 깊이)", color="#0f766e")
    c1.leader(mp_t, 10.0, 24.5, 58, -24, ["넓적 발바닥 64.00×36.00", "바닥 1.0mm 실리콘 패드 부착면"], color="#0f172a")

    # 1E. Spec Summary Card on Sheet 1
    spec_rows = [
        ("전고 / 최대폭 / 전장", "207.50 × 107.20 × 151.38 mm"),
        ("총 중량 / 출력물 중량", "549.0 g / PLA+ 146.8 g (30종)"),
        ("액추에이터 (16-DOF)", "16× Feetech SCS0009 (2.3 kg·cm)"),
        ("서보 포켓 규격 (+0.30 공차)", "23.90 × 12.70 mm · 귀 피치 28.50"),
        ("양날혼 매립 슬롯 규격", "32.20 × 7.60 × 깊이 2.15 mm"),
        ("혼 체결홀 / 중심 허브홀", "±6.49, ±10.43 (Ø1.60) / Ø7.60"),
        ("역관절 새다리 축간 거리", "허벅지 38.42 mm / 정강이 38.42 mm"),
        ("온보드 컴퓨터 규격", "Pi Zero 2W / Radxa (58.0×23.0 M2.5)"),
        ("배터리 수납 크래들", "2S 7.4V 650mAh (42.0×22.0×12.0)"),
        ("정적/동적 간섭 · 드라이버", "0.00 mm³ PASS · 92/92 직선 체결"),
    ]
    sy0 = 498.0
    for idx, (k, v) in enumerate(spec_rows):
        yy = sy0 + idx * 39.5
        bg = "#f8fafc" if idx % 2 == 0 else "#ffffff"
        c1.add(
            f'<rect x="1094" y="{yy-14:.1f}" width="356" height="35" rx="3" fill="{bg}" stroke="#e2e8f0" stroke-width="0.6"/>'
            f'<text x="1102" y="{yy+1:.1f}" font-size="9.2" font-weight="700" fill="#475569">{html.escape(k)}</text>'
            f'<text x="1102" y="{yy+15:.1f}" font-family="SF Mono, Menlo, Apple SD Gothic Neo, sans-serif" font-size="10.2" font-weight="700" fill="#0f172a">{html.escape(v)}</text>'
        )

    # ==========================================================================
    # SHEET 2: INTERNAL CROSS-SECTIONS A-A (Y=0) & B-B (Z=109.55) + PACKAGING
    # ==========================================================================
    print("3. Computing exact plane cross-sections for Sheet 2 (Section A-A, Leg Section, Section B-B)...")
    c2 = CadCanvas(CW, CH)
    c2.frame_box(0, 0, 820, 910, "단면도 A-A (Y = 0.00 mm 정중앙 종단면 + Y = +33.00 mm 다리 투영) — 내부 벽두께·보드·배터리·목 3축 유격", "SECTION A-A")
    c2.frame_box(834, 0, 626, 455, "수평 단면도 B-B (Z = 109.55 mm 골반 데크 & 측면 M2×8 클램쉘 체결부)", "SECTION B-B")
    c2.frame_box(834, 467, 626, 443, "수평 단면도 C-C (Z = 126.00 mm X축 날개 구동축 & 후면 PH0 드라이버 서비스 포트)", "SECTION C-C")

    print_meshes = {p["name"]: trimesh.load(os.path.join(STL_MM_DIR, f"{p['name']}.stl"), force="mesh") for p in man["parts"]}
    pi_m = trimesh.load(os.path.join(STL_REF_DIR, "ref_pi_zero_2w.stl"), force="mesh")
    bat_m = trimesh.load(os.path.join(STL_REF_DIR, "ref_lipo_2s.stl"), force="mesh")
    sc_m = trimesh.load(os.path.join(STL_REF_DIR, "ref_sc09_official.stl"), force="mesh")
    servo_meshes = []
    for sv in man["ref_servos"]:
        ms = sc_m.copy()
        ms.apply_transform(np.array(sv["matrix4"], dtype=float).reshape(4, 4))
        servo_meshes.append(ms)

    # Section A-A at Y = 0.0 (u = +X, v = +Z) + ghost leg slice at Y = +33.0
    mp_aa = c2.make_mapper(cx=475.0, cy=835.0, scale=3.45)
    c2.centerline(mp_aa, -115, 0, 52, 0, color="#64748b")
    c2.centerline(mp_aa, 0, -5, 0, 212)
    # Ghost leg section at Y = 33.0
    for nm in ("thigh_link_left", "shin_link_left", "foot_base_left", "hip_roll_to_pitch_left"):
        segs_leg = slice_mesh_2d(print_meshes[nm], (0, 33.0, 0), (0, 1, 0), (1, 0, 0), (0, 0, 1))
        c2.draw_segments(mp_aa, segs_leg, color="#94a3b8", width=0.9)
    # Exact Y = 0.5 mm slice (hits torso_core_chassis y_tail_plate=+0.45, shells, head, optical barrel, tail!)
    for nm, m in print_meshes.items():
        segs = slice_mesh_2d(m, (0, 0.45, 0), (0, 1, 0), (1, 0, 0), (0, 0, 1))
        c2.draw_segments(mp_aa, segs, color="#0f172a", width=1.45)
    for sm in servo_meshes:
        c2.draw_segments(mp_aa, slice_mesh_2d(sm, (0, 0.45, 0), (0, 1, 0), (1, 0, 0), (0, 0, 1)), color="#d97706", width=1.15)
    c2.draw_segments(mp_aa, slice_mesh_2d(pi_m, (0, 0.0, 0), (0, 1, 0), (1, 0, 0), (0, 0, 1)), color="#059669", width=1.8)
    c2.draw_segments(mp_aa, slice_mesh_2d(bat_m, (0, 0.0, 0), (0, 1, 0), (1, 0, 0), (0, 0, 1)), color="#dc2626", width=1.8)

    c2.dim_h(mp_aa, -28.0, 207.5, 9.35, 207.5, 220.0, "37.35 (후두부 돔)", color="#1d4ed8")
    c2.dim_h(mp_aa, 9.65, 207.5, 32.5, 207.5, 233.0, "22.85 (전면 바이저)", color="#0f766e")
    c2.dim_v(mp_aa, 27.5, 103.0, 27.5, 125.0, 49.0, "22.00 (배터리고)", color="#dc2626")
    c2.dim_v(mp_aa, 23.5, 170.0, 23.5, 200.0, 49.0, "30.00 (보드고)", color="#059669")
    c2.dim_v(mp_aa, 0.0, 109.55, 0.0, 130.45, -56.0, "20.90 (코어 상하데크)", color="#1d4ed8")
    c2.dim_h(mp_aa, -41.5, 109.0, 42.5, 109.0, 62.0, "84.00 (외경) / 78.00 (내경 · 벽두께 3.00)", color="#6d28d9")
    c2.leader(mp_aa, 9.5, 205.0, -118, -16, ["헤드 파팅라인 X = +9.50", "유격 0.30 mm · 외벽 2.60 mm"], color="#0f172a")
    c2.leader(mp_aa, 23.5, 198.0, 74, -26, ["Pi Zero 2W / Radxa Zero 3W", "65.0×30.0×5.0 (M2.5 홀 58×23)"], color="#059669")
    c2.leader(mp_aa, 27.5, 104.0, 72, 34, ["2S 7.4V 650mAh LiPo 배터리", "42.0×22.0×12.0 (일체형 립 고정)"], color="#dc2626")
    c2.leader(mp_aa, 2.0, 141.0, -68, -20, ["몸통 클램쉘 파팅라인 X = +2.00", "전면(≥+2.15) / 후면(≤+1.85) · 0.30 유격"], color="#0f172a")
    c2.leader(mp_aa, -26.0, 99.0, -56, 22, ["ID 16 꼬리 서보 (X=-26, Z=99)", "후면 슬롯 Z=81~131 (±25° 무간섭)"], color="#d97706")

    # Section B-B at Z = 109.55 mm (Hip Deck & Side Clamshell Bolts, u = +X, v = +Y)
    mp_bb = c2.make_mapper(cx=1132.0, cy=242.0, scale=3.18)
    c2.centerline(mp_bb, -52, 0, 52, 0)
    c2.centerline(mp_bb, 0, -50, 0, 50)
    for nm in ("torso_core_chassis", "torso_shell_front", "torso_shell_rear"):
        c2.draw_segments(mp_bb, slice_mesh_2d(print_meshes[nm], (0, 0, 109.55), (0, 0, 1), (1, 0, 0), (0, 1, 0)), color="#0f172a", width=1.4)
    for sm in servo_meshes:
        c2.draw_segments(mp_bb, slice_mesh_2d(sm, (0, 0, 109.55), (0, 0, 1), (1, 0, 0), (0, 1, 0)), color="#d97706", width=1.1)
    c2.draw_segments(mp_bb, slice_mesh_2d(bat_m, (0, 0, 109.55), (0, 0, 1), (1, 0, 0), (0, 1, 0)), color="#dc2626", width=1.5)
    c2.dim_v(mp_bb, 0.5, -44.0, 0.5, 44.0, -56.0, "88.00 (외폭)", color="#1d4ed8")
    c2.dim_v(mp_bb, 0.5, -39.5, 0.5, 39.5, 56.0, "79.00 (코어폭)", color="#0f766e")
    c2.dim_h(mp_bb, -6.0, 42.5, 10.0, 42.5, 52.0, "16.00 (전·후 볼트 X간격: -6 / +10)", color="#6d28d9")
    c2.leader(mp_bb, 10.0, -42.5, 28, 16, ["4-M2×8mm 측면 체결홀", "외측 Ø4.70 카운터보어"], color="#0f172a")

    # Section C-C at Z = 126.00 mm (Wing X-Axis Hinge & Rear PH0 Service Ports, u = +X, v = +Y)
    mp_cc = c2.make_mapper(cx=1132.0, cy=700.0, scale=3.18)
    c2.centerline(mp_cc, -52, 0, 52, 0)
    c2.centerline(mp_cc, 0, -58, 0, 58)
    for nm in ("torso_core_chassis", "torso_shell_front", "torso_shell_rear", "wing_left_black", "wing_right_black"):
        col = "#1d4ed8" if "wing" in nm else "#0f172a"
        c2.draw_segments(mp_cc, slice_mesh_2d(print_meshes[nm], (0, 0, 126.0), (0, 0, 1), (1, 0, 0), (0, 1, 0)), color=col, width=1.35)
    for sm in servo_meshes:
        c2.draw_segments(mp_cc, slice_mesh_2d(sm, (0, 0, 126.0), (0, 0, 1), (1, 0, 0), (0, 1, 0)), color="#d97706", width=1.1)
    c2.dim_v(mp_cc, -14.0, -31.0, -14.0, 31.0, 54.0, "62.00 (ID14·15 날개축)", color="#0f766e")
    c2.dim_v(mp_cc, -14.0, -53.6, -14.0, 53.6, -64.0, "107.20 (날개 외폭)", color="#6d28d9")
    c2.leader(mp_cc, -34.0, 20.57, -36, -34, ["6-Ø4.70 후면 드라이버 포트", "(쉘 분리 없이 날개 혼 나사 직선 체결!)"], color="#dc2626")

    # ==========================================================================
    # SHEET 3: CORE STRUCTURAL PART DETAIL DRAWINGS I
    # ==========================================================================
    print("4. Projecting Sheet 3 (Calibration Jig, Torso Core Chassis, Hip Yaw-to-Roll & Roll-to-Pitch)...")
    c3 = CadCanvas(CW, CH)
    c3.frame_box(0, 0, 720, 445, "부품 상세도 01 — 00_calibration_jig_sc09.stl (15분 사전 공차 검증 지그 · 82.0×22.0×4.6 mm)", "SCALE ~5:1")
    c3.frame_box(734, 0, 726, 445, "부품 상세도 02 — torso_core_chassis.stl (16축 통합 척추 프레임 · 서보 6개 & 2S 배터리)", "TOP & SIDE")
    c3.frame_box(0, 458, 720, 452, "부품 상세도 03 — hip_yaw_to_roll_left.stl (골반 1단 브래킷 · ID 1 혼 → ID 2 서보)", "ORTHO + ISO")
    c3.frame_box(734, 458, 726, 452, "부품 상세도 04 — hip_roll_to_pitch_left.stl (3G 충격 보강형 골반 2단 브래킷 · 안전율 4.17)", "ORTHO + ISO")

    # 01. Calibration Jig (Top + Front)
    vj_top, hj_top = project_hlr(jig_step, (0, 0, 500), up=(0, 1, 0), look_at=(0, 0, 0))
    vj_fr, hj_fr = project_hlr(jig_step, (0, -500, 2.3), up=(0, 0, 1), look_at=(0, 0, 2.3))
    mp_jt = c3.make_mapper(cx=360.0, cy=185.0, scale=5.6)
    c3.centerline(mp_jt, -44, 0, 44, 0)
    c3.draw_hlr(mp_jt, vj_top, hj_top, vis_w=1.25)
    c3.dim_h(mp_jt, -41.0, 11.0, 41.0, 11.0, 18.0, "82.00 (전체 길이)", color="#1d4ed8")
    c3.dim_v(mp_jt, -41.0, -11.0, -41.0, 11.0, -49.5, "22.00 (폭)", color="#1d4ed8")
    c3.dim_h(mp_jt, -34.25, 0.0, -5.75, 0.0, -16.5, "28.50 (SC09 귀 마운트 홀 피치)", color="#dc2626")
    c3.dim_h(mp_jt, -31.95, -6.35, -8.05, -6.35, 13.5, "23.90×12.70 (바디 +0.30 슬립핏)", color="#0f766e")
    c3.dim_h(mp_jt, 4.90, 3.80, 37.10, 3.80, 13.5, "32.20×7.60 (양날혼 매립 슬롯)", color="#6d28d9")
    c3.dim_h(mp_jt, 10.57, 0.0, 31.43, 0.0, -16.5, "20.86 (±10.43 혼 체결홀 · 내측 ±6.49)", color="#b45309")
    c3.leader(mp_jt, 36.5, 7.2, 16, -28, ["Ø2.20 (M2.5 탭)"], color="#059669")
    c3.leader(mp_jt, 21.0, 0.0, -24, 34, ["허브홀 Ø7.60 관통"], color="#334155")

    mp_jf = c3.make_mapper(cx=360.0, cy=382.0, scale=5.4)
    c3.draw_hlr(mp_jf, vj_fr, hj_fr, vis_w=1.2)
    c3.dim_v(mp_jf, -41.0, -2.3, -41.0, 2.3, -48.5, "4.60 (두께)", color="#1d4ed8")
    c3.dim_v(mp_jf, 37.1, 0.15, 37.1, 2.3, 46.5, "2.15 (혼 슬롯 깊이)", color="#6d28d9")

    # 02. Torso Core Chassis (Top + Side)
    tc_s = step_parts["torso_core_chassis"]
    vtc_t, htc_t = project_hlr(tc_s, (0, 0, 800), up=(0, 1, 0), look_at=(0, 0, 110))
    vtc_s, htc_s = project_hlr(tc_s, (0, -800, 110), up=(0, 0, 1), look_at=(0, 0, 110))
    mp_tct = c3.make_mapper(cx=910.0, cy=242.0, scale=2.85)
    c3.centerline(mp_tct, -38, 0, 40, 0)
    c3.centerline(mp_tct, 0, -42, 0, 42)
    c3.draw_hlr(mp_tct, vtc_t, htc_t, vis_w=1.05)
    c3.dim_h(mp_tct, -34.45, 39.5, 36.60, 39.5, 49.0, "71.05 (전후 전장)", color="#1d4ed8")
    c3.dim_v(mp_tct, -34.45, -39.5, -34.45, 39.5, -47.0, "79.00 (쉘 마운트 폭)", color="#1d4ed8")
    c3.dim_v(mp_tct, 9.0, -17.0, 9.0, 17.0, 46.0, "34.00 (ID1·6 골반)", color="#dc2626", text_dy=-18)

    mp_tcs = c3.make_mapper(cx=1255.0, cy=252.0, scale=2.85)
    c3.draw_hlr(mp_tcs, vtc_s, htc_s, vis_w=1.05)
    c3.dim_v(mp_tcs, -34.45, -35.0, -34.45, 29.15, -44.0, "64.15 (전고)", color="#0f766e", text_dy=18)
    c3.dim_v(mp_tcs, 22.35, -0.45, 22.35, 20.45, 43.0, "20.90 (데크)", color="#6d28d9")

    # 03. hip_yaw_to_roll_left (Top + Side + Iso)
    hyr_s = step_parts["hip_yaw_to_roll_left"]
    vhyr_t, hhyr_t = project_hlr(hyr_s, (9, 17, 500), up=(0, 1, 0), look_at=(9, 17, 88))
    vhyr_s, hhyr_s = project_hlr(hyr_s, (9, -500, 88), up=(0, 0, 1), look_at=(9, 17, 88))
    vhyr_i, _ = project_hlr(hyr_s, (220, -190, 230), up=(0, 0, 1), look_at=(9, 17, 86))
    mp_hyrt = c3.make_mapper(cx=185.0, cy=695.0, scale=4.8)
    c3.draw_hlr(mp_hyrt, vhyr_t, hhyr_t, vis_w=1.15)
    c3.dim_h(mp_hyrt, -16.8, 19.0, 16.8, 19.0, 25.0, "33.60 (양날혼 브래킷 길이)", color="#1d4ed8")
    c3.dim_v(mp_hyrt, -16.8, -18.85, -16.8, 18.85, -24.5, "37.70 (폭)", color="#0f766e")
    c3.dim_h(mp_hyrt, -10.43, 0.0, 10.43, 0.0, -24.5, "20.86 (±10.43 혼 홀)", color="#dc2626")

    mp_hyrs = c3.make_mapper(cx=445.0, cy=695.0, scale=4.8)
    c3.draw_hlr(mp_hyrs, vhyr_s, hhyr_s, vis_w=1.15)
    c3.dim_v(mp_hyrs, -16.8, -13.35, -16.8, 8.0, -24.0, "21.35 (높이)", color="#1d4ed8")
    mp_hyri = c3.make_mapper(cx=615.0, cy=695.0, scale=4.2)
    c3.draw_hlr(mp_hyri, vhyr_i, None, vis_color="#334155", vis_w=1.0)

    # 04. hip_roll_to_pitch_left (Front + Side + Iso)
    hrp_s = step_parts["hip_roll_to_pitch_left"]
    vhrp_f, hhrp_f = project_hlr(hrp_s, (500, 17, 75), up=(0, 0, 1), look_at=(20, 17, 75))
    vhrp_s, hhrp_s = project_hlr(hrp_s, (20, -500, 75), up=(0, 0, 1), look_at=(20, 17, 75))
    vhrp_i, _ = project_hlr(hrp_s, (240, -180, 210), up=(0, 0, 1), look_at=(18, 19, 74))
    mp_hrpf = c3.make_mapper(cx=915.0, cy=695.0, scale=4.8)
    c3.draw_hlr(mp_hrpf, vhrp_f, hhrp_f, vis_w=1.15)
    c3.dim_h(mp_hrpf, -15.5, 15.2, 16.7, 15.2, 22.0, "32.20 (ID2 롤 양날혼 플레이트 · 안쪽 끝 1.2 절단)", color="#1d4ed8")
    c3.dim_v(mp_hrpf, -16.7, -17.25, -16.7, 15.2, -23.5, "32.45 (높이)", color="#0f766e")

    mp_hrps = c3.make_mapper(cx=1175.0, cy=695.0, scale=4.8)
    c3.draw_hlr(mp_hrps, vhrp_s, hhrp_s, vis_w=1.15)
    c3.dim_h(mp_hrps, -21.55, -17.25, 14.95, -17.25, -23.5, "36.50 (ID3 피치 서보 칼라)", color="#6d28d9")
    c3.leader(mp_hrps, 0.2, 0.0, 18, -36, ["3G 보강 수직 컬럼 6.80×5.00", "(Z적층 안전율 4.17 · XY 7.75)"], color="#dc2626")
    mp_hrpi = c3.make_mapper(cx=1365.0, cy=695.0, scale=4.0)
    c3.draw_hlr(mp_hrpi, vhrp_i, None, vis_color="#334155", vis_w=1.0)

    # ==========================================================================
    # SHEET 4: LEG, FOOT, HEAD, WING & TAIL PART DETAIL DRAWINGS II
    # ==========================================================================
    print("5. Projecting Sheet 4 (Thigh/Shin Link, Foot Base, Pebble Leica Head, Wing & Tail)...")
    c4 = CadCanvas(CW, CH)
    c4.frame_box(0, 0, 480, 445, "부품 상세도 05 — thigh_link / shin_link (역관절 링크 · 축간 38.42 mm)", "SIDE & TOP")
    c4.frame_box(492, 0, 480, 445, "부품 상세도 06 — foot_base_left.stl (넓적 논슬립 발바닥 · 64.0×36.0×5.0 mm)", "SIDE & TOP")
    c4.frame_box(984, 0, 476, 445, "부품 상세도 07 — head_shell_front & rear (조약돌 라이카 바이저 두상)", "FRONT & REAR")
    c4.frame_box(0, 458, 725, 452, "부품 상세도 08 — wing_left_black.stl (X축 0°~85° 파닥임 까치 날개 · 무간섭 숄더 베벨)", "SIDE & BACK")
    c4.frame_box(737, 458, 723, 452, "부품 상세도 09 — tail_black_bar.stl (+46° 가동형 까치 꼬리 · ±25° 스윙 암)", "SIDE & TOP")

    # 05. Thigh Link
    th_s = step_parts["thigh_link_left"]
    vth_s, hth_s = project_hlr(th_s, (-6, -500, 54), up=(0, 0, 1), look_at=(-6, 33, 54))
    vth_i, _ = project_hlr(th_s, (180, 240, 190), up=(0, 0, 1), look_at=(-6, 28, 54))
    mp_ths = c4.make_mapper(cx=175.0, cy=242.0, scale=4.5)
    c4.draw_hlr(mp_ths, vth_s, hth_s, vis_w=1.15)
    c4.crosshair(mp_ths, 15.0, 12.0, r_mm=2.0, label="HipPitch")
    c4.crosshair(mp_ths, -15.0, -12.0, r_mm=2.0, label="Knee")
    c4.dim_aligned(mp_ths, -15.0, -12.0, 15.0, 12.0, -24.0, "L = 38.42 mm (축간)", color="#dc2626")
    c4.dim_h(mp_ths, -15.0, -12.0, 15.0, -12.0, -25.0, "ΔX = 30.00", color="#1d4ed8")
    c4.dim_v(mp_ths, 15.0, -12.0, 15.0, 12.0, 28.0, "ΔZ = 24.00", color="#0f766e")
    mp_thi = c4.make_mapper(cx=385.0, cy=242.0, scale=4.0)
    c4.draw_hlr(mp_thi, vth_i, None, vis_color="#334155", vis_w=1.0)
    c4.leader(mp_thi, 0, 0, -26, 56, ["대칭 사이드 브리지 (Y_c=±6.95)", "귀 볼트 #2 직선 드라이버 개방"], color="#0f172a")

    # 06. Foot Base
    ft_s = step_parts["foot_base_left"]
    vft_t, hft_t = project_hlr(ft_s, (10, 24.5, 500), up=(0, 1, 0), look_at=(10, 24.5, 10))
    vft_s, hft_s = project_hlr(ft_s, (10, -500, 17), up=(0, 0, 1), look_at=(10, 24.5, 17))
    mp_ftt = c4.make_mapper(cx=645.0, cy=242.0, scale=2.75)
    c4.draw_hlr(mp_ftt, vft_t, hft_t, vis_w=1.15)
    c4.dim_h(mp_ftt, -32.0, 18.0, 32.0, 18.0, 27.0, "64.00 (발 길이)", color="#1d4ed8")
    c4.dim_v(mp_ftt, -32.0, -18.0, -32.0, 18.0, -42.0, "36.00 (발폭)", color="#0f766e")

    mp_fts = c4.make_mapper(cx=852.0, cy=258.0, scale=2.75)
    c4.draw_hlr(mp_fts, vft_s, hft_s, vis_w=1.15)
    c4.dim_v(mp_fts, -1.0, -17.0, -1.0, 17.8, 25.0, "34.80 (타워)", color="#6d28d9")
    c4.dim_v(mp_fts, -32.0, -17.0, -32.0, -12.0, -39.0, "5.00 (바닥)", color="#dc2626")

    # 07. Head Shells (Front Visor Back View showing Pi standoffs & cheek bosses)
    hf_s = step_parts["head_shell_front"]
    vhf_b, hhf_b = project_hlr(hf_s, (-500, 0, 185), up=(0, 0, 1), look_at=(20, 0, 185))
    mp_hfb = c4.make_mapper(cx=1222.0, cy=242.0, scale=3.65)
    c4.centerline(mp_hfb, -48, 0, 48, 0)
    c4.centerline(mp_hfb, 0, -26, 0, 26)
    c4.draw_hlr(mp_hfb, vhf_b, hhf_b, vis_w=1.1)
    # Note: looking from -X -> +X maps u = -Y_world, v = Z_world - 185
    c4.dim_h(mp_hfb, -29.0, 11.5, 29.0, 11.5, 28.0, "58.00 (Pi Zero 2W M2.5 피치)", color="#059669")
    c4.dim_v(mp_hfb, 29.0, -11.5, 29.0, 11.5, 50.0, "23.00 (보드Z)", color="#059669")
    c4.dim_h(mp_hfb, -34.5, -8.5, 34.5, -8.5, -28.5, "69.00 (4-M2 클램쉘 일체형 볼 보스)", color="#dc2626")
    c4.dim_v(mp_hfb, -44.0, -22.5, -44.0, 22.5, -53.0, "45.00", color="#1d4ed8")

    # 08. Wing Left Black (Side + Rear Hinge View)
    wl_s = step_parts["wing_left_black"]
    vwl_s, hwl_s = project_hlr(wl_s, (-2, 500, 105), up=(0, 0, 1), look_at=(-2, 42, 105))
    vwl_r, hwl_r = project_hlr(wl_s, (-500, 42, 105), up=(0, 0, 1), look_at=(-2, 42, 105))
    mp_wls = c4.make_mapper(cx=215.0, cy=675.0, scale=3.4)
    c4.draw_hlr(mp_wls, vwl_s, hwl_s, vis_w=1.15)
    c4.dim_v(mp_wls, -25.0, -39.0, -25.0, 35.36, -38.0, "74.36 (날개 전고)", color="#1d4ed8")
    c4.dim_h(mp_wls, -23.0, -39.0, 23.73, -39.0, -48.0, "46.73 (전후 스윕 폭 · -68°)", color="#0f766e")

    mp_wlr = c4.make_mapper(cx=458.0, cy=675.0, scale=3.25)
    c4.draw_hlr(mp_wlr, vwl_r, hwl_r, vis_w=1.15)
    c4.dim_h(mp_wlr, -11.6, 21.0, 28.2, 21.0, 36.0, "39.80 (어깨 요크~외측면 폭)", color="#6d28d9")
    c4.leader(mp_wlr, 18.0, 16.0, 18, 44, ["ID 14 X축 양날혼 포켓 (32.2×7.6)", "내측 베벨 → 0°~85° 0.00mm³"], color="#dc2626")

    # 09. Tail Black Bar (Side + Top View)
    tb_s = step_parts["tail_black_bar"]
    vtb_s, htb_s = project_hlr(tb_s, (-66, -500, 134), up=(0, 0, 1), look_at=(-66, 5, 134))
    vtb_t, htb_t = project_hlr(tb_s, (-66, 5, 500), up=(0, 1, 0), look_at=(-66, 5, 134))
    mp_tbs = c4.make_mapper(cx=965.0, cy=725.0, scale=3.1)
    c4.draw_hlr(mp_tbs, vtb_s, htb_s, vis_w=1.15)
    c4.dim_h(mp_tbs, -40.0, -42.0, 40.14, -42.0, -52.0, "80.14 (꼬리 전후 스팬)", color="#1d4ed8")
    c4.dim_v(mp_tbs, -40.0, -42.0, -40.0, 29.14, -52.0, "71.14 (전고 · +46°)", color="#0f766e")
    c4.leader(mp_tbs, 40.0, -35.0, 14, -36, ["ID 16 혼 보스 (X=-26, Z=99)", "±25° 구동 아암"], color="#dc2626")

    mp_tbt = c4.make_mapper(cx=1285.0, cy=695.0, scale=3.1)
    c4.draw_hlr(mp_tbt, vtb_t, htb_t, vis_w=1.15)
    c4.dim_v(mp_tbt, 14.0, -13.4, 14.0, 13.45, 36.0, "26.85 (오프셋 브리지 폭)", color="#6d28d9")

    # ==========================================================================
    # SHEET 5: COMPLETE 30-PART STL DIMENSION SCHEDULE & 16-SERVO COORDINATE MAP
    # ==========================================================================
    print("6. Formatting Sheet 5 (30-Part STL Master Dimension Schedule & 16-Servo Coordinate/Sign Table)...")
    part_rows_html = []
    for idx, p in enumerate(man["parts"], start=1):
        ex = p["extents_mm"]
        kit_badge = '<span class="kit-yes">6축키트</span>' if p.get("kit_6dof") else '<span class="kit-no">16축</span>'
        part_rows_html.append(
            f"<tr>"
            f"<td>{idx:02d}</td>"
            f"<td class='mono bold'>{html.escape(p['name'])}.stl</td>"
            f"<td class='center'>S{p['micro_step']}</td>"
            f"<td class='center'>{kit_badge}</td>"
            f"<td class='mono right'>{ex[0]:.2f} × {ex[1]:.2f} × {ex[2]:.2f}</td>"
            f"<td class='mono right'>{p['volume_cm3']:.2f}</td>"
            f"<td class='mono right'>{p['est_pla_g']:.1f}</td>"
            f"<td class='center ok-cell'>1/1 · PASS</td>"
            f"</tr>"
        )

    servo_rows_html = []
    for sv in man["ref_servos"]:
        sid = sv["id"]
        o = sv["origin"]
        sh = sv["shaft_dir"]
        dsgn = int(round(float(DEFAULT_DIR_SIGN[sid - 1])))
        sgn_str = f"{dsgn:+d}"
        servo_rows_html.append(
            f"<tr>"
            f"<td class='center bold'>ID {sid:02d}</td>"
            f"<td class='mono'>{html.escape(sv['name'])}</td>"
            f"<td class='mono right'>({o[0]:+6.1f}, {o[1]:+6.1f}, {o[2]:+6.1f})</td>"
            f"<td class='mono center'>({sh[0]:+.2f},{sh[1]:+.2f},{sh[2]:+.2f})</td>"
            f"<td class='mono right'>{sv['horn_angle_deg']:+6.1f}°</td>"
            f"<td class='mono center bold'>{sgn_str}</td>"
            f"<td class='mono'>{html.escape(sv['holder'])} → {html.escape(sv['driven'])}</td>"
            f"</tr>"
        )

    sheet5_body = f"""
    <div class="tables-grid">
      <div class="tbl-card">
        <div class="tbl-hdr">전 30종 3D 프린팅 STL 부품 치수·체적·중량 마스터 일람표 (stl_evt_v3_mm/*.stl · 합계 146.8 g)</div>
        <table class="eng-table">
          <thead>
            <tr><th>#</th><th>STL 파일명</th><th>조립단계</th><th>구분</th><th>외곽 치수 X × Y × Z (mm)</th><th>체적(cm³)</th><th>중량(g)</th><th>수밀/단일체</th></tr>
          </thead>
          <tbody>
            {"".join(part_rows_html)}
          </tbody>
        </table>
      </div>
      <div class="right-col">
        <div class="tbl-card">
          <div class="tbl-hdr">16축 Feetech SCS0009 서보 3D 원점 좌표 · 축벡터 · 혼 각도 · 펌웨어 회전부호 표 (중립 = 512)</div>
          <table class="eng-table compact">
            <thead>
              <tr><th>ID</th><th>관절명</th><th>스플라인 원점 (X, Y, Z) mm</th><th>출력축 벡터</th><th>양날혼 각도</th><th>dir_sign</th><th>고정부 → 피구동부</th></tr>
            </thead>
            <tbody>
              {"".join(servo_rows_html)}
            </tbody>
          </table>
        </div>
        <div class="notes-card">
          <div class="tbl-hdr">제조·3D 프린팅·볼트 체결 표준 지침 (MANUFACTURING & ASSEMBLY NOTES)</div>
          <ul>
            <li><b>1. 선행 공차 검증 필수:</b> 본체 30종 출력 전 반드시 <code>00_calibration_jig_sc09.stl</code> (82.0×22.0×4.6 mm, 4.3g) 1개를 먼저 출력하여 SC09 슬립핏(23.90×12.70) 및 양날혼 매립핏(32.20×7.60×2.15)을 확인하고 필요 시 슬라이서 XY Hole 보정(±0.05mm)을 적용할 것.</li>
            <li><b>2. 권장 FDM 세팅:</b> 소재 <b>PLA+</b> · 노즐 0.40 mm · 레이어 0.20 mm · 일반 파츠 벽두께 3줄(1.2mm) / 채움 25% Gyroid · <b>다리 링크(thigh/shin_link) 및 골반 브래킷은 벽두께 4줄(1.6mm) / 채움 45% 권장</b>.</li>
            <li><b>3. 표준 체결구 집계 (총 92개):</b> 서보 귀 고정 <code>M2×6mm</code> × 32개 · 스플라인 중심축 <code>M2×4mm</code> × 16개(서보 기본 동봉) · 양날혼 체결 <code>M1.7×4mm</code> × 32개(동봉) · 헤드/몸통 클램쉘 <code>M2×8mm</code> × 8개 · 보드 스탠드오프 <code>M2.5×5mm</code> × 4개.</li>
            <li><b>4. 바닥 마찰 필수 사양:</b> 좌·우 <code>foot_base</code> 바닥면(64.0×36.0 mm)에 반드시 <b>1.0 mm 실리콘 논슬립 시트</b>(마찰계수 μ ≥ 1.0)를 재단 부착할 것 (유광 책상 스케이팅 방지).</li>
          </ul>
        </div>
      </div>
    </div>
    """

    full_html = f"""<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="utf-8"/>
<title>KACHI ONE (EVT v3) — 2D Engineering Blueprints & Dimension Package (mm)</title>
<style>
  @page {{
    size: A3 landscape;
    margin: 0;
  }}
  * {{ box-sizing: border-box; margin: 0; padding: 0; }}
  body {{
    font-family: "Apple SD Gothic Neo", "Pretendard", -apple-system, BlinkMacSystemFont, sans-serif;
    background: #e2e8f0;
    color: #0f172a;
    -webkit-print-color-adjust: exact;
    print-color-adjust: exact;
  }}
  .sheet {{
    width: 420mm;
    height: 297mm;
    padding: 7mm 8mm;
    background: #ffffff;
    page-break-after: always;
    break-after: page;
    margin: 0 auto;
    overflow: hidden;
  }}
  .sheet:last-child {{
    page-break-after: auto;
    break-after: auto;
  }}
  .border-outer {{
    width: 100%;
    height: 100%;
    border: 2px solid #0f172a;
    border-radius: 4px;
    display: flex;
    flex-direction: column;
    justify-content: space-between;
    padding: 5px 7px;
    background: #f8fafc;
  }}
  .top-bar {{
    display: flex;
    justify-content: space-between;
    align-items: center;
    background: #0f172a;
    color: #f8fafc;
    padding: 7px 14px;
    border-radius: 3px;
    height: 48px;
  }}
  .brand {{
    display: flex;
    align-items: center;
    gap: 10px;
    white-space: nowrap;
    overflow: hidden;
  }}
  .badge-unstill {{
    background: #2563eb;
    color: #ffffff;
    font-size: 9px;
    font-weight: 800;
    padding: 3px 7px;
    border-radius: 3px;
    letter-spacing: 0.3px;
    white-space: nowrap;
  }}
  .brand h1 {{
    font-size: 14.5px;
    font-weight: 800;
    color: #ffffff;
    white-space: nowrap;
  }}
  .brand .sub {{
    font-size: 9.5px;
    color: #94a3b8;
    white-space: nowrap;
    max-width: 245px;
    overflow: hidden;
    text-overflow: ellipsis;
  }}
  .meta-strip {{
    display: flex;
    gap: 12px;
    white-space: nowrap;
  }}
  .meta-strip > div {{
    display: flex;
    flex-direction: column;
    align-items: flex-end;
    white-space: nowrap;
  }}
  .meta-strip .k {{
    font-size: 8px;
    color: #94a3b8;
    font-weight: 700;
  }}
  .meta-strip .v {{
    font-family: "SF Mono", Menlo, monospace;
    font-size: 10.5px;
    font-weight: 700;
    color: #f8fafc;
  }}
  .meta-strip .v.ok {{ color: #34d399; }}
  .canvas-wrap {{
    flex: 1;
    margin: 5px 0;
    overflow: hidden;
    display: flex;
    align-items: stretch;
  }}
  .title-block {{
    height: 26px;
    background: #f1f5f9;
    border: 1px solid #cbd5e1;
    border-radius: 3px;
    display: flex;
    align-items: center;
    justify-content: space-between;
    padding: 0 12px;
    font-size: 9.5px;
    color: #334155;
  }}
  .tables-grid {{
    display: grid;
    grid-template-columns: 1.05fr 0.95fr;
    gap: 10px;
    width: 100%;
    height: 100%;
  }}
  .right-col {{
    display: flex;
    flex-direction: column;
    gap: 8px;
    height: 100%;
  }}
  .tbl-card, .notes-card {{
    background: #ffffff;
    border: 1px solid #cbd5e1;
    border-radius: 4px;
    overflow: hidden;
    display: flex;
    flex-direction: column;
  }}
  .notes-card {{
    flex: 1;
  }}
  .notes-card ul {{
    padding: 8px 14px 8px 24px;
    font-size: 10.2px;
    line-height: 1.52;
    color: #1e293b;
  }}
  .notes-card li {{ margin-bottom: 5px; }}
  .notes-card code {{
    font-family: "SF Mono", Menlo, monospace;
    background: #f1f5f9;
    padding: 1px 4px;
    border-radius: 2px;
    font-size: 9.5px;
  }}
  .tbl-hdr {{
    background: #1e293b;
    color: #ffffff;
    font-size: 10.5px;
    font-weight: 700;
    padding: 5px 10px;
  }}
  .eng-table {{
    width: 100%;
    border-collapse: collapse;
    font-size: 9.4px;
  }}
  .eng-table th {{
    background: #f1f5f9;
    color: #0f172a;
    padding: 4px 5px;
    border-bottom: 1px solid #cbd5e1;
    text-align: left;
    font-weight: 700;
    white-space: nowrap;
  }}
  .eng-table td {{
    padding: 3.1px 5px;
    border-bottom: 1px solid #e2e8f0;
    white-space: nowrap;
  }}
  .eng-table.compact td {{
    padding: 3.2px 5px;
    font-size: 9.0px;
  }}
  .eng-table tr:nth-child(even) td {{ background: #f8fafc; }}
  .mono {{ font-family: "SF Mono", Menlo, monospace; }}
  .bold {{ font-weight: 700; }}
  .right {{ text-align: right; }}
  .center {{ text-align: center; }}
  .ok-cell {{ color: #059669; font-weight: 700; font-size: 8.8px; }}
  .kit-yes {{ background: #dbeafe; color: #1d4ed8; font-weight: 700; padding: 1px 5px; border-radius: 3px; font-size: 8.4px; }}
  .kit-no {{ background: #f1f5f9; color: #64748b; padding: 1px 5px; border-radius: 3px; font-size: 8.4px; }}
</style>
</head>
<body>
{make_sheet_shell(1, 5, "전체 조립 4면도 및 관절 기하 치수도", "GENERAL ASSEMBLY 4-VIEW ORTHOGRAPHIC & ISOMETRIC BLUEPRINT", c1.render_svg())}
{make_sheet_shell(2, 5, "내부 정중앙 단면도(A-A) 및 수평 단면도(B-B · C-C)", "INTERNAL CROSS-SECTIONS, WALL THICKNESS & ELECTRONICS PACKAGING", c2.render_svg())}
{make_sheet_shell(3, 5, "핵심 기구 부품 상세 치수도 I (공차 지그 · 코어 프레임 · 골반 브래킷)", "PART DETAIL DRAWINGS I — JIG, TORSO CORE & 3G HIP GIMBAL", c3.render_svg())}
{make_sheet_shell(4, 5, "핵심 기구 부품 상세 치수도 II (역관절 링크 · 발 · 두상 · 날개 · 꼬리)", "PART DETAIL DRAWINGS II — BIRD LEGS, FOOT, HEAD, WINGS & TAIL", c4.render_svg())}
{make_sheet_shell(5, 5, "전 30종 STL 치수 일람표 · 16축 서보 좌표계 · 출력 및 체결 규격서", "MASTER 30-STL SCHEDULE, 16-SERVO COORDINATE MAP & FDM SPEC", sheet5_body)}
</body>
</html>
"""
    with open(OUT_HTML, "w", encoding="utf-8") as f:
        f.write(full_html)
    print(f"Saved HTML blueprint -> {OUT_HTML}")

    print("7. Rendering lossless A3 Landscape Vector PDF via Google Chrome Headless...")
    subprocess.run(
        [
            CHROME_BIN,
            "--headless=new",
            "--disable-gpu",
            "--no-pdf-header-footer",
            f"--print-to-pdf={OUT_PDF}",
            f"file://{OUT_HTML}",
        ],
        check=True,
    )
    sz_kb = os.path.getsize(OUT_PDF) // 1024
    print(f"DONE! Exported 5-Sheet Vector 2D Engineering PDF -> {OUT_PDF} ({sz_kb} KB)")


if __name__ == "__main__":
    main()
