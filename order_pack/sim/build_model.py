"""까치 EVT v3 → MuJoCo 모델 (무게·관성은 실제 출력 STL과 서보 3D 모델에서 계산)."""
import json, math, os, sys
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
ASSETS = os.path.join(HERE, "assets")
GEN = os.path.join(HERE, "_gen")
os.makedirs(GEN, exist_ok=True)
REF_SERVO = os.path.join(ASSETS, "ref_sc09_official.stl")  # 서보 공식 모델 (m, 서보 기준 좌표)
MAN = json.load(open(os.path.join(ASSETS, "evt_v3_manifest.json")))

# 서보 사양 (판매처 표기, 6V): 13.2 g, 최대 2.3 kg·cm, 연속 0.7 kg·cm, 0.1 s/60°
SERVO_G = 13.2
CABLE_SCREW_G = 4.0      # 서보마다 선·나사 몫
HORN_G = 1.0
STALL_NM = 2.3 * 0.0980665
RATED_NM = 0.7 * 0.0980665
OMEGA0 = math.radians(60) / 0.1

# 몸(바디) 정의: 이름, 부모, 관절 원점(mm), 관절축, 관절이름, 이 몸에 붙는 출력 부품
BODIES = [
    ("torso", None, None, None, None,
     ["torso_core_chassis", "torso_shell_front", "torso_shell_rear"]),
]
for side, s in (("left", 1), ("right", -1)):
    BODIES += [
        (f"{side}_hipyaw", "torso", (9, 17 * s, 96), (0, 0, 1), f"{side}_hip_yaw", [f"hip_yaw_to_roll_{side}"]),
        (f"{side}_hiproll", f"{side}_hipyaw", (19, 17 * s, 83.5), (1, 0, 0), f"{side}_hip_roll", [f"hip_roll_to_pitch_{side}"]),
        (f"{side}_thigh", f"{side}_hiproll", (9, 33 * s, 66), (0, 1, 0), f"{side}_hip_pitch", [f"thigh_link_{side}"]),
        (f"{side}_shin", f"{side}_thigh", (-21, 33 * s, 42), (0, 1, 0), f"{side}_knee", [f"shin_link_{side}"]),
        (f"{side}_foot", f"{side}_shin", (9, 33 * s, 18), (0, 1, 0), f"{side}_ankle", [f"foot_base_{side}"]),
    ]
BODIES += [
    ("neckyaw", "torso", (0, 0, 144), (0, 0, 1), "neck_yaw", ["neck_yaw_to_pitch"]),
    ("neckpitch", "neckyaw", (0, 14, 155.5), (0, 1, 0), "neck_pitch", ["neck_pitch_to_roll"]),
    ("head", "neckpitch", (4, 0, 185), (1, 0, 0), "head_roll",
     ["head_shell_rear", "head_shell_front", "head_faceplate", "head_lens_barrel", "head_lens_glass",
      "head_iris_blades", "head_lens_aux", "head_lens_aux_glass", "head_power_led"]),
    ("lwing", "torso", (-14, 31, 126), (1, 0, 0), "left_wing", ["wing_left_black", "wing_left_sapphire"]),
    ("rwing", "torso", (-14, -31, 126), (-1, 0, 0), "right_wing", ["wing_right_black", "wing_right_sapphire"]),
    ("tail", "torso", (-26, 14, 99), (0, 1, 0), "tail_pitch", ["tail_black_bar", "tail_sapphire_tip"]),
]
# 관절 순서 = 서보 ID 1..16 (데몬과 같은 순서)
JOINT_ORDER = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
               "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle",
               "neck_yaw", "neck_pitch", "head_roll", "left_wing", "right_wing", "tail_pitch"]
HOLDER_TO_BODY = {}
for b in BODIES:
    for p in b[5]:
        HOLDER_TO_BODY[p] = b[0]


def part_mass_g(name, mass_scale):
    for p in MAN["parts"]:
        if p["name"] == name:
            return p["est_pla_g"] * mass_scale
    raise KeyError(name)


def build(out_xml, mass_scale=1.0, extra_torso_g=0.0, kp=2.0, armature=5e-4, friction=0.9,
          frictionloss=0.01, stall_nm=STALL_NM, write_meshes=True, backlash_deg=0.0):
    body_world = {b[0]: (np.array(b[2], float) if b[2] else np.zeros(3)) for b in BODIES}
    # 부품 질량 모으기: (body, trimesh(mm), mass_g)
    items = {b[0]: [] for b in BODIES}
    meshes_xml = []
    for b in BODIES:
        for p in b[5]:
            m = trimesh.load(os.path.join(ASSETS, f"{p}.stl"))
            items[b[0]].append((m, part_mass_g(p, mass_scale), p))
    ref = trimesh.load(REF_SERVO)
    for s in MAN["ref_servos"]:
        M = np.array(s["matrix4"]).reshape(4, 4)
        v = ref.vertices * 1000.0
        vw = v @ M[:3, :3].T + M[:3, 3]
        sm = trimesh.Trimesh(vw, ref.faces, process=False)
        name = f"servo{s['id']:02d}"
        if write_meshes:
            sm.export(os.path.join(GEN, f"{name}.stl"))
        holder = HOLDER_TO_BODY[s["holder"]]
        items[holder].append((sm, SERVO_G + CABLE_SCREW_G, name))
        driven = HOLDER_TO_BODY[s["driven"]]
        hub = trimesh.creation.icosphere(radius=4.0)
        hub.apply_translation(np.array(s["origin"], float))
        items[driven].append((hub, HORN_G, f"horn{s['id']:02d}"))
    if extra_torso_g > 0:  # 배터리+작은 컴퓨터 등 (무선 2단계)
        box = trimesh.creation.box(extents=(12, 42, 22))
        box.apply_translation((27.5, 0, 114))
        items["torso"].append((box, extra_torso_g, "battery_board"))

    inert = {}
    total = 0.0
    for bname, lst in items.items():
        mt = sum(g for _, g, _ in lst) / 1000.0
        com = sum((g / 1000.0) * m.center_mass for m, g, _ in lst) / mt
        I = np.zeros((3, 3))
        for m, g, _ in lst:
            mk = g / 1000.0
            vol = abs(m.volume)
            Ic = m.moment_inertia * (mk / (vol * 1.0)) if vol > 0 else np.zeros((3, 3))  # density=1 기준
            d = m.center_mass - com
            I += Ic + mk * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
        I *= 1e-6  # mm² → m²
        inert[bname] = (mt, (com - body_world[bname]) / 1000.0, I)
        total += mt

    def fmt(v):
        return " ".join(f"{x:.6g}" for x in v)

    def inertial_xml(b):
        mt, com, I = inert[b]
        w, V = np.linalg.eigh(I)
        if np.linalg.det(V) < 0:
            V[:, 0] *= -1
        q = trimesh.transformations.quaternion_from_matrix(np.vstack([np.hstack([V, [[0], [0], [0]]]), [0, 0, 0, 1]]))
        w = np.maximum(w, 1e-10)
        return f'<inertial pos="{fmt(com)}" quat="{fmt(q)}" mass="{mt:.6g}" diaginertia="{fmt(w)}"/>'

    # 메시 에셋 (보기용)
    assets = []
    for bname, lst in items.items():
        for m, g, n in lst:
            if n.startswith("horn") or n == "battery_board":
                continue
            assets.append(f'<mesh name="{n}" file="{GEN if n.startswith("servo") else ASSETS}/{n}.stl" scale="0.001 0.001 0.001"/>')

    def color(n):
        if n.startswith("servo"): return "0.15 0.15 0.18 1"
        if "shell" in n and "torso" in n: return "0.93 0.93 0.9 1"
        if "sapphire" in n: return "0.1 0.25 0.75 1"
        if "barrel" in n: return "0.75 0.75 0.78 1"
        return "0.08 0.08 0.09 1"

    children = {}
    for b in BODIES:
        children.setdefault(b[1], []).append(b)

    def body_xml(b, depth):
        name, parent, org, axis, jname, parts = b
        pw = body_world[parent] if parent else np.zeros(3)
        pos = (body_world[name] - pw) / 1000.0
        ind = "  " * depth
        s = [f'{ind}<body name="{name}" pos="{fmt(pos)}">']
        if parent is None:
            s.append(f'{ind}  <freejoint name="root"/>')
            s.append(f'{ind}  <site name="imu" pos="0 0 0.112" size="0.003"/>')
        else:
            if backlash_deg > 0:
                b_ = math.radians(backlash_deg) / 2
                s.append(f'{ind}  <joint name="{jname}_m" axis="{fmt(axis)}" class="servo"/>')
                s.append(f'{ind}  <inertial pos="0 0 0" mass="0.0005" diaginertia="1e-9 1e-9 1e-9"/>')
                s.append(f'{ind}  <body name="{name}_p">')
                s.append(f'{ind}  <joint name="{jname}" axis="{fmt(axis)}" limited="true" range="{-b_:.5f} {b_:.5f}" damping="0.0005" armature="1e-6" solreflimit="0.002 1"/>')
            else:
                s.append(f'{ind}  <joint name="{jname}" axis="{fmt(axis)}" class="servo"/>')
        s.append(f"{ind}  " + inertial_xml(name))
        off = -body_world[name] / 1000.0
        for m, g, n in items[name]:
            if n.startswith("horn") or n == "battery_board":
                continue
            s.append(f'{ind}  <geom class="vis" mesh="{n}" pos="{fmt(off)}" rgba="{color(n)}"/>')
        if name.endswith("_foot"):
            sgn = 1 if name.startswith("left") else -1
            # 발바닥: 64 x 36 mm, 중심 X=+10, Y=±24.5, 바닥 Z=0 (1mm 실리콘 패드)
            c = np.array([10.0, 24.5 * sgn, 1.0]) / 1000.0 + off
            s.append(f'{ind}  <geom name="{name}_sole" class="col" type="box" size="0.032 0.018 0.001" pos="{fmt(c)}"/>')
            for cx in (-0.020, 0.040):
                for cy in (-0.016, 0.016):
                    p = np.array([10 / 1000 + cx, 24.5 * sgn / 1000 + cy * 1.0, 0.0]) + off
                    s.append(f'{ind}  <site name="{name}_c{cx}_{cy}" pos="{fmt(p)}" size="0.001"/>')
        else:
            # 넘어짐 감지용: 몸통·머리·정강이·허벅지 등은 바닥과만 부딪힘 (단순한 상자)
            if name in ("torso", "head"):
                mt, com, I = inert[name]
                s.append(f'{ind}  <geom class="col" type="sphere" size="0.03" pos="{fmt(com)}"/>')
        for c in children.get(name, []):
            s += body_xml(c, depth + 1)
        if parent is not None and backlash_deg > 0:
            s.append(f"{ind}  </body>")
        s.append(f"{ind}</body>")
        return s

    acts = []
    for j in JOINT_ORDER:
        acts.append(f'<position name="{j}" joint="{j}{"_m" if backlash_deg > 0 else ""}" kp="{kp}" forcerange="{-stall_nm:.5f} {stall_nm:.5f}" forcelimited="true" ctrlrange="-3 3"/>')

    xml = f"""<mujoco model="kachi_evt_v3">
  <compiler angle="radian" inertiafromgeom="false" meshdir="{HERE}"/>
  <option timestep="0.0005" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <default>
    <default class="servo">
      <joint damping="{stall_nm / OMEGA0:.5f}" armature="{armature}" frictionloss="{frictionloss}" limited="false"/>
    </default>
    <default class="vis"><geom type="mesh" contype="0" conaffinity="0" group="1" mass="0"/></default>
    <default class="col"><geom contype="2" conaffinity="1" friction="{friction} 0.02 0.002" solref="0.004 1" solimp="0.95 0.99 0.001" mass="0" group="3"/></default>
  </default>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.82 0.78 0.72" rgb2="0.74 0.70 0.64" width="300" height="300"/>
    <material name="grid" texture="grid" texrepeat="20 20"/>
    {chr(10).join('    ' + a for a in assets)}
  </asset>
  <visual><global offwidth="960" offheight="720"/><quality shadowsize="4096"/></visual>
  <worldbody>
    <light pos="0.3 -0.3 0.8" dir="-0.3 0.3 -0.8" diffuse="0.9 0.9 0.9"/>
    <geom name="floor" type="plane" size="2 2 0.01" material="grid" contype="1" conaffinity="2" friction="{friction} 0.02 0.002"/>
{chr(10).join(body_xml(BODIES[0], 2))}
  </worldbody>
  <actuator>
    {chr(10).join('    ' + a for a in acts)}
  </actuator>
  <sensor>
    <framequat name="torso_quat" objtype="body" objname="torso"/>
    <gyro name="gyro" site="imu"/>
  </sensor>
</mujoco>
"""
    open(out_xml, "w").write(xml)
    return total, inert


if __name__ == "__main__":
    tot, inert = build(os.path.join(GEN, "kachi.xml"))
    print(f"총 무게 {tot*1000:.1f} g")
    for k, (m, c, I) in inert.items():
        print(f"  {k:14s} {m*1000:6.1f} g  com(mm,몸 기준)={np.round(c*1000,1)}")
