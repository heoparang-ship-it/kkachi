"""
KKACHI-Droid v6.0 Ultra-Low-Cost (~₩150k) — Live 3D Interactive Studio (Port 8765)
==================================================================================
Drives the 100% manufacturable 0-clash 243 mm Chibi 2.5-Head B-Rep model (`kkachi_v6.xml`
and `kkachi_v6_skates.xml`) using the REAL exported `bundle_v6/kkachi_v6.app` IMU-ONLY
14-DoF ONNX policies (`obs[1, 144] -> actions[1, 14]`), honest `5.0V` cheap metal-gear
PWM servo curves (`MG92B 0.30 N*m / ±1.00°`, `MG90S 0.19 N*m / ±1.25°`), `UnstillOpticalEyeEngineV6`
(`SK16` metal iris on `PCA9685 CH 14` + `VL53L0X` ToF desk-cliff brake), Magnetic Mini-Gat,
Snap-On Roller-Skates, Memo Scroll Wing-Hug, Soccer Kick, and 4-Way Self-Righting!

macOS CGL/NSOpenGL Safe: HTTP server runs in daemon thread; MuJoCo OpenGL renders
strictly on main thread.

Launch:
  /Users/pr/Documents/오리/.venv/bin/python /Users/pr/Documents/오리/kkachi_droid/v6_lite/play_kkachi_v6_server.py --port 8765
"""

from __future__ import annotations

import argparse
import io
import json
import math
import pathlib
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import mujoco
import numpy as np
from PIL import Image, ImageDraw

V6_DIR = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(V6_DIR))

from deploy_v6_pca9685 import StridedObsBuilder144, tilt_deg_from_quat, verify_and_load_app
from eye_ai_v6 import UnstillOpticalEyeEngineV6
from train_and_pack_v6 import (
    ACT_DIM,
    ACTION_SCALE_V6,
    HOME_V6,
    V6OpenLoopSim,
    make_cmd8,
)

HTML_UI = """<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="UTF-8"/>
<title>KKACHI-Droid v6.0 Ultra-Low-Cost Studio (~₩150k · 14+1 PWM PCA9685 · IMU-Only ONNX)</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: #0c1017; color: #eef2f8; font-family: -apple-system, BlinkMacSystemFont, sans-serif; height: 100vh; display: flex; flex-direction: column; }
  header { height: 52px; padding: 0 16px; background: #141a26; border-bottom: 1px solid #263044; display: flex; align-items: center; justify-content: space-between; }
  .badge { background: #16a34a; color: #fff; padding: 3px 10px; border-radius: 99px; font-size: 11px; font-weight: 800; }
  main { flex: 1; display: grid; grid-template-columns: 1fr 340px; min-height: 0; }
  .view { display: flex; align-items: center; justify-content: center; background: #090c12; position: relative; }
  .view img { max-width: 100%; max-height: 100%; border-radius: 8px; }
  aside { background: #141a26; border-left: 1px solid #263044; padding: 14px; overflow-y: auto; display: flex; flex-direction: column; gap: 10px; }
  .grid2 { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; }
  button { background: #1e2738; color: #e2e8f0; border: 1px solid #334155; border-radius: 8px; padding: 8px 10px; font-size: 12px; font-weight: 700; cursor: pointer; }
  button:hover { border-color: #4ade80; background: #263249; }
  pre { background: #0c1017; border: 1px solid #242f44; border-radius: 8px; padding: 10px; font-size: 11px; color: #86efac; white-space: pre-wrap; }
</style>
</head>
<body>
<header>
  <div><strong>KKACHI-Droid v6.0</strong> <span class="badge">~₩150k Zero-Solder · 8x MG92B + 6x MG90S @ 5.0V · 144D IMU-Only ONNX</span></div>
  <div id="hud" style="font-size:12px;color:#94a3b8;">Connecting...</div>
</header>
<main>
  <div class="view"><img id="frame" src="/frame.jpg" alt="Live MuJoCo Frame"/></div>
  <aside>
    <div style="font-size:11px;font-weight:800;color:#94a3b8;">IMU-ONLY 5.0V .APP ONNX SKILLS (PCA9685)</div>
    <div class="grid2">
      <button onclick="cmd({skill:'locomotion',vx:0.85,vyaw:0.0})">🚶 Chibi Walk</button>
      <button onclick="cmd({skill:'locomotion',vx:0.0,vyaw:0.0})">🧍 Stand Balance</button>
      <button onclick="cmd({skill:'soccer_kick'})">⚽ Soccer Kick!</button>
      <button onclick="cmd({skill:'wing_hug_deliver'})">📜 Scroll Hug</button>
      <button onclick="cmd({skill:'roller_skate_glide'})">🛼 Roller-Skate!</button>
      <button onclick="cmd({skill:'curious_greet'})">🐦 25° Tilt Greet</button>
      <button onclick="cmd({skill:'scholar_bow'})">🎩 Seonbi Bow</button>
      <button onclick="cmd({skill:'kkachi_dance'})">🎵 Magpie Dance</button>
      <button onclick="cmd({knockdown:'back'})">🔄 Back Fall + Standup</button>
      <button onclick="cmd({knockdown:'right'})">🔄 Side Fall + Standup</button>
    </div>
    <div style="font-size:11px;font-weight:800;color:#94a3b8;margin-top:6px;">HARDWARE PROPS &amp; EYE AI (CH 14 SK16)</div>
    <div class="grid2">
      <button onclick="cmd({toggle_gat:true})">🎩 Toggle Mini-Gat</button>
      <button onclick="cmd({toggle_privacy:true})">🔒 SK16 Shutter Lock</button>
      <button onclick="cmd({toggle_cam:true})">📷 3rd / OV5647 Cam</button>
      <button onclick="cmd({push:true})" style="border-color:#ef4444;color:#fca5a5;">💥 1.05N Push Test</button>
    </div>
    <pre id="state">Loading telemetry...</pre>
  </aside>
</main>
<script>
async function cmd(body) {
  await fetch('/cmd', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(body)});
}
setInterval(async () => {
  document.getElementById('frame').src = '/frame.jpg?t=' + Date.now();
  const r = await fetch('/telemetry');
  const d = await r.json();
  document.getElementById('hud').textContent = `v6.0 5.0V | Skill: ${d.skill} | Tilt: ${d.tilt_deg}° | Iris CH14: ${Math.round(d.iris*100)}% | ToF: ${d.tof_dist_mm}mm`;
  document.getElementById('state').textContent = JSON.stringify(d, null, 2);
}, 90);
</script>
</body>
</html>
"""


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8765)
    args = ap.parse_args()

    sessions, parity = verify_and_load_app(V6_DIR / "bundle_v6" / "kkachi_v6.app")
    eye = UnstillOpticalEyeEngineV6()
    sim_std = V6OpenLoopSim(skates=False)
    sim_sk = V6OpenLoopSim(skates=True)
    sim_std.reset_standing()
    sim_sk.reset_standing()

    rend_std = mujoco.Renderer(sim_std.model, height=600, width=880)
    rend_sk = mujoco.Renderer(sim_sk.model, height=600, width=880)

    lock = threading.Lock()
    state = {
        "skill": "locomotion",
        "vx": 0.0,
        "vyaw": 0.0,
        "gat": False,
        "first_person": False,
        "push_ticks": 0,
        "step_in_skill": 0,
        "skates": False,
        "reset_obs": False,
        "init_q_cmd": HOME_V6.copy(),
        "jpeg": b"",
        "telemetry": {"version": "6.0.0", "voltage_v": 5.0, "parity": parity},
    }

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            return

        def do_GET(self):
            if self.path.startswith("/frame.jpg"):
                with lock:
                    jpg = state["jpeg"]
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.end_headers()
                self.wfile.write(jpg)
            elif self.path.startswith("/telemetry"):
                with lock:
                    payload = json.dumps(state["telemetry"]).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(payload)
            else:
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.end_headers()
                self.wfile.write(HTML_UI.encode("utf-8"))

        def do_POST(self):
            ln = int(self.headers.get("Content-Length", "0"))
            msg = json.loads(self.rfile.read(ln).decode("utf-8") or "{}")
            with lock:
                if "skill" in msg:
                    sk = msg["skill"]
                    state["skill"] = sk
                    state["step_in_skill"] = 0
                    state["skates"] = (sk == "roller_skate_glide")
                    state["vyaw"] = float(msg.get("vyaw", 0.0))
                    if "vx" in msg:
                        state["vx"] = float(msg["vx"])
                    elif sk == "wing_hug_deliver":
                        state["vx"] = 0.55
                    else:
                        state["vx"] = 0.0
                    if sk == "soccer_kick":
                        rx, ry, _ = sim_std.data.qpos[sim_std.root_qadr : sim_std.root_qadr + 3]
                        sim_std.data.qpos[sim_std.ball_qadr : sim_std.ball_qadr + 3] = [float(rx) + 0.0645, float(ry) - 0.0298, 0.018]
                        sim_std.data.qvel[sim_std.ball_vadr : sim_std.ball_vadr + 6] = 0.0
                        mujoco.mj_forward(sim_std.model, sim_std.data)
                    elif sk == "wing_hug_deliver":
                        qh = sim_std.prepare_wing_hug_scroll()
                        state["init_q_cmd"] = qh
                        state["reset_obs"] = True
                    elif sk == "roller_skate_glide":
                        sim_sk.reset_standing()
                        state["init_q_cmd"] = HOME_V6.copy()
                        state["reset_obs"] = True
                if "knockdown" in msg:
                    kd = msg["knockdown"]
                    state["skates"] = False
                    state["skill"] = "standup"
                    state["step_in_skill"] = 0
                    state["vx"] = 0.0
                    state["vyaw"] = 0.0
                    mujoco.mj_resetData(sim_std.model, sim_std.data)
                    sim_std.servo.reset()
                    sim_std.data.qpos[sim_std.qadr] = HOME_V6
                    sim_std.data.qpos[sim_std.root_qadr : sim_std.root_qadr + 3] = [0.0, 0.0, 0.058]
                    fq = [0.7071, 0.0, -0.7071, 0.0] if kd == "back" else [0.7071, 0.7071, 0.0, 0.0]
                    sim_std.data.qpos[sim_std.root_qadr + 3 : sim_std.root_qadr + 7] = fq
                    mujoco.mj_forward(sim_std.model, sim_std.data)
                    for _ in range(120):
                        mujoco.mj_step(sim_std.model, sim_std.data)
                    state["init_q_cmd"] = HOME_V6.copy()
                    state["reset_obs"] = True
                if msg.get("toggle_gat"):
                    state["gat"] = not state["gat"]
                    sim_std.set_mini_gat(state["gat"])
                    sim_sk.set_mini_gat(state["gat"])
                if msg.get("toggle_privacy"):
                    eye.set_privacy_lock(not eye.privacy_locked)
                if msg.get("toggle_cam"):
                    state["first_person"] = not state["first_person"]
                if msg.get("push"):
                    state["push_ticks"] = 10
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b'{"ok":true}')

    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"[KKACHI v6.0 5.0V IMU-Only Studio] Live at http://{args.host}:{args.port}")

    builder = StridedObsBuilder144(home_pose=HOME_V6, act_dim=ACT_DIM)
    pg0, _, _ = sim_std.read_imu_mpu6050(rng=None)
    builder.reset(init_proj_g=pg0, init_q_cmd=HOME_V6)
    prev_q_cmd = HOME_V6.copy()
    prev_act = np.zeros(ACT_DIM, dtype=np.float64)
    phase = 0.0
    fall_ticks = 0

    while True:
        with lock:
            sk = state["skill"]
            use_sk = state["skates"]
            vx = state["vx"]
            vyaw = state["vyaw"]
            st = state["step_in_skill"]
            fp = state["first_person"]
            pt = state["push_ticks"]
            reset_obs = state["reset_obs"]
            init_qc = state["init_q_cmd"].copy()
            state["reset_obs"] = False
            if pt > 0:
                state["push_ticks"] -= 1
            state["step_in_skill"] += 1

        sim = sim_sk if use_sk else sim_std
        rend = rend_sk if use_sk else rend_std
        if reset_obs:
            pg_r, _, _ = sim.read_imu_mpu6050(rng=None)
            builder.reset(init_proj_g=pg_r, init_q_cmd=init_qc)
            prev_q_cmd = init_qc.copy()
            prev_act = ((init_qc - HOME_V6) / ACTION_SCALE_V6).astype(np.float64)
            phase = 0.0

        sim.data.xfrc_applied[sim.torso_id, 0] = 0.25 if pt > 0 else 0.0
        sim.data.xfrc_applied[sim.torso_id, 1] = -1.05 if pt > 0 else 0.0

        if sk == "standup":
            prog = min(1.0, st / 269.0)
            if st >= 270:
                with lock:
                    state["skill"] = "locomotion"
                    state["vx"] = 0.0
                    state["vyaw"] = 0.0
                    state["step_in_skill"] = 0
        elif sk == "soccer_kick":
            prog = min(1.0, st / 94.0)
        elif sk == "roller_skate_glide":
            prog = min(1.0, st / 170.0)
        elif sk == "locomotion":
            prog = min(1.0, st / 164.0)
        else:
            prog = min(1.0, (st % 110) / 109.0)

        hug = 1.0 if (sk == "wing_hug_deliver" and (st % 120) < 90) else 0.0
        proj_g, gyro_b, quat = sim.read_imu_mpu6050(rng=None)
        tof_m = sim.read_tof_vl53l0x_m()

        # Same MPU6050 fall-detector as deploy_v6_pca9685.py: tilt > 48 deg for 250 ms -> auto `standup`
        if not use_sk and sk != "standup" and tilt_deg_from_quat(quat) > 48.0:
            fall_ticks += 1
        else:
            fall_ticks = 0
        if fall_ticks >= 13:
            fall_ticks = 0
            with lock:
                state["skill"] = "standup"
                state["step_in_skill"] = 0
                state["vx"] = 0.0
                state["vyaw"] = 0.0
            sk, st, vx, vyaw, prog = "standup", 0, 0.0, 0.0, 0.0

        tel = eye.step(0.02, st * 0.02, vx, vyaw, sk, tof_dist_m=tof_m)
        eff_vx = eye.clamp_vx_for_cliff(vx, tel.cliff_inhibit)
        cmd8 = make_cmd8(vx=eff_vx, vy=0.0, vyaw=vyaw, phase=phase, aux=0.0, hug=hug, prog=prog)

        obs = builder.push_and_build(proj_g, gyro_b, prev_q_cmd, prev_act, cmd8)
        act = sessions[sk].run(["actions"], {"obs": obs[None, :]})[0][0]
        q_tgt = HOME_V6 + act.astype(np.float64) * ACTION_SCALE_V6

        sim.set_iris(tel.iris_openness)
        sim.step_control_50hz(q_tgt)
        prev_q_cmd = q_tgt
        prev_act = act.astype(np.float64)
        phase += 2.0 * math.pi * 2.5 * 0.02

        if fp:
            rend.update_scene(sim.data, camera="leica_cam")
        else:
            cam = mujoco.MjvCamera()
            mujoco.mjv_defaultCamera(cam)
            rx, ry, _ = sim.data.qpos[sim.root_qadr : sim.root_qadr + 3]
            cam.lookat[:] = [float(rx) - 0.01, float(ry) - 0.01, 0.135 if use_sk else 0.120]
            cam.distance = 0.58 if use_sk else 0.55
            cam.azimuth = 140
            cam.elevation = -15
            rend.update_scene(sim.data, camera=cam)

        im = Image.fromarray(rend.render())
        if fp and tel.privacy_shutter_locked:
            d = ImageDraw.Draw(im)
            d.rectangle([0, 0, im.width, im.height], fill=(8, 10, 14))
            d.text((im.width // 2 - 150, im.height // 2), "SK16 PHYSICAL METAL SHUTTER LOCKED (CH 14 = 900us)", fill=(74, 222, 128))
        buf = io.BytesIO()
        im.save(buf, format="JPEG", quality=86)

        with lock:
            state["jpeg"] = buf.getvalue()
            state["telemetry"] = {
                "version": "6.0.0",
                "voltage_v": 5.0,
                "leg_plateau_torque_nm": 0.30,
                "upper_plateau_torque_nm": 0.19,
                "obs_mode": "imu_only_144d",
                "skill": sk,
                "skates": use_sk,
                "tilt_deg": round(tilt_deg_from_quat(quat), 2),
                "peak_torque_nm": round(float(np.max(np.abs(sim.servo.last_torque))), 4),
                "iris": tel.iris_openness,
                "pwm_us": tel.pwm_pulse_us,
                "tof_dist_mm": tel.tof_dist_mm,
                "cliff_inhibit": tel.cliff_inhibit,
                "privacy_locked": tel.privacy_shutter_locked,
                "max_thermal_pct": round(float(np.max(sim.servo.thermal)) * 100.0, 1),
            }
        time.sleep(0.02)


if __name__ == "__main__":
    main()
