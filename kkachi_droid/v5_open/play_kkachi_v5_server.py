"""
KKACHI-Droid v5.1 (Zero-Solder 5.0V Open-Source Flagship) — Jumper-Grade Live 3D Interactive Studio
===================================================================================================
Drives the 100% manufacturable 0-clash 246 mm Chibi 2.5-Head B-Rep model (`kkachi_v5.xml`
and `kkachi_v5_skates.xml`) using the REAL exported `kkachi_v5.app` closed-loop
18-DOF ONNX policies (`obs[1, 250] -> actions[1, 18]`), official `5.0V (0.42 N*m, 103 RPM)`
`XL330-M288-T` torque-speed & thermal curves, `UnstillOpticalEyeEngine` (`SK16` metal iris
shutter + `VL53L8CX` 8x8 ToF heatmap), NFC Mini-Gat, Snap-On Roller-Skates,
Memo Scroll Wing-Hug, Soccer Ball Kick, and 4-Way Self-Righting!

macOS CGL/NSOpenGL Safe: HTTP server runs in daemon thread; MuJoCo OpenGL renders
strictly on main thread.

Launch:
  /Users/pr/Documents/오리/.venv/bin/python /Users/pr/Documents/오리/kkachi_droid/v5_open/play_kkachi_v5_server.py --port 8765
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

V5_DIR = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(V5_DIR))

from deploy_v5_dynamixel import verify_and_load_app
from eye_ai_v5 import UnstillOpticalEyeEngine
from train_and_pack_v5 import (
    ACT_DIM,
    ACTION_SCALE_V5,
    HOME_V5,
    StridedObsBuilder250,
    V5ClosedLoopSim,
    tilt_deg,
)

HTML_UI = """<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="UTF-8"/>
<title>KKACHI-Droid v5.1 Open-Source Studio (18x XL330 @ 5.0V · 246mm 2.5-Head Chibi)</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: #0c1017; color: #eef2f8; font-family: -apple-system, BlinkMacSystemFont, sans-serif; height: 100vh; display: flex; flex-direction: column; }
  header { height: 52px; padding: 0 16px; background: #141a26; border-bottom: 1px solid #263044; display: flex; align-items: center; justify-content: space-between; }
  .badge { background: #2563eb; color: #fff; padding: 3px 10px; border-radius: 99px; font-size: 11px; font-weight: 800; }
  main { flex: 1; display: grid; grid-template-columns: 1fr 340px; min-height: 0; }
  .view { display: flex; align-items: center; justify-content: center; background: #090c12; position: relative; }
  .view img { max-width: 100%; max-height: 100%; border-radius: 8px; }
  aside { background: #141a26; border-left: 1px solid #263044; padding: 14px; overflow-y: auto; display: flex; flex-direction: column; gap: 10px; }
  .grid2 { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; }
  button { background: #1e2738; color: #e2e8f0; border: 1px solid #334155; border-radius: 8px; padding: 8px 10px; font-size: 12px; font-weight: 700; cursor: pointer; }
  button:hover { border-color: #60a5fa; background: #263249; }
  pre { background: #0c1017; border: 1px solid #242f44; border-radius: 8px; padding: 10px; font-size: 11px; color: #93c5fd; white-space: pre-wrap; }
</style>
</head>
<body>
<header>
  <div><strong>KKACHI-Droid v5.1</strong> <span class="badge">18x Coaxial XL330 @ 5.0V (0.42 N·m) · 250D->18D ONNX · Zero-Solder</span></div>
  <div id="hud" style="font-size:12px;color:#94a3b8;">Connecting...</div>
</header>
<main>
  <div class="view"><img id="frame" src="/frame.jpg" alt="Live MuJoCo Frame"/></div>
  <aside>
    <div style="font-size:11px;font-weight:800;color:#94a3b8;">CLOSED-LOOP 5.0V .APP ONNX SKILLS</div>
    <div class="grid2">
      <button onclick="cmd({skill:'locomotion',vx:0.85})">🚶 Chibi Walk</button>
      <button onclick="cmd({skill:'locomotion',vx:0.0})">🧍 Stand Balance</button>
      <button onclick="cmd({skill:'soccer_kick'})">⚽ Soccer Kick!</button>
      <button onclick="cmd({skill:'wing_hug_deliver'})">📜 Scroll Hug</button>
      <button onclick="cmd({skill:'roller_skate_glide'})">🛼 Roller-Skate!</button>
      <button onclick="cmd({skill:'curious_greet'})">🐦 25° Tilt Greet</button>
      <button onclick="cmd({skill:'scholar_bow'})">🎩 Seonbi Bow</button>
      <button onclick="cmd({skill:'kkachi_dance'})">🎵 Magpie Dance</button>
      <button onclick="cmd({knockdown:'back'})">🔄 Back Fall + Standup</button>
      <button onclick="cmd({knockdown:'right'})">🔄 Side Fall + Standup</button>
    </div>
    <div style="font-size:11px;font-weight:800;color:#94a3b8;margin-top:6px;">HARDWARE PROPS & EYE AI</div>
    <div class="grid2">
      <button onclick="cmd({toggle_gat:true})">🎩 Toggle Mini-Gat</button>
      <button onclick="cmd({toggle_privacy:true})">🔒 SK16 Shutter Lock</button>
      <button onclick="cmd({toggle_cam:true})">📷 3rd / Leica 1st Cam</button>
      <button onclick="cmd({push:true})" style="border-color:#ef4444;color:#fca5a5;">💥 1.15N Push Test</button>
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
  document.getElementById('hud').textContent = `5.0V Rail | Skill: ${d.skill} | Tilt: ${d.tilt_deg}° | Iris: ${Math.round(d.iris*100)}% | Skates: ${d.skates}`;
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

    sessions, parity = verify_and_load_app(V5_DIR / "bundle_v5" / "kkachi_v5.app")
    eye = UnstillOpticalEyeEngine()
    sim_std = V5ClosedLoopSim(skates=False)
    sim_sk = V5ClosedLoopSim(skates=True)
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
        "jpeg": b"",
        "telemetry": {"voltage_v": 5.0, "parity": parity},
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
                    if "vx" in msg:
                        state["vx"] = float(msg["vx"])
                    elif sk == "wing_hug_deliver":
                        state["vx"] = 0.55
                    if sk == "soccer_kick":
                        rx, ry, _ = sim_std.data.qpos[sim_std.root_qadr : sim_std.root_qadr + 3]
                        sim_std.data.qpos[sim_std.ball_qadr : sim_std.ball_qadr + 3] = [float(rx) + 0.0655, float(ry) - 0.0272, 0.018]
                        sim_std.data.qvel[sim_std.ball_vadr : sim_std.ball_vadr + 6] = 0.0
                        mujoco.mj_forward(sim_std.model, sim_std.data)
                    elif sk == "wing_hug_deliver":
                        qo = HOME_V5.copy(); qo[13] = 0.10; qo[15] = 0.10; qo[14] = -0.35; qo[16] = -0.35; qo[11] = 0.12
                        for _ in range(18):
                            sim_std.step_control_50hz(qo)
                        rx, ry, _ = sim_std.data.qpos[sim_std.root_qadr : sim_std.root_qadr + 3]
                        sim_std.data.qpos[sim_std.scroll_qadr : sim_std.scroll_qadr + 3] = [float(rx) + 0.0685, float(ry), 0.132]
                        sim_std.data.qpos[sim_std.scroll_qadr + 3 : sim_std.scroll_qadr + 7] = [1.0, 0.0, 0.0, 0.0]
                        sim_std.data.qvel[sim_std.scroll_vadr : sim_std.scroll_vadr + 6] = 0.0
                        mujoco.mj_forward(sim_std.model, sim_std.data)
                        qh = HOME_V5.copy(); qh[13] = 0.10; qh[15] = 0.10; qh[14] = 0.49; qh[16] = 0.49; qh[11] = 0.12
                        for _ in range(22):
                            sim_std.step_control_50hz(qh)
                    elif sk == "roller_skate_glide":
                        sim_sk.reset_standing()
                if "knockdown" in msg:
                    kd = msg["knockdown"]
                    state["skates"] = False
                    state["skill"] = "standup"
                    state["step_in_skill"] = 0
                    state["vx"] = 0.0
                    mujoco.mj_resetData(sim_std.model, sim_std.data)
                    sim_std.servo.reset()
                    sim_std.data.qpos[sim_std.qadr] = HOME_V5
                    sim_std.data.qpos[sim_std.root_qadr : sim_std.root_qadr + 3] = [0.0, 0.0, 0.058]
                    fq = [0.7071, 0.0, -0.7071, 0.0] if kd == "back" else [0.7071, 0.7071, 0.0, 0.0]
                    sim_std.data.qpos[sim_std.root_qadr + 3 : sim_std.root_qadr + 7] = fq
                    mujoco.mj_forward(sim_std.model, sim_std.data)
                    for _ in range(120):
                        mujoco.mj_step(sim_std.model, sim_std.data)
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
    print(f"[KKACHI v5.1 5.0V Studio] Live at http://{args.host}:{args.port}")

    builder = StridedObsBuilder250()
    q0, _, _, _, _ = sim_std.read_encoders_and_imu()
    builder.reset(q0 - HOME_V5)
    last_act = np.zeros(ACT_DIM, dtype=np.float64)
    phase = 0.0
    fall_ticks = 0

    while True:
        with lock:
            sk = state["skill"]
            use_sk = state["skates"]
            vx = state["vx"]
            st = state["step_in_skill"]
            fp = state["first_person"]
            pt = state["push_ticks"]
            if pt > 0:
                state["push_ticks"] -= 1
            state["step_in_skill"] += 1

        sim = sim_sk if use_sk else sim_std
        rend = rend_sk if use_sk else rend_std
        sim.data.xfrc_applied[sim.torso_id, 0] = 0.25 if pt > 0 else 0.0
        sim.data.xfrc_applied[sim.torso_id, 1] = -1.15 if pt > 0 else 0.0

        if sk == "standup":
            prog = min(1.0, st / 234.0)
            if st >= 235:
                with lock:
                    state["skill"] = "locomotion"
                    state["vx"] = 0.0
                    state["step_in_skill"] = 0
        elif sk in ("soccer_kick", "roller_skate_glide"):
            prog = min(1.0, st / 94.0)
        elif sk == "locomotion":
            prog = min(1.0, st / 164.0)
        else:
            prog = min(1.0, (st % 110) / 109.0)
        hug = 1.0 if (sk == "wing_hug_deliver" and (st % 120) < 95) else 0.0
        cmd8 = np.array([vx, 0.0, 0.0, 0.0, 0.0, 0.0, hug, prog], dtype=np.float64)

        q_enc, dq_enc, tau, quat, gyro_b = sim.read_encoders_and_imu()
        # Same IMU fall-detector as deploy_v5_dynamixel.py: tilt > 48 deg for 250 ms -> auto `standup`
        if not use_sk and sk != "standup" and tilt_deg(quat) > 48.0:
            fall_ticks += 1
        else:
            fall_ticks = 0
        if fall_ticks >= 13:
            fall_ticks = 0
            with lock:
                state["skill"] = "standup"
                state["step_in_skill"] = 0
                state["vx"] = 0.0
            sk, st, vx = "standup", 0, 0.0
            cmd8 = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float64)
        obs = builder.push_and_build(gyro_b, quat, q_enc, dq_enc, tau, last_act, phase, cmd8)
        act = sessions[sk].run(["actions"], {"obs": obs[None, :]})[0][0]
        q_tgt = HOME_V5 + act.astype(np.float64) * ACTION_SCALE_V5

        tel = eye.step(0.02, st * 0.02, vx, 0.0, sk)
        sim.set_iris(tel.iris_openness)
        sim.step_control_50hz(q_tgt)
        last_act = act.astype(np.float64)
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
            d.text((im.width // 2 - 150, im.height // 2), "SK16 PHYSICAL METAL SHUTTER LOCKED (0 PHOTONS)", fill=(74, 222, 128))
        buf = io.BytesIO()
        im.save(buf, format="JPEG", quality=86)

        with lock:
            state["jpeg"] = buf.getvalue()
            state["telemetry"] = {
                "version": "5.1.0",
                "voltage_v": 5.0,
                "plateau_torque_nm": 0.42,
                "skill": sk,
                "skates": use_sk,
                "tilt_deg": round(tilt_deg(quat), 2),
                "peak_torque_nm": round(float(np.max(np.abs(tau))), 4),
                "iris": tel.iris_openness,
                "pwm_us": tel.pwm_pulse_us,
                "privacy_locked": tel.privacy_shutter_locked,
                "max_thermal_pct": round(float(np.max(sim.servo.thermal)) * 100.0, 1),
            }
        time.sleep(0.02)


if __name__ == "__main__":
    main()
