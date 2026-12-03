"""
KACHI ONE (`EVT v3` 16-DOF) — Real-Hardware 50 Hz Control Daemon & Live Brain-Swapper
======================================================================================
Works BOTH:
  1. Day-1 Beginner USB-Tethered Mode (MacBook/PC -> `FE-URT-1` -> 16x `SCS0009`, ZERO soldering!):
       .venv/bin/python hardware_runtime/kkachi_real_daemon.py --port /dev/cu.usbserial-XXXX --dof 16
  2. Standalone Wireless Mode (`Raspberry Pi Zero 2 W` / `Radxa Zero 3W` + optional I2C `MPU-6050`):
       python3 hardware_runtime/kkachi_real_daemon.py --port /dev/ttyUSB0 --dof 16 --http-port 8080
  3. Zero-Hardware Self-Test on MacBook:
       .venv/bin/python hardware_runtime/kkachi_real_daemon.py --mock --self-test --dof 16

Features:
  - Immediate Built-In 16-DOF CPG Gait + Opposite Arm Swing + Joyful Wing-Flap + Tail Wag + Scholar Bow
    (walks, bows, and flaps right out of the box even BEFORE training `.onnx`!)
  - Seamless 0.25s Cosine Hot-Swap into trained Sim-to-Real ONNX brains (`walk.onnx`, `polite_bow.onnx`)!
  - Auto-detects optional `MPU-6050` I2C IMU (`0x68`) on Linux SBCs; gracefully falls back when tethered!
"""

from __future__ import annotations
import argparse
import json
import math
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import numpy as np

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA_DIR = os.path.join(ROOT_DIR, "data")
sys.path.insert(0, ROOT_DIR)
sys.path.insert(0, os.path.join(ROOT_DIR, "rl"))
sys.path.insert(0, os.path.join(ROOT_DIR, "hardware_runtime"))

from brain import AutonomousBrain, HatRegistry, VoiceIrisEngine
from kkachi_env import HOME_QPOS
from feetech_bus import FeetechBus
from skill_manager import SkillManager


REAL_CONSOLE_HTML = r"""<!DOCTYPE html>
<html lang="ko">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>UNSTILL KACHI ONE — 16축 실물 로봇 컨트롤러</title>
  <style>
    body { background:#0d1017; color:#eef2f8; font-family:-apple-system,sans-serif; margin:0; padding:16px; max-width:580px; margin:auto; }
    h1 { font-size:19px; margin:0 0 4px 0; }
    .sub { color:#94a3b8; font-size:12px; margin-bottom:14px; }
    .card { background:#151a24; border:1px solid #263044; border-radius:12px; padding:13px; margin-bottom:11px; }
    .sec { font-size:11px; color:#60a5fa; font-weight:800; text-transform:uppercase; margin-bottom:8px; }
    .grid2 { display:grid; grid-template-columns:1fr 1fr; gap:8px; }
    .grid3 { display:grid; grid-template-columns:1fr 1fr 1fr; gap:8px; }
    button { background:#1e2636; color:#fff; border:1px solid #33415c; border-radius:8px; padding:11px 8px; font-size:13px; font-weight:700; cursor:pointer; }
    button:hover { border-color:#60a5fa; }
    button.active { background:#1e4ed8; border-color:#60a5fa; }
    button.stop { background:#991b1b; border-color:#ef4444; }
    button.teal { background:#0f766e; border-color:#14b8a6; }
    .kv { display:flex; justify-content:space-between; font-size:12px; font-family:monospace; padding:3px 0; color:#cbd5e1; }
  </style>
</head>
<body>
  <h1>🤖 UNSTILL KACHI ONE — 16축 실물 콘솔</h1>
  <div class="sub">50 Hz Feetech SCS0009 (1 Mbps) · 16축 이족보행 + 팔·꼬리 구동 · 0.25s 무중단 ONNX 뇌 교체</div>

  <div class="card">
    <div class="sec">🕹️ 실물 보행 조종 (맥북/스마트폰 실시간)</div>
    <div class="grid3">
      <button onclick="cmd(0.06, 0.55)">↖ 좌회전</button>
      <button class="active" onclick="cmd(0.12, 0.0)">▲ 전진 걷기</button>
      <button onclick="cmd(0.06, -0.55)">우회전 ↗</button>
      <button onclick="cmd(-0.08, 0.0)">▼ 후진</button>
      <button class="stop" onclick="cmd(0.0, 0.0)">■ 정지 (차렷)</button>
      <button onclick="act('breathe')">🌿 0.1Hz 호흡동조</button>
    </div>
  </div>

  <div class="card">
    <div class="sec">🪽 상체 팔(날개)·꼬리·목 모션 테스트</div>
    <div class="grid3">
      <button class="teal" onclick="act('sing')">🎵 노래·팔 파닥</button>
      <button class="teal" onclick="act('bow')">🙇 정중히 인사</button>
      <button class="teal" onclick="act('pet')">💛 쓰다듬기 반응</button>
    </div>
  </div>

  <div class="card">
    <div class="sec">🧠 강화학습 뇌 (.onnx ↔ 내장 CPG) 무중단 교체</div>
    <div class="grid2" id="brainBtns"></div>
  </div>

  <div class="card">
    <div class="sec">📡 실시간 50 Hz 하드웨어 상태</div>
    <div class="kv"><span>활성 뇌 / 관절 수</span><b id="stBrain">-</b></div>
    <div class="kv"><span>IMU 센서 / 루프 시간</span><b id="stHz">-</b></div>
    <div class="kv"><span>누적 송신 패킷</span><b id="stPkt">-</b></div>
  </div>

  <script>
    async function post(u, o) { await fetch(u, {method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify(o)}); }
    function cmd(vx, vyaw) { post("/api/cmd", {vx, vyaw}); }
    function act(name) { post("/api/action", {action: name}); }
    async function swap(id) { await post("/api/swap_brain", {brain_id: id}); poll(); }
    async function poll() {
      const r = await fetch("/api/status"); const s = await r.json();
      document.getElementById("stBrain").textContent = `${s.active_brain} (${s.dof}-DOF)`;
      document.getElementById("stHz").textContent = `${s.imu_ok ? "MPU6050 OK" : "Open-Loop"} / ${s.loop_ms.toFixed(2)} ms`;
      document.getElementById("stPkt").textContent = `${s.tx_packets} pkts (tick #${s.tick_count})`;
      const box = document.getElementById("brainBtns"); box.innerHTML = "";
      s.brains.forEach(b => {
        const btn = document.createElement("button");
        btn.textContent = b.label + (b.ready ? "" : " (미학습)");
        btn.className = b.id === s.active_brain ? "active" : "";
        btn.onclick = () => swap(b.id);
        box.appendChild(btn);
      });
    }
    poll(); setInterval(poll, 800);
  </script>
</body>
</html>
"""


class OptionalMPU6050:
    """Zero-dependency auto-detecting I2C MPU-6050 reader for Raspberry Pi / Radxa Linux SBCs."""

    def __init__(self, bus_id: int = 1, addr: int = 0x68):
        self.ok = False
        self.bus = None
        self.addr = addr
        try:
            import smbus2  # type: ignore
            b = smbus2.SMBus(bus_id)
            b.write_byte_data(addr, 0x6B, 0x00)  # wake up MPU-6050
            self.bus = b
            self.ok = True
        except Exception:
            self.ok = False

    def read_gyro_and_gravity(self) -> tuple[np.ndarray, np.ndarray, float, float]:
        if not self.ok or self.bus is None:
            return np.zeros(3, dtype=np.float32), np.array([0.0, 0.0, -1.0], dtype=np.float32), 0.0, 0.0
        try:
            raw = self.bus.read_i2c_block_data(self.addr, 0x3B, 14)
            def s16(hi, lo):
                v = (hi << 8) | lo
                return v - 65536 if v >= 32768 else v
            ax = s16(raw[0], raw[1]) / 16384.0
            ay = s16(raw[2], raw[3]) / 16384.0
            az = s16(raw[4], raw[5]) / 16384.0
            gx = math.radians(s16(raw[8], raw[9]) / 131.0)
            gy = math.radians(s16(raw[10], raw[11]) / 131.0)
            gz = math.radians(s16(raw[12], raw[13]) / 131.0)
            acc = np.array([ax, ay, az], dtype=np.float32)
            n = float(np.linalg.norm(acc))
            proj_g = -acc / max(1e-4, n)
            roll = math.atan2(ay, max(1e-4, az))
            pitch = math.atan2(-ax, max(1e-4, math.hypot(ay, az)))
            return np.array([gx, gy, gz], dtype=np.float32), proj_g.astype(np.float32), roll, pitch
        except Exception:
            return np.zeros(3, dtype=np.float32), np.array([0.0, 0.0, -1.0], dtype=np.float32), 0.0, 0.0


DOF_ACTIVE_ID_MAP = {
    6:  [1, 2, 3, 4, 5, 14],                    # 9.5만원 6축 검증키트 (왼다리 5축 + 왼날개 1축!)
    10: list(range(1, 11)),                     # 하체 양다리 10축
    12: list(range(1, 11)) + [14, 15],          # 양다리 10축 + 양날개 2축
    13: list(range(1, 14)),                     # 양다리 10축 + 목 3축
    16: list(range(1, 17)),                     # 전체 16축 풀구동 (EVT v3 표준)
}


class KkachiRealDaemon:
    def __init__(self, port: str = "/dev/ttyUSB0", mock: bool = False, dof: int = 16):
        self.dof = int(dof)
        active_ids = DOF_ACTIVE_ID_MAP.get(self.dof, list(range(1, self.dof + 1)))
        self.bus = FeetechBus(port=port, mock=mock, active_ids=active_ids)
        self.imu = OptionalMPU6050() if not mock else OptionalMPU6050(bus_id=99)
        self.skills = SkillManager()
        self.voice_iris = VoiceIrisEngine(DATA_DIR)
        self.hats = HatRegistry(DATA_DIR)
        self.brain = AutonomousBrain(DATA_DIR)

        self.lock = threading.Lock()
        self.running = False
        self.phase = 0.0
        self._vx_s = 0.0
        self._vyaw_s = 0.0
        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.cmd_vyaw = 0.0
        self.cmd_head = np.array([0.0, 0.04, 0.20], dtype=np.float32)
        self.sing_timer = 0.0
        self.bow_timer = 0.0
        self.pet_timer = 0.0
        self.breathe_timer = 0.0
        self.last_targets = HOME_QPOS.copy()
        self.prev_q = HOME_QPOS.copy()
        self.last_loop_ms = 0.0
        self.tick_count = 0

    def _compute_real_cpg_targets(
        self, dt: float, t: float, roll_rad: float, pitch_rad: float, gyro: np.ndarray
    ) -> np.ndarray:
        """16-DOF Microduck EVT v3 hardware-safe CPG gait + expressive arm swing/flap/bow/0.1Hz bio-breathing!"""
        q = HOME_QPOS.copy()
        bow_env = math.sin(min(1.0, self.bow_timer / 1.5) * math.pi) if self.bow_timer > 0 else 0.0
        pitch_fb = 0.38 * (pitch_rad - 0.25 * bow_env) + 0.06 * float(gyro[1])
        roll_fb = 0.30 * roll_rad + 0.05 * float(gyro[0])

        self._vx_s += (self.cmd_vx - self._vx_s) * 0.14
        self._vyaw_s += (self.cmd_vyaw - self._vyaw_s) * 0.14
        spd = min(1.0, abs(self._vx_s) / 0.16 + abs(self._vyaw_s) / 0.90)

        if spd > 0.04 and bow_env < 0.05:
            self.phase = (self.phase + 2.0 * math.pi * 2.55 * dt) % (2.0 * math.pi)
            s, c = math.sin(self.phase), math.cos(self.phase)
            sway = -0.095 * spd * s
            lift_l = max(0.0,  s) * 0.17 * spd
            lift_r = max(0.0, -s) * 0.17 * spd
            stride = float(np.clip(self._vx_s / 0.16, -1.0, 1.0)) * 0.13
            # 2026-12-03: 0.16 -> 0.11. 두 다리를 거울처럼 0.13 rad 넘게 돌리면 무릎 서보끼리/골반 브래킷끼리 부딪힘 (가동범위 검사)
            turn = float(np.clip(self._vyaw_s / 0.85, -1.0, 1.0)) * 0.11

            q[0] += turn * c;  q[1] += sway + roll_fb
            q[2] += stride * c + lift_l * 0.72 + 0.20 * pitch_fb
            q[3] += -lift_l * 1.44
            q[4] += -stride * c + lift_l * 0.72 + pitch_fb

            q[5] += -turn * c; q[6] += sway + roll_fb
            q[7] += -stride * c + lift_r * 0.72 + 0.20 * pitch_fb
            q[8] += -lift_r * 1.44
            q[9] += stride * c + lift_r * 0.72 + pitch_fb
        else:
            q[1] += roll_fb; q[6] += roll_fb
            q[2] += 0.34 * bow_env + 0.25 * pitch_fb
            q[7] += 0.34 * bow_env + 0.25 * pitch_fb
            q[3] += -0.16 * bow_env; q[8] += -0.16 * bow_env
            q[4] += -0.14 * bow_env + pitch_fb
            q[9] += -0.14 * bow_env + pitch_fb

        sing_bob = 0.14 * math.sin(2.0 * math.pi * 4.6 * t) if self.sing_timer > 0 else 0.0
        pet_tilt = 0.22 * math.sin(2.0 * math.pi * 3.5 * t) if self.pet_timer > 0 else 0.0
        q[10] = float(np.clip(self.cmd_head[0] + 0.20 * np.clip(self._vyaw_s, -1, 1), -1.4, 1.4))
        q[11] = float(np.clip(self.cmd_head[1] + 0.40 * bow_env + sing_bob, -0.45, 0.55))
        q[12] = float(np.clip(self.cmd_head[2] + pet_tilt, -0.42, 0.42))

        wing_bal = 3.2 * roll_rad + 0.48 * float(gyro[0])
        tail_bal = 1.8 * pitch_rad + 0.25 * float(gyro[1])
        if self.sing_timer > 0:
            w = 0.12 + 1.30 * (0.5 + 0.5 * math.sin(2.0 * math.pi * 5.8 * t))
            q[13] = float(np.clip(w + 0.5 * wing_bal, 0.02, 1.46))
            q[14] = float(np.clip(w - 0.5 * wing_bal, 0.02, 1.46))
            q[15] = float(np.clip(0.32 * math.sin(2.0 * math.pi * 5.0 * t) + tail_bal, -0.42, 0.52))
        elif self.pet_timer > 0:
            w = 0.24 + 0.92 * (0.5 + 0.5 * math.sin(2.0 * math.pi * 5.2 * t))
            q[13] = float(np.clip(w + 0.5 * wing_bal, 0.02, 1.46))
            q[14] = float(np.clip(w - 0.5 * wing_bal, 0.02, 1.46))
            q[15] = float(np.clip(0.28 * math.sin(2.0 * math.pi * 4.5 * t) + tail_bal, -0.42, 0.52))
        elif self.breathe_timer > 0:
            # UNSTILL-Momentum: 0.1 Hz (6 breaths/min) coherent bio-breathing outward wing lift!
            br = 0.5 - 0.5 * math.cos(2.0 * math.pi * 0.10 * t)
            q[11] = float(np.clip(-0.08 + 0.18 * br, -0.45, 0.55))
            q[13] = float(np.clip(0.08 + 0.95 * br + wing_bal, 0.02, 1.46))
            q[14] = float(np.clip(0.08 + 0.95 * br - wing_bal, 0.02, 1.46))
            q[15] = float(np.clip(0.16 * br + tail_bal, -0.42, 0.52))
        elif spd > 0.04:
            flap_wave = 0.28 + 0.80 * spd * (0.5 + 0.5 * math.cos(2.0 * self.phase))
            q[13] = float(np.clip(flap_wave + wing_bal, 0.02, 1.46))
            q[14] = float(np.clip(flap_wave - wing_bal, 0.02, 1.46))
            q[15] = float(np.clip(0.20 * spd * math.cos(2.0 * self.phase) + tail_bal, -0.42, 0.52))
        else:
            idle_w = 0.12 + 0.14 * (0.5 + 0.5 * math.sin(2.4 * t)) + 0.65 * bow_env
            q[13] = float(np.clip(idle_w + wing_bal, 0.02, 1.46))
            q[14] = float(np.clip(idle_w - wing_bal, 0.02, 1.46))
            q[15] = float(np.clip(0.05 * math.sin(1.2 * t) + 0.24 * bow_env + tail_bal, -0.42, 0.52))
        return q

    def trigger_action(self, act: str):
        if act == "sing":
            self.sing_timer = 2.2
        elif act == "bow":
            self.bow_timer = 1.6
        elif act == "pet":
            self.pet_timer = 1.8
        elif act == "breathe":
            self.breathe_timer = 0.0 if self.breathe_timer > 0 else 20.0

    def step_once(self, dt: float = 0.02):
        t0 = time.perf_counter()
        with self.lock:
            t = self.tick_count * dt
            self.sing_timer = max(0.0, self.sing_timer - dt)
            self.bow_timer = max(0.0, self.bow_timer - dt)
            self.pet_timer = max(0.0, self.pet_timer - dt)
            self.breathe_timer = max(0.0, self.breathe_timer - dt)

            q_now = self.bus.read_positions()
            qd = (q_now - self.prev_q) / max(1e-6, dt)
            self.prev_q = q_now.copy()

            gyro, proj_g, roll_rad, pitch_rad = self.imu.read_gyro_and_gravity()
            q_rel = (q_now - HOME_QPOS).astype(np.float32)
            qd_scaled = (qd * 0.1).astype(np.float32)
            cmd13 = np.array([
                self.cmd_vx, self.cmd_vy, self.cmd_vyaw,
                self.cmd_head[0], self.cmd_head[1], self.cmd_head[2], 1.0 - self.voice_iris.current_iris,
                0.0, 0.35 if self.sing_timer > 0 else 0.15, 0.25, 0.0, 0.40 if self.bow_timer > 0 else 0.0, 0.0,
            ], dtype=np.float32)
            cpg_targets = self._compute_real_cpg_targets(dt, t, roll_rad, pitch_rad, gyro)
            moving = (math.hypot(self.cmd_vx, self.cmd_vy) + 0.3 * abs(self.cmd_vyaw)) > 0.02
            phase_clock = np.array(
                [math.sin(self.phase), math.cos(self.phase)] if moving else [0.0, 1.0],
                dtype=np.float32,
            )
            obs69 = np.concatenate([gyro, proj_g, q_rel, qd_scaled, self.skills.last_action, cmd13, phase_clock])
            targets = self.skills.infer_targets(obs69, fallback_targets=cpg_targets, dt=dt)

            expr = self.voice_iris.step(dt)
            if expr["active"] and expr["pose"] is not None:
                p = expr["pose"]
                targets[10] = float(np.clip(p["neck_yaw"], -1.4, 1.4))
                targets[11] = float(np.clip(p["neck_pitch"], -0.45, 0.55))
                targets[12] = float(np.clip(p["head_roll"], -0.42, 0.42))
                targets[13] = float(np.clip(p["wing_angle"], -0.55, 1.15))
                targets[14] = float(np.clip(p["wing_angle"], -0.55, 1.15))
                targets[15] = float(np.clip(p["tail_pitch"], -0.42, 0.50))

            self.bus.sync_write_positions(targets)
            self.last_targets = targets.copy()
            self.tick_count += 1
            self.last_loop_ms = (time.perf_counter() - t0) * 1000.0

    def status_dict(self) -> dict:
        with self.lock:
            return {
                "dof": self.dof,
                "imu_ok": self.imu.ok,
                "active_brain": self.skills.active_brain,
                "brains": self.skills.list_brains(),
                "brain_state": self.brain.state,
                "generation_id": self.hats.generation_id,
                "tx_packets": self.bus._tx_packets,
                "tick_count": self.tick_count,
                "loop_ms": self.last_loop_ms,
                "mock": self.bus.mock,
            }


def run_self_test(dof: int = 16):
    d = KkachiRealDaemon(mock=True, dof=dof)
    d.bus.set_torque_all(True)
    d.cmd_vx = 0.12
    leg_swings = []
    for _ in range(40):
        d.step_once(0.02)
        leg_swings.append(abs(float(d.last_targets[2] - HOME_QPOS[2])))
    walk_swing = max(leg_swings)
    d.cmd_vx = 0.0
    d.trigger_action("sing")
    peak_flap = max((d.step_once(0.02) or float(d.last_targets[13])) for _ in range(25))
    d.trigger_action("breathe")
    for _ in range(20):
        d.step_once(0.02)
    st = d.status_dict()
    assert st["tick_count"] == 85 and st["loop_ms"] < 20.0 and walk_swing > 0.08 and peak_flap > 0.55
    d.bus.close()
    print(
        f"PASS: KkachiRealDaemon ({dof}-DOF, active_ids={d.bus.active_ids}) 50Hz self-test verified! "
        f"ticks={st['tick_count']} | loop={st['loop_ms']:.2f}ms | leg_swing={math.degrees(walk_swing):.1f}deg | "
        f"wing_flap={math.degrees(peak_flap):.1f}deg"
    )


def _resolve_port(port_arg: str, mock: bool) -> str:
    if mock or os.path.exists(port_arg):
        return port_arg
    try:
        from serial.tools import list_ports
        for p in list_ports.comports():
            dev = p.device or ""
            desc = f"{p.description} {p.manufacturer}".lower()
            if any(k in dev.lower() for k in ("usbserial", "usbmodem", "ttyusb", "ttyacm", "wchusb")) or \
               any(k in desc for k in ("ch340", "ch343", "cp210", "ftdi", "usb", "serial")):
                print(f"[AUTO-PORT] 자동으로 USB 서보 보드를 찾았습니다 -> {dev}")
                return dev
    except Exception:
        pass
    return port_arg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="auto", help="생략 시 자동으로 USB 서보 보드를 찾습니다")
    ap.add_argument("--http-port", type=int, default=8080)
    ap.add_argument("--dof", type=int, choices=[6, 10, 12, 13, 16], default=16,
                    help="6=9.5만원 검증키트(ID 1..5,14), 10=legs, 12=legs+wings, 13=legs+neck, 16=full EVT v3")
    ap.add_argument("--mock", action="store_true")
    ap.add_argument("--self-test", action="store_true")
    args = ap.parse_args()

    if args.self_test:
        run_self_test(dof=args.dof)
        return

    resolved_port = _resolve_port(args.port, args.mock)
    daemon = KkachiRealDaemon(port=resolved_port, mock=args.mock, dof=args.dof)
    daemon.bus.set_torque_all(True)
    daemon.running = True

    def loop():
        while daemon.running:
            t0 = time.perf_counter()
            daemon.step_once(0.02)
            rem = 0.02 - (time.perf_counter() - t0)
            if rem > 0:
                time.sleep(rem)

    threading.Thread(target=loop, daemon=True).start()

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a): pass
        def do_GET(self):
            if self.path == "/":
                b = REAL_CONSOLE_HTML.encode("utf-8")
                self.send_response(200); self.send_header("Content-Type", "text/html; charset=utf-8"); self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)
            elif self.path == "/api/status":
                b = json.dumps(daemon.status_dict(), ensure_ascii=False).encode("utf-8")
                self.send_response(200); self.send_header("Content-Type", "application/json; charset=utf-8"); self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)
            else:
                self.send_response(404); self.end_headers()
        def do_POST(self):
            n = int(self.headers.get("Content-Length", "0"))
            p = json.loads(self.rfile.read(n).decode("utf-8")) if n > 0 else {}
            if self.path == "/api/swap_brain":
                with daemon.lock:
                    ok, msg = daemon.skills.swap_brain(str(p.get("brain_id", "cpg")), daemon.last_targets)
                b = json.dumps({"ok": ok, "msg": msg}).encode("utf-8")
            elif self.path == "/api/cmd":
                with daemon.lock:
                    daemon.cmd_vx = float(p.get("vx", 0.0))
                    daemon.cmd_vyaw = float(p.get("vyaw", 0.0))
                b = b'{"ok":true}'
            elif self.path == "/api/action":
                with daemon.lock:
                    daemon.trigger_action(str(p.get("action", "sing")))
                b = b'{"ok":true}'
            else:
                b = b'{"ok":false}'
            self.send_response(200); self.send_header("Content-Type", "application/json"); self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)

    srv = ThreadingHTTPServer(("0.0.0.0", args.http_port), H)
    print(f"UNSTILL KACHI ONE 16-DOF Real Robot Daemon -> http://127.0.0.1:{args.http_port} (dof={args.dof}, mock={args.mock})")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        daemon.running = False
        daemon.bus.close()


if __name__ == "__main__":
    main()
