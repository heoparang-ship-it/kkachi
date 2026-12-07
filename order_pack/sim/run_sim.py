"""까치 시뮬레이션: 실물 데몬(kkachi_real_daemon.py)의 걷기 계산을 그대로 옮겨 MuJoCo에서 돌림."""
import math, os, sys, json
import numpy as np
import mujoco
from build_model import build, JOINT_ORDER, STALL_NM, RATED_NM

HERE = os.path.dirname(os.path.abspath(__file__))

# 데몬과 같은 소프트웨어 관절 한계 (feetech_bus.py, 2026-12-03판)
SAFE_MIN = np.array([-0.25, -0.11, -0.16, -0.56, -0.60, -0.25, -0.11, -0.16, -0.56, -0.60,
                     -1.58, -0.43, -0.42, -0.02, -0.02, -0.43])
SAFE_MAX = np.array([0.25, 0.11, 0.70, 0.30, 0.60, 0.25, 0.11, 0.70, 0.30, 0.60,
                     1.58, 0.53, 0.42, 1.46, 1.46, 0.53])
PAIR = 0.24


def limit_pair(t):
    t = t.copy(); d = t[0] - t[5]
    if abs(d) > PAIR:
        e = 0.5 * (abs(d) - PAIR) * np.sign(d); t[0] -= e; t[5] += e
    return t


class Cpg:
    """kkachi_real_daemon.KkachiRealDaemon._compute_real_cpg_targets 를 그대로 옮김."""
    def __init__(self, home, params=None):
        self.home = home.copy(); self.phase = 0.0; self._vx_s = 0.0; self._vyaw_s = 0.0
        self.cmd_vx = 0.0; self.cmd_vyaw = 0.0; self.cmd_head = np.array([0.0, 0.04, 0.20])
        p = dict(freq=2.55, sway=0.095, lift=0.17, stride=0.13, turn=0.11)
        p.update(params or {}); self.p = p

    def targets(self, dt, t, roll, pitch, gyro):
        P = self.p
        q = self.home.copy(); bow_env = 0.0
        pitch_fb = 0.38 * (pitch - 0.25 * bow_env) + 0.06 * float(gyro[1])
        roll_fb = 0.30 * roll + 0.05 * float(gyro[0])
        self._vx_s += (self.cmd_vx - self._vx_s) * 0.14
        self._vyaw_s += (self.cmd_vyaw - self._vyaw_s) * 0.14
        spd = min(1.0, abs(self._vx_s) / 0.16 + abs(self._vyaw_s) / 0.90)
        if spd > 0.04:
            self.phase = (self.phase + 2.0 * math.pi * P["freq"] * dt) % (2.0 * math.pi)
            s, c = math.sin(self.phase), math.cos(self.phase)
            sway = -P["sway"] * spd * s
            lift_l = max(0.0, s) * P["lift"] * spd
            lift_r = max(0.0, -s) * P["lift"] * spd
            stride = float(np.clip(self._vx_s / 0.16, -1.0, 1.0)) * P["stride"]
            turn = float(np.clip(self._vyaw_s / 0.85, -1.0, 1.0)) * P["turn"]
            q[0] += turn * c; q[1] += sway + roll_fb
            q[2] += stride * c + lift_l * 0.72 + 0.20 * pitch_fb
            q[3] += -lift_l * 1.44
            q[4] += -stride * c + lift_l * 0.72 + pitch_fb
            q[5] += -turn * c; q[6] += sway + roll_fb
            q[7] += -stride * c + lift_r * 0.72 + 0.20 * pitch_fb
            q[8] += -lift_r * 1.44
            q[9] += stride * c + lift_r * 0.72 + pitch_fb
        else:
            q[1] += roll_fb; q[6] += roll_fb
            q[2] += 0.25 * pitch_fb; q[7] += 0.25 * pitch_fb
            q[4] += pitch_fb; q[9] += pitch_fb
        q[10] = float(np.clip(self.cmd_head[0] + 0.20 * np.clip(self._vyaw_s, -1, 1), -1.4, 1.4))
        q[11] = float(np.clip(self.cmd_head[1], -0.45, 0.55))
        q[12] = float(np.clip(self.cmd_head[2], -0.42, 0.42))
        wing_bal = 3.2 * roll + 0.48 * float(gyro[0])
        tail_bal = 1.8 * pitch + 0.25 * float(gyro[1])
        if spd > 0.04:
            flap = 0.28 + 0.80 * spd * (0.5 + 0.5 * math.cos(2.0 * self.phase))
            q[13] = float(np.clip(flap + wing_bal, 0.02, 1.46))
            q[14] = float(np.clip(flap - wing_bal, 0.02, 1.46))
            q[15] = float(np.clip(0.20 * spd * math.cos(2.0 * self.phase) + tail_bal, -0.42, 0.52))
        else:
            idle = 0.12 + 0.14 * (0.5 + 0.5 * math.sin(2.4 * t))
            q[13] = float(np.clip(idle + wing_bal, 0.02, 1.46))
            q[14] = float(np.clip(idle - wing_bal, 0.02, 1.46))
            q[15] = float(np.clip(0.05 * math.sin(1.2 * t) + tail_bal, -0.42, 0.52))
        return q


def quat_to_rp(qw):
    w, x, y, z = qw
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                  [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                  [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    up_b = R.T @ np.array([0, 0, 1.0])  # 가속도계가 재는 '위' 방향 (몸 기준)
    roll = math.atan2(up_b[1], max(1e-4, up_b[2]))
    pitch = math.atan2(-up_b[0], max(1e-4, math.hypot(up_b[1], up_b[2])))
    tilt = math.degrees(math.acos(np.clip(up_b[2], -1, 1)))
    yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    return roll, pitch, tilt, yaw


def simulate(model_kw=None, home=None, cmd=(0.0, 0.0), secs=10.0, imu=False, latency_steps=1,
             cpg_params=None, settle=1.0, ramp=None, video=None, seed=0, xml_name=None, script=None):
    model_kw = model_kw or {}
    xml = os.path.join(HERE, "_gen", xml_name or f"m_{abs(hash(json.dumps(model_kw, sort_keys=True)))}.xml")
    build(xml, write_meshes=not os.path.exists(os.path.join(HERE, "_gen", "servo01.stl")), **model_kw)
    m = mujoco.MjModel.from_xml_path(xml); d = mujoco.MjData(m)
    home = np.zeros(16) if home is None else np.array(home, float)
    cpg = Cpg(home, cpg_params)
    # 시작 자세
    jq = [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in JOINT_ORDER]
    jv = [m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in JOINT_ORDER]
    d.qpos[2] = 0.0015
    first = np.clip(limit_pair(cpg.targets(0.02, 0, 0, 0, np.zeros(3))), SAFE_MIN, SAFE_MAX)
    cpg.phase = 0.0
    for i, a in enumerate(jq): d.qpos[a] = first[i]
    d.ctrl[:] = first
    mujoco.mj_forward(m, d)
    ctrl_dt = 0.02; n_sub = int(round(ctrl_dt / m.opt.timestep))
    pend = [first.copy() for _ in range(latency_steps)]
    tq_log, q_log, tgt_log, base_log = [], [], [], []
    fell_at = None; t = 0.0
    total_steps = int((settle + secs) / ctrl_dt)
    renderer = None; frames = []
    if video:
        renderer = mujoco.Renderer(m, 480, 640)
        cam = mujoco.MjvCamera(); cam.distance = 0.55; cam.elevation = -12; cam.azimuth = 135
        opt = mujoco.MjvOption()
    for k in range(total_steps):
        t = k * ctrl_dt
        if script:
            script(cpg, t - settle)
        elif t >= settle:
            frac = 1.0 if not ramp else min(1.0, (t - settle) / ramp)
            cpg.cmd_vx, cpg.cmd_vyaw = cmd[0] * frac, cmd[1] * frac
        roll, pitch, tilt, yaw = quat_to_rp(d.qpos[3:7])
        gyro = d.sensordata[4:7].copy() if imu else np.zeros(3)
        if not imu:
            roll = pitch = 0.0
        tgt = cpg.targets(ctrl_dt, t, roll, pitch, gyro)
        tgt = np.clip(limit_pair(tgt), SAFE_MIN, SAFE_MAX)
        pend.append(tgt); d.ctrl[:] = pend.pop(0)
        tq = np.zeros(16)
        for _ in range(n_sub):
            mujoco.mj_step(m, d)
            tq += np.abs(d.actuator_force)
        tq /= n_sub
        _, _, tilt, yaw = quat_to_rp(d.qpos[3:7])
        if t >= settle:
            tq_log.append(d.actuator_force.copy()); q_log.append(d.qpos[jq].copy()); tgt_log.append(d.ctrl.copy())
            base_log.append([t - settle, d.qpos[0], d.qpos[1], d.qpos[2], tilt, yaw])
        if fell_at is None and (tilt > 35 or d.qpos[2] < -0.04):
            fell_at = t - settle
        if renderer is not None and k % 2 == 0:
            cam.lookat[:] = [d.qpos[0], d.qpos[1], 0.09]
            renderer.update_scene(d, cam); frames.append(renderer.render())
        if fell_at is not None and t - settle > fell_at + 1.0:
            break
    tq_log = np.array(tq_log); base_log = np.array(base_log)
    res = dict(fell_at=fell_at, secs_run=float(base_log[-1, 0]) if len(base_log) else 0.0)
    if len(base_log):
        res["dx_mm"] = float((base_log[-1, 1] - base_log[0, 1]) * 1000)
        res["dy_mm"] = float((base_log[-1, 2] - base_log[0, 2]) * 1000)
        res["yaw_deg"] = float(base_log[-1, 5] - base_log[0, 5])
        res["max_tilt"] = float(base_log[:, 4].max())
        ok = base_log[:, 0] < (fell_at if fell_at is not None else 1e9)
        if ok.sum() > 5:
            T = np.abs(tq_log[ok])
            res["mean_tq"] = T.mean(0).tolist(); res["peak_tq"] = np.percentile(T, 99, axis=0).tolist()
            res["sat_frac"] = (T > 0.97 * STALL_NM * model_kw.get("stall_scale", 1.0)).mean(0).tolist()
            res["track_err_deg"] = np.degrees(np.abs(np.array(q_log)[ok] - np.array(tgt_log)[ok]).mean(0)).tolist()
    if video and frames:
        import imageio
        imageio.mimsave(video, frames, fps=25)
    res["base"] = base_log
    return res


def report(name, r):
    f = r["fell_at"]
    s = f"[{name}] " + (f"넘어짐 {f:.2f}초" if f is not None else f"안 넘어짐({r['secs_run']:.1f}초)")
    s += f" | 앞으로 {r.get('dx_mm', 0):.0f}mm 옆 {r.get('dy_mm', 0):.0f}mm 방향 {r.get('yaw_deg', 0):.0f}° 최대기울기 {r.get('max_tilt', 0):.1f}°"
    print(s)
    if "mean_tq" in r:
        kgcm = lambda x: x / 0.0980665
        names = ["L골반회전", "L골반기울", "L허벅지", "L무릎", "L발목"]
        for i in range(5):
            print(f"    {names[i]}: 평균 {kgcm(r['mean_tq'][i]):.2f} / 최대 {kgcm(r['peak_tq'][i]):.2f} kg·cm  "
                  f"(R: {kgcm(r['mean_tq'][i+5]):.2f} / {kgcm(r['peak_tq'][i+5]):.2f})  힘바닥 {100*max(r['sat_frac'][i], r['sat_frac'][i+5]):.0f}%  "
                  f"따라감오차 {r['track_err_deg'][i]:.1f}°")


if __name__ == "__main__":
    r = simulate(cmd=(0, 0), secs=5); report("서 있기", r)
    r = simulate(cmd=(0.12, 0), secs=10); report("걷기 0.12", r)
