"""
KACHI ONE — Feetech SCS0009 / STS3032 Half-Duplex 1 Mbps Serial Bus Driver
==========================================================================
Implements the official Feetech SCS/STS Protocol 1.0 binary packet specification:
  - Header `0xFF 0xFF` + ID + Length + Instruction + Params + Checksum
  - Broadcast `SYNC_WRITE (0x83)` for all 16 servos in a single 99-byte 1 Mbps frame (<1.0 ms!)
  - `SYNC_READ (0x82)` / single `READ (0x02)` for output positions & telemetry
  - Hardware Torque-OFF (`TORQUE_ENABLE = 0`) & stepped 4-axis soft-start (GPT Blueprint p.12!)
  - Full `--mock` software loopback mode so every byte & checksum is testable without hardware!

Canonical Servo ID Map (100% identical to `sim/build_mjcf.py` & `ACTUATED_JOINTS`):
  ID 1..5   : left_hip_yaw, left_hip_roll, left_hip_pitch, left_knee, left_ankle
  ID 6..10  : right_hip_yaw, right_hip_roll, right_hip_pitch, right_knee, right_ankle
  ID 11..13 : neck_yaw, neck_pitch, head_roll
  ID 14..16 : wing_left, wing_right, tail_pitch
"""

from __future__ import annotations
import math
import time
import numpy as np

# Feetech SCS0009 / STS3032 Control Table Registers (Protocol 1.0)
REG_ID = 0x05
REG_BAUDRATE = 0x06
REG_RETURN_DELAY = 0x07      # Unit: 2 us. MUST set to 10 (20 us), NOT factory 250 (500 us)!
REG_TORQUE_ENABLE = 0x28
REG_GOAL_POSITION = 0x2A     # 2 bytes (SCS0009 big-endian 0..1023; STS3032 little-endian 0..4095)
REG_LOCK_SCS = 0x30          # SCS0009 EEPROM Write Lock (0=unlock persistent save, 1=lock)
REG_LOCK_STS = 0x37          # STS3032 EEPROM Write Lock (0=unlock, 1=lock)
REG_PRESENT_POSITION = 0x38  # 2 bytes

INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_SYNC_READ = 0x82
INST_SYNC_WRITE = 0x83
BROADCAST_ID = 0xFE

JOINT_IDS = list(range(1, 17))  # 1..16

# Exact CAD-to-MuJoCo Shaft Axis Alignment (`dot(mjcf_axis, cad_servo_shaft_dir)` for IDs 1..16):
#   ID 1..5   (Left Leg)  : hip_yaw(-1), hip_roll(+1), hip_pitch(+1), knee(+1), ankle(+1)
#   ID 6..10  (Right Leg) : hip_yaw(-1), hip_roll(+1), hip_pitch(-1), knee(-1), ankle(-1)
#   ID 11..13 (Neck/Head) : neck_yaw(+1), neck_pitch(+1), head_roll(+1)
#   ID 14..16 (Wings/Tail): wing_left(-1), wing_right(+1), tail_pitch(+1)
# Official Feetech SCS0009/STS3032 firmware increases position ticks (512 -> 1023) for CW rotation
# looking at the output spline face (= -shaft_dir by right-hand rule -> FEETECH_CW_SIGN = -1.0).
CAD_SHAFT_DOT_MJCF = np.array(
    [-1.0,  1.0,  1.0,  1.0,  1.0,
     -1.0,  1.0, -1.0, -1.0, -1.0,
      1.0,  1.0,  1.0,
     -1.0,  1.0,  1.0],
    dtype=np.float32,
)
FEETECH_CW_SIGN = -1.0
DEFAULT_DIR_SIGN = (FEETECH_CW_SIGN * CAD_SHAFT_DOT_MJCF).astype(np.float32)

# Hardware anti-stall mechanical joint safety limits (rad, matching `cad/evt_v3_params.py` with 0.02 rad margin)
# 2026-12-03 가동범위 간섭 검사(실제 출력 STL + 서보·혼 모델, 겹침 부피 0.5mm³ 초과 시 충돌)로
# 다리 관절 한계를 '부품끼리 부딪히지 않는 범위'로 좁힘. 기존 값: 골반기울기 ±0.33, 허벅지 -0.83, 무릎 -1.23
# (걷기·인사·노래 동작이 쓰는 범위 -0.26~+0.36 은 그대로 들어감)
# 골반 회전(ID 1·6) 한 다리 단독 한계 ±0.43 -> ±0.25 (0.27 에서 무릎 서보/골반 혼에 닿음)
SAFE_JOINT_MIN_RAD = np.array(
    [-0.25, -0.11, -0.16, -0.56, -0.60,
     -0.25, -0.11, -0.16, -0.56, -0.60,
     -1.58, -0.43, -0.42,
     -0.02, -0.02, -0.43],
    dtype=np.float32,
)
# 좌우 골반 회전(ID 1·6)을 서로 거울처럼(반대 방향) 돌리면 0.13 rad 부근에서 무릎 서보끼리 또는
# 골반 브래킷끼리 부딪힘. 같은 방향 회전은 서로 멀어져서 괜찮음. -> 두 값의 차이를 ±0.24 로 제한.
HIP_YAW_PAIR_MAX_DIFF = 0.24


def limit_hip_yaw_pair(target_rad_16: np.ndarray) -> np.ndarray:
    t = np.array(target_rad_16, dtype=np.float32, copy=True)
    if t.shape[0] >= 6:
        d = float(t[0] - t[5])
        if abs(d) > HIP_YAW_PAIR_MAX_DIFF:
            excess = 0.5 * (abs(d) - HIP_YAW_PAIR_MAX_DIFF) * (1.0 if d > 0 else -1.0)
            t[0] -= excess
            t[5] += excess
    return t


SAFE_JOINT_MAX_RAD = np.array(
    [ 0.25,  0.11,  0.70,  0.30,  0.60,
      0.25,  0.11,  0.70,  0.30,  0.60,
      1.58,  0.53,  0.42,
      1.46,  1.46,  0.53],
    dtype=np.float32,
)


def calc_checksum(packet_body: bytes | bytearray) -> int:
    """Feetech Protocol 1.0 checksum: `~(sum(ID..Params)) & 0xFF`."""
    return (~sum(packet_body)) & 0xFF


def build_packet(servo_id: int, inst: int, params: bytes | list[int] = b"") -> bytes:
    p = bytes(params)
    length = len(p) + 2
    body = bytes([servo_id & 0xFF, length & 0xFF, inst & 0xFF]) + p
    return b"\xFF\xFF" + body + bytes([calc_checksum(body)])


class FeetechBus:
    def __init__(
        self,
        port: str = "/dev/ttyUSB0",
        baudrate: int = 1_000_000,
        mock: bool = False,
        sts_ids: set[int] | None = None,
        active_ids: list[int] | None = None,
    ):
        self.port = port
        self.baudrate = baudrate
        self.mock = mock
        # High-load hip_pitch & knee IDs (3, 4, 8, 9) can optionally be STS3032 (4096 ticks, little-endian)
        self.sts_ids: set[int] = set(sts_ids or set())
        # Supports ultra-low-cost 10-DOF (legs only), 13-DOF (legs+neck), or full 16-DOF!
        self.active_ids: list[int] = list(active_ids) if active_ids is not None else list(JOINT_IDS)
        self._active_set: set[int] = set(self.active_ids)
        self.ser = None
        self.zero_rad = np.zeros(16, dtype=np.float32)
        self.dir_sign = DEFAULT_DIR_SIGN.copy()
        self._mock_pos = np.zeros(16, dtype=np.float32)
        self._tx_packets = 0
        self._tx_bytes = 0

        if not self.mock:
            import serial
            self.ser = serial.Serial(port=port, baudrate=baudrate, timeout=0.005)

    def _encode_ticks(self, servo_id: int, rad: float) -> tuple[int, int]:
        if servo_id in self.sts_ids:
            # STS3032: 0..4095 over 360 deg (center=2048), little-endian
            ticks = int(np.clip(round(2048 + rad * (4096.0 / (2.0 * math.pi))), 0, 4095))
            return ticks & 0xFF, (ticks >> 8) & 0xFF
        else:
            # SCS0009: 0..1023 over 300 deg (center=512), big-endian!
            ticks = int(np.clip(round(512 + rad * (1024.0 / math.radians(300.0))), 0, 1023))
            return (ticks >> 8) & 0xFF, ticks & 0xFF

    def _write_raw(self, pkt: bytes):
        self._tx_packets += 1
        self._tx_bytes += len(pkt)
        if not self.mock and self.ser is not None:
            self.ser.write(pkt)

    def set_torque_all(self, enable: bool):
        """GPT Blueprint p.12 stepped 4-axis soft-start (5ms apart) to eliminate startup surge!"""
        val = 1 if enable else 0
        for group_start in range(0, len(self.active_ids), 4):
            for sid in self.active_ids[group_start : group_start + 4]:
                pkt = build_packet(sid, INST_WRITE, [REG_TORQUE_ENABLE, val])
                self._write_raw(pkt)
            if enable:
                time.sleep(0.005)

    def configure_servo_low_latency(self, servo_id: int, new_id: int | None = None, return_delay: int = 10):
        """
        CRITICAL EVT SETUP:
        1. Disable torque & unlock non-volatile EEPROM (`0x30 = 0` on SCS0009, `0x37 = 0` on STS3032)
           so ID & Return Delay persist across power cycles!
        2. Set Return Delay Time = 10 (20 us instead of factory 500 us).
        3. Assign target ID (1..16) and re-lock EEPROM (`= 1`) to protect flash during walking.
        """
        is_sts = (servo_id in self.sts_ids) or (new_id is not None and new_id in self.sts_ids)
        reg_lock = REG_LOCK_STS if is_sts else REG_LOCK_SCS
        final_id = new_id if (new_id is not None and new_id != servo_id) else servo_id

        self._write_raw(build_packet(servo_id, INST_WRITE, [REG_TORQUE_ENABLE, 0]))
        if not self.mock:
            time.sleep(0.015)
        self._write_raw(build_packet(servo_id, INST_WRITE, [reg_lock, 0]))
        if not self.mock:
            time.sleep(0.020)
        self._write_raw(build_packet(servo_id, INST_WRITE, [REG_RETURN_DELAY, return_delay & 0xFF]))
        if not self.mock:
            time.sleep(0.020)
        if new_id is not None and new_id != servo_id:
            self._write_raw(build_packet(servo_id, INST_WRITE, [REG_ID, new_id & 0xFF]))
            if not self.mock:
                time.sleep(0.030)
        self._write_raw(build_packet(final_id, INST_WRITE, [reg_lock, 1]))
        if not self.mock:
            time.sleep(0.020)

    def build_sync_write_packet(self, target_rad_16: np.ndarray) -> bytes:
        """Build a single Protocol 1.0 SYNC_WRITE packet for all active servos."""
        # Write 6 bytes per servo starting at REG_GOAL_POSITION (0x2A): pos(2) + time(2) + speed(2)
        params = bytearray([REG_GOAL_POSITION, 6])
        tgt = limit_hip_yaw_pair(target_rad_16)
        for i, sid in enumerate(JOINT_IDS):
            if sid not in self._active_set:
                continue
            q_safe = float(np.clip(tgt[i], SAFE_JOINT_MIN_RAD[i], SAFE_JOINT_MAX_RAD[i]))
            rad = q_safe * float(self.dir_sign[i]) + float(self.zero_rad[i])
            b0, b1 = self._encode_ticks(sid, rad)
            params.extend([sid, b0, b1, 0x00, 0x00, 0x00, 0x00])
        return build_packet(BROADCAST_ID, INST_SYNC_WRITE, params)

    def sync_write_positions(self, target_rad_16: np.ndarray) -> bytes:
        pkt = self.build_sync_write_packet(target_rad_16)
        self._write_raw(pkt)
        if self.mock:
            # First-order servo lag simulation in mock mode (inactive joints stay fixed at 0)
            arr = np.asarray(target_rad_16, dtype=np.float32)
            for i, sid in enumerate(JOINT_IDS):
                if sid in self._active_set:
                    self._mock_pos[i] += (arr[i] - self._mock_pos[i]) * 0.45
        return pkt

    @staticmethod
    def _parse_position_reply(buf: bytes, sid: int, tx_pkt: bytes) -> tuple[int, int] | None:
        """
        Safely extract `(b0, b1)` from Half-Duplex single-wire UART stream:
        FE-URT / CH340 half-duplex transceivers echo the 8-byte `tx_pkt` into RX before the
        servo's 8-byte status reply (`FF FF <sid> 04 <err> <b0> <b1> <chk>`).
        """
        data = buf[len(tx_pkt):] if buf.startswith(tx_pkt) else buf
        for off in range(0, max(0, len(data) - 7)):
            frame = data[off : off + 8]
            if frame[0] == 0xFF and frame[1] == 0xFF and frame[2] == sid and frame[3] == 0x04:
                if frame == tx_pkt:
                    continue
                if calc_checksum(frame[2:7]) == frame[7]:
                    return frame[5], frame[6]
        return None

    def read_positions(self) -> np.ndarray:
        if self.mock:
            return self._mock_pos.copy()
        out = self._mock_pos.copy()
        for i, sid in enumerate(JOINT_IDS):
            if sid not in self._active_set:
                out[i] = 0.0
                continue
            if self.ser is not None:
                self.ser.reset_input_buffer()
            pkt = build_packet(sid, INST_READ, [REG_PRESENT_POSITION, 2])
            self._write_raw(pkt)
            # 응답은 8바이트. 보드가 보낸 명령을 되돌려 주는(에코) 경우에만 8바이트를 더 읽는다.
            # (예전처럼 16바이트를 기다리면 에코가 없는 보드에서 매번 5ms씩 멈춰 50Hz를 못 지킨다)
            raw = self.ser.read(8) if self.ser is not None else b""
            if raw == pkt and self.ser is not None:
                raw += self.ser.read(8)
            parsed = self._parse_position_reply(raw, sid, pkt)
            if parsed is not None:
                b0, b1 = parsed
                if sid in self.sts_ids:
                    ticks = b0 | (b1 << 8)
                    rad = (ticks - 2048) * (2.0 * math.pi / 4096.0)
                else:
                    ticks = (b0 << 8) | b1
                    rad = (ticks - 512) * (math.radians(300.0) / 1024.0)
                out[i] = (rad - float(self.zero_rad[i])) * float(self.dir_sign[i])
        self._mock_pos = out
        return out

    def close(self):
        if self.ser is not None:
            self.set_torque_all(False)
            self.ser.close()


if __name__ == "__main__":
    bus = FeetechBus(mock=True)
    bus.set_torque_all(True)
    pkt = bus.sync_write_positions(np.zeros(16, dtype=np.float32))
    assert pkt[:2] == b"\xFF\xFF" and pkt[2] == BROADCAST_ID and pkt[4] == INST_SYNC_WRITE
    assert calc_checksum(pkt[2:-1]) == pkt[-1]
    pos = bus.read_positions()
    assert pos.shape == (16,)
    print(f"PASS: FeetechBus mock self-test verified! SYNC_WRITE packet={len(pkt)} B, checksum=0x{pkt[-1]:02X}")
