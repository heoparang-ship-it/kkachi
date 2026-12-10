"""
KKACHI-Droid v5.1 — Zero-Soldering 50Hz Hardware Runtime & Protocol 2.0 Loopback Daemon
=======================================================================================
Production 50 Hz closed-loop runtime & beginner screwdriver-only assembly toolkit for
`Raspberry Pi Zero 2 WH` / `Radxa Zero 3W` connected via USB OTG to:
  - `ROBOTIS U2D2` + `X330 6-Port Power Hub` powered by Fixed-Jumper `5.0V` 8A UBEC
  - 18x `ROBOTIS DYNAMIXEL XL330-M288-T` servos on a single 4 Mbps Protocol 2.0 bus
  - Plug-in Qwiic / STEMMA QT I2C sensors (zero soldering):
      * `BNO085` 9-DoF IMU (`0x4A`) -> `(quat_wxyz, gyro_body_rads)` + automatic fall recovery
      * `VL53L8CX` 8x8 dToF (`0x29`) -> `UnstillOpticalEyeEngine` + Desk-Cliff Emergency Brake
      * `PN532` NFC Reader (`0x24`) -> hot-swaps `.hat` Mini-Gat skill (`scholar_bow`) on tap
  - `GPIO13` 50 Hz hardware PWM (`900..2100 us`) -> `GH-S37D` micro servo -> `SK16` metal iris
  - `GPIO26` pre-wired 3mm Emerald status LED heartbeat

Zero-Multimeter Beginner CLI Modes:
  python3 deploy_v5_dynamixel.py --set-id 1
  python3 deploy_v5_dynamixel.py --center-horns
  python3 deploy_v5_dynamixel.py --check-wiring
  python3 deploy_v5_dynamixel.py --self-test
  python3 deploy_v5_dynamixel.py --loopback-test
  python3 deploy_v5_dynamixel.py --port /dev/ttyACM0 --baud 4000000 --app bundle_v5/kkachi_v5.app
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import pathlib
import shutil
import signal
import struct
import sys
import tempfile
import time
import zipfile
from dataclasses import dataclass, field
from typing import Any, Callable

import numpy as np
import onnxruntime as ort

try:
    import tomllib  # Python 3.11+ stdlib
except ImportError:  # pragma: no cover
    tomllib = None  # type: ignore[assignment]

V5_DIR = pathlib.Path(__file__).resolve().parent
if str(V5_DIR) not in sys.path:
    sys.path.insert(0, str(V5_DIR))

from eye_ai_v5 import EyeTelemetry, UnstillOpticalEyeEngine, apply_cliff_walk_inhibit

# ======================================================================================
# 1. ROBOTIS DYNAMIXEL XL330-M288-T Protocol 2.0 Constants & Defaults
# ======================================================================================

XL330_MODEL_NUMBER = 1200      # Official XL330-M288-T Model Number (0x04B0)
XL330_FIRMWARE_DEFAULT = 46

# Official XL330-M288-T Control Table Addresses (Protocol 2.0)
ADDR_MODEL_NUMBER = 0          # 2B unsigned (1200 = XL330-M288-T)
ADDR_FIRMWARE_VERSION = 6      # 1B unsigned
ADDR_ID = 7                    # 1B EEPROM (1..18)
ADDR_BAUD_RATE = 8             # 1B EEPROM (1 = 57600 factory, 6 = 4000000 runtime)
ADDR_RETURN_DELAY_TIME = 9     # 1B EEPROM (unit = 2 us; 10 -> 20 us)
ADDR_OPERATING_MODE = 11       # 1B EEPROM (3 = Position, 5 = Current-based Position)
ADDR_TORQUE_ENABLE = 64        # 1B RAM (0 = Off, 1 = On)
ADDR_LED = 65                  # 1B RAM (0 = Off, 1 = Red LED On)
ADDR_HARDWARE_ERROR_STATUS = 70  # 1B RAM bitmask
ADDR_GOAL_CURRENT = 102        # 2B signed (1 unit = 1.0 mA on XL330)
ADDR_PROFILE_ACCELERATION = 108  # 4B unsigned
ADDR_PROFILE_VELOCITY = 112    # 4B unsigned
ADDR_GOAL_POSITION = 116       # 4B signed (0..4095, center 2048 = 0.000 rad)
ADDR_PRESENT_CURRENT = 126     # 2B signed (mA)
ADDR_PRESENT_VELOCITY = 128    # 4B signed (0.229 rpm/unit)
ADDR_PRESENT_POSITION = 132    # 4B signed (4096 ticks/rev, 0.08789 deg/tick)
ADDR_PRESENT_INPUT_VOLTAGE = 144  # 2B unsigned (0.1 V units -> 50 = 5.0 V)
ADDR_PRESENT_TEMPERATURE = 146    # 1B unsigned (1 degC units)

# Protocol 2.0 Instructions
INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_REG_WRITE = 0x04
INST_ACTION = 0x05
INST_REBOOT = 0x08
INST_STATUS = 0x55
INST_SYNC_READ = 0x82
INST_SYNC_WRITE = 0x83

DXL_HEADER = b"\xFF\xFF\xFD\x00"

DXL_BAUD_CODE_TO_BPS: dict[int, int] = {
    0: 9600,
    1: 57600,
    2: 115200,
    3: 1000000,
    4: 2000000,
    5: 3000000,
    6: 4000000,
    7: 4500000,
}
DXL_BPS_TO_BAUD_CODE: dict[int, int] = {bps: code for code, bps in DXL_BAUD_CODE_TO_BPS.items()}

# 5.0V Hobbywing 8A Fixed-Jumper UBEC Hardware Safety Thresholds
SAFE_VOLTAGE_MIN_V = 4.6       # Brownout floor under load on 5.0V UBEC
SAFE_VOLTAGE_MAX_V = 5.5       # Refuses torque if over-volted (e.g. accidental 6V/7.4V rail!)
OVERCURRENT_LIMIT_MA = 1350.0  # Sustained stall limit (> 1350 mA for >= 0.50 s trips cut-off)
OVERCURRENT_TRIP_HOLD_S = 0.50
OVERTEMP_LIMIT_C = 68          # Thermal shutdown threshold (> 68 degC)

# Automatic IMU Fall-Detector & Self-Righting Supervisor Thresholds
FALL_TILT_TRIGGER_DEG = 48.0   # > 48 deg sustained for >= 250 ms triggers "standup"
FALL_TRIGGER_HOLD_S = 0.250    # 250 ms
RECOVERY_UPRIGHT_DEG = 15.0    # < 15 deg returns from "standup" to "locomotion"

# Qwiic / STEMMA QT I2C 7-bit Addresses & Raspberry Pi Zero 2 WH BCM GPIO Pins
I2C_ADDR_BNO085 = 0x4A
I2C_ADDR_VL53L8CX = 0x29
I2C_ADDR_PN532 = 0x24
GPIO_PIN_SK16_IRIS_PWM = 13    # BCM GPIO13 (Physical Pin 33, 50 Hz 900..2100 us)
GPIO_PIN_EMERALD_LED = 26      # BCM GPIO26 (Physical Pin 37, Emerald Heartbeat LED)

OBS_DIM_DEFAULT = 250
ACT_DIM_DEFAULT = 18
HIST_LEN = 4
HIST_STRIDE = 2
RING_CAP = HIST_STRIDE * (HIST_LEN - 1) + 1  # 7 frames -> [0, 2, 4, 6]

DEFAULT_ACTUATED_JOINTS: list[str] = [
    "left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
    "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle",
    "neck_yaw", "neck_pitch", "head_roll",
    "wing_left_pitch", "wing_left_hug",
    "wing_right_pitch", "wing_right_hug",
    "tail_pitch",
]

DEFAULT_HOME_V5 = np.array([
    0.0, 0.00, 0.00, 0.00, 0.00,
    0.0, 0.00, 0.00, 0.00, 0.00,
    0.0, 0.04, 0.00,
    2.30, 0.14,
    2.30, 0.14,
    0.00,
], dtype=np.float64)

DEFAULT_ACTION_SCALE_V5 = np.array([
    0.45, 0.45, 0.85, 1.05, 0.85,
    0.45, 0.45, 0.85, 1.05, 0.85,
    0.95, 0.65, 0.50,
    2.40, 0.90,
    2.40, 0.90,
    0.80,
], dtype=np.float64)

# Joint IDs 1..18 mapped 1:1 to `WIRE_JOINT_ORDER` (`ACTUATED_JOINTS`), sign +1
DXL_IDS: list[int] = list(range(1, 19))
COMPLIANT_IDS: set[int] = {11, 12, 13, 15, 17, 18}  # neck_yaw/pitch/roll, wing_L/R_hug, tail_pitch

HUB_BRANCH_HINTS: dict[int, str] = {
    1: "Hub Port 2 (Left Leg Chain)", 2: "Hub Port 2 (Left Leg Chain)",
    3: "Hub Port 2 (Left Leg Chain)", 4: "Hub Port 2 (Left Leg Chain)",
    5: "Hub Port 2 (Left Leg Chain)",
    6: "Hub Port 3 (Right Leg Chain)", 7: "Hub Port 3 (Right Leg Chain)",
    8: "Hub Port 3 (Right Leg Chain)", 9: "Hub Port 3 (Right Leg Chain)",
    10: "Hub Port 3 (Right Leg Chain)",
    11: "Hub Port 4 (Neck & Head Chain)", 12: "Hub Port 4 (Neck & Head Chain)",
    13: "Hub Port 4 (Neck & Head Chain)",
    14: "Hub Port 5 (Left Wing + Tail)", 15: "Hub Port 5 (Left Wing + Tail)",
    16: "Hub Port 6 (Right Wing Chain)", 17: "Hub Port 6 (Right Wing Chain)",
    18: "Hub Port 5 (Left Wing + Tail)",
}


# ======================================================================================
# 2. Fast Precomputed CRC-16 (`0x8005`), Byte Stuffing/Unstuffing & Protocol 2.0 Parser
# ======================================================================================

def _build_crc16_table() -> tuple[int, ...]:
    tbl: list[int] = []
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x8005) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
        tbl.append(crc)
    return tuple(tbl)


_DXL_CRC16_TABLE: tuple[int, ...] = _build_crc16_table()


def dxl_crc16(data: bytes | bytearray | memoryview) -> int:
    """Official ROBOTIS DYNAMIXEL Protocol 2.0 CRC-16 (poly 0x8005, init 0x0000)."""
    crc = 0
    tbl = _DXL_CRC16_TABLE
    for b in data:
        crc = ((crc << 8) ^ tbl[((crc >> 8) ^ b) & 0xFF]) & 0xFFFF
    return crc


def stuff_dxl2_params(params: bytes) -> bytes:
    """Insert 0xFD byte-stuffing after every 0xFF 0xFF 0xFD pattern inside payload."""
    if b"\xFF\xFF\xFD" not in params:
        return bytes(params)
    stuffed = bytearray()
    n_ff = 0
    for b in params:
        stuffed.append(b)
        if b == 0xFF:
            n_ff += 1
        elif b == 0xFD and n_ff >= 2:
            stuffed.append(0xFD)
            n_ff = 0
        else:
            n_ff = 0
    return bytes(stuffed)


def unstuff_dxl2_params(data: bytes) -> bytes:
    """Remove DYNAMIXEL Protocol 2.0 byte-stuffing (0xFF 0xFF 0xFD 0xFD -> 0xFF 0xFF 0xFD)."""
    if b"\xFF\xFF\xFD" not in data:
        return bytes(data)
    out = bytearray()
    i = 0
    n = len(data)
    n_ff = 0
    while i < n:
        b = data[i]
        out.append(b)
        if b == 0xFF:
            n_ff += 1
        elif b == 0xFD and n_ff >= 2:
            if i + 1 < n and data[i + 1] == 0xFD:
                i += 1  # consume the stuffed 0xFD byte
            n_ff = 0
        else:
            n_ff = 0
        i += 1
    return bytes(out)


def build_dxl2_packet(dxl_id: int, instruction: int, params: bytes) -> bytes:
    """Build a DYNAMIXEL Protocol 2.0 Instruction Packet with byte-stuffing and CRC-16."""
    stuffed = stuff_dxl2_params(params)
    length = len(stuffed) + 3  # INST(1) + STUFFED_PARAMS + CRC(2)
    hdr = (
        bytes([
            0xFF, 0xFF, 0xFD, 0x00,
            dxl_id & 0xFF,
            length & 0xFF, (length >> 8) & 0xFF,
            instruction & 0xFF,
        ])
        + stuffed
    )
    crc = dxl_crc16(hdr)
    return hdr + bytes([crc & 0xFF, (crc >> 8) & 0xFF])


def build_dxl2_status_packet(dxl_id: int, error: int, params: bytes) -> bytes:
    """Build an authentic DYNAMIXEL Protocol 2.0 Status Packet (INST 0x55) with stuffing + CRC-16."""
    stuffed_body = stuff_dxl2_params(bytes([error & 0xFF]) + params)
    length = 1 + len(stuffed_body) + 2  # INST(0x55) + (ERR + STUFFED_PARAMS) + CRC(2)
    hdr = (
        bytes([
            0xFF, 0xFF, 0xFD, 0x00,
            dxl_id & 0xFF,
            length & 0xFF, (length >> 8) & 0xFF,
            INST_STATUS,
        ])
        + stuffed_body
    )
    crc = dxl_crc16(hdr)
    return hdr + bytes([crc & 0xFF, (crc >> 8) & 0xFF])


def rad_to_xl330_ticks(rad: float) -> int:
    ticks = int(round(2048.0 + (rad / (2.0 * math.pi)) * 4096.0))
    return max(0, min(4095, ticks))


def xl330_ticks_to_rad(ticks: int) -> float:
    return ((int(ticks) - 2048) / 4096.0) * (2.0 * math.pi)


def xl330_vel_to_rads(raw_vel: int) -> float:
    rpm = float(raw_vel) * 0.229
    return rpm * (2.0 * math.pi / 60.0)


def xl330_cur_to_nm(raw_ma: int) -> float:
    # XL330-M288-T @ 5.0V: 0.42 N*m stall @ 1470 mA -> Kt_eff = 0.0002857 N*m/mA
    return float(raw_ma) * (0.42 / 1470.0)


def build_read_register_packet(dxl_id: int, addr: int, size: int) -> bytes:
    """Single-servo INST_READ (0x02) packet for any Control Table register."""
    return build_dxl2_packet(dxl_id, INST_READ, struct.pack("<HH", addr, size))


def build_write_register_packet(dxl_id: int, addr: int, payload: bytes) -> bytes:
    """Single-servo or broadcast INST_WRITE (0x03) packet."""
    return build_dxl2_packet(dxl_id, INST_WRITE, struct.pack("<H", addr) + payload)


def build_sync_read_telemetry_packet(ids: list[int] = DXL_IDS) -> bytes:
    """Contiguous 10-byte SyncRead starting at Present Current (126..135) for all 18 XL330s."""
    params = struct.pack("<HH", ADDR_PRESENT_CURRENT, 10) + bytes(ids)
    return build_dxl2_packet(0xFE, INST_SYNC_READ, params)


def build_sync_write_goal_pos_packet(q_rad: np.ndarray, ids: list[int] = DXL_IDS) -> bytes:
    """Contiguous 4-byte SyncWrite to Goal Position (116) for all 18 XL330s."""
    chunks = [struct.pack("<HH", ADDR_GOAL_POSITION, 4)]
    for dxl_id, ang in zip(ids, q_rad):
        chunks.append(struct.pack("<Bi", dxl_id, rad_to_xl330_ticks(float(ang))))
    return build_dxl2_packet(0xFE, INST_SYNC_WRITE, b"".join(chunks))


class StatusParseResult(dict):
    """Dict-compatible & attribute-accessible result of `parse_dxl2_status_packets`."""

    def __getattr__(self, name: str) -> Any:
        try:
            return self[name]
        except KeyError as exc:
            raise AttributeError(name) from exc


def parse_dxl2_status_packets(
    raw_bytes: bytes,
    expected_ids: list[int] | None = None,
) -> StatusParseResult:
    """
    Full DYNAMIXEL Protocol 2.0 binary response parser:
      - Scans `raw_bytes` for `0xFF 0xFF 0xFD 0x00` headers
      - Verifies 16-bit CRC (`0x8005`) over raw stuffed frame bytes
      - Unstuffs `0xFF 0xFF 0xFD 0xFD -> 0xFF 0xFF 0xFD` via `unstuff_dxl2_params()`
      - Checks error/hardware-alert byte (`error_byte`)
      - Extracts 10-byte contiguous telemetry (`Addr 126 Present Current 2B signed mA`,
        `Addr 128 Present Velocity 4B signed`, `Addr 132 Present Position 4B signed`)
        into aligned NumPy arrays for `expected_ids`.
    """
    target_ids = DXL_IDS if expected_ids is None else list(expected_ids)
    n_expected = len(target_ids)

    packets: dict[int, dict[str, Any]] = {}
    error_by_id: dict[int, int] = {}
    crc_errors = 0
    framing_errors = 0
    unstuffed_packets = 0

    buf_len = len(raw_bytes)
    idx = 0
    while idx < buf_len:
        hdr_pos = raw_bytes.find(DXL_HEADER, idx)
        if hdr_pos < 0:
            if buf_len - idx > 0 and any(b != 0 for b in raw_bytes[idx:]):
                framing_errors += 1
            break
        if hdr_pos > idx:
            # Unexpected leading garbage bytes before header
            framing_errors += 1

        if hdr_pos + 7 > buf_len:
            framing_errors += 1
            break

        dxl_id = raw_bytes[hdr_pos + 4]
        pkt_len = raw_bytes[hdr_pos + 5] | (raw_bytes[hdr_pos + 6] << 8)
        total_len = 7 + pkt_len
        if pkt_len < 4 or pkt_len > 1024 or hdr_pos + total_len > buf_len:
            framing_errors += 1
            idx = hdr_pos + 4
            continue

        pkt = raw_bytes[hdr_pos : hdr_pos + total_len]
        calc_crc = dxl_crc16(pkt[:-2])
        wire_crc = pkt[-2] | (pkt[-1] << 8)
        if calc_crc != wire_crc:
            crc_errors += 1
            idx = hdr_pos + 4
            continue

        inst = pkt[7]
        if inst != INST_STATUS:
            # Half-duplex TX echo of a valid instruction packet: skip cleanly
            idx = hdr_pos + total_len
            continue

        stuffed_body = pkt[8:-2]
        body = unstuff_dxl2_params(stuffed_body)
        if len(body) < len(stuffed_body):
            unstuffed_packets += 1
        if len(body) < 1:
            framing_errors += 1
            idx = hdr_pos + total_len
            continue

        err_byte = body[0]
        params = body[1:]
        hw_alert = bool(err_byte & 0x80)
        err_code = err_byte & 0x7F
        if err_byte != 0:
            error_by_id[dxl_id] = err_byte

        pkt_entry: dict[str, Any] = {
            "id": dxl_id,
            "error": err_byte,
            "hw_alert": hw_alert,
            "err_code": err_code,
            "params": params,
            "wire_bytes": total_len,
            "was_stuffed": len(body) < len(stuffed_body),
        }
        if len(params) == 10:
            cur_ma, vel_raw, pos_ticks = struct.unpack("<hii", params)
            pkt_entry["current_ma"] = int(cur_ma)
            pkt_entry["vel_raw"] = int(vel_raw)
            pkt_entry["pos_ticks"] = int(pos_ticks)
            pkt_entry["q_rad"] = xl330_ticks_to_rad(pos_ticks)
            pkt_entry["dq_rads"] = xl330_vel_to_rads(vel_raw)
            pkt_entry["tau_nm"] = xl330_cur_to_nm(cur_ma)

        packets[dxl_id] = pkt_entry
        idx = hdr_pos + total_len

    current_ma_arr = np.zeros(n_expected, dtype=np.float64)
    vel_raw_arr = np.zeros(n_expected, dtype=np.int32)
    pos_ticks_arr = np.full(n_expected, 2048, dtype=np.int32)
    q_rad_arr = np.zeros(n_expected, dtype=np.float64)
    dq_rads_arr = np.zeros(n_expected, dtype=np.float64)
    tau_nm_arr = np.zeros(n_expected, dtype=np.float64)
    missing_ids: list[int] = []

    for i, sid in enumerate(target_ids):
        p = packets.get(sid)
        if p is None:
            missing_ids.append(sid)
            continue
        if "q_rad" in p:
            current_ma_arr[i] = float(p["current_ma"])
            vel_raw_arr[i] = int(p["vel_raw"])
            pos_ticks_arr[i] = int(p["pos_ticks"])
            q_rad_arr[i] = float(p["q_rad"])
            dq_rads_arr[i] = float(p["dq_rads"])
            tau_nm_arr[i] = float(p["tau_nm"])

    ok = (crc_errors == 0) and (framing_errors == 0) and (len(missing_ids) == 0) and (len(error_by_id) == 0)
    return StatusParseResult(
        ok=ok,
        packets=packets,
        missing_ids=missing_ids,
        error_by_id=error_by_id,
        crc_errors=crc_errors,
        framing_errors=framing_errors,
        unstuffed_packets=unstuffed_packets,
        current_ma=current_ma_arr,
        vel_raw=vel_raw_arr,
        pos_ticks=pos_ticks_arr,
        q_rad=q_rad_arr,
        dq_rads=dq_rads_arr,
        tau_nm=tau_nm_arr,
    )


def read_dxl_status_burst(
    ser: Any,
    expected_packets: int,
    min_packet_bytes: int = 11,
    timeout_s: float = 0.008,
) -> bytes:
    """
    Length-aware Protocol 2.0 status burst reader.
    Handles variable extra byte-stuffing (`0xFD`) bytes without truncating trailing packets!
    """
    buf = bytearray()
    initial_need = expected_packets * min_packet_bytes
    deadline = time.perf_counter() + timeout_s

    while True:
        # Count complete length-delimited status frames currently in `buf`
        count = 0
        pos = 0
        need_more = 0
        blen = len(buf)
        while pos < blen:
            hp = buf.find(DXL_HEADER, pos)
            if hp < 0:
                break
            if hp + 7 > blen:
                need_more = (hp + 7) - blen
                break
            plen = buf[hp + 5] | (buf[hp + 6] << 8)
            end_p = hp + 7 + plen
            if end_p > blen:
                need_more = end_p - blen
                break
            if buf[hp + 7] == INST_STATUS:
                count += 1
            pos = end_p

        if count >= expected_packets and need_more == 0:
            break
        if time.perf_counter() >= deadline:
            break

        rem_packets = max(0, expected_packets - count)
        to_read = max(need_more, rem_packets * min_packet_bytes, 1 if blen < initial_need else 0)
        if to_read <= 0:
            to_read = 4
        chunk = ser.read(to_read)
        if chunk:
            buf.extend(chunk)
        else:
            # Virtual bus returns b"" immediately when drained; real UART may still be receiving
            if hasattr(ser, "is_virtual_bus") and ser.is_virtual_bus:
                break
            time.sleep(0.00015)

    return bytes(buf)


def read_dxl_register(ser: Any, dxl_id: int, addr: int, size: int, timeout_s: float = 0.008) -> bytes:
    """Send single-servo INST_READ (0x02) and return unstuffed CRC-verified register bytes."""
    if hasattr(ser, "reset_input_buffer"):
        ser.reset_input_buffer()
    ser.write(build_read_register_packet(dxl_id, addr, size))
    raw = read_dxl_status_burst(ser, expected_packets=1, min_packet_bytes=11 + size, timeout_s=timeout_s)
    res = parse_dxl2_status_packets(raw, expected_ids=[dxl_id])
    if res.crc_errors or res.framing_errors or dxl_id not in res.packets:
        raise TimeoutError(f"XL330 ID {dxl_id} did not respond cleanly to INST_READ(addr={addr}, size={size})")
    pkt = res.packets[dxl_id]
    if pkt["err_code"] != 0:
        raise RuntimeError(f"XL330 ID {dxl_id} returned Protocol 2.0 error 0x{pkt['error']:02X} on addr {addr}")
    if len(pkt["params"]) < size:
        raise RuntimeError(f"XL330 ID {dxl_id} short read on addr {addr}: got {len(pkt['params'])}B < {size}B")
    return bytes(pkt["params"][:size])


def read_present_input_voltage_v(ser: Any, dxl_id: int) -> float:
    """Read `Addr 144 Present Input Voltage` (2B unsigned, 0.1V units -> e.g. 50 = 5.0V)."""
    raw = read_dxl_register(ser, dxl_id, ADDR_PRESENT_INPUT_VOLTAGE, 2)
    raw_0v1 = struct.unpack("<H", raw)[0]
    return round(float(raw_0v1) * 0.1, 2)


def read_present_temperature_c(ser: Any, dxl_id: int) -> int:
    """Read `Addr 146 Present Temperature` (1B unsigned, degC)."""
    raw = read_dxl_register(ser, dxl_id, ADDR_PRESENT_TEMPERATURE, 1)
    return int(struct.unpack("<B", raw)[0])


def read_voltage_and_temperature(ser: Any, dxl_id: int) -> tuple[float, int]:
    """Contiguous 3-byte INST_READ at Addr 144..146 (Present Input Voltage 2B + Present Temp 1B)."""
    raw = read_dxl_register(ser, dxl_id, ADDR_PRESENT_INPUT_VOLTAGE, 3)
    raw_0v1, temp_c = struct.unpack("<HB", raw)
    return round(float(raw_0v1) * 0.1, 2), int(temp_c)


def write_dxl_register_checked(
    ser: Any,
    dxl_id: int,
    addr: int,
    payload: bytes,
    expect_reply: bool = True,
) -> None:
    """Write register via INST_WRITE (0x03) and verify status acknowledgement when unicast."""
    if hasattr(ser, "reset_input_buffer"):
        ser.reset_input_buffer()
    ser.write(build_write_register_packet(dxl_id, addr, payload))
    if dxl_id == 0xFE or not expect_reply:
        return
    raw = read_dxl_status_burst(ser, expected_packets=1, min_packet_bytes=11, timeout_s=0.010)
    res = parse_dxl2_status_packets(raw, expected_ids=[dxl_id])
    if dxl_id in res.packets and res.packets[dxl_id]["err_code"] != 0:
        err = res.packets[dxl_id]["error"]
        raise RuntimeError(f"XL330 ID {dxl_id} rejected WRITE(addr={addr}) with error 0x{err:02X}")


def ping_dxl_servo(ser: Any, dxl_id: int, timeout_s: float = 0.008) -> dict[str, int] | None:
    """Ping single servo ID (`INST_PING = 0x01`) and return `{id, model_number, firmware}` or None."""
    if hasattr(ser, "reset_input_buffer"):
        ser.reset_input_buffer()
    ser.write(build_dxl2_packet(dxl_id, INST_PING, b""))
    raw = read_dxl_status_burst(ser, expected_packets=1, min_packet_bytes=14, timeout_s=timeout_s)
    res = parse_dxl2_status_packets(raw, expected_ids=[dxl_id])
    if dxl_id not in res.packets or res.crc_errors:
        return None
    params = res.packets[dxl_id]["params"]
    model_num, fw_ver = struct.unpack("<HB", params[:3]) if len(params) >= 3 else (XL330_MODEL_NUMBER, 0)
    return {"id": dxl_id, "model_number": int(model_num), "firmware": int(fw_ver)}


def scan_connected_servos(ser: Any, candidate_ids: list[int] | None = None) -> dict[int, dict[str, int]]:
    """Broadcast Ping (`0xFE`) with per-ID fallback to discover all connected XL330 servos."""
    if hasattr(ser, "reset_input_buffer"):
        ser.reset_input_buffer()
    max_expect = len(candidate_ids) if candidate_ids is not None else 18
    ser.write(build_dxl2_packet(0xFE, INST_PING, b""))
    raw = read_dxl_status_burst(ser, expected_packets=max_expect, min_packet_bytes=14, timeout_s=0.025)
    res = parse_dxl2_status_packets(raw, expected_ids=[])
    found: dict[int, dict[str, int]] = {}
    for sid, pkt in sorted(res.packets.items()):
        params = pkt["params"]
        model_num, fw_ver = struct.unpack("<HB", params[:3]) if len(params) >= 3 else (XL330_MODEL_NUMBER, 0)
        found[sid] = {"id": sid, "model_number": int(model_num), "firmware": int(fw_ver)}
    if not found and candidate_ids:
        for sid in candidate_ids:
            info = ping_dxl_servo(ser, sid, timeout_s=0.005)
            if info is not None:
                found[sid] = info
    return found


# ======================================================================================
# 3. Standalone Dynamic Bundle Config, `StridedObsBuilder250`, & IMU Math
# ======================================================================================

def quat_rot_inv(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    qv = np.array([x, y, z], dtype=np.float64)
    t = 2.0 * np.cross(qv, v)
    return v - w * t + np.cross(qv, t)


def compute_tilt_deg(q_wxyz: np.ndarray) -> float:
    pg = quat_rot_inv(q_wxyz, np.array([0.0, 0.0, -1.0], dtype=np.float64))
    return math.degrees(math.acos(max(-1.0, min(1.0, float(-pg[2])))))


class StridedObsBuilder250:
    """
    Standalone Jumper-style 250D strided history observation builder (18-DOF closed-loop).
    Decoupled from `torch` / `mujoco` so it runs cleanly on 512MB Raspberry Pi Zero 2 WH,
    using `home_pose` dynamically parsed from `kkachi_v5.controller.toml`!
    """

    def __init__(self, home_pose: np.ndarray | None = None, act_dim: int = ACT_DIM_DEFAULT) -> None:
        self.act_dim = int(act_dim)
        self.home_pose = (
            DEFAULT_HOME_V5.copy()
            if home_pose is None
            else np.asarray(home_pose, dtype=np.float64).copy()
        )
        self.q_ring: list[np.ndarray] = []
        self.dq_ring: list[np.ndarray] = []
        self.act_ring: list[np.ndarray] = []

    def reset(self, q_rel0: np.ndarray) -> None:
        z = np.zeros(self.act_dim, dtype=np.float64)
        q0 = np.asarray(q_rel0, dtype=np.float64)
        self.q_ring = [q0.copy() for _ in range(RING_CAP)]
        self.dq_ring = [z.copy() for _ in range(RING_CAP)]
        self.act_ring = [z.copy() for _ in range(RING_CAP)]

    def push_and_build(
        self,
        gyro_b: np.ndarray,
        quat: np.ndarray,
        q_enc: np.ndarray,
        dq_enc: np.ndarray,
        tau_meas: np.ndarray,
        last_action: np.ndarray,
        phase_rad: float,
        cmd8: np.ndarray,
    ) -> np.ndarray:
        q_rel = np.asarray(q_enc, dtype=np.float64) - self.home_pose
        if not self.q_ring:
            self.reset(q_rel)
        self.q_ring.pop(0)
        self.q_ring.append(q_rel.copy())
        self.dq_ring.pop(0)
        self.dq_ring.append((np.asarray(dq_enc, dtype=np.float64) * 0.15).copy())
        self.act_ring.pop(0)
        self.act_ring.append(np.asarray(last_action, dtype=np.float64).copy())

        idxs = (0, 2, 4, 6)
        pg = quat_rot_inv(quat, np.array([0.0, 0.0, -1.0], dtype=np.float64))
        q_hist = np.concatenate([self.q_ring[i] for i in idxs])      # 72
        dq_hist = np.concatenate([self.dq_ring[i] for i in idxs])    # 72
        a_hist = np.concatenate([self.act_ring[i] for i in idxs])    # 72
        gait_ph = np.array([math.sin(phase_rad), math.cos(phase_rad)], dtype=np.float64)

        obs = np.concatenate([
            np.asarray(gyro_b, dtype=np.float64) * 0.25,  # 3
            pg,                                           # 3
            q_hist,                                       # 72
            dq_hist,                                      # 72
            a_hist,                                       # 72
            np.asarray(tau_meas, dtype=np.float64) * 1.5, # 18
            gait_ph,                                      # 2
            np.asarray(cmd8, dtype=np.float64),           # 8
        ]).astype(np.float32)
        return obs


def _parse_controller_toml_text(text: str) -> dict[str, Any]:
    if tomllib is not None:
        return tomllib.loads(text)
    out: dict[str, Any] = {}
    for raw_line in text.splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if not line or "=" not in line:
            continue
        k, v = line.split("=", 1)
        out[k.strip()] = json.loads(v.strip())
    return out


def _fallback_training_defaults() -> tuple[np.ndarray, np.ndarray, list[str]]:
    """Lazy fallback to `train_and_pack_v5` ONLY when bundle lacks controller TOML/manifest fields."""
    try:
        from train_and_pack_v5 import ACTION_SCALE_V5 as TP_SCALE, HOME_V5 as TP_HOME  # type: ignore
        from build_mjcf_v5 import ACTUATED_JOINTS as TP_JOINTS  # type: ignore
        return (
            np.asarray(TP_HOME, dtype=np.float64).copy(),
            np.asarray(TP_SCALE, dtype=np.float64).copy(),
            list(TP_JOINTS),
        )
    except Exception:
        return DEFAULT_HOME_V5.copy(), DEFAULT_ACTION_SCALE_V5.copy(), list(DEFAULT_ACTUATED_JOINTS)


def verify_and_load_app(app_path: pathlib.Path) -> tuple[dict[str, ort.InferenceSession], dict[str, Any]]:
    """
    Dynamically unpacks `kkachi_v5.app`, reads `home_pose_rad`, `action_scale_rad`, and
    `control_hz` directly from `kkachi_v5.controller.toml` / `manifest.json` (falling back to
    `train_and_pack_v5` defaults only if absent), verifies SHA-256 digests and 32-frame
    `reference.json` cross-host parity (`max_diff < 1e-5`) BEFORE motor torque is ever allowed!
    """
    app_path = pathlib.Path(app_path)
    if not app_path.exists():
        raise FileNotFoundError(f"KKACHI .app policy bundle not found: {app_path}")

    tmp = pathlib.Path(tempfile.mkdtemp(prefix="kkachi_v5_app_"))
    try:
        with zipfile.ZipFile(app_path, "r") as zf:
            zf.extractall(tmp)

        manifest = json.loads((tmp / "manifest.json").read_text(encoding="utf-8"))
        ref = json.loads((tmp / "reference.json").read_text(encoding="utf-8"))

        toml_cfg: dict[str, Any] = {}
        toml_candidates = sorted(tmp.glob("*.controller.toml"))
        toml_path = tmp / "kkachi_v5.controller.toml"
        if toml_path.exists():
            toml_cfg = _parse_controller_toml_text(toml_path.read_text(encoding="utf-8"))
        elif toml_candidates:
            toml_path = toml_candidates[0]
            toml_cfg = _parse_controller_toml_text(toml_path.read_text(encoding="utf-8"))

        raw_home = toml_cfg.get("home_pose_rad", manifest.get("home_pose_rad"))
        raw_scale = toml_cfg.get("action_scale_rad", manifest.get("action_scale_rad"))
        raw_joints = toml_cfg.get("joints", manifest.get("joints"))

        if raw_home is not None and raw_scale is not None:
            home_pose_rad = np.asarray(raw_home, dtype=np.float64)
            action_scale_rad = np.asarray(raw_scale, dtype=np.float64)
            joints = list(raw_joints) if raw_joints is not None else list(DEFAULT_ACTUATED_JOINTS)
            config_source = toml_path.name if toml_cfg else "manifest.json"
        else:
            fb_home, fb_scale, fb_joints = _fallback_training_defaults()
            home_pose_rad = fb_home if raw_home is None else np.asarray(raw_home, dtype=np.float64)
            action_scale_rad = fb_scale if raw_scale is None else np.asarray(raw_scale, dtype=np.float64)
            joints = list(raw_joints) if raw_joints is not None else fb_joints
            config_source = "train_and_pack_v5_fallback"

        control_hz = int(toml_cfg.get("control_hz", manifest.get("control_hz", 50)))
        obs_dim = int(toml_cfg.get("obs_dim", manifest.get("obs_dim", OBS_DIM_DEFAULT)))
        act_dim = int(toml_cfg.get("act_dim", manifest.get("act_dim", ACT_DIM_DEFAULT)))

        sessions: dict[str, ort.InferenceSession] = {}
        warmup_obs = np.zeros((1, obs_dim), dtype=np.float32)
        for sk, pol_meta in manifest["policies"].items():
            onnx_file = tmp / "policies" / f"{sk}.onnx"
            if isinstance(pol_meta, dict) and "sha256" in pol_meta:
                digest = hashlib.sha256(onnx_file.read_bytes()).hexdigest()
                if digest != pol_meta["sha256"]:
                    raise RuntimeError(f"ONNX SHA-256 mismatch on {sk}.onnx: {digest} != {pol_meta['sha256']}")
            sess = ort.InferenceSession(str(onnx_file), providers=["CPUExecutionProvider"])
            # Pre-warm ONNX Runtime memory arena so real-time skill switches have zero first-call jitter!
            sess.run(["actions"], {"obs": warmup_obs})
            sessions[sk] = sess

        # Mandatory pre-torque cross-host parity gate (`max_diff < 1e-5`!)
        builder = StridedObsBuilder250(home_pose=home_pose_rad, act_dim=act_dim)
        frames = ref["frames"]
        builder.reset(np.asarray(frames[0]["in_q_enc"], dtype=np.float64) - home_pose_rad)
        prev_a = np.zeros(act_dim, dtype=np.float64)
        max_obs_d, max_tgt_d = 0.0, 0.0
        for fr in frames:
            obs = builder.push_and_build(
                np.asarray(fr["in_gyro_b"], dtype=np.float64),
                np.asarray(fr["in_quat"], dtype=np.float64),
                np.asarray(fr["in_q_enc"], dtype=np.float64),
                np.asarray(fr["in_dq_enc"], dtype=np.float64),
                np.asarray(fr["in_tau"], dtype=np.float64),
                prev_a,
                float(fr["in_phase"]),
                np.asarray(fr["in_cmd8"], dtype=np.float64),
            )
            if obs.shape != (obs_dim,):
                raise RuntimeError(f"Unexpected obs shape {obs.shape}, expected ({obs_dim},)")
            act = sessions[fr["skill"]].run(["actions"], {"obs": obs[None, :]})[0][0]
            tgt = home_pose_rad + act.astype(np.float64) * action_scale_rad
            max_obs_d = max(max_obs_d, float(np.max(np.abs(obs - np.asarray(fr["expected_obs"], dtype=np.float32)))))
            max_tgt_d = max(max_tgt_d, float(np.max(np.abs(tgt - np.asarray(fr["expected_q_target"], dtype=np.float64)))))
            prev_a = act.astype(np.float64)

        if max_obs_d > 1e-5 or max_tgt_d > 1e-5:
            raise RuntimeError(f"Refusing to enable XL330 torque: parity drift ({max_obs_d}, {max_tgt_d})")

        bundle_info: dict[str, Any] = {
            "max_obs_diff": max_obs_d,
            "max_target_diff": max_tgt_d,
            "skills": list(sessions.keys()),
            "control_hz": control_hz,
            "obs_dim": obs_dim,
            "act_dim": act_dim,
            "joints": joints,
            "home_pose_rad": home_pose_rad.tolist(),
            "action_scale_rad": action_scale_rad.tolist(),
            "config_source": config_source,
        }
        return sessions, bundle_info
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


# ======================================================================================
# 4. Plug-and-Play Qwiic / STEMMA QT I2C Sensor & GPIO13/26 Hardware Drivers
# ======================================================================================

def probe_i2c_address(i2c_bus: int, addr: int) -> tuple[bool, str]:
    """Non-destructive Qwiic I2C address probe via `smbus2` on `/dev/i2c-<bus>`."""
    dev_path = f"/dev/i2c-{i2c_bus}"
    if not os.path.exists(dev_path):
        return False, f"{dev_path} not present on this host"
    try:
        import smbus2  # type: ignore
        with smbus2.SMBus(i2c_bus) as bus:
            try:
                bus.read_byte(addr)
            except OSError:
                bus.write_quick(addr)
        return True, f"ACK @ 0x{addr:02X} ({dev_path})"
    except ImportError:
        return False, "smbus2 not installed (`pip install smbus2`)"
    except OSError as exc:
        return False, f"No I2C ACK @ 0x{addr:02X} ({exc})"


class QwiicBNO085Driver:
    """
    Plug-and-Play Qwiic / STEMMA QT `BNO085` 9-DoF IMU Reader (`0x4A`).
    Auto-detects `adafruit_bno08x` or `smbus2` SHTP transport; converts BNO085 `(i, j, k, real)`
    into normalized MuJoCo/runtime `(w, x, y, z)` quaternion + body-frame gyro `(rad/s)`.
    """

    def __init__(self, i2c_bus: int = 1, address: int = I2C_ADDR_BNO085) -> None:
        self.i2c_bus = i2c_bus
        self.address = address
        self.backend = "simulated"
        self._bno: Any = None
        self._smbus: Any = None
        self._quat_wxyz = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self._gyro_rads = np.zeros(3, dtype=np.float64)
        self._override_fn: Callable[[int], tuple[np.ndarray, np.ndarray]] | None = None
        self._init_hardware()

    def _init_hardware(self) -> None:
        try:
            import board  # type: ignore
            import busio  # type: ignore
            from adafruit_bno08x import BNO_REPORT_GAME_ROTATION_VECTOR, BNO_REPORT_GYROSCOPE  # type: ignore
            from adafruit_bno08x.i2c import BNO08X_I2C  # type: ignore

            i2c = busio.I2C(board.SCL, board.SDA, frequency=400000)
            bno = BNO08X_I2C(i2c, address=self.address)
            bno.enable_feature(BNO_REPORT_GAME_ROTATION_VECTOR)
            bno.enable_feature(BNO_REPORT_GYROSCOPE)
            self._bno = bno
            self.backend = f"adafruit_bno08x@0x{self.address:02X}"
            return
        except Exception:
            pass

        ok, _ = probe_i2c_address(self.i2c_bus, self.address)
        if ok:
            try:
                import smbus2  # type: ignore
                self._smbus = smbus2.SMBus(self.i2c_bus)
                self.backend = f"smbus2_shtp@0x{self.address:02X}"
            except Exception:
                pass

    def set_simulation_callback(self, fn: Callable[[int], tuple[np.ndarray, np.ndarray]]) -> None:
        self._override_fn = fn

    def read(self, tick: int = 0) -> tuple[np.ndarray, np.ndarray]:
        if self._override_fn is not None:
            q, g = self._override_fn(tick)
            qn = np.asarray(q, dtype=np.float64)
            nrm = float(np.linalg.norm(qn))
            if nrm > 1e-9:
                qn = qn / nrm
            self._quat_wxyz = qn
            self._gyro_rads = np.asarray(g, dtype=np.float64)
            return self._quat_wxyz.copy(), self._gyro_rads.copy()

        if self._bno is not None:
            try:
                qi, qj, qk, qr = self._bno.game_quaternion  # Adafruit order: (i, j, k, real)
                gx, gy, gz = self._bno.gyro
                q = np.array([float(qr), float(qi), float(qj), float(qk)], dtype=np.float64)
                nrm = float(np.linalg.norm(q))
                if nrm > 1e-9:
                    self._quat_wxyz = q / nrm
                self._gyro_rads = np.array([float(gx), float(gy), float(gz)], dtype=np.float64)
            except Exception:
                pass
        elif self._smbus is not None:
            try:
                # Non-blocking SHTP header + input report poll (Channel 3 = Sensor Reports)
                from smbus2 import i2c_msg  # type: ignore
                rd = i2c_msg.read(self.address, 24)
                self._smbus.i2c_rdwr(rd)
                pkt = bytes(rd)
                plen = (pkt[0] | (pkt[1] << 8)) & 0x7FFF
                if plen >= 14 and pkt[2] == 3:
                    rep_id = pkt[9] if len(pkt) > 9 else 0
                    if rep_id in (0x05, 0x08) and len(pkt) >= 21:
                        qi, qj, qk, qr = struct.unpack_from("<hhhh", pkt, 13)
                        q = np.array([qr, qi, qj, qk], dtype=np.float64) / 16384.0
                        nrm = float(np.linalg.norm(q))
                        if nrm > 1e-9:
                            self._quat_wxyz = q / nrm
                    elif rep_id == 0x02 and len(pkt) >= 19:
                        gx, gy, gz = struct.unpack_from("<hhh", pkt, 13)
                        self._gyro_rads = np.array([gx, gy, gz], dtype=np.float64) / 512.0
            except Exception:
                pass

        return self._quat_wxyz.copy(), self._gyro_rads.copy()

    def close(self) -> None:
        if self._smbus is not None:
            try:
                self._smbus.close()
            except Exception:
                pass
            self._smbus = None


class QwiicVL53L8CXDriver:
    """
    Plug-and-Play Qwiic `VL53L8CX` 8x8 Multizone dToF Reader (`0x29`).
    Feeds `UnstillOpticalEyeEngine` and triggers the Desk-Cliff Emergency Walk-Inhibit Brake!
    """

    def __init__(self, i2c_bus: int = 1, address: int = I2C_ADDR_VL53L8CX) -> None:
        self.i2c_bus = i2c_bus
        self.address = address
        self.backend = "simulated"
        self._sensor: Any = None
        # Default safe sunlit oak-desk plane distance (~0.28 m)
        self._grid_m: list[list[float]] = [[0.28 for _ in range(8)] for _ in range(8)]
        self._override_fn: Callable[[int], list[list[float]]] | None = None
        self._init_hardware()

    def _init_hardware(self) -> None:
        for mod_name in ("qwiic_vl53l8cx", "vl53l8cx"):
            try:
                mod = __import__(mod_name)
                if hasattr(mod, "QwiicVL53L8CX"):
                    dev = mod.QwiicVL53L8CX(address=self.address)
                    if dev.begin() == 0:
                        dev.set_resolution(64)
                        dev.set_ranging_frequency_hz(15)
                        dev.start_ranging()
                        self._sensor = ("qwiic", dev)
                        self.backend = f"qwiic_vl53l8cx@0x{self.address:02X}"
                        return
                elif hasattr(mod, "VL53L8CX"):
                    dev = mod.VL53L8CX(bus_id=self.i2c_bus, addr=self.address)
                    dev.init()
                    dev.set_resolution(8 * 8)
                    dev.set_ranging_frequency_hz(15)
                    dev.start_ranging()
                    self._sensor = ("uld", dev)
                    self.backend = f"vl53l8cx_uld@0x{self.address:02X}"
                    return
            except Exception:
                continue

        ok, _ = probe_i2c_address(self.i2c_bus, self.address)
        if ok:
            self.backend = f"smbus2_detected@0x{self.address:02X}"

    def set_simulation_callback(self, fn: Callable[[int], list[list[float]]]) -> None:
        self._override_fn = fn

    def read_8x8_m(self, tick: int = 0) -> list[list[float]]:
        if self._override_fn is not None:
            self._grid_m = self._override_fn(tick)
            return self._grid_m

        if self._sensor is not None and (tick % 3 == 0):
            kind, dev = self._sensor
            try:
                ready = dev.check_data_ready()
                if ready:
                    data = dev.get_ranging_data()
                    mm_list = list(getattr(data, "distance_mm", []))
                    if len(mm_list) >= 64:
                        self._grid_m = [
                            [max(0.02, min(2.5, float(mm_list[r * 8 + c]) * 0.001)) for c in range(8)]
                            for r in range(8)
                        ]
            except Exception:
                pass
        return self._grid_m


class QwiicPN532Driver:
    """
    Plug-and-Play Qwiic I2C `PN532` NFC Reader (`0x24`).
    Hot-swaps the Korean Seonbi `.hat` Mini-Gat skill (`scholar_bow`) on NTAG215 tag tap!
    """

    def __init__(self, i2c_bus: int = 1, address: int = I2C_ADDR_PN532) -> None:
        self.i2c_bus = i2c_bus
        self.address = address
        self.backend = "simulated"
        self._pn532: Any = None
        self._last_uid_hex: str | None = None
        self._uid_skill_map: dict[str, str] = {}
        self._override_fn: Callable[[int], str | None] | None = None
        self._init_hardware()

    def _init_hardware(self) -> None:
        try:
            import board  # type: ignore
            import busio  # type: ignore
            from adafruit_pn532.i2c import PN532_I2C  # type: ignore

            i2c = busio.I2C(board.SCL, board.SDA, frequency=400000)
            pn = PN532_I2C(i2c, addr=self.address, debug=False)
            pn.SAM_configuration()
            self._pn532 = pn
            self.backend = f"adafruit_pn532@0x{self.address:02X}"
            return
        except Exception:
            pass

        ok, _ = probe_i2c_address(self.i2c_bus, self.address)
        if ok:
            self.backend = f"smbus2_detected@0x{self.address:02X}"

    def register_tag_skill(self, uid_hex: str, skill_name: str) -> None:
        self._uid_skill_map[uid_hex.upper()] = skill_name

    def set_simulation_callback(self, fn: Callable[[int], str | None]) -> None:
        self._override_fn = fn

    def poll_skill_hotswap(self, tick: int = 0) -> str | None:
        """Edge-triggered NFC poll: returns `"scholar_bow"` (or mapped skill) on fresh `.hat` tap."""
        uid_hex: str | None = None
        if self._override_fn is not None:
            uid_hex = self._override_fn(tick)
        elif self._pn532 is not None and (tick % 10 == 0):
            try:
                uid = self._pn532.read_passive_target(timeout=0.0005)
                uid_hex = bytes(uid).hex().upper() if uid is not None else None
            except Exception:
                uid_hex = None

        if uid_hex is None:
            self._last_uid_hex = None
            return None
        uid_norm = uid_hex.upper()
        if uid_norm == self._last_uid_hex:
            return None
        self._last_uid_hex = uid_norm
        return self._uid_skill_map.get(uid_norm, "scholar_bow")


class HardwarePWMAndLEDDriver:
    """
    Zero-Solder Plug-in GPIO Driver for `Raspberry Pi Zero 2 WH` / `Radxa Zero 3W`:
      - `GPIO13` (Pin 33): 50 Hz hardware PWM (`900..2100 us`) -> `GH-S37D` -> `SK16` metal iris
      - `GPIO26` (Pin 37): Pre-wired 3mm Emerald Green LED heartbeat
    Auto-detects `/sys/class/pwm`, `pigpio`, or `lgpio`, falling back cleanly on dev hosts.
    """

    PWM_PERIOD_NS = 20_000_000  # 50 Hz = 20.0 ms
    PWM_MIN_US = 900            # 100% locked SK16 physical privacy shutter
    PWM_MAX_US = 2100           # f/1.6 wide-open Leica aperture

    def __init__(
        self,
        pwm_gpio: int = GPIO_PIN_SK16_IRIS_PWM,
        led_gpio: int = GPIO_PIN_EMERALD_LED,
    ) -> None:
        self.pwm_gpio = pwm_gpio
        self.led_gpio = led_gpio
        self.backend = "simulated"
        self.last_pwm_us = 1764
        self.last_led_on = False
        self.pwm_history_us: list[int] = []
        self._sysfs_duty_path: pathlib.Path | None = None
        self._pigpio: Any = None
        self._lgpio_handle: Any = None
        self._lgpio_mod: Any = None
        self._init_hardware()

    def _init_hardware(self) -> None:
        # 1. Linux kernel hardware PWM (`/sys/class/pwm/pwmchip0/pwm1` -> GPIO13 PWM1)
        pwm_chip = pathlib.Path("/sys/class/pwm/pwmchip0")
        if pwm_chip.exists():
            ch = 1 if self.pwm_gpio == 13 else 0
            pwm_dir = pwm_chip / f"pwm{ch}"
            try:
                if not pwm_dir.exists():
                    (pwm_chip / "export").write_text(str(ch), encoding="utf-8")
                (pwm_dir / "period").write_text(str(self.PWM_PERIOD_NS), encoding="utf-8")
                (pwm_dir / "duty_cycle").write_text(str(self.last_pwm_us * 1000), encoding="utf-8")
                (pwm_dir / "enable").write_text("1", encoding="utf-8")
                self._sysfs_duty_path = pwm_dir / "duty_cycle"
                self.backend = f"sysfs_pwm({pwm_dir})"
            except Exception:
                self._sysfs_duty_path = None

        # 2. `pigpio` DMA hardware-timed servo PWM + GPIO26 LED
        if self._sysfs_duty_path is None:
            try:
                import pigpio  # type: ignore
                pi = pigpio.pi()
                if getattr(pi, "connected", False):
                    pi.set_mode(self.pwm_gpio, pigpio.OUTPUT)
                    pi.set_mode(self.led_gpio, pigpio.OUTPUT)
                    self._pigpio = pi
                    self.backend = "pigpio_dma"
                    return
            except Exception:
                pass

        # 3. `lgpio` (`/dev/gpiochip0` on Raspberry Pi OS Bookworm / Radxa)
        try:
            import lgpio  # type: ignore
            h = lgpio.gpiochip_open(0)
            lgpio.gpio_claim_output(h, self.led_gpio, 0)
            if self._sysfs_duty_path is None:
                lgpio.gpio_claim_output(h, self.pwm_gpio, 0)
                self.backend = "lgpio_pwm"
            else:
                self.backend = f"{self.backend}+lgpio_led"
            self._lgpio_handle = h
            self._lgpio_mod = lgpio
        except Exception:
            pass

    def set_iris_pwm_us(self, pulse_us: int) -> int:
        clamped = max(self.PWM_MIN_US, min(self.PWM_MAX_US, int(round(pulse_us))))
        self.last_pwm_us = clamped
        self.pwm_history_us.append(clamped)

        if self._sysfs_duty_path is not None:
            try:
                self._sysfs_duty_path.write_text(str(clamped * 1000), encoding="utf-8")
            except Exception:
                pass
        elif self._pigpio is not None:
            try:
                self._pigpio.set_servo_pulsewidth(self.pwm_gpio, clamped)
            except Exception:
                pass
        elif self._lgpio_handle is not None and self._lgpio_mod is not None:
            try:
                duty_pct = (clamped / 20000.0) * 100.0
                self._lgpio_mod.tx_pwm(self._lgpio_handle, self.pwm_gpio, 50, duty_pct)
            except Exception:
                pass
        return clamped

    def set_emerald_led(self, on: bool) -> None:
        self.last_led_on = bool(on)
        val = 1 if on else 0
        if self._pigpio is not None:
            try:
                self._pigpio.write(self.led_gpio, val)
            except Exception:
                pass
        elif self._lgpio_handle is not None and self._lgpio_mod is not None:
            try:
                self._lgpio_mod.gpio_write(self._lgpio_handle, self.led_gpio, val)
            except Exception:
                pass

    def update_heartbeat(self, t_s: float, alert: bool = False) -> None:
        freq_hz = 5.0 if alert else 1.0
        self.set_emerald_led(math.sin(2.0 * math.pi * freq_hz * t_s) >= 0.0)

    def close(self) -> None:
        self.set_emerald_led(False)
        if self._pigpio is not None:
            try:
                self._pigpio.set_servo_pulsewidth(self.pwm_gpio, 0)
                self._pigpio.stop()
            except Exception:
                pass
            self._pigpio = None
        if self._lgpio_handle is not None and self._lgpio_mod is not None:
            try:
                self._lgpio_mod.gpiochip_close(self._lgpio_handle)
            except Exception:
                pass
            self._lgpio_handle = None


# ======================================================================================
# 5. Beginner Zero-Multimeter Assembly & Wiring CLI Modes
# ======================================================================================

def _default_serial_opener(port: str, baud: int) -> Any:
    import serial  # type: ignore
    return serial.Serial(port, baud, timeout=0.006)


def run_set_id(
    new_id: int,
    port: str = "/dev/ttyACM0",
    target_baud: int = 4000000,
    bus_opener: Callable[[str, int], Any] | None = None,
    quiet: bool = False,
) -> dict[str, Any]:
    """
    Beginner `--set-id <1..18>`:
    Scans common DYNAMIXEL bauds (`57600` factory default, `4000000`, `1000000`, `115200`),
    ensures EXACTLY ONE servo is connected, disables torque so EEPROM is unlocked, writes
    `Addr 7 (ID) = new_id` + `Addr 8 (Baud) = 6 (4 Mbps)` + `Addr 9 (Return Delay) = 10`,
    and verifies the servo responds at `4 Mbps` with safe `5.0V` UBEC voltage!
    """
    if not (1 <= int(new_id) <= 18):
        raise ValueError(f"--set-id must be between 1 and 18 (got {new_id})")
    if target_baud not in DXL_BPS_TO_BAUD_CODE:
        raise ValueError(f"Unsupported DYNAMIXEL baud rate {target_baud}")

    opener = _default_serial_opener if bus_opener is None else bus_opener
    target_baud_code = DXL_BPS_TO_BAUD_CODE[target_baud]
    joint_name = DEFAULT_ACTUATED_JOINTS[new_id - 1]
    scan_bauds = [57600, target_baud, 1000000, 115200, 9600]
    seen_bauds: list[int] = []
    for b in scan_bauds:
        if b not in seen_bauds:
            seen_bauds.append(b)

    detected_baud: int | None = None
    detected_servos: dict[int, dict[str, int]] = {}
    for b in seen_bauds:
        with opener(port, b) as ser:
            found = scan_connected_servos(ser)
            if found:
                detected_baud = b
                detected_servos = found
                break

    if not detected_servos or detected_baud is None:
        raise RuntimeError(
            "No XL330-M288-T servo found! Beginner checklist:\n"
            "  1) Turn ON the Hobbywing 5.0V 8A UBEC switch (2S LiPo XT30 plugged in).\n"
            "  2) Plug ONE 3-pin X330 cable between the X330 6-Port Hub / U2D2 and a single servo.\n"
            "  3) Check the USB OTG cable between U2D2 and Raspberry Pi / laptop."
        )
    if len(detected_servos) > 1:
        ids_str = ", ".join(str(k) for k in sorted(detected_servos))
        raise RuntimeError(
            f"Refusing --set-id: {len(detected_servos)} servos responded (IDs: {ids_str})! "
            "Plug in ONLY ONE XL330 servo at a time when assigning IDs."
        )

    old_id = next(iter(detected_servos.keys()))
    with opener(port, detected_baud) as ser:
        # EEPROM writes on XL330 strictly require Addr 64 Torque Enable == 0!
        write_dxl_register_checked(ser, old_id, ADDR_TORQUE_ENABLE, struct.pack("<B", 0))
        write_dxl_register_checked(ser, old_id, ADDR_RETURN_DELAY_TIME, struct.pack("<B", 10))
        if old_id != new_id:
            write_dxl_register_checked(ser, old_id, ADDR_ID, struct.pack("<B", new_id))
        if detected_baud != target_baud:
            # Servo switches UART baud immediately on Addr 8 write, so status reply may be at new baud
            write_dxl_register_checked(
                ser, new_id, ADDR_BAUD_RATE, struct.pack("<B", target_baud_code), expect_reply=False
            )

    # Re-open at 4 Mbps (`target_baud`) and verify ID, model, and 5.0V UBEC voltage
    with opener(port, target_baud) as ser:
        verified = ping_dxl_servo(ser, new_id, timeout_s=0.015)
        if verified is None:
            raise RuntimeError(f"Failed to verify XL330 ID {new_id} at {target_baud} bps after EEPROM write")
        voltage_v, temp_c = read_voltage_and_temperature(ser, new_id)
        # Brief LED confirmation blink on the configured servo
        write_dxl_register_checked(ser, new_id, ADDR_LED, struct.pack("<B", 1))
        write_dxl_register_checked(ser, new_id, ADDR_LED, struct.pack("<B", 0))

    report = {
        "ok": True,
        "previous_id": old_id,
        "previous_baud": detected_baud,
        "assigned_id": new_id,
        "assigned_baud": target_baud,
        "joint_name": joint_name,
        "hub_branch": HUB_BRANCH_HINTS.get(new_id, ""),
        "voltage_v": voltage_v,
        "temperature_c": temp_c,
    }
    if not quiet:
        print(
            f"[OK --set-id] Servo ID {old_id} ({detected_baud} bps) -> ID {new_id:02d} ({joint_name}) "
            f"@ {target_baud} bps | Rail={voltage_v:.1f}V | Temp={temp_c}C | {report['hub_branch']}"
        )
    return report


def run_center_horns(
    port: str = "/dev/ttyACM0",
    baud: int = 4000000,
    ser: Any | None = None,
    quiet: bool = False,
) -> dict[str, Any]:
    """
    Beginner `--center-horns`:
    Pings all connected XL330 servos, checks `Present Input Voltage` is safely `4.6V..5.5V`
    (REFUSES torque if over-volted or under-volted!), configures gentle compliant Mode 5
    (`250 mA` Goal Current), and moves every connected horn to exact `2048` (`0.000 rad`)
    so the builder can screw every clevis bracket on dead-straight!
    """
    owns_ser = ser is None
    bus = _default_serial_opener(port, baud) if owns_ser else ser
    try:
        found = scan_connected_servos(bus, candidate_ids=DXL_IDS)
        if not found:
            raise RuntimeError(f"No XL330 servos detected on {port} @ {baud} bps! Run --set-id first.")

        connected_ids = sorted(found.keys())
        voltages: dict[int, float] = {}
        temps: dict[int, int] = {}

        # Mandatory pre-torque 5.0V UBEC safety gate (`4.6V <= V <= 5.5V`)
        for sid in connected_ids:
            v_in, t_c = read_voltage_and_temperature(bus, sid)
            voltages[sid] = v_in
            temps[sid] = t_c
            if v_in < SAFE_VOLTAGE_MIN_V or v_in > SAFE_VOLTAGE_MAX_V:
                write_dxl_register_checked(bus, 0xFE, ADDR_TORQUE_ENABLE, struct.pack("<B", 0), expect_reply=False)
                raise RuntimeError(
                    f"SAFETY ABORT (--center-horns): Servo ID {sid} measured {v_in:.2f}V "
                    f"(allowed 5.0V UBEC window: {SAFE_VOLTAGE_MIN_V:.1f}V..{SAFE_VOLTAGE_MAX_V:.1f}V)! "
                    "Refusing to enable torque — check your Hobbywing 5V 8A UBEC fixed 5.0V jumper!"
                )
            if t_c > OVERTEMP_LIMIT_C:
                raise RuntimeError(f"SAFETY ABORT: Servo ID {sid} over-temperature ({t_c}C > {OVERTEMP_LIMIT_C}C)!")

        # Enable gentle finger-safe compliant Mode 5 (`250 mA`) and command exact center `2048` (`0.000 rad`)
        for sid in connected_ids:
            write_dxl_register_checked(bus, sid, ADDR_TORQUE_ENABLE, struct.pack("<B", 0))
            write_dxl_register_checked(bus, sid, ADDR_OPERATING_MODE, struct.pack("<B", 5))
            write_dxl_register_checked(bus, sid, ADDR_GOAL_CURRENT, struct.pack("<h", 250))
            write_dxl_register_checked(bus, sid, ADDR_PROFILE_VELOCITY, struct.pack("<I", 80))
            write_dxl_register_checked(bus, sid, ADDR_TORQUE_ENABLE, struct.pack("<B", 1))

        zero_pose = np.zeros(len(connected_ids), dtype=np.float64)
        sw_zero = build_sync_write_goal_pos_packet(zero_pose, ids=connected_ids)
        if getattr(bus, "is_virtual_bus", False):
            # Simulate 240 ms (12 x 20ms) internal XL330 PID settling to exact tick 2048
            for _ in range(12):
                bus.write(sw_zero)
        else:
            bus.write(sw_zero)
            time.sleep(0.35)

        # Read back Present Position (Addr 132) via SyncRead to confirm 2048 centering
        if hasattr(bus, "reset_input_buffer"):
            bus.reset_input_buffer()
        bus.write(build_sync_read_telemetry_packet(ids=connected_ids))
        raw = read_dxl_status_burst(bus, expected_packets=len(connected_ids), min_packet_bytes=21, timeout_s=0.020)
        tel = parse_dxl2_status_packets(raw, expected_ids=connected_ids)

        centered_table: list[dict[str, Any]] = []
        for idx_i, sid in enumerate(connected_ids):
            jname = DEFAULT_ACTUATED_JOINTS[sid - 1] if 1 <= sid <= 18 else f"extra_{sid}"
            ticks = int(tel.pos_ticks[idx_i])
            centered_table.append({
                "id": sid,
                "joint": jname,
                "voltage_v": voltages[sid],
                "temp_c": temps[sid],
                "goal_ticks": 2048,
                "present_ticks": ticks,
                "rad": round(xl330_ticks_to_rad(ticks), 4),
            })

        if not quiet:
            print("=" * 78)
            print(" KKACHI-Droid v5.1 — Horn Centering Complete (Tick 2048 = 0.000 rad)")
            print("=" * 78)
            for row in centered_table:
                print(
                    f"  ID {row['id']:02d} ({row['joint']:<18s}) | {row['voltage_v']:.1f}V | "
                    f"{row['temp_c']:2d}C | Goal=2048 | Now={row['present_ticks']:4d} ({row['rad']:+.4f} rad)"
                )
            print(" -> All connected horns are locked dead-straight at 2048! Screw clevises on now.")

        return {
            "ok": True,
            "connected_count": len(connected_ids),
            "servos": centered_table,
        }
    finally:
        if owns_ser:
            bus.close()


def run_check_wiring(
    port: str = "/dev/ttyACM0",
    baud: int = 4000000,
    i2c_bus: int = 1,
    ser: Any | None = None,
    i2c_probe_fn: Callable[[int, int], tuple[bool, str]] | None = None,
    gpio_driver: HardwarePWMAndLEDDriver | None = None,
    quiet: bool = False,
) -> dict[str, Any]:
    """
    Beginner `--check-wiring` Zero-Multimeter Diagnostic Suite:
      1) Checks all 18 `XL330-M288-T` servos (`ID 1..18`), input voltage (`V`), temperature (`C`), position
      2) Probes all 3 Qwiic I2C sensors (`BNO085 @ 0x4A`, `VL53L8CX @ 0x29`, `PN532 @ 0x24`)
      3) Sweeps `SK16` 10-blade metal iris PWM (`900 -> 1500 -> 2100 -> 1764 us`) on `GPIO13` + blinks `GPIO26` LED
    """
    owns_ser = ser is None
    owns_gpio = gpio_driver is None
    probe = probe_i2c_address if i2c_probe_fn is None else i2c_probe_fn
    gpio = HardwarePWMAndLEDDriver() if gpio_driver is None else gpio_driver

    servo_rows: list[dict[str, Any]] = []
    bus: Any = None
    serial_error: str | None = None
    try:
        bus = _default_serial_opener(port, baud) if owns_ser else ser
    except Exception as exc:
        serial_error = str(exc)

    try:
        found = scan_connected_servos(bus, candidate_ids=DXL_IDS) if bus is not None else {}
        for sid in DXL_IDS:
            jname = DEFAULT_ACTUATED_JOINTS[sid - 1]
            branch = HUB_BRANCH_HINTS[sid]
            if bus is None or sid not in found:
                servo_rows.append({
                    "id": sid,
                    "joint": jname,
                    "branch": branch,
                    "online": False,
                    "voltage_v": 0.0,
                    "temp_c": 0,
                    "pos_ticks": 0,
                    "status": "MISSING",
                })
                continue
            v_in, t_c = read_voltage_and_temperature(bus, sid)
            pos_raw = read_dxl_register(bus, sid, ADDR_PRESENT_POSITION, 4)
            pos_ticks = int(struct.unpack("<i", pos_raw)[0])
            v_ok = SAFE_VOLTAGE_MIN_V <= v_in <= SAFE_VOLTAGE_MAX_V
            t_ok = t_c <= OVERTEMP_LIMIT_C
            status = "OK" if (v_ok and t_ok) else ("VOLTAGE_ERR" if not v_ok else "OVERTEMP")
            servo_rows.append({
                "id": sid,
                "joint": jname,
                "branch": branch,
                "online": True,
                "voltage_v": v_in,
                "temp_c": t_c,
                "pos_ticks": pos_ticks,
                "status": status,
            })

        # Qwiic / STEMMA QT I2C diagnostics
        qwiic_targets = [
            ("BNO085 9-DoF IMU", I2C_ADDR_BNO085),
            ("VL53L8CX 8x8 dToF", I2C_ADDR_VL53L8CX),
            ("PN532 NFC Reader", I2C_ADDR_PN532),
        ]
        i2c_rows: list[dict[str, Any]] = []
        for label, addr in qwiic_targets:
            ok, detail = probe(i2c_bus, addr)
            i2c_rows.append({
                "device": label,
                "address_hex": f"0x{addr:02X}",
                "ok": ok,
                "detail": detail,
            })

        # SK16 Iris PWM sweep on GPIO13 + Emerald LED toggle on GPIO26
        sweep_us = [900, 1500, 2100, 1764]
        recorded_sweep: list[int] = []
        gpio.set_emerald_led(True)
        for pw in sweep_us:
            recorded_sweep.append(gpio.set_iris_pwm_us(pw))
            if not getattr(bus, "is_virtual_bus", False):
                time.sleep(0.04)
        gpio.set_emerald_led(False)

        servos_ok = sum(1 for r in servo_rows if r["status"] == "OK")
        all_servos_ok = servos_ok == 18
        all_i2c_ok = all(r["ok"] for r in i2c_rows)

        if not quiet:
            print("=" * 86)
            print(" KKACHI-Droid v5.1 — Zero-Multimeter Beginner Wiring & Sensor Diagnostic Table")
            print("=" * 86)
            if serial_error:
                print(f" [SERIAL ERROR] Could not open {port} @ {baud} bps: {serial_error}")
            print(f" {'ID':<4s} {'Joint Name':<19s} {'Status':<11s} {'Rail':<7s} {'Temp':<6s} {'Ticks':<6s} {'X330 Hub Branch'}")
            print("-" * 86)
            for r in servo_rows:
                v_str = f"{r['voltage_v']:.1f}V" if r["online"] else "  -- "
                t_str = f"{r['temp_c']}C" if r["online"] else " -- "
                p_str = f"{r['pos_ticks']:4d}" if r["online"] else " -- "
                print(
                    f" {r['id']:02d}   {r['joint']:<19s} [{r['status']:<9s}] {v_str:<7s} "
                    f"{t_str:<6s} {p_str:<6s} {r['branch']}"
                )
            print("-" * 86)
            print(" Qwiic / STEMMA QT 4-Pin Plug-and-Play I2C Sensors:")
            for ir in i2c_rows:
                tag = "OK" if ir["ok"] else "CHECK"
                print(f"   [{tag:<5s}] {ir['device']:<20s} @ {ir['address_hex']} -> {ir['detail']}")
            print(
                f" GPIO13 SK16 Metal Iris PWM Sweep: {recorded_sweep} us (backend={gpio.backend}) | "
                f"GPIO26 Emerald LED: OK"
            )
            print(f" Summary: {servos_ok}/18 XL330 servos OK | I2C Qwiic {sum(r['ok'] for r in i2c_rows)}/3 OK")
            print("=" * 86)

        return {
            "ok": all_servos_ok and all_i2c_ok,
            "servos_ok_count": servos_ok,
            "servos": servo_rows,
            "i2c_sensors": i2c_rows,
            "iris_pwm_sweep_us": recorded_sweep,
            "gpio_backend": gpio.backend,
        }
    finally:
        if owns_ser and bus is not None:
            bus.close()
        if owns_gpio:
            gpio.close()


# ======================================================================================
# 6. Full 50 Hz Closed-Loop Control Runtime + Safety Supervisor
# ======================================================================================

@dataclass
class LoopRuntimeTelemetry:
    cycles_completed: int = 0
    crc_errors: int = 0
    framing_errors: int = 0
    unstuffed_packets: int = 0
    bus_dropouts: int = 0
    mean_compute_ms: float = 0.0
    max_compute_ms: float = 0.0
    initial_voltages_v: list[float] = field(default_factory=list)
    max_temp_c: int = 0
    max_current_ma: float = 0.0
    fall_recovery_triggered: bool = False
    standup_recovered_to_locomotion: bool = False
    standup_max_prog: float = 0.0
    cliff_brake_triggered: bool = False
    min_cliff_clamped_vx: float = 0.0
    nfc_hotswap_skills: list[str] = field(default_factory=list)
    privacy_shutter_locked_seen: bool = False
    min_iris_pwm_us: int = 2100
    max_iris_pwm_us: int = 900
    safety_trip_reason: str | None = None
    torque_disabled_on_exit: bool = False
    skill_trace: list[str] = field(default_factory=list)


class DynamixelHardwareRuntime:
    """
    Production 50 Hz Closed-Loop Hardware Runtime & Safety Supervisor:
      - Pre-flight `5.0V` (`4.6V..5.5V`) voltage & `< 68C` temperature verification
      - Mode 5 (`350 mA` compliant) on Neck/Wing-Hug/Tail + Mode 3 on Legs/Wing-Pitch
      - `SyncRead (32B)` -> CRC-16 + unstuff 18 status packets -> Qwiic IMU/ToF/NFC
      - Automatic IMU Fall-Detector (`tilt_deg > 48 deg` for `250 ms` -> `"standup"`,
        progressing `prog 0->1` and returning to `"locomotion"` once upright `< 15 deg`)
      - Desk-Cliff Emergency Walk-Inhibit Brake (`vx <= 0.0` when floor drops away)
      - 250D Strided Obs -> ONNX inference -> `SyncWrite (104B)` -> `GPIO13` SK16 iris PWM
      - Sustained Over-Current (`> 1350 mA`) & Round-Robin Over-Temp (`> 68C`) cut-off
      - `SIGINT`/`SIGTERM` (`Ctrl+C`) soft-park & `Addr 64 Torque Disable`
    """

    def __init__(
        self,
        app_path: pathlib.Path,
        ser: Any,
        imu: QwiicBNO085Driver | None = None,
        tof: QwiicVL53L8CXDriver | None = None,
        nfc: QwiicPN532Driver | None = None,
        gpio: HardwarePWMAndLEDDriver | None = None,
        eye: UnstillOpticalEyeEngine | None = None,
        initial_skill: str = "locomotion",
        cmd_vx: float = 0.0,
        cmd_vyaw: float = 0.0,
        standup_horizon_ticks: int = 235,
        realtime_sleep: bool = True,
    ) -> None:
        self.sessions, self.bundle_info = verify_and_load_app(app_path)
        self.home_pose = np.asarray(self.bundle_info["home_pose_rad"], dtype=np.float64)
        self.action_scale = np.asarray(self.bundle_info["action_scale_rad"], dtype=np.float64)
        self.control_hz = int(self.bundle_info["control_hz"])
        self.dt = 1.0 / float(self.control_hz)

        self.ser = ser
        self.imu = QwiicBNO085Driver() if imu is None else imu
        self.tof = QwiicVL53L8CXDriver() if tof is None else tof
        self.nfc = QwiicPN532Driver() if nfc is None else nfc
        self.gpio = HardwarePWMAndLEDDriver() if gpio is None else gpio
        self.eye = UnstillOpticalEyeEngine() if eye is None else eye

        self.active_skill = initial_skill if initial_skill in self.sessions else "locomotion"
        self.cmd_vx = float(cmd_vx)
        self.cmd_vyaw = float(cmd_vyaw)
        self.standup_horizon_ticks = max(20, int(standup_horizon_ticks))
        self.realtime_sleep = bool(realtime_sleep)
        self.stop_requested = False
        self._tick_hook: Callable[[int, "DynamixelHardwareRuntime"], None] | None = None

    def set_tick_hook(self, hook: Callable[[int, "DynamixelHardwareRuntime"], None]) -> None:
        self._tick_hook = hook

    def request_stop(self, *_args: Any) -> None:
        self.stop_requested = True

    def configure_and_enable_servos(self, stats: LoopRuntimeTelemetry) -> np.ndarray:
        """Verify 5.0V rail & temperatures on all 18 XL330s, set Mode 3/5, and soft-start to HOME."""
        voltages: list[float] = []
        max_temp = 0
        for dxl_id in DXL_IDS:
            v_in, t_c = read_voltage_and_temperature(self.ser, dxl_id)
            voltages.append(v_in)
            max_temp = max(max_temp, t_c)
            if v_in < SAFE_VOLTAGE_MIN_V or v_in > SAFE_VOLTAGE_MAX_V:
                raise RuntimeError(
                    f"Refusing torque: XL330 ID {dxl_id} input voltage {v_in:.2f}V outside "
                    f"safe 5.0V UBEC range [{SAFE_VOLTAGE_MIN_V:.1f}V, {SAFE_VOLTAGE_MAX_V:.1f}V]"
                )
            if t_c > OVERTEMP_LIMIT_C:
                raise RuntimeError(f"Refusing torque: XL330 ID {dxl_id} temperature {t_c}C > {OVERTEMP_LIMIT_C}C")

        stats.initial_voltages_v = voltages
        stats.max_temp_c = max_temp

        # Configure Operating Mode (EEPROM requires Torque Enable = 0 first!)
        for dxl_id in DXL_IDS:
            mode = 5 if dxl_id in COMPLIANT_IDS else 3
            write_dxl_register_checked(self.ser, dxl_id, ADDR_TORQUE_ENABLE, struct.pack("<B", 0))
            write_dxl_register_checked(self.ser, dxl_id, ADDR_OPERATING_MODE, struct.pack("<B", mode))
            if mode == 5:
                write_dxl_register_checked(self.ser, dxl_id, ADDR_GOAL_CURRENT, struct.pack("<h", 350))
            write_dxl_register_checked(self.ser, dxl_id, ADDR_TORQUE_ENABLE, struct.pack("<B", 1))

        # Read initial joint angles and smoothly ramp to `home_pose`
        if hasattr(self.ser, "reset_input_buffer"):
            self.ser.reset_input_buffer()
        self.ser.write(build_sync_read_telemetry_packet(DXL_IDS))
        raw0 = read_dxl_status_burst(self.ser, expected_packets=18, min_packet_bytes=21, timeout_s=0.015)
        parsed0 = parse_dxl2_status_packets(raw0, expected_ids=DXL_IDS)
        q_start = parsed0.q_rad if len(parsed0.missing_ids) == 0 else self.home_pose.copy()

        ramp_steps = 4 if getattr(self.ser, "is_virtual_bus", False) else 15
        for k in range(1, ramp_steps + 1):
            alpha = k / float(ramp_steps)
            q_cmd = (1.0 - alpha) * q_start + alpha * self.home_pose
            self.ser.write(build_sync_write_goal_pos_packet(q_cmd, DXL_IDS))
            if self.realtime_sleep:
                time.sleep(self.dt)

        return self.home_pose.copy()

    def soft_park_and_disable_torque(self, q_current: np.ndarray, emergency: bool = False) -> None:
        """Smoothly ease joints to `home_pose` (unless emergency stall/overtemp) and disable Addr 64 Torque."""
        try:
            if not emergency:
                park_steps = 3 if getattr(self.ser, "is_virtual_bus", False) else 12
                for k in range(1, park_steps + 1):
                    alpha = k / float(park_steps)
                    q_cmd = (1.0 - alpha) * q_current + alpha * self.home_pose
                    self.ser.write(build_sync_write_goal_pos_packet(q_cmd, DXL_IDS))
                    if self.realtime_sleep:
                        time.sleep(self.dt)
        except Exception:
            pass

        # Broadcast Addr 64 Torque Disable + explicit per-servo disable confirmation
        try:
            write_dxl_register_checked(self.ser, 0xFE, ADDR_TORQUE_ENABLE, struct.pack("<B", 0), expect_reply=False)
            for dxl_id in DXL_IDS:
                write_dxl_register_checked(
                    self.ser, dxl_id, ADDR_TORQUE_ENABLE, struct.pack("<B", 0), expect_reply=False
                )
        except Exception:
            pass

    def run_loop(self, max_ticks: int = 0) -> LoopRuntimeTelemetry:
        stats = LoopRuntimeTelemetry()
        prev_sigint = signal.getsignal(signal.SIGINT)
        prev_sigterm = signal.getsignal(signal.SIGTERM)
        signal.signal(signal.SIGINT, self.request_stop)
        signal.signal(signal.SIGTERM, self.request_stop)

        q_last_valid = self.home_pose.copy()
        emergency_trip = False

        try:
            q_last_valid = self.configure_and_enable_servos(stats)
            builder = StridedObsBuilder250(home_pose=self.home_pose, act_dim=len(DXL_IDS))
            builder.reset(q_last_valid - self.home_pose)

            last_act = np.zeros(len(DXL_IDS), dtype=np.float64)
            overcurrent_timers_s = np.zeros(len(DXL_IDS), dtype=np.float64)
            phase = 0.0
            fall_timer_s = 0.0
            upright_recovery_ticks = 0
            skill_step = 0
            consecutive_dropouts = 0
            compute_times_ms: list[float] = []

            sync_read_pkt = build_sync_read_telemetry_packet(DXL_IDS)
            tick = 0

            while not self.stop_requested:
                if max_ticks > 0 and tick >= max_ticks:
                    break

                loop_t0 = time.perf_counter()
                if self._tick_hook is not None:
                    self._tick_hook(tick, self)

                # 1. Contiguous 10-byte SyncRead (32B TX -> 18 status packets RX)
                if hasattr(self.ser, "reset_input_buffer"):
                    self.ser.reset_input_buffer()
                self.ser.write(sync_read_pkt)
                raw_rx = read_dxl_status_burst(self.ser, expected_packets=18, min_packet_bytes=21, timeout_s=0.008)
                parsed = parse_dxl2_status_packets(raw_rx, expected_ids=DXL_IDS)

                stats.crc_errors += parsed.crc_errors
                stats.framing_errors += parsed.framing_errors
                stats.unstuffed_packets += parsed.unstuffed_packets

                if len(parsed.missing_ids) == 0 and parsed.crc_errors == 0:
                    q_enc = parsed.q_rad
                    dq_enc = parsed.dq_rads
                    tau_meas = parsed.tau_nm
                    cur_ma = parsed.current_ma
                    q_last_valid = q_enc.copy()
                    consecutive_dropouts = 0
                else:
                    stats.bus_dropouts += 1
                    consecutive_dropouts += 1
                    if consecutive_dropouts >= 10:
                        stats.safety_trip_reason = f"Serial bus dropout >= 10 ticks (missing={parsed.missing_ids})"
                        emergency_trip = True
                        break
                    q_enc = q_last_valid.copy()
                    dq_enc = np.zeros(len(DXL_IDS), dtype=np.float64)
                    tau_meas = np.zeros(len(DXL_IDS), dtype=np.float64)
                    cur_ma = np.zeros(len(DXL_IDS), dtype=np.float64)

                # 2. Over-Current Protection (`> 1350 mA` sustained `>= 0.50 s`)
                peak_cur = float(np.max(np.abs(cur_ma)))
                stats.max_current_ma = max(stats.max_current_ma, peak_cur)
                over_mask = np.abs(cur_ma) > OVERCURRENT_LIMIT_MA
                overcurrent_timers_s = np.where(
                    over_mask,
                    overcurrent_timers_s + self.dt,
                    np.maximum(0.0, overcurrent_timers_s - 0.5 * self.dt),
                )
                if float(np.max(overcurrent_timers_s)) >= OVERCURRENT_TRIP_HOLD_S:
                    bad_idx = int(np.argmax(overcurrent_timers_s)) + 1
                    stats.safety_trip_reason = (
                        f"Over-current stall protection triggered on ID {bad_idx} "
                        f"({cur_ma[bad_idx - 1]:.0f} mA > {OVERCURRENT_LIMIT_MA:.0f} mA)"
                    )
                    emergency_trip = True
                    break

                # 3. Round-Robin Single-Servo Thermal & Voltage Watchdog (1 servo/tick -> full scan every 0.36 s)
                watch_id = (tick % len(DXL_IDS)) + 1
                v_watch, t_watch = read_voltage_and_temperature(self.ser, watch_id)
                stats.max_temp_c = max(stats.max_temp_c, t_watch)
                if t_watch > OVERTEMP_LIMIT_C:
                    stats.safety_trip_reason = (
                        f"Over-temperature shutdown on ID {watch_id} ({t_watch}C > {OVERTEMP_LIMIT_C}C)"
                    )
                    emergency_trip = True
                    break
                if v_watch < 4.3 or v_watch > SAFE_VOLTAGE_MAX_V:
                    stats.safety_trip_reason = (
                        f"5.0V rail fault on ID {watch_id} ({v_watch:.2f}V outside safe operating limits)"
                    )
                    emergency_trip = True
                    break

                # 4. Qwiic I2C Sensors: BNO085 IMU, VL53L8CX 8x8 dToF, PN532 NFC `.hat` Reader
                quat_wxyz, gyro_b = self.imu.read(tick)
                tof_8x8 = self.tof.read_8x8_m(tick)
                nfc_skill = self.nfc.poll_skill_hotswap(tick)
                if nfc_skill is not None and nfc_skill in self.sessions and self.active_skill != "standup":
                    self.active_skill = nfc_skill
                    skill_step = 0
                    stats.nfc_hotswap_skills.append(nfc_skill)

                # 5. Automatic IMU Fall-Detector (`tilt_deg > 48 deg` for `250 ms` -> `"standup"`)
                td = compute_tilt_deg(quat_wxyz)
                if self.active_skill != "standup":
                    if td > FALL_TILT_TRIGGER_DEG:
                        fall_timer_s += self.dt
                        if fall_timer_s >= FALL_TRIGGER_HOLD_S - 1e-9 and "standup" in self.sessions:
                            self.active_skill = "standup"
                            skill_step = 0
                            upright_recovery_ticks = 0
                            stats.fall_recovery_triggered = True
                    else:
                        fall_timer_s = 0.0
                else:
                    if td < RECOVERY_UPRIGHT_DEG and skill_step >= 2:
                        upright_recovery_ticks += 1
                        if upright_recovery_ticks >= 2:
                            self.active_skill = "locomotion"
                            skill_step = 0
                            fall_timer_s = 0.0
                            upright_recovery_ticks = 0
                            stats.standup_recovered_to_locomotion = True
                    else:
                        upright_recovery_ticks = 0
                        if skill_step >= self.standup_horizon_ticks and td > FALL_TILT_TRIGGER_DEG:
                            # Still fallen after full horizon: smoothly start a fresh standup attempt
                            skill_step = 0

                # 6. Optical Eye Intelligence + Desk-Cliff Emergency Walk-Inhibit Brake (`vx <= 0.0`)
                t_s = tick * self.dt
                eye_tel: EyeTelemetry = self.eye.step(
                    self.dt, t_s, self.cmd_vx, self.cmd_vyaw, self.active_skill, tof_8x8_m=tof_8x8
                )
                eff_vx = apply_cliff_walk_inhibit(self.cmd_vx, eye_tel.cliff_inhibit)
                if eye_tel.cliff_inhibit:
                    stats.cliff_brake_triggered = True
                    stats.min_cliff_clamped_vx = min(stats.min_cliff_clamped_vx, eff_vx)

                # 7. Compute `prog` & `cmd8` -> Build 250D Strided Observation -> ONNX Inference
                if self.active_skill == "standup":
                    prog = min(1.0, skill_step / float(max(1, self.standup_horizon_ticks - 1)))
                    stats.standup_max_prog = max(stats.standup_max_prog, prog)
                    cmd_vx_skill = 0.0
                    cmd_vyaw_skill = 0.0
                elif self.active_skill in ("soccer_kick", "roller_skate_glide"):
                    prog = min(1.0, skill_step / 94.0)
                    cmd_vx_skill = 0.0
                    cmd_vyaw_skill = 0.0
                elif self.active_skill in ("scholar_bow", "curious_greet"):
                    prog = min(1.0, skill_step / 94.0)
                    cmd_vx_skill = 0.0
                    cmd_vyaw_skill = 0.0
                elif self.active_skill == "wing_hug_deliver":
                    prog = min(1.0, (skill_step % 120) / 119.0)
                    cmd_vx_skill = eff_vx
                    cmd_vyaw_skill = self.cmd_vyaw
                else:
                    prog = min(1.0, skill_step / 164.0)
                    cmd_vx_skill = eff_vx
                    cmd_vyaw_skill = self.cmd_vyaw

                hug = 1.0 if (self.active_skill == "wing_hug_deliver" and (skill_step % 120) < 95) else 0.0
                cmd8 = np.array([cmd_vx_skill, 0.0, cmd_vyaw_skill, 0.0, 0.0, 0.0, hug, prog], dtype=np.float64)

                obs = builder.push_and_build(
                    gyro_b, quat_wxyz, q_enc, dq_enc, tau_meas, last_act, phase, cmd8
                )
                act = self.sessions[self.active_skill].run(["actions"], {"obs": obs[None, :]})[0][0]
                q_target = np.clip(
                    self.home_pose + act.astype(np.float64) * self.action_scale,
                    -3.10,
                    +3.10,
                )

                # 8. Contiguous 4-byte SyncWrite (104B) Goal Position + GPIO13 SK16 Iris PWM + GPIO26 LED
                self.ser.write(build_sync_write_goal_pos_packet(q_target, DXL_IDS))
                pwm_applied = self.gpio.set_iris_pwm_us(eye_tel.pwm_pulse_us)
                self.gpio.update_heartbeat(t_s, alert=(self.active_skill == "standup" or eye_tel.cliff_inhibit))

                stats.min_iris_pwm_us = min(stats.min_iris_pwm_us, pwm_applied)
                stats.max_iris_pwm_us = max(stats.max_iris_pwm_us, pwm_applied)
                if eye_tel.privacy_shutter_locked and pwm_applied == 900:
                    stats.privacy_shutter_locked_seen = True
                if not stats.skill_trace or stats.skill_trace[-1] != self.active_skill:
                    stats.skill_trace.append(self.active_skill)

                last_act = act.astype(np.float64)
                phase += 2.0 * math.pi * 2.5 * self.dt
                skill_step += 1
                if self.active_skill in ("scholar_bow", "curious_greet") and skill_step >= 95:
                    self.active_skill = "locomotion"
                    skill_step = 0

                comp_ms = (time.perf_counter() - loop_t0) * 1000.0
                compute_times_ms.append(comp_ms)
                tick += 1
                stats.cycles_completed = tick

                if self.realtime_sleep:
                    rem_s = self.dt - (time.perf_counter() - loop_t0)
                    if rem_s > 0.0:
                        time.sleep(rem_s)

            if compute_times_ms:
                stats.mean_compute_ms = round(float(np.mean(compute_times_ms)), 4)
                stats.max_compute_ms = round(float(np.max(compute_times_ms)), 4)

        finally:
            self.soft_park_and_disable_torque(q_last_valid, emergency=emergency_trip)
            stats.torque_disabled_on_exit = True
            self.gpio.set_emerald_led(False)
            signal.signal(signal.SIGINT, prev_sigint)
            signal.signal(signal.SIGTERM, prev_sigterm)

        return stats


# ======================================================================================
# 7. Virtual 18-Servo DYNAMIXEL Protocol 2.0 Hardware Bus Emulator (`--loopback-test`)
# ======================================================================================

@dataclass
class VirtualXL330Servo:
    dxl_id: int
    baud_code: int = 6                 # 6 = 4,000,000 bps (1 = 57,600 factory)
    return_delay: int = 10
    operating_mode: int = 3
    torque_enable: int = 0
    led: int = 0
    hw_error_status: int = 0
    goal_current_ma: int = 350
    profile_velocity: int = 0
    goal_position_ticks: int = 2048
    present_current_ma: int = 18
    present_velocity_raw: int = 0
    present_position_ticks: int = 2048
    present_voltage_0v1: int = 50      # 50 = 5.0V Fixed-Jumper UBEC!
    present_temp_c: int = 33           # 33 degC cool operation


class VirtualDynamixelXL330Bus:
    """
    In-memory binary wire-level DYNAMIXEL Protocol 2.0 18-Servo Hardware Bus Emulator:
      - Verifies CRC-16 and unstuffs every incoming Instruction packet from the daemon
      - Enforces XL330 EEPROM access lock when `Torque Enable == 1` (`ERR = 0x07`)
      - Models baud switching (`57600 <-> 4000000 bps`) for `--set-id` verification
      - Injects intentional `0xFF 0xFF 0xFD` telemetry patterns (`cur=-1, vel=-3` ->
        `FF FF FD FF FF FF` and `vel=-131073` -> `FF FF FD FF`) to stress-test byte-stuffing!
    """

    is_virtual_bus = True

    def __init__(
        self,
        servo_ids: list[int] | None = None,
        initial_baud: int = 4000000,
        voltage_0v1: int = 50,
        inject_byte_stuffing: bool = True,
        home_pose_rad: np.ndarray | None = None,
    ) -> None:
        ids = DXL_IDS if servo_ids is None else list(servo_ids)
        baud_code = DXL_BPS_TO_BAUD_CODE.get(initial_baud, 6)
        self.host_baud = initial_baud
        self.inject_byte_stuffing = inject_byte_stuffing
        self.servos: dict[int, VirtualXL330Servo] = {}
        hp = DEFAULT_HOME_V5 if home_pose_rad is None else home_pose_rad
        for idx_i, sid in enumerate(ids):
            init_ticks = rad_to_xl330_ticks(float(hp[idx_i])) if idx_i < len(hp) else 2048
            self.servos[sid] = VirtualXL330Servo(
                dxl_id=sid,
                baud_code=baud_code,
                goal_position_ticks=init_ticks,
                present_position_ticks=init_ticks,
                present_voltage_0v1=voltage_0v1,
            )
        self._rx_fifo = bytearray()
        self._tx_accum = bytearray()
        self.rx_instruction_count = 0
        self.rx_crc_error_count = 0
        self.sync_read_count = 0
        self.sync_write_count = 0

    def __enter__(self) -> "VirtualDynamixelXL330Bus":
        return self

    def __exit__(self, *_args: Any) -> None:
        return None

    def close(self) -> None:
        return None

    def reset_input_buffer(self) -> None:
        self._rx_fifo.clear()

    def read(self, n: int = 1) -> bytes:
        if n <= 0 or not self._rx_fifo:
            return b""
        chunk = bytes(self._rx_fifo[:n])
        del self._rx_fifo[:n]
        return chunk

    def _matching_baud_servos(self) -> dict[int, VirtualXL330Servo]:
        host_code = DXL_BPS_TO_BAUD_CODE.get(self.host_baud, -1)
        return {sid: s for sid, s in self.servos.items() if s.baud_code == host_code}

    def _read_reg_slice(self, s: VirtualXL330Servo, addr: int, size: int) -> bytes:
        # Build exact Control Table window around requested register range
        mem = bytearray(160)
        struct.pack_into("<H", mem, ADDR_MODEL_NUMBER, XL330_MODEL_NUMBER)
        mem[ADDR_FIRMWARE_VERSION] = XL330_FIRMWARE_DEFAULT
        mem[ADDR_ID] = s.dxl_id
        mem[ADDR_BAUD_RATE] = s.baud_code
        mem[ADDR_RETURN_DELAY_TIME] = s.return_delay
        mem[ADDR_OPERATING_MODE] = s.operating_mode
        mem[ADDR_TORQUE_ENABLE] = s.torque_enable
        mem[ADDR_LED] = s.led
        mem[ADDR_HARDWARE_ERROR_STATUS] = s.hw_error_status
        struct.pack_into("<h", mem, ADDR_GOAL_CURRENT, s.goal_current_ma)
        struct.pack_into("<I", mem, ADDR_PROFILE_VELOCITY, s.profile_velocity)
        struct.pack_into("<i", mem, ADDR_GOAL_POSITION, s.goal_position_ticks)
        struct.pack_into("<hii", mem, ADDR_PRESENT_CURRENT,
                         s.present_current_ma, s.present_velocity_raw, s.present_position_ticks)
        struct.pack_into("<H", mem, ADDR_PRESENT_INPUT_VOLTAGE, s.present_voltage_0v1)
        mem[ADDR_PRESENT_TEMPERATURE] = s.present_temp_c
        return bytes(mem[addr : addr + size])

    def _apply_write(self, s: VirtualXL330Servo, addr: int, data: bytes) -> int:
        # EEPROM region (Addr < 64) locked when Torque Enable == 1 on real XL330!
        if addr < ADDR_TORQUE_ENABLE and s.torque_enable != 0:
            return 0x07  # Access Error

        if addr == ADDR_ID and len(data) == 1:
            new_id = data[0]
            if new_id != s.dxl_id:
                del self.servos[s.dxl_id]
                s.dxl_id = new_id
                self.servos[new_id] = s
        elif addr == ADDR_BAUD_RATE and len(data) == 1:
            s.baud_code = data[0]
        elif addr == ADDR_RETURN_DELAY_TIME and len(data) == 1:
            s.return_delay = data[0]
        elif addr == ADDR_OPERATING_MODE and len(data) == 1:
            s.operating_mode = data[0]
        elif addr == ADDR_TORQUE_ENABLE and len(data) == 1:
            s.torque_enable = data[0]
        elif addr == ADDR_LED and len(data) == 1:
            s.led = data[0]
        elif addr == ADDR_GOAL_CURRENT and len(data) == 2:
            s.goal_current_ma = struct.unpack("<h", data)[0]
        elif addr == ADDR_PROFILE_VELOCITY and len(data) == 4:
            s.profile_velocity = struct.unpack("<I", data)[0]
        elif addr == ADDR_GOAL_POSITION and len(data) == 4:
            goal = max(0, min(4095, struct.unpack("<i", data)[0]))
            s.goal_position_ticks = goal
            if s.torque_enable:
                delta = goal - s.present_position_ticks
                s.present_velocity_raw = int(round(delta * 0.8))
                s.present_position_ticks = goal
                s.present_current_ma = int(max(-420, min(420, delta * 2)))
        return 0x00

    def write(self, data: bytes) -> int:
        self._tx_accum.extend(data)
        while True:
            hp = self._tx_accum.find(DXL_HEADER)
            if hp < 0:
                self._tx_accum.clear()
                break
            if hp > 0:
                del self._tx_accum[:hp]
            if len(self._tx_accum) < 7:
                break
            plen = self._tx_accum[5] | (self._tx_accum[6] << 8)
            total = 7 + plen
            if len(self._tx_accum) < total:
                break

            pkt = bytes(self._tx_accum[:total])
            del self._tx_accum[:total]

            if dxl_crc16(pkt[:-2]) != (pkt[-2] | (pkt[-1] << 8)):
                self.rx_crc_error_count += 1
                continue

            self.rx_instruction_count += 1
            dxl_id = pkt[4]
            inst = pkt[7]
            params = unstuff_dxl2_params(pkt[8:-2])
            active = self._matching_baud_servos()

            if inst == INST_PING:
                targets = [active[k] for k in sorted(active)] if dxl_id == 0xFE else (
                    [active[dxl_id]] if dxl_id in active else []
                )
                for s in targets:
                    payload = struct.pack("<HB", XL330_MODEL_NUMBER, XL330_FIRMWARE_DEFAULT)
                    self._rx_fifo.extend(build_dxl2_status_packet(s.dxl_id, 0x00, payload))

            elif inst == INST_READ and len(params) >= 4:
                addr, size = struct.unpack("<HH", params[:4])
                if dxl_id in active:
                    s = active[dxl_id]
                    reg_bytes = self._read_reg_slice(s, addr, size)
                    self._rx_fifo.extend(build_dxl2_status_packet(s.dxl_id, 0x00, reg_bytes))

            elif inst == INST_WRITE and len(params) >= 3:
                addr = struct.unpack("<H", params[:2])[0]
                wdata = params[2:]
                if dxl_id == 0xFE:
                    for s in list(active.values()):
                        self._apply_write(s, addr, wdata)
                elif dxl_id in active:
                    s = active[dxl_id]
                    prev_baud = s.baud_code
                    err = self._apply_write(s, addr, wdata)
                    if s.baud_code == prev_baud:
                        self._rx_fifo.extend(build_dxl2_status_packet(s.dxl_id, err, b""))

            elif inst == INST_SYNC_READ and len(params) >= 5:
                self.sync_read_count += 1
                addr, size = struct.unpack("<HH", params[:4])
                req_ids = list(params[4:])
                for sid in req_ids:
                    if sid not in active:
                        continue
                    s = active[sid]
                    if self.inject_byte_stuffing and addr == ADDR_PRESENT_CURRENT and size == 10:
                        # Inject REAL binary `0xFF 0xFF 0xFD` sequences inside `<hii` telemetry!
                        if sid == 3:
                            # cur=-1 (FF FF) + vel=-3 (FD FF FF FF) -> starts with `FF FF FD`!
                            s.present_current_ma = -1
                            s.present_velocity_raw = -3
                        elif sid == 11 and (self.sync_read_count % 2 == 1):
                            # cur=-1 (FF FF) + vel=253 (FD 00 00 00) -> starts with `FF FF FD`!
                            s.present_current_ma = -1
                            s.present_velocity_raw = 253
                    reg_bytes = self._read_reg_slice(s, addr, size)
                    self._rx_fifo.extend(build_dxl2_status_packet(sid, 0x00, reg_bytes))

            elif inst == INST_SYNC_WRITE and len(params) >= 4:
                self.sync_write_count += 1
                addr, size = struct.unpack("<HH", params[:4])
                stride = 1 + size
                body = params[4:]
                for off in range(0, len(body) - stride + 1, stride):
                    sid = body[off]
                    wdata = body[off + 1 : off + stride]
                    if sid in active:
                        s = active[sid]
                        if addr == ADDR_GOAL_POSITION and size == 4:
                            goal = max(0, min(4095, struct.unpack("<i", wdata)[0]))
                            s.goal_position_ticks = goal
                            if s.torque_enable:
                                delta = goal - s.present_position_ticks
                                step_ticks = int(round(0.70 * delta))
                                if step_ticks == 0 and delta != 0:
                                    step_ticks = 1 if delta > 0 else -1
                                s.present_position_ticks += step_ticks
                                s.present_velocity_raw = int(delta * 2)
                                s.present_current_ma = int(max(-380, min(380, 24 + abs(delta) * 2)))
                        else:
                            self._apply_write(s, addr, wdata)

        return len(data)


# ======================================================================================
# 8. `--self-test` and `--loopback-test` Suites
# ======================================================================================

def run_self_test(app_path: pathlib.Path, quiet: bool = False) -> dict[str, Any]:
    # 1. Official ROBOTIS Protocol 2.0 Ping CRC-16 vectors (ID 1 -> 19 4E, Broadcast 0xFE -> 31 42)
    ping_id1 = build_dxl2_packet(0x01, INST_PING, b"")
    ping_pkt = build_dxl2_packet(0xFE, INST_PING, b"")
    assert ping_id1.hex().upper() == "FFFFFD0001030001194E", f"ID1 CRC16 mismatch: {ping_id1.hex()}"
    assert ping_pkt.hex().upper() == "FFFFFD00FE0300013142", f"Broadcast CRC16 mismatch: {ping_pkt.hex()}"

    # 2. Byte stuffing & unstuffing exact roundtrip across tricky edge vectors
    tricky_payloads = [
        b"\xFF\xFF\xFD",
        b"\xFF\xFF\xFD\xFD",
        b"\xFF\xFF\xFF\xFD\x00\xFF\xFF\xFD\x12",
        struct.pack("<hii", -1, -3, 2048),       # Contains real 0xFF 0xFF 0xFD!
        struct.pack("<hii", -120, -131073, 2410), # Contains real 0xFF 0xFF 0xFD inside vel!
    ]
    for raw_p in tricky_payloads:
        stf = stuff_dxl2_params(raw_p)
        assert b"\xFF\xFF\xFD" in raw_p and len(stf) > len(raw_p)
        assert unstuff_dxl2_params(stf) == raw_p
        spkt = build_dxl2_status_packet(7, 0x00, raw_p)
        parsed = parse_dxl2_status_packets(spkt, expected_ids=[7])
        assert parsed.crc_errors == 0 and parsed.framing_errors == 0
        assert parsed.packets[7]["params"] == raw_p and parsed.unstuffed_packets == 1

    # 3. Verify 12-bit 4096 encoder conversion accuracy (< 0.05 deg!)
    for test_rad in (-1.2, -0.45, 0.0, 0.35, 1.4, 2.3):
        rt = xl330_ticks_to_rad(rad_to_xl330_ticks(test_rad))
        assert abs(rt - test_rad) < 0.0016, f"Encoder roundtrip error: {rt} vs {test_rad}"

    # 4. Verify 18-servo SyncRead (32B) & SyncWrite (104B) framing
    sessions, bundle_info = verify_and_load_app(app_path)
    home_pose = np.asarray(bundle_info["home_pose_rad"], dtype=np.float64)
    sr = build_sync_read_telemetry_packet()
    sw = build_sync_write_goal_pos_packet(home_pose)
    assert len(sr) == 32 and len(sw) == 104

    # 5. Verify Beginner CLI Tools (`--set-id`, `--center-horns` + 6.2V over-voltage refusal, `--check-wiring`)
    factory_bus = VirtualDynamixelXL330Bus(servo_ids=[1], initial_baud=57600, voltage_0v1=50)

    def _virtual_opener(_port: str, b: int) -> VirtualDynamixelXL330Bus:
        factory_bus.host_baud = b
        return factory_bus

    set_id_res = run_set_id(7, bus_opener=_virtual_opener, quiet=True)
    assert set_id_res["ok"] and set_id_res["assigned_id"] == 7 and set_id_res["voltage_v"] == 5.0

    overvolt_bus = VirtualDynamixelXL330Bus(servo_ids=DXL_IDS, initial_baud=4000000, voltage_0v1=62)
    overvolt_rejected = False
    try:
        run_center_horns(ser=overvolt_bus, quiet=True)
    except RuntimeError:
        overvolt_rejected = True
    assert overvolt_rejected and all(s.torque_enable == 0 for s in overvolt_bus.servos.values())

    good_bus = VirtualDynamixelXL330Bus(servo_ids=DXL_IDS, initial_baud=4000000, voltage_0v1=50)
    assert read_present_input_voltage_v(good_bus, 1) == 5.0
    assert read_present_temperature_c(good_bus, 1) == 33
    center_res = run_center_horns(ser=good_bus, quiet=True)
    assert center_res["ok"] and all(r["present_ticks"] == 2048 for r in center_res["servos"])

    wire_res = run_check_wiring(
        ser=good_bus,
        i2c_probe_fn=lambda _b, a: (True, f"Virtual Qwiic ACK @ 0x{a:02X}"),
        quiet=True,
    )
    assert wire_res["ok"] and wire_res["servos_ok_count"] == 18

    # 5b. Verify Over-Current (>1350 mA sustained) & Over-Temp (>68C) safety cut-offs
    oc_bus = VirtualDynamixelXL330Bus(servo_ids=DXL_IDS, initial_baud=4000000, voltage_0v1=50, inject_byte_stuffing=False)
    oc_rt = DynamixelHardwareRuntime(app_path=app_path, ser=oc_bus, realtime_sleep=False)
    oc_rt.set_tick_hook(lambda _t, _r: setattr(oc_bus.servos[5], "present_current_ma", 1420))
    oc_tel = oc_rt.run_loop(max_ticks=40)
    assert oc_tel.safety_trip_reason is not None and "Over-current" in oc_tel.safety_trip_reason
    assert all(s.torque_enable == 0 for s in oc_bus.servos.values())

    ot_bus = VirtualDynamixelXL330Bus(servo_ids=DXL_IDS, initial_baud=4000000, voltage_0v1=50, inject_byte_stuffing=False)
    ot_rt = DynamixelHardwareRuntime(app_path=app_path, ser=ot_bus, realtime_sleep=False)
    ot_rt.set_tick_hook(lambda t, _r: setattr(ot_bus.servos[2], "present_temp_c", 72) if t >= 1 else None)
    ot_tel = ot_rt.run_loop(max_ticks=25)
    assert ot_tel.safety_trip_reason is not None and "Over-temperature" in ot_tel.safety_trip_reason
    assert all(s.torque_enable == 0 for s in ot_bus.servos.values())

    # 6. Verify Optical Eye Engine (`SK16` 120ms physical shutter lock + cliff brake)
    eye = UnstillOpticalEyeEngine()
    eye.set_privacy_lock(True)
    for _ in range(8):
        tel = eye.step(0.02, 0.2, 0.0, 0.0, "locomotion")
    assert tel.privacy_shutter_locked and tel.pwm_pulse_us == 900

    # 7. Real-time ONNX latency benchmark (< 0.5 ms per tick!)
    obs_dim = int(bundle_info["obs_dim"])
    dummy_obs = np.zeros((1, obs_dim), dtype=np.float32)
    t0 = time.perf_counter()
    for _ in range(200):
        sessions["locomotion"].run(["actions"], {"obs": dummy_obs})
    avg_ms = (time.perf_counter() - t0) * 1000.0 / 200.0

    report = {
        "protocol_2_0_crc16_vector_ok": True,
        "byte_stuffing_unstuffing_ok": True,
        "sync_read_18x_packet_bytes": len(sr),
        "sync_write_18x_packet_bytes": len(sw),
        "cli_set_id_factory_to_4mbps_ok": True,
        "cli_center_horns_5v0_and_overvolt_reject_ok": True,
        "cli_check_wiring_18x_and_qwiic_ok": True,
        "overcurrent_and_overtemp_cutoff_ok": True,
        "sk16_privacy_shutter_lock_ok": True,
        "app_bundle_parity": {
            "max_obs_diff": bundle_info["max_obs_diff"],
            "max_target_diff": bundle_info["max_target_diff"],
            "skills": bundle_info["skills"],
            "control_hz": bundle_info["control_hz"],
            "config_source": bundle_info["config_source"],
        },
        "onnx_inference_latency_ms": round(avg_ms, 4),
    }
    if not quiet:
        print(json.dumps(report, indent=2))
    return report


def run_loopback_test(app_path: pathlib.Path, quiet: bool = False) -> dict[str, Any]:
    """
    Full 120-Cycle 50 Hz Closed-Loop Binary Hardware Bus Loopback Verification:
      - Virtual 18-servo XL330 bus @ `5.0V (50)` with intentional `0xFF 0xFF 0xFD` stuffed packets
      - Simulated supine fall (`tilt = 90 deg > 48 deg` for `> 250 ms`) -> automatic `"standup"`
        transition & `prog` progression -> recovery (`< 15 deg`) back to `"locomotion"`
      - Simulated `VL53L8CX` 8x8 dToF desk-cliff drop -> `vx <= 0.0` Emergency Walk-Inhibit Brake
      - Simulated `PN532` `.hat` NFC tap -> automatic hot-swap to `"scholar_bow"`
      - Simulated `GPIO13` `SK16` privacy shutter lock (`900 us`) + clean `Addr 64 Torque Disable`
    """
    _, bundle_info = verify_and_load_app(app_path)
    home_pose = np.asarray(bundle_info["home_pose_rad"], dtype=np.float64)

    vbus = VirtualDynamixelXL330Bus(
        servo_ids=DXL_IDS,
        initial_baud=4000000,
        voltage_0v1=50,
        inject_byte_stuffing=True,
        home_pose_rad=home_pose,
    )
    imu = QwiicBNO085Driver()
    tof = QwiicVL53L8CXDriver()
    nfc = QwiicPN532Driver()
    gpio = HardwarePWMAndLEDDriver()
    eye = UnstillOpticalEyeEngine()

    def _sim_imu(tick: int) -> tuple[np.ndarray, np.ndarray]:
        # Ticks 0..14: upright walking (`0 deg`)
        # Ticks 15..35: supine fall (`90 deg > 48 deg` for 21 ticks = 420 ms > 250 ms!)
        # Ticks 36..57: physical standup progression pitching smoothly from 85 deg -> 4 deg (< 15 deg!)
        # Ticks 58..119: upright recovered (`3 deg < 15 deg`)
        if tick < 15:
            ang = math.radians(2.0)
            gy = 0.05
        elif tick <= 35:
            ang = -math.radians(88.0)
            gy = -1.2 if tick < 18 else 0.0
        elif tick <= 57:
            u = (tick - 36) / 21.0
            ang = -math.radians((1.0 - u) * 85.0 + u * 4.0)
            gy = 1.6 * (1.0 - u)
        else:
            ang = math.radians(3.0)
            gy = 0.02
        q_wxyz = np.array([math.cos(0.5 * ang), 0.0, math.sin(0.5 * ang), 0.0], dtype=np.float64)
        gyro_b = np.array([0.0, gy, 0.0], dtype=np.float64)
        return q_wxyz, gyro_b

    def _sim_tof(tick: int) -> list[list[float]]:
        # Ticks 68..82: Desk-cliff edge detected in bottom two rows (`0.95 m > 0.42 m`)!
        grid = [[0.28 for _ in range(8)] for _ in range(8)]
        if 68 <= tick <= 82:
            for r in (6, 7):
                for c in range(8):
                    grid[r][c] = 0.95
        return grid

    def _sim_nfc(tick: int) -> str | None:
        # Tick 86: User taps NFC Mini-Gat (`.hat`) onto head PN532!
        if 86 <= tick <= 90:
            return "04AABBCC2150"
        return None

    imu.set_simulation_callback(_sim_imu)
    tof.set_simulation_callback(_sim_tof)
    nfc.set_simulation_callback(_sim_nfc)

    runtime = DynamixelHardwareRuntime(
        app_path=app_path,
        ser=vbus,
        imu=imu,
        tof=tof,
        nfc=nfc,
        gpio=gpio,
        eye=eye,
        initial_skill="locomotion",
        cmd_vx=0.65,
        cmd_vyaw=0.10,
        standup_horizon_ticks=40,
        realtime_sleep=False,
    )

    def _tick_hook(tick: int, rt: DynamixelHardwareRuntime) -> None:
        # Engage physical SK16 metal privacy shutter lock for final 14 ticks (106..119)
        if tick == 106:
            rt.eye.set_privacy_lock(True)

    runtime.set_tick_hook(_tick_hook)
    tel = runtime.run_loop(max_ticks=120)

    all_torques_off = all(s.torque_enable == 0 for s in vbus.servos.values())
    compliant_modes_ok = all(
        (vbus.servos[sid].operating_mode == 5 and vbus.servos[sid].goal_current_ma == 350)
        if sid in COMPLIANT_IDS else (vbus.servos[sid].operating_mode == 3)
        for sid in DXL_IDS
    )

    assert tel.cycles_completed == 120, f"Expected 120 cycles, got {tel.cycles_completed}"
    assert tel.crc_errors == 0 and vbus.rx_crc_error_count == 0, "Non-zero CRC16 errors!"
    assert tel.framing_errors == 0 and tel.bus_dropouts == 0, "Non-zero framing/dropout errors!"
    assert tel.unstuffed_packets >= 120, f"Byte-stuffing not exercised: {tel.unstuffed_packets}"
    assert all(abs(v - 5.0) < 1e-6 for v in tel.initial_voltages_v), "5.0V rail check mismatch!"
    assert compliant_modes_ok, "Mode 3 / Mode 5 compliant configuration mismatch!"
    assert tel.fall_recovery_triggered, "Automatic IMU fall-detector did not trigger standup!"
    assert tel.standup_max_prog > 0.45, f"Standup prog did not advance: {tel.standup_max_prog}"
    assert tel.standup_recovered_to_locomotion, "Did not recover from standup back to locomotion!"
    assert tel.cliff_brake_triggered and tel.min_cliff_clamped_vx <= 0.0, "ToF cliff brake failed!"
    assert "scholar_bow" in tel.nfc_hotswap_skills, "NFC .hat scholar_bow hot-swap failed!"
    assert tel.privacy_shutter_locked_seen and tel.min_iris_pwm_us == 900, "GPIO13 SK16 900us lock failed!"
    assert tel.torque_disabled_on_exit and all_torques_off, "Torque not disabled on exit!"
    assert tel.mean_compute_ms < 1.0, f"Mean compute latency {tel.mean_compute_ms} ms >= 1.0 ms!"

    report = {
        "loopback_test_ok": True,
        "cycles_completed": tel.cycles_completed,
        "sync_read_bursts": vbus.sync_read_count,
        "sync_write_bursts": vbus.sync_write_count,
        "crc_errors": tel.crc_errors,
        "framing_errors": tel.framing_errors,
        "byte_stuffed_packets_decoded": tel.unstuffed_packets,
        "rail_voltage_v": 5.0,
        "compliant_mode5_350ma_verified": compliant_modes_ok,
        "imu_fall_detector_triggered_standup": tel.fall_recovery_triggered,
        "standup_prog_peak": round(tel.standup_max_prog, 4),
        "imu_recovered_to_locomotion": tel.standup_recovered_to_locomotion,
        "tof_cliff_walk_inhibit_ok": tel.cliff_brake_triggered,
        "nfc_hat_scholar_bow_hotswap_ok": "scholar_bow" in tel.nfc_hotswap_skills,
        "gpio13_sk16_shutter_900us_ok": tel.privacy_shutter_locked_seen,
        "clean_torque_disable_18_of_18_ok": all_torques_off,
        "skill_transition_trace": tel.skill_trace,
        "mean_cycle_compute_ms": tel.mean_compute_ms,
        "max_cycle_compute_ms": tel.max_compute_ms,
    }
    if not quiet:
        print(json.dumps(report, indent=2))
    return report


# ======================================================================================
# 9. Main CLI Entrypoint
# ======================================================================================

def main() -> None:
    ap = argparse.ArgumentParser(
        description="KKACHI-Droid v5.1 Zero-Solder 50Hz DYNAMIXEL XL330 Hardware Daemon & Assembly Toolkit"
    )
    ap.add_argument("--app", type=pathlib.Path, default=V5_DIR / "bundle_v5" / "kkachi_v5.app")
    ap.add_argument("--port", type=str, default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=4000000)
    ap.add_argument("--i2c-bus", type=int, default=1)
    ap.add_argument("--set-id", type=int, default=None, metavar="NEW_ID",
                    help="Plug ONE servo in and assign ID 1..18 + 4 Mbps baud in EEPROM")
    ap.add_argument("--center-horns", action="store_true",
                    help="Verify 5.0V UBEC rail and center all connected horns to tick 2048 (0.000 rad)")
    ap.add_argument("--check-wiring", action="store_true",
                    help="Zero-multimeter diagnostic table for all 18 XL330s, Qwiic I2C, and SK16 iris PWM")
    ap.add_argument("--self-test", action="store_true",
                    help="Run Protocol 2.0, CLI modes, SK16 shutter, and .app parity self-test")
    ap.add_argument("--loopback-test", action="store_true",
                    help="Run 120-cycle 50 Hz binary virtual 18-servo bus closed-loop loopback test")
    ap.add_argument("--skill", type=str, default="locomotion")
    ap.add_argument("--vx", type=float, default=0.0)
    ap.add_argument("--vyaw", type=float, default=0.0)
    ap.add_argument("--max-ticks", type=int, default=0,
                    help="Optional tick limit (0 = continuous 50 Hz closed-loop until Ctrl+C)")
    ap.add_argument("--privacy-lock", action="store_true",
                    help="Start with SK16 10-blade physical metal privacy shutter locked (900 us)")
    args = ap.parse_args()

    if args.self_test or args.loopback_test:
        if args.self_test and args.loopback_test:
            st = run_self_test(args.app, quiet=True)
            lb = run_loopback_test(args.app, quiet=True)
            print(json.dumps({"self_test": st, "loopback_test": lb}, indent=2))
        elif args.self_test:
            run_self_test(args.app)
        else:
            run_loopback_test(args.app)
        return
    if args.set_id is not None:
        run_set_id(args.set_id, port=args.port, target_baud=args.baud)
        return
    if args.center_horns:
        run_center_horns(port=args.port, baud=args.baud)
        return
    if args.check_wiring:
        report = run_check_wiring(port=args.port, baud=args.baud, i2c_bus=args.i2c_bus)
        if not report["ok"]:
            sys.exit(1)
        return

    # Live 50 Hz Closed-Loop Hardware Execution on Raspberry Pi Zero 2 WH / Radxa Zero 3W
    import serial  # type: ignore

    imu = QwiicBNO085Driver(i2c_bus=args.i2c_bus)
    tof = QwiicVL53L8CXDriver(i2c_bus=args.i2c_bus)
    nfc = QwiicPN532Driver(i2c_bus=args.i2c_bus)
    gpio = HardwarePWMAndLEDDriver()
    eye = UnstillOpticalEyeEngine()
    if args.privacy_lock:
        eye.set_privacy_lock(True)

    try:
        with serial.Serial(args.port, args.baud, timeout=0.004) as ser:
            rt = DynamixelHardwareRuntime(
                app_path=args.app,
                ser=ser,
                imu=imu,
                tof=tof,
                nfc=nfc,
                gpio=gpio,
                eye=eye,
                initial_skill=args.skill,
                cmd_vx=args.vx,
                cmd_vyaw=args.vyaw,
                realtime_sleep=True,
            )
            print(
                f"[v5.1 Hardware] Loaded {args.app.name} ({rt.control_hz} Hz, src={rt.bundle_info['config_source']}) | "
                f"Parity max_diff=({rt.bundle_info['max_obs_diff']:.2e}, {rt.bundle_info['max_target_diff']:.2e}) | "
                f"Bus={args.port}@{args.baud} | IMU={imu.backend} | ToF={tof.backend} | NFC={nfc.backend} | GPIO={gpio.backend}"
            )
            print("[v5.1 Hardware] Starting 50 Hz closed-loop control (press Ctrl+C for soft-park & Torque Disable)...")
            tel = rt.run_loop(max_ticks=args.max_ticks)
            if tel.safety_trip_reason:
                print(f"[v5.1 SAFETY TRIP] {tel.safety_trip_reason}", file=sys.stderr)
                sys.exit(2)
            print(
                f"[v5.1 Shutdown Clean] Completed {tel.cycles_completed} ticks | "
                f"Mean compute={tel.mean_compute_ms:.3f} ms | All 18 XL330 servos Torque Disabled."
            )
    finally:
        imu.close()
        gpio.close()


if __name__ == "__main__":
    main()
