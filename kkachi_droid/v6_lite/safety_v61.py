"""
KKACHI-Droid v6.1 — 실물 구동 안전장치 모음 (2026-12-11 감사 반영)
=================================================================
`deploy_v6_pca9685.py`가 가져다 쓰는 모듈. 감사 보고서 B항목(영점·시계 보정, 부드러운 시작,
통신 재시도, 일어서기 제한, 안전 정지)과 A-3(거리 센서 초기화)을 담당한다.

- `ServoCalibration` : 채널별 영점(trim_us)·회전 방향(sign)·PCA9685 실제 내부 시계(osc_hz)를
                       `servo_calibration.json`에 저장/불러오기.
- `RetryingI2CBus`   : 모든 I2C 읽기/쓰기를 최대 3회 재시도, 그래도 실패하면 `I2CFault`.
- `VL53L0XFullDriver`: ST 공식 API(및 Pololu 라이브러리)와 같은 전체 초기화 절차
                       (SPAD 설정, 기본 튜닝값, VHV/위상 기준 보정) 후 연속 측정.
- `PARK_POSE_V61`    : 안전 정지 시 낮게 앉는 자세(시뮬레이션에서 몸통 높이 134→107 mm, 기울기 4°).
"""

from __future__ import annotations

import json
import pathlib
import time
from dataclasses import dataclass, field
from typing import Any

import numpy as np

V6_DIR = pathlib.Path(__file__).resolve().parent
DEFAULT_CALIBRATION_PATH = V6_DIR / "servo_calibration.json"

NUM_CHANNELS = 15  # CH 0..13 motion + CH 14 iris

# 설계(params_v6.build_v6_servo_specs)의 서보 출력축 방향에서 나온 좌우 "상대" 회전 방향.
# 왼쪽 다리 앞뒤 관절(+Y 축)과 오른쪽(-Y 축)은 거울 배치라 오른쪽 골반 앞뒤·무릎·발목, 오른쪽 날개가 -1.
# 골반 좌우 기울기(+X 양쪽), 목 3축, 꼬리는 +1.
# 주의: "신호를 키우면 시계 방향인지"는 서보 제품마다 다르므로, 절대 방향은 실물에서
# `--test-channel` 로 한 번 확인한 뒤 `--set-sign` 으로 저장해야 한다.
MIRROR_SIGN_FROM_CAD_V61: list[float] = [
    +1.0, +1.0, +1.0, +1.0,   # CH 0..3  left  hip_roll, hip_pitch, knee, ankle
    +1.0, -1.0, -1.0, -1.0,   # CH 4..7  right hip_roll, hip_pitch(-Y), knee(-Y), ankle(-Y)
    +1.0, +1.0, +1.0,         # CH 8..10 neck_yaw, neck_pitch, head_roll
    +1.0, -1.0,               # CH 11..12 wing_left(+Y), wing_right(-Y)
    +1.0,                     # CH 13 tail
]

# 안전 정지(앉기) 자세: HOME 대비 골반 앞뒤 -0.2 rad, 무릎 -0.42 rad, 발목 +0.6 rad.
# 시뮬레이션(691.8 g): 몸통 133 -> 118 mm로 낮아지고 기울기 0.4°. 무릎 -0.47 / 골반 +0.25 rad를 넘으면
# 부품끼리 부딪히므로(정밀 겹침 검사) 그 안쪽 값만 쓴다.
PARK_DELTA_V61: dict[int, float] = {1: -0.2, 5: -0.2, 2: -0.42, 6: -0.42, 3: 0.6, 7: 0.6}

# 기대 동작 안내(채널 시험용) — 신호를 +15° 쪽으로 줬을 때 "시뮬레이션 기준" 움직여야 하는 방향
EXPECTED_MOTION_KO: dict[int, str] = {
    0: "왼쪽 골반 좌우: 왼다리가 바깥(왼쪽)으로 벌어지면 정상",
    1: "왼쪽 골반 앞뒤: 시뮬레이션 기준 +방향. 오른쪽(CH 5)과 같은 쪽으로 움직여야 함",
    2: "왼쪽 무릎: 오른쪽 무릎(CH 6)과 같은 쪽으로 굽어야 함",
    3: "왼쪽 발목: 오른쪽 발목(CH 7)과 같은 쪽으로 움직여야 함",
    4: "오른쪽 골반 좌우: 왼쪽(CH 0)과 같은 세계 방향(둘 다 오른쪽 또는 둘 다 왼쪽)으로 기울어야 함",
    5: "오른쪽 골반 앞뒤: 왼쪽(CH 1)과 같은 쪽(둘 다 앞 또는 둘 다 뒤)",
    6: "오른쪽 무릎: 왼쪽(CH 2)과 같은 쪽",
    7: "오른쪽 발목: 왼쪽(CH 3)과 같은 쪽",
    8: "목 좌우: 위에서 볼 때 반시계(로봇 기준 왼쪽)로 돌면 정상",
    9: "목 위아래: 고개가 숙여지면 정상",
    10: "머리 갸웃: 로봇 기준 오른쪽 귀가 내려가면 정상",
    11: "왼쪽 날개: 오른쪽 날개(CH 12)와 같은 쪽(둘 다 앞 또는 둘 다 뒤)",
    12: "오른쪽 날개: 왼쪽 날개(CH 11)와 같은 쪽",
    13: "꼬리: 꼬리 끝이 내려가면 정상",
    14: "조리개: 조리개가 열리면 정상",
}


class I2CFault(RuntimeError):
    """3회 재시도 후에도 실패한 I2C 통신."""

    def __init__(self, addr: int, op: str, err: Exception) -> None:
        super().__init__(f"I2C 0x{addr:02X} {op} failed after retries: {err}")
        self.addr = addr
        self.op = op


class RetryingI2CBus:
    """기존 I2C 버스를 감싸 모든 동작을 최대 `retries`회 재시도한다."""

    def __init__(self, inner: Any, retries: int = 3, delay_s: float = 0.002) -> None:
        self.inner = inner
        self.retries = max(1, int(retries))
        self.delay_s = float(delay_s)
        self.is_virtual = bool(getattr(inner, "is_virtual", False))
        self.retry_count = 0
        self.fault_count = 0

    def _do(self, addr: int, op: str, fn, *args):
        last: Exception | None = None
        for attempt in range(self.retries):
            try:
                return fn(*args)
            except OSError as e:  # Linux smbus raises OSError (Remote I/O error, etc.)
                last = e
                if attempt + 1 < self.retries:
                    self.retry_count += 1
                    if not self.is_virtual:
                        time.sleep(self.delay_s)
        self.fault_count += 1
        raise I2CFault(addr, op, last if last is not None else OSError("unknown"))

    def probe(self, addr: int) -> bool:
        return bool(self.inner.probe(addr))

    def read_byte_data(self, addr: int, reg: int) -> int:
        return self._do(addr, f"read 0x{reg:02X}", self.inner.read_byte_data, addr, reg)

    def write_byte_data(self, addr: int, reg: int, val: int) -> None:
        self._do(addr, f"write 0x{reg:02X}", self.inner.write_byte_data, addr, reg, val)

    def read_i2c_block_data(self, addr: int, reg: int, length: int) -> list[int]:
        return self._do(addr, f"readblk 0x{reg:02X}", self.inner.read_i2c_block_data, addr, reg, length)

    def write_i2c_block_data(self, addr: int, reg: int, data: list[int]) -> None:
        self._do(addr, f"writeblk 0x{reg:02X}", self.inner.write_i2c_block_data, addr, reg, data)

    def close(self) -> None:
        self.inner.close()

    def __getattr__(self, name: str) -> Any:  # pass-through (virtual bus helpers etc.)
        return getattr(self.inner, name)


@dataclass
class ServoCalibration:
    """`servo_calibration.json` 내용. 값이 없으면 설계 기본값(영점 0, 좌우 거울 방향, 25 MHz)."""

    pca9685_osc_hz: float = 25_000_000.0
    trim_us: list[float] = field(default_factory=lambda: [0.0] * NUM_CHANNELS)
    sign: list[float] = field(default_factory=lambda: list(MIRROR_SIGN_FROM_CAD_V61))
    sign_bench_verified: list[bool] = field(default_factory=lambda: [False] * 14)
    imu_axis_map: list[list[float]] = field(default_factory=lambda: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    source: str = "defaults"

    @classmethod
    def load(cls, path: pathlib.Path | None = None) -> "ServoCalibration":
        p = pathlib.Path(path) if path is not None else DEFAULT_CALIBRATION_PATH
        if not p.exists():
            return cls()
        raw = json.loads(p.read_text(encoding="utf-8"))
        c = cls()
        c.pca9685_osc_hz = float(raw.get("pca9685_osc_hz", c.pca9685_osc_hz))
        trim = [float(x) for x in raw.get("trim_us", c.trim_us)]
        c.trim_us = (trim + [0.0] * NUM_CHANNELS)[:NUM_CHANNELS]
        sign = [float(x) for x in raw.get("sign", c.sign)]
        c.sign = (sign + list(MIRROR_SIGN_FROM_CAD_V61))[:14]
        c.sign_bench_verified = [bool(x) for x in raw.get("sign_bench_verified", c.sign_bench_verified)][:14]
        c.imu_axis_map = raw.get("imu_axis_map", c.imu_axis_map)
        c.source = str(p)
        c.validate()
        return c

    def validate(self) -> None:
        if not (23_000_000.0 <= self.pca9685_osc_hz <= 27_500_000.0):
            raise ValueError(f"pca9685_osc_hz {self.pca9685_osc_hz} out of plausible range 23..27.5 MHz")
        for ch, t in enumerate(self.trim_us):
            if abs(t) > 200.0:
                raise ValueError(f"trim_us[CH {ch}] = {t} exceeds ±200 us (re-seat the servo horn by one spline tooth instead)")
        for ch, s in enumerate(self.sign):
            if s not in (-1.0, 1.0):
                raise ValueError(f"sign[CH {ch}] must be +1 or -1, got {s}")
        m = np.asarray(self.imu_axis_map, dtype=np.float64)
        if m.shape != (3, 3) or not np.allclose(m @ m.T, np.eye(3), atol=1e-6):
            raise ValueError("imu_axis_map must be a 3x3 rotation/permutation matrix")

    def save(self, path: pathlib.Path | None = None) -> pathlib.Path:
        self.validate()
        p = pathlib.Path(path) if path is not None else DEFAULT_CALIBRATION_PATH
        data = {
            "schema": "kkachi-servo-calibration/1",
            "pca9685_osc_hz": self.pca9685_osc_hz,
            "trim_us": self.trim_us,
            "sign": self.sign,
            "sign_bench_verified": self.sign_bench_verified,
            "imu_axis_map": self.imu_axis_map,
        }
        p.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        return p

    def prescale_for(self, pwm_hz: float = 50.0) -> int:
        return int(round(self.pca9685_osc_hz / (4096.0 * pwm_hz))) - 1

    def actual_period_us(self, prescale: int) -> float:
        return 1_000_000.0 / (self.pca9685_osc_hz / (4096.0 * (prescale + 1.0)))


def osc_hz_from_measured_period(measured_period_us: float, prescale: int) -> float:
    """측정한 PWM 한 주기(us)와 설정한 PRESCALE로 PCA9685 실제 내부 시계(Hz)를 역산."""
    return 4096.0 * (prescale + 1.0) * 1_000_000.0 / float(measured_period_us)


def measure_pwm_period_us_gpio(gpio_bcm: int, samples: int = 60, timeout_s: float = 3.0) -> float:
    """
    PCA9685 아무 채널의 신호 핀(주황/노랑)을 암-암 듀폰선으로 Pi GPIO에 꽂고(무납땜) 상승 에지 간격을
    재서 PWM 주기를 구한다. PCA9685 로직 전원(VCC)을 Pi 3.3V로 쓰므로 신호도 3.3V라 Pi 입력에 안전하다.
    리눅스 사용자 공간 타이밍이라 개별 측정은 흔들리므로 중앙값을 쓴다(오차 대략 ±0.2%).
    """
    import RPi.GPIO as GPIO  # type: ignore

    GPIO.setmode(GPIO.BCM)
    GPIO.setup(gpio_bcm, GPIO.IN)
    stamps: list[float] = []
    t_end = time.monotonic() + timeout_s
    try:
        while len(stamps) < samples + 1 and time.monotonic() < t_end:
            ch = GPIO.wait_for_edge(gpio_bcm, GPIO.RISING, timeout=100)
            if ch is not None:
                stamps.append(time.perf_counter())
    finally:
        GPIO.cleanup(gpio_bcm)
    if len(stamps) < 10:
        raise RuntimeError("PWM edges not detected — check the jumper from PCA9685 signal pin to the GPIO")
    periods = np.diff(np.asarray(stamps)) * 1e6
    return float(np.median(periods))


# ======================================================================================
# VL53L0X full initialisation (ST API / Pololu VL53L0X library sequence)
# ======================================================================================

_SYSRANGE_START = 0x00
_SYSTEM_SEQUENCE_CONFIG = 0x01
_SYSTEM_INTERRUPT_CONFIG_GPIO = 0x0A
_SYSTEM_INTERRUPT_CLEAR = 0x0B
_RESULT_INTERRUPT_STATUS = 0x13
_RESULT_RANGE_STATUS = 0x14
_FINAL_RANGE_MIN_COUNT_RATE_RTN_LIMIT = 0x44
_MSRC_CONFIG_CONTROL = 0x60
_GPIO_HV_MUX_ACTIVE_HIGH = 0x84
_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV = 0x89
_GLOBAL_CONFIG_SPAD_ENABLES_REF_0 = 0xB0
_GLOBAL_CONFIG_REF_EN_START_SELECT = 0xB6
_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD = 0x4E
_DYNAMIC_SPAD_REF_EN_START_OFFSET = 0x4F
_IDENTIFICATION_MODEL_ID = 0xC0

_DEFAULT_TUNING: list[tuple[int, int]] = [
    (0xFF, 0x01), (0x00, 0x00), (0xFF, 0x00), (0x09, 0x00), (0x10, 0x00), (0x11, 0x00),
    (0x24, 0x01), (0x25, 0xFF), (0x75, 0x00), (0xFF, 0x01), (0x4E, 0x2C), (0x48, 0x00),
    (0x30, 0x20), (0xFF, 0x00), (0x30, 0x09), (0x54, 0x00), (0x31, 0x04), (0x32, 0x03),
    (0x40, 0x83), (0x46, 0x25), (0x60, 0x00), (0x27, 0x00), (0x50, 0x06), (0x51, 0x00),
    (0x52, 0x96), (0x56, 0x08), (0x57, 0x30), (0x61, 0x00), (0x62, 0x00), (0x64, 0x00),
    (0x65, 0x00), (0x66, 0xA0), (0xFF, 0x01), (0x22, 0x32), (0x47, 0x14), (0x49, 0xFF),
    (0x4A, 0x00), (0xFF, 0x00), (0x7A, 0x0A), (0x7B, 0x00), (0x78, 0x21), (0xFF, 0x01),
    (0x23, 0x34), (0x42, 0x00), (0x44, 0xFF), (0x45, 0x26), (0x46, 0x05), (0x40, 0x40),
    (0x0E, 0x06), (0x20, 0x1A), (0x43, 0x40), (0xFF, 0x00), (0x34, 0x03), (0x35, 0x44),
    (0xFF, 0x01), (0x31, 0x04), (0x4B, 0x09), (0x4C, 0x05), (0x4D, 0x04), (0xFF, 0x00),
    (0x44, 0x00), (0x45, 0x20), (0x47, 0x08), (0x48, 0x28), (0x67, 0x00), (0x70, 0x04),
    (0x71, 0x01), (0x72, 0xFE), (0x76, 0x00), (0x77, 0x00), (0xFF, 0x01), (0x0D, 0x01),
    (0xFF, 0x00), (0x80, 0x01), (0x01, 0xF8), (0xFF, 0x01), (0x8E, 0x01), (0x00, 0x01),
    (0xFF, 0x00), (0x80, 0x00),
]


class VL53L0XFullDriver:
    """VL53L0X @0x29 — 전체 초기화 후 연속 측정. 측정이 아직 안 끝났으면 직전 값을 돌려준다."""

    MODEL_ID_EXPECTED = 0xEE

    def __init__(self, bus: Any, addr: int = 0x29, timeout_s: float = 0.5) -> None:
        self.bus = bus
        self.addr = int(addr)
        self.timeout_s = float(timeout_s)
        self.model_id = 0
        self.stop_variable = 0
        self.spad_count = 0
        self.spad_is_aperture = False
        self.last_mm = 0
        self.init_ok = False

    # -- register helpers --
    def _w(self, reg: int, val: int) -> None:
        self.bus.write_byte_data(self.addr, reg, val & 0xFF)

    def _r(self, reg: int) -> int:
        return int(self.bus.read_byte_data(self.addr, reg)) & 0xFF

    def _w16(self, reg: int, val: int) -> None:
        self.bus.write_i2c_block_data(self.addr, reg, [(val >> 8) & 0xFF, val & 0xFF])

    def _wait(self, cond, what: str) -> None:
        t_end = time.monotonic() + self.timeout_s
        while not cond():
            if time.monotonic() > t_end:
                raise TimeoutError(f"VL53L0X timeout waiting for {what}")
            if not getattr(self.bus, "is_virtual", False):
                time.sleep(0.001)

    def _get_spad_info(self) -> tuple[int, bool]:
        self._w(0x80, 0x01); self._w(0xFF, 0x01); self._w(0x00, 0x00)
        self._w(0xFF, 0x06); self._w(0x83, self._r(0x83) | 0x04)
        self._w(0xFF, 0x07); self._w(0x81, 0x01); self._w(0x80, 0x01)
        self._w(0x94, 0x6B); self._w(0x83, 0x00)
        self._wait(lambda: self._r(0x83) != 0x00, "SPAD info")
        self._w(0x83, 0x01)
        tmp = self._r(0x92)
        count = tmp & 0x7F
        aperture = bool((tmp >> 7) & 0x01)
        self._w(0x81, 0x00); self._w(0xFF, 0x06)
        self._w(0x83, self._r(0x83) & ~0x04)
        self._w(0xFF, 0x01); self._w(0x00, 0x01)
        self._w(0xFF, 0x00); self._w(0x80, 0x00)
        return count, aperture

    def _single_ref_calibration(self, vhv_init_byte: int) -> None:
        self._w(_SYSRANGE_START, 0x01 | vhv_init_byte)
        self._wait(lambda: (self._r(_RESULT_INTERRUPT_STATUS) & 0x07) != 0, "ref calibration")
        self._w(_SYSTEM_INTERRUPT_CLEAR, 0x01)
        self._w(_SYSRANGE_START, 0x00)

    def initialize(self, io_2v8: bool = True) -> int:
        mid = self._r(_IDENTIFICATION_MODEL_ID)
        self.model_id = mid
        if mid != self.MODEL_ID_EXPECTED:
            raise RuntimeError(f"VL53L0X MODEL_ID mismatch: expected 0xEE, got 0x{mid:02X}")
        if io_2v8:
            self._w(_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV, self._r(_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV) | 0x01)
        self._w(0x88, 0x00)  # I2C standard mode
        self._w(0x80, 0x01); self._w(0xFF, 0x01); self._w(0x00, 0x00)
        self.stop_variable = self._r(0x91)
        self._w(0x00, 0x01); self._w(0xFF, 0x00); self._w(0x80, 0x00)
        self._w(_MSRC_CONFIG_CONTROL, self._r(_MSRC_CONFIG_CONTROL) | 0x12)
        self._w16(_FINAL_RANGE_MIN_COUNT_RATE_RTN_LIMIT, int(0.25 * (1 << 7)))  # 0.25 MCPS
        self._w(_SYSTEM_SEQUENCE_CONFIG, 0xFF)

        self.spad_count, self.spad_is_aperture = self._get_spad_info()
        ref_map = list(self.bus.read_i2c_block_data(self.addr, _GLOBAL_CONFIG_SPAD_ENABLES_REF_0, 6))
        self._w(0xFF, 0x01)
        self._w(_DYNAMIC_SPAD_REF_EN_START_OFFSET, 0x00)
        self._w(_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD, 0x2C)
        self._w(0xFF, 0x00)
        self._w(_GLOBAL_CONFIG_REF_EN_START_SELECT, 0xB4)
        first = 12 if self.spad_is_aperture else 0
        enabled = 0
        for i in range(48):
            if i < first or enabled == self.spad_count:
                ref_map[i // 8] &= ~(1 << (i % 8)) & 0xFF
            elif (ref_map[i // 8] >> (i % 8)) & 0x1:
                enabled += 1
        self.bus.write_i2c_block_data(self.addr, _GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_map)

        for reg, val in _DEFAULT_TUNING:
            self._w(reg, val)

        self._w(_SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04)  # new sample ready
        self._w(_GPIO_HV_MUX_ACTIVE_HIGH, self._r(_GPIO_HV_MUX_ACTIVE_HIGH) & ~0x10)
        self._w(_SYSTEM_INTERRUPT_CLEAR, 0x01)
        self._w(_SYSTEM_SEQUENCE_CONFIG, 0xE8)

        self._w(_SYSTEM_SEQUENCE_CONFIG, 0x01)
        self._single_ref_calibration(0x40)  # VHV
        self._w(_SYSTEM_SEQUENCE_CONFIG, 0x02)
        self._single_ref_calibration(0x00)  # phase
        self._w(_SYSTEM_SEQUENCE_CONFIG, 0xE8)

        # start continuous back-to-back ranging
        self._w(0x80, 0x01); self._w(0xFF, 0x01); self._w(0x00, 0x00)
        self._w(0x91, self.stop_variable)
        self._w(0x00, 0x01); self._w(0xFF, 0x00); self._w(0x80, 0x00)
        self._w(_SYSRANGE_START, 0x02)
        self.init_ok = True
        return mid

    def read_distance_m(self) -> float:
        """새 측정값이 있으면 읽고, 없으면 직전 값. 범위 밖(8190 mm 이상/0)은 2.0 m(=바닥이 멀다)로 본다."""
        status = self._r(_RESULT_INTERRUPT_STATUS)
        if (status & 0x07) != 0:
            buf = self.bus.read_i2c_block_data(self.addr, _RESULT_RANGE_STATUS + 10, 2)
            self.last_mm = (int(buf[0]) << 8) | int(buf[1])
            self._w(_SYSTEM_INTERRUPT_CLEAR, 0x01)
        mm = self.last_mm
        if mm == 0 or mm >= 8190:
            return 2.0
        return mm / 1000.0


# ---------------------------------------------------------------------------------------------------------------
# v6.1b collision-free joint limits (rad). Measured with tools_v61/joint_range_sweep.py: each joint turned alone from the
# standing pose in 1 deg steps against EVERY other part -- printed parts AND bought parts riding on the links (servo
# bodies + flanges, boards, battery) -- with exact mesh booleans (> 1 mm^3 = hit), then ~2 deg margin.
# (v6.1 first edition swept printed parts only and missed the neck-pitch servo vs roll bridge, tail servo vs tail bar and
# hip-pitch servo vs thigh hits.) Neck pitch and head roll are additionally narrowed so that every corner combination
# (pitch x roll x yaw +-1.2) is also clear: head-down + roll < -0.25 drives the head into the torso dome.
# The simulator uses these as joint ranges and the daemon clips every command to them.
# v6.2 (2026-12-12): legs redesigned so self-righting fits inside these limits (plus the two pose rules below).
# ---------------------------------------------------------------------------------------------------------------
JOINT_NAMES_V61 = [
    "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
    "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle",
    "neck_yaw", "neck_pitch", "head_roll", "wing_left_pitch", "wing_right_pitch", "tail_pitch",
]
COLLISION_SAFE_LIMITS_V61: dict[str, tuple[float, float]] = {
    "left_hip_roll": (-0.12, 0.23),    # inward: ankles/feet meet at -0.16; outward: clevis hits lower bowl at +0.27
    "right_hip_roll": (-0.23, 0.12),   # mirror of the left side (same +X joint axis on both legs)
    "left_hip_pitch": (-1.68, 0.53),   # v6.2 folding leg: thigh swings ~96 deg forward (servo path carved); back limit for the fold
    "right_hip_pitch": (-1.68, 0.53),
    "left_knee": (-1.11, 1.12),        # v6.2: shin double clevis, both servo paths carved over +-1.15
    "right_knee": (-1.11, 1.12),
    "left_ankle": (-1.12, 1.01),       # v6.2: ankle servo rides on the foot
    "right_ankle": (-1.12, 1.01),
    "neck_yaw": (-2.20, 2.20),         # no contact found
    "neck_pitch": (-0.40, 0.28),       # v6.1b bridge: front plate meets dome at +0.32; combined with head roll, see above
    "head_roll": (-0.30, 0.25),        # bridge rails meet the head shell / camera at +0.28; head-down + roll < -0.25 hits dome
    "wing_left_pitch": (-0.92, 2.40),  # v6.2: bowl relief reaches -1.05; below -0.55 only with the head clear (see limit_pose_pairs_v62)
    "wing_right_pitch": (-0.92, 2.40),
    "tail_pitch": (-0.35, 0.19),       # bar hits lower bowl below -0.39; root arm meets the tail servo above +0.23
}


def collision_safe_lo_hi():
    """Return (lo, hi) numpy arrays in policy joint order."""
    import numpy as _np

    lo = _np.array([COLLISION_SAFE_LIMITS_V61[n][0] for n in JOINT_NAMES_V61], dtype=_np.float64)
    hi = _np.array([COLLISION_SAFE_LIMITS_V61[n][1] for n in JOINT_NAMES_V61], dtype=_np.float64)
    return lo, hi



# ---------------------------------------------------------------------------------------------------------------
# v6.2 (folding legs, 2026-12-12): two pose rules found with the exact part-overlap check (tools_v61/pose_overlap.py).
# PWM servos give no position feedback, so the rules act on the commanded targets.
#  1) A wing raised forward below -0.55 rad reaches the side of the head unless the head is bowed (neck pitch
#     <= -0.30) AND looks straight ahead (|yaw| <= 0.15) or far to the side (|yaw| >= 1.55). Otherwise the wing
#     is held at -0.55. Random check of 400 head/wing poses: no contact with the -0.92 floor.
#  2) With a wing lowered between about 0.3 and 2.25 rad its paddle lies against the outside of the thigh
#     (0.1 mm gap), so the hip roll may not splay that leg outward.
# Self-righting in the simulator still succeeds in all 4 fall directions at 6 V with both rules on.
# ---------------------------------------------------------------------------------------------------------------
WING_FREE_V62 = -0.55
WING_FLOOR_V62 = -0.92
HIP_ROLL_OUT_MAX_V62 = 0.23


def _smoothstep01(x: float) -> float:
    x = min(1.0, max(0.0, x))
    return x * x * (3.0 - 2.0 * x)


def wing_floor_v62(q) -> float:
    """Lowest allowed wing target for the current neck targets (policy joint order)."""
    yaw = abs(float(q[8]))
    pitch = float(q[9])
    s_p = _smoothstep01((-0.20 - pitch) / 0.10)
    s_y = max(1.0 - _smoothstep01((yaw - 0.15) / 0.10), _smoothstep01((yaw - 1.45) / 0.10))
    return WING_FREE_V62 + (WING_FLOOR_V62 - WING_FREE_V62) * s_p * s_y


class PosePairLimiterV62:
    """Both v6.2 pose rules for a 14-joint target (policy order), with a short memory.

    The hip-roll splay stays blocked for `hold_ticks` (50 Hz) after a wing target leaves the 0.3..2.25 band, because the
    real wing needs that long to swing past the thigh (in the simulator a splayed thigh otherwise pinned the wing).
    Call `reset()` when a skill starts.
    """

    def __init__(self, hold_ticks: int = 30) -> None:
        import collections as _c

        self.hold_ticks = int(hold_ticks)
        self._hist = [_c.deque(maxlen=self.hold_ticks), _c.deque(maxlen=self.hold_ticks)]

    def reset(self) -> None:
        for h in self._hist:
            h.clear()

    def __call__(self, q):
        import numpy as _np

        out = _np.array(q, dtype=_np.float64).copy()
        wf = wing_floor_v62(out)
        out[11] = max(out[11], wf)
        out[12] = max(out[12], wf)
        for k, (wi, hi, sgn) in enumerate(((11, 0, 1.0), (12, 4, -1.0))):
            w = out[wi]
            band = _smoothstep01((w - 0.30) / 0.15) * (1.0 - _smoothstep01((w - 2.10) / 0.15))
            self._hist[k].append(band)
            lim = HIP_ROLL_OUT_MAX_V62 * (1.0 - max(self._hist[k]))
            if sgn > 0:
                out[hi] = min(out[hi], lim)
            else:
                out[hi] = max(out[hi], -lim)
        return out


def limit_pose_pairs_v62(q):
    """Memory-less version (one tick) of PosePairLimiterV62."""
    return PosePairLimiterV62(hold_ticks=1)(q)
