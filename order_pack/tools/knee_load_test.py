"""
까치 원 6축 검증 키트 — 무릎 힘 시험 (knee_load_test)
====================================================
왼다리 서보(ID 3 허벅지, 4 무릎, 5 발목)가 로봇 무게를 버티는지 확인합니다.
서 있는 자세를 잡은 채(또는 천천히 앉았다 일어서기를 반복하며) 1초마다
서보가 쓰는 힘(%), 전압, 온도를 읽어 화면과 CSV 파일에 남깁니다.

시험 방법 (자세한 설명: hardware_evt/주문묶음_2026-12-03/05_6축_검증_순서.md)
  1. 6축 키트를 조립하고 발바닥을 책상에 테이프로 고정
  2. 몸통 뼈대에 360g 추(물병 등)를 묶어 1호기 한 발 서기 무게를 흉내
  3. 실행:
       .venv/bin/python hardware_runtime/knee_load_test.py --minutes 10
       .venv/bin/python hardware_runtime/knee_load_test.py --minutes 10 --squat
  4. 마지막 줄의 판정을 봅니다. 시험 중 온도 65도가 넘으면 자동으로 힘을 풉니다.

장비 없이 동작 확인:  python hardware_runtime/knee_load_test.py --mock --minutes 0.05
"""
from __future__ import annotations
import argparse, csv, math, os, sys, time
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from feetech_bus import FeetechBus, build_packet, calc_checksum, INST_READ

REG_PRESENT_LOAD = 0x3C   # 2바이트, 0..1000 = 0..100%, 10번째 비트는 방향
REG_PRESENT_VOLT = 0x3E   # 1바이트, 0.1V 단위
REG_PRESENT_TEMP = 0x3F   # 1바이트, 섭씨
TEST_IDS = {3: "허벅지", 4: "무릎", 5: "발목"}
TEMP_STOP_C = 65
TEMP_WARN_C = 55
LOAD_WARN_PCT = 60.0


def read_regs(bus: FeetechBus, sid: int, addr: int, n: int) -> bytes | None:
    """서보 하나의 레지스터 n바이트를 읽습니다. 응답이 없으면 None."""
    if bus.mock:
        t = time.time()
        fake = {REG_PRESENT_LOAD: [0x00, int(180 + 60 * abs(math.sin(t)))], REG_PRESENT_VOLT: [60], REG_PRESENT_TEMP: [32]}
        return bytes(fake[addr][:n])
    time.sleep(0.002)                      # 앞서 보낸 명령의 되돌림 신호가 다 들어오도록 잠깐 대기
    bus.ser.reset_input_buffer()
    pkt = build_packet(sid, INST_READ, [addr, n])
    bus._write_raw(pkt)
    want = 6 + n
    raw = b""
    deadline = time.time() + 0.05          # USB 보드 지연을 고려해 최대 50ms까지 기다림
    while time.time() < deadline:
        raw += bus.ser.read(64)
        for off in range(0, max(0, len(raw) - want + 1)):
            fr = raw[off: off + want]
            if fr[0] == 0xFF and fr[1] == 0xFF and fr[2] == sid and fr[3] == n + 2 and fr != pkt[:want]:
                if calc_checksum(fr[2:5 + n]) == fr[5 + n]:
                    return fr[5:5 + n]
    return None


def load_pct(b: bytes, sts: bool) -> float:
    v = (b[1] << 8 | b[0]) if sts else (b[0] << 8 | b[1])
    return (v & 0x3FF) / 10.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None, help="생략하면 맥북에 꽂힌 서보 보드를 자동으로 찾습니다")
    ap.add_argument("--minutes", type=float, default=10.0)
    ap.add_argument("--squat", action="store_true", help="무릎을 천천히 굽혔다 펴기를 반복 (걷기와 비슷한 부담)")
    ap.add_argument("--mock", action="store_true")
    ap.add_argument("--out", default="knee_load_log.csv")
    args = ap.parse_args()

    if not args.mock and args.port is None:
        from beginner_wizard import auto_detect_serial_port
        args.port = auto_detect_serial_port()
        if args.port is None:
            print("서보 보드를 찾지 못했습니다. USB 데이터선과 6V 전원 스위치를 확인하세요."); sys.exit(1)
        print(f"서보 보드를 찾았습니다: {args.port}")
    bus = FeetechBus(port=args.port, mock=args.mock, active_ids=[1, 2, 3, 4, 5, 14])
    bus.set_torque_all(True)
    q = np.zeros(16, dtype=np.float32)
    # 서 있는 자세 (시뮬레이터 기본 자세와 같은 0 rad). --squat이면 무릎 0~-0.5 rad 반복
    peak = {sid: {"load": 0.0, "temp": 0} for sid in TEST_IDS}
    t0 = time.time(); stopped = None
    with open(args.out, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f); w.writerow(["초", "부위", "힘(%)", "전압(V)", "온도(C)"])
        while time.time() - t0 < args.minutes * 60:
            t = time.time() - t0
            if args.squat:
                s = 0.5 * (1 - math.cos(2 * math.pi * t / 4.0))      # 4초에 한 번
                q[2], q[3], q[4] = 0.25 * s, -0.5 * s, 0.25 * s       # 허벅지·무릎·발목
            bus.sync_write_positions(q)
            line = [f"{t:6.0f}s"]
            for sid, name in TEST_IDS.items():
                lb = read_regs(bus, sid, REG_PRESENT_LOAD, 2)
                vb = read_regs(bus, sid, REG_PRESENT_VOLT, 1)
                tb = read_regs(bus, sid, REG_PRESENT_TEMP, 1)
                if lb is None or vb is None or tb is None:
                    line.append(f"{name}: 응답 없음"); continue
                lp, volt, temp = load_pct(lb, sid in bus.sts_ids), vb[0] / 10.0, tb[0]
                peak[sid]["load"] = max(peak[sid]["load"], lp); peak[sid]["temp"] = max(peak[sid]["temp"], temp)
                w.writerow([round(t), name, lp, volt, temp])
                line.append(f"{name} {lp:4.1f}% {volt:.1f}V {temp}C")
                if temp >= TEMP_STOP_C:
                    stopped = f"{name} 서보 온도 {temp}도 — 시험 중단"
            print(" | ".join(line), flush=True)
            if stopped:
                break
            time.sleep(1.0 if not args.squat else 0.1)
    bus.set_torque_all(False)

    print("\n===== 결과 =====")
    for sid, name in TEST_IDS.items():
        print(f"{name}(ID {sid}): 최대 힘 {peak[sid]['load']:.1f}%, 최고 온도 {peak[sid]['temp']}도")
    k = peak[4]
    if stopped or k["temp"] >= TEMP_STOP_C:
        verdict = "실패: 무릎 서보가 너무 뜨거워졌습니다. 16축 주문 전에 더 센 서보(STS3032)로 설계를 바꿔야 합니다."
    elif k["temp"] >= TEMP_WARN_C or k["load"] >= LOAD_WARN_PCT:
        verdict = "주의: 버티지만 여유가 적습니다. 몸무게를 줄이거나 무릎 서보 교체를 검토하세요."
    else:
        verdict = "통과: 무릎이 무게를 여유 있게 버팁니다. 16축 주문으로 넘어가도 됩니다."
    if stopped: print(stopped)
    print(verdict)
    print(f"기록 파일: {os.path.abspath(args.out)}")


if __name__ == "__main__":
    main()
