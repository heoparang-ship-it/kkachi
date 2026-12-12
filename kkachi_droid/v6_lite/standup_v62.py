"""
KKACHI-Droid v6.2 — 옆으로 넘어졌을 때 먼저 엎드리게 굴리는 동작 (2026-12-12)
=========================================================================
v6.2 다리(접히는 다리)로 바꾼 뒤, 기존 일어서기 동작은 앞·뒤로 넘어졌을 때만 일어섰다. 옆으로 넘어지면
몸을 엎드린 자세로 굴리지 못했다. 그래서 옆으로 넘어진 경우에만 아래 3개 자세를 차례로 지나가며
엎드리게 만든 뒤, 원래 일어서기 동작(학습된 standup)을 이어서 돌린다.

- 자세 값은 시뮬레이터(531 g, 6 V)에서 자동 탐색(CMA-ES)으로 찾았다(오른쪽으로 넘어진 경우).
  왼쪽은 좌우를 뒤집어 쓴다.
- 모든 값은 safety_v61.COLLISION_SAFE_LIMITS_V61 안쪽이고, 실제 명령은 PosePairLimiterV62를 거친다.
- 각 자세까지 22틱(0.44 s)씩 부드럽게(smoothstep) 옮겨 가고, 마지막 자세를 30틱 더 유지한다(총 96틱, 1.92 s).
- 서보에 위치 신호가 없으므로 출발점은 "마지막으로 보낸 명령"이다.
"""

from __future__ import annotations

import numpy as np

# 정책 관절 순서: L hip_roll, L hip_pitch, L knee, L ankle, R hip_roll, R hip_pitch, R knee, R ankle,
#                neck_yaw, neck_pitch, head_roll, wing_L, wing_R, tail
SIDE_ROLL_KEYS_RIGHT_V62: list[tuple[int, np.ndarray]] = [
    (22, np.array([-0.0441, -0.3331, 0.5357, -0.4496, -0.0993, -0.9212, -0.0814, -0.8540,
                   -1.3860, -0.0887, 0.1272, 1.3152, 2.0208, 0.0264])),
    (22, np.array([0.0030, -0.6563, -0.9306, -0.6089, -0.1505, -0.3972, 0.4178, -0.4002,
                   -0.7461, -0.3081, -0.0460, 0.9513, 1.1442, -0.1982])),
    (22, np.array([0.2005, 0.1047, -0.0586, -0.3811, -0.0884, -0.4751, -0.0075, 0.2456,
                   0.9487, 0.1695, 0.1392, 0.5877, 1.0890, -0.1416])),
    (30, np.array([0.2005, 0.1047, -0.0586, -0.3811, -0.0884, -0.4751, -0.0075, 0.2456,
                   0.9487, 0.1695, 0.1392, 0.5877, 1.0890, -0.1416])),
]
SIDE_ROLL_TICKS_V62 = sum(n for n, _ in SIDE_ROLL_KEYS_RIGHT_V62)


def mirror_pose_v62(q: np.ndarray) -> np.ndarray:
    """좌우 뒤집기 (골반 좌우 기울기·목 좌우·머리 갸웃은 부호도 뒤집음)."""
    q = np.asarray(q, dtype=np.float64)
    m = q.copy()
    m[0:4], m[4:8] = q[4:8].copy(), q[0:4].copy()
    m[0] = -q[4]
    m[4] = -q[0]
    m[8] = -q[8]
    m[10] = -q[10]
    m[11], m[12] = q[12], q[11]
    return m


def side_fall_direction(proj_g: np.ndarray) -> str | None:
    """기울기 센서의 중력 방향(몸통 기준)으로 옆으로 누웠는지 판단. 'right' / 'left' / None.

    시뮬레이터에서 오른쪽으로 누우면 proj_g ≈ (0.18, -0.98, 0.02), 왼쪽이면 (0.18, +0.98, 0.02).
    """
    gx, gy = float(proj_g[0]), float(proj_g[1])
    if abs(gy) < 0.60 or abs(gy) < abs(gx):
        return None
    return "right" if gy < 0.0 else "left"


def side_roll_targets(direction: str, q_start: np.ndarray, lo: np.ndarray, hi: np.ndarray) -> list[np.ndarray]:
    """50 Hz 틱마다 보낼 목표 자세 목록 (PosePairLimiterV62는 호출하는 쪽에서 적용)."""
    keys = SIDE_ROLL_KEYS_RIGHT_V62
    if direction == "left":
        keys = [(n, mirror_pose_v62(q)) for n, q in keys]
    out: list[np.ndarray] = []
    prev = np.asarray(q_start, dtype=np.float64).copy()
    for n, q in keys:
        q = np.clip(q, lo, hi)
        for i in range(n):
            a = (i + 1) / n
            a = a * a * (3.0 - 2.0 * a)
            out.append((1.0 - a) * prev + a * q)
        prev = q
    return out
