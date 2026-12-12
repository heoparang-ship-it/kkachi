# KKACHI-Droid v6.0 Lite — 프로젝트 최종 설계·검증 및 GitHub 배포 요약 (Notion 동기화용)

> **대상 Notion 워크스페이스:** `파랑 허의 Notion` (`heoparang@gmail.com`)
> **상태:** 디지털 CAD(Gate 1–6)·1 kHz MuJoCo ONNX(9/9)·가상 I2C 루프백 검증 및 GitHub 공개 배포 완료 (실물 출력·조립 전 단계)
> **작성 기준일:** 2026-12-10

---

## 1. GitHub 공개 저장소 및 커밋 이력 (외부 AI 독립 감사 가능)

- **Repository:** `https://github.com/heoparang-ship-it/kkachi` (Public)
- **Default Branch:** `claude/project-thread-ma7nse` *(기존 `order_pack/` 34개 파일 무손상 보존, force-push 없음)*
- **핵심 릴리스 커밋:**
  - **v6.0 Lite 플래그십 릴리스 + 외부 AI 감사 가이드:** `179bb53ded587498c138561758ec36e5ca1d4a4f` (`https://github.com/heoparang-ship-it/kkachi/commit/179bb53ded587498c138561758ec36e5ca1d4a4f`)
  - **v5.1 DYNAMIXEL XL330 아카이브 + `.gitignore` 정리:** `daff6b331bf532c623b60a5fdaf409bd029d1b5d` (`https://github.com/heoparang-ship-it/kkachi/commit/daff6b331bf532c623b60a5fdaf409bd029d1b5d`)
- **외부 AI 원클릭 감사 가이드:** `EXTERNAL_AI_AUDIT_GUIDE.md` (`https://github.com/heoparang-ship-it/kkachi/blob/claude/project-thread-ma7nse/EXTERNAL_AI_AUDIT_GUIDE.md`)
- **포함 구성 (`kkachi_droid/`):**
  - `kkachi_droid/v6_lite/` — **플래그십 v6.0 Lite** (CAD 스크립트, 56 STL / 56 STEP / 25 구매품 솔리드, MuJoCo MJCF, IMU-only ONNX `bundle_v6/kkachi_v6.app`, PCA9685 런타임 데몬, BOM CSV 2종, 30단계 한국어 조립 가이드, 11챕터 3D 하드웨어 아틀라스 `atlas_v6/`)
  - `kkachi_droid/v5_open/` — **v5.1 DYNAMIXEL XL330 아카이브** (58 STL / 58 STEP / 30 구매품 솔리드, `bundle_v5/kkachi_v5.app`, `atlas_v5/`)
  - `kkachi_droid/hardware/` — 공용 액추에이터 물리·토크 곡선 모델 (`servo_model.py`, `motor_config.yaml`)
  - `kkachi_droid/design_assets/` — 최종 승인 마스터 컨셉 이미지 2종 (`01_kkachi_droid_final_master.jpg`, `02_kkachi_droid_hero_desk.jpg`)

---

## 2. Executive Summary — 왜 v6.0 Lite인가?

**KKACHI-Droid v6.0 Lite**는 승인된 마스터 디자인의 **2.5등신 치비 비율**(`머리 105.6 mm > 무결점 오트크림 조약돌 몸통 99.6 mm = 1.060×`, 전고 `245.0 mm`, 조립 중량 `444.2 g`)을 그대로 유지하면서도, 기존 DYNAMIXEL XL330 기반 v5.1(`₩953,000`) 대비 **부품비를 83% 절감(`₩154,600`)**하고 **납땜 0회 · M2 드라이버 1개 · 100% 플러그앤플레이 커넥터 조립**을 달성한 보급형 Physical AI 동반자 로봇 설계입니다.

### 핵심 하드웨어 3대 실전 해결책
1. **무공구 전원 분배 (`2× WAGO 221-412` + `XT30` 수컷 18AWG 리드):** Hobbywing UBEC 입력 배선을 납땜·압착 없이 오렌지 레버 클램프로 체결. 배터리 전원 ON/OFF는 몸통 하부 해치 내부 `XT30` 착탈로 처리하여 외피 조약돌 표면에 구멍 0개 유지.
2. **직결 PWM 제어 (`PCA9685` 16채널 보드):** `8× MG92B`(다리 `CH 0..7`) + `6× MG90S`(목·날개·꼬리 `CH 8..13`) + `1× GH-S37D`(`CH 14`, `SK16` 10날 금속 광학 조리개) 총 15채널 3핀 JR/Dupont 플러그를 직결하고, UBEC `5.0V` 출력을 내장 녹색 나사 단자에 고정.
3. **무유격 아이들러 베어링 (`10× MR52ZZ`, `2.0 × 5.0 × 2.5 mm`):** `M2` 볼트(`Ø2.0 mm`)와 반경 유격 `0.00 mm`로 정합되는 `Ø5.15 × 2.6 mm` 압입 시트 + `0.95 mm` 후면 받침 립 적용.

---

## 3. 비용(BOM) 요약 (`BOM_v6_LOWCOST.csv` / `BOM_v6_TEST_KIT_STAGE1.csv`)

| 구성 | 품목 수 | 합계 (KRW) | 핵심 내용 |
|---|---:|---:|---|
| **순수 로봇 하드웨어** (`is_robot_part=true`) | 19 | **`₩154,600`** | `8× MG92B`, `6× MG90S`, `1× GH-S37D`, `Pi Zero 2 WH`, `PCA9685`, `Hobbywing 5.0V 8A UBEC`, `2S 850mAh XT30 LiPo`, `WAGO 221-412`, `MPU6050`, `VL53L0X`, `OV5647(22p)`, `SK16` 금속 아이리스, `USB 스피커/마이크`, `3mm LED`, `MR52ZZ`, `N52 자석`, `M2 볼트/너트`, 점퍼/OTG 키트 |
| **올인원 키트 (All-In)** | 22 | **`₩173,000`** | 순수 로봇 하드웨어 + `USB 2S 밸런스 충전기(₩3,200)` + `M2 정밀 드라이버(₩1,800)` + `4색 700g 미니 필라멘트 번들(₩13,400)` |
| **1단계 입문자 검증 장바구니 (Stage-1 Test Kit)** | 11 | **`₩73,300`** | 전체 주문 전 공차·전장 검증용 (`2× MG92B`, `PCA9685`, `Pi Zero 2 WH`, `32GB MicroSD`, `UBEC`, `WAGO+XT30`, `10× MR52ZZ`, `M2 키트`, `드라이버`, `250g 매트 블랙 스풀`) |
| *(참고)* v5.1 DYNAMIXEL XL330 아카이브 | 26 | `₩953,000` | `18× XL330-M288-T` + `U2D2` + `BNO085` + `VL53L8CX` + `Pi Cam 3` (스페어 포함) |

---

## 4. 디지털 검증 결과 (100% PASS)

### 4.1 CAD 6-Gate + `manifold3d` 1.0 mm 미만 정밀 조립 감사 (`audit_cad_v6_report.json`)
- **Gate 1 (수밀성·DFM·비율):** `56/56` 단일체 수밀 STL & STEP(`47` 로봇 본체 + `9` 소품), 분리 부품 `0`, 전고 `245.0 mm`, 머리 `105.6 mm` / 몸통 `99.6 mm` (`1.0602×`), 총중량 `444.2 g` (`구매품 328.6 g + 출력물 115.6 g`), 무게중심 `[2.16, -0.08, 127.31] mm`.
- **Gate 2 (정적 간섭):** 구매품 간 충돌 `0`, 구매품-출력물 간섭 `0.00 mm³`, 조약돌 외피 침범 `0`.
- **Gate 3 (서보 동축 정합):** `14/14` PWM 모션 서보(`8× MG92B` `31.0 mm / 5.40 mm`, `6× MG90S` `29.0 mm / 5.25 mm`) 동축 오차 `0.000 mm`.
- **Gate 4 (실물 데이터시트 치수):** `25/25` 구매 모듈 100% 실물 규격 정합.
- **Gate 5 (동적 12포즈 스윕):** `12/12` 포즈(`head_roll ±25°`, `neck_pitch ±30°`, 보행, 킥, 인사, 날개 포옹 등) 충돌 `0`.
- **Gate 6 (실제 조립성):**
  - `6.1`: 서보 플랜지 M2 홀 **`15/15`**, 비관통 `MR52ZZ` 아이들러 이어 **`10/10`**.
  - `6.2`: 체결 커넥터·배선 굽힘 공간(`PCA9685` JR/단자, `XT30`, `WAGO` 열림 레버, `Pi Zero` OTG/40p/CSI) **`7/7`** (`0.00 mm³`).
  - `6.3`: `8.2 × 3.2 mm` JR 플러그 통과 배선 슬롯 **`9/9`** (`0.00 mm³`).
  - `6.4`: 접합 STL 쌍 `19/19` 무간섭, 롤러스케이트 휠 클리어런스 `4/4`, 랙 동축 앵커 `2/2`, 배터리 도어 상부 개방 너트 포켓 `2/2`, Pi Zero `58×23 mm` M2.5 스탠드오프 **`4/4`**, `SK16` 레버 포크 결합 확인.
  - `6.5`: `Ø4.5 mm` 드라이버 직진 접근 레이 **`12/12`** (하부 클램쉘 4, 랙 앵커 2, 후면 리드 4, 배터리 도어 2).
  - `6.6`: 3D 선형 조립 삽입 스윕 **`7/7`** (`PCA9685`, `UBEC`, `WAGO`, 랙, `Pi Zero 2 WH`, 상부 돔, 다리 사이 `2S LiPo+XT30` 수직 삽입 `0..88 mm`) = `0.00 mm³`.

### 4.2 1 kHz MuJoCo IMU-Only ONNX 9대 벤치마크 (`verify_v6_report.json`)
- **물리 조건:** 정직한 `5.0V` (`MG92B 0.30 N·m`, `MG90S 0.19 N·m`, `100 RPM`), 가짜 관절 엔코더 없는 순수 **`144D -> 14D` 50 Hz IMU-Only** 정책 (PyTorch와 ONNX 출력 차이 `< 1e-5`, 실측 약 `2.4e-7` — 32비트 소수 반올림 차이이며 0.0은 아님, 8개 스킬 포함).
- **벤치마크 결과 (`9/9 PASS`):**
  1. `stand_push_1N`: 최종 기울기 `0.77°`, 최대 `2.16°`, 피크 토크 `0.1024 N·m`
  2. `onnx_chibi_walk`: 전진 `+203.2 mm`, 최종 기울기 `3.38°`, 피크 토크 `0.2497 N·m` (`열부하 2.9%`)
  3. `onnx_soccer_kick`: 공 이동 `256.9 mm`, 최종 기울기 `0.29°`, 피크 토크 `0.2078 N·m`
  4. `onnx_wing_hug_carry`: 두루마리 `96 ticks` 파지 운반 후 하차 (`8.1 mm`), 피크 토크 `0.1885 N·m`
  5. `onnx_roller_skate_glide`: 스케이트 활주 `+162.5 mm`, 최종 기울기 `0.83°`, 피크 토크 `0.3000 N·m` (`열부하 17.8%`)
  6–9. `onnx_4way_self_righting` (전/후/좌/우 4방향 자가 기립): 전부 PASS (`최종 기울기 0.53° ~ 2.80°`, 피크 `0.3000 N·m`)
- **가상 I2C 루프백 (`deploy_v6_pca9685.py --self-test --loopback-test`):** `120`사이클 `50.03 Hz`, I2C/레지스터 오류 `0`, 평균 연산 `0.378 ms`, `MPU6050` 넘어짐→자가기립 자동 전환 및 `VL53L0X` 책상 낭떠러지 긴급 정지 검증 완료.

---

## 5. 다음 실행 단계 및 실물 제작 시 주의사항 (Honest Caveats)

1. **아직 실물 출력·조립 전 단계:** 모든 검증은 디지털 CAD·MuJoCo·가상 I2C 기준이며, 실제 제작은 **`BOM_v6_TEST_KIT_STAGE1.csv` (`₩73,300`)** 로 먼저 시작하는 것을 권장.
2. **프린터 XY 공차 선행 테스트 출력:** 56개 일괄 출력 전 **`v6_left_shin_mech.stl`** 과 `v6_left_ankle_clevis.stl` 1세트를 먼저 출력해 `MR52ZZ` (`Ø5.15 mm`) 압입, `M2` 캡티브 너트(`4.2 mm`), `MG92B` `31.0 mm` 폭 공차를 확인.
3. **무납땜 SKU 필수 확인 (발주 전 사진·옵션 대조):**
   - `Raspberry Pi Zero 2 WH` (**반드시 핀헤더 장착 `WH`** 모델)
   - `PCA9685` / `GY-521 MPU6050` / `VL53L0X` (**반드시 핀헤더 사전 납땜 완료 옵션**)
   - `OV5647` 미니 카메라 (`22핀 0.5mm` Pi Zero 전용 리본 포함)
   - `Hobbywing UBEC` (**점퍼가 `5.0V`에 꽂혀 있는지 육안 확인**, `6.0V` 금지)
4. **오픈루프 서보 영점 트림 캘리브레이션:** 서보 혼 체결 전 반드시 `deploy_v6_pca9685.py --center-servos` 실행 후 각 채널별 미세 `us` 트림과 회전 방향(`--test-channel 0..14`)을 실측 보정하고, 고토크 스킬(자가 기립·스케이트)은 서보 발열 방지를 위해 연속 반복을 자제할 것.
