# 까치 드로이드 (KKACHI-Droid v5.1) — 왕초보 전용 100% 무가공 플러그 앤 플레이 & 드라이버 1개 완조립 매뉴얼

> **완전 비경험자·입문자를 위한 설계 철학**  
> **KKACHI-Droid v5.1**은 전자공학 경험이 전혀 없는 입문자도 **알리익스프레스(AliExpress) 및 국내 쇼핑몰에서 완제품 부품을 주문**하고, **`stl_print_mm/` 폴더의 3D 프린트 파일(총 58종)을 그대로 출력**한 뒤, **동봉된 M2 드라이버 단 1개와 손가락 압입(끼워 맞추기)**만으로 끝까지 조립해 배터리 플러그만 꽂으면 즉시 움직이도록 설계된 오픈소스 피지컬 AI 컴패니언 로봇입니다.
>
> - **전선 가공 제로 (100% 완제품 커넥터 직결)**: 모든 전원·모터·센서·오디오·LED가 공장에서 커넥터가 장착된 완제품 케이블로만 연결됩니다.
> - **전압 측정·조절 장비 제로 (`5.0V` 고정 점퍼 + 소프트웨어 자동 진단)**: 공장 고정 `5.0V` 점퍼 방식의 `Hobbywing 8A UBEC`를 사용하며, `deploy_v5_dynamixel.py --check-wiring` 명령어가 18개 모터의 입력 전압(`4.6V~5.5V` 안전 범위)과 온도를 화면 표로 자동 검사해 줍니다.
> - **열가공 금속 부품 제로 (`4.2mm` 육각 너트 포켓 + `MR63ZZ` 손가락 압입 베어링)**: 모든 결합부는 3D 프린트 부품의 `4.2 mm` 육각 홈에 `M2 육각 너트(맞변 4.0mm)`를 손으로 쏙 넣고 `Ø2.2 mm` 홀로 M2 볼트를 조이는 방식이며, 관절 반대편 회전축은 `MR63ZZ (3×6×2.5mm)` 미니어처 볼베어링을 손가락으로 눌러 끼워 양단 지지(Double-Supported) 강성을 확보합니다.

---

## 한눈에 보는 KKACHI-Droid v5.1 핵심 제원

| 항목 | 확정 하드웨어 사양 (`cad_v5_manifest.json` & `parts_v5.json` 기준) |
|---|---|
| **전체 크기 및 비율** | 기립 높이 **`246.0 mm`** · 라이카 헤드 폭 **`105.6 mm`** > 오트 크림 조약돌 몸통 폭 **`99.6 mm`** (`1.060x` 정통 2.5등신 치비 비율) |
| **완조립 중량** | 총 **`595.8 g`** (구매 부품 `471.4 g` + 본체 3D 출력물 49종 `124.4 g` / 갓·둥지·두루마리·롤러스케이트 데스크 소품 9종은 별도) |
| **구동 관절 (18+1 자유도)** | **`18× ROBOTIS DYNAMIXEL XL330-M288-T`** (`5.0V` 정격 `0.42 N·m`, `103 RPM`, 18개 전 축 `26.0 mm` 정축 `0.000 mm` 동축 정렬) + 19번째 축 **`GH-S37D` 3.7g 마이크로 PWM 서보** (`SK16` 금속 조리개 구동) |
| **전원 시스템** | **`2S 7.4V 850mAh 35C-45C LiPo`** (`55.0×30.0×15.5 mm`, `XT30` 암 커넥터) + **`Hobbywing 5.0V 8A (15A Peak) UBEC`** (`42.0×22.0×11.5 mm`, `5.0V` 고정 점퍼, 내장 스위치는 `ON` 고정 후 몸통 안에 수납) |
| **두뇌 & 플러그형 센서** | **`Raspberry Pi Zero 2 WH`** (공장 40핀 헤더 장착형) + **`Qwiic / STEMMA QT` 4핀 직결 센서 3종** (`BNO085` 9축 IMU `0x4A`, `VL53L8CX` 8×8 dToF 절벽 감지 `0x29`, `PN532` NFC 갓 인식 `0x24`) |
| **광학 눈 & 사운드** | **`SK16` 10매 금속 기계식 조리개** (`OD 26.0 mm`, `<120 ms` 물리 프라이버시 셔터) + **`Pi Camera Module 3` (AF)** + **초소형 USB 플러그 앤 플레이 스피커·마이크 모듈** + **저항 내장 3mm 에메랄드 LED 모듈** |
| **인터랙티브 3D 아틀라스 & 시뮬레이터** | **3D 하드웨어 아틀라스 (`http://127.0.0.1:8780/`)**: `python3 atlas_v5/serve_atlas.py --port 8780` (88개 실척 STL 11챕터 3D 분해도·실척 전개도·31케이블 하네스·12:1 커넥터 핀아웃·30단계 CAD 도해) · **라이브 50Hz 3D 스튜디오 (`http://127.0.0.1:8765/`)**: `python3 play_kkachi_v5_server.py --port 8765` |

> **조립 전 웹 3D 도감 먼저 열어 보기 (`atlas_v5/`)**  
> 터미널에서 `python3 atlas_v5/serve_atlas.py --port 8780`을 실행하고 브라우저에서 **`http://127.0.0.1:8780/`**을 열면, 이 매뉴얼의 모든 부품·배선·30단계 등각투영 CAD 도해를 마우스로 돌려 보면서 조립할 수 있습니다 (`atlas_v5/data/atlas_manifest.json`과 100% 동기화).

---

## 30단계 빠른 조립 목차 (`01`–`30` · `atlas_v5` 30-Step CAD 도해 1:1 인덱스)

| 단계 | 구분 | 핵심 작업 (웹 3D 아틀라스 `Tab 4` 도해 `01`–`30` 대응) | 본 매뉴얼 상세 / 실행 명령어 |
|:---:|---|---|---|
| **01** | 벤치 세팅 | 서보 1개씩 `ID 1..18` & `4 Mbps` 부여 (`#1~#18` 라벨링) | Phase 3-2 · `--set-id <1..18> --port /dev/ttyACM0` |
| **02** | 벤치 세팅 | `5.0V` UBEC 점퍼 확인 & 18축 혼 영점(`2048`) 정렬 | Phase 3-3 · `--center-horns --port /dev/ttyACM0` |
| **03** | 벤치 준비 | `MR63ZZ` 베어링 8개 손가락 압입 & `4.2mm` 포켓에 `M2` 육각 너트 장착 | Phase 4 공통 기법 |
| **04** | 좌측 다리 | 좌측 TPU 발바닥(`v5_left_foot_oval_tpu.stl`) + 발목 클레비스 + `ID 5` 결합 | Step 4-1 (1~2) |
| **05** | 좌측 다리 | 좌측 정강이(`L=38.60mm`) 체결 & 무릎 `ID 4` 장착 | Step 4-1 (2~3) |
| **06** | 좌측 다리 | 좌측 허벅지(`L=39.25mm`) + 브라스 부싱 + `ID 3` 장착 | Step 4-1 (3~4) |
| **07** | 좌측 다리 | 좌측 고관절 롤(`ID 2`) & 골반 요(`ID 1`) 적층 결합 | Step 4-1 (4) |
| **08** | 좌측 다리 | 좌측 다리 3P X330 데이지 체인 배선 (**Hub Port 2**: `1→2→3→4→5`) | Step 4-1 & Phase 5-1 |
| **09** | 우측 다리 | 우측 TPU 발바닥(`v5_right_foot_oval_tpu.stl`) + 발목 클레비스 + `ID 10` 결합 | Step 4-1 (우측 대칭) |
| **10** | 우측 다리 | 우측 정강이(`L=38.60mm`) 체결 & 무릎 `ID 9` 장착 | Step 4-1 (우측 대칭) |
| **11** | 우측 다리 | 우측 허벅지(`L=39.25mm`) + 브라스 부싱 + `ID 8` 장착 | Step 4-1 (우측 대칭) |
| **12** | 우측 다리 | 우측 고관절(`ID 7`, `ID 6`) 결합 & **Hub Port 3** 배선 (`6→7→8→9→10`) | Step 4-1 & Phase 5-1 |
| **13** | 날개·꼬리 | 좌측 물방울 날개 + 사파이어 밴드 + TPU 그립 (`ID 14, 15`) | Step 4-3 (1) |
| **14** | 날개·꼬리 | 우측 물방울 날개 + 사파이어 밴드 + TPU 그립 (`ID 16, 17`) | Step 4-3 (1) |
| **15** | 날개·꼬리 | 44° 각면 까치 꼬리 + 사파이어 팁 (`ID 18`) | Step 4-3 (2) |
| **16** | 조약돌 몸통 | 하부 오트 크림 보울(`v5_torso_lower_bowl.stl`)에 좌·우 다리(`ID 1, 6`) 결합 | Step 4-2 (1) |
| **17** | 조약돌 몸통 | 4슬롯 전자 랙(`v5_torso_electronics_rack.stl`) 장착 & UBEC(`ON` 고정)·허브·U2D2 슬라이드 | Step 4-2 (2) |
| **18** | 조약돌 몸통 | `X330 6-Port Hub` 별도 `5V PWR IN` + 전 포트(`P1..P6`) 배선 체결 | Phase 5-1 & 5-3 |
| **19** | 조약돌 몸통 | 몸통 코어에 좌·우 날개(`ID 14, 16`) & 꼬리(`ID 18`) 장착 (`P5/P6` 연결) | Step 4-2 (3) & 4-3 |
| **20** | 3축 목 | 3축 이중 지지 짐벌 목(`ID 11, 12, 13` + `MR63ZZ` 2개, **Port 4**) 조립 | Step 4-4 |
| **21** | 라이카 헤드 | 전면 페이스플레이트 · 라이카 배럴 · `SK16` 조리개 · `3mm` 에메랄드 LED 장착 | Step 4-5 (1) |
| **22** | 라이카 헤드 | `GH-S37D` 조리개 포크 레버(`v5_head_iris_lever.stl`) 연결 & `Pi Cam 3` 장착 | Step 4-5 (1~2) |
| **23** | 라이카 헤드 | Qwiic 센서 3종(`0x29`·`0x4A`·`0x24` DIP `1/0`) & USB 스피커+마이크 장착 | Step 4-5 (2) |
| **24** | 라이카 헤드 | 후면 리드(`v5_head_rear_lid.stl`) `Pi Zero 2 WH` + Qwiic SHIM + `22→15p` CSI 연결 | Step 4-5 (3) |
| **25** | 최종 통합 | 헤드-목 결합(`ID 13`) & `GPIO13(Pin 33)`·`GPIO26(Pin 37)`·`5V(Pin 4/6)`·USB OTG 직결 | Step 4-5 (2~3) & Phase 5-2 |
| **26** | 악세서리 | 미니 갓(NFC `NTAG215`)·둥지 독·두루마리·`CLICK!` 롤러스케이트 `Ø6×2mm` N52 자석 압입 | Step 4-6 |
| **27** | 폐쇄 전 진단 | **쉘 닫기 전 필수!** `--check-wiring` 18축 전압/온도·I2C 3종·조리개·LED 전수 진단 | Phase 6-3 · `--check-wiring --port /dev/ttyACM0 --i2c-bus 1` |
| **28** | 외장 마감 | 무결점 오트 크림 상부 돔(`v5_torso_upper_dome.stl`) 4볼트 인터로킹 결합 | Step 4-2 (3) |
| **29** | 외장 마감 | 라이카 헤드 후면 리드(`v5_head_rear_lid.stl`) 4× `M2×8` 마감 | Step 4-5 (3) |
| **30** | 전원·첫 부팅 | 바닥 `57.6×16.2mm` 칸 배터리 삽입 · `XT30` 전원 ON · 도어 마감 · 첫 50 Hz 자율 기립! | Step 4-2 & Phase 6-4 · `--port /dev/ttyACM0 --baud 4000000 --app bundle_v5/kkachi_v5.app` |

---

## Phase 1. 부품 주문 가이드 — 알리익스프레스 정확한 검색어 & 초보자 구매 주의사항

전체 부품 목록과 수량·단가는 같은 폴더의 [`BOM_v5_OPEN_SOURCE.csv`](./BOM_v5_OPEN_SOURCE.csv)에 정리되어 있습니다. 주문 버튼을 누르기 전에 아래 **6가지 옵션 선택 경고**를 반드시 확인하세요!

### 초보자 필수 체크! "절대 잘못된 옵션을 고르지 마세요" (6대 주의사항)

1. **`Raspberry Pi Zero 2 WH` vs `W` (`CMP-01`) — 반드시 끝에 `H`가 붙은 `WH` 모델 구매!**
   - **`WH` (Wireless + Header)**: 공장에서 **40핀 검은색 GPIO 핀헤더가 이미 완벽하게 장착되어 출고**되는 모델입니다. 케이블을 손으로 꽂기만 하면 됩니다.
   - **`W` 단품 구매 절대 금지**: `H`가 없는 `Pi Zero 2 W`는 핀 구멍만 뚫려 있어 점퍼 케이블이나 Qwiic 젠더를 꽂을 수 없습니다. 알리익스프레스 옵션 사진에서 **검은색 40핀 침(핀헤더)이 솟아 있는 `Zero 2 WH` (또는 `With Pre-installed 40Pin Header`)** 옵션을 꼭 확인하세요!
2. **배터리 플러그 규격: `XT30` vs `XT60` (`PWR-01`) — 반드시 노란색 소형 `XT30` 선택!**
   - 몸통 바닥면(두 다리 사이) 2볼트 배터리 도어(`v5_torso_battery_door.stl`, 개구부 `57.6 × 16.2 mm`)와 내부 슬롯(`55.0 × 30.0 × 15.5 mm`)에는 **노란색 소형 `XT30 Female(암)` 방전 플러그 + 흰색 `JST-XH 3핀` 밸런스 충전 플러그**가 달린 `2S 7.4V 850mAh 35C~45C` 미니 리포 배터리가 딱 맞게 들어갑니다.
   - 주의: 드론용 대형 `XT60` 플러그나 빨간색 `T-Plug(딘스)` 모델은 커넥터가 너무 커서 수납되지 않으니 상품명의 **`XT30`** 표기와 가로·세로·두께(`55×30×15mm` 이하)를 꼭 확인하세요.
3. **`Hobbywing 5V/6V 8A UBEC` (`PWR-03` & `PWR-04`) — `5.0V` 점퍼 확인 & 입력 커넥터 어댑터!**
   - 본체 측면에 전압 선택용 작은 점퍼 캡이 있습니다. 수령 즉시 점퍼 캡이 **`5.0V`** 위치에 꽂혀 있는지 눈으로 확인하세요 (`6.0V` 위치에 두면 서보 안전 보호 로직이 토크를 차단합니다!).
   - 알리익스프레스에서 UBEC 구매 시 입력선이 맨선(Bare Wire)인 옵션 대신 **`XT30 Male` 플러그 장착 옵션** 또는 **`JST Red 2핀` 장착 옵션 + `XT30 Male to JST Female 변환 어댑터 케이블` (`PWR-04`)**을 함께 장바구니에 담으면 배터리와 딸깍 꽂아 바로 연결됩니다.
4. **`Pi Camera Module 3` (`OPT-02`) — 반드시 `Pi Zero 전용 22핀-to-15핀 (15cm)` 리본 케이블 포함!**
   - 카메라 박스에 기본 동봉된 양쪽 넓이가 같은 `15핀-15핀` 흰색 케이블은 일반 라즈베리파이 4용이라 `Pi Zero 2 WH`의 좁은 카메라 슬롯에 들어가지 않습니다.
   - 반드시 한쪽이 좁고(`22핀, 폭 11.5mm`) 반대쪽이 넓은(`15핀, 폭 16mm`) 노란색/금색 **`Raspberry Pi Zero 22-Pin to 15-Pin Camera Ribbon Cable (15cm)`**을 함께 구매하세요.
5. **18개 서보 모터 국내 빠른 구매 팁 (`ACT-01`, `BUS-01`, `BUS-02`)**
   - `DYNAMIXEL XL330-M288-T` (18개, 여유분 포함 20개 권장), `ROBOTIS U2D2`, `X330 6-Port Power Hub`, `X330 3P 케이블 세트`는 대한민국 **로보티즈(ROBOTIS) 정품**이므로 알리익스프레스 해외직구보다 **로보티즈 공식 쇼핑몰(e-Shop) 또는 디바이스마트/엘레파츠**에서 주문하면 정가(`26,400원/개`)로 관세 없이 1~2일 만에 훨씬 저렴하고 빠르게 받을 수 있습니다.
6. **`PN532 NFC` 모듈 (`SEN-03`) — 보드 위 초소형 스위치 `I2C` 설정 확인!**
   - 알리익스프레스 `PN532 NFC RFID V3` 모듈에는 작은 2칸짜리 스위치가 있습니다. 보드 앞면에 인쇄된 표(`I2C: CH1=1(ON), CH2=0(OFF)`)대로 손톱으로 밀어 맞추고, `Qwiic-to-4핀 암 듀폰 케이블`(`SEN-04`)을 `VCC / GND / SDA / SCL` 4핀 헤더에 그대로 꽂아 주면 끝납니다.

### 알리익스프레스 부품별 정확한 영문 검색어 요약표

| BOM ID | 부품명 | 알리익스프레스(AliExpress) 정확 검색어 | 필수 확인 옵션 |
|---|---|---|---|
| `ACT-01` | 18축 스마트 서보 (18개) | `ROBOTIS DYNAMIXEL XL330-M288-T` | 국내 로보티즈 공식몰 구매 시 가장 빠르고 저렴 (`M288-T` 모델 확인, `M077-T` 아님!) |
| `ACT-02` | X330 3핀 연장 케이블 팩 | `ROBOTIS X330 3P cable 60mm 100mm 150mm 200mm` | `60mm/100mm/150mm/200mm` 다종 팩 + `U2D2 Convertible X330-EH 3P` 케이블 1개 |
| `ACT-03` | 조리개용 3.7g 마이크로 서보 | `GH-S37D 3.7g micro digital servo 2.54mmJR` | `4.8V-5.0V` 구동, 기본 3핀 `2.54mm` 암 플러그 + 서보 혼/나사 포함 |
| `PWR-01` | 2S 850mAh 미니 배터리 | `2S 7.4V 850mAh 45C LiPo XT30 55x30x15` | 크기 `55×30×15.5mm` 이내, 노란 **`XT30 Female`** + 흰색 `JST-XH 3P` 플러그 |
| `PWR-02` | USB 2S 밸런스 충전기 | `USB 2S 7.4V LiPo balance charger JST-XH 3pin` | 스마트폰 USB 충전기에 꽂고 흰색 3핀만 끼우는 자동 밸런스 충전기 |
| `PWR-03` | 5.0V 8A 스위치 내장 UBEC | `Hobbywing UBEC 5V 6V 8A 15A switch mode BEC` | ON/OFF 스위치 내장, 출력 점퍼 **`5.0V`** 고정, 출력 듀폰 3핀 암 케이블 2가닥 |
| `PWR-04` | XT30 배터리 입력 변환선 | `XT30 male to JST female adapter cable 18AWG` | UBEC 입력 커넥터 규격과 1:1 매칭되는 완제품 `XT30 Male` 변환 어댑터 |
| `BUS-01` | USB-TTL 고속 버스 마스터 | `ROBOTIS U2D2 Dynamixel USB TTL converter` | 정품 `ROBOTIS U2D2` (`48.0×18.0×14.6mm`, Micro-USB 포트) |
| `BUS-02` | X330 6포트 전원·데이터 허브 | `Dynamixel X330 6 port power hub board` | `38.0×18.0×10.0mm`, X330 3핀 포트 6개 + 5V 전원 입력 헤더 내장 |
| `BUS-03` | Micro-USB OTG 2포트 허브 | `Micro USB OTG 2 port hub splitter short 15cm micro USB data cable` | `Pi Zero 2 WH`의 USB 포트 1개를 `U2D2` + `USB 스피커/마이크` 2개로 분기 |
| `BUS-04` | 5V 허브 전원선 + 1핀 점퍼선 | `Dupont 2.54mm male to JST X330 power cable male to female jumper 10cm` | UBEC 5V 출력을 X330 허브에 공급 + `1핀 분리형 암-수(M-F) 10cm 점퍼선` |
| `CMP-01` | 메인 AI 보드 (`WH` 필수!) | `Raspberry Pi Zero 2 WH with pre-installed 40pin header` | 반드시 **40핀 헤더 장착형 `WH`** 선택! (`W` 단품 구매 금지) |
| `CMP-02` | 64GB 고내구성 MicroSD | `SanDisk High Endurance 64GB A2 MicroSD card USB reader` | `A2 / U3` 등급 64GB MicroSD + PC 연결용 USB 리더기 |
| `CMP-03` | 무가공 GPIO Qwiic 어댑터 | `Qwiic SHIM Raspberry Pi STEMMA QT 4 port I2C hub` | GPIO `1~6번 핀`에 그대로 끼우는 `Qwiic Pi SHIM` + `4포트 Qwiic 허브` (또는 4포트 pHAT) |
| `SEN-01` | 9축 자세 센서 (Qwiic) | `BNO085 STEMMA QT Qwiic 9-DOF IMU module` | `4핀 JST-SH 1.0mm` Qwiic 소켓 내장 (`I2C 0x4A`, `25.6×22.7×4.6mm`) |
| `SEN-02` | 8×8 다중구역 거리·절벽 센서 | `VL53L8CX Qwiic STEMMA QT 8x8 ToF sensor module` | `4핀 JST-SH 1.0mm` Qwiic 소켓 내장 (`I2C 0x29`, `23.0×13.5×3.5mm`) |
| `SEN-03` | NFC 리더기 + 갓 태그 스티커 | `PN532 NFC RFID V3 module I2C NTAG215 coin sticker` | 4핀 헤더 장착형 + `NTAG215` 원형 스티커 5매 (`I2C 0x24`) |
| `SEN-04` | 4핀 Qwiic 케이블 3종 세트 | `SH1.0 4 pin Qwiic STEMMA QT cable 50mm 100mm female dupont` | 양쪽 Qwiic `50mm/100mm` 2개 + `Qwiic-to-4핀 암 듀폰 100mm` 1개 |
| `AUD-01` | 초소형 USB 스피커+마이크 | `Mini USB speaker microphone combo module driverless PC Raspberry Pi` | `28.0×20.0×11.0mm` 이하 무드라이버 USB 오디오 일체형 모듈 |
| `LED-01` | 저항 내장 3mm 에메랄드 LED | `3mm green LED module with resistor 2pin female dupont cable` | 저항 내장형 완제품, 끝에 `2핀 2.54mm 암 듀폰` 커넥터 장착 (`10cm`) |
| `OPT-01` | 10매 금속 기계식 조리개 | `SK16 optical iris diaphragm 1-16mm OD 26mm 10 blades` | 외경 정확히 `26.0mm`, 두께 `4.8mm`, 내경 `1~16mm`, 측면 레버 핀 포함 |
| `OPT-02` | 오토포커스 카메라 + 제로 케이블 | `Raspberry Pi Camera Module 3 + Pi Zero 22pin to 15pin camera cable 15cm` | `Camera Module 3` + **`Pi Zero용 22핀-15핀 15cm 리본 케이블`** 필수 |
| `MEC-01` | 미니어처 볼베어링 (10개입) | `MR63ZZ bearing 3x6x2.5mm 10pcs miniature ball bearing` | 내경 `3.0mm` × 외경 `6.0mm` × 두께 `2.5mm` (`MR63ZZ`, 10개 1팩) |
| `MEC-02` | 네오디뮴 원형 자석 (20개입) | `6x2mm N52 neodymium round magnet 20pcs` | 직경 `6.0mm` × 두께 `2.0mm` N52 자석 |
| `MEC-03` | M2 볼트·육각너트·드라이버 박스 | `M2 stainless steel screw hex nut assortment kit M2x6 M2x8 M2x12 M2x16 with screwdriver` | `M2x6/8/12/16` 볼트 + **`M2 육각 너트(맞변 4.0mm)`** + **전용 M2 드라이버 포함** |
| `FIL-01` | 4색 3D 프린터 필라멘트 | `eSUN SUNLU Matte PLA PETG Almond Cream Matte Black Royal Blue TPU 95A 1.75mm` | ① 웜 오트 크림, ② 매트 차콜 블랙, ③ 로열 사파이어 블루, ④ 차콜 TPU 95A/85A |

---

## Phase 2. 3D 프린팅 가이드 — `stl_print_mm/` 전체 58종 색상·수량·인필·출력 방향

모든 출력용 파일은 밀리미터(`mm`) 단위로 100% 수밀(Watertight) 검증을 마친 [`stl_print_mm/`](./stl_print_mm/) 폴더 안에 들어 있습니다. 일반 가정용 FDM 3D 프린터(Bambu Lab A1 mini / P1S, Prusa, Creality 등 `180×180×180 mm` 이상 베드, `0.4 mm` 노즐, `0.16~0.20 mm` 레이어 높이, 벽 3줄 `3 Walls`)에서 그대로 슬라이싱하면 됩니다.

> **광학창·전시용 더미 STL 구분 팁**: 58종 STL 중 `v5_head_iris_blades.stl`, `v5_head_lens_glass.stl`, `v5_head_lens_glint.stl`, `v5_head_aux_glass.stl`, `v5_head_power_led.stl` 5종은 3D 시뮬레이션 렌더링 및 외관 전시 모형용 광학 더미 부품입니다. 실제 카메라(`Pi Cam 3`), 금속 조리개(`SK16`), 거리 센서(`VL53L8CX`), `3mm LED`를 장착할 때는 **렌즈 시야를 가리지 않도록 해당 5개 더미 디스크는 비워 두고 실물 광학 부품을 장착**하세요!

### 2-1. 그룹 A — 웜 오트 크림 (`Warm Oat-Cream Matte PETG / PLA+`, `#D8D0C0`) · 총 5종 (5개 출력)

| 번호 | 정확한 STL 파일명 (`stl_print_mm/`) | 부위 / 역할 | 출력 수량 | 권장 인필 | 베드 안착 방향 및 서포트 가이드 |
|---:|---|---|:---:|:---:|---|
| 1 | `v5_torso_upper_dome.stl` | 조약돌 상부 돔 외장 (무타공 매끈 쉘) | 1 | 40% | 하단 적도 절단면(Rabbet Lip)이 바닥에 닿도록 배치, 내부 보스만 트리 서포트 |
| 2 | `v5_torso_lower_bowl.stl` | 조약돌 하부 보울 외장 (인터로킹 립 + 너트 포켓) | 1 | 40% | 상단 개방부가 위를 향하도록 배치, 하부 다리 소켓 주변 최소 트리 서포트 |
| 3 | `v5_torso_battery_door.stl` | 몸통 바닥면(두 다리 사이) 2볼트 퀵스왑 배터리 해치 도어 (`61.9 × 15.8 × 3.1 mm`) | 1 | 50% | 바깥쪽 곡면 판이 바닥에 닿도록 눕혀 출력 (무서포트) |
| 4 | `v5_prop_nest_dock.stl` | 웜 오트 스톤 책상 둥지 거치대 (Nest Dock) | 1 | 35% | 평평한 바닥면을 베드에 밀착해 무서포트 출력 |
| 5 | `v5_prop_scroll_ivory.stl` | 품에 안는 두루마리 메모지 본체 (`Ø16.5×66mm`) | 1 | 35% | 원통을 수직으로 세우고 `5mm` 브림(Brim) 추가 후 무서포트 출력 |

### 2-2. 그룹 B — 매트 차콜 블랙 (`Matte Charcoal-Black PETG / PLA+`) · 총 40종 (40개 출력)

*(팁: `v5_head_lens_barrel.stl` 및 `*_trim.stl`은 차콜 블랙으로 출력한 뒤 실버 메탈릭 아크릴 마커로 림만 살짝 칠하거나 실버 필라멘트로 출력하면 마스터 포토와 100% 동일한 라이카 감성이 살아납니다. `v5_*_knee_brass_bushing.stl` 역시 골드/브라스 마커 포인트를 주면 더욱 멋집니다.)*

| 번호 | 정확한 STL 파일명 (`stl_print_mm/`) | 부위 / 역할 | 출력 수량 | 권장 인필 | 베드 안착 방향 및 출력 팁 |
|---:|---|---|:---:|:---:|---|
| 6 | `v5_head_front_shell.stl` | 라이카 레인지파인더 메인 헤드 쉘 (`4.2mm` 너트 침니 내장) | 1 | 45% | 후면 개방부(Rear Split)가 바닥에 닿도록 세워 출력 (전면 곡면 최상 품질!) |
| 7 | `v5_head_rear_lid.stl` | 탈착식 후면 리드 (`Pi Zero 2 WH` 슬라이드 레일 내장) | 1 | 45% | 바깥쪽 평평한 후면이 바닥에 닿도록 눕혀 무서포트 출력 |
| 8 | `v5_head_faceplate.stl` | 전면 다크 차콜 리세스 페이스플레이트 | 1 | 55% | 평평한 면을 베드에 완전 밀착해 무서포트 출력 |
| 9 | `v5_head_lens_barrel.stl` | 좌측(정면 기준) 메인 라이카 `2.2mm` 널링 렌즈 배럴 | 1 | 60% | 후면 결합면을 바닥에 두고 원통 수직 출력 (실버 필라멘트/실버 마커 권장) |
| 10 | `v5_head_lens_inner_hood.stl` | 메인 렌즈 내부 계단형 무광 암실 후드 | 1 | 50% | 넓은 플랜지 면을 바닥에 두고 무서포트 출력 |
| 11 | `v5_head_iris_lever.stl` | **`GH-S37D` 서보 혼 ↔ `SK16` 조리개 핀 연결 포크 레버** | 1 | **70%** | 평평한 옆면을 베드에 밀착해 정밀 출력 (`0.16mm` 레이어 권장) |
| 12 | `v5_head_aux_bezel.stl` | 우측(정면 기준) `VL53L8CX` 8×8 ToF 보조 렌즈 베젤 | 1 | 50% | 후면 면을 바닥에 두고 원통 수직 무서포트 출력 |
| 13 | `v5_head_iris_blades.stl` | *(전시 모형용)* 8매 스파이럴 조리개 더미 디스크 | 1 | 40% | 평평하게 눕혀 출력 (실물 `SK16` 금속 조리개 장착 시 본체에는 미장착) |
| 14 | `v5_head_lens_glass.stl` | *(전시 모형용)* 메인 렌즈 더미 디스크 | 1 | 40% | 평평하게 눕혀 출력 (실물 `Pi Cam 3` 촬영 시 시야 확보를 위해 미장착) |
| 15 | `v5_head_lens_glint.stl` | *(전시 모형용)* 눈동자 하이라이트 더미 캡 | 1 | 40% | 평평하게 눕혀 출력 (실물 카메라 구동 시 미장착) |
| 16 | `v5_head_aux_glass.stl` | *(전시 모형용)* 보조 ToF 창 더미 디스크 | 1 | 40% | 평평하게 눕혀 출력 (실물 `VL53L8CX` 적외선 투과를 위해 미장착) |
| 17 | `v5_head_power_led.stl` | *(전시 모형용)* 전면 하단 LED 홀 더미 핀 | 1 | 40% | 평평하게 눕혀 출력 (실물 `3mm 에메랄드 LED` 삽입 시 미장착) |
| 18 | `v5_torso_electronics_rack.stl` | **몸통 중앙 4슬롯 전자부품 카드 가이드 랙** | 1 | 50% | 측면 가이드 레일이 바닥/수직을 향하도록 배치, 서포트 최소 |
| 19 | `v5_torso_neck_collar.stl` | 상단 매립형 목 포켓 라이너 (`5.5×4.0mm` 배선 홀 내장) | 1 | 50% | 하단 원형 면을 바닥에 두고 무서포트 출력 |
| 20 | `v5_neck_pitch_clevis.stl` | 3축 목 하단 요(Yaw) 회전 원형 클레비스 베이스 | 1 | 60% | 평평한 원판 면을 바닥에 밀착해 무서포트 출력 |
| 21 | `v5_neck_roll_bridge.stl` | **3축 목 피치-롤 이중 지지 짐벌 브릿지 (`MR63ZZ` 2석 내장)** | 1 | 60% | 중앙 평판(`bridge_top`)을 기준으로 트리 서포트와 함께 출력 |
| 22 | `v5_wing_left_hub.stl` | 좌측 어깨 원형 허브 (`Ø8.0mm` 중앙 X330 배선 통과 홀) | 1 | 50% | 평평한 원형 링을 바닥에 밀착해 무서포트 출력 |
| 23 | `v5_wing_left_paddle_black.stl` | 좌측 대칭 물방울 날개 메인 패들 | 1 | 40% | 내측 뿌리 면 또는 평탄한 측면을 아래로 두고 트리 서포트 출력 |
| 24 | `v5_wing_right_hub.stl` | 우측 어깨 원형 허브 (`Ø8.0mm` 중앙 X330 배선 통과 홀) | 1 | 50% | 평평한 원형 링을 바닥에 밀착해 무서포트 출력 |
| 25 | `v5_wing_right_paddle_black.stl` | 우측 대칭 물방울 날개 메인 패들 | 1 | 40% | 좌측 날개와 대칭 방향으로 트리 서포트 출력 |
| 26 | `v5_tail_black_bar.stl` | 44° 각면 까치 꼬리 메인 바 + 후면 그로밋 링 | 1 | 30% | 측면 경사면을 바닥에 눕혀 안정적으로 출력 |
| 27 | `v5_left_hip_yaw_yoke.stl` | 좌측 골반 내부 힙 요(`ID 1`) 혼 결합 요크 | 1 | 55% | 평평한 디스크 면을 바닥에 두고 무서포트 출력 |
| 28 | `v5_left_hip_roll_clevis.stl` | 좌측 하복부 힙 롤-피치 너클 하우징 (너트 포켓 내장) | 1 | 55% | 평평한 하우징 상/하면을 바닥에 두고 출력 |
| 29 | `v5_left_thigh_mech.stl` | 좌측 허벅지 역관절 클레비스 (`L=39.25mm`, `MR63ZZ` 시트) | 1 | 55% | 전면 아머 플레이트가 바닥을 향하게 눕혀 출력 |
| 30 | `v5_left_thigh_pivot_trim.stl` | 좌측 허벅지 볼트 헤드 외관 장식 트림 | 1 | 50% | 평평한 뒷면을 바닥에 두고 출력 (실버 포인트 가능) |
| 31 | `v5_left_knee_brass_bushing.stl` | 좌측 무릎 워밍 브라스 부싱 외관 장식 링 | 1 | 55% | 원통 단면을 바닥에 세워 무서포트 출력 (브라스/골드 포인트 가능) |
| 32 | `v5_left_shin_mech.stl` | 좌측 정강이 역관절 클레비스 (`L=38.60mm`, `MR63ZZ` 시트) | 1 | 55% | 전면 아머 플레이트가 바닥을 향하게 눕혀 출력 |
| 33 | `v5_left_shin_screws_trim.stl` | 좌측 정강이 볼트 헤드 외관 장식 트림 | 1 | 50% | 평평한 뒷면을 바닥에 두고 출력 |
| 34 | `v5_left_ankle_clevis.stl` | 좌측 발목 이중 지지 클레비스 (혼 + `MR63ZZ` 시트) | 1 | 55% | 하단 발바닥 결합 평판(`ank_base`)을 바닥에 밀착해 무서포트 출력 |
| 35 | `v5_left_foot_screw_trim.stl` | 좌측 발목 피벗 외관 장식 트림 | 1 | 50% | 평평한 면을 바닥에 두고 출력 |
| 36 | `v5_right_hip_yaw_yoke.stl` | 우측 골반 내부 힙 요(`ID 6`) 혼 결합 요크 | 1 | 55% | 평평한 디스크 면을 바닥에 두고 무서포트 출력 |
| 37 | `v5_right_hip_roll_clevis.stl` | 우측 하복부 힙 롤-피치 너클 하우징 (너트 포켓 내장) | 1 | 55% | 평평한 하우징 상/하면을 바닥에 두고 출력 |
| 38 | `v5_right_thigh_mech.stl` | 우측 허벅지 역관절 클레비스 (`L=39.25mm`, `MR63ZZ` 시트) | 1 | 55% | 전면 아머 플레이트가 바닥을 향하게 눕혀 출력 |
| 39 | `v5_right_thigh_pivot_trim.stl` | 우측 허벅지 볼트 헤드 외관 장식 트림 | 1 | 50% | 평평한 뒷면을 바닥에 두고 출력 |
| 40 | `v5_right_knee_brass_bushing.stl` | 우측 무릎 워밍 브라스 부싱 외관 장식 링 | 1 | 55% | 원통 단면을 바닥에 세워 무서포트 출력 |
| 41 | `v5_right_shin_mech.stl` | 우측 정강이 역관절 클레비스 (`L=38.60mm`, `MR63ZZ` 시트) | 1 | 55% | 전면 아머 플레이트가 바닥을 향하게 눕혀 출력 |
| 42 | `v5_right_shin_screws_trim.stl` | 우측 정강이 볼트 헤드 외관 장식 트림 | 1 | 50% | 평평한 뒷면을 바닥에 두고 출력 |
| 43 | `v5_right_ankle_clevis.stl` | 우측 발목 이중 지지 클레비스 (혼 + `MR63ZZ` 시트) | 1 | 55% | 하단 발바닥 결합 평판을 바닥에 밀착해 무서포트 출력 |
| 44 | `v5_right_foot_screw_trim.stl` | 우측 발목 피벗 외관 장식 트림 | 1 | 50% | 평평한 면을 바닥에 두고 출력 |
| 45 | `v5_prop_gat_black.stl` | 자석식 NFC 한국 전통 미니 갓(Mini-Gat) 본체 (`Ø6×2mm` 자석 홈) | 1 | 35% | 넓은 갓 챙(Brim) 바닥면을 베드에 완전 밀착해 무서포트 출력 |

### 2-3. 그룹 C — 로열 사파이어 블루 (`Royal Sapphire Blue PETG / PLA+`) · 총 7종 (7개 출력)

| 번호 | 정확한 STL 파일명 (`stl_print_mm/`) | 부위 / 역할 | 출력 수량 | 권장 인필 | 베드 안착 방향 및 출력 팁 |
|---:|---|---|:---:|:---:|---|
| 46 | `v5_wing_left_sapphire_band.stl` | 좌측 날개 사파이어 블루 포인트 밴드 | 1 | 50% | 평평한 절단면을 바닥에 밀착해 출력 |
| 47 | `v5_wing_right_sapphire_band.stl` | 우측 날개 사파이어 블루 포인트 밴드 | 1 | 50% | 평평한 절단면을 바닥에 밀착해 출력 |
| 48 | `v5_tail_sapphire_tip.stl` | 까치 꼬리 끝 사파이어 블루 팁 | 1 | 30% | 전면 결합 단면을 바닥에 밀착해 무서포트 출력 |
| 49 | `v5_prop_gat_cord.stl` | 미니 갓 사파이어 블루 갓끈 링 | 1 | 50% | 평평한 링 단면을 바닥에 밀착해 무서포트 출력 |
| 50 | `v5_prop_scroll_band.stl` | 두루마리 메모지 중앙 사파이어 리본 밴드 | 1 | 50% | 원통 단면을 바닥에 세워 무서포트 출력 |
| 51 | `v5_prop_skate_left_frame.stl` | `CLICK!` 탈부착 좌측 인라인 롤러스케이트 프레임 | 1 | 50% | 상단 발판 데크가 위를 향하게 두고 포크 사이만 서포트 출력 |
| 52 | `v5_prop_skate_right_frame.stl` | `CLICK!` 탈부착 우측 인라인 롤러스케이트 프레임 | 1 | 50% | 상단 발판 데크가 위를 향하게 두고 포크 사이만 서포트 출력 |

### 2-4. 그룹 D — 차콜 플렉시블 TPU (`Charcoal Flexible TPU 95A / 85A`) · 총 6종 (8개 출력)

*(주의: 스케이트 바퀴 2종은 앞바퀴·뒷바퀴용으로 각각 **2개씩(총 4바퀴)** 출력하세요!)*

| 번호 | 정확한 STL 파일명 (`stl_print_mm/`) | 부위 / 역할 | 출력 수량 | 권장 인필 | 베드 안착 방향 및 TPU 출력 팁 |
|---:|---|---|:---:|:---:|---|
| 53 | `v5_left_foot_oval_tpu.stl` | 좌측 슬림 스타디움 TPU 충격흡수 발바닥 (너트 포켓 + `CLICK!` 홈) | 1 | 38% | 상단 평면을 베드에 두거나 바닥면 안착, 저속(`35mm/s`) 출력 |
| 54 | `v5_right_foot_oval_tpu.stl` | 우측 슬림 스타디움 TPU 충격흡수 발바닥 (너트 포켓 + `CLICK!` 홈) | 1 | 38% | 좌측과 동일하게 저속(`35mm/s`) 출력 |
| 55 | `v5_wing_left_grip_tpu.stl` | 좌측 날개 끝 두루마리 파지용 미끄럼 방지 TPU 패드 | 1 | 35% | 평평한 부착면을 바닥에 두고 무서포트 출력 |
| 56 | `v5_wing_right_grip_tpu.stl` | 우측 날개 끝 두루마리 파지용 미끄럼 방지 TPU 패드 | 1 | 35% | 평평한 부착면을 바닥에 두고 무서포트 출력 |
| 57 | `v5_prop_skate_left_wheel.stl` | 좌측 롤러스케이트 TPU 바퀴 (`Ø23×7.5mm`) | **2** | 45% | 바퀴 옆면을 바닥에 눕혀 **2개** 출력 (좌측 앞/뒤 바퀴) |
| 58 | `v5_prop_skate_right_wheel.stl` | 우측 롤러스케이트 TPU 바퀴 (`Ø23×7.5mm`) | **2** | 45% | 바퀴 옆면을 바닥에 눕혀 **2개** 출력 (우측 앞/뒤 바퀴) |

---

## Phase 3. 조립 전 필수! 서보 ID (`1..18`) 개별 부여 및 혼 영점(`2048`) 맞추기

> **가장 중요한 왕초보 철칙**: 공장에서 막 꺼낸 새 `XL330-M288-T` 서보 18개는 모두 똑같은 기본 ID(`ID = 1`, 통신속도 `57,600 bps`)로 설정되어 있으며 출력축(혼) 각도도 제각각입니다. **3D 프린트 다리나 목 부품을 나사로 고정하기 전에**, 반드시 책상 위에서 아래 2가지 명령어(`--set-id`, `--center-horns`)로 **번호표(`1~18번`)를 붙이고 모든 서보 혼을 정중앙(`2048` 틱 = `0.000 rad`)에 정렬**해야 합니다!

### 3-1. 책상 위 임시 세팅 (1분 완료)
1. `Hobbywing 5.0V 8A UBEC`의 점퍼가 `5.0V`인지 확인하고 스위치를 `OFF`로 둔 채, 충전된 `2S 7.4V 850mAh` 배터리(`XT30 암`) ↔ `XT30 변환 어댑터` ↔ UBEC 입력을 연결합니다. (책상 위 임시 세팅 단계에서는 UBEC 스위치로 켜고 끕니다.)
2. UBEC의 출력 케이블 1번을 `5V Dupont-to-X330 전원 케이블`(`BUS-04`)을 이용해 `X330 6-Port Power Hub`의 `5V 전원 입력 단자`에 꽂습니다.
3. `ROBOTIS U2D2`의 TTL 포트와 `X330 6-Port Power Hub`의 `Port 1`을 동봉된 `Convertible 3P 케이블`로 연결하고, `U2D2`의 Micro-USB 포트를 컴퓨터(Mac/Windows/Linux) 또는 부팅된 `Pi Zero 2 WH`에 연결합니다 (리눅스 기준 포트명 `/dev/ttyACM0` 또는 `/dev/ttyUSB0`, 맥 기준 `/dev/cu.usbmodem*`).

### 3-2. 서보 1개씩 꽂아 `ID 1 ~ 18` 및 `4 Mbps` 고속 통신 자동 저장 (`--set-id`)
**반드시 허브에 서보를 딱 1개만 연결한 상태**에서 UBEC 스위치를 켜고 아래 명령어를 실행합니다. 설정이 끝나면 마스킹 테이프나 네임펜으로 서보 옆면에 **`#1` ~ `#18` 번호 스티커**를 즉시 붙여 두세요!

```bash
# 서보를 1개만 X330 허브에 꽂고 실행! (공장 기본 57600 bps를 자동 탐색해 새 ID와 4Mbps를 EEPROM에 영구 저장합니다)
python3 deploy_v5_dynamixel.py --set-id 1 --port /dev/ttyACM0

# 1번 서보를 뽑아 '#1' 스티커를 붙인 뒤, 다음 새 서보를 1개만 꽂고 2번부터 18번까지 반복합니다:
python3 deploy_v5_dynamixel.py --set-id 2 --port /dev/ttyACM0
# ... (중략: 3, 4, ..., 17 순서대로 1개씩 실행) ...
python3 deploy_v5_dynamixel.py --set-id 18 --port /dev/ttyACM0
```

#### 18개 서보 ID · 관절 위치 · 제어 모드 · 허브 포트 마스터 매칭표

| 서보 ID | 코드 관절명 (`ACTUATED_JOINTS`) | 한글 장착 위치 | 런타임 제어 모드 | 연결할 `X330 6-Port Hub` 포트 |
|:---:|---|---|---|---|
| **ID 1** | `left_hip_yaw` | 좌측 다리 1축 — 골반 회전(Yaw, 몸통 내부) | Mode 3 (정밀 위치 제어) | **Port 2** (좌측 다리 체인) |
| **ID 2** | `left_hip_roll` | 좌측 다리 2축 — 골반 좌우 기울기(Roll, 몸통 내부) | Mode 3 (정밀 위치 제어) | **Port 2** (좌측 다리 체인) |
| **ID 3** | `left_hip_pitch` | 좌측 다리 3축 — 고관절 앞뒤 굽힘(Pitch) | Mode 3 (정밀 위치 제어) | **Port 2** (좌측 다리 체인) |
| **ID 4** | `left_knee` | 좌측 다리 4축 — 무릎 역관절(`>`) 굽힘 | Mode 3 (정밀 위치 제어) | **Port 2** (좌측 다리 체인) |
| **ID 5** | `left_ankle` | 좌측 다리 5축 — 발목 앞뒤 피치 | Mode 3 (정밀 위치 제어) | **Port 2** (좌측 다리 체인) |
| **ID 6** | `right_hip_yaw` | 우측 다리 1축 — 골반 회전(Yaw, 몸통 내부) | Mode 3 (정밀 위치 제어) | **Port 3** (우측 다리 체인) |
| **ID 7** | `right_hip_roll` | 우측 다리 2축 — 골반 좌우 기울기(Roll, 몸통 내부) | Mode 3 (정밀 위치 제어) | **Port 3** (우측 다리 체인) |
| **ID 8** | `right_hip_pitch` | 우측 다리 3축 — 고관절 앞뒤 굽힘(Pitch) | Mode 3 (정밀 위치 제어) | **Port 3** (우측 다리 체인) |
| **ID 9** | `right_knee` | 우측 다리 4축 — 무릎 역관절(`>`) 굽힘 | Mode 3 (정밀 위치 제어) | **Port 3** (우측 다리 체인) |
| **ID 10** | `right_ankle` | 우측 다리 5축 — 발목 앞뒤 피치 | Mode 3 (정밀 위치 제어) | **Port 3** (우측 다리 체인) |
| **ID 11** | `neck_yaw` | 목 1축 — 고개 좌우 도리도리(Yaw, 상단 목 칼라) | Mode 5 (`350 mA` 유연 순응 제어) | **Port 4** (목 & 헤드 체인) |
| **ID 12** | `neck_pitch` | 목 2축 — 고개 앞뒤 끄덕임(Pitch) | Mode 5 (`350 mA` 유연 순응 제어) | **Port 4** (목 & 헤드 체인) |
| **ID 13** | `head_roll` | 목 3축 — 라이카 헤드 갸우뚱 기울임(Roll `±25°`) | Mode 5 (`350 mA` 유연 순응 제어) | **Port 4** (목 & 헤드 체인) |
| **ID 14** | `wing_left_pitch` | 좌측 날개 1축 — 어깨 앞뒤 스윙(`HOME = +2.30 rad`) | Mode 3 (정밀 위치 제어) | **Port 5** (꼬리 + 좌측 날개) |
| **ID 15** | `wing_left_hug` | 좌측 날개 2축 — 두루마리 안기(Hug) | Mode 5 (`350 mA` 유연 순응 제어) | **Port 5** (꼬리 + 좌측 날개) |
| **ID 16** | `wing_right_pitch` | 우측 날개 1축 — 어깨 앞뒤 스윙(`HOME = +2.30 rad`) | Mode 3 (정밀 위치 제어) | **Port 6** (우측 날개 체인) |
| **ID 17** | `wing_right_hug` | 우측 날개 2축 — 두루마리 안기(Hug) | Mode 5 (`350 mA` 유연 순응 제어) | **Port 6** (우측 날개 체인) |
| **ID 18** | `tail_pitch` | 까치 꼬리 1축 — 44° 꼬리 상하 밸런스 피치 | Mode 5 (`350 mA` 유연 순응 제어) | **Port 5** (꼬리 + 좌측 날개) |

### 3-3. 18개 전체 서보 혼 영점(`2048` 틱 = `0.000 rad`) 일괄 정렬 (`--center-horns`)
라벨을 붙인 18개 서보(`ID 1 ~ 18`)를 모두 데이지 체인으로 `X330 6-Port Power Hub`에 연결한 뒤 아래 명령어를 실행합니다:

```bash
python3 deploy_v5_dynamixel.py --center-horns --port /dev/ttyACM0
```

- 프로그램이 먼저 18개 모든 서보의 공급 전압이 **`4.6V ~ 5.5V` (`5.0V` 정상 범위)**인지 자동으로 검사합니다 (만약 `6.0V` 이상 과전압이면 모터를 보호하기 위해 즉시 정지하고 경고를 띄웁니다!).
- 이어서 손가락이 끼어도 안전한 부드러운 `250 mA` 전류 제한 모드로 **18개 모든 서보의 회전 원판(혼)을 정중앙 `2048` (`0.000 rad`, 혼의 기준 각인선이 서보 본체 중심선과 일직선인 위치)**으로 회전시켜 고정합니다.
- 화면에 `ID 01 ~ ID 18 Now=2048 (+0.0000 rad)` 확인 메시지가 뜨면 (아직 책상 위에 놓여 있는) UBEC의 스위치를 `OFF`로 끄고, 혼 각도가 돌아가지 않도록 주의하며 Phase 4 기계 조립을 시작합니다! (참고: `ID 14`, `ID 16` 날개 피치 서보는 `0.000 rad` 기준 전방 수평 상태에서 부팅 시 자동으로 귀여운 `2.30 rad` 뒤쪽 접힘 자세로 스윕합니다.)

---

## Phase 4. 드라이버 1개 + 손가락 압입(Hand-Press) 단계별 기계 조립

### 공통 조립 기법 2가지 (먼저 읽어 보세요!)
- **육각 너트 포켓 결합법**: 부품 안쪽의 육각형 홈(`맞변 4.2 mm`)에 `M2 육각 너트(맞변 4.0 mm)`를 엄지손가락으로 쏙 밀어 넣으면 너트가 헛돌지 않고 제자리에 붙잡힙니다. 그 상태에서 반대편 `Ø2.2 mm` 구멍으로 M2 볼트를 넣고 드라이버 1개로 조이면 단단하게 체결됩니다.
- **`MR63ZZ` 아이들러 베어링 손가락 압입법**: 피치/롤 관절 클레비스의 서보 혼 반대편 귀(Ear) 안쪽에는 `Ø6.15 × 2.6 mm` 원형 베어링 안착 홈이 파여 있습니다. 여기에 `MR63ZZ (3×6×2.5 mm)` 미니어처 볼베어링을 엄지손가락으로 꾹 눌러 끼운 뒤, 바깥쪽 `Ø2.2 mm` 구멍을 통해 `M2×8` 볼트를 서보 뒷면 중앙 아이들러 탭 홀에 살짝 체결하면 흔들림 없는 **0.000 mm 완전 동축 양단 지지 관절**이 완성됩니다!

---

### Step 4-1. 좌/우 5축 역관절(`>`) 다리 & 발 조립 (`ID 1..5` 좌측 / `ID 6..10` 우측)
*(아래 순서는 좌측 다리 기준이며, 우측 다리 `v5_right_*` + `ID 6..10`도 완전 대칭으로 동일하게 조립합니다.)*

1. **발바닥 + 발목 클레비스 결합**:
   - `v5_left_foot_oval_tpu.stl` 바닥면의 육각 포켓 2곳에 `M2 육각 너트` 2개를 끼우고, 위에 `v5_left_ankle_clevis.stl`을 올린 뒤 `M2×8` 볼트 2개로 체결합니다.
   - `v5_left_ankle_clevis.stl`의 서보 혼 반대편 귀 안쪽(`Ø6.15 mm` 시트)에 **`MR63ZZ` 베어링 1개**를 손가락으로 눌러 끼웁니다.
2. **발목 서보(`ID 5`) & 정강이(`L = 38.60 mm`) 조립**:
   - `v5_left_shin_mech.stl` 하단 슬롯에 **`ID 5` (`left_ankle`)** 서보(`26.0 mm` 축이 좌우 Y방향을 향함)를 끼우고 `M2×8` 볼트와 육각 너트로 고정합니다.
   - `ID 5`의 영점(`2048`) 정렬된 혼과 뒷면 중심축에 `v5_left_ankle_clevis.stl` 양쪽 귀를 벌려 끼운 뒤, 혼 쪽은 로보티즈 기본 M2 혼 나사로, 반대쪽 `MR63ZZ` 베어링 귀는 `M2×8` 아이들러 나사로 체결하고 `v5_left_foot_screw_trim.stl` 장식을 끼웁니다.
   - `ID 5`에 **`100mm` X330 3핀 케이블**을 꽂아 `v5_left_shin_mech.stl`의 `5.5 × 4.0 mm` 매끄러운 배선 채널을 통해 위로 빼냅니다.
3. **무릎 서보(`ID 4`) & 허벅지(`L = 39.25 mm`) 조립**:
   - `v5_left_shin_mech.stl` 상단 반대편 귀 시트에 **`MR63ZZ` 베어링 1개**를 압입합니다.
   - `v5_left_thigh_mech.stl` 하단 슬롯에 **`ID 4` (`left_knee`)** 서보를 장착하고, `ID 5`에서 올라온 `100mm` 케이블을 `ID 4`의 빈 포트에 꽂고 `ID 4`의 다른 포트에는 새 **`100mm` X330 케이블**을 꽂아 허벅지 배선 채널 위로 뽑아 올립니다.
   - `v5_left_shin_mech.stl` 상단 양쪽 귀를 `ID 4` 혼 + 뒷면 축에 동축 결합(`> ` 역관절 형태 확인!)한 뒤 외관 트림인 `v5_left_shin_screws_trim.stl`, `v5_left_knee_brass_bushing.stl`, `v5_left_thigh_pivot_trim.stl`을 장착합니다.
4. **고관절 3축(`ID 3`, `ID 2`, `ID 1`) 조립**:
   - `v5_left_thigh_mech.stl` 상단 귀 시트에 **`MR63ZZ` 베어링 1개**를 압입합니다 (좌측 다리 베어링 총 3개 사용).
   - `v5_left_hip_roll_clevis.stl` 내부에 **`ID 3` (`left_hip_pitch`)** 서보를 고정하고 `v5_left_thigh_mech.stl` 상단 양쪽 귀를 결합합니다 (`ID 4 -> ID 3` `100mm` 케이블 연결).
   - **`ID 2` (`left_hip_roll`)** 서보 혼을 `v5_left_hip_roll_clevis.stl` 상단 스템에 체결하고(`ID 3 -> ID 2` `60mm` 케이블 연결), `ID 2` 서보 상단에 `v5_left_hip_yaw_yoke.stl`을 달아 **`ID 1` (`left_hip_yaw`)** 서보 혼과 결합합니다 (`ID 2 -> ID 1` `60mm` 케이블 연결 + `ID 1`에서 허브로 갈 `100mm` 케이블 연결).
   - **우측 다리**도 동일하게 `v5_right_foot_oval_tpu.stl` ~ `v5_right_hip_yaw_yoke.stl`, **`MR63ZZ` 베어링 3개**, **`ID 10 -> ID 9 -> ID 8 -> ID 7 -> ID 6`** 순서로 완성합니다.

---

### Step 4-2. 오트 크림 조약돌 몸통 & 4슬롯 전자부품 랙 (`v5_torso_electronics_rack.stl` + `v5_torso_battery_door.stl`)

1. **하부 보울에 내부 서보 및 4슬롯 카드 가이드 랙 장착**:
   - `v5_torso_lower_bowl.stl` 내부 골반 마운트에 완성된 좌측 다리(`ID 1`)와 우측 다리(`ID 6`)를 하부 소켓으로 통과시켜 M2 볼트·육각 너트로 고정합니다.
   - 몸통 중앙 통로에 **`v5_torso_electronics_rack.stl`**(4슬롯 전자부품 카드 가이드 랙)을 안착시키고 전면 탭의 M2 홀 + `4.2 mm` 육각 너트 포켓으로 고정합니다.
2. **4대 코어 모듈을 카드 가이드 슬롯에 슬라이드 삽입**:
   - **전면 세로 크래들 슬롯**: **`Hobbywing 5.0V 8A UBEC`** (`42.0 × 22.0 × 11.5 mm`)를 몸통 앞쪽 세로 가이드에 끼웁니다. **`5.0V` 점퍼를 마지막으로 재확인**하고, **UBEC 내장 스위치는 `ON`으로 고정**해 둡니다 (조약돌 외장에 구멍이 하나도 없는 디자인이라 스위치는 몸통 안에 수납되며, 실제 전원 ON/OFF는 아래 배터리 칸에서 `XT30` 플러그를 꽂고 뽑는 방식입니다). UBEC 입력단에는 `XT30 Male 변환 어댑터`(`PWR-04`)를 체결하고, 어댑터의 `XT30 Male` 끝을 아래쪽 배터리 칸으로 늘어뜨려 둡니다.
   - **상단 버스 허브 슬롯 (목 바로 아래)**: **`X330 6-Port Power & Data Hub`** (`38.0 × 18.0 × 10.0 mm`)를 랙 최상단 선반에 밀어 넣고, UBEC 출력선 1번을 `5V Dupont-to-X330 전원 케이블`(`BUS-04`)로 허브 전원 단자에 연결합니다. 허브가 목 근처에 있어 다리·날개·꼬리·목 케이블이 모두 짧게 닿습니다.
   - **중앙 버스 마스터 슬롯**: **`ROBOTIS U2D2`** (`48.0 × 18.0 × 14.6 mm`)를 배터리 칸 바로 위 가운데 선반에 눕혀 밀어 넣은 뒤 `Convertible 3P 케이블`로 `X330 6-Port Hub`의 **`Port 1`**에 연결하고, `U2D2` Micro-USB 포트에는 `15cm Micro-USB 데이터 케이블`(`BUS-03`)을 꽂아 상단 목 통로로 빼 둘 준비를 합니다.
   - **바닥 퀵스왑 배터리 칸 (두 다리 사이)**: 로봇을 옆으로 눕히고, `v5_torso_lower_bowl.stl` 바닥면의 `57.6 × 16.2 mm` 개구부로 **`2S 7.4V 850mAh LiPo 배터리`** (`55.0 × 30.0 × 15.5 mm`)를 **긴 변(`55mm`)이 앞뒤, 두께(`15.5mm`)가 좌우, 높이(`30mm`)가 위아래**가 되도록 세워서 위로 쭉 밀어 넣습니다. 배터리 칸 안쪽의 숨은 너트 포켓 2곳에 `M2 육각 너트`를 손가락으로 넣어 두고, **`v5_torso_battery_door.stl`**을 덮어 `M2×6` 볼트 2개로 잠급니다. 볼트 구멍은 바닥면 안쪽에만 있어 앞·옆·뒤에서는 조약돌 곡면에 구멍이 전혀 보이지 않습니다.
   - **전원 켜고 끄는 법 (중요!)**: 도어를 열고 배터리의 노란색 `XT30 암` 플러그를 어댑터의 `XT30 Male`에 **딸깍 꽂으면 ON**, **뽑으면 OFF**입니다. 보관하거나 충전할 때는 반드시 플러그를 뽑고 배터리를 꺼내 `USB 2S 밸런스 충전기`(`PWR-02`)에 흰색 `JST-XH 3핀`을 꽂아 충전하세요. 몸통 분해는 필요 없고 볼트 2개만 풀면 됩니다.
3. **상부 돔 내부 서보(`ID 14, 16, 18, 11`) 장착 및 클램쉘 결합**:
   - 상부 어깨 내측 마운트에 좌/우 날개 피치 서보 **`ID 14` (`wing_left_pitch`)**, **`ID 16` (`wing_right_pitch`)**을 장착하고, 후면 테일 마운트에 **`ID 18` (`tail_pitch`)**을, 상단 `v5_torso_neck_collar.stl` 아래에 **`ID 11` (`neck_yaw`)**을 장착합니다.
   - Phase 5 배선도에 따라 좌측 다리(`Port 2`), 우측 다리(`Port 3`), 목(`Port 4`), 꼬리+좌측 날개(`Port 5`), 우측 날개(`Port 6`) 케이블을 `X330 6-Port Hub`에 꽂습니다.
   - 목으로 올라갈 3가닥(**① `Port 4`에서 나온 `ID 11 -> ID 12` X330 케이블**, **② `U2D2`에서 나온 `15cm` USB 케이블**, **③ UBEC 출력선 2번에서 연장한 `5.0V + GND` 2가닥 듀폰 점퍼선**)을 `v5_torso_neck_collar.stl`의 `5.5 × 4.0 mm` 배선 통과 홀로 뽑아 올립니다.
   - `v5_torso_upper_dome.stl` 내부 4개 코너 보스에 `M2 육각 너트` 4개를 넣고 `v5_torso_lower_bowl.stl`의 인터로킹 스텝 립(Step Lip) 위에 맞물려 덮은 뒤 하부 카운터보어 홀에서 `M2×12` 볼트 4개로 조여 닫습니다. (외부 표면에 나사 구멍이 단 하나도 노출되지 않는 100% 무결점 조약돌 몸통 완성!)

---

### Step 4-3. 좌/우 대칭 물방울 날개 (`ID 14..17`) & 44° 까치 꼬리 (`ID 18`)

1. **좌/우 날개 조립**:
   - `v5_wing_left_hub.stl`을 좌측 어깨의 `ID 14` 혼에 볼트로 체결하고, 중앙 `Ø8.0 mm` 배선 홀로 **`60mm` X330 케이블**을 통과시켜 **`ID 15` (`wing_left_hug`)** 서보에 꽂습니다.
   - `v5_wing_left_paddle_black.stl`의 밴드 홈에 사파이어 블루 포인트 부품인 `v5_wing_left_sapphire_band.stl`을 끼우고, 날개 안쪽 끝에 미끄럼 방지 `v5_wing_left_grip_tpu.stl`을 장착한 뒤 `ID 15` 서보에 M2 볼트로 고정합니다.
   - 우측 날개도 동일하게 `v5_wing_right_hub.stl`, **`ID 17` (`wing_right_hug`)**, `v5_wing_right_paddle_black.stl`, `v5_wing_right_sapphire_band.stl`, `v5_wing_right_grip_tpu.stl`로 완성합니다.
2. **44° 각면 까치 꼬리 조립**:
   - `v5_tail_black_bar.stl` 끝에 `v5_tail_sapphire_tip.stl`을 끼워 결합한 뒤, 몸통 후면 그로밋 구멍을 통해 `ID 18` (`tail_pitch`) 서보 혼에 M2 볼트로 체결합니다.

---

### Step 4-4. 3자유도(3-DOF) 이중 지지 짐벌 목 (`ID 11, 12, 13`)

1. 상단 목 포켓 안의 `ID 11` (`neck_yaw`) 혼 위에 `v5_neck_pitch_clevis.stl` 원형 베이스를 M2 혼 나사 4개로 고정하고 **`ID 12` (`neck_pitch`)** 서보를 장착합니다 (`ID 11 -> ID 12` `60mm` 케이블 연결).
2. **`v5_neck_roll_bridge.stl`**의 **하단 반대편 Y축 귀(`-Y`)**와 **상단 후면 X축 귀(`-X`)** 두 곳의 `Ø6.15 mm` 시트에 각각 **`MR63ZZ` 베어링 1개씩(총 2개)** 손가락으로 눌러 끼웁니다.
3. `v5_neck_roll_bridge.stl` 하단 양쪽 귀를 `ID 12` 혼 + 반대편 축에 체결하고, `ID 12`에서 나온 **`100mm` X330 케이블** + `U2D2` USB 케이블 + `5.0V/GND` 전원선을 브릿지의 `5.5 × 4.0 mm` 배선 창을 통해 헤드 내부로 여유 있게 뽑아 올립니다 (고개가 좌우 `±25°`, 앞뒤 `±30°` 움직여도 선이 당겨지지 않게 2cm 여유를 둡니다).

---

### Step 4-5. 라이카 레인지파인더 헤드 (`SK16` 조리개 레버 + `Pi Cam 3` + 후면 리드 `Pi Zero 2 WH`)

1. **전면 베젤 및 실물 `SK16` 금속 조리개 + 포크 레버 장착**:
   - `v5_head_front_shell.stl` 전면에 `v5_head_faceplate.stl`을 끼우고, 정면에서 볼 때 **왼쪽(로봇 우안, `-Y`)** 대구경 포트에 `v5_head_lens_barrel.stl`과 `v5_head_lens_inner_hood.stl`을, **오른쪽(로봇 좌안, `+Y`)** 보조 포트에 `v5_head_aux_bezel.stl`을 장착합니다.
   - `v5_head_lens_barrel.stl` 뒤쪽 안착 홈에 실물 **`SK16` 10매 금속 조리개(`OD 26.0 mm`)**를 쏙 집어넣되, 조리개 개폐용 작은 금속 핀이 헤드 바깥쪽 옆면(정면에서 볼 때 왼쪽 끝, 조리개 서보가 놓이는 방향)을 향하게 놓습니다.
   - 바로 옆 마운트에 **`GH-S37D` 3.7g 마이크로 PWM 서보**를 장착하고, 출력한 **`v5_head_iris_lever.stl`**의 U자 포크 슬롯(`3.2 × 2.1 mm`)을 `SK16` 조리개 핀에 걸친 상태로 서보 혼 중앙에 M2 나사로 고정합니다. 손으로 서보 혼을 살살 돌렸을 때 10매 금속 조리개가 부드럽게 여닫히면 완벽합니다!
2. **카메라·센서·스피커·헤드 롤 서보(`ID 13`) 내장**:
   - `SK16` 조리개 바로 뒤 브래킷에 **`Raspberry Pi Camera Module 3`**를 고정합니다 (먼저 카메라 커넥터의 검은색 플라스틱 클립을 손톱으로 1mm 당겨 열고 `15cm Pi Zero용 22핀-to-15핀 리본 케이블`의 넓은 `15핀` 쪽을 꽂아 잠가 둡니다).
   - 우측 보조 베젤(`v5_head_aux_bezel.stl`) 뒤에 **`VL53L8CX` 8×8 ToF 센서**(`0x29`)를, 전면 중앙 아래 핀홀에 **저항 내장 `3mm 에메랄드 LED`**(`LED-01`)를 끼웁니다.
   - 정면에서 볼 때 헤드 오른쪽(`+Y`) 안쪽 칸 아래층에 **초소형 USB 스피커+마이크 모듈**(`AUD-01`)을, 그 바로 위층 수평 선반에 **`Adafruit BNO085` 9축 IMU**(`0x4A`, 칩 면이 위를 향하게 수평 고정)를 놓고, 헤드 천장 바로 아래 중앙에 **`PN532` NFC 리더기**(`I2C` 스위치 `CH1=ON, CH2=OFF` 확인!)를 안착시킵니다.
   - 헤드 하단 중앙에 **`ID 13` (`head_roll`)** 서보를 장착하고 목에서 올라온 `100mm` X330 케이블을 꽂은 뒤, `v5_neck_roll_bridge.stl` 상단 전/후 X축 귀(혼 + 후면 `MR63ZZ` 베어링)와 M2 볼트로 결합합니다.
3. **후면 리드(`v5_head_rear_lid.stl`) + `Raspberry Pi Zero 2 WH` 결합**:
   - **`Raspberry Pi Zero 2 WH`**(40핀 헤더 장착형!)의 `1~6번 핀`에 **`Qwiic Pi SHIM`**(및 4포트 Qwiic 허브)을 위에서 아래로 꾹 눌러 끼우고, Phase 6에서 구운 `64GB MicroSD` 카드를 슬롯에 딸깍 끼웁니다.
   - 카메라 리본 케이블의 좁은 **`22핀` 끝단**을 `Pi Zero 2 WH` 측면 `CAMERA` 슬롯에 꽂아 클립을 잠그고, Phase 5 배선도대로 Qwiic 4핀 케이블 3개, Micro-USB OTG 2포트 허브(`U2D2` + `USB 스피커/마이크`), GPIO 점퍼선(`5V/GND`, `GPIO13` 조리개 서보, `GPIO26` LED)을 모두 꽂습니다.
   - `Pi Zero 2 WH` 보드를 **`v5_head_rear_lid.stl` 안쪽 상/하 카드 가이드 레일**에 옆으로 밀어 넣어 고정합니다.
   - `v5_head_front_shell.stl` 후면 네 모서리의 측면 삽입 침니(Chimney)로 `M2 육각 너트` 4개를 손가락으로 집어넣고, `v5_head_rear_lid.stl`을 덮어 `M2×8` 볼트 4개로 깔끔하게 잠급니다!

---

### Step 4-6. 자석식 데스크 악세서리 3종 (`Mini-Gat` 갓 · `CLICK!` 롤러스케이트 · 두루마리 & 둥지)

1. **자석식 NFC 선비 갓 (`Mini-Gat`)**: `v5_prop_gat_black.stl`에 `v5_prop_gat_cord.stl`을 끼우고, 갓 챙 아래쪽 중앙 홈에 `Ø6×2mm` N52 자석 1~2개와 **`NTAG215` 원형 NFC 스티커 1장**을 붙입니다 (헤드 위에 갓을 얹으면 `PN532`가 즉시 감지해 자동으로 공손한 선비 인사 `scholar_bow` 스킬로 전환됩니다!).
2. **`CLICK!` 스냅온 미니 롤러스케이트**: `v5_prop_skate_left_frame.stl` 및 `v5_prop_skate_right_frame.stl` 하단 포크에 각각 TPU 바퀴 2개씩(`v5_prop_skate_left_wheel.stl` ×2, `v5_prop_skate_right_wheel.stl` ×2)을 넣고 `M2×16` 축 볼트 + `M2 육각 너트`(바퀴가 부드럽게 구르도록 끝에서 반 바퀴만 풀어 유격 유지)로 체결한 뒤 상단 스냅 키에 `Ø6×2mm` 자석을 끼웁니다.
3. **두루마리 메모 & 둥지 독**: `v5_prop_scroll_ivory.stl` 중앙에 `v5_prop_scroll_band.stl`을 끼우고, `v5_prop_nest_dock.stl`을 책상 위에 놓으면 모든 하드웨어 조립이 끝납니다!

---

## Phase 5. 100% 플러그 앤 플레이 전체 배선도 (ASCII 케이블 맵)

### 5-1. 전원 · USB OTG · `X330 6-Port Power Hub` 6개 포트 전체 연결도

```text
====================================================================================================
 [A] 무가공 5.0V 전원 & USB 데이터 토폴로지 (몸통 v5_torso_electronics_rack <-> 헤드 v5_head_rear_lid)
====================================================================================================

  [2S 7.4V 850mAh LiPo] (XT30 암)  (충전 시에는 흰색 JST-XH 3핀을 USB 2S 밸런스 충전기에 연결!)
           │
     (XT30 수 변환 어댑터 케이블: PWR-04)
           ▼
  [Hobbywing 5.0V 8A UBEC] ◄── ★ 필수 확인: 측면 점퍼 캡 = [5.0V] 고정! / 내장 스위치 = ON 고정 (전원 ON/OFF = XT30 플러그 꽂기/뽑기)
      ├──► 출력 케이블 #1 (2.54mm 암) ──► [5V Dupont-to-X330 전원선 (BUS-04)] ──► [X330 6-Port Hub: 5V PWR IN]
      └──► 출력 케이블 #2 (2.54mm 암) ──► [1핀 M-F 점퍼 2가닥] ──► Pi Zero 2 WH [Pin 4 (+5.0V)] & [Pin 6 (GND)]

  [Raspberry Pi Zero 2 WH] ('USB' OTG 데이터 포트 — 주의: 바깥쪽 'PWR IN' 포트가 아닌 안쪽 'USB' 포트!)
           │
     (Micro-USB OTG 2포트 분기 허브: BUS-03)
      ├──► USB 포트 A ──► (15cm Micro-USB 케이블) ──► [ROBOTIS U2D2] (/dev/ttyACM0, 4 Mbps TTL 마스터)
      └──► USB 포트 B ──────────────────────────────► [초소형 USB 스피커 + 마이크 모듈 (AUD-01)]


====================================================================================================
 [B] X330 6-Port Power Hub 전체 6포트 서보 데이지 체인 맵 (deploy_v5_dynamixel.py --check-wiring 1:1 일치)
====================================================================================================

  ┌─────────────────────────────── [ X330 6-Port Power & Data Hub ] ───────────────────────────────┐
  │  [5V PWR IN] ◄── Hobbywing 5.0V 8A UBEC 출력 #1 (빨강 +5.0V / 검정·갈색 GND)                     │
  │                                                                                                │
  │  ● Port 1 (업링크)   ◄── (Convertible 3P 케이블) ── [ROBOTIS U2D2 3P TTL 포트]                   │
  │                                                                                                │
  │  ● Port 2 (좌측 다리) ──(100mm)──► [ID 1: left_hip_yaw] ──(60mm)──► [ID 2: left_hip_roll]        │
  │                            ──(60mm)──► [ID 3: left_hip_pitch] ──(100mm)──► [ID 4: left_knee]   │
  │                            ──(100mm)──► [ID 5: left_ankle]                                     │
  │                                                                                                │
  │  ● Port 3 (우측 다리) ──(100mm)──► [ID 6: right_hip_yaw] ──(60mm)──► [ID 7: right_hip_roll]      │
  │                            ──(60mm)──► [ID 8: right_hip_pitch] ──(100mm)──► [ID 9: right_knee] │
  │                            ──(100mm)──► [ID 10: right_ankle]                                   │
  │                                                                                                │
  │  ● Port 4 (3축 목·헤드) ─(100mm)─► [ID 11: neck_yaw] ──(60mm)──► [ID 12: neck_pitch]             │
  │                            ──(100mm, 목 중앙 통로 통과)──► [ID 13: head_roll]                    │
  │                                                                                                │
  │  ● Port 5 (꼬리+좌날개) ─(60mm)──► [ID 18: tail_pitch] ──(100mm)──► [ID 14: wing_left_pitch]     │
  │                            ──(60mm, 좌측 어깨 허브 홀 통과)──► [ID 15: wing_left_hug]            │
  │                                                                                                │
  │  ● Port 6 (우측 날개) ──(100mm)──► [ID 16: wing_right_pitch]                                     │
  │                            ──(60mm, 우측 어깨 허브 홀 통과)──► [ID 17: wing_right_hug]           │
  └────────────────────────────────────────────────────────────────────────────────────────────────┘
```

### 5-2. `Raspberry Pi Zero 2 WH` 40핀 GPIO 핀 번호 정확 매핑도

`Pi Zero 2 WH` 보드의 MicroSD 슬롯이 **위쪽**을 향하게 세워 보았을 때 40핀 헤더의 정확한 물리 핀 번호(`Pin 1 ~ Pin 40`)입니다. **사용하는 핀은 딱 아래 표시된 핀뿐**이며 나머지는 비워 둡니다!

```text
                  [ MicroSD 슬롯 방향 (보드 상단) ]
            홀수 핀 (안쪽 열)         짝수 핀 (보드 바깥쪽 모서리 열)
           ┌───────────────────┬───────────────────┐
  Qwiic ──►│ 3.3V        Pin 1 │ Pin 2        5V   │◄── GH-S37D 조리개 서보 [빨강 +5V] (1핀 점퍼)
  Qwiic ──►│ GPIO2 (SDA) Pin 3 │ Pin 4        5V   │◄── 5.0V 8A UBEC 출력 #2 [중앙 빨강 +5.0V]
  Qwiic ──►│ GPIO3 (SCL) Pin 5 │ Pin 6       GND   │◄── 5.0V 8A UBEC 출력 #2 [가장자리 검정/갈색 GND] (+ Qwiic GND)
           │ GPIO4       Pin 7 │ Pin 8      GPIO14 │
           │ GND         Pin 9 │ Pin 10     GPIO15 │
           │       ...         │       ...         │  (Pin 7 ~ Pin 32는 아무것도 꽂지 않음!)
           │ GPIO12     Pin 31 │ Pin 32     GPIO12 │
  조리개 ──►│ GPIO13 PWM Pin 33 │ Pin 34      GND   │◄── GH-S37D 조리개 서보 [갈색/검정 GND] (1핀 점퍼)
           │ GPIO19     Pin 35 │ Pin 36     GPIO16 │
    LED ──►│ GPIO26     Pin 37 │ Pin 38     GPIO20 │
    LED ──►│ GND        Pin 39 │ Pin 40     GPIO21 │
           └───────────────────┴───────────────────┘
                  [ CAMERA 22핀 리본 슬롯 방향 (보드 하단) ]
```

#### GPIO 및 Qwiic 커넥터 4단계 직결 체크리스트
1. **`Qwiic / STEMMA QT Pi SHIM` (`Pins 1..6`)**:
   - `Pin 1(3.3V), Pin 3(SDA1), Pin 5(SCL1), Pin 6(GND)` 위치에 `Qwiic Pi SHIM`을 핀 뿌리까지 밀어 끼웁니다 (SHIM 기판 두께가 `0.8 mm`로 얇아 위쪽으로 금색 핀이 `5 mm` 이상 그대로 노출되므로 `Pin 2, 4, 6` 위에 듀폰 커넥터를 겹쳐 꽂을 수 있습니다!).
   - **Qwiic 4핀 케이블 체인 (`SEN-04`)**:
     `Qwiic SHIM / 4포트 Qwiic 허브` ──*(50mm Qwiic 케이블)*──► **`Adafruit BNO085` (`0x4A`)** ──*(50mm Qwiic 케이블)*──► **`VL53L8CX` (`0x29`)** ──*(100mm Qwiic-to-4핀 암 듀폰 케이블)*──► **`PN532 NFC` (`0x24`, `3.3V->VCC, GND->GND, Blue->SDA, Yellow->SCL`)**
2. **메인 보드 `5.0V` 전원 공급 (`Pin 4` & `Pin 6`)**:
   - `Hobbywing 5.0V 8A UBEC`의 두 번째 출력 플러그에서 **중앙 빨간선(`+5.0V`)**을 1핀 점퍼로 **`Pin 4 (5V)`**에, **가장자리 검정/갈색선(`GND`)**을 **`Pin 6 (GND)`** (만약 `Pin 6`이 빡빡하면 바로 옆 **`Pin 9` 또는 `Pin 14 (GND)`** 어디든 동일!)에 꽂습니다.
3. **`GH-S37D` `SK16` 조리개 마이크로 서보 (`Pin 33`, `Pin 2`, `Pin 34`)**:
   - `GH-S37D` 서보의 3핀 암 플러그에 `10cm` 1핀 수-암(M-F) 점퍼선 3가닥을 꽂아 각각 분리한 뒤:
     * **주황/흰색 (PWM 신호선)** ──► **`Pin 33` (`BCM GPIO13`)**
     * **빨간색 (`+5V` 전원선)** ──► **`Pin 2` (`5V`)**
     * **갈색/검정색 (`GND` 접지선)** ──► **`Pin 34` (`GND`, `Pin 33` 바로 맞은편 핀!)**
4. **저항 내장 `3mm` 에메랄드 그린 LED 모듈 (`Pin 37` & `Pin 39`)**:
   - `Pin 37 (BCM GPIO26)`과 `Pin 39 (GND)`는 홀수 열에서 바로 위아래로 붙어 있는 인접 핀(`2.54 mm` 간격)입니다!
   - `LED-01` 모듈의 2핀 암 듀폰 커넥터를 **`+`(양극/신호) → `Pin 37 (GPIO26)`**, **`-`(음극/GND) → `Pin 39 (GND)`** (또는 `Pin 34 / Pin 6`)에 그대로 밀어 꽂으면 완료됩니다.

### 5-3. 전 구간 케이블 실척 길이표 (`50 / 60 / 80 / 100 / 150 mm` · 총 31개 완제품 케이블)

웹 3D 아틀라스 `Tab 3`의 실척 하네스 도면(`atlas_v5/app.js`) 및 `deploy_v5_dynamixel.py`의 `HUB_BRANCH_HINTS`와 1:1로 일치하는 케이블 길이·배선 경로표입니다.

| 계통 | 포트 / 채널 | 구간 (출발 → 도착) | 길이 (mm) | 심선 수 | 사용 BOM 케이블 (전선 가공 제로) |
|---|---|---|:---:|:---:|---|
| **전원 (5.0V 고정)** | `XT30` | `2S 850mAh LiPo (XT30-F)` → `Hobbywing 5.0V 8A UBEC IN` | **`80 mm`** | 2P (`18AWG`) | `PWR-04` XT30 Male-to-UBEC 어댑터 |
| **전원 (5.0V 고정)** | `UBEC OUT 1` | `UBEC 출력 #1` → `X330 6-Port Hub [5V PWR IN 별도 헤더]` | **`100 mm`** | 2P (`2.54→EH`) | `BUS-04` 5V Dupont-to-X330 허브 전원선 |
| **전원 (5.0V 고정)** | `UBEC OUT 2` | `UBEC 출력 #2` → `Pi Zero 2 WH Pin 4 (+5V) & Pin 6 (GND)` | **`100 mm`** | 2P (`Dupont`) | `BUS-04` 1핀 M-F 점퍼 2가닥 |
| **X330 4Mbps 버스** | **`Hub Port 1`** | `ROBOTIS U2D2 3P TTL` → `X330 Hub Port 1 (업링크 마스터)` | **`100 mm`** | 3P (`EH→X330`) | `ACT-02` ROBOTIS Convertible X330-to-EH 3P |
| **X330 4Mbps 버스** | **`Hub Port 2`** | 좌측 다리: `Hub P2 → ID 1` (`100`) → `ID 2` (`60`) → `ID 3` (`60`) → `ID 4` (`100`) → `ID 5` (`100`) | **`100 / 60 / 60 / 100 / 100 mm`** | 3P (`X330`) | `ACT-02` X330 3P 케이블 5개 (좌측 다리 체인) |
| **X330 4Mbps 버스** | **`Hub Port 3`** | 우측 다리: `Hub P3 → ID 6` (`100`) → `ID 7` (`60`) → `ID 8` (`60`) → `ID 9` (`100`) → `ID 10` (`100`) | **`100 / 60 / 60 / 100 / 100 mm`** | 3P (`X330`) | `ACT-02` X330 3P 케이블 5개 (우측 다리 체인) |
| **X330 4Mbps 버스** | **`Hub Port 4`** | 3축 목·헤드: `Hub P4 → ID 11` (`100`) → `ID 12` (`60`) → `ID 13` (`100`, 목 중앙 통로 통과) | **`100 / 60 / 100 mm`** | 3P (`X330`) | `ACT-02` X330 3P 케이블 3개 (목·헤드 체인) |
| **X330 4Mbps 버스** | **`Hub Port 5`** | 꼬리+좌날개: `Hub P5 → ID 18` (`60`) → `ID 14` (`100`) → `ID 15` (`60`, Ø8mm 허브 홀 통과) | **`60 / 100 / 60 mm`** | 3P (`X330`) | `ACT-02` X330 3P 케이블 3개 (꼬리+좌측 날개) |
| **X330 4Mbps 버스** | **`Hub Port 6`** | 우측 날개: `Hub P6 → ID 16` (`100`) → `ID 17` (`60`, Ø8mm 허브 홀 통과) | **`100 / 60 mm`** | 3P (`X330`) | `ACT-02` X330 3P 케이블 2개 (우측 날개 체인) |
| **Qwiic I2C 버스** | `I2C1 (P1/3/5/6)` | `Qwiic SHIM` → `BNO085 (0x4A)` (`50`) → `VL53L8CX (0x29)` (`50`) → `PN532 (0x24)` (`100`) | **`50 / 50 / 100 mm`** | 4P (`JST-SH 1.0`) | `SEN-04` Qwiic 50mm×2 + Qwiic-to-4P Dupont 100mm×1 |
| **헤드 GPIO PWM** | `GPIO13 (Pin 33)` | `Pi Zero 2 WH (Pin 33 / 2 / 34)` → `GH-S37D` 조리개 서보 | **`100 mm`** | 3P (`2.54 Dupont`) | `ACT-03` + `BUS-04` 1핀 M-F 점퍼 3가닥 |
| **헤드 상태 LED** | `GPIO26 (Pin 37)` | `Pi Zero 2 WH (Pin 37 / 39)` → 저항 내장 `3mm` 에메랄드 LED | **`100 mm`** | 2P (`2.54 Dupont`) | `LED-01` 완제품 2P 암 듀폰 리드 |
| **라이카 카메라** | `CSI-2` | `Pi Zero 2 WH (22핀 0.5mm)` → `Pi Camera Module 3 (15핀 1.0mm)` | **`150 mm`** | `22→15P` (`FFC`) | `OPT-02` Pi Zero 전용 `22→15p` 150mm 리본 |
| **USB OTG 데이터** | `USB OTG` | `Pi 'USB' 포트` → `OTG 2포트 허브` (`100`) → `Port A: U2D2` (`150`) / `Port B: USB 오디오` (`직결 40`) | **`100 / 150 / 40 mm`** | 4P (`USB 2.0`) | `BUS-03` OTG 2포트 허브 + 150mm 데이터선 + `AUD-01` 직결 |

### 5-4. 5대 핵심 커넥터 핀별(Pin-by-Pin) 배선 일람표 (웹 아틀라스 `12:1` 도면 기준)

1. **`XT30` 2핀 배터리 커넥터 (`30A` · `2.0mm` 불릿 · D자 역삽 방지)** — 결합: `PWR-01 (AMASS XT30U-F)` ↔ `PWR-04 (AMASS XT30U-M, 80 mm)`
   | 핀 번호 | 신호명 | 전선 색상 / 규격 | 용도 |
   |:---:|---|---|---|
   | **Pin 1 (평면 측)** | `+7.4V BATT (+)` | 빨강 (`18AWG`) | `2S LiPo` 양극 → UBEC 입력 (바닥 해치 내 전원 ON/OFF) |
   | **Pin 2 (둥근 측)** | `GND (−)` | 검정 (`18AWG`) | `2S LiPo` 음극 → UBEC 접지 |

2. **`JST X330 / EH` 3핀 서보 버스 커넥터 (`2.5mm` 피치 · `4 Mbps` Half-Duplex TTL)** — 결합: `18× XL330-M288-T` ↔ `X330 6-Port Hub (P1–P6)` ↔ `U2D2` (`19× ACT-02`, `60 / 100 mm`)
   | 핀 번호 | 신호명 | 전선 색상 | 용도 |
   |:---:|---|---|---|
   | **Pin 1** | `GND` | 검정 | 4Mbps TTL 기준 접지 |
   | **Pin 2** | `+5.0V VDD` | 검정(줄무늬/중앙) | `Hobbywing 5.0V 8A UBEC` 고정 `5.0V` 서보 전원 |
   | **Pin 3** | `DATA (TTL)` | 검정 | Protocol 2.0 반이중 통신선 (`SyncRead`/`SyncWrite`) |

3. **`JST-SH / Qwiic (STEMMA QT)` 4핀 I2C 센서 커넥터 (`1.0mm` 피치 · `3.3V` I2C)** — 결합: `Qwiic SHIM` → `BNO085 (0x4A)` → `VL53L8CX (0x29)` → `PN532 (0x24)` (`SEN-04`, `50 / 50 / 100 mm`)
   | 핀 번호 | 신호명 | 표준 Qwiic 색상 | `PN532` 4핀 헤더 대응 (DIP `CH1=ON, CH2=OFF`) |
   |:---:|---|---|---|
   | **Pin 1** | `GND` | 검정 (Black) | `GND` |
   | **Pin 2** | `+3.3V` | 빨강 (Red) | `VCC (3.3V)` |
   | **Pin 3** | `SDA1 (GPIO2 · Pin 3)` | 파랑 (Blue) | `SDA` |
   | **Pin 4** | `SCL1 (GPIO3 · Pin 5)` | 노랑 (Yellow) | `SCL` |

4. **`2.54 mm Dupont` 3핀 + 2핀 GPIO 직결 커넥터 (`Raspberry Pi Zero 2 WH` 40핀 헤더)** — 결합: `GH-S37D` 조리개 서보 + `LED-01` 에메랄드 LED + `UBEC #2` (`BUS-04`, `100 mm`)
   | Pi 물리 핀 번호 | BCM 신호명 | 전선 색상 | 연결 부품 |
   |:---:|---|---|---|
   | **Pin 33** | `GPIO13 (PWM1)` | 주황/흰색 | `GH-S37D` 조리개 서보 `50 Hz` (`900–2100 us`) PWM 제어 |
   | **Pin 2** | `+5.0V` | 빨강 | `GH-S37D` 조리개 서보 전원 |
   | **Pin 34** | `GND` | 갈색/검정 | `GH-S37D` 조리개 서보 접지 |
   | **Pin 37** | `GPIO26` | 초록 (`+`) | 저항 내장 `3mm` 에메랄드 상태 LED 양극 |
   | **Pin 39** | `GND` | 검정 (`−`) | `3mm` 에메랄드 상태 LED 음극 |
   | **Pin 4 / Pin 6** | `+5.0V / GND` | 빨강 / 검정 | `Hobbywing 5.0V 8A UBEC` 출력 #2 메인 보드 전원 입력 |

5. **`CSI FFC` `22핀 → 15핀` 카메라 리본 커넥터 (`0.5mm` Pi Zero ↔ `1.0mm` Pi Cam 3)** — 결합: `OPT-02` (`150 mm` Pi Zero 전용 변환 리본)
   | 리본 구간 (`15P` 카메라 측 기준) | 신호 그룹 | 장착 방향 주의사항 |
   |:---:|---|---|
   | **Pin 1, 4, 7, 10, 12** | `GND` 차폐선 | 금속 접점이 보드(PCB) 쪽을 향하도록 삽입 후 검은 래치 잠금 |
   | **Pin 2–3, 5–6, 8–9** | `MIPI CSI-2` 2-Lane 데이터 & 클록 | 12MP Sony IMX708 HDR 고속 영상 전송 |
   | **Pin 13–14** | `CAM I2C (SCL / SDA)` | 카메라 오토포커스(PDAF) 제어 |
   | **Pin 15** | `+3.3V CAM` | 카메라 모듈 전원 (일반 `15→15P` 리본은 `Pi Zero 2 WH`에 불가!) |

---

## Phase 6. MicroSD 카드 세팅, `--check-wiring` 배선 자가진단 & 첫 자율 부팅!

### 6-1. PC/Mac에서 5분 만에 MicroSD 카드 굽기
1. 컴퓨터에서 무료 공식 프로그램 **[Raspberry Pi Imager](https://www.raspberrypi.com/software/)**를 실행하고 `64GB MicroSD` 카드를 USB 리더기에 꽂습니다.
2. **장치(Device)**: `Raspberry Pi Zero 2 W` 선택  
   **운영체제(OS)**: `Raspberry Pi OS (other)` → **`Raspberry Pi OS Lite (64-bit)`** 선택  
   **저장소(Storage)**: `64GB MicroSD` 선택
3. **`설정 편집 (Edit Settings)`** 클릭 후:
   - 호스트 이름: `kkachi` (`kkachi.local`로 접속 가능)
   - 사용자 이름 / 비밀번호: `pi` / 원하는 비밀번호 입력
   - 무선 LAN(Wi-Fi): 집 또는 작업실 `2.4GHz` Wi-Fi 이름(SSID)과 비밀번호 입력 (`Pi Zero 2 WH`는 `2.4GHz` Wi-Fi 전용입니다!)
   - 서비스(Services) 탭: **`SSH 사용 (Enable SSH)`** 체크 → 저장 후 **`쓰기(Write)`** 클릭!

### 6-2. 첫 SSH 접속 및 필수 인터페이스·패키지 설치 (1회만 실행)
MicroSD를 `Pi Zero 2 WH`에 꽂고 로봇을 안전한 둥지(`v5_prop_nest_dock.stl`) 위에 올려 둔 뒤 **바닥 배터리 도어 안에서 `XT30` 플러그를 꽂아 전원을 켜고** 약 60초 뒤 컴퓨터 터미널에서 접속합니다:

```bash
ssh pi@kkachi.local
```

접속 후 아래 명령어를 복사해 붙여 넣으면 I2C 센서 버스와 `GPIO13` 하드웨어 PWM이 활성화되고 파이썬 런타임이 설치됩니다:

```bash
# 1. I2C (400kHz) 및 GPIO13 하드웨어 PWM 활성화
sudo raspi-config nonint do_i2c 0
grep -q "pwm-2chan" /boot/firmware/config.txt || echo "dtoverlay=pwm-2chan,pin=13,func=4" | sudo tee -a /boot/firmware/config.txt

# 2. 시스템 라이브러리 및 50Hz ONNX 런타임 필수 패키지 설치
sudo apt-get update && sudo apt-get install -y git python3-pip python3-venv python3-smbus python3-lgpio i2c-tools
mkdir -p ~/kkachi_droid && cd ~/kkachi_droid
python3 -m venv .venv && source .venv/bin/activate
pip install --upgrade pip numpy onnxruntime pyserial smbus2 lgpio
```

이 저장소의 `v5_open/` 폴더(`deploy_v5_dynamixel.py`, `eye_ai_v5.py`, `bundle_v5/kkachi_v5.app`)를 `~/kkachi_droid/v5_open/`으로 복사한 뒤 한 번 재부팅(`sudo reboot`)합니다.

### 6-3. 모터 구동 전 필수! `--check-wiring` 무계측기 배선·전압·센서 일괄 자가진단
재부팅 후 모터에 토크를 넣기 전에 **반드시 아래 진단 명령어를 먼저 실행**하세요!

```bash
cd ~/kkachi_droid/v5_open
source ../.venv/bin/activate

# 1. 소프트웨어 프로토콜 & 120사이클 가상 18축 루프백 자체 검증 (모터 움직이지 않음)
python3 deploy_v5_dynamixel.py --self-test --loopback-test

# 2. 실물 18개 서보(ID 1..18) 전압/온도/각도 + Qwiic 센서 3종 + SK16 조리개 + 에메랄드 LED 실측 진단!
python3 deploy_v5_dynamixel.py --check-wiring --port /dev/ttyACM0 --i2c-bus 1
```

#### 정상 통과 시 화면 확인 포인트 (`exit code 0`):
- **`ID 01` ~ `ID 18`**: 18개 전 행이 `[OK]` 표시와 함께 `Rail = 4.9V ~ 5.1V`, `Temp = 25C ~ 40C`로 출력되는지 확인합니다. (만약 특정 ID가 `[MISSING]`이면 오른쪽에 친절하게 표시되는 `Hub Port 2..6` 힌트를 보고 해당 체인의 커넥터만 다시 딸깍 밀어 끼우세요!)
- **`Qwiic / STEMMA QT 4-Pin Plug-and-Play I2C Sensors`**:
  - `[OK] BNO085 9-DoF IMU @ 0x4A`
  - `[OK] VL53L8CX 8x8 dToF @ 0x29`
  - `[OK] PN532 NFC Reader @ 0x24`
- **`GPIO13 SK16 Metal Iris PWM Sweep`**: 라이카 메인 렌즈 안의 10매 금속 조리개가 `닫힘(900us) → 반개방 → 완전 개방(2100us)`으로 착착 움직이고 전면 에메랄드 LED(`GPIO26`)가 깜빡이면 **100% 배선 합격**입니다!

### 6-4. 드디어 첫 자율 기립 및 50 Hz 피지컬 AI 부팅!
까치 드로이드를 책상 중앙(가장자리에서 30cm 이상 안쪽)에 세워 두고 아래 명령어를 실행합니다:

```bash
# 기본 자율 균형 기립 및 보행 정책 실행 (종료할 때는 Ctrl+C를 누르면 부드럽게 소프트 파킹 후 토크가 해제됩니다!)
python3 deploy_v5_dynamixel.py --port /dev/ttyACM0 --baud 4000000 --app bundle_v5/kkachi_v5.app
```

#### 바로 체험해 볼 수 있는 피지컬 AI 인터랙션 4가지:
1. **부드러운 날개 두루마리 허그**: `--skill wing_hug_deliver` 옵션으로 실행하거나 두루마리(`v5_prop_scroll_ivory.stl`)를 배 앞에 대어 주면 `350 mA` 순응 제어 날개가 부드럽게 감싸 안습니다.
2. **자석식 NFC 선비 갓(`Mini-Gat`) 핫스왑**: 구동 중에 머리 위에 미니 갓(`v5_prop_gat_black.stl`)을 톡 얹으면 `PN532`가 태그를 읽어 즉시 공손한 선비 인사(`scholar_bow`) 동작을 수행한 뒤 기본 모드로 복귀합니다.
3. **4방향 자동 넘어짐 복구 (`Auto-Standup`)**: 로봇이 `48°` 이상 기울어진 채 `250 ms`가 지나면 `BNO085` IMU가 자동으로 넘어짐을 감지해 `standup` 정책으로 스스로 일어나 다시 균형을 잡습니다.
4. **책상 절벽 자동 급제동 (`VL53L8CX` Cliff Brake) & 물리 프라이버시 셔터 (`--privacy-lock`)**: 전방 바닥이 사라지면 전진 속도를 즉시 `vx <= 0`으로 차단하며, `--privacy-lock` 플래그를 주면 `SK16` 10매 금속 조리개가 `900 us` 위치로 완전히 닫혀 카메라를 물리적으로 100% 차폐합니다.

### 6-5. (선택) PC 없이 배터리만 꽂으면 혼자 깨어나는 자동 실행 등록
컴퓨터 SSH 연결 없이 배터리 `XT30` 플러그만 꽂으면 부팅 직후 까치가 스스로 일어나도록 하려면 아래 서비스 등록 명령어를 한 번만 실행해 두세요:

```bash
sudo tee /etc/systemd/system/kkachi-v5.service > /dev/null <<'EOF'
[Unit]
Description=KKACHI-Droid v5.1 50Hz Closed-Loop Physical AI Runtime
After=multi-user.target

[Service]
Type=simple
User=pi
WorkingDirectory=/home/pi/kkachi_droid/v5_open
ExecStart=/home/pi/kkachi_droid/.venv/bin/python /home/pi/kkachi_droid/v5_open/deploy_v5_dynamixel.py --port /dev/ttyACM0 --baud 4000000 --app /home/pi/kkachi_droid/v5_open/bundle_v5/kkachi_v5.app
Restart=on-failure
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable kkachi-v5.service
```

이제 배터리를 충전해 바닥 배터리 칸에 넣고 `XT30` 플러그를 **딸깍 꽂은 뒤 `v5_torso_battery_door.stl`을 닫기만 하면**, 약 45초 뒤 에메랄드 LED가 반짝이며 당신만의 반려 로봇 **까치 드로이드 v5.1**이 눈(금속 조리개)을 뜨고 스스로 자리에서 일어납니다!
