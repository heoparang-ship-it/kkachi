import * as THREE from 'three';
import { STLLoader } from 'three/addons/STLLoader.js';
import { OrbitControls } from 'three/addons/OrbitControls.js';

/* ==========================================================================
   KKACHI-Droid v6.0 Ultra-Low-Cost Interactive Hardware Atlas — Engine
   - Act 1: Three.js WebGL2 loading all 56 B-Rep STLs + 25 bought STLs (81 total)
   - Real-time 3D-projected collision-free SVG hairline callouts w/ paper backing
   - Ghost X-ray shells + 3D dashed projection boxes + 5 live colorways
   - Act 2: 4-Tab Dossier (81 Knolling + ₩155k/₩173k BOM + ₩73.3k Stage-1 /
            10 To-Scale v6 Modules incl. PCA9685 & WAGO 221-412 /
            CH 0..14 Proportional Harness + 5x 12:1 Connectors / 30 Iso Steps)
   ========================================================================== */

const SCALE_MM_TO_THREE = 0.01; // 243 mm -> 2.43 world units

const COLORWAYS = [
  {
    id: 'oat-sapphire',
    label: 'OAT-CREAM / SAPPHIRE · v6.0 ULTRA-LOW-COST (~₩155k)',
    sw1: '#DFD7C8',
    sw2: '#234B9E',
    pebble: '#DFD7C8',
    head: '#17191D',
    black: '#1A1C21',
    accent: '#234B9E',
    wordmark: '#234B9E',
    lensSilver: '#C7C5BE',
    tpu: '#2A2D33',
  },
  {
    id: 'ink-lime',
    label: 'INK / LIME · SMOKE CONCEPT',
    sw1: '#52555A',
    sw2: '#98B254',
    pebble: '#5A5D63',
    head: '#16171A',
    black: '#1B1D21',
    accent: '#7D993A',
    wordmark: '#8EA84B',
    lensSilver: '#C2C4BC',
    tpu: '#25282C',
  },
  {
    id: 'ceramic-cobalt',
    label: 'CERAMIC / COBALT · PORCELAIN CONCEPT',
    sw1: '#EAE7DF',
    sw2: '#2B56C5',
    pebble: '#ECEAE2',
    head: '#1C2230',
    black: '#1E2431',
    accent: '#2B56C5',
    wordmark: '#2B56C5',
    lensSilver: '#D2D3D0',
    tpu: '#2F3440',
  },
  {
    id: 'clay-amber',
    label: 'WARM CLAY / AMBER · TERRACOTTA CONCEPT',
    sw1: '#C5A68C',
    sw2: '#C26629',
    pebble: '#C7A990',
    head: '#231D1A',
    black: '#26201D',
    accent: '#B95E24',
    wordmark: '#C26629',
    lensSilver: '#CFC6B8',
    tpu: '#332B27',
  },
  {
    id: 'slate-oxblood',
    label: 'MATTE SLATE / OXBLOOD · STUDIO CONCEPT',
    sw1: '#7C8187',
    sw2: '#8B2E39',
    pebble: '#82878D',
    head: '#18191D',
    black: '#1D1F24',
    accent: '#8B2E39',
    wordmark: '#8B2E39',
    lensSilver: '#C4C6C9',
    tpu: '#292B30',
  },
];

// Ground-truth 11 Scrollytelling Chapters (+ Chapter 0 Hero) synced to params_v6.py
const CHAPTERS = [
  {
    id: 0,
    railTitle: '히어로 · 까치 v6.0',
    eyebrow: 'KKACHI-DROID v6.0',
    titleHtml: '까치 <em>v6.0.</em>',
    subEn: 'Ultra-Low-Cost Desktop Magpie (~₩155k)',
    desc: '',
    kpis: [],
    camPos: [0.85, 1.38, 8.20],
    camTarget: [0.0, 0.84, 0.0],
    fov: 32,
    explode: 0,
    subExplode: {},
    ghostGroups: [],
    hideGroups: [],
    liftPreset: null,
    wingPose: 'swept',
    callouts: [],
  },
  {
    id: 1,
    railTitle: '01 · ₩15만 까치를 만나다',
    eyebrow: 'CH 01 / 11 · OVERVIEW',
    titleHtml: '₩15만 까치를 <em>만나다.</em>',
    subEn: 'Follow the magpie.',
    desc: '105.6 mm 라이카 헤드와 99.6 mm 무타공 오트 크림 조약돌 몸통의 1.06× 치비 비율. 14+1 PWM 서보와 PCA9685·WAGO 221-412가 Gate-6 실물 조립 0.00 mm³ 간섭으로 수납됩니다.',
    kpis: [
      { v: '245', u: 'mm', l: 'STANDING HEIGHT' },
      { v: '444.2', u: 'g', l: 'ASSEMBLED MASS' },
      { v: '₩154.6k', u: '', l: 'ROBOT PARTS BOM' },
    ],
    camPos: [2.65, 1.62, 5.65],
    camTarget: [-0.32, 1.22, 0.0],
    fov: 32,
    explode: 0,
    subExplode: {},
    ghostGroups: ['torso_upper', 'torso_lower', 'head_shell'],
    hideGroups: [],
    liftPreset: null,
    wingPose: 'swept',
    callouts: [
      { key: 'head_top', pos: [0.5, -22, 232], title: 'LEICA RANGEFINDER HEAD', sub: '105.6 × 63.0 × 51.0 mm · 7개 모듈 내장', side: 'left' },
      { key: 'pebble', pos: [40, 28, 145], title: 'OAT-CREAM RIVER PEBBLE', sub: '99.6 mm 무타공 쉘 · 4슬롯 전자 볼트', side: 'right' },
      { key: 'tail', pos: [-78, 0, 188], title: '44° MAGPIE TAIL', sub: 'CH 13 MG90S 밸런스 피치 + 사파이어 팁', side: 'left' },
      { key: 'legs', pos: [-6, 28.5, 50], title: '8-DOF AVIAN LEGS', sub: '8× MG92B @ 5.0V (0.30 N·m) + MR52ZZ', side: 'right' },
    ],
  },
  {
    id: 2,
    railTitle: '02 · 라이카 헤드를 열다',
    eyebrow: 'CH 02 / 11 · HEAD OPTICS & SENSORS',
    titleHtml: '라이카 헤드를 <em>열다.</em>',
    subEn: 'Open the head.',
    desc: '전면 페이스플레이트와 후면 리드를 열면 SK16 10매 금속 조리개, OV5647 5MP 미니 카메라, VL53L0X 절벽 센서, MPU6050 IMU, USB 오디오, Pi Zero 2 WH가 완제품 커넥터로 직결됩니다.',
    kpis: [
      { v: '7', u: '', l: 'HEAD MODULES' },
      { v: '100%', u: '', l: 'PLUG-AND-PLAY' },
    ],
    camPos: [1.75, 2.42, 3.65],
    camTarget: [-0.22, 2.16, 0.06],
    fov: 30,
    explode: 0,
    subExplode: { head_open: 1.0 },
    ghostGroups: ['head_shell'],
    hideGroups: [],
    liftPreset: null,
    wingPose: 'swept',
    callouts: [
      { key: 'sk16', pos: [54, -22, 217.5], title: 'SK16 METAL IRIS', sub: 'Ø26.0 mm · 10매 블레이드 물리 셔터', side: 'left' },
      { key: 'ov5647', pos: [22.5, -22, 217.5], title: 'OV5647 5MP MINI CAM', sub: 'Pi Zero 전용 22핀 CSI 리본 포함', side: 'left' },
      { key: 'ghs37', pos: [17.5, -44, 217.5], title: 'GH-S37D + FORK LEVER', sub: 'PCA9685 CH 14 (900–2100 µs) 조리개', side: 'left' },
      { key: 'tof', pos: [28, 23.5, 218], title: 'VL53L0X LASER ToF', sub: 'I2C 0x29 · 책상 절벽 자동 급제동', side: 'right' },
      { key: 'mpu', pos: [10, 29, 225], title: 'GY-521 MPU6050 IMU', sub: 'I2C 0x68 · 50Hz IMU-Only AI & 낙상 복구', side: 'right' },
      { key: 'audio', pos: [9, 30, 209], title: 'USB SPEAKER + MIC', sub: 'UAC 1.0 무드라이버 · USB OTG 직결', side: 'right' },
      { key: 'pizero', pos: [-50, 0, 217], title: 'PI ZERO 2 WH', sub: '공장 40핀 헤더 장착형 · 후면 리드 레일', side: 'left' },
    ],
  },
  {
    id: 3,
    railTitle: '03 · 헤드 컴퓨팅 트레이',
    eyebrow: 'CH 03 / 11 · COMPUTE TRAY X-RAY',
    titleHtml: '헤드 <em>컴퓨팅 트레이.</em>',
    subEn: 'The compute tray.',
    desc: '후면 리드 4× 58×23 mm M2.5 스탠드오프에 고정되는 Raspberry Pi Zero 2 WH. 공장 40핀 헤더의 단 8개 핀만 2.54 mm 암-암 듀폰선으로 꽂아 PCA9685·MPU6050·VL53L0X·LED를 직결합니다.',
    kpis: [
      { v: '65×30', u: 'mm', l: 'PI ZERO 2 WH' },
      { v: '8', u: 'pins', l: 'GPIO PINS USED' },
      { v: '3', u: '', l: 'I2C BUS 1 DEVICES' },
    ],
    camPos: [-1.85, 2.92, -2.85],
    camTarget: [0.32, 2.38, -0.14],
    fov: 30,
    explode: 0,
    subExplode: {},
    ghostGroups: ['head_shell', 'head_lid', 'head_optics'],
    hideGroups: [],
    liftPreset: 'compute_tray',
    wingPose: 'swept',
    callouts: [
      { key: 'gpio40', pos: [-23, -18, 284], title: '40-PIN HEADER (WH)', sub: '공장 핀헤더 장착형 필수 (W 단품 금지)', side: 'right' },
      { key: 'i2c1', pos: [-23, 24, 283], title: 'I2C1 SPLITTER (PINS 1/3/5/6)', sub: '3.3V · SDA1 · SCL1 → 0x40 / 0x68 / 0x29', side: 'left' },
      { key: 'led26', pos: [-23, -26, 264], title: 'GPIO26 EMERALD LED', sub: 'Pin 37 (+) · Pin 39 (GND) · 저항 내장', side: 'right' },
      { key: 'pwr5v', pos: [-23, 10, 263], title: '5.0V POWER FEED', sub: 'UBEC 출력 #2 → Pin 4 (+5V) & Pin 9 (GND)', side: 'left' },
      { key: 'csi', pos: [-23, -33, 272], title: '22-PIN CSI FFC', sub: 'OV5647 기본 동봉 0.5mm 좁은 리본', side: 'right' },
      { key: 'otg', pos: [-23, 30, 269], title: 'USB OTG AUDIO', sub: '안쪽 USB 포트 → 미니 USB 스피커+마이크', side: 'left' },
    ],
  },
  {
    id: 4,
    railTitle: '04 · 3축 짐벌 목 & SK16 조리개',
    eyebrow: 'CH 04 / 11 · NECK GIMBAL & SHUTTER',
    titleHtml: '3축 목 &amp; <em>SK16 조리개.</em>',
    subEn: 'Gimbal neck, metal iris.',
    desc: 'MR52ZZ (2×5×2.5 mm) 베어링 2개로 양단 지지되는 3축 MG90S 짐벌 목(CH 8·9·10)과 PCA9685 CH 14 기계식 SK16 조리개가 120 ms 이내에 카메라 눈을 물리적으로 닫습니다.',
    kpis: [
      { v: '±126°', u: '', l: 'NECK YAW ROM' },
      { v: '±25°', u: '', l: 'CURIOUS HEAD ROLL' },
      { v: '<120', u: 'ms', l: 'SK16 PRIVACY SHUTTER' },
    ],
    camPos: [2.35, 2.15, 2.15],
    camTarget: [-0.15, 1.96, 0.0],
    fov: 30,
    explode: 0,
    subExplode: {},
    ghostGroups: ['head_shell', 'head_lid', 'torso_upper'],
    hideGroups: [],
    liftPreset: null,
    wingPose: 'swept',
    callouts: [
      { key: 'nyaw', trackPart: 'neck_yaw_mg90s', pos: [6, 0, 161], title: 'CH 08 · NECK YAW (MG90S)', sub: '±126° · 29.0 mm 동축 정렬 · 0.19 N·m', side: 'right' },
      { key: 'npitch', trackPart: 'neck_pitch_mg90s', pos: [-4, 0, 186.5], title: 'CH 09 · NECK PITCH (MG90S)', sub: '−39° .. +47° · MR52ZZ 양단 지지', side: 'left' },
      { key: 'hroll', trackPart: 'head_roll_mg90s', pos: [1, 0, 212], title: 'CH 10 · HEAD ROLL (MG90S)', sub: '±25° 호기심 갸우뚱 · 12자세 충돌 0건', side: 'left' },
      { key: 'iris14', trackPart: 'sk16_metal_iris', pos: [33, -22, 217.5], title: 'CH 14 · SK16 METAL IRIS', sub: 'GH-S37D (900~2100 µs) · 100% 물리 차폐', side: 'right' },
    ],
  },
  {
    id: 5,
    railTitle: '05 · 조약돌 몸통 4슬롯 볼트',
    eyebrow: 'CH 05 / 11 · CENTRAL ELECTRONICS VAULT',
    titleHtml: '조약돌 속 <em>4슬롯 볼트.</em>',
    subEn: 'Power & PWM in the pebble.',
    desc: '외부 구멍과 노출 볼트가 단 하나도 없는 오트 크림 조약돌 내부. Ø5.2 mm +Z 접근홀로 고정되는 v6_torso_electronics_rack에 PCA9685(+20mm JR 플러그), UBEC, WAGO 221, 2S LiPo가 0.00 mm³ 간섭으로 수납됩니다.',
    kpis: [
      { v: '4', u: '', l: 'TORSO VAULT MODULES' },
      { v: '15', u: 'ch', l: 'PCA9685 PLUG-IN PWM' },
    ],
    camPos: [2.75, 1.55, 2.55],
    camTarget: [-0.18, 1.32, 0.06],
    fov: 30,
    explode: 0,
    subExplode: {},
    ghostGroups: ['torso_upper', 'torso_lower', 'torso_door', 'wings'],
    hideGroups: [],
    liftPreset: null,
    wingPose: 'swept',
    callouts: [
      { key: 'wago', pos: [28, 0, 159.5], title: '2× WAGO 221-412 BAY', sub: '26×18.8×8.5 mm · 주황 레버 원터치 결선', side: 'right' },
      { key: 'pca', pos: [27.5, -24, 140.5], title: 'PCA9685 16CH PWM', sub: '62×25.4×13 mm · I2C 0x40 · 초록 단자대', side: 'left' },
      { key: 'ubec', pos: [43.2, 0, 133.5], title: '5.0V 8A UBEC', sub: '42×22×11.5 mm · 5.0V 고정 점퍼 · 15A Peak', side: 'right' },
      { key: 'batt', pos: [2.0, 0, 111.5], title: '2S 850mAh LiPo', sub: '55×30×15.5 mm · 하단 원터치 배터리 칸', side: 'left' },
    ],
  },
  {
    id: 6,
    railTitle: '06 · 하단 원터치 배터리 해치',
    eyebrow: 'CH 06 / 11 · UNDERSIDE QUICK-SWAP BAY',
    titleHtml: '하단 원터치 <em>배터리 해치.</em>',
    subEn: 'The battery bay.',
    desc: '두 다리 사이 바닥면 57.6×16.2 mm 개구부로 2S 850mAh 배터리를 세워 넣고 M2 볼트 2개로 닫습니다. 몸통을 열지 않고 노란 XT30 플러그 탈착만으로 전원을 켜고 끕니다.',
    kpis: [
      { v: '55×30×15.5', u: 'mm', l: '2S 850mAh LIPO' },
      { v: '57.6×16.2', u: 'mm', l: 'UNDERSIDE PASS-THROUGH' },
      { v: '2', u: '', l: 'M2×6 HATCH SCREWS' },
    ],
    camPos: [2.35, 0.78, 3.15],
    camTarget: [-0.20, 0.88, 0.04],
    fov: 31,
    explode: 0,
    subExplode: {},
    ghostGroups: ['torso_lower', 'torso_upper'],
    hideGroups: [],
    liftPreset: 'battery_drop',
    wingPose: 'swept',
    callouts: [
      { key: 'lipo_drop', pos: [2, 0, 53.5], title: '2S 7.4V 850mAh LiPo', sub: '48 g · 35C~45C · 세로 수직 삽입', side: 'right' },
      { key: 'xt30', pos: [28, 0, 60], title: 'XT30 ON/OFF PLUG', sub: '노란 XT30 꽂기 = ON / 뽑기 = OFF (XT60 불가)', side: 'right' },
      { key: 'door_drop', pos: [2, 0, 26], title: 'v6_torso_battery_door', sub: '75.78×15.90×13.11 mm · 오픈탑 너트 포켓 · M2×6 2개', side: 'right' },
      { key: 'clean_shell', pos: [48, 30, 128], title: 'HOLE-FREE PEBBLE', sub: '전·측·후면 나사·스위치 구멍 제로', side: 'left' },
    ],
  },
  {
    id: 7,
    railTitle: '07 · WAGO 221 & PCA9685 전원',
    eyebrow: 'CH 07 / 11 · TOOL-FREE POWER & PWM STACK',
    titleHtml: 'WAGO 221 &amp; <em>PCA9685.</em>',
    subEn: 'Snap-lever power, 15ch PWM.',
    desc: 'WAGO 221-412 주황색 레버 2개로 XT30과 UBEC 입력을 5초 만에 결선하고, UBEC 5.0V 출력 #1은 PCA9685 초록 단자대에 M2 드라이버로 고정해 15개 서보에 8A(피크 15A)를 안정 공급합니다.',
    kpis: [
      { v: '5.0', u: 'V', l: 'FIXED JUMPER RAIL' },
      { v: '2×', u: '', l: 'WAGO 221-412 LEVERS' },
      { v: '15', u: 'ch', l: 'PCA9685 @ 0x40' },
    ],
    camPos: [2.55, 1.85, 3.15],
    camTarget: [-0.15, 1.48, 0.24],
    fov: 31,
    explode: 0,
    subExplode: {},
    ghostGroups: ['torso_upper', 'torso_lower', 'torso_door', 'wings'],
    hideGroups: [],
    liftPreset: 'power_stack',
    wingPose: 'swept',
    callouts: [
      { key: 'wago_l', pos: [63, 0, 190], title: '2× WAGO 221-412', sub: '레버 올리고 XT30 + UBEC 맨선 끼워 닫기!', side: 'right' },
      { key: 'pca_l', pos: [78, -22, 153], title: 'PCA9685 16CH PWM (0x40)', sub: '초록 V+/GND 단자대 + CH 0..14 3핀 직결', side: 'left' },
      { key: 'ubec_l', pos: [99, 0, 134], title: 'HOBBYWING 5.0V 8A UBEC', sub: '5.0V 점퍼 고정 (6.0V 금지) · 내장 스위치 ON', side: 'right' },
      { key: 'rack_l', pos: [14, 0, 134], title: '4-SLOT TORSO RACK', sub: 'Ø5.2mm +Z 접근홀(48.0, ±10.5) 선체결 후 드롭인', side: 'left' },
    ],
  },
  {
    id: 8,
    railTitle: '08 · 1축 C-아치 날개 & 44° 꼬리',
    eyebrow: 'CH 08 / 11 · EXPRESSIVE APPENDAGES',
    titleHtml: 'C-아치 날개 &amp; <em>44° 꼬리.</em>',
    subEn: 'Three expressive axes.',
    desc: '비용과 무게를 줄인 1축 대칭 C-아치 물방울 날개(CH 11·12)와 44° 각면 까치 꼬리(CH 13). HOME(+2.25 rad)에서는 몸통 옆선에 밀착되고, 허그(+0.10 rad)에서는 내측 TPU 패드가 90 mm 두루마리를 부드럽게 감쌉니다.',
    kpis: [
      { v: '2 + 1', u: '', l: 'WING + TAIL MG90S' },
      { v: '+1.10', u: 'rad', l: '1500 µs MOUNT NEUTRAL' },
    ],
    camPos: [-2.75, 1.68, 3.05],
    camTarget: [0.15, 1.38, -0.05],
    fov: 31,
    explode: 0,
    subExplode: {},
    ghostGroups: ['torso_upper'],
    hideGroups: [],
    liftPreset: null,
    wingPose: 'hug',
    callouts: [
      { key: 'wpitch', trackPart: 'left_wing_pitch_mg90s', pos: [-8, 26, 142], title: 'CH 11 / 12 · WING PITCH', sub: 'MG90S 29.0mm 동축 · HOME +2.25 / HUG +0.10', side: 'right' },
      { key: 'wgrip', trackPart: 'v6_wing_left_sapphire_band', pos: [52, 46, 138], title: 'C-ARCH TPU GRIP + SAPPHIRE', sub: '90 mm 메모 두루마리 0간섭 안정 파지', side: 'right' },
      { key: 'tail13', trackPart: 'v6_tail_sapphire_tip', pos: [-78, 0, 186], title: 'CH 13 · 44° MAGPIE TAIL', sub: 'MG90S (−72°..+60°) · 후면 낙상 자가 기립', side: 'left' },
    ],
  },
  {
    id: 9,
    railTitle: '09 · 8축 동축 MG92B 두 다리',
    eyebrow: 'CH 09 / 11 · COAXIAL REVERSE-ANGLED LEGS',
    titleHtml: '8축 동축 MG92B, <em>두 다리.</em>',
    subEn: 'Eight servos, zero radial play.',
    desc: '힙 요(Yaw)를 덜어내어 더 슬림해진 4자유도×2 역관절(>) 다리. 8개 MG92B가 31.0 mm 정축에 5.40 mm 오프셋으로 0.00 mm 동축 정렬되며, 반대편 귀마다 MR52ZZ (2×5×2.5 mm) 베어링을 압입해 M2 볼트 유격이 0.00 mm입니다.',
    kpis: [
      { v: '36.35', u: 'mm', l: 'THIGH & SHIN LINK' },
      { v: '0.30', u: 'N·m', l: 'MG92B @ 5.0V (±1.0°)' },
      { v: '10×', u: '', l: 'MR52ZZ (8 MOUNTED + 2 SPARE)' },
    ],
    camPos: [2.85, 0.72, 2.95],
    camTarget: [-0.26, 0.58, 0.0],
    fov: 30,
    explode: 0,
    subExplode: {},
    ghostGroups: ['torso_lower'],
    hideGroups: [],
    liftPreset: null,
    wingPose: 'swept',
    callouts: [
      { key: 'hroll', pos: [-8.0, 24.5, 118.4], title: 'CH 0 / 4 · HIP ROLL', sub: '±35.5° · 조약돌 적도 내부 완전 수납', side: 'right' },
      { key: 'hpitch', pos: [10.4, 29.8, 76.8], title: 'CH 1 / 5 · HIP PITCH', sub: '−96°..+77° · L = 36.35 mm 허벅지', side: 'right' },
      { key: 'knee', pos: [-18.0, 29.8, 48.65], title: 'CH 2 / 6 · KNEE (>)', sub: '−89°..+66° · 3.55mm 비관통 MR52ZZ 귀', side: 'left' },
      { key: 'ankle', pos: [5.0, 29.8, 20.5], title: 'CH 3 / 7 · ANKLE', sub: '±66° · L = 36.35 mm 정강이 · 9.0×4.2mm 슬롯', side: 'right' },
      { key: 'sole', pos: [26, 29.8, 3], title: 'OVAL TPU 85A SOLE', sub: '70.0 × 42.0 × 5.5 mm · CLICK! 자석 홈', side: 'left' },
    ],
  },
  {
    id: 10,
    railTitle: '10 · 전체 81개 부품 분해도',
    eyebrow: 'CH 10 / 11 · COMPLETE 81-PART EXPLOSION',
    titleHtml: '전체 <em>분해도.</em>',
    subEn: 'Up, and apart.',
    desc: '56종 수밀 단일 바디 3D 프린트 부품과 25개 실척 기성 모듈 전체를 수직·방사형으로 전개합니다. 드래그하여 모든 내부 슬롯과 캡티브 M2 너트 포켓 배치를 자유롭게 돌려 보세요.',
    kpis: [
      { v: '81', u: '', l: 'TOTAL PARTS (56+25)' },
      { v: '₩154.6k', u: '', l: 'PURE ROBOT BOM' },
    ],
    camPos: [4.35, 2.35, 7.25],
    camTarget: [-0.25, 1.56, 0.0],
    fov: 34,
    explode: 1.0,
    subExplode: {},
    ghostGroups: [],
    hideGroups: [],
    liftPreset: null,
    wingPose: 'swept',
    callouts: [
      { key: 'ex_head', trackPart: 'v6_head_front_shell', pos: [20, 0, 285], title: 'LEICA HEAD SUB-ASSEMBLY', sub: '12종 STL + SK16·OV5647·IMU·ToF·Pi Zero 2 WH', side: 'right' },
      { key: 'ex_neck', pos: [1, 0, 236], title: '3-DOF GIMBAL NECK', sub: 'CH 8·9·10 (MG90S) + 2× MR52ZZ', side: 'left' },
      { key: 'ex_torso', pos: [48, 0, 156], title: 'PEBBLE CLAMSHELL & 4-SLOT VAULT', sub: 'PCA9685 · UBEC · WAGO 221-412 · 2S LiPo', side: 'right' },
      { key: 'ex_wings', pos: [0, 122, 162], title: '1-DOF WINGS & 44° TAIL', sub: 'CH 11·12·13 (MG90S) · 사파이어 블루 포인트', side: 'right' },
      { key: 'ex_legs', pos: [0, -75, 40], title: 'COAXIAL 8-DOF LEGS', sub: 'CH 0..7 (MG92B) + 6× MR52ZZ + TPU 발바닥', side: 'right' },
    ],
  },
  {
    id: 11,
    railTitle: '11 · 다시 두 발로 (IMU-Only AI)',
    eyebrow: 'CH 11 / 11 · READY TO BUILD',
    titleHtml: '다시 <em>두 발로.</em>',
    subEn: 'Back on its feet.',
    desc: '엔코더 치팅 없이 MPU6050 IMU + 이전 명령(144D→14D)만으로 정직한 5.0V MG92B(0.30 N·m / ±1.0° 백래시)를 제어합니다. 아래 도감 탭에서 ₩7.3만 1단계 테스트 카트부터 30단계 조립까지 확인하세요.',
    kpis: [
      { v: '14 + 1', u: '', l: 'PWM CHANNELS (0..14)' },
      { v: '144D→14D', u: '', l: 'IMU-ONLY 50 Hz ONNX' },
      { v: '115.6', u: 'g', l: 'PRINTED ROBOT PARTS' },
    ],
    camPos: [1.45, 1.42, 6.20],
    camTarget: [-0.28, 1.15, 0.0],
    fov: 31,
    explode: 0,
    subExplode: {},
    ghostGroups: [],
    hideGroups: [],
    liftPreset: null,
    wingPose: 'swept',
    callouts: [],
  },
];

// ==========================================================================
// TAB 2 DATA: 10 REAL v6.0 MODULES TO EXACT PHYSICAL SCALE (mm)
// ==========================================================================
const SCALE_MODULES_PX_PER_MM = 3.8; // 50 mm = 190 px

const BOARDS_DATA = [
  {
    id: 'pi_zero_2wh',
    code: 'CMP-01',
    name: 'RASPBERRY PI ZERO 2 WH',
    nameKo: '메인 AI 보드 (공장 40핀 헤더 장착형)',
    w: 65.0,
    h: 30.0,
    t: 11.5,
    mass: '12.0 g',
    voltage: '5.0 V (Pin 4/9)',
    iface: '40-Pin GPIO (8 Pins Used) · 22p CSI · USB OTG · Wi-Fi',
    addr: 'HOST SBC · 50 Hz IMU-ONLY AI',
    location: 'v6_head_rear_lid.stl 4× 58×23 mm M2.5 스탠드오프',
    plug: '공장 장착 40핀 헤더에 2.54mm 암 듀폰 점퍼 직접 꽂기',
    note: '반드시 끝에 H가 붙은 WH 모델 구매! Bare W 단품은 40핀 헤더가 없어 무가공 조립 불가.',
    kind: 'pi_zero',
  },
  {
    id: 'pca9685',
    code: 'BUS-01',
    name: 'PCA9685 16CH PWM BOARD',
    nameKo: '16채널 12비트 I2C 서보 드라이버 (완조립)',
    w: 62.0,
    h: 25.4,
    t: 13.0,
    mass: '12.0 g',
    voltage: '3.3 V Logic / 5.0 V Terminal',
    iface: 'I2C (0x40) · 16×3P JR Headers · Green V+/GND Terminal',
    addr: 'I2C @ 0x40 · CH 0..14',
    location: 'v6_torso_electronics_rack.stl 중앙 메인 슬롯',
    plug: '15개 서보 기본 3핀 플러그 직결 + UBEC #1 초록 나사 단자대 고정',
    note: '핀헤더와 초록색 나사 단자대가 이미 장착된 완조립(Assembled) 옵션 필수! 모든 서보와 전원이 여기에 모입니다.',
    kind: 'pca9685',
  },
  {
    id: 'battery_2s',
    code: 'PWR-01',
    name: '2S 850mAh 45C LiPo',
    nameKo: '미니 고방전 리포 배터리 (노란 XT30 암)',
    w: 55.0,
    h: 30.0,
    t: 15.5,
    mass: '48.0 g',
    voltage: '7.4 V (6.6~8.4 V)',
    iface: 'XT30 Female Discharge · JST-XH 3P Balance',
    addr: '35C–45C · 6.29 Wh',
    location: 'v6_torso_lower_bowl 하단 57.6×16.2 mm 수직 슬롯',
    plug: '노란 소형 XT30 Female (전원 ON/OFF 겸용)',
    note: '55×30×15.5 mm 이하 규격 필수! XT60이나 T-Plug는 크기가 커서 수납되지 않습니다.',
    kind: 'lipo',
  },
  {
    id: 'ubec_5v',
    code: 'PWR-02',
    name: 'HOBBYWING 5.0V 8A UBEC',
    nameKo: '고정 점퍼 5.0V 8A (15A Peak) 스위치모드 UBEC',
    w: 42.0,
    h: 22.0,
    t: 11.5,
    mass: '20.0 g',
    voltage: '5.0 V FIXED JUMPER',
    iface: 'Bare-End Input (via WAGO 221) → Dual 5.0V Outputs',
    addr: '8 A CONT · 15 A PEAK',
    location: 'v6_torso_electronics_rack 전면 세로 슬롯',
    plug: '입력 → WAGO 221-412 / 출력 #1 → PCA9685 초록 단자 / #2 → Pi Pin 4/9',
    note: '측면 점퍼 캡 5.0V 고정 확인(6.0V 금지). 내장 스위치는 ON으로 둔 채 조약돌 안에 수납합니다.',
    kind: 'ubec',
  },
  {
    id: 'wago_221',
    code: 'PWR-03',
    name: '2× WAGO 221-412 BAY',
    nameKo: '원터치 2포트 레버 커넥터 2개 (무공구 결선)',
    w: 26.0,
    h: 18.8,
    t: 8.5,
    mass: '4.0 g',
    voltage: '32 A / 450 V RATED',
    iface: 'Tool-Free Transparent Lever Clamp (0.2–4.0 mm²)',
    addr: 'ZERO-TOOL POWER SPLICE',
    location: 'v6_torso_electronics_rack 상단 전용 포켓',
    plug: 'WAGO #1: 빨강(+7.4V) / WAGO #2: 검정(GND) 레버 올려 끼우고 닫기',
    note: 'UBEC 맨선 입력 단자 함정을 5초 만에 해결! 주황색 레버를 올려 XT30 리드와 UBEC 선을 끼우고 닫으면 끝.',
    kind: 'wago',
  },
  {
    id: 'usb_audio',
    code: 'AUD-01',
    name: 'USB SPEAKER + MIC',
    nameKo: '초소형 무드라이버 USB 스피커·마이크',
    w: 28.0,
    h: 20.0,
    t: 11.0,
    mass: '7.0 g',
    voltage: '5.0 V (USB OTG)',
    iface: 'USB UAC 1.0 Plug-and-Play (Linux ALSA 즉시 인식)',
    addr: 'PI ZERO USB OTG PORT',
    location: '라이카 헤드 우측(+Y) 하단 칸',
    plug: 'BUS-02 슬림 Micro-USB OTG 어댑터 직결',
    note: '별도 I2S 앰프 보드 없이 리눅스 ALSA로 까치 울음소리와 음성 입력이 즉시 동작합니다.',
    kind: 'audio',
  },
  {
    id: 'sk16_cam',
    code: 'OPT-01 + OPT-02',
    name: 'SK16 IRIS + OV5647 CAM',
    nameKo: '10매 금속 조리개(Ø26) + 5MP Pi Zero 카메라',
    w: 26.0,
    h: 26.0,
    t: 13.8,
    mass: '7.5 + 3.0 g',
    voltage: '3.3 V CSI / 5.0 V CH 14',
    iface: '22-Pin 0.5mm Pi Zero CSI FPC + GH-S37D 포크 링크',
    addr: '5MP · <120 ms SHUTTER',
    location: 'v6_head_lens_barrel.stl 내부 보어 & 후면 브래킷',
    plug: 'OV5647 기본 동봉 22핀 0.5mm Pi Zero 리본 케이블',
    note: '₩15만 초저가 모델에서도 SK16 10매 블루드스틸 금속 조리개를 그대로 유지해 100% 물리 프라이버시 차폐를 구현합니다.',
    kind: 'iris_cam',
  },
  {
    id: 'mpu6050',
    code: 'SEN-01',
    name: 'GY-521 MPU6050 IMU',
    nameKo: '6축 가속도·자이로 I2C 자세 센서 (핀 장착형)',
    w: 21.0,
    h: 16.0,
    t: 3.5,
    mass: '1.8 g',
    voltage: '3.3 V (I2C1)',
    iface: '2.54mm Pin Header (VCC / GND / SCL / SDA)',
    addr: 'I2C @ 0x68 · 50 Hz MAHONY',
    location: '라이카 헤드 우측(+Y) 상단 수평 선반',
    plug: '4가닥 F-F 듀폰 점퍼 → 4-Way I2C 스플리터',
    note: '50 Hz Mahony 상보 필터로 중력 벡터·각속도를 추출해 엔코더 없는 PWM 로봇의 144D IMU-Only 보행과 >48° 낙상 복구를 구동합니다.',
    kind: 'mpu6050',
  },
  {
    id: 'gh_s37d',
    code: 'ACT-03',
    name: 'GH-S37D IRIS SERVO',
    nameKo: '3.7g 초소형 디지털 조리개 서보 (CH 14)',
    w: 20.0,
    h: 17.0,
    t: 8.5,
    mass: '3.7 g',
    voltage: '4.8–5.0 V (PCA9685)',
    iface: '3-Pin 2.54mm JR/Dupont Plug (900–2100 µs)',
    addr: 'PCA9685 CH 14',
    location: '라이카 헤드 좌측(-Y) 렌즈 배럴 옆 포켓',
    plug: 'PCA9685 CH 14 직결 + v6_head_iris_lever.stl 포크 링크',
    note: 'v6.0에서는 Pi GPIO 소프트웨어 PWM 대신 PCA9685 CH 14 하드웨어 12비트 PWM으로 떨림 없이 정밀 개폐합니다.',
    kind: 'iris_servo',
  },
  {
    id: 'vl53l0x',
    code: 'SEN-02',
    name: 'VL53L0X LASER ToF',
    nameKo: '레이저 거리·책상 절벽 감지 센서 (핀 장착형)',
    w: 13.3,
    h: 10.5,
    t: 3.0,
    mass: '0.8 g',
    voltage: '3.3 V (I2C1)',
    iface: '2.54mm Pin Header (VIN / GND / SCL / SDA)',
    addr: 'I2C @ 0x29 · CLIFF BRAKE',
    location: '우측 보조 베젤(v6_head_aux_bezel.stl) 후면',
    plug: '4가닥 F-F 듀폰 점퍼 → 4-Way I2C 스플리터',
    note: '전방 바닥 거리를 측정해 책상 끝 절벽이 감지되면 즉시 전진 속도 vx ≤ 0 급제동 브레이크를 겁니다.',
    kind: 'tof',
  },
];

// ==========================================================================
// TAB 3 DATA: CH 0..14 PROPORTIONAL HARNESS & 5x 12:1 CONNECTOR PINOUTS
// ==========================================================================
const HARNESS_GROUPS = [
  {
    group: 'POWER & WAGO 221-412',
    sub: '5.0V FIXED RAIL · TOOL-FREE LEVER SPLICE',
    rows: [
      {
        label: 'BATTERY → WAGO → UBEC',
        detail: '2S 850mAh (XT30-F) → XT30-M LEAD → 2× WAGO 221-412 → UBEC IN',
        port: 'XT30',
        conn: '18AWG',
        conductors: 2,
        segments: [
          { len: 100, badge: 'WAGO', badgeType: 'power', sku: 'PWR-03 XT30-M 18AWG Lead + 2× WAGO 221-412 (100 mm)', signals: 'WAGO #1: Red (+7.4V) / WAGO #2: Black (GND) — lift lever, insert, snap!' },
          { len: 80, badge: 'UBEC', badgeType: 'power', sku: 'PWR-02 Hobbywing 5.0V 8A UBEC Input Lead (80 mm)', signals: 'Input 6.6–8.4V → Fixed 5.0V 8A Cont / 15A Peak Regulated Output' },
        ],
      },
      {
        label: 'UBEC #1 → PCA9685 V+',
        detail: '5.0V 8A OUTPUT #1 → PCA9685 GREEN V+/GND SCREW TERMINAL',
        port: 'OUT 1',
        conn: 'SCREW',
        conductors: 2,
        segments: [
          { len: 100, badge: 'V+/GND', badgeType: 'power', sku: 'PWR-02 UBEC Out #1 → BUS-01 PCA9685 Green Terminal (100 mm)', signals: '+5.0V V+ (Red), GND (Black) tightened w/ M2 driver' },
        ],
      },
      {
        label: 'UBEC #2 → PI ZERO 2 WH',
        detail: '5.0V OUTPUT #2 → GPIO PIN 4 (+5V) & PIN 9 (GND)',
        port: 'OUT 2',
        conn: 'DUPONT',
        conductors: 2,
        segments: [
          { len: 120, badge: 'PI 4/9', badgeType: 'power', sku: 'PWR-02 UBEC Out #2 + BUS-02 M-F Dupont (120 mm)', signals: 'Pin 4: +5.0V (Red), Pin 9: GND (Black/Brown)' },
        ],
      },
    ],
  },
  {
    group: 'PCA9685 16CH PWM (0x40)',
    sub: '50 Hz · PRESCALE 121 · CH 0..14 FACTORY 3P JR PLUGS',
    rows: [
      {
        label: 'LEFT LEG (MG92B)',
        detail: 'HIP ROLL (CH0) · HIP PITCH (CH1) · KNEE (CH2) · ANKLE (CH3)',
        port: 'CH 0–3',
        conn: '3P JR',
        conductors: 3,
        segments: [
          { len: 100, badge: 'CH0', badgeType: 'servo', sku: 'ACT-01 MG92B Factory 3P Lead (CH 0 left_hip_roll)', signals: 'CH 0 left_hip_roll · 500–2500 µs · 0.30 N·m' },
          { len: 100, badge: 'CH1', badgeType: 'servo', sku: 'ACT-01 MG92B Factory 3P Lead (CH 1 left_hip_pitch)', signals: 'CH 1 left_hip_pitch · 500–2500 µs · 0.30 N·m' },
          { len: 120, badge: 'CH2', badgeType: 'servo', sku: 'ACT-01 MG92B + BUS-02 Ext Option (CH 2 left_knee)', signals: 'CH 2 left_knee (>) · 500–2500 µs · 0.30 N·m' },
          { len: 150, badge: 'CH3', badgeType: 'servo', sku: 'ACT-01 MG92B + BUS-02 15cm 3P Ext (CH 3 left_ankle)', signals: 'CH 3 left_ankle · 500–2500 µs · 0.30 N·m' },
        ],
      },
      {
        label: 'RIGHT LEG (MG92B)',
        detail: 'HIP ROLL (CH4) · HIP PITCH (CH5) · KNEE (CH6) · ANKLE (CH7)',
        port: 'CH 4–7',
        conn: '3P JR',
        conductors: 3,
        segments: [
          { len: 100, badge: 'CH4', badgeType: 'servo', sku: 'ACT-01 MG92B Factory 3P Lead (CH 4 right_hip_roll)', signals: 'CH 4 right_hip_roll · 500–2500 µs · 0.30 N·m' },
          { len: 100, badge: 'CH5', badgeType: 'servo', sku: 'ACT-01 MG92B Factory 3P Lead (CH 5 right_hip_pitch)', signals: 'CH 5 right_hip_pitch · 500–2500 µs · 0.30 N·m' },
          { len: 120, badge: 'CH6', badgeType: 'servo', sku: 'ACT-01 MG92B + BUS-02 Ext Option (CH 6 right_knee)', signals: 'CH 6 right_knee (>) · 500–2500 µs · 0.30 N·m' },
          { len: 150, badge: 'CH7', badgeType: 'servo', sku: 'ACT-01 MG92B + BUS-02 15cm 3P Ext (CH 7 right_ankle)', signals: 'CH 7 right_ankle · 500–2500 µs · 0.30 N·m' },
        ],
      },
      {
        label: '3-DOF NECK (MG90S)',
        detail: 'NECK YAW (CH8) · NECK PITCH (CH9) · HEAD ROLL (CH10)',
        port: 'CH 8–10',
        conn: '3P JR',
        conductors: 3,
        segments: [
          { len: 110, badge: 'CH8', badgeType: 'servo', sku: 'ACT-02 MG90S Factory 3P Lead (CH 8 neck_yaw)', signals: 'CH 8 neck_yaw · ±126° · 0.19 N·m' },
          { len: 130, badge: 'CH9', badgeType: 'servo', sku: 'ACT-02 MG90S Factory 3P Lead (CH 9 neck_pitch)', signals: 'CH 9 neck_pitch · −39°..+47° · 0.19 N·m' },
          { len: 150, badge: 'CH10', badgeType: 'servo', sku: 'ACT-02 MG90S Factory 3P Lead (CH 10 head_roll)', signals: 'CH 10 head_roll · ±25° curious tilt · 0.19 N·m' },
        ],
      },
      {
        label: 'WINGS + TAIL (MG90S)',
        detail: 'LEFT WING (CH11) · RIGHT WING (CH12) · 44° TAIL (CH13)',
        port: 'CH 11–13',
        conn: '3P JR',
        conductors: 3,
        segments: [
          { len: 110, badge: 'CH11', badgeType: 'servo', sku: 'ACT-02 MG90S (CH 11 wing_left_pitch · neutral +1.10 rad)', signals: 'CH 11 wing_left_pitch · HOME +2.25 / HUG +0.10 rad' },
          { len: 110, badge: 'CH12', badgeType: 'servo', sku: 'ACT-02 MG90S (CH 12 wing_right_pitch · neutral +1.10 rad)', signals: 'CH 12 wing_right_pitch · HOME +2.25 / HUG +0.10 rad' },
          { len: 120, badge: 'CH13', badgeType: 'servo', sku: 'ACT-02 MG90S (CH 13 tail_pitch · 44° magpie tail)', signals: 'CH 13 tail_pitch · rear fall recovery lever' },
        ],
      },
      {
        label: 'SK16 METAL IRIS (GH-S37D)',
        detail: 'OPTICAL SHUTTER SERVO → PCA9685 CH 14 (900–2100 µs)',
        port: 'CH 14',
        conn: '3P JR',
        conductors: 3,
        segments: [
          { len: 180, badge: 'CH14', badgeType: 'sensor', sku: 'ACT-03 GH-S37D + 15cm 3P Ext (CH 14 sk16_iris)', signals: 'CH 14 sk16_iris · 900 µs closed / 2100 µs open (<120 ms)' },
        ],
      },
    ],
  },
  {
    group: 'RASPBERRY PI ZERO 2 WH',
    sub: 'I2C BUS 1 · GPIO26 LED · 22P CSI · USB OTG',
    rows: [
      {
        label: 'I2C BUS 1 (4-WAY HUB)',
        detail: 'PINS 1/3/5/6 (3.3V/SDA/SCL/GND) → 0x40 · 0x68 · 0x29',
        port: 'I2C1',
        conn: '2.54 4P',
        conductors: 4,
        segments: [
          { len: 120, badge: '0x40', badgeType: 'hub', sku: 'BUS-02 4P F-F Dupont (120 mm · Pi I2C1 → PCA9685)', signals: 'PCA9685 Logic: 3.3V(VCC), GND, SDA1(Pin 3), SCL1(Pin 5)' },
          { len: 80, badge: '0x68', badgeType: 'sensor', sku: 'BUS-02 4P F-F Dupont (80 mm · I2C1 → MPU6050)', signals: 'MPU6050 IMU: 3.3V(VCC), GND, SCL, SDA (50 Hz Mahony)' },
          { len: 80, badge: '0x29', badgeType: 'sensor', sku: 'BUS-02 4P F-F Dupont (80 mm · I2C1 → VL53L0X)', signals: 'VL53L0X ToF: 3.3V(VIN), GND, SCL, SDA (Cliff Brake)' },
        ],
      },
      {
        label: 'EMERALD STATUS LED',
        detail: 'PIN 37 (GPIO26) · PIN 39 (GND) · BUILT-IN RESISTOR',
        port: 'GP26',
        conn: '2.54 2P',
        conductors: 2,
        segments: [
          { len: 100, badge: 'LED', badgeType: 'sensor', sku: 'LED-01 3mm Green LED w/ Resistor 2P Dupont (100 mm)', signals: 'Pin 37: GPIO26 +(Grn), Pin 39: GND −(Blk)' },
        ],
      },
      {
        label: 'OV5647 CAMERA CSI-2',
        detail: '22-PIN (0.5 mm) PI ZERO DEDICATED FFC RIBBON',
        port: 'CSI',
        conn: '22P FFC',
        conductors: 15,
        segments: [
          { len: 150, badge: 'OV5647', badgeType: 'hub', sku: 'OPT-02 OV5647 Included 22-Pin Pi Zero Ribbon (150 mm)', signals: 'MIPI CSI-2 2-Lane + Clock + I2C + 3.3V (gold pads down)' },
        ],
      },
      {
        label: 'USB OTG AUDIO',
        detail: 'PI "USB" DATA PORT → OTG ADAPTER → USB SPEAKER+MIC',
        port: 'OTG',
        conn: 'USB 2.0',
        conductors: 4,
        segments: [
          { len: 60, badge: 'AUDIO', badgeType: 'sensor', sku: 'BUS-02 Micro-USB OTG + AUD-01 UAC 1.0 Audio (60 mm)', signals: 'Driverless Linux ALSA Speaker + Omnidirectional Mic' },
        ],
      },
    ],
  },
];

// 5x Exact 12:1 Connector Face Pinouts (XT30, WAGO 221-412, PCA9685 Screw+3P JR, 2.54 I2C Dupont, CSI 22P FFC)
const CONNECTORS_12_TO_1 = [
  {
    id: 'xt30',
    title: 'XT30 · 2 PINS (30 A)',
    pitch: '2.0 MM BULLET · D-KEYED',
    kind: 'xt30',
    pins: [
      { n: '1', sig: '+7.4V BATT', color: '#C83E31', cname: 'RED 18AWG' },
      { n: '2', sig: 'GND (−)', color: '#1A1A19', cname: 'BLK 18AWG' },
    ],
    plug: 'AMASS XT30U-F (BATTERY)',
    socket: 'AMASS XT30U-M (PWR-03)',
    into: 'UNDERSIDE BAY ON/OFF PLUG',
    sku: 'PWR-01 + PWR-03 (100 MM)',
  },
  {
    id: 'wago221',
    title: 'WAGO 221-412 · 2 PORTS',
    pitch: 'TOOL-FREE LEVER · 0.2–4.0 MM²',
    kind: 'wago221',
    pins: [
      { n: 'A', sig: 'XT30-M LEAD', color: '#E86A1C', cname: 'LEVER #1' },
      { n: 'B', sig: 'UBEC INPUT', color: '#E86A1C', cname: 'LEVER #2' },
    ],
    plug: 'BARE-END 18–20AWG WIRES',
    socket: '2× WAGO 221-412 (RED / BLK)',
    into: 'XT30 ↔ HOBBYWING UBEC IN',
    sku: 'PWR-03 (5PCS PACK · 2 USED)',
  },
  {
    id: 'pca9685_conn',
    title: 'PCA9685 · V+ & 3P JR',
    pitch: '5.08 MM SCREW + 2.54 MM 3P',
    kind: 'pca9685_conn',
    pins: [
      { n: 'V+', sig: '+5.0V UBEC #1', color: '#C83E31', cname: 'GREEN TERM' },
      { n: 'PWM', sig: 'CH 0..14 SIG', color: '#DF9B22', cname: 'YELLOW/ORG' },
      { n: 'V+', sig: '+5.0V SERVO', color: '#C83E31', cname: 'RED CENTER' },
      { n: 'GND', sig: 'GROUND (−)', color: '#6A4329', cname: 'BROWN/BLK' },
    ],
    plug: '15× FACTORY 3P JR FEMALE',
    socket: 'PCA9685 CH 0..14 + GREEN BLOCK',
    into: '8× MG92B · 6× MG90S · GH-S37D',
    sku: 'BUS-01 (FACTORY-PINNED)',
  },
  {
    id: 'i2c_dupont',
    title: 'DUPONT 2.54 · 4P I2C + 2P',
    pitch: '2.54 MM · PI ZERO 2 WH GPIO',
    kind: 'i2c_dupont',
    pins: [
      { n: '01', sig: '+3.3V I2C', color: '#C83E31', cname: 'RED' },
      { n: '03', sig: 'SDA1 (GP2)', color: '#2359B8', cname: 'BLUE' },
      { n: '05', sig: 'SCL1 (GP3)', color: '#D9A726', cname: 'YELLOW' },
      { n: '06', sig: 'GND (−)', color: '#1A1A19', cname: 'BLACK' },
      { n: '37', sig: 'GP26 LED+', color: '#248A49', cname: 'GREEN' },
    ],
    plug: '2.54 MM FEMALE DUPONT',
    socket: 'PI ZERO 2 WH 40-PIN HEADER',
    into: '0x40 · 0x68 · 0x29 · LED-01',
    sku: 'BUS-02 + LED-01 (100 MM)',
  },
  {
    id: 'csi',
    title: 'CSI FFC · 22-WAY (0.5 MM)',
    pitch: '0.5 MM PITCH · PI ZERO DEDICATED',
    kind: 'csi',
    pins: [
      { n: '01', sig: 'GND SHIELD', color: '#D9A234', cname: 'GOLD FFC' },
      { n: '2–11', sig: 'CSI-2 2-LANE', color: '#C98F28', cname: 'DIFF PAIR' },
      { n: '13–14', sig: 'CAM I2C', color: '#B57D20', cname: 'SDA / SCL' },
      { n: '22', sig: '+3.3V CAM', color: '#C83E31', cname: 'POWER' },
    ],
    plug: '22-PIN (11.5 MM) FFC RIBBON',
    socket: 'PI ZERO 2 WH ↔ OV5647 CAM',
    into: 'LEICA HEAD MAIN EYE',
    sku: 'OPT-02 INCLUDED (150 MM)',
  },
];

// ==========================================================================
// GLOBAL APPLICATION STATE
// ==========================================================================
const state = {
  manifest: null,
  bomItems: [],
  steps: [],
  colorwayIndex: 0,
  activeChapter: 0,
  activeTab: 'parts',
  bomCategory: 'all',
  bomQuery: '',
  stepPhase: 'all',
  selectedBoardId: 'pca9685',
  modalStepIdx: 0,
  showProps: false,
  userOrbited: false,
  pointerNDC: { x: 0, y: 0 },
  clickAnimT: 0,
};

function parseCsv(text) {
  const rows = [];
  let row = [];
  let field = '';
  let inQuotes = false;
  for (let i = 0; i < text.length; i++) {
    const ch = text[i];
    if (inQuotes) {
      if (ch === '"' && text[i + 1] === '"') {
        field += '"';
        i++;
      } else if (ch === '"') {
        inQuotes = false;
      } else {
        field += ch;
      }
    } else if (ch === '"') {
      inQuotes = true;
    } else if (ch === ',') {
      row.push(field);
      field = '';
    } else if (ch === '\n' || ch === '\r') {
      if (ch === '\r' && text[i + 1] === '\n') i++;
      row.push(field);
      if (row.some((v) => v.trim() !== '')) rows.push(row);
      row = [];
      field = '';
    } else {
      field += ch;
    }
  }
  if (field.length || row.length) {
    row.push(field);
    if (row.some((v) => v.trim() !== '')) rows.push(row);
  }
  if (rows.length < 2) return [];
  const headers = rows[0].map((h) => h.trim());
  return rows.slice(1).map((r) => {
    const obj = {};
    headers.forEach((h, idx) => {
      obj[h] = (r[idx] ?? '').trim();
    });
    return obj;
  });
}

async function loadDataSources() {
  try {
    const res = await fetch('/atlas_v6/data/atlas_manifest.json', { cache: 'no-cache' });
    if (res.ok) state.manifest = await res.json();
  } catch (err) {
    console.warn('[atlas_v6] Manifest load error:', err);
  }

  if (state.manifest && Array.isArray(state.manifest.bom_items) && state.manifest.bom_items.length) {
    state.bomItems = state.manifest.bom_items;
  } else {
    try {
      const res = await fetch('/BOM_v6_LOWCOST.csv', { cache: 'no-cache' });
      if (res.ok) {
        state.bomItems = parseCsv(await res.text()).map((r) => ({
          ...r,
          qty_on_robot: Number(r.qty_on_robot) || 0,
          qty_with_spares: Number(r.qty_with_spares) || 0,
          unit_mass_g: Number(r.unit_mass_g) || 0,
          unit_krw: Number(r.unit_krw) || 0,
          subtotal_krw: Number(r.subtotal_krw) || 0,
          is_robot_part: String(r.is_robot_part).toLowerCase() === 'true',
          stage1_qty: Number(r.stage1_qty) || 0,
          stage1_subtotal_krw: Number(r.stage1_subtotal_krw) || 0,
        }));
      }
    } catch (_) {}
  }

  if (state.manifest && Array.isArray(state.manifest.steps) && state.manifest.steps.length) {
    state.steps = state.manifest.steps;
  }
}

// ==========================================================================
// THREE.JS INTERACTIVE 3D HARDWARE ENGINE (v6.0)
// ==========================================================================
class Atlas3DViewer {
  constructor(canvas) {
    this.canvas = canvas;
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.setSize(window.innerWidth, window.innerHeight);
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.08;
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;

    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(32, window.innerWidth / window.innerHeight, 0.05, 45);
    this.camera.position.set(0.85, 1.38, 8.20);

    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.065;
    this.controls.enableZoom = false;
    this.controls.enablePan = false;
    this.controls.minPolarAngle = 0.25;
    this.controls.maxPolarAngle = Math.PI * 0.62;
    this.controls.target.set(0, 0.84, 0);

    this.controls.addEventListener('start', () => {
      state.userOrbited = true;
      const btn = document.getElementById('btnResetCamera');
      if (btn) btn.hidden = false;
    });

    const hemi = new THREE.HemisphereLight('#fffdf8', '#d7d2c6', 1.15);
    this.scene.add(hemi);

    const key = new THREE.DirectionalLight('#fffaf0', 1.65);
    key.position.set(3.2, 5.4, 4.4);
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    key.shadow.camera.near = 0.5;
    key.shadow.camera.far = 14;
    const d = 2.4;
    key.shadow.camera.left = -d;
    key.shadow.camera.right = d;
    key.shadow.camera.top = d;
    key.shadow.camera.bottom = -d;
    key.shadow.bias = -0.0006;
    key.shadow.radius = 3.5;
    this.scene.add(key);

    const fill = new THREE.DirectionalLight('#e3ecfa', 0.65);
    fill.position.set(-4.0, 2.8, 2.2);
    this.scene.add(fill);

    const rim = new THREE.DirectionalLight('#fff6e8', 0.55);
    rim.position.set(0.5, 3.8, -4.5);
    this.scene.add(rim);

    const shadowPlane = new THREE.Mesh(
      new THREE.PlaneGeometry(14, 14),
      new THREE.ShadowMaterial({ opacity: 0.14, color: '#2b2822' })
    );
    shadowPlane.rotation.x = -Math.PI / 2;
    shadowPlane.position.y = -0.002;
    shadowPlane.receiveShadow = true;
    this.scene.add(shadowPlane);

    // Pure right-handed basis rotation mapping CAD Z-up -> Three Y-up
    this.cadRoot = new THREE.Group();
    const basisMat = new THREE.Matrix4().makeBasis(
      new THREE.Vector3(0, 0, 1),
      new THREE.Vector3(1, 0, 0),
      new THREE.Vector3(0, 1, 0)
    );
    this.cadRoot.quaternion.setFromRotationMatrix(basisMat);
    this.cadRoot.scale.setScalar(SCALE_MM_TO_THREE);
    this.scene.add(this.cadRoot);

    // Exact v6.0 kinematic pivot groups synced to Gate-6 params_v6.py
    this.neckYawPivot = new THREE.Group();
    this.neckYawPivot.position.set(0.8, 0.0, 158.0);
    this.cadRoot.add(this.neckYawPivot);

    this.headRollPivot = new THREE.Group();
    this.headRollPivot.position.set(0.0, 0.0, 210.2 - 158.0);
    this.neckYawPivot.add(this.headRollPivot);

    this.wingLeftPivot = new THREE.Group();
    this.wingLeftPivot.position.set(-6.0, 44.25, 143.0);
    this.cadRoot.add(this.wingLeftPivot);

    this.wingRightPivot = new THREE.Group();
    this.wingRightPivot.position.set(-6.0, -44.25, 143.0);
    this.cadRoot.add(this.wingRightPivot);

    this.tailPivot = new THREE.Group();
    this.tailPivot.position.set(-41.5, 0.0, 127.0);
    this.cadRoot.add(this.tailPivot);

    this.entries = [];
    this.entryByName = new Map();
    this.irisBladesMesh = null;
    this.dashedGuides = {};

    this.paletteMats = this.createPaletteMaterials(COLORWAYS[0]);
    this.buildProjectionGuides();

    this.targetCamPos = new THREE.Vector3(0.85, 1.38, 8.20);
    this.targetLookAt = new THREE.Vector3(0.0, 0.84, 0.0);
    this.targetFov = 32;
    this.curWingPitch = 2.25;
    this.curHeadYaw = 0;
    this.curHeadRoll = 0;
    this.curHeadPitch = 0;
    this.curTailPitch = 0;

    this.raycaster = new THREE.Raycaster();
    this.pointerDownPos = { x: 0, y: 0 };
    canvas.addEventListener('pointerdown', (e) => {
      this.pointerDownPos = { x: e.clientX, y: e.clientY };
    });
    canvas.addEventListener('pointerup', (e) => {
      const dist = Math.hypot(e.clientX - this.pointerDownPos.x, e.clientY - this.pointerDownPos.y);
      if (dist < 6) this.handleCanvasClick(e);
    });

    window.addEventListener('resize', () => this.onResize());
  }

  createPaletteMaterials(cw) {
    return {
      shell_cream: new THREE.MeshStandardMaterial({ color: cw.pebble, roughness: 0.62, metalness: 0.02 }),
      shell_black: new THREE.MeshStandardMaterial({ color: cw.black, roughness: 0.56, metalness: 0.08 }),
      head_black: new THREE.MeshStandardMaterial({ color: cw.head, roughness: 0.50, metalness: 0.12 }),
      accent_sapphire: new THREE.MeshStandardMaterial({ color: cw.accent, roughness: 0.44, metalness: 0.10 }),
      silver_lens: new THREE.MeshStandardMaterial({ color: cw.lensSilver, roughness: 0.28, metalness: 0.72 }),
      tpu_sole: new THREE.MeshStandardMaterial({ color: cw.tpu, roughness: 0.85, metalness: 0.02 }),
      brass: new THREE.MeshStandardMaterial({ color: '#c49b4e', roughness: 0.30, metalness: 0.78 }),
      internal_dfm: new THREE.MeshStandardMaterial({ color: '#2b2d33', roughness: 0.65, metalness: 0.10 }),
      optical_dark: new THREE.MeshPhysicalMaterial({ color: '#090b10', roughness: 0.12, metalness: 0.15, clearcoat: 0.85 }),
      led_emerald: new THREE.MeshStandardMaterial({ color: '#2fe268', emissive: '#18b84e', emissiveIntensity: 0.9, roughness: 0.2 }),
      prop: new THREE.MeshStandardMaterial({ color: cw.black, roughness: 0.58, metalness: 0.05 }),
    };
  }

  applyColorway(cw) {
    this.paletteMats.shell_cream.color.set(cw.pebble);
    this.paletteMats.shell_black.color.set(cw.black);
    this.paletteMats.head_black.color.set(cw.head);
    this.paletteMats.accent_sapphire.color.set(cw.accent);
    this.paletteMats.silver_lens.color.set(cw.lensSilver);
    this.paletteMats.tpu_sole.color.set(cw.tpu);
    this.paletteMats.prop.color.set(cw.black);

    for (const entry of this.entries) {
      if (entry.isBought || !entry.material) continue;
      const roleKey = entry.name.startsWith('v6_head_') && entry.role === 'shell_black' ? 'head_black' : entry.role;
      const ref = this.paletteMats[roleKey];
      if (ref) entry.material.color.copy(ref.color);
    }
  }

  buildProjectionGuides() {
    const makeDashMat = () =>
      new THREE.LineDashedMaterial({ color: '#234b9e', dashSize: 3.2, gapSize: 2.2, transparent: true, opacity: 0.78 });

    const addBoxGuide = (group, cx, cy, cz, sx, sy, sz, liftVec) => {
      const hx = sx * 0.5, hy = sy * 0.5, hz = sz * 0.5;
      const corners = [
        [cx - hx, cy - hy, cz - hz], [cx + hx, cy - hy, cz - hz],
        [cx + hx, cy + hy, cz - hz], [cx - hx, cy + hy, cz - hz],
        [cx - hx, cy - hy, cz + hz], [cx + hx, cy - hy, cz + hz],
        [cx + hx, cy + hy, cz + hz], [cx - hx, cy + hy, cz + hz],
      ];
      const edges = [
        [0, 1], [1, 2], [2, 3], [3, 0],
        [4, 5], [5, 6], [6, 7], [7, 4],
        [0, 4], [1, 5], [2, 6], [3, 7],
      ];
      const pts = [];
      for (const [a, b] of edges) pts.push(new THREE.Vector3(...corners[a]), new THREE.Vector3(...corners[b]));
      const rayIndices = liftVec[2] > 0 ? [4, 5, 6, 7] : liftVec[2] < 0 ? [0, 1, 2, 3] : [1, 2, 5, 6];
      for (const idx of rayIndices) {
        const c = corners[idx];
        pts.push(new THREE.Vector3(c[0], c[1], c[2]), new THREE.Vector3(c[0] + liftVec[0], c[1] + liftVec[1], c[2] + liftVec[2]));
      }
      const geom = new THREE.BufferGeometry().setFromPoints(pts);
      const lines = new THREE.LineSegments(geom, makeDashMat());
      lines.computeLineDistances();
      group.add(lines);
    };

    const gCompute = new THREE.Group();
    addBoxGuide(gCompute, -23.75, 0, 227.7, 11.5, 65.0, 30.0, [0, 0, 56]);
    gCompute.visible = false;
    this.cadRoot.add(gCompute);
    this.dashedGuides.compute_tray = gCompute;

    const gBatt = new THREE.Group();
    addBoxGuide(gBatt, 1.0, 0, 110.5, 55.0, 15.5, 30.0, [0, 0, -58]);
    gBatt.visible = false;
    this.cadRoot.add(gBatt);
    this.dashedGuides.battery_drop = gBatt;

    const gPower = new THREE.Group();
    addBoxGuide(gPower, 51.3, 0, 134.0, 11.5, 22.0, 42.0, [48, 0, 0]);
    addBoxGuide(gPower, 37.7, 0, 137.0, 13.0, 62.0, 25.4, [42, 0, 16]);
    addBoxGuide(gPower, 21.6, 0, 156.5, 18.8, 26.0, 8.5, [42, 0, 34]);
    gPower.visible = false;
    this.cadRoot.add(gPower);
    this.dashedGuides.power_stack = gPower;
  }

  decorateBoughtModule(name, group, sizeMm) {
    const [sx, sy, sz] = sizeMm || [20, 20, 20];
    const addBox = (w, h, d, x, y, z, color, rough = 0.45, metal = 0.15) => {
      const m = new THREE.Mesh(
        new THREE.BoxGeometry(w, h, d),
        new THREE.MeshStandardMaterial({ color, roughness: rough, metalness: metal })
      );
      m.position.set(x, y, z);
      group.add(m);
    };

    if (name === 'pi_zero_2wh_sbc') {
      addBox(2.2, 51.0, 5.2, -sx * 0.5 - 0.8, 0, sz * 0.5 - 3.6, '#1a1b1d', 0.55, 0.05);
      for (let i = 0; i < 20; i++) {
        const py = -24.1 + i * 2.54;
        addBox(5.2, 0.7, 0.7, -sx * 0.5 - 2.6, py, sz * 0.5 - 2.4, '#d9b14a', 0.25, 0.88);
        addBox(5.2, 0.7, 0.7, -sx * 0.5 - 2.6, py, sz * 0.5 - 4.9, '#d9b14a', 0.25, 0.88);
      }
      addBox(1.6, 13.5, 13.5, sx * 0.5 + 0.4, -2, -1, '#b8bcc2', 0.25, 0.82);
      addBox(3.0, 1.8, 17.0, 0, -sy * 0.5 - 0.5, 0, '#e8e4d8', 0.5, 0.05);
    } else if (name === 'pca9685_16ch_pwm') {
      // Bright green V+/GND screw terminal + 3-color 16x3P PWM headers
      addBox(7.0, 10.6, 8.2, sx * 0.5 + 2.0, -12.0, sz * 0.5 - 4.8, '#238c47', 0.42, 0.08);
      addBox(6.0, 44.0, 2.5, sx * 0.5 + 1.5, 0, -2.0, '#e0bc2a', 0.45, 0.10);
      addBox(6.0, 44.0, 2.5, sx * 0.5 + 1.5, 0, -5.0, '#c83e31', 0.45, 0.10);
      addBox(6.0, 44.0, 2.5, sx * 0.5 + 1.5, 0, -8.0, '#181a1e', 0.45, 0.10);
    } else if (name === 'wago_221_412_bay') {
      // Twin iconic WAGO bright orange levers
      addBox(10.0, 5.2, 2.6, -2.0, -7.2, sz * 0.5 + 0.6, '#ea6c1c', 0.36, 0.05);
      addBox(10.0, 5.2, 2.6, -2.0, -1.2, sz * 0.5 + 0.6, '#ea6c1c', 0.36, 0.05);
      addBox(10.0, 5.2, 2.6, -2.0, 4.8, sz * 0.5 + 0.6, '#ea6c1c', 0.36, 0.05);
      addBox(10.0, 5.2, 2.6, -2.0, 10.4, sz * 0.5 + 0.6, '#ea6c1c', 0.36, 0.05);
    } else if (name === 'battery_2s_850mah') {
      addBox(9.5, 5.2, 10.2, sx * 0.5 + 4.2, 0, -sz * 0.5 + 6.5, '#e5b726', 0.42, 0.08);
      addBox(5.5, 4.5, 8.0, sx * 0.5 + 2.5, 0, sz * 0.5 - 6.0, '#eceae2', 0.5, 0.05);
      addBox(sx * 0.7, sy + 0.4, 8.0, 0, 0, 2, '#234b9e', 0.55, 0.05);
    } else if (name === 'ubec_5v0_8a') {
      for (let i = -2; i <= 2; i++) addBox(1.2, sy * 0.84, 3.2, sx * 0.5 + 0.4, 0, i * 6.5, '#3b3e45', 0.35, 0.65);
      addBox(3.5, 5.0, 4.2, 0, sy * 0.5 + 1.4, -8, '#d43a2f', 0.4, 0.1);
    } else if (name === 'mpu6050_imu') {
      addBox(4.5, 4.5, 1.4, 0, 0, sz * 0.5 + 0.5, '#141517', 0.4, 0.2);
      addBox(18.0, 2.2, 2.0, 0, -sy * 0.5 + 2.0, sz * 0.5 + 0.8, '#d9b14a', 0.25, 0.85);
    } else if (name === 'vl53l0x_tof') {
      addBox(1.4, 4.0, 6.0, sx * 0.5 + 0.5, 0, 0, '#0b0e16', 0.12, 0.35);
    } else if (name === 'sk16_metal_iris') {
      const ring = new THREE.Mesh(
        new THREE.TorusGeometry(10.5, 2.4, 12, 32),
        new THREE.MeshStandardMaterial({ color: '#2b303a', roughness: 0.32, metalness: 0.78 })
      );
      ring.rotation.y = Math.PI / 2;
      group.add(ring);
    } else if (name.endsWith('_mg92b') || name.endsWith('_mg90s')) {
      const horn = new THREE.Mesh(
        new THREE.CylinderGeometry(5.2, 5.2, 1.4, 20),
        new THREE.MeshStandardMaterial({ color: '#ece9e0', roughness: 0.42, metalness: 0.15 })
      );
      const axisLen = name.endsWith('_mg92b') ? 31.0 : 29.0;
      if (Math.abs(sy - axisLen) < 0.5) {
        horn.position.set(0, sy * 0.5 + 0.4, 0);
      } else if (Math.abs(sx - axisLen) < 0.5) {
        horn.rotation.z = Math.PI / 2;
        horn.position.set(sx * 0.5 + 0.4, 0, 0);
      } else {
        horn.rotation.x = Math.PI / 2;
        horn.position.set(0, 0, sz * 0.5 + 0.4);
      }
      group.add(horn);
    }
  }

  getBoughtColor(name, category) {
    if (name === 'pi_zero_2wh_sbc' || name === 'ov5647_mini_cam') return '#1f673d';
    if (name === 'pca9685_16ch_pwm' || name === 'mpu6050_imu') return '#1d4f9c';
    if (name === 'wago_221_412_bay') return '#c8c6be';
    if (name === 'vl53l0x_tof') return '#5c2a82';
    if (name === 'battery_2s_850mah') return '#2c3240';
    if (name === 'ubec_5v0_8a') return '#22252b';
    if (name === 'sk16_metal_iris') return '#363c48';
    if (name === 'usb_speaker_mic') return '#2e3138';
    if (name === 'iris_micro_servo') return '#234b9e';
    if (name.endsWith('_mg90s')) return '#1f4280';
    if (category === 'servo') return '#181a1f';
    return '#3a3d45';
  }

  getParentPivot(chapterGroup, name) {
    if (chapterGroup === 'head_shell' || chapterGroup === 'head_lid' || chapterGroup === 'head_optics') {
      return { pivot: this.headRollPivot, offset: [0.8, 0.0, 210.2] };
    }
    if (name === 'v6_neck_pitch_clevis' || name === 'v6_neck_roll_bridge' || name === 'neck_pitch_mg90s') {
      return { pivot: this.neckYawPivot, offset: [0.8, 0.0, 158.0] };
    }
    if (chapterGroup === 'wings') {
      if (name.includes('left')) return { pivot: this.wingLeftPivot, offset: [-6.0, 44.25, 143.0] };
      if (name.includes('right')) return { pivot: this.wingRightPivot, offset: [-6.0, -44.25, 143.0] };
    }
    if (chapterGroup === 'tail') {
      return { pivot: this.tailPivot, offset: [-41.5, 0.0, 127.0] };
    }
    return { pivot: this.cadRoot, offset: [0, 0, 0] };
  }

  async loadAllMeshes(manifest) {
    if (!manifest) return;
    const loader = new STLLoader();
    const printed = manifest.printed_parts || [];
    const bought = manifest.bought_parts || [];
    const total = printed.length + bought.length;
    let loaded = 0;

    const pill = document.getElementById('loadProgress');
    const pillText = document.getElementById('loadProgressText');
    const updateProgress = () => {
      loaded++;
      if (pillText) pillText.textContent = `B-Rep CAD STL 불러오는 중 (${loaded} / ${total})`;
      if (loaded >= total && pill) {
        pillText.textContent = `${total} / ${total} B-Rep STL 로드 완료`;
        pill.classList.add('is-done');
      }
    };

    const cw = COLORWAYS[state.colorwayIndex];

    const loadOne = (item, isBought) =>
      new Promise((resolve) => {
        const url = item.stl_url || (isBought ? `/bought_solids/${item.name}.stl` : `/stl_print_mm/${item.name}.stl`);
        loader.load(
          url,
          (geometry) => {
            geometry.computeVertexNormals();
            const isProp = !isBought && (item.chapter_group === 'props' || item.name.startsWith('v6_prop_'));
            const chapterGroup = item.chapter_group || (isBought ? (item.parent === 'head' ? 'head_optics' : item.parent === 'torso' ? 'torso_rack' : 'legs') : 'torso');
            const role = item.role || 'shell_black';
            const explodeVec = item.explode_vec_mm || [0, 0, 0];

            let mat;
            if (isBought) {
              mat = new THREE.MeshStandardMaterial({
                color: this.getBoughtColor(item.name, item.category),
                roughness: item.category === 'optics' ? 0.28 : 0.48,
                metalness: item.category === 'optics' ? 0.65 : 0.16,
              });
            } else {
              const roleKey = item.name.startsWith('v6_head_') && role === 'shell_black' ? 'head_black' : role;
              mat = (this.paletteMats[roleKey] || this.paletteMats.shell_black).clone();
            }

            const mesh = new THREE.Mesh(geometry, mat);
            mesh.castShadow = !isProp;
            mesh.receiveShadow = true;

            const group = new THREE.Group();
            group.add(mesh);

            let edgeLine = null;
            if (!isBought && ['head_shell', 'head_lid', 'torso_upper', 'torso_lower', 'torso_door'].includes(chapterGroup)) {
              const edgeGeom = new THREE.EdgesGeometry(geometry, 28);
              const edgeMat = new THREE.LineBasicMaterial({ color: '#1f232c', transparent: true, opacity: 0.0 });
              edgeLine = new THREE.LineSegments(edgeGeom, edgeMat);
              edgeLine.visible = false;
              group.add(edgeLine);
            }

            if (isBought) this.decorateBoughtModule(item.name, group, item.size_mm);

            const rawOrigin = isBought ? item.center_mm || [0, 0, 0] : item.origin_mm || [0, 0, 0];
            const { pivot, offset } = this.getParentPivot(chapterGroup, item.name);
            const localBase = new THREE.Vector3(rawOrigin[0] - offset[0], rawOrigin[1] - offset[1], rawOrigin[2] - offset[2]);
            group.position.copy(localBase);
            if (isProp) group.visible = state.showProps;
            pivot.add(group);

            if (item.name === 'v6_head_iris_blades' || item.name === 'v6_head_lens_glass') {
              this.irisBladesMesh = mesh;
            }

            const entryObj = {
              name: item.name,
              group,
              mesh,
              edgeLine,
              material: mat,
              basePos: localBase,
              worldOrigin: new THREE.Vector3(...rawOrigin),
              explodeVec: new THREE.Vector3(...explodeVec),
              chapterGroup,
              role: isBought ? 'bought' : role,
              isBought,
              isProp,
              curOpacity: 1.0,
            };
            this.entries.push(entryObj);
            this.entryByName.set(item.name, entryObj);
            updateProgress();
            resolve();
          },
          undefined,
          (err) => {
            console.warn('[atlas_v6] STL load skipped:', url, err);
            updateProgress();
            resolve();
          }
        );
      });

    const coreQueue = [
      ...bought.map((it) => ({ it, isBought: true })),
      ...printed.filter((p) => !p.name.startsWith('v6_prop_')).map((it) => ({ it, isBought: false })),
      ...printed.filter((p) => p.name.startsWith('v6_prop_')).map((it) => ({ it, isBought: false })),
    ];

    let cursor = 0;
    const runWorker = async () => {
      while (cursor < coreQueue.length) {
        const job = coreQueue[cursor++];
        await loadOne(job.it, job.isBought);
      }
    };
    await Promise.all(Array.from({ length: 6 }, runWorker));
    this.applyColorway(cw);
  }

  handleCanvasClick(e) {
    const rect = this.canvas.getBoundingClientRect();
    const mouse = new THREE.Vector2(
      ((e.clientX - rect.left) / rect.width) * 2 - 1,
      -((e.clientY - rect.top) / rect.height) * 2 + 1
    );
    this.raycaster.setFromCamera(mouse, this.camera);
    const hits = this.raycaster.intersectObjects(this.cadRoot.children, true);
    if (hits.length > 0) {
      state.clickAnimT = 1.0;
      const hint = document.getElementById('topMicroHint');
      if (hint) {
        hint.textContent = 'KKACHI v6.0 GREETED YOU · 22° TILT + SK16 BLINK';
        clearTimeout(this._hintTimer);
        this._hintTimer = setTimeout(() => {
          hint.textContent = 'CLICK THE MAGPIE';
        }, 2200);
      }
    }
  }

  setPropsVisible(show) {
    state.showProps = show;
    for (const entry of this.entries) {
      if (entry.isProp) entry.group.visible = show;
    }
  }

  applyChapterState(ch) {
    if (!state.userOrbited) {
      this.targetCamPos.set(...ch.camPos);
      this.targetLookAt.set(...ch.camTarget);
      this.targetFov = ch.fov;
    }
  }

  resetCameraToActiveChapter() {
    state.userOrbited = false;
    const ch = CHAPTERS[state.activeChapter] || CHAPTERS[0];
    this.targetCamPos.set(...ch.camPos);
    this.targetLookAt.set(...ch.camTarget);
    this.targetFov = ch.fov;
    const btn = document.getElementById('btnResetCamera');
    if (btn) btn.hidden = true;
  }

  getSubExplodeOffset(entry, ch) {
    const out = new THREE.Vector3();
    if (ch.explode > 0 && !entry.isProp) {
      out.addScaledVector(entry.explodeVec, ch.explode);
    }
    if (ch.subExplode && ch.subExplode.head_open) {
      if (entry.name === 'v6_head_rear_lid') out.x -= 36;
      else if (entry.name === 'pi_zero_2wh_sbc') out.x -= 24;
      else if (entry.name === 'v6_head_faceplate' || entry.name === 'v6_head_power_led') out.x += 18;
      else if (
        entry.name === 'v6_head_lens_barrel' ||
        entry.name === 'v6_head_lens_inner_hood' ||
        entry.name === 'v6_head_iris_blades' ||
        entry.name === 'v6_head_lens_glass' ||
        entry.name === 'v6_head_lens_glint'
      ) out.x += 34;
      else if (entry.name === 'sk16_metal_iris') out.x += 18;
      else if (entry.name === 'v6_head_aux_bezel' || entry.name === 'v6_head_aux_glass') out.x += 22;
      else if (entry.name === 'v6_head_front_shell') out.z += 4;
    }
    if (ch.liftPreset === 'compute_tray') {
      if (entry.name === 'pi_zero_2wh_sbc') out.z += 56;
      if (entry.name === 'v6_head_rear_lid') out.x -= 24;
    }
    if (ch.liftPreset === 'battery_drop') {
      if (entry.name === 'battery_2s_850mah') out.z -= 58;
      if (entry.name === 'v6_torso_battery_door') out.z -= 62;
    }
    if (ch.liftPreset === 'power_stack') {
      if (entry.name === 'ubec_5v0_8a') out.x += 48;
      if (entry.name === 'pca9685_16ch_pwm') { out.x += 42; out.z += 16; }
      if (entry.name === 'wago_221_412_bay') { out.x += 42; out.z += 34; }
    }
    return out;
  }

  update(dt, nowSec) {
    const ch = CHAPTERS[state.activeChapter] || CHAPTERS[0];
    if (!state.userOrbited) {
      const k = 1 - Math.exp(-5.2 * dt);
      this.camera.position.lerp(this.targetCamPos, k);
      this.controls.target.lerp(this.targetLookAt, k);
      if (Math.abs(this.camera.fov - this.targetFov) > 0.05) {
        this.camera.fov += (this.targetFov - this.camera.fov) * k;
        this.camera.updateProjectionMatrix();
      }
    }
    this.controls.update();

    let targetYaw = 0, targetRoll = 0, targetPitch = 0, targetTail = 0;
    let targetWing = ch.wingPose === 'hug' ? 0.22 + Math.sin(nowSec * 1.6) * 0.12 : 2.25;

    if (state.activeChapter === 0 || state.activeChapter === 11) {
      targetYaw = -state.pointerNDC.x * 0.28;
      targetPitch = -state.pointerNDC.y * 0.12;
      targetRoll = state.pointerNDC.x * 0.08 + Math.sin(nowSec * 1.1) * 0.025;
      targetTail = Math.sin(nowSec * 1.8) * 0.05;
    } else if (state.activeChapter === 4) {
      targetYaw = Math.sin(nowSec * 0.9) * 0.32;
      targetRoll = Math.sin(nowSec * 1.35) * 0.28;
      targetPitch = Math.cos(nowSec * 0.7) * 0.12;
    } else if (state.activeChapter === 8) {
      targetTail = Math.sin(nowSec * 2.6) * 0.22;
    }

    if (state.clickAnimT > 0) {
      state.clickAnimT = Math.max(0, state.clickAnimT - dt * 0.62);
      const p = 1 - state.clickAnimT;
      const env = Math.sin(p * Math.PI);
      targetRoll += 0.384 * env;
      targetYaw += 0.16 * env;
      targetWing = THREE.MathUtils.lerp(targetWing, 1.25 + Math.sin(p * Math.PI * 4) * 0.35, env);
      targetTail += Math.sin(p * Math.PI * 6) * 0.24 * env;
      if (this.irisBladesMesh) {
        const blink = p > 0.2 && p < 0.5 ? Math.sin(((p - 0.2) / 0.3) * Math.PI) : 0;
        const s = 1 - blink * 0.65;
        this.irisBladesMesh.scale.set(1, s, s);
      }
    } else if (this.irisBladesMesh) {
      this.irisBladesMesh.scale.set(1, 1, 1);
    }

    const animK = 1 - Math.exp(-7.5 * dt);
    this.curHeadYaw += (targetYaw - this.curHeadYaw) * animK;
    this.curHeadRoll += (targetRoll - this.curHeadRoll) * animK;
    this.curHeadPitch += (targetPitch - this.curHeadPitch) * animK;
    this.curWingPitch += (targetWing - this.curWingPitch) * animK;
    this.curTailPitch += (targetTail - this.curTailPitch) * animK;

    const freezeJoints = ch.explode > 0.05 || Boolean(ch.liftPreset) || (ch.subExplode && ch.subExplode.head_open);
    this.neckYawPivot.rotation.z = freezeJoints ? 0 : this.curHeadYaw;
    this.headRollPivot.rotation.x = freezeJoints ? 0 : this.curHeadRoll;
    this.headRollPivot.rotation.y = freezeJoints ? 0 : this.curHeadPitch;
    this.wingLeftPivot.rotation.y = freezeJoints ? 2.25 : this.curWingPitch;
    this.wingRightPivot.rotation.y = freezeJoints ? 2.25 : this.curWingPitch;
    this.tailPivot.rotation.y = freezeJoints ? 0 : this.curTailPitch;

    for (const [key, g] of Object.entries(this.dashedGuides)) g.visible = ch.liftPreset === key;

    const posK = 1 - Math.exp(-6.5 * dt);
    const ghostSet = new Set(ch.ghostGroups || []);
    const invWingQuat = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), -2.25);
    for (const entry of this.entries) {
      if (entry.isProp) continue;
      const delta = this.getSubExplodeOffset(entry, ch);
      if ((entry.group.parent === this.wingLeftPivot || entry.group.parent === this.wingRightPivot) && delta.lengthSq() > 0.001) {
        delta.applyQuaternion(invWingQuat);
      }
      entry.group.position.lerp(entry.basePos.clone().add(delta), posK);

      const isGhost = !entry.isBought && ghostSet.has(entry.chapterGroup);
      const targetOpacity = isGhost ? (entry.chapterGroup === 'head_shell' ? 0.14 : 0.18) : 1.0;
      if (Math.abs(entry.curOpacity - targetOpacity) > 0.004) {
        entry.curOpacity += (targetOpacity - entry.curOpacity) * posK;
        const mat = entry.material;
        const transparent = entry.curOpacity < 0.98;
        if (mat.transparent !== transparent) {
          mat.transparent = transparent;
          mat.depthWrite = !transparent;
          mat.needsUpdate = true;
        }
        mat.opacity = entry.curOpacity;
        if (entry.edgeLine) {
          entry.edgeLine.visible = transparent;
          entry.edgeLine.material.opacity = transparent ? (1 - entry.curOpacity) * 0.32 : 0;
        }
      }
    }

    this.renderer.render(this.scene, this.camera);
    this.renderSvgCallouts(ch);
  }

  cadMmToScreen(cadX, cadY, cadZ) {
    const v = new THREE.Vector3(cadX, cadY, cadZ);
    this.cadRoot.localToWorld(v);
    v.project(this.camera);
    return { x: (v.x * 0.5 + 0.5) * window.innerWidth, y: (-v.y * 0.5 + 0.5) * window.innerHeight, visible: v.z < 1.0 };
  }

  renderSvgCallouts(ch) {
    const svg = document.getElementById('calloutOverlay');
    if (!svg) return;
    const list = ch.callouts || [];
    if (!list.length || window.innerWidth < 720) {
      if (svg.childNodes.length) svg.innerHTML = '';
      return;
    }

    const w = window.innerWidth, h = window.innerHeight;
    const leftItems = [], rightItems = [];
    for (const c of list) {
      let pt;
      if (c.trackPart && this.entryByName.has(c.trackPart)) {
        const box = new THREE.Box3().setFromObject(this.entryByName.get(c.trackPart).mesh);
        const center = new THREE.Vector3();
        box.getCenter(center);
        center.project(this.camera);
        pt = { x: (center.x * 0.5 + 0.5) * w, y: (-center.y * 0.5 + 0.5) * h, visible: center.z < 1.0 };
      } else {
        pt = this.cadMmToScreen(c.pos[0], c.pos[1], c.pos[2]);
      }
      if (!pt.visible) continue;
      const item = { ...c, ax: pt.x, ay: pt.y, ly: pt.y };
      if (c.side === 'left') leftItems.push(item);
      else rightItems.push(item);
    }

    const relax = (arr, minY, maxY) => {
      arr.sort((a, b) => a.ay - b.ay);
      const minGap = 52;
      for (let i = 0; i < arr.length; i++) {
        arr[i].ly = Math.max(minY, Math.min(maxY, arr[i].ay));
        if (i > 0 && arr[i].ly - arr[i - 1].ly < minGap) arr[i].ly = arr[i - 1].ly + minGap;
      }
      for (let i = arr.length - 1; i >= 0; i--) {
        if (arr[i].ly > maxY) arr[i].ly = maxY;
        if (i < arr.length - 1 && arr[i + 1].ly - arr[i].ly < minGap) arr[i].ly = arr[i + 1].ly - minGap;
      }
    };

    const hudEl = document.getElementById('chapterHud');
    const hudTop = hudEl && hudEl.classList.contains('is-visible') ? hudEl.getBoundingClientRect().top : h;
    relax(leftItems, 92, Math.max(180, Math.min(h - 380, hudTop - 42)));
    relax(rightItems, 92, h - 92);

    const leftShelfX = Math.max(220, w * 0.25);
    const rightShelfX = Math.min(w - 285, Math.max(w * 0.72, w - 340));
    const measureStr = (str, pxAscii, pxCjk) => {
      let px = 0;
      for (const ch of String(str || '')) px += ch.charCodeAt(0) > 255 ? pxCjk : pxAscii;
      return px;
    };

    let markup = '';
    const drawSide = (items, isLeft) => {
      for (const it of items) {
        const shelfX = isLeft ? Math.min(leftShelfX, it.ax - 44) : Math.max(rightShelfX, it.ax + 44);
        const elbowX = isLeft ? shelfX + 26 : shelfX - 26;
        const pathD = `M ${it.ax.toFixed(1)} ${it.ay.toFixed(1)} L ${elbowX.toFixed(1)} ${it.ly.toFixed(1)} L ${shelfX.toFixed(1)} ${it.ly.toFixed(1)}`;
        const textAnchor = isLeft ? 'end' : 'start';
        const tx = isLeft ? shelfX - 10 : shelfX + 10;
        const tw = Math.max(measureStr(it.title, 7.2, 11.2), measureStr(it.sub, 6.2, 10.6)) + 14;
        const bgX = isLeft ? tx - tw + 6 : tx - 6;
        markup += `
          <g class="callout-node">
            <path d="${pathD}" class="callout-line-halo" />
            <path d="${pathD}" class="callout-line" />
            <circle cx="${it.ax.toFixed(1)}" cy="${it.ay.toFixed(1)}" r="3.4" class="callout-dot-outer" />
            <circle cx="${it.ax.toFixed(1)}" cy="${it.ay.toFixed(1)}" r="1.4" class="callout-dot-inner" />
            <rect x="${bgX.toFixed(1)}" y="${(it.ly - 16).toFixed(1)}" width="${tw.toFixed(1)}" height="34" rx="2" class="callout-bg" />
            <text x="${tx.toFixed(1)}" y="${(it.ly - 3).toFixed(1)}" text-anchor="${textAnchor}" class="callout-title">${escapeHtml(it.title)}</text>
            <text x="${tx.toFixed(1)}" y="${(it.ly + 12).toFixed(1)}" text-anchor="${textAnchor}" class="callout-sub">${escapeHtml(it.sub)}</text>
          </g>`;
      }
    };
    drawSide(leftItems, true);
    drawSide(rightItems, false);
    svg.innerHTML = markup;
  }

  onResize() {
    this.camera.aspect = window.innerWidth / window.innerHeight;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(window.innerWidth, window.innerHeight);
  }
}

// ==========================================================================
// UTILITY HELPERS
// ==========================================================================
function escapeHtml(str) {
  return String(str ?? '').replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;');
}

function renderInlineCode(str) {
  return escapeHtml(str)
    .replace(/\*\*([^*]+)\*\*/g, '<strong>$1</strong>')
    .replace(/`([^`]+)`/g, '<code>$1</code>');
}

function stripBackticks(str) {
  return String(str ?? '').replace(/`/g, '').replace(/\*\*([^*]+)\*\*/g, '$1');
}

function formatKrw(num) {
  const n = Number(String(num).replace(/[^0-9.-]/g, '')) || 0;
  return '₩' + n.toLocaleString('ko-KR');
}

async function copyText(text, btn) {
  try {
    await navigator.clipboard.writeText(text);
  } catch {
    const ta = document.createElement('textarea');
    ta.value = text;
    document.body.appendChild(ta);
    ta.select();
    document.execCommand('copy');
    ta.remove();
  }
  if (btn) {
    const orig = btn.textContent;
    btn.textContent = '복사됨 ✓';
    btn.classList.add('is-copied');
    setTimeout(() => {
      btn.textContent = orig;
      btn.classList.remove('is-copied');
    }, 1400);
  }
}

// ==========================================================================
// UI INITIALIZERS: COLORWAYS, CHAPTER RAIL & SCROLLYTELLING SYNC
// ==========================================================================
function initColorways(viewer) {
  const bar = document.getElementById('swatchBar');
  const caption = document.getElementById('swatchCaption');
  if (!bar) return;

  const setColorway = (idx) => {
    state.colorwayIndex = idx;
    const cw = COLORWAYS[idx];
    document.documentElement.style.setProperty('--accent', cw.accent);
    document.documentElement.style.setProperty('--wordmark', cw.wordmark);
    if (caption) caption.textContent = cw.label;
    bar.querySelectorAll('.swatch-btn').forEach((b, i) => {
      const active = i === idx;
      b.classList.toggle('is-active', active);
      b.setAttribute('aria-checked', String(active));
    });
    if (viewer) viewer.applyColorway(cw);
  };

  bar.innerHTML = COLORWAYS.map(
    (cw, i) => `
      <button type="button" class="swatch-btn ${i === 0 ? 'is-active' : ''}" role="radio" aria-checked="${i === 0}" aria-label="${escapeHtml(cw.label)}" title="${escapeHtml(cw.label)}" data-cw="${i}">
        <span class="swatch-disc" style="background: linear-gradient(135deg, ${cw.sw1} 52%, ${cw.sw2} 52%);"></span>
      </button>`
  ).join('');

  bar.addEventListener('click', (e) => {
    const btn = e.target.closest('.swatch-btn');
    if (btn) setColorway(Number(btn.dataset.cw));
  });

  setColorway(0);
}

function initChapterRail() {
  const rail = document.getElementById('chapterRail');
  if (!rail) return;
  rail.innerHTML = CHAPTERS.map(
    (ch) => `
      <button type="button" class="rail-btn ${ch.id === 0 ? 'is-active' : ''}" data-rail-ch="${ch.id}" aria-label="${escapeHtml(ch.railTitle)}">
        <span>${String(ch.id).padStart(2, '0')}</span>
        <span class="rail-tooltip">${escapeHtml(ch.railTitle)}</span>
      </button>`
  ).join('');
  rail.addEventListener('click', (e) => {
    const btn = e.target.closest('.rail-btn');
    if (btn) jumpToChapter(Number(btn.dataset.railCh));
  });
}

function jumpToChapter(chId) {
  const target = document.getElementById(`chapter-${chId}`);
  if (!target) return;
  state.userOrbited = false;
  const resetBtn = document.getElementById('btnResetCamera');
  if (resetBtn) resetBtn.hidden = true;
  target.scrollIntoView({ behavior: 'smooth', block: 'start' });
}

function renderChapterHud(ch) {
  const hud = document.getElementById('chapterHud');
  const wordmark = document.getElementById('heroWordmark');
  const heroOverlay = document.getElementById('heroOverlay');
  if (!hud) return;

  const isHero = ch.id === 0;
  hud.classList.toggle('is-visible', !isHero);
  if (!isHero) {
    if (wordmark) wordmark.style.opacity = '0';
    if (heroOverlay) {
      heroOverlay.style.opacity = '0';
      heroOverlay.style.pointerEvents = 'none';
    }
    document.getElementById('hudEyebrow').textContent = ch.eyebrow;
    document.getElementById('hudTitle').innerHTML = ch.titleHtml;
    document.getElementById('hudSubEn').textContent = ch.subEn;
    document.getElementById('hudDesc').textContent = ch.desc;
    document.getElementById('hudKpis').innerHTML = (ch.kpis || [])
      .map(
        (k) => `
        <div class="kpi-item">
          <span class="kpi-value">${escapeHtml(k.v)}${k.u ? `<span class="kpi-unit">${escapeHtml(k.u)}</span>` : ''}</span>
          <span class="kpi-label">${escapeHtml(k.l)}</span>
        </div>`
      )
      .join('');
  }
  document.querySelectorAll('.rail-btn').forEach((b) => b.classList.toggle('is-active', Number(b.dataset.railCh) === ch.id));
}

function initScrollSync(viewer) {
  const steps = Array.from(document.querySelectorAll('.scrolly-step'));
  const wordmark = document.getElementById('heroWordmark');
  const heroOverlay = document.getElementById('heroOverlay');
  const topNav = document.getElementById('topNav');
  const rail = document.getElementById('chapterRail');
  const act1 = document.getElementById('act1');

  const onScroll = () => {
    const scrollY = window.scrollY;
    const vh = window.innerHeight || 900;

    const heroFade = Math.max(0, 1 - scrollY / (vh * 0.52));
    if (wordmark) {
      wordmark.style.opacity = String((0.42 * heroFade).toFixed(3));
      wordmark.style.transform = `translateY(${(-scrollY * 0.14).toFixed(1)}px)`;
    }
    if (heroOverlay) {
      heroOverlay.style.opacity = String(heroFade.toFixed(3));
      heroOverlay.style.pointerEvents = heroFade > 0.15 ? 'auto' : 'none';
    }

    const act1Rect = act1.getBoundingClientRect();
    if (topNav) topNav.classList.toggle('is-scrolled', act1Rect.bottom < vh * 0.9);
    if (rail) rail.classList.toggle('is-hidden', act1Rect.bottom < vh * 0.45);

    const centerY = vh * 0.48;
    let bestIdx = 0;
    let bestDist = Infinity;
    for (let i = 0; i < steps.length; i++) {
      const r = steps[i].getBoundingClientRect();
      const dist = Math.abs((r.top + r.bottom) * 0.5 - centerY);
      if (dist < bestDist) {
        bestDist = dist;
        bestIdx = i;
      }
    }

    if (bestIdx !== state.activeChapter) {
      state.activeChapter = bestIdx;
      state.userOrbited = false;
      const btn = document.getElementById('btnResetCamera');
      if (btn) btn.hidden = true;
      const ch = CHAPTERS[bestIdx] || CHAPTERS[0];
      renderChapterHud(ch);
      viewer.applyChapterState(ch);
    }
  };
  window.addEventListener('scroll', onScroll, { passive: true });
  onScroll();
}

// ==========================================================================
// ACT 2 — TAB 1: FILTERABLE 22-ITEM BOM + STAGE-1 TEST KIT (₩73,300) FILTER
// ==========================================================================
function getBomCautionBadges(item) {
  const id = item.item_id || '';
  const badges = [];
  if (id === 'CMP-01') badges.push({ text: '필수: Pi Zero 2 WH (공장 40핀 장착형 · W 금지)', critical: true });
  if (id === 'PWR-01') badges.push({ text: '필수: 노란 XT30 암 · 55×30×15.5mm 이내 (XT60 금지)', critical: true });
  if (id === 'PWR-02') badges.push({ text: '필수: 5.0V 점퍼 고정 확인 (6.0V 금지)', critical: true });
  if (id === 'PWR-03') badges.push({ text: '핵심 해결 #1: UBEC 맨선 입력을 주황 레버로 5초 결선!', critical: false });
  if (id === 'BUS-01') badges.push({ text: '핵심 해결 #2: 핀헤더+초록 단자대 완조립(Assembled) 필수!', critical: true });
  if (id === 'MEC-01') badges.push({ text: '핵심 해결 #3: MR52ZZ (내경 2.0mm = M2 볼트 0.00mm 유격!)', critical: false });
  if (id === 'OPT-02') badges.push({ text: '필수: Pi Zero용 좁은 22핀(0.5mm) 리본 포함 옵션', critical: true });
  if (id === 'SEN-01' || id === 'SEN-02') badges.push({ text: '확인: 2.54mm 핀헤더 조립 완료 옵션 선택', critical: false });
  return badges;
}

function renderBomTable() {
  const tbody = document.getElementById('bomTableBody');
  const totalEl = document.getElementById('bomTotalKrw');
  const countEl = document.getElementById('bomVisibleCount');
  const labelEl = document.getElementById('bomSumLabel');
  if (!tbody) return;

  const isStage1 = state.bomCategory === 'stage1';
  const isRobotOnly = state.bomCategory === 'robot_only';
  const q = state.bomQuery.trim().toLowerCase();

  const filtered = state.bomItems.filter((it) => {
    if (isStage1 && !(Number(it.stage1_qty) > 0)) return false;
    else if (isRobotOnly && !it.is_robot_part) return false;
    else if (!isStage1 && !isRobotOnly && state.bomCategory !== 'all' && it.category !== state.bomCategory) return false;
    if (!q) return true;
    const hay = `${it.item_id} ${it.part_name} ${it.exact_model_or_spec} ${it.aliexpress_exact_search_keyword} ${it.category}`.toLowerCase();
    return hay.includes(q);
  });

  const sumKrw = filtered.reduce((acc, it) => acc + (isStage1 ? Number(it.stage1_subtotal_krw) || 0 : Number(it.subtotal_krw) || 0), 0);
  if (totalEl) totalEl.textContent = formatKrw(sumKrw);
  if (labelEl) {
    if (isStage1) labelEl.textContent = '1단계 테스트 카트 합계 (공차·전장 검증용)';
    else if (isRobotOnly) labelEl.textContent = '순수 로봇 부품 합계 (15모터·SK16·전장·베어링)';
    else labelEl.textContent = '표시 항목 합계 (올인: 필라멘트·충전기·드라이버 포함)';
  }
  if (countEl) {
    countEl.textContent = isStage1
      ? `${filtered.length}개 품목 (BOM_v6_TEST_KIT_STAGE1.csv 1:1 일치 · 2× MG92B + 250g 테스트 스풀)`
      : `${filtered.length} / ${state.bomItems.length}개 품목 · 로봇 본품 ₩154,600 · 실장 444.2 g`;
  }

  if (!filtered.length) {
    tbody.innerHTML = `<tr><td colspan="6" style="text-align:center; padding:32px; color:var(--muted);">검색 조건에 맞는 부품이 없습니다.</td></tr>`;
    return;
  }

  tbody.innerHTML = filtered
    .map((it) => {
      const badges = getBomCautionBadges(it)
        .map((b) => `<span class="warn-badge ${b.critical ? 'is-critical' : ''}">⚠ ${escapeHtml(b.text)}</span>`)
        .join('');
      const stage1Badge = isStage1
        ? `<span class="warn-badge">★ 1단계 테스트 수량: ${it.item_id === 'FIL-01' ? '250g 블랙 1롤' : `${it.stage1_qty}개`}</span>`
        : '';
      const qtyOn = it.qty_on_robot ?? '-';
      const qtySp = it.qty_with_spares ?? '-';
      const qtyLabel = isStage1
        ? `<strong>${it.stage1_qty}</strong>`
        : String(qtyOn) === String(qtySp)
          ? `${qtyOn}`
          : `${qtyOn} <span style="color:var(--muted)">(${qtySp})</span>`;
      const massTotal = ((Number(it.unit_mass_g) || 0) * (Number(qtyOn) || 0)).toFixed(1);
      const rowSub = isStage1 ? it.stage1_subtotal_krw : it.subtotal_krw;

      return `
        <tr>
          <td>
            <span class="bom-id-code">${escapeHtml(it.item_id)}</span>
            <span class="bom-cat-tag">${escapeHtml(it.category)}</span>
          </td>
          <td>
            <div class="bom-name">${escapeHtml(it.part_name)}</div>
            <div class="bom-spec">${escapeHtml(it.exact_model_or_spec)}</div>
            ${badges || stage1Badge ? `<div class="bom-badges">${stage1Badge}${badges}</div>` : ''}
          </td>
          <td class="num">${qtyLabel}</td>
          <td class="num">${massTotal} g</td>
          <td class="num"><strong>${formatKrw(rowSub)}</strong></td>
          <td>
            <div class="bom-kw-box">
              <span class="bom-kw-text">${escapeHtml(it.aliexpress_exact_search_keyword)}</span>
              <button type="button" class="copy-mini-btn" data-copy-kw="${escapeHtml(it.aliexpress_exact_search_keyword)}">검색어 복사</button>
            </div>
          </td>
        </tr>`;
    })
    .join('');
}

function initBomControls() {
  const pills = document.getElementById('bomCategoryPills');
  const search = document.getElementById('bomSearchInput');
  const tbody = document.getElementById('bomTableBody');

  if (pills) {
    pills.addEventListener('click', (e) => {
      const btn = e.target.closest('.pill');
      if (!btn) return;
      state.bomCategory = btn.dataset.cat;
      pills.querySelectorAll('.pill').forEach((p) => p.classList.toggle('is-active', p === btn));
      renderBomTable();
    });
  }
  if (search) {
    search.addEventListener('input', (e) => {
      state.bomQuery = e.target.value;
      renderBomTable();
    });
  }
  if (tbody) {
    tbody.addEventListener('click', (e) => {
      const btn = e.target.closest('[data-copy-kw]');
      if (btn) copyText(btn.dataset.copyKw, btn);
    });
  }
  renderBomTable();
}

// ==========================================================================
// ACT 2 — TAB 2: TRUE-TO-SCALE 10 v6.0 VECTOR SVG MODULES ATLAS
// ==========================================================================
function buildModuleSvg(mod) {
  const S = SCALE_MODULES_PX_PER_MM;
  const W = mod.w * S;
  const H = mod.h * S;
  const pad = 2;
  let inner = '';

  const cornerHoles = (w, h, inset = 3.0, r = 1.35) =>
    [[inset, inset], [w - inset, inset], [inset, h - inset], [w - inset, h - inset]]
      .map(([x, y]) => `<circle cx="${x * S}" cy="${y * S}" r="${(r + 0.65) * S}" fill="#c9a554"/><circle cx="${x * S}" cy="${y * S}" r="${r * S}" fill="#f6f5f0"/>`)
      .join('');

  switch (mod.kind) {
    case 'pi_zero': {
      let pins = '';
      for (let i = 0; i < 20; i++) {
        const px = (7.2 + i * 2.54) * S;
        pins += `<circle cx="${px}" cy="${2.6 * S}" r="${0.65 * S}" fill="#d8b454" stroke="#1b1c1e" stroke-width="0.6"/>`;
        pins += `<circle cx="${px}" cy="${5.14 * S}" r="${0.65 * S}" fill="#d8b454" stroke="#1b1c1e" stroke-width="0.6"/>`;
      }
      inner = `
        <rect x="0" y="0" width="${W}" height="${H}" rx="${3 * S}" fill="#226c42" stroke="#174d2e" stroke-width="1"/>
        <rect x="${5.5 * S}" y="${1.1 * S}" width="${52.5 * S}" height="${5.5 * S}" rx="2" fill="#18191b"/>
        ${pins}
        <rect x="${23 * S}" y="${10 * S}" width="${13.5 * S}" height="${13.5 * S}" rx="2" fill="#b7bbc0" stroke="#7d8187" stroke-width="0.8"/>
        <text x="${29.75 * S}" y="${17.4 * S}" font-family="IBM Plex Mono" font-size="7" fill="#2c2e33" text-anchor="middle">RP3A0</text>
        <rect x="0" y="${9 * S}" width="${10 * S}" height="${12 * S}" fill="#aeb3ba" stroke="#6f747b" stroke-width="0.8"/>
        <rect x="${58 * S}" y="${7 * S}" width="${7 * S}" height="${16 * S}" fill="#ede9dd" stroke="#7d7a72" stroke-width="0.8"/>
        <rect x="${38.5 * S}" y="${25.5 * S}" width="${7.5 * S}" height="${4.5 * S}" fill="#c6cacf" stroke="#6f747b" stroke-width="0.7"/>
        <rect x="${50.5 * S}" y="${25.5 * S}" width="${7.5 * S}" height="${4.5 * S}" fill="#c6cacf" stroke="#6f747b" stroke-width="0.7"/>
        ${cornerHoles(65, 30, 3.5, 1.35)}`;
      break;
    }
    case 'pca9685': {
      let banks = '';
      for (let i = 0; i < 16; i++) {
        const px = (8.5 + i * 2.85) * S;
        banks += `<circle cx="${px}" cy="${15.5 * S}" r="${0.7 * S}" fill="#e2be29"/>`;
        banks += `<circle cx="${px}" cy="${18.4 * S}" r="${0.7 * S}" fill="#c83e31"/>`;
        banks += `<circle cx="${px}" cy="${21.3 * S}" r="${0.7 * S}" fill="#18191c"/>`;
      }
      inner = `
        <rect x="0" y="0" width="${W}" height="${H}" rx="${2 * S}" fill="#1d4f9c" stroke="#13366e" stroke-width="1"/>
        <rect x="${12 * S}" y="${1.5 * S}" width="${11 * S}" height="${8.5 * S}" rx="1.5" fill="#238c47" stroke="#165e2e" stroke-width="0.9"/>
        <circle cx="${15.2 * S}" cy="${5.7 * S}" r="${2 * S}" fill="#c7cbd1" stroke="#165e2e" stroke-width="0.7"/>
        <circle cx="${19.8 * S}" cy="${5.7 * S}" r="${2 * S}" fill="#c7cbd1" stroke="#165e2e" stroke-width="0.7"/>
        <circle cx="${29 * S}" cy="${6.2 * S}" r="${3.8 * S}" fill="#1a1c22" stroke="#858b96" stroke-width="0.8"/>
        <rect x="${37 * S}" y="${3.2 * S}" width="${10 * S}" height="${6.5 * S}" rx="1" fill="#181a1f"/>
        <text x="${42 * S}" y="${7.4 * S}" font-family="IBM Plex Mono" font-size="6.2" fill="#d9e7ff" text-anchor="middle">0x40</text>
        <rect x="${6.5 * S}" y="${13.8 * S}" width="${48 * S}" height="${9.2 * S}" rx="1.2" fill="#152b54"/>
        ${banks}
        ${cornerHoles(62, 25.4, 2.8, 1.15)}`;
      break;
    }
    case 'wago': {
      inner = `
        <rect x="0" y="0" width="${12.2 * S}" height="${H}" rx="${1.5 * S}" fill="#d8d6ce" stroke="#6f6d66" stroke-width="1"/>
        <rect x="${13.8 * S}" y="0" width="${12.2 * S}" height="${H}" rx="${1.5 * S}" fill="#d8d6ce" stroke="#6f6d66" stroke-width="1"/>
        <rect x="${1.6 * S}" y="${11.8 * S}" width="${9.0 * S}" height="${5.0 * S}" fill="#c4834b"/>
        <rect x="${15.4 * S}" y="${11.8 * S}" width="${9.0 * S}" height="${5.0 * S}" fill="#c4834b"/>
        <rect x="${1.3 * S}" y="${1.5 * S}" width="${4.3 * S}" height="${10.0 * S}" rx="1" fill="#ea6c1c" stroke="#9e430c" stroke-width="0.7"/>
        <rect x="${6.6 * S}" y="${1.5 * S}" width="${4.3 * S}" height="${10.0 * S}" rx="1" fill="#ea6c1c" stroke="#9e430c" stroke-width="0.7"/>
        <rect x="${15.1 * S}" y="${1.5 * S}" width="${4.3 * S}" height="${10.0 * S}" rx="1" fill="#ea6c1c" stroke="#9e430c" stroke-width="0.7"/>
        <rect x="${20.4 * S}" y="${1.5 * S}" width="${4.3 * S}" height="${10.0 * S}" rx="1" fill="#ea6c1c" stroke="#9e430c" stroke-width="0.7"/>`;
      break;
    }
    case 'lipo': {
      inner = `
        <rect x="0" y="0" width="${W}" height="${H}" rx="${2.4 * S}" fill="#2b303a" stroke="#181b21" stroke-width="1"/>
        <rect x="${4 * S}" y="${4 * S}" width="${W - 8 * S}" height="${H - 8 * S}" rx="2" fill="#234b9e" opacity="0.9"/>
        <text x="${W * 0.45}" y="${H * 0.46}" font-family="IBM Plex Mono" font-size="9.5" font-weight="600" fill="#f6f5f0" text-anchor="middle">2S 7.4V 850mAh</text>
        <text x="${W * 0.45}" y="${H * 0.68}" font-family="IBM Plex Mono" font-size="7.5" fill="#c7d8fa" text-anchor="middle">35C–45C · XT30-F</text>
        <rect x="${W - 9 * S}" y="${5 * S}" width="${9 * S}" height="${9 * S}" rx="1.5" fill="#e6b822" stroke="#99770e" stroke-width="0.9"/>
        <text x="${W - 4.5 * S}" y="${10.3 * S}" font-family="IBM Plex Mono" font-size="6.5" font-weight="600" fill="#181817" text-anchor="middle">XT30</text>`;
      break;
    }
    case 'ubec': {
      let fins = '';
      for (let i = 0; i < 6; i++) fins += `<line x1="${(5 + i * 5.2) * S}" y1="${2.5 * S}" x2="${(5 + i * 5.2) * S}" y2="${19.5 * S}" stroke="#444852" stroke-width="2"/>`;
      inner = `
        <rect x="0" y="0" width="${W}" height="${H}" rx="${2 * S}" fill="#23252b" stroke="#141518" stroke-width="1"/>
        ${fins}
        <rect x="${12 * S}" y="${5.2 * S}" width="${20 * S}" height="${11.6 * S}" rx="1.5" fill="#16181c" stroke="#535760" stroke-width="0.7"/>
        <text x="${22 * S}" y="${10.5 * S}" font-family="IBM Plex Mono" font-size="7.8" font-weight="600" fill="#f6f5f0" text-anchor="middle">UBEC 8A</text>
        <text x="${22 * S}" y="${14.5 * S}" font-family="IBM Plex Mono" font-size="6.5" fill="#a9c4ff" text-anchor="middle">5.0V FIX</text>
        <rect x="${34.5 * S}" y="${7 * S}" width="${4.5 * S}" height="${8 * S}" rx="1" fill="#c83e31"/>`;
      break;
    }
    case 'audio': {
      inner = `
        <rect x="0" y="0" width="${W}" height="${H}" rx="${2.2 * S}" fill="#2b2e35" stroke="#18191d" stroke-width="1"/>
        <circle cx="${10 * S}" cy="${10 * S}" r="${6.8 * S}" fill="#181a1f" stroke="#535761" stroke-width="1"/>
        <circle cx="${10 * S}" cy="${10 * S}" r="${3.4 * S}" fill="#2a2d34"/>
        <circle cx="${22 * S}" cy="${7 * S}" r="${2.6 * S}" fill="#16181c" stroke="#7d828c" stroke-width="0.8"/>
        <text x="${22 * S}" y="${15.5 * S}" font-family="IBM Plex Mono" font-size="6.5" fill="#b7bcc6" text-anchor="middle">UAC</text>`;
      break;
    }
    case 'iris_cam': {
      const cx = W * 0.5, cy = H * 0.5;
      let blades = '';
      for (let i = 0; i < 10; i++) {
        const a = (i * 36 * Math.PI) / 180;
        blades += `<line x1="${cx + Math.cos(a) * 11 * S}" y1="${cy + Math.sin(a) * 11 * S}" x2="${cx + Math.cos(a + 0.95) * 4.8 * S}" y2="${cy + Math.sin(a + 0.95) * 4.8 * S}" stroke="#4e5563" stroke-width="1.2"/>`;
      }
      inner = `
        <rect x="${0.5 * S}" y="${1 * S}" width="${25 * S}" height="${24 * S}" rx="${1.8 * S}" fill="#1e613c" stroke="#144429" stroke-width="1"/>
        <circle cx="${cx}" cy="${cy}" r="${12.8 * S}" fill="#272c35" stroke="#15181e" stroke-width="1.2"/>
        <circle cx="${cx}" cy="${cy}" r="${10.5 * S}" fill="#161920"/>
        ${blades}
        <circle cx="${cx}" cy="${cy}" r="${4.6 * S}" fill="#080a0f" stroke="#3c4352" stroke-width="0.9"/>
        <circle cx="${cx - 1.6 * S}" cy="${cy - 1.6 * S}" r="${1.1 * S}" fill="#9ab8e8" opacity="0.8"/>
        <rect x="${W - 1.5 * S}" y="${cy - 1.5 * S}" width="${2.5 * S}" height="${3 * S}" rx="1" fill="#c9a554"/>`;
      break;
    }
    case 'mpu6050': {
      let pins = '';
      for (let i = 0; i < 8; i++) pins += `<circle cx="${(2.0 + i * 2.4) * S}" cy="${13.8 * S}" r="${0.65 * S}" fill="#d8b454"/>`;
      inner = `
        <rect x="0" y="0" width="${W}" height="${H}" rx="${1.6 * S}" fill="#1d4f9c" stroke="#123469" stroke-width="1"/>
        <rect x="${8.2 * S}" y="${4.6 * S}" width="${4.6 * S}" height="${4.6 * S}" rx="0.7" fill="#141518" stroke="#7d98c4" stroke-width="0.7"/>
        ${pins}
        <text x="${W * 0.5}" y="${11.8 * S}" font-family="IBM Plex Mono" font-size="6.0" fill="#d9e8ff" text-anchor="middle">0x68</text>`;
      break;
    }
    case 'iris_servo': {
      inner = `
        <rect x="0" y="${2 * S}" width="${W}" height="${13 * S}" rx="${1.5 * S}" fill="#234b9e" stroke="#16326e" stroke-width="1"/>
        <circle cx="${14.5 * S}" cy="${8.5 * S}" r="${3.6 * S}" fill="#f0ede4" stroke="#6d6a62" stroke-width="0.8"/>
        <rect x="${4 * S}" y="${7.2 * S}" width="${11 * S}" height="${2.6 * S}" rx="1" fill="#f0ede4"/>
        <text x="${7.2 * S}" y="${13.8 * S}" font-family="IBM Plex Mono" font-size="6.0" fill="#d7e6ff" text-anchor="middle">CH14</text>`;
      break;
    }
    case 'tof': {
      inner = `
        <rect x="0" y="0" width="${W}" height="${H}" rx="${1.4 * S}" fill="#5c2a82" stroke="#3c1a57" stroke-width="1"/>
        <rect x="${4.2 * S}" y="${2.4 * S}" width="${4.8 * S}" height="${3.4 * S}" rx="0.6" fill="#0d1018" stroke="#b38cd1" stroke-width="0.7"/>
        <text x="${W * 0.5}" y="${8.9 * S}" font-family="IBM Plex Mono" font-size="5.6" fill="#eddbf9" text-anchor="middle">0x29</text>`;
      break;
    }
  }
  return `<svg width="${(W + pad * 2).toFixed(1)}" height="${(H + pad * 2).toFixed(1)}" viewBox="${-pad} ${-pad} ${W + pad * 2} ${H + pad * 2}" aria-hidden="true">${inner}</svg>`;
}

function renderBoardsAtlas() {
  const grid = document.getElementById('boardsGrid');
  const inspector = document.getElementById('boardInspector');
  if (!grid) return;

  grid.innerHTML = BOARDS_DATA.map(
    (mod) => `
      <button type="button" class="board-card" data-board-id="${mod.id}">
        <div class="board-svg-wrap">${buildModuleSvg(mod)}</div>
        <div class="board-name">${escapeHtml(mod.name)}</div>
        <div class="board-role-ko">${escapeHtml(mod.nameKo)}</div>
        <div class="board-meta">${mod.w} × ${mod.h} × ${mod.t} MM · ${escapeHtml(mod.mass)}</div>
        <span class="board-addr">${escapeHtml(mod.addr)}</span>
      </button>`
  ).join('');

  const showBoardDetail = (id) => {
    const mod = BOARDS_DATA.find((m) => m.id === id);
    if (!mod || !inspector) return;
    state.selectedBoardId = id;
    grid.querySelectorAll('.board-card').forEach((c) => c.classList.toggle('is-selected', c.dataset.boardId === id));
    inspector.hidden = false;
    inspector.innerHTML = `
      <div>
        <div class="sub-eyebrow">${escapeHtml(mod.code)} · ${escapeHtml(mod.addr)}</div>
        <h4 class="inspector-title">${escapeHtml(mod.name)} — ${escapeHtml(mod.nameKo)}</h4>
        <p style="margin:6px 0 0; font-size:13px; color:var(--ink-soft); line-height:1.6;">${escapeHtml(mod.note)}</p>
      </div>
      <dl class="inspector-kv">
        <dt>실척 치수</dt><dd>${mod.w} × ${mod.h} × ${mod.t} mm (${escapeHtml(mod.mass)})</dd>
        <dt>공급 전압</dt><dd>${escapeHtml(mod.voltage)}</dd>
        <dt>인터페이스</dt><dd>${escapeHtml(mod.iface)}</dd>
        <dt>장착 위치</dt><dd>${escapeHtml(mod.location)}</dd>
        <dt>무가공 플러그</dt><dd>${escapeHtml(mod.plug)}</dd>
      </dl>`;
  };

  grid.addEventListener('click', (e) => {
    const card = e.target.closest('.board-card');
    if (card) showBoardDetail(card.dataset.boardId);
  });
  showBoardDetail('pca9685');
}

// ==========================================================================
// ACT 2 — TAB 3: PROPORTIONAL-LENGTH CH 0..14 HARNESS + 5x 12:1 CONNECTORS
// ==========================================================================
function renderHarnessDiagram() {
  const container = document.getElementById('harnessContainer');
  const tooltip = document.getElementById('harnessTooltip');
  if (!container) return;

  const pxPerMm = 0.88;
  const busX = 408;
  const rowH = 44;
  const groupGap = 38;
  let y = 24;
  const layout = [];

  for (const grp of HARNESS_GROUPS) {
    const startY = y;
    const rowsPos = [];
    for (const r of grp.rows) {
      rowsPos.push({ ...r, y: y + 18 });
      y += rowH;
    }
    layout.push({ ...grp, startY, endY: y - 10, rows: rowsPos });
    y += groupGap;
  }
  const totalH = y + 26;
  const totalW = 1060;

  let svg = `<svg viewBox="0 0 ${totalW} ${totalH}" xmlns="http://www.w3.org/2000/svg" role="img" aria-label="KKACHI-Droid v6.0 CH 0..14 PWM 및 I2C 하네스 다이어그램">`;

  for (const grp of layout) {
    svg += `
      <text x="${busX}" y="${grp.startY - 6}" font-family="IBM Plex Mono" font-size="10.5" font-weight="600" letter-spacing="0.09em" fill="#141413">${escapeHtml(grp.group)}</text>
      <text x="${busX + 196}" y="${grp.startY - 6}" font-family="IBM Plex Mono" font-size="9.5" letter-spacing="0.06em" fill="#6e6c66">${escapeHtml(grp.sub)}</text>
      <line x1="${busX}" y1="${grp.startY + 4}" x2="${busX}" y2="${grp.endY}" stroke="#141413" stroke-width="2.4" />`;

    for (const r of grp.rows) {
      svg += `
        <text x="8" y="${r.y + 1}" font-family="IBM Plex Mono" font-size="10.5" font-weight="600" letter-spacing="0.06em" fill="#141413">${escapeHtml(r.label)}</text>
        <text x="8" y="${r.y + 15}" font-family="IBM Plex Mono" font-size="9" letter-spacing="0.03em" fill="#6e6c66">${escapeHtml(r.detail)}</text>
        <text x="${busX - 12}" y="${r.y + 1}" font-family="IBM Plex Mono" font-size="10" font-weight="600" fill="#141413" text-anchor="end">${escapeHtml(r.port)}</text>
        <text x="${busX - 12}" y="${r.y + 13}" font-family="IBM Plex Mono" font-size="8.5" fill="#6e6c66" text-anchor="end">${escapeHtml(r.conn)}</text>`;

      let cx = busX + 2;
      const numLines = Math.min(r.conductors, 6);
      const lineSpacing = numLines >= 6 ? 1.8 : 2.3;
      const halfSpan = ((numLines - 1) * lineSpacing) / 2;

      for (const seg of r.segments) {
        const segW = Math.max(36, seg.len * pxPerMm);
        const badgeW = seg.badge.length <= 3 ? 32 : Math.max(40, seg.badge.length * 7.2 + 10);
        const x1 = cx, x2 = cx + segW;
        let wires = '';
        for (let l = 0; l < numLines; l++) {
          const ly = r.y - halfSpan + l * lineSpacing;
          wires += `<line x1="${x1.toFixed(1)}" y1="${ly.toFixed(1)}" x2="${x2.toFixed(1)}" y2="${ly.toFixed(1)}" class="seg-wire" stroke="#353430" stroke-width="0.95" />`;
        }
        const badgeFill = seg.badgeType === 'sensor' ? '#234b9e' : seg.badgeType === 'power' ? '#c25216' : seg.badgeType === 'hub' ? '#2c3038' : '#141413';
        const dataAttr = `data-tt-title="${escapeHtml(r.label + ' · ' + seg.len + ' mm')}" data-tt-sku="${escapeHtml(seg.sku)}" data-tt-sig="${escapeHtml(seg.signals)}" data-tt-cond="${r.conductors} pins"`;
        svg += `
          <g class="harness-seg-hit" ${dataAttr}>
            <rect x="${x1.toFixed(1)}" y="${(r.y - 12).toFixed(1)}" width="${(segW + badgeW + 4).toFixed(1)}" height="28" fill="transparent" />
            ${wires}
            <text x="${((x1 + x2) * 0.5).toFixed(1)}" y="${(r.y + halfSpan + 12).toFixed(1)}" class="seg-len" font-family="IBM Plex Mono" font-size="9" fill="#6e6c66" text-anchor="middle">${seg.len}</text>
            <rect x="${(x2 + 2).toFixed(1)}" y="${(r.y - 8.5).toFixed(1)}" width="${badgeW}" height="17" rx="2" fill="${badgeFill}" />
            <text x="${(x2 + 2 + badgeW * 0.5).toFixed(1)}" y="${(r.y + 3.5).toFixed(1)}" font-family="IBM Plex Mono" font-size="9.2" font-weight="600" fill="#f6f5f0" text-anchor="middle">${escapeHtml(seg.badge)}</text>
          </g>`;
        cx = x2 + badgeW + 5;
      }
    }
  }

  // Right-side Engineering Honesty Note (clear of Power rows)
  const noteX = 682;
  const noteY = layout[0].startY + 4;
  svg += `
    <g transform="translate(${noteX}, ${noteY})">
      <rect x="0" y="0" width="370" height="142" fill="#fbfaf7" stroke="#cbc6bb" stroke-width="1" />
      <text x="16" y="22" font-family="IBM Plex Mono" font-size="10" font-weight="600" letter-spacing="0.09em" fill="#234b9e">ZERO-TOOL POWER &amp; PWM SAFETY NOTE</text>
      <foreignObject x="16" y="29" width="338" height="108">
        <div xmlns="http://www.w3.org/1999/xhtml" style="font-family: Pretendard, sans-serif; font-size: 11px; line-height: 1.52; color: #3a3935; word-break: keep-all;">
          <p style="margin:0 0 5px;"><strong>WAGO 221-412 + PCA9685 초록 단자대:</strong> UBEC 맨선 입력은 주황 레버 2개로 5초 결선하고, 5.0V 출력 #1은 PCA9685 초록 나사 단자대에 M2 드라이버로 고정합니다.</p>
          <p style="margin:0;"><strong>혼 체결 전 영점 필수:</strong> 15개 서보(CH 0..14)는 <code>--center-servos</code>(1500 µs) 정렬 후 볼트를 조이며, 날개(CH 11·12)는 +1.10 rad 중립으로 장착합니다.</p>
        </div>
      </foreignObject>
    </g>`;

  const barY = totalH - 12;
  const barX2 = totalW - 10;
  const barX1 = barX2 - 100 * pxPerMm;
  svg += `
    <text x="${barX1 - 12}" y="${barY}" font-family="IBM Plex Mono" font-size="10" letter-spacing="0.08em" fill="#6e6c66" text-anchor="end">PROPORTIONAL LENGTH   100 MM</text>
    <path d="M ${barX1} ${barY - 6} L ${barX1} ${barY} L ${barX2} ${barY} L ${barX2} ${barY - 6}" fill="none" stroke="#141413" stroke-width="1.2" />
  </svg>`;

  container.innerHTML = svg;

  container.addEventListener('mousemove', (e) => {
    const hit = e.target.closest('.harness-seg-hit');
    if (!hit || !tooltip) {
      if (tooltip) tooltip.hidden = true;
      return;
    }
    tooltip.hidden = false;
    tooltip.innerHTML = `
      <div class="tt-head">${escapeHtml(hit.dataset.ttTitle)} · ${escapeHtml(hit.dataset.ttCond)}</div>
      <div>${escapeHtml(hit.dataset.ttSig)}</div>
      <div class="tt-meta">SKU: ${escapeHtml(hit.dataset.ttSku)}</div>`;
    tooltip.style.left = `${Math.min(window.innerWidth - 330, e.clientX + 14)}px`;
    tooltip.style.top = `${Math.max(14, e.clientY - 76)}px`;
  });
  container.addEventListener('mouseleave', () => {
    if (tooltip) tooltip.hidden = true;
  });
}

function buildConnectorFaceSvg(kind) {
  if (kind === 'xt30') {
    return `
      <svg width="128" height="62" viewBox="0 0 128 62" aria-hidden="true">
        <text x="32" y="13" font-family="IBM Plex Mono" font-size="9.5" fill="#6e6c66" text-anchor="middle">1 (+)</text>
        <text x="86" y="13" font-family="IBM Plex Mono" font-size="9.5" fill="#6e6c66" text-anchor="middle">2 (−)</text>
        <path d="M 8 20 L 96 20 L 114 31 L 114 45 L 96 56 L 8 56 Z" fill="#e6b822" stroke="#141413" stroke-width="1.4" />
        <circle cx="34" cy="38" r="10.5" fill="#c83e31" stroke="#141413" stroke-width="1.2"/>
        <circle cx="34" cy="38" r="4.5" fill="#d9b252"/>
        <circle cx="84" cy="38" r="10.5" fill="#1c1c1b" stroke="#141413" stroke-width="1.2"/>
        <circle cx="84" cy="38" r="4.5" fill="#d9b252"/>
      </svg>`;
  }
  if (kind === 'wago221') {
    return `
      <svg width="132" height="64" viewBox="0 0 132 64" aria-hidden="true">
        <text x="36" y="12" font-family="IBM Plex Mono" font-size="9" fill="#6e6c66" text-anchor="middle">PORT A</text>
        <text x="96" y="12" font-family="IBM Plex Mono" font-size="9" fill="#6e6c66" text-anchor="middle">PORT B</text>
        <rect x="8" y="18" width="116" height="40" rx="3" fill="#e6e4dc" stroke="#141413" stroke-width="1.4"/>
        <rect x="16" y="22" width="42" height="16" rx="2" fill="#ea6c1c" stroke="#141413" stroke-width="1.1"/>
        <rect x="74" y="22" width="42" height="16" rx="2" fill="#ea6c1c" stroke="#141413" stroke-width="1.1"/>
        <circle cx="37" cy="48" r="5.2" fill="#c4834b" stroke="#141413" stroke-width="1.1"/>
        <circle cx="95" cy="48" r="5.2" fill="#c4834b" stroke="#141413" stroke-width="1.1"/>
        <line x1="42" y1="48" x2="90" y2="48" stroke="#c4834b" stroke-width="3.2"/>
      </svg>`;
  }
  if (kind === 'pca9685_conn') {
    const p3 = ['#e2be29', '#c83e31', '#6a4329'];
    return `
      <svg width="156" height="64" viewBox="0 0 156 64" aria-hidden="true">
        <text x="36" y="12" font-family="IBM Plex Mono" font-size="8.5" fill="#6e6c66" text-anchor="middle">GREEN V+/GND</text>
        <rect x="6" y="18" width="60" height="36" rx="2" fill="#238c47" stroke="#141413" stroke-width="1.3"/>
        <circle cx="22" cy="36" r="8.5" fill="#d0d4da" stroke="#141413" stroke-width="1"/>
        <line x1="17" y1="36" x2="27" y2="36" stroke="#141413" stroke-width="1.4"/>
        <circle cx="50" cy="36" r="8.5" fill="#d0d4da" stroke="#141413" stroke-width="1"/>
        <line x1="45" y1="36" x2="55" y2="36" stroke="#141413" stroke-width="1.4"/>
        <text x="115" y="12" font-family="IBM Plex Mono" font-size="8.5" fill="#6e6c66" text-anchor="middle">3P JR (CH 0..14)</text>
        <rect x="80" y="21" width="70" height="30" fill="#1b1c1e" stroke="#141413" stroke-width="1.2"/>
        ${p3.map((c, i) => `<rect x="${88 + i * 21}" y="28" width="12" height="16" fill="${c}" stroke="#fbfaf7" stroke-width="0.9"/>`).join('')}
      </svg>`;
  }
  if (kind === 'i2c_dupont') {
    const p4 = ['#c83e31', '#2359b8', '#d9a726', '#1c1c1b'];
    const p2 = ['#248a49', '#1c1c1b'];
    return `
      <svg width="156" height="62" viewBox="0 0 156 62" aria-hidden="true">
        <text x="48" y="12" font-family="IBM Plex Mono" font-size="8.5" fill="#6e6c66" text-anchor="middle">4P I2C1 (1/3/5/6)</text>
        <rect x="6" y="20" width="84" height="28" fill="#1b1c1e" stroke="#141413" stroke-width="1.2"/>
        ${p4.map((c, i) => `<rect x="${13 + i * 19}" y="27" width="12" height="14" fill="${c}" stroke="#fbfaf7" stroke-width="0.9"/>`).join('')}
        <text x="126" y="12" font-family="IBM Plex Mono" font-size="8.5" fill="#6e6c66" text-anchor="middle">LED 2P</text>
        <rect x="102" y="20" width="46" height="28" fill="#1b1c1e" stroke="#141413" stroke-width="1.2"/>
        ${p2.map((c, i) => `<rect x="${109 + i * 20}" y="27" width="12" height="14" fill="${c}" stroke="#fbfaf7" stroke-width="0.9"/>`).join('')}
      </svg>`;
  }
  let tracks = '';
  for (let i = 0; i < 22; i++) tracks += `<rect x="${8 + i * 6}" y="30" width="3.6" height="12" fill="#c99c34"/>`;
  return `
    <svg width="148" height="62" viewBox="0 0 148 62" aria-hidden="true">
      <text x="10" y="16" font-family="IBM Plex Mono" font-size="9" fill="#6e6c66">1</text>
      <text x="138" y="16" font-family="IBM Plex Mono" font-size="9" fill="#6e6c66" text-anchor="end">22</text>
      <rect x="5" y="28" width="138" height="16" fill="#234b9e" opacity="0.18" stroke="#141413" stroke-width="1.1"/>
      ${tracks}
    </svg>`;
}

function renderConnectorsMatrix() {
  const grid = document.getElementById('connectorsGrid');
  const gpioStrip = document.getElementById('gpioStrip');
  if (grid) {
    grid.innerHTML = CONNECTORS_12_TO_1.map(
      (c) => `
        <article class="conn-card">
          <div class="conn-title">${escapeHtml(c.title)}<span class="conn-pitch">${escapeHtml(c.pitch)}</span></div>
          <div class="conn-face-box">${buildConnectorFaceSvg(c.kind)}</div>
          <ul class="conn-pin-list">
            ${c.pins
              .map(
                (p) => `<li><span class="pin-idx">${escapeHtml(p.n)}</span><span>${escapeHtml(p.sig)}</span><span class="wire-swatch-wrap"><span class="wire-swatch" style="background:${p.color};"></span>${escapeHtml(p.cname)}</span></li>`
              )
              .join('')}
          </ul>
          <div class="conn-mpn">
            PLUG <strong>${escapeHtml(c.plug)}</strong><br/>
            SOCKET <strong>${escapeHtml(c.socket)}</strong><br/>
            INTO ${escapeHtml(c.into)}<br/>
            <strong>${escapeHtml(c.sku)}</strong>
          </div>
        </article>`
    ).join('');
  }

  if (gpioStrip) {
    gpioStrip.innerHTML = `
      <div class="gpio-strip-head">
        <span>RASPBERRY PI ZERO 2 WH · 40-PIN HEADER EXACT PIN ALLOCATION (ONLY 8 PINS USED)</span>
        <span>100% PLUG-AND-PLAY · ZERO CUSTOM PCBS</span>
      </div>
      <div class="gpio-pins-grid">
        <div class="gpio-pin-chip"><strong>PIN 1 · 3 · 5 · 6</strong>4-Way I2C1 Splitter<br/>3.3V · SDA1 · SCL1 · GND</div>
        <div class="gpio-pin-chip"><strong>PIN 4 · PIN 9</strong>UBEC 5.0V 출력 #2<br/>+5.0V (Red) · GND (Blk)</div>
        <div class="gpio-pin-chip"><strong>PCA9685 (0x40)</strong>CH 0..13 모션 서보<br/>CH 14 SK16 조리개</div>
        <div class="gpio-pin-chip"><strong>PIN 37 · PIN 39</strong>3mm 에메랄드 LED<br/>GPIO26 (+) · GND (−)</div>
        <div class="gpio-pin-chip"><strong>22P CSI + USB OTG</strong>OV5647 5MP 카메라<br/>Mini USB 스피커+마이크</div>
      </div>`;
  }
}

// ==========================================================================
// ACT 2 — TAB 4: 30-STEP ISOMETRIC CAD GRID & MODAL READER
// ==========================================================================
function getStepPhaseBucket(stepNum) {
  if (stepNum <= 3) return 'bench';
  if (stepNum <= 12) return 'legs';
  if (stepNum <= 20) return 'torso';
  if (stepNum <= 25) return 'head';
  return 'finish';
}

function renderStepsGrid() {
  const grid = document.getElementById('stepsGrid');
  if (!grid) return;

  const list = state.steps.filter((s) => state.stepPhase === 'all' || getStepPhaseBucket(s.step) === state.stepPhase);
  grid.innerHTML = list
    .map(
      (s) => `
      <button type="button" class="step-tile" data-step-num="${s.step}">
        <div class="step-thumb">
          <img src="${escapeHtml(s.image_url || `/atlas_v6/assets/steps/step_${s.code}.png`)}" alt="Step ${escapeHtml(s.code)} — ${escapeHtml(stripBackticks(s.title_ko))}" loading="lazy" />
        </div>
        <div class="step-tile-meta">
          <span class="step-code">${escapeHtml(s.code)}</span>
          <span class="step-phase-mini">${escapeHtml(s.phase_ko || s.phase_en)}</span>
        </div>
        <div class="step-title-mini">${escapeHtml(stripBackticks(s.title_ko))}</div>
      </button>`
    )
    .join('');
}

function openStepModal(stepNum) {
  const idx = state.steps.findIndex((s) => s.step === stepNum);
  if (idx < 0) return;
  state.modalStepIdx = idx;
  const s = state.steps[idx];

  const modal = document.getElementById('stepModal');
  document.getElementById('stepModalNum').textContent = `STEP ${s.code} / 30`;
  document.getElementById('stepModalPhase').textContent = `${s.phase_ko || ''} · ${s.phase_en || ''}`.trim();
  const img = document.getElementById('stepModalImg');
  img.src = s.image_url || `/atlas_v6/assets/steps/step_${s.code}.png`;
  img.alt = `STEP ${s.code}: ${stripBackticks(s.title_ko)}`;

  document.getElementById('stepModalTitle').innerHTML = renderInlineCode(s.title_ko);
  document.getElementById('stepModalTitleEn').innerHTML = renderInlineCode(s.title_en || '');
  document.getElementById('stepModalInstKo').innerHTML = renderInlineCode(s.instruction_ko || '');
  document.getElementById('stepModalInstEn').innerHTML = renderInlineCode(s.instruction_en || '');

  const chips = [];
  if (Array.isArray(s.channels) && s.channels.length) {
    const chStr = s.channels.length > 6 ? `CH ${s.channels[0]}..${s.channels[s.channels.length - 1]}` : s.channels.map((i) => `CH ${i}`).join(', ');
    chips.push(`<span class="spec-chip is-servo">PWM: ${escapeHtml(chStr)}</span>`);
  }
  (s.fasteners || []).forEach((f) => chips.push(`<span class="spec-chip is-fastener">${escapeHtml(f)}</span>`));
  (s.parts_used || []).forEach((p) => chips.push(`<span class="spec-chip">${escapeHtml(p)}</span>`));
  document.getElementById('stepModalChips').innerHTML = chips.join('');

  const cliBox = document.getElementById('stepModalCliBox');
  const cliCode = document.getElementById('stepModalCliCode');
  if (s.cli_cmd) {
    cliBox.hidden = false;
    cliCode.textContent = s.cli_cmd;
  } else {
    cliBox.hidden = true;
  }

  document.getElementById('stepPrevBtn').disabled = idx === 0;
  document.getElementById('stepNextBtn').disabled = idx === state.steps.length - 1;
  modal.hidden = false;
  document.body.style.overflow = 'hidden';
}

function closeStepModal() {
  const modal = document.getElementById('stepModal');
  if (modal) modal.hidden = true;
  document.body.style.overflow = '';
}

function initStepsAndModals() {
  const phasePills = document.getElementById('stepPhasePills');
  const stepsGrid = document.getElementById('stepsGrid');
  const modal = document.getElementById('stepModal');

  if (phasePills) {
    phasePills.addEventListener('click', (e) => {
      const btn = e.target.closest('.pill');
      if (!btn) return;
      state.stepPhase = btn.dataset.phase;
      phasePills.querySelectorAll('.pill').forEach((p) => p.classList.toggle('is-active', p === btn));
      renderStepsGrid();
    });
  }

  if (stepsGrid) {
    stepsGrid.addEventListener('click', (e) => {
      const tile = e.target.closest('.step-tile');
      if (tile) openStepModal(Number(tile.dataset.stepNum));
    });
  }

  document.getElementById('stepModalClose')?.addEventListener('click', closeStepModal);
  document.getElementById('stepPrevBtn')?.addEventListener('click', () => {
    if (state.modalStepIdx > 0) openStepModal(state.steps[state.modalStepIdx - 1].step);
  });
  document.getElementById('stepNextBtn')?.addEventListener('click', () => {
    if (state.modalStepIdx < state.steps.length - 1) openStepModal(state.steps[state.modalStepIdx + 1].step);
  });
  document.getElementById('stepModalCliCopy')?.addEventListener('click', (e) => {
    const code = document.getElementById('stepModalCliCode')?.textContent || '';
    if (code) copyText(code, e.currentTarget);
  });
  modal?.addEventListener('click', (e) => {
    if (e.target === modal) closeStepModal();
  });

  const lightbox = document.getElementById('imageLightbox');
  const lbImg = document.getElementById('lightboxImg');
  const lbCap = document.getElementById('lightboxCaption');
  const closeLb = () => {
    if (lightbox) lightbox.hidden = true;
    document.body.style.overflow = '';
  };

  document.querySelectorAll('[data-lightbox-src]').forEach((el) => {
    el.addEventListener('click', () => {
      if (!lightbox || !lbImg) return;
      lbImg.src = el.dataset.lightboxSrc;
      lbImg.alt = el.dataset.lightboxCaption || '';
      if (lbCap) lbCap.textContent = el.dataset.lightboxCaption || '';
      lightbox.hidden = false;
      document.body.style.overflow = 'hidden';
    });
  });
  document.getElementById('lightboxClose')?.addEventListener('click', closeLb);
  lightbox?.addEventListener('click', (e) => {
    if (e.target === lightbox) closeLb();
  });

  window.addEventListener('keydown', (e) => {
    if (modal && !modal.hidden) {
      if (e.key === 'Escape') closeStepModal();
      else if (e.key === 'ArrowLeft' && state.modalStepIdx > 0) openStepModal(state.steps[state.modalStepIdx - 1].step);
      else if (e.key === 'ArrowRight' && state.modalStepIdx < state.steps.length - 1) openStepModal(state.steps[state.modalStepIdx + 1].step);
    } else if (lightbox && !lightbox.hidden && e.key === 'Escape') {
      closeLb();
    }
  });

  renderStepsGrid();
}

function activateDossierTab(tabName) {
  state.activeTab = tabName;
  document.querySelectorAll('.dossier-tab').forEach((btn) => {
    const active = btn.dataset.tab === tabName;
    btn.classList.toggle('is-active', active);
    btn.setAttribute('aria-selected', String(active));
  });
  document.querySelectorAll('.dossier-panel').forEach((panel) => {
    const active = panel.id === `panel-${tabName}`;
    panel.hidden = !active;
    panel.classList.toggle('is-active', active);
  });
}

function initNavigation() {
  document.querySelectorAll('.dossier-tab').forEach((btn) => btn.addEventListener('click', () => activateDossierTab(btn.dataset.tab)));
  document.querySelectorAll('[data-jump-tab]').forEach((link) => {
    link.addEventListener('click', (e) => {
      e.preventDefault();
      activateDossierTab(link.dataset.jumpTab);
      document.getElementById('dossier')?.scrollIntoView({ behavior: 'smooth', block: 'start' });
    });
  });
  document.querySelectorAll('[data-jump-chapter]').forEach((link) => {
    link.addEventListener('click', (e) => {
      e.preventDefault();
      jumpToChapter(Number(link.dataset.jumpChapter));
    });
  });
}

async function main() {
  const canvas = document.getElementById('viewport3d');
  const viewer = new Atlas3DViewer(canvas);

  initColorways(viewer);
  initChapterRail();
  initNavigation();
  initScrollSync(viewer);

  window.addEventListener(
    'pointermove',
    (e) => {
      state.pointerNDC.x = (e.clientX / window.innerWidth) * 2 - 1;
      state.pointerNDC.y = -(e.clientY / window.innerHeight) * 2 + 1;
    },
    { passive: true }
  );

  const btnProps = document.getElementById('btnToggleProps');
  btnProps?.addEventListener('click', () => {
    const next = !state.showProps;
    viewer.setPropsVisible(next);
    btnProps.classList.toggle('is-active', next);
    btnProps.textContent = next ? '소품 숨기기' : '소품 보기';
  });
  document.getElementById('btnResetCamera')?.addEventListener('click', () => viewer.resetCameraToActiveChapter());

  let lastTs = null;
  const loop = (ts) => {
    if (lastTs === null) lastTs = ts;
    const dt = Math.max(0, Math.min(0.05, (ts - lastTs) / 1000));
    lastTs = ts;
    viewer.update(dt, ts / 1000);
    requestAnimationFrame(loop);
  };
  requestAnimationFrame(loop);

  await loadDataSources();
  initBomControls();
  renderBoardsAtlas();
  renderHarnessDiagram();
  renderConnectorsMatrix();
  initStepsAndModals();

  await viewer.loadAllMeshes(state.manifest);

  const params = new URLSearchParams(window.location.search);
  if (params.has('colorway')) {
    const idx = Math.max(0, Math.min(COLORWAYS.length - 1, Number(params.get('colorway')) || 0));
    document.querySelector(`.swatch-btn[data-cw="${idx}"]`)?.click();
  }
  if (params.has('tab')) {
    const t = params.get('tab');
    if (['parts', 'boards', 'cables', 'steps'].includes(t)) {
      activateDossierTab(t);
      const d = document.getElementById('dossier');
      if (d) window.scrollTo(0, d.offsetTop);
    }
  } else if (params.has('chapter')) {
    const c = Math.max(0, Math.min(11, Number(params.get('chapter')) || 0));
    const el = document.getElementById(`chapter-${c}`);
    if (el) {
      window.scrollTo(0, el.offsetTop + 4);
      state.activeChapter = c;
      const ch = CHAPTERS[c];
      renderChapterHud(ch);
      viewer.applyChapterState(ch);
      viewer.camera.position.copy(viewer.targetCamPos);
      viewer.controls.target.copy(viewer.targetLookAt);
      viewer.camera.fov = viewer.targetFov;
      viewer.camera.updateProjectionMatrix();
    }
  }
  if (params.has('step')) {
    const sn = Math.max(1, Math.min(30, Number(params.get('step')) || 1));
    activateDossierTab('steps');
    openStepModal(sn);
  }
}

main();
