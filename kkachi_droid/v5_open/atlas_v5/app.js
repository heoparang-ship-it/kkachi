import * as THREE from 'three';
import { STLLoader } from 'three/addons/STLLoader.js';
import { OrbitControls } from 'three/addons/OrbitControls.js';

/* ==========================================================================
   KKACHI-Droid v5.1 Interactive Hardware Atlas — Application Engine
   - Act 1: Three.js WebGL2 loading all 58 B-Rep STLs + 30 bought STLs
   - Real-time 3D-projected collision-free SVG hairline callouts
   - Ghost X-ray shells + 3D dashed projection boxes + 5 live colorways
   - Act 2: 4-Tab Dossier (88 Knolling+BOM / 10 To-Scale Modules /
            31 Proportional Harness + 12:1 Connectors / 30 Isometric Steps)
   ========================================================================== */

const SCALE_MM_TO_THREE = 0.01; // 246 mm -> 2.46 world units

// Exact 5 Colorway Palettes (repaints 3D shells + hero wordmark + CSS --accent live)
const COLORWAYS = [
  {
    id: 'oat-sapphire',
    label: 'OAT-CREAM / SAPPHIRE · MASTER PHOTO',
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

// Ground-truth 11 Scrollytelling Chapters (+ Chapter 0 Hero)
// Camera pos & target are in Three.js Y-up units (robot height = 2.46, center ~ y=1.24)
const CHAPTERS = [
  {
    id: 0,
    railTitle: '히어로 · 까치 v5.1',
    eyebrow: 'KKACHI-DROID v5.1',
    titleHtml: '까치 <em>v5.1.</em>',
    subEn: 'Open-Source Desktop Magpie',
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
    railTitle: '01 · 까치를 만나다',
    eyebrow: 'CH 01 / 11 · OVERVIEW',
    titleHtml: '까치를 <em>만나다.</em>',
    subEn: 'Follow the magpie.',
    desc: '105.6 mm 라이카 헤드와 99.6 mm 무타공 오트 크림 조약돌 몸통의 1.06× 치비 비율. 18개 동축 XL330 서보와 12개 기성 전자 모듈이 0.00 mm³ 간섭으로 수납됩니다.',
    kpis: [
      { v: '246', u: 'mm', l: 'STANDING HEIGHT' },
      { v: '595.8', u: 'g', l: 'ASSEMBLED MASS' },
      { v: '1.06×', u: '', l: 'CHIBI HEAD RATIO' },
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
      { key: 'head_top', pos: [0.5, -22, 235], title: 'LEICA RANGEFINDER HEAD', sub: '105.6 × 63.0 × 51.0 mm · 8개 모듈 내장', side: 'left' },
      { key: 'pebble', pos: [40, 28, 145], title: 'OAT-CREAM RIVER PEBBLE', sub: '99.6 mm 무타공 클램쉘 · 4슬롯 볼트', side: 'right' },
      { key: 'tail', pos: [-78, 0, 190], title: '44° MAGPIE TAIL', sub: 'ID 18 밸런스 피치 + 사파이어 팁', side: 'left' },
      { key: 'legs', pos: [-6, 27, 50], title: '10-DOF AVIAN LEGS', sub: '18× XL330-M288-T @ 5.0V (0.42 N·m)', side: 'right' },
    ],
  },
  {
    id: 2,
    railTitle: '02 · 라이카 헤드를 열다',
    eyebrow: 'CH 02 / 11 · HEAD OPTICS & SENSORS',
    titleHtml: '라이카 헤드를 <em>열다.</em>',
    subEn: 'Open the head.',
    desc: '전면 페이스플레이트와 후면 리드를 열면 SK16 10매 금속 조리개, Pi Camera 3, 8×8 dToF, 9축 IMU, NFC 리더기, USB 오디오, Pi Zero 2 WH가 납땜 없이 직결됩니다.',
    kpis: [
      { v: '8', u: '', l: 'HEAD MODULES' },
      { v: '0', u: '', l: 'SOLDER JOINTS' },
    ],
    camPos: [1.75, 2.44, 3.65],
    camTarget: [-0.22, 2.18, 0.06],
    fov: 30,
    explode: 0,
    subExplode: { head_open: 1.0 },
    ghostGroups: ['head_shell'],
    hideGroups: [],
    liftPreset: null,
    wingPose: 'swept',
    callouts: [
      { key: 'sk16', pos: [54, -22, 221], title: 'SK16 METAL IRIS', sub: 'Ø26.0 mm · 10매 블레이드 물리 셔터', side: 'left' },
      { key: 'picam', pos: [20, -22, 221], title: 'PI CAMERA MODULE 3', sub: 'Sony IMX708 12MP HDR AF · 22→15p FPC', side: 'left' },
      { key: 'ghs37', pos: [18, -46, 220], title: 'GH-S37D + FORK LEVER', sub: '19번째 축 GPIO13 PWM 조리개 구동', side: 'left' },
      { key: 'tof', pos: [35, 24, 221], title: 'VL53L8CX 8×8 dToF', sub: 'I2C 0x29 · 책상 절벽 자동 급제동', side: 'right' },
      { key: 'bno', pos: [8, 30, 232], title: 'BNO085 9-DOF IMU', sub: 'I2C 0x4A · 자세 제어 & 48° 낙상 복구', side: 'right' },
      { key: 'nfc', pos: [6, 0, 248], title: 'PN532 NFC READER', sub: 'I2C 0x24 (DIP 1/0) · 미니 갓 태그 인식', side: 'right' },
      { key: 'audio', pos: [8, 32, 208], title: 'USB SPEAKER + MIC', sub: 'UAC 1.0 무드라이버 · OTG 포트 B 직결', side: 'right' },
      { key: 'pizero', pos: [-54, 0, 219], title: 'PI ZERO 2 WH', sub: '공장 40핀 헤더 장착형 · 후면 리드 레일', side: 'left' },
    ],
  },
  {
    id: 3,
    railTitle: '03 · 헤드 컴퓨팅 트레이',
    eyebrow: 'CH 03 / 11 · COMPUTE TRAY X-RAY',
    titleHtml: '헤드 <em>컴퓨팅 트레이.</em>',
    subEn: 'The compute tray.',
    desc: '후면 리드 카드 가이드에 슬라이드 결합되는 Raspberry Pi Zero 2 WH. 공장 장착 40핀 헤더에 Qwiic Pi SHIM과 1핀 듀폰을 손으로 꽂아 모든 센서·조리개·LED를 연결합니다.',
    kpis: [
      { v: '65×30', u: 'mm', l: 'PI ZERO 2 WH' },
      { v: '40', u: 'pin', l: 'PRE-SOLDERED WH' },
      { v: '3', u: '', l: 'QWIIC I2C SENSORS' },
    ],
    camPos: [-1.85, 2.95, -2.85],
    camTarget: [0.32, 2.40, -0.14],
    fov: 30,
    explode: 0,
    subExplode: {},
    ghostGroups: ['head_shell', 'head_lid', 'head_optics'],
    hideGroups: [],
    liftPreset: 'compute_tray',
    wingPose: 'swept',
    callouts: [
      { key: 'gpio40', pos: [-24, -18, 286], title: '40-PIN HEADER (WH)', sub: '공장 프리솔더 필수 (W 단품 금지)', side: 'right' },
      { key: 'qwiic', pos: [-24, 24, 285], title: 'QWIIC PI SHIM (PINS 1..6)', sub: '3.3V · SDA1 · SCL1 · 3종 I2C 체인', side: 'left' },
      { key: 'gpio13', pos: [-24, -26, 266], title: 'GPIO13 / GPIO26', sub: 'Pin 33 조리개 서보 · Pin 37 에메랄드 LED', side: 'right' },
      { key: 'pwr5v', pos: [-24, 10, 265], title: '5.0V POWER FEED', sub: 'UBEC 출력 #2 → Pin 4 (+5V) & Pin 6 (GND)', side: 'left' },
      { key: 'csi', pos: [-24, -33, 274], title: 'CSI 22→15P FFC', sub: '150 mm Pi Zero 전용 0.5mm 리본 케이블', side: 'right' },
      { key: 'otg', pos: [-24, 30, 271], title: 'USB OTG 2-PORT HUB', sub: '안쪽 USB 포트 → U2D2 + USB 오디오', side: 'left' },
    ],
  },
  {
    id: 4,
    railTitle: '04 · 4축 헤드 & 광학 조리개',
    eyebrow: 'CH 04 / 11 · NECK GIMBAL & SHUTTER',
    titleHtml: '4축 헤드 &amp; <em>광학 조리개.</em>',
    subEn: 'Four axes, one head.',
    desc: 'MR63ZZ 양단 지지 베어링 2개를 품은 3자유도 짐벌 목(ID 11·12·13)과 19번째 축 기계식 SK16 조리개가 350 mA 순응 제어로 자연스럽게 고개를 갸우뚱합니다.',
    kpis: [
      { v: '±65°', u: '', l: 'WALK NECK YAW' },
      { v: '±25°', u: '', l: 'CURIOUS HEAD ROLL' },
      { v: '<120', u: 'ms', l: 'SK16 PRIVACY SHUTTER' },
    ],
    camPos: [2.35, 2.15, 2.15],
    camTarget: [-0.15, 1.98, 0.0],
    fov: 30,
    explode: 0,
    subExplode: {},
    ghostGroups: ['head_shell', 'head_lid', 'torso_upper'],
    hideGroups: [],
    liftPreset: null,
    wingPose: 'swept',
    callouts: [
      { key: 'nyaw', trackPart: 'neck_yaw_xl330', pos: [3, 0, 162], title: 'ID 11 · NECK YAW', sub: '기구 ±126° / 정책 ±65° · Mode 5 (350 mA)', side: 'right' },
      { key: 'npitch', trackPart: 'neck_pitch_xl330', pos: [-11, 0, 188], title: 'ID 12 · NECK PITCH', sub: '−39° .. +47° · MR63ZZ 양단 지지', side: 'left' },
      { key: 'hroll', trackPart: 'head_roll_xl330', pos: [-4, 0, 214], title: 'ID 13 · HEAD ROLL', sub: '±25° 호기심 갸우뚱 · 12자세 충돌 0건', side: 'left' },
      { key: 'iris19', trackPart: 'sk16_metal_iris', pos: [32, -22, 221], title: '19TH AXIS · SK16 IRIS', sub: 'GH-S37D (900~2100 µs) · 100% 물리 차폐', side: 'right' },
    ],
  },
  {
    id: 5,
    railTitle: '05 · 조약돌 몸통 4슬롯 볼트',
    eyebrow: 'CH 05 / 11 · CENTRAL ELECTRONICS VAULT',
    titleHtml: '조약돌 몸통 속 <em>4슬롯 볼트.</em>',
    subEn: 'Power in the pebble.',
    desc: '외부 구멍과 노출 볼트가 단 하나도 없는 오트 크림 조약돌 내부. 중앙 카드 가이드 랙(v5_torso_electronics_rack)에 4대 전원·통신 모듈이 0.35 mm 슬립핏으로 수납됩니다.',
    kpis: [
      { v: '4', u: '', l: 'PLUG-AND-PLAY MODULES' },
      { v: '0', u: '', l: 'CUSTOM PCBS' },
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
      { key: 'hub', pos: [26, 0, 158], title: 'X330 6-PORT HUB', sub: '38×18×10 mm · 목 바로 아래 스타 분배', side: 'right' },
      { key: 'ubec', pos: [44, 0, 134], title: '5.0V 8A UBEC', sub: '42×22×11.5 mm · 15A Peak · 전면 세로 슬롯', side: 'right' },
      { key: 'u2d2', pos: [4, 0, 138], title: 'ROBOTIS U2D2', sub: '48×18×14.6 mm · 4 Mbps USB-TTL 마스터', side: 'left' },
      { key: 'batt', pos: [3, 0, 113], title: '2S 850mAh LiPo', sub: '55×30×15.5 mm · 하단 원터치 배터리 칸', side: 'left' },
    ],
  },
  {
    id: 6,
    railTitle: '06 · 하단 원터치 배터리 해치',
    eyebrow: 'CH 06 / 11 · UNDERSIDE QUICK-SWAP BAY',
    titleHtml: '하단 원터치 <em>배터리 해치.</em>',
    subEn: 'The battery bay.',
    desc: '두 다리 사이 바닥면 57.6×16.2 mm 개구부로 2S 850mAh 배터리를 세워 넣고 M2 볼트 2개로 닫습니다. 몸통을 분해하지 않고 노란 XT30 플러그 탈착만으로 전원을 켜고 끕니다.',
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
      { key: 'lipo_drop', pos: [3, 0, 56], title: '2S 7.4V 850mAh LiPo', sub: '48 g · 35C~45C · 세로 수직 삽입', side: 'right' },
      { key: 'xt30', pos: [28, 0, 62], title: 'XT30 ON/OFF PLUG', sub: '노란 XT30 꽂기 = ON / 뽑기 = OFF (XT60 불가)', side: 'right' },
      { key: 'door_drop', pos: [3, 0, 28], title: 'v5_torso_battery_door', sub: '61.9×15.8×3.1 mm · M2×6 볼트 2개 체결', side: 'right' },
      { key: 'clean_shell', pos: [48, 30, 128], title: 'HOLE-FREE PEBBLE', sub: '전·측·후면 나사·스위치 구멍 제로', side: 'left' },
    ],
  },
  {
    id: 7,
    railTitle: '07 · 5.0V 전원 & 6포트 허브',
    eyebrow: 'CH 07 / 11 · POWER & 4 MBPS BUS',
    titleHtml: '5.0V 고정 전원 &amp; <em>6포트 허브.</em>',
    subEn: 'Power & 4Mbps bus.',
    desc: '멀티미터 없이 안전한 고정 5.0V 점퍼 UBEC와 6포트 허브. U2D2가 Port 1로 진입해 P2~P6 5개 체인으로 18개 서보를 4 Mbps Protocol 2.0으로 동시 구동합니다.',
    kpis: [
      { v: '5.0', u: 'V', l: 'FIXED JUMPER RAIL' },
      { v: '8 / 15', u: 'A', l: 'UBEC CONT / PEAK' },
      { v: '6', u: '', l: 'X330 HUB PORTS' },
    ],
    camPos: [2.45, 1.85, 3.05],
    camTarget: [-0.15, 1.46, 0.22],
    fov: 31,
    explode: 0,
    subExplode: {},
    ghostGroups: ['torso_upper', 'torso_lower', 'torso_door', 'wings'],
    hideGroups: [],
    liftPreset: 'power_stack',
    wingPose: 'swept',
    callouts: [
      { key: 'ubec_l', pos: [92, 0, 134], title: 'HOBBYWING 5.0V 8A UBEC', sub: '5.0V 점퍼 고정 (6.0V 금지) · 내장 스위치 ON 유지', side: 'right' },
      { key: 'hub_l', pos: [70, 0, 194], title: 'X330 6-PORT HUB', sub: 'P1:U2D2 · P2/P3:다리 · P4:목 · P5:꼬리+좌날개 · P6:우날개', side: 'right' },
      { key: 'u2d2_l', pos: [52, 0, 152], title: 'ROBOTIS U2D2', sub: '4 Mbps TTL · /dev/ttyACM0 · --check-wiring 지원', side: 'left' },
      { key: 'rack_l', pos: [14, 0, 135], title: '4-SLOT CARD-GUIDE RACK', sub: 'v5_torso_electronics_rack · 공구 없이 슬라이드 장착', side: 'left' },
    ],
  },
  {
    id: 8,
    railTitle: '08 · 날개와 44° 꼬리',
    eyebrow: 'CH 08 / 11 · EXPRESSIVE APPENDAGES',
    titleHtml: '날개와 <em>44° 꼬리.</em>',
    subEn: 'Five expressive axes.',
    desc: '대칭 물방울 날개 4축(ID 14~17)과 44° 각면 까치 꼬리 1축(ID 18). 날개 허그 축과 꼬리는 350 mA Mode-5 순응 제어로 메모 두루마리를 부드럽게 감싸 안고 넘어짐 복구 지렛대로도 작동합니다.',
    kpis: [
      { v: '4 + 1', u: '', l: 'WING + TAIL AXES' },
      { v: '350', u: 'mA', l: 'MODE-5 COMPLIANT GRIP' },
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
      { key: 'wpitch', trackPart: 'left_wing_pitch_xl330', pos: [0, 44, 144], title: 'ID 14 / 16 · WING PITCH', sub: '±140° 스윙 · HOME +2.30 rad (후방 접힘)', side: 'right' },
      { key: 'whug', trackPart: 'left_wing_hug_xl330', pos: [35, 56, 140], title: 'ID 15 / 17 · WING HUG', sub: '−37°..+66° · Mode 5 (350 mA) 두루마리 파지', side: 'right' },
      { key: 'wgrip', trackPart: 'v5_wing_left_sapphire_band', pos: [65, 52, 136], title: 'TPU GRIP + SAPPHIRE BAND', sub: 'Ø8.0 mm 허브 배선 홀 · 미끄럼 방지 패드', side: 'right' },
      { key: 'tail18', trackPart: 'v5_tail_sapphire_tip', pos: [-78, 0, 186], title: 'ID 18 · 44° MAGPIE TAIL', sub: '−72°..+60° · 후면 낙상 시 지렛대 자가 기립', side: 'left' },
    ],
  },
  {
    id: 9,
    railTitle: '09 · 10개 동축 서보, 두 다리',
    eyebrow: 'CH 09 / 11 · COAXIAL REVERSE-ANGLED LEGS',
    titleHtml: '10개 동축 서보, <em>두 다리.</em>',
    subEn: 'Ten servos, two legs.',
    desc: '18축 모두 26.0 mm 정축에 7.00 mm 오프셋으로 0.000 mm 동축 정렬. 역관절(>) 클레비스 반대편 귀마다 MR63ZZ 베어링을 손으로 압입해 흔들림 없는 양단 지지 보행을 구현합니다.',
    kpis: [
      { v: '39.25', u: 'mm', l: 'THIGH LINK LENGTH' },
      { v: '38.60', u: 'mm', l: 'SHIN LINK LENGTH' },
      { v: '10×', u: '', l: 'MR63ZZ (8 MOUNTED + 2 SPARE)' },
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
      { key: 'hyaw', pos: [-6, 19, 118], title: 'ID 1 / 6 · HIP YAW', sub: '±39° · 조약돌 골반 내부 수납', side: 'right' },
      { key: 'hroll', pos: [24, 19, 124], title: 'ID 2 / 7 · HIP ROLL', sub: '±35.5° · 26.0 mm 동축 정렬', side: 'left' },
      { key: 'hpitch', pos: [8, 27, 83], title: 'ID 3 / 8 · HIP PITCH', sub: '−96° .. +77° · L = 39.25 mm 허벅지', side: 'right' },
      { key: 'knee', pos: [-18, 27, 51], title: 'ID 4 / 9 · KNEE (>)', sub: '−89° .. +66° · 브라스 부싱 + MR63ZZ', side: 'left' },
      { key: 'ankle', pos: [5, 27, 20], title: 'ID 5 / 10 · ANKLE', sub: '±66° · L = 38.60 mm 정강이', side: 'right' },
      { key: 'sole', pos: [26, 27, 3], title: 'OVAL TPU 85A SOLE', sub: '70.0 × 34.4 × 5.5 mm · CLICK! 자석 홈', side: 'left' },
    ],
  },
  {
    id: 10,
    railTitle: '10 · 전체 분해도',
    eyebrow: 'CH 10 / 11 · COMPLETE 88-PART EXPLOSION',
    titleHtml: '전체 <em>분해도.</em>',
    subEn: 'Up, and apart.',
    desc: '58종 수밀 B-Rep 3D 프린트 부품과 30개 실척 기성 모듈 전체를 수직·방사형으로 전개합니다. 드래그하여 모든 내부 결합부와 너트 포켓 배치를 자유롭게 회전해 보세요.',
    kpis: [
      { v: '88', u: '', l: 'TOTAL PARTS (58+30)' },
      { v: '0', u: '', l: 'SOLDER JOINTS' },
    ],
    camPos: [4.20, 2.25, 6.95],
    camTarget: [-0.25, 1.52, 0.0],
    fov: 34,
    explode: 1.0,
    subExplode: {},
    ghostGroups: [],
    hideGroups: [],
    liftPreset: null,
    wingPose: 'swept',
    callouts: [
      { key: 'ex_head', pos: [20, 0, 345], title: 'LEICA HEAD SUB-ASSEMBLY', sub: '12종 STL + 8개 광학·컴퓨팅·센서 모듈', side: 'right' },
      { key: 'ex_neck', pos: [-4, 0, 240], title: '3-DOF GIMBAL NECK', sub: 'ID 11·12·13 + 2× MR63ZZ', side: 'left' },
      { key: 'ex_torso', pos: [48, 0, 158], title: 'PEBBLE CLAMSHELL & 4-SLOT VAULT', sub: '상·하부 쉘 + UBEC·Hub·U2D2·LiPo', side: 'right' },
      { key: 'ex_wings', pos: [0, 125, 165], title: 'WINGS & 44° TAIL', sub: 'ID 14..18 · 사파이어 블루 포인트', side: 'right' },
      { key: 'ex_legs', pos: [0, -75, 40], title: 'COAXIAL 10-DOF LEGS', sub: 'ID 1..10 + 6× MR63ZZ + TPU 발바닥', side: 'right' },
    ],
  },
  {
    id: 11,
    railTitle: '11 · 다시 두 발로',
    eyebrow: 'CH 11 / 11 · READY TO BUILD',
    titleHtml: '다시 <em>두 발로.</em>',
    subEn: 'Back on its feet.',
    desc: '1 kHz MuJoCo 물리 벤치마크 9/9 통과, 50 Hz ONNX 정책 탑재. 아래 4개 기술 도감 탭에서 88개 부품 전개도, 실척 보드, 31개 하네스 핀아웃, 30단계 CAD 조립 매뉴얼을 확인하세요.',
    kpis: [
      { v: '18', u: '', l: 'XL330 @ 5.0V (0.42 N·m)' },
      { v: '9 / 9', u: '', l: '1 kHz ONNX BENCHMARKS' },
      { v: '124.4', u: 'g', l: 'PRINTED ROBOT PARTS' },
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
// TAB 2 DATA: 10 OFF-THE-SHELF COMMERCIAL MODULES (TRUE-TO-SCALE MM)
// ==========================================================================
const SCALE_MODULES_PX_PER_MM = 3.8; // 50 mm = 190 px (exact match to #boardsScaleBar)

const BOARDS_DATA = [
  {
    id: 'pi_zero_2wh',
    code: 'CMP-01 + CMP-03',
    name: 'RASPBERRY PI ZERO 2 WH',
    nameKo: '메인 AI 보드 (40핀 헤더 장착형) + Qwiic SHIM',
    w: 65.0,
    h: 30.0,
    t: 11.5,
    mass: '12.0 g',
    voltage: '5.0 V (Pin 4/6)',
    iface: '40-Pin GPIO · CSI 22p · USB OTG · Wi-Fi 2.4G',
    addr: 'HOST SBC · 50 Hz ONNX',
    location: 'v5_head_rear_lid.stl 내부 카드 가이드 레일',
    plug: '공장 프리솔더 40핀 헤더 + Qwiic Pi SHIM (Pins 1..6)',
    note: '반드시 끝에 H가 붙은 WH 모델 구매! Bare W 모델은 40핀 헤더가 없어 무납땜 조립 불가.',
    kind: 'pi_zero',
  },
  {
    id: 'battery_2s',
    code: 'PWR-01',
    name: '2S 850mAh 45C LiPo',
    nameKo: '미니 고방전 리포 배터리 (XT30 암)',
    w: 55.0,
    h: 30.0,
    t: 15.5,
    mass: '48.0 g',
    voltage: '7.4 V (6.6~8.4 V)',
    iface: 'XT30 Female Discharge · JST-XH 3P Balance',
    addr: '35C–45C · 6.29 Wh',
    location: 'v5_torso_lower_bowl 하단 57.6×16.2 mm 수직 슬롯',
    plug: '노란 소형 XT30 Female (전원 ON/OFF 겸용)',
    note: '긴 변 55mm 앞뒤·두께 15.5mm 좌우로 세워 삽입. XT60/T-Plug는 수납 불가.',
    kind: 'lipo',
  },
  {
    id: 'u2d2',
    code: 'BUS-01',
    name: 'ROBOTIS U2D2',
    nameKo: '4 Mbps USB-to-TTL 버스 마스터',
    w: 48.0,
    h: 18.0,
    t: 14.6,
    mass: '8.0 g',
    voltage: '5.0 V (USB Bus)',
    iface: 'Micro-USB → 3-Pin TTL 4 Mbps (/dev/ttyACM0)',
    addr: 'PROTOCOL 2.0 · 4 Mbps',
    location: 'v5_torso_electronics_rack 중앙 선반 (배터리 상단)',
    plug: 'Micro-USB 데이터선(15cm) + Convertible 3P → Hub Port 1',
    note: '로보티즈 정품 고속 버스 인터페이스. 18개 서보 SyncRead(32B)/SyncWrite(104B) 처리.',
    kind: 'u2d2',
  },
  {
    id: 'ubec_5v',
    code: 'PWR-03',
    name: 'HOBBYWING 5.0V 8A UBEC',
    nameKo: '고정 점퍼 5.0V 8A (15A Peak) 스위치모드 UBEC',
    w: 42.0,
    h: 22.0,
    t: 11.5,
    mass: '20.0 g',
    voltage: '5.0 V FIXED JUMPER',
    iface: '2S Input (XT30 어댑터) → Dual 2.54mm 5.0V Out',
    addr: '8 A CONT · 15 A PEAK',
    location: 'v5_torso_electronics_rack 전면 세로 크래들',
    plug: '출력 #1 → X330 Hub 5V IN / 출력 #2 → Pi Pin 4/6',
    note: '점퍼 캡 5.0V 위치 필수 확인(6.0V 금지). 내장 스위치는 ON 고정 후 몸통에 수납.',
    kind: 'ubec',
  },
  {
    id: 'x330_hub',
    code: 'BUS-02',
    name: 'X330 6-PORT HUB',
    nameKo: 'X330 6포트 전원·데이터 분배 허브',
    w: 38.0,
    h: 18.0,
    t: 10.0,
    mass: '6.5 g',
    voltage: '5.0 V (Dedicated IN)',
    iface: '6× Parallel 3P X330 TTL + 5V VDD/GND Header',
    addr: 'P1 UPLINK · P2–P6 BUS',
    location: 'v5_torso_electronics_rack 최상단 선반 (목 직하)',
    plug: '5V PWR IN + P1(U2D2), P2/3(다리), P4(목), P5(꼬리+좌날개), P6(우날개)',
    note: '6개 포트가 병렬 TTL 버스로 연결되며 별도 5V PWR IN 단자에 UBEC 출력 #1을 연결합니다.',
    kind: 'hub',
  },
  {
    id: 'pn532',
    code: 'SEN-03',
    name: 'PN532 NFC READER',
    nameKo: 'I2C NFC 갓 태그 리더기 (13.56 MHz)',
    w: 38.0,
    h: 30.0,
    t: 4.0,
    mass: '5.5 g',
    voltage: '3.3 V (Qwiic)',
    iface: 'I2C 4-Pin 2.54mm Header (DIP: CH1=ON, CH2=OFF)',
    addr: 'I2C @ 0x24',
    location: 'v5_head_front_shell 내부 천장 중앙 직하',
    plug: '100 mm Qwiic-to-4P Female Dupont (SEN-04)',
    note: '머리 위에 자석식 미니 갓(NTAG215)을 얹으면 즉시 감지해 선비 인사(scholar_bow) 실행.',
    kind: 'pn532',
  },
  {
    id: 'usb_audio',
    code: 'AUD-01',
    name: 'USB SPEAKER + MIC',
    nameKo: '초소형 무드라이버 USB 스피커·마이크',
    w: 28.0,
    h: 20.0,
    t: 11.0,
    mass: '7.5 g',
    voltage: '5.0 V (USB OTG)',
    iface: 'USB UAC 1.0 Plug-and-Play (ALSA 즉시 인식)',
    addr: 'USB OTG PORT B',
    location: '라이카 헤드 우측(+Y) 하단 칸',
    plug: 'BUS-03 Micro-USB OTG 2포트 허브 Port B 직결',
    note: 'I2S 납땜·앰프 보드 없이 리눅스 ALSA로 까치 울음소리·음성 응답 즉시 구동.',
    kind: 'audio',
  },
  {
    id: 'sk16_cam',
    code: 'OPT-01 + OPT-02',
    name: 'SK16 IRIS + PI CAM 3',
    nameKo: '10매 금속 조리개(Ø26) + Sony IMX708 AF 카메라',
    w: 26.0,
    h: 26.0,
    t: 16.3,
    mass: '7.5 + 4.0 g',
    voltage: '3.3 V CSI / 5V Servo',
    iface: 'MIPI CSI-2 (22→15p 15cm FPC) + GH-S37D 레버',
    addr: '12MP HDR · <120 ms SHUTTER',
    location: 'v5_head_lens_barrel.stl 내부 보어 & 후면 브래킷',
    plug: '22핀(Pi Zero)→15핀(Cam 3) 150 mm 리본 케이블',
    note: '10매 블루드스틸 조리개(내경 1~16mm)가 900 µs에서 카메라를 물리적으로 100% 차폐.',
    kind: 'iris_cam',
  },
  {
    id: 'bno085',
    code: 'SEN-01',
    name: 'ADAFRUIT BNO085 IMU',
    nameKo: '9축 하드웨어 쿼터니언 자세 센서',
    w: 25.6,
    h: 22.7,
    t: 4.6,
    mass: '2.5 g',
    voltage: '3.3 V (Qwiic)',
    iface: 'Dual STEMMA QT / Qwiic JST-SH 1.0mm 4P',
    addr: 'I2C @ 0x4A',
    location: '라이카 헤드 우측(+Y) 상단 수평 선반',
    plug: '50 mm JST-SH 4P Qwiic 케이블 (SHIM → BNO085)',
    note: '50 Hz RL 밸런스 관측 + 48° 이상 250 ms 기울어짐 감지 시 4방향 자가 기립 자동 트리거.',
    kind: 'bno085',
  },
  {
    id: 'vl53l8cx',
    code: 'SEN-02',
    name: 'VL53L8CX 8×8 dToF',
    nameKo: '64구역 다중거리·책상 절벽 감지 센서',
    w: 23.0,
    h: 13.5,
    t: 3.5,
    mass: '1.2 g',
    voltage: '3.3 V (Qwiic)',
    iface: 'Qwiic JST-SH 1.0mm 4P (I2C 400 kHz)',
    addr: 'I2C @ 0x29',
    location: '우측 보조 베젤(v5_head_aux_bezel.stl) 후면',
    plug: '50 mm Qwiic 케이블 (BNO085 → VL53L8CX)',
    note: '전방 바닥 64구역 거리를 실시간 측정해 책상 끝 절벽 감지 시 전진 속도 vx≤0 급제동.',
    kind: 'tof',
  },
];

// ==========================================================================
// TAB 3 DATA: PROPORTIONAL-LENGTH HARNESS & 12:1 CONNECTOR PINOUTS
// ==========================================================================
// 100% matched to ASSEMBLY_GUIDE_KO.md Phase 5 & deploy_v5_dynamixel.py HUB_BRANCH_HINTS
const HARNESS_GROUPS = [
  {
    group: 'POWER & BUS MASTER',
    sub: '5.0V FIXED RAIL · 0 SOLDER',
    rows: [
      {
        label: 'BATTERY → UBEC',
        detail: '2S 7.4V 850mAh (XT30-F) → XT30-M ADAPTER → UBEC IN',
        port: 'XT30',
        conn: '18AWG',
        conductors: 2,
        segments: [
          { len: 80, badge: 'UBEC', badgeType: 'power', sku: 'PWR-04 XT30-M to JST 18AWG (80 mm)', signals: '+7.4V BATT (Red), GND (Black)' },
        ],
      },
      {
        label: 'UBEC #1 → X330 HUB',
        detail: '5.0V 8A CONT (15A PEAK) → HUB 5V PWR IN HEADER',
        port: 'OUT 1',
        conn: '2.54→EH',
        conductors: 2,
        segments: [
          { len: 100, badge: 'HUB 5V', badgeType: 'power', sku: 'BUS-04 Dupont 2.54mm to Hub 5V (100 mm)', signals: '+5.0V VDD (Red), GND (Black)' },
        ],
      },
      {
        label: 'UBEC #2 → PI ZERO 2 WH',
        detail: '5.0V REGULATED → GPIO PIN 4 (+5V) & PIN 6 (GND)',
        port: 'OUT 2',
        conn: 'DUPONT',
        conductors: 2,
        segments: [
          { len: 100, badge: 'PI 4/6', badgeType: 'power', sku: 'BUS-04 1-Pin M-F Dupont Jumpers ×2 (100 mm)', signals: 'Pin 4: +5.0V (Red), Pin 6: GND (Black/Brown)' },
        ],
      },
    ],
  },
  {
    group: 'X330 6-PORT HUB',
    sub: '5.0V · 4 MBPS PROTOCOL 2.0 TTL · 19 CABLES',
    rows: [
      {
        label: 'U2D2 BUS UPLINK',
        detail: 'ROBOTIS U2D2 3P TTL → HUB PORT 1 (MASTER)',
        port: 'P1',
        conn: 'EH→X330',
        conductors: 3,
        segments: [
          { len: 100, badge: 'U2D2', badgeType: 'hub', sku: 'ACT-02 ROBOTIS Convertible X330-to-EH 3P (100 mm)', signals: '1:GND, 2:+5.0V, 3:DATA (4 Mbps Half-Duplex)' },
        ],
      },
      {
        label: 'LEFT LEG',
        detail: 'HIP YAW → HIP ROLL → HIP PITCH → KNEE → ANKLE',
        port: 'P2',
        conn: 'X330',
        conductors: 3,
        segments: [
          { len: 100, badge: '01', badgeType: 'servo', sku: 'ACT-02 X330 3P (100 mm) · Hub P2 → ID 1', signals: 'ID 01 left_hip_yaw · Mode 3 Position' },
          { len: 60, badge: '02', badgeType: 'servo', sku: 'ACT-02 X330 3P (60 mm) · ID 1 → ID 2', signals: 'ID 02 left_hip_roll · Mode 3 Position' },
          { len: 60, badge: '03', badgeType: 'servo', sku: 'ACT-02 X330 3P (60 mm) · ID 2 → ID 3', signals: 'ID 03 left_hip_pitch · Mode 3 Position' },
          { len: 100, badge: '04', badgeType: 'servo', sku: 'ACT-02 X330 3P (100 mm) · ID 3 → ID 4', signals: 'ID 04 left_knee (>) · Mode 3 Position' },
          { len: 100, badge: '05', badgeType: 'servo', sku: 'ACT-02 X330 3P (100 mm) · ID 4 → ID 5', signals: 'ID 05 left_ankle · Mode 3 Position' },
        ],
      },
      {
        label: 'RIGHT LEG',
        detail: 'HIP YAW → HIP ROLL → HIP PITCH → KNEE → ANKLE',
        port: 'P3',
        conn: 'X330',
        conductors: 3,
        segments: [
          { len: 100, badge: '06', badgeType: 'servo', sku: 'ACT-02 X330 3P (100 mm) · Hub P3 → ID 6', signals: 'ID 06 right_hip_yaw · Mode 3 Position' },
          { len: 60, badge: '07', badgeType: 'servo', sku: 'ACT-02 X330 3P (60 mm) · ID 6 → ID 7', signals: 'ID 07 right_hip_roll · Mode 3 Position' },
          { len: 60, badge: '08', badgeType: 'servo', sku: 'ACT-02 X330 3P (60 mm) · ID 7 → ID 8', signals: 'ID 08 right_hip_pitch · Mode 3 Position' },
          { len: 100, badge: '09', badgeType: 'servo', sku: 'ACT-02 X330 3P (100 mm) · ID 8 → ID 9', signals: 'ID 09 right_knee (>) · Mode 3 Position' },
          { len: 100, badge: '10', badgeType: 'servo', sku: 'ACT-02 X330 3P (100 mm) · ID 9 → ID 10', signals: 'ID 10 right_ankle · Mode 3 Position' },
        ],
      },
      {
        label: 'NECK & HEAD',
        detail: 'NECK YAW → NECK PITCH → HEAD ROLL (350 mA MODE 5)',
        port: 'P4',
        conn: 'X330',
        conductors: 3,
        segments: [
          { len: 100, badge: '11', badgeType: 'servo', sku: 'ACT-02 X330 3P (100 mm) · Hub P4 → ID 11', signals: 'ID 11 neck_yaw · Mode 5 (350 mA)' },
          { len: 60, badge: '12', badgeType: 'servo', sku: 'ACT-02 X330 3P (60 mm) · ID 11 → ID 12', signals: 'ID 12 neck_pitch · Mode 5 (350 mA)' },
          { len: 100, badge: '13', badgeType: 'servo', sku: 'ACT-02 X330 3P (100 mm) · ID 12 → ID 13', signals: 'ID 13 head_roll (±25°) · Mode 5 (350 mA)' },
        ],
      },
      {
        label: 'TAIL + LEFT WING',
        detail: 'TAIL PITCH (18) → LEFT WING PITCH (14) → HUG (15)',
        port: 'P5',
        conn: 'X330',
        conductors: 3,
        segments: [
          { len: 60, badge: '18', badgeType: 'servo', sku: 'ACT-02 X330 3P (60 mm) · Hub P5 → ID 18', signals: 'ID 18 tail_pitch (44°) · Mode 5 (350 mA)' },
          { len: 100, badge: '14', badgeType: 'servo', sku: 'ACT-02 X330 3P (100 mm) · ID 18 → ID 14', signals: 'ID 14 wing_left_pitch (HOME +2.30 rad) · Mode 3' },
          { len: 60, badge: '15', badgeType: 'servo', sku: 'ACT-02 X330 3P (60 mm) · ID 14 → ID 15 (Ø8mm 홀)', signals: 'ID 15 wing_left_hug · Mode 5 (350 mA)' },
        ],
      },
      {
        label: 'RIGHT WING',
        detail: 'RIGHT WING PITCH (16) → RIGHT WING HUG (17)',
        port: 'P6',
        conn: 'X330',
        conductors: 3,
        segments: [
          { len: 100, badge: '16', badgeType: 'servo', sku: 'ACT-02 X330 3P (100 mm) · Hub P6 → ID 16', signals: 'ID 16 wing_right_pitch (HOME +2.30 rad) · Mode 3' },
          { len: 60, badge: '17', badgeType: 'servo', sku: 'ACT-02 X330 3P (60 mm) · ID 16 → ID 17 (Ø8mm 홀)', signals: 'ID 17 wing_right_hug · Mode 5 (350 mA)' },
        ],
      },
    ],
  },
  {
    group: 'RASPBERRY PI ZERO 2 WH',
    sub: 'QWIIC I2C · GPIO PWM · CSI · USB OTG',
    rows: [
      {
        label: 'QWIIC I2C SENSORS',
        detail: 'SHIM (P1/3/5/6) → BNO085 → VL53L8CX → PN532',
        port: 'I2C1',
        conn: 'SH 1.0',
        conductors: 4,
        segments: [
          { len: 50, badge: '0x4A', badgeType: 'sensor', sku: 'SEN-04 Qwiic-to-Qwiic JST-SH 4P (50 mm)', signals: 'BNO085 IMU: GND(Blk), 3.3V(Red), SDA(Blu), SCL(Yel)' },
          { len: 50, badge: '0x29', badgeType: 'sensor', sku: 'SEN-04 Qwiic-to-Qwiic JST-SH 4P (50 mm)', signals: 'VL53L8CX 8×8 dToF: GND, 3.3V, SDA, SCL' },
          { len: 100, badge: '0x24', badgeType: 'sensor', sku: 'SEN-04 Qwiic-to-4P Female Dupont (100 mm)', signals: 'PN532 NFC (DIP 1/0): 3.3V→VCC, GND, Blue→SDA, Yel→SCL' },
        ],
      },
      {
        label: 'SK16 IRIS SERVO',
        detail: 'PIN 33 (GPIO13 PWM) · PIN 2 (+5V) · PIN 34 (GND)',
        port: 'GP13',
        conn: '2.54 3P',
        conductors: 3,
        segments: [
          { len: 100, badge: 'IRIS', badgeType: 'sensor', sku: 'ACT-03 GH-S37D + 3× 1P M-F Dupont (100 mm)', signals: 'Pin 33: PWM(Org), Pin 2: +5V(Red), Pin 34: GND(Brn)' },
        ],
      },
      {
        label: 'EMERALD STATUS LED',
        detail: 'PIN 37 (GPIO26) · PIN 39 (GND) · BUILT-IN RESISTOR',
        port: 'GP26',
        conn: '2.54 2P',
        conductors: 2,
        segments: [
          { len: 100, badge: 'LED', badgeType: 'sensor', sku: 'LED-01 3mm Green LED w/ Resistor 2P Dupont (100 mm)', signals: 'Pin 37: GPIO26 +(Grn), Pin 39: GND -(Blk)' },
        ],
      },
      {
        label: 'LEICA CAMERA CSI-2',
        detail: '22-PIN (0.5 mm) PI ZERO → 15-PIN (1.0 mm) PI CAM 3',
        port: 'CSI',
        conn: 'FFC 22→15',
        conductors: 15,
        segments: [
          { len: 150, badge: 'CAM3', badgeType: 'hub', sku: 'OPT-02 Pi Zero 22p-to-15p CSI Ribbon (150 mm)', signals: 'MIPI CSI-2 2-Lane Data + Clock + CCI I2C + 3.3V' },
        ],
      },
      {
        label: 'USB OTG 2-PORT HUB',
        detail: 'PI "USB" PORT → PORT A (U2D2) + PORT B (AUDIO)',
        port: 'OTG',
        conn: 'USB 2.0',
        conductors: 4,
        segments: [
          { len: 100, badge: 'HUB', badgeType: 'hub', sku: 'BUS-03 Micro-USB OTG 2-Port Y-Splitter (100 mm)', signals: 'VBUS(+5V), D-, D+, ID(GND), GND · splits into Port A & Port B' },
          { len: 150, badge: 'U2D2', badgeType: 'hub', sku: 'BUS-03 Short USB-A to Micro-USB Data Cable (150 mm)', signals: 'Port A → ROBOTIS U2D2 (/dev/ttyACM0 @ 4 Mbps)' },
          { len: 40, badge: 'AUDIO', badgeType: 'sensor', sku: 'AUD-01 UAC 1.0 USB Speaker+Mic Direct Plug (Port B)', signals: 'Port B → Driverless USB Audio (Linux ALSA Speaker + Mic)' },
        ],
      },
    ],
  },
];

// 5 Connectors — Front Face Drawings at Exact 12:1 Scale (matching tab3_cables_bottom.png!)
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
    socket: 'AMASS XT30U-M (PWR-04)',
    into: 'UNDERSIDE BAY ON/OFF PLUG',
    sku: 'PWR-01 + PWR-04 (80 MM)',
  },
  {
    id: 'x330',
    title: 'JST X330 / EH · 3 PINS',
    pitch: '2.5 MM PITCH · 4 MBPS TTL',
    kind: 'x330',
    pins: [
      { n: '1', sig: 'GND', color: '#1A1A19', cname: 'BLACK' },
      { n: '2', sig: '+5.0V VDD', color: '#454440', cname: 'BLK/STRIPE' },
      { n: '3', sig: 'DATA (TTL)', color: '#1A1A19', cname: 'BLACK' },
    ],
    plug: 'ROBOTIS X330-3P / EHR-3',
    socket: 'XL330 DUAL PORT / HUB P1–P6',
    into: '18× XL330 + HUB + U2D2',
    sku: '19× ACT-02 (60 / 100 MM)',
  },
  {
    id: 'qwiic',
    title: 'JST-SH / QWIIC · 4 PINS',
    pitch: '1.0 MM PITCH · 3.3V I2C',
    kind: 'qwiic',
    pins: [
      { n: '1', sig: 'GND', color: '#1A1A19', cname: 'BLACK' },
      { n: '2', sig: '+3.3V', color: '#C83E31', cname: 'RED' },
      { n: '3', sig: 'SDA1 (GP2)', color: '#2359B8', cname: 'BLUE' },
      { n: '4', sig: 'SCL1 (GP3)', color: '#D9A726', cname: 'YELLOW' },
    ],
    plug: 'JST SHR-04V-S-B',
    socket: 'BM04B-SRSS-TB (QWIIC)',
    into: 'SHIM → 0x4A → 0x29 → 0x24',
    sku: 'SEN-04 (2×50 + 1×100 MM)',
  },
  {
    id: 'dupont',
    title: 'DUPONT 2.54 · 3P + 2P',
    pitch: '2.54 MM · PI ZERO 2 WH GPIO',
    kind: 'dupont',
    pins: [
      { n: '33', sig: 'GP13 PWM', color: '#DF7822', cname: 'ORANGE' },
      { n: '02', sig: '+5.0V IRIS', color: '#C83E31', cname: 'RED' },
      { n: '34', sig: 'GND IRIS', color: '#6A4329', cname: 'BROWN' },
      { n: '37', sig: 'GP26 LED+', color: '#248A49', cname: 'GREEN' },
      { n: '39', sig: 'GND LED−', color: '#1A1A19', cname: 'BLACK' },
    ],
    plug: '2.54 MM FEMALE DUPONT',
    socket: 'PI ZERO 2 WH 40-PIN HEADER',
    into: 'GH-S37D · LED-01 · UBEC #2',
    sku: 'BUS-04 + LED-01 (100 MM)',
  },
  {
    id: 'csi',
    title: 'CSI FFC · 22→15 WAYS',
    pitch: '0.5 MM (PI) → 1.0 MM (CAM)',
    kind: 'csi',
    pins: [
      { n: '01', sig: 'GND SHIELD', color: '#D9A234', cname: 'GOLD FFC' },
      { n: '2–11', sig: 'CSI-2 2-LANE', color: '#C98F28', cname: 'DIFF PAIR' },
      { n: '13–14', sig: 'CAM I2C', color: '#B57D20', cname: 'SDA / SCL' },
      { n: '15', sig: '+3.3V CAM', color: '#C83E31', cname: 'POWER' },
    ],
    plug: '22P (11.5 mm) ↔ 15P (16 mm)',
    socket: 'PI ZERO CSI ↔ IMX708 CAM 3',
    into: 'PI ZERO 2 WH ↔ PI CAM 3',
    sku: 'OPT-02 PI ZERO FFC (150 MM)',
  },
];

// Fallback 30 Assembly Steps (merged with / overridden by atlas_manifest.json when available)
const FALLBACK_STEPS = [
  { step: 1, code: '01', phase_ko: '벤치 세팅', phase_en: 'BENCH SETUP', title_ko: '서보 1개씩 ID (1..18) & 4 Mbps 저장', title_en: 'Assign Servo IDs 1..18 One-by-One', instruction_ko: 'X330 허브에 새 XL330-M288-T 서보를 반드시 1개씩만 연결한 뒤 --set-id 1..18을 실행해 4 Mbps와 고유 ID를 EEPROM에 저장하고 #1~#18 번호 스티커를 붙입니다.', instruction_en: 'Connect one XL330-M288-T at a time to the X330 hub and run --set-id 1..18 to permanently store each ID and 4 Mbps baud rate, then label each servo.', parts_used: ['left_hip_yaw_xl330', 'u2d2_usb_ttl', 'x330_6port_hub', 'ubec_5v0_8a'], fasteners: ['번호 스티커 #1..#18'], servo_ids: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18], cli_cmd: 'python3 deploy_v5_dynamixel.py --set-id 1 --port /dev/ttyACM0' },
  { step: 2, code: '02', phase_ko: '벤치 세팅', phase_en: 'BENCH SETUP', title_ko: '5.0V 점퍼 확인 & 18축 혼 영점(2048) 정렬', title_en: 'Verify 5.0V Jumper & Center All 18 Horns', instruction_ko: 'Hobbywing 8A UBEC 점퍼 캡이 5.0V인지 육안으로 확인하고(6.0V 금지!), 18개 서보를 모두 허브에 연결해 --center-horns로 정중앙 2048 틱(0.000 rad)에 맞춥니다.', instruction_en: 'Confirm the UBEC jumper sits on 5.0V (never 6.0V), connect all 18 labeled servos, and run --center-horns to zero every horn at tick 2048.', parts_used: ['ubec_5v0_8a', 'x330_6port_hub', 'u2d2_usb_ttl'], fasteners: ['5.0V 점퍼 캡'], servo_ids: [1, 18], cli_cmd: 'python3 deploy_v5_dynamixel.py --center-horns --port /dev/ttyACM0' },
  { step: 3, code: '03', phase_ko: '벤치 세팅', phase_en: 'BENCH SETUP', title_ko: 'MR63ZZ 베어링 8개 & M2 육각 너트 손가락 압입', title_en: 'Hand-Press MR63ZZ Bearings & Captive M2 Nuts', instruction_ko: '양다리 클레비스(6곳)와 목 짐벌 브릿지(2곳)의 Ø6.15 mm 시트에 MR63ZZ 베어링을 엄지로 압입하고, 4.2 mm 육각 홈마다 M2 육각 너트를 넣어 둡니다.', instruction_en: 'Thumb-press 8× MR63ZZ bearings into the Ø6.15 mm leg/neck clevis seats and drop 4.0 mm M2 hex nuts into the 4.2 mm captive pockets.', parts_used: ['v5_left_ankle_clevis', 'v5_left_shin_mech', 'v5_left_thigh_mech', 'v5_neck_roll_bridge'], fasteners: ['8× MR63ZZ (2 spare)', 'M2 육각 너트 (4.0mm AF)'], servo_ids: [] },
  { step: 4, code: '04', phase_ko: '좌측 다리', phase_en: 'LEFT LEG', title_ko: '좌측 TPU 발바닥 & 발목 클레비스 (ID 5)', title_en: 'Left TPU Foot & Ankle Clevis (ID 5)', instruction_ko: 'v5_left_foot_oval_tpu 바닥 너트 포켓에 M2 너트 2개를 넣고 v5_left_ankle_clevis를 M2×8 볼트 2개로 체결한 뒤 ID 5(left_ankle) 서보 혼과 반대편 베어링 귀를 동축 결합합니다.', instruction_en: 'Bolt v5_left_ankle_clevis onto v5_left_foot_oval_tpu with 2× M2×8 screws and mate coaxially onto ID 5 horn + opposite MR63ZZ ear.', parts_used: ['v5_left_foot_oval_tpu', 'v5_left_ankle_clevis', 'v5_left_foot_screw_trim', 'left_ankle_xl330'], fasteners: ['M2×8 ×3', 'M2 혼 나사', '1× MR63ZZ'], servo_ids: [5] },
  { step: 5, code: '05', phase_ko: '좌측 다리', phase_en: 'LEFT LEG', title_ko: '좌측 정강이 (38.60 mm) & 무릎 서보 (ID 4)', title_en: 'Left Shin (38.60 mm) & Knee Servo (ID 4)', instruction_ko: 'v5_left_shin_mech 하단에 ID 5를 고정하고 100 mm X330 케이블을 5.5×4.0 mm 채널로 뽑아 올린 뒤, 상단 귀에 ID 4(left_knee)를 역관절(>) 방향으로 결합합니다.', instruction_en: 'Mount ID 5 in v5_left_shin_mech, route the 100 mm cable up the 5.5×4.0 mm channel, and mate ID 4 (left_knee) in reverse-angled > orientation.', parts_used: ['v5_left_shin_mech', 'v5_left_shin_screws_trim', 'left_ankle_xl330', 'left_knee_xl330'], fasteners: ['M2×8 ×4', '1× MR63ZZ'], servo_ids: [4, 5] },
  { step: 6, code: '06', phase_ko: '좌측 다리', phase_en: 'LEFT LEG', title_ko: '좌측 허벅지 (39.25 mm) & 브라스 부싱 (ID 3)', title_en: 'Left Thigh (39.25 mm) & Brass Bushing (ID 3)', instruction_ko: 'v5_left_thigh_mech에 ID 4를 고정하고 v5_left_knee_brass_bushing과 트림을 장착한 뒤, 상단 클레비스에 ID 3(left_hip_pitch)을 결합합니다.', instruction_en: 'Bolt v5_left_thigh_mech and v5_left_knee_brass_bushing onto ID 4, then mate ID 3 (left_hip_pitch) at the upper hip pivot.', parts_used: ['v5_left_thigh_mech', 'v5_left_knee_brass_bushing', 'v5_left_thigh_pivot_trim', 'left_knee_xl330', 'left_hip_pitch_xl330'], fasteners: ['M2×8 ×4', '1× MR63ZZ'], servo_ids: [3, 4] },
  { step: 7, code: '07', phase_ko: '좌측 다리', phase_en: 'LEFT LEG', title_ko: '좌측 골반 롤/요 클레비스 (ID 2, ID 1)', title_en: 'Left Hip Roll & Yaw Yoke (ID 2, ID 1)', instruction_ko: 'v5_left_hip_roll_clevis에 ID 3과 ID 2(left_hip_roll)를 체결하고, 상단에 v5_left_hip_yaw_yoke 및 ID 1(left_hip_yaw) 서보를 조립합니다.', instruction_en: 'Assemble ID 3 and ID 2 onto v5_left_hip_roll_clevis, then bolt v5_left_hip_yaw_yoke and ID 1 (left_hip_yaw) above.', parts_used: ['v5_left_hip_roll_clevis', 'v5_left_hip_yaw_yoke', 'left_hip_roll_xl330', 'left_hip_yaw_xl330'], fasteners: ['M2×8 ×4', 'M2 혼 나사 ×2'], servo_ids: [1, 2, 3] },
  { step: 8, code: '08', phase_ko: '좌측 다리', phase_en: 'LEFT LEG', title_ko: '좌측 다리 3P X330 데이지체인 배선', title_en: 'Route Left Leg 3P X330 Daisy-Chain', instruction_ko: 'ID 5→(100mm)→ID 4→(100mm)→ID 3→(60mm)→ID 2→(60mm)→ID 1 순으로 클릭 연결하고 ID 1의 빈 포트에 허브 Port 2용 100 mm 리드를 꽂아 둡니다.', instruction_en: 'Click 3P X330 cables along ID 5→4 (100 mm)→3 (100 mm)→2 (60 mm)→1 (60 mm) and leave a 100 mm lead from ID 1 for Hub Port 2.', parts_used: ['v5_left_shin_mech', 'v5_left_thigh_mech', 'left_hip_yaw_xl330'], fasteners: ['100mm ×3', '60mm ×2 X330 케이블'], servo_ids: [1, 2, 3, 4, 5] },
  { step: 9, code: '09', phase_ko: '우측 다리', phase_en: 'RIGHT LEG', title_ko: '우측 TPU 발바닥 & 발목 클레비스 (ID 10)', title_en: 'Right TPU Foot & Ankle (ID 10)', instruction_ko: '04단계와 완전 대칭으로 v5_right_foot_oval_tpu + v5_right_ankle_clevis + ID 10(right_ankle)을 MR63ZZ 베어링과 함께 동축 조립합니다.', instruction_en: 'Mirror Step 04 for the right foot: bolt v5_right_ankle_clevis onto v5_right_foot_oval_tpu and mate coaxially onto ID 10.', parts_used: ['v5_right_foot_oval_tpu', 'v5_right_ankle_clevis', 'v5_right_foot_screw_trim', 'right_ankle_xl330'], fasteners: ['M2×8 ×3', '1× MR63ZZ'], servo_ids: [10] },
  { step: 10, code: '10', phase_ko: '우측 다리', phase_en: 'RIGHT LEG', title_ko: '우측 정강이 (38.60 mm) & 무릎 서보 (ID 9)', title_en: 'Right Shin & Knee Servo (ID 9)', instruction_ko: '05단계 대칭으로 v5_right_shin_mech에 ID 10과 ID 9(right_knee)를 역관절(>) 형태로 체결하고 100 mm 케이블을 채널로 통과시킵니다.', instruction_en: 'Mirror Step 05: assemble v5_right_shin_mech with ID 10 and ID 9 (right_knee) and route the 100 mm cable through the leg channel.', parts_used: ['v5_right_shin_mech', 'v5_right_shin_screws_trim', 'right_ankle_xl330', 'right_knee_xl330'], fasteners: ['M2×8 ×4', '1× MR63ZZ'], servo_ids: [9, 10] },
  { step: 11, code: '11', phase_ko: '우측 다리', phase_en: 'RIGHT LEG', title_ko: '우측 허벅지 (39.25 mm) & 브라스 부싱 (ID 8)', title_en: 'Right Thigh & Hip Pitch (ID 8)', instruction_ko: '06단계 대칭으로 v5_right_thigh_mech + v5_right_knee_brass_bushing을 ID 9에 결합하고 상단에 ID 8(right_hip_pitch)을 장착합니다.', instruction_en: 'Mirror Step 06: mount v5_right_thigh_mech + brass bushing onto ID 9 and attach ID 8 (right_hip_pitch).', parts_used: ['v5_right_thigh_mech', 'v5_right_knee_brass_bushing', 'v5_right_thigh_pivot_trim', 'right_knee_xl330', 'right_hip_pitch_xl330'], fasteners: ['M2×8 ×4', '1× MR63ZZ'], servo_ids: [8, 9] },
  { step: 12, code: '12', phase_ko: '우측 다리', phase_en: 'RIGHT LEG', title_ko: '우측 골반 롤/요 (ID 7, ID 6) & 3P 하네스', title_en: 'Right Hip Roll/Yaw (ID 7, 6) & Harness', instruction_ko: 'v5_right_hip_roll_clevis + v5_right_hip_yaw_yoke로 ID 7·ID 6을 완성하고 ID 10→9→8→7→6 데이지체인 + Hub Port 3용 100 mm 리드를 연결합니다.', instruction_en: 'Complete right hip ID 7 & ID 6 and daisy-chain ID 10→9→8→7→6 with a 100 mm lead to Hub Port 3.', parts_used: ['v5_right_hip_roll_clevis', 'v5_right_hip_yaw_yoke', 'right_hip_roll_xl330', 'right_hip_yaw_xl330'], fasteners: ['100mm ×3', '60mm ×2 X330 케이블'], servo_ids: [6, 7, 8, 9, 10] },
  { step: 13, code: '13', phase_ko: '날개·꼬리', phase_en: 'WINGS & TAIL', title_ko: '좌측 물방울 날개 & 사파이어 밴드 (ID 14, 15)', title_en: 'Left Teardrop Wing Assembly (ID 14, 15)', instruction_ko: 'v5_wing_left_paddle_black에 사파이어 밴드와 TPU 그립을 끼워 ID 15(wing_left_hug)에 고정하고, v5_wing_left_hub의 Ø8.0 mm 중앙 홀로 60 mm 케이블을 통과시킵니다.', instruction_en: 'Snap the sapphire band and TPU grip onto v5_wing_left_paddle_black, bolt to ID 15, and route a 60 mm cable through the Ø8 mm hub bore to ID 14.', parts_used: ['v5_wing_left_paddle_black', 'v5_wing_left_sapphire_band', 'v5_wing_left_grip_tpu', 'v5_wing_left_hub', 'left_wing_pitch_xl330', 'left_wing_hug_xl330'], fasteners: ['M2×8 ×4', '60mm X330 케이블'], servo_ids: [14, 15] },
  { step: 14, code: '14', phase_ko: '날개·꼬리', phase_en: 'WINGS & TAIL', title_ko: '우측 물방울 날개 대칭 조립 (ID 16, 17)', title_en: 'Right Teardrop Wing Assembly (ID 16, 17)', instruction_ko: '13단계와 대칭으로 v5_wing_right_paddle_black + 사파이어 밴드 + TPU 그립 + v5_wing_right_hub를 ID 17·ID 16에 조립하고 60 mm 케이블을 연결합니다.', instruction_en: 'Mirror Step 13 for the right wing (ID 16 pitch + ID 17 hug) with 60 mm inter-servo cable routed through the shoulder hub.', parts_used: ['v5_wing_right_paddle_black', 'v5_wing_right_sapphire_band', 'v5_wing_right_grip_tpu', 'v5_wing_right_hub', 'right_wing_pitch_xl330', 'right_wing_hug_xl330'], fasteners: ['M2×8 ×4', '60mm X330 케이블'], servo_ids: [16, 17] },
  { step: 15, code: '15', phase_ko: '날개·꼬리', phase_en: 'WINGS & TAIL', title_ko: '44° 각면 까치 꼬리 & 사파이어 팁 (ID 18)', title_en: '44° Faceted Magpie Tail (ID 18)', instruction_ko: 'v5_tail_black_bar 끝에 v5_tail_sapphire_tip을 결합하고 후면 그로밋을 통해 ID 18(tail_pitch) 서보 혼에 M2 볼트로 고정합니다.', instruction_en: 'Mate v5_tail_sapphire_tip onto v5_tail_black_bar and bolt the root flange onto ID 18 (tail_pitch) horn.', parts_used: ['v5_tail_black_bar', 'v5_tail_sapphire_tip', 'tail_pitch_xl330'], fasteners: ['M2×8 ×2', 'M2 혼 나사'], servo_ids: [18] },
  { step: 16, code: '16', phase_ko: '조약돌 몸통', phase_en: 'TORSO CORE', title_ko: '하부 조약돌 보울에 좌/우 다리 결합 (ID 1, 6)', title_en: 'Mount Left & Right Legs into Lower Bowl', instruction_ko: '완성된 좌측 다리(ID 1)와 우측 다리(ID 6)를 v5_torso_lower_bowl 내부 골반 포켓에 안착시키고 M2 볼트와 육각 너트로 단단히 체결합니다.', instruction_en: 'Seat both completed leg assemblies (ID 1 & ID 6) into v5_torso_lower_bowl pelvis pockets and fasten with M2 bolts and captive hex nuts.', parts_used: ['v5_torso_lower_bowl', 'left_hip_yaw_xl330', 'right_hip_yaw_xl330'], fasteners: ['M2×8 ×8', 'M2 육각 너트 ×8'], servo_ids: [1, 6] },
  { step: 17, code: '17', phase_ko: '조약돌 몸통', phase_en: 'TORSO CORE', title_ko: '4슬롯 전자부품 카드 가이드 랙 삽입', title_en: 'Load 4-Slot Torso Electronics Rack', instruction_ko: 'v5_torso_electronics_rack을 몸통 중앙에 고정한 뒤 전면 세로 슬롯에 5.0V 8A UBEC(스위치 ON 고정!), 중앙 선반에 U2D2, 최상단 선반에 X330 6포트 허브를 슬라이드 삽입합니다.', instruction_en: 'Fasten v5_torso_electronics_rack inside the lower bowl and slide in the 5.0V 8A UBEC (switch left ON), U2D2, and top X330 6-Port Hub.', parts_used: ['v5_torso_electronics_rack', 'ubec_5v0_8a', 'u2d2_usb_ttl', 'x330_6port_hub'], fasteners: ['M2×8 ×2', 'PWR-04 XT30 어댑터'], servo_ids: [] },
  { step: 18, code: '18', phase_ko: '조약돌 몸통', phase_en: 'TORSO CORE', title_ko: 'X330 6포트 허브 전체 배선 (P1~P6 + 5V PWR IN)', title_en: 'Wire X330 6-Port Hub (P1–P6 + 5V Power)', instruction_ko: '별도 5V PWR IN 단자에 UBEC 출력 #1을 꽂고, P1=U2D2 업링크, P2=좌다리(1→5), P3=우다리(6→10), P4=목(11→13), P5=꼬리+좌날개(18→14→15), P6=우날개(16→17) 순으로 정확히 체결합니다.', instruction_en: 'Feed 5.0V UBEC Output #1 into the dedicated 5V PWR IN header, then plug P1=U2D2, P2=Left Leg (1..5), P3=Right Leg (6..10), P4=Neck (11..13), P5=Tail+L-Wing (18→14→15), P6=R-Wing (16→17).', parts_used: ['x330_6port_hub', 'u2d2_usb_ttl', 'ubec_5v0_8a'], fasteners: ['BUS-04 5V 전원선', 'Convertible 3P'], servo_ids: [1, 6, 11, 14, 16, 18] },
  { step: 19, code: '19', phase_ko: '조약돌 몸통', phase_en: 'TORSO CORE', title_ko: '어깨 날개(ID 14, 16) & 꼬리(ID 18) 몸통 장착', title_en: 'Mount Wings & Tail to Torso Core', instruction_ko: '양 어깨 내측 마운트에 ID 14·ID 16을, 후면 테일 마운트에 ID 18을 고정하고 배선을 각각 허브 Port 5(ID 18→14→15)와 Port 6(ID 16→17)에 정리합니다.', instruction_en: 'Bolt ID 14, ID 16 shoulder servos and ID 18 tail servo into the torso core and route their 3P harnesses cleanly to Hub P5 and P6.', parts_used: ['v5_torso_lower_bowl', 'left_wing_pitch_xl330', 'right_wing_pitch_xl330', 'tail_pitch_xl330'], fasteners: ['M2×8 ×6', '60mm/100mm X330'], servo_ids: [14, 15, 16, 17, 18] },
  { step: 20, code: '20', phase_ko: '3축 목', phase_en: '3-DOF NECK', title_ko: '3자유도 이중 지지 짐벌 목 조립 (ID 11, 12, 13)', title_en: 'Assemble 3-DOF Gimbal Neck (ID 11–13)', instruction_ko: 'v5_torso_neck_collar 아래 ID 11을 고정하고 v5_neck_pitch_clevis(ID 12) → v5_neck_roll_bridge(MR63ZZ 2개)를 체결한 뒤 X330·USB·5V/GND 3가닥을 중앙 5.5×4.0 mm 창으로 뽑아 올립니다.', instruction_en: 'Stack v5_torso_neck_collar + ID 11 + v5_neck_pitch_clevis (ID 12) + v5_neck_roll_bridge (2× MR63ZZ), routing X330, U2D2 USB, and 5V/GND up the center channel.', parts_used: ['v5_torso_neck_collar', 'v5_neck_pitch_clevis', 'v5_neck_roll_bridge', 'neck_yaw_xl330', 'neck_pitch_xl330', 'head_roll_xl330'], fasteners: ['2× MR63ZZ', 'M2×8 ×6'], servo_ids: [11, 12, 13] },
  { step: 21, code: '21', phase_ko: '라이카 헤드', phase_en: 'LEICA HEAD', title_ko: '전면 페이스플레이트, 렌즈 배럴 & SK16 금속 조리개', title_en: 'Faceplate, Lens Barrel & SK16 Metal Iris', instruction_ko: 'v5_head_front_shell에 페이스플레이트, 좌측(뷰어 기준) 실버 렌즈 배럴, 우측 보조 베젤, 하단 3mm 에메랄드 LED를 끼우고 배럴 뒤 보어에 SK16 금속 조리개(핀이 외측 향하게)를 안착합니다.', instruction_en: 'Fit faceplate, satin-silver lens barrel, right aux bezel, and 3mm emerald LED into v5_head_front_shell, then seat the Ø26 mm SK16 metal iris with its lever pin facing outward.', parts_used: ['v5_head_front_shell', 'v5_head_faceplate', 'v5_head_lens_barrel', 'v5_head_lens_inner_hood', 'v5_head_aux_bezel', 'sk16_metal_iris'], fasteners: ['3mm LED (LED-01)', '전시용 더미 5종 미장착'], servo_ids: [] },
  { step: 22, code: '22', phase_ko: '라이카 헤드', phase_en: 'LEICA HEAD', title_ko: 'GH-S37D 조리개 포크 레버 & Pi Camera 3 장착', title_en: 'SK16 Iris Linkage & Pi Camera Module 3', instruction_ko: 'GH-S37D 마이크로 서보에 v5_head_iris_lever의 U자 포크를 SK16 핀에 걸어 체결하고, 조리개 바로 뒤에 15cm 22→15p 리본을 끼운 Pi Camera 3를 고정합니다.', instruction_en: 'Mount GH-S37D servo, engage v5_head_iris_lever fork over the SK16 pin, and fasten Pi Camera 3 (with 150 mm 22→15p CSI ribbon latched) behind the iris.', parts_used: ['iris_micro_servo', 'v5_head_iris_lever', 'sk16_metal_iris', 'pi_cam3_af'], fasteners: ['M2×6 ×4', '22→15p 150mm FFC'], servo_ids: [] },
  { step: 23, code: '23', phase_ko: '라이카 헤드', phase_en: 'LEICA HEAD', title_ko: 'Qwiic 센서 3종 (0x4A/0x29/0x24) & USB 오디오 내장', title_en: 'Install Qwiic Sensors & USB Audio Combo', instruction_ko: '보조 베젤 뒤에 VL53L8CX(0x29), 우측 하단에 USB 스피커+마이크, 상단 선반에 BNO085(0x4A), 천장에 PN532(0x24 · DIP CH1=ON, CH2=OFF)를 배치하고 Qwiic 케이블 3개를 딸깍 연결합니다.', instruction_en: 'Seat VL53L8CX (0x29), USB Speaker+Mic, BNO085 (0x4A), and PN532 (0x24, DIP 1/0) inside the head and click all 3 Qwiic JST-SH cables.', parts_used: ['vl53l8cx_8x8_tof', 'bno085_qwiic_imu', 'pn532_nfc', 'usb_speaker_mic'], fasteners: ['50mm Qwiic ×2', '100mm Qwiic-Dupont ×1'], servo_ids: [] },
  { step: 24, code: '24', phase_ko: '라이카 헤드', phase_en: 'LEICA HEAD', title_ko: '후면 리드 Pi Zero 2 WH 슬라이드 & CSI 리본 체결', title_en: 'Mount Pi Zero 2 WH on Rear Lid', instruction_ko: 'Pi Zero 2 WH의 1~6번 핀에 Qwiic Pi SHIM을 끼우고 64GB MicroSD와 22핀 CSI 리본을 잠근 뒤 v5_head_rear_lid 안쪽 카드 가이드 레일에 슬라이드 고정합니다.', instruction_en: 'Press Qwiic Pi SHIM onto Pi Zero 2 WH pins 1..6, insert the 64GB MicroSD, latch the 22-pin CSI ribbon, and slide the board into v5_head_rear_lid rails.', parts_used: ['v5_head_rear_lid', 'pi_zero_2wh_sbc'], fasteners: ['Qwiic Pi SHIM', '64GB MicroSD'], servo_ids: [] },
  { step: 25, code: '25', phase_ko: '라이카 헤드', phase_en: 'LEICA HEAD', title_ko: '헤드-목 결합 (ID 13) & GPIO/USB OTG 직결', title_en: 'Mate Head to Neck & Plug GPIO / OTG', instruction_ko: '헤드 하단 ID 13을 v5_neck_roll_bridge 상단 X축 귀에 체결하고, GPIO Pin 4/6(5V), Pin 33/2/34(조리개), Pin 37/39(LED), 안쪽 USB 포트(OTG 허브→U2D2+오디오)를 모두 꽂습니다.', instruction_en: 'Bolt the head onto ID 13 / neck roll bridge and plug Pin 4/6 (5V), Pin 33/2/34 (iris), Pin 37/39 (LED), and inner USB OTG hub (U2D2 + audio).', parts_used: ['v5_head_front_shell', 'v5_neck_roll_bridge', 'head_roll_xl330', 'pi_zero_2wh_sbc'], fasteners: ['1P Dupont 점퍼 ×5', 'OTG 2포트 허브'], servo_ids: [13] },
  { step: 26, code: '26', phase_ko: '악세서리', phase_en: 'ECOSYSTEM PROPS', title_ko: '자석식 미니 갓 · 두루마리 · 둥지 · CLICK! 스케이트', title_en: 'Assemble Magnetic Props & CLICK! Skates', instruction_ko: 'Ø6×2 mm N52 자석을 미니 갓(+NTAG215 스티커), 둥지 독, CLICK! 롤러스케이트에 압입하고 스케이트 TPU 바퀴 4개를 M2×16 축 볼트로 부드럽게 체결합니다.', instruction_en: 'Press Ø6×2 mm N52 magnets into Mini-Gat (+NTAG215 sticker), Nest Dock, and CLICK! Roller-Skates; mount 4× TPU wheels on M2×16 axles.', parts_used: ['v5_prop_gat_black', 'v5_prop_gat_cord', 'v5_prop_nest_dock', 'v5_prop_scroll_ivory', 'v5_prop_scroll_band', 'v5_prop_skate_left_frame', 'v5_prop_skate_left_wheel', 'v5_prop_skate_right_frame', 'v5_prop_skate_right_wheel'], fasteners: ['Ø6×2 N52 자석', 'NTAG215 태그', 'M2×16 ×4'], servo_ids: [] },
  { step: 27, code: '27', phase_ko: '사전 진단', phase_en: 'PRE-CLOSE CHECK', title_ko: '쉘 닫기 전 필수! --check-wiring 배선·전압 자가진단', title_en: 'Pre-Close Diagnostic (--check-wiring)', instruction_ko: '몸통과 헤드 쉘을 닫기 전 임시로 배터리를 연결해 --check-wiring을 실행하세요. 18/18 서보(4.6~5.5V), I2C 0x4A/0x29/0x24, GPIO13 조리개 스윕, GPIO26 LED 점등을 모두 확인합니다.', instruction_en: 'BEFORE closing the shells, run --check-wiring to confirm 18/18 servos (4.6–5.5 V), I2C 0x4A/0x29/0x24, GPIO13 iris sweep, and GPIO26 emerald LED.', parts_used: ['pi_zero_2wh_sbc', 'x330_6port_hub', 'sk16_metal_iris'], fasteners: ['SSH pi@kkachi.local'], servo_ids: [1, 18], cli_cmd: 'python3 deploy_v5_dynamixel.py --check-wiring --port /dev/ttyACM0 --i2c-bus 1' },
  { step: 28, code: '28', phase_ko: '외장 마감', phase_en: 'SHELL CLOSURE', title_ko: '오트 크림 조약돌 상부 돔 무결점 클램쉘 결합', title_en: 'Close Spotless Oat-Cream Upper Dome', instruction_ko: 'v5_torso_upper_dome 내부 보스 4곳에 M2 육각 너트를 넣고 하부 보울의 인터로킹 립 위에 맞물려 덮은 뒤 하단 카운터보어에서 M2×12 볼트 4개로 닫습니다.', instruction_en: 'Drop 4× M2 hex nuts into v5_torso_upper_dome bosses, interlock the equatorial step lip onto v5_torso_lower_bowl, and fasten 4× M2×12 screws from underneath.', parts_used: ['v5_torso_upper_dome', 'v5_torso_lower_bowl'], fasteners: ['M2×12 ×4', 'M2 육각 너트 ×4'], servo_ids: [] },
  { step: 29, code: '29', phase_ko: '외장 마감', phase_en: 'SHELL CLOSURE', title_ko: '라이카 헤드 후면 리드 결합 (4× M2 캡티브 너트)', title_en: 'Close Leica Head Rear Lid', instruction_ko: 'v5_head_front_shell 네 모서리 측면 침니에 M2 육각 너트 4개를 밀어 넣고 배선이 찝히지 않게 정리한 뒤 v5_head_rear_lid를 M2×8 볼트 4개로 체결합니다.', instruction_en: 'Slide 4× M2 hex nuts into the rear shell corner chimneys, tuck cables clear, and fasten v5_head_rear_lid with 4× M2×8 screws.', parts_used: ['v5_head_front_shell', 'v5_head_rear_lid'], fasteners: ['M2×8 ×4', 'M2 육각 너트 ×4'], servo_ids: [] },
  { step: 30, code: '30', phase_ko: '배터리·부팅', phase_en: 'BATTERY LAST & BOOT', title_ko: '하단 배터리 삽입, XT30 전원 투입 & 50 Hz 첫 자율 기립', title_en: 'Insert LiPo Last & Boot 50 Hz ONNX', instruction_ko: '마지막으로 2S 7.4V 850mAh 배터리를 바닥 57.6×16.2 mm 베이로 밀어 넣고 노란 XT30을 딸깍 꽂은 뒤 v5_torso_battery_door를 M2×6 볼트 2개로 닫아 첫 자율 기립을 시작합니다!', instruction_en: 'Slide the 2S 850mAh LiPo into the underside 57.6×16.2 mm bay, click the yellow XT30 plug ON, secure v5_torso_battery_door with 2× M2×6 screws, and boot the 50 Hz ONNX runtime!', parts_used: ['battery_2s_850mah', 'v5_torso_battery_door', 'v5_torso_lower_bowl'], fasteners: ['M2×6 ×2', 'XT30 전원 ON'], servo_ids: [1, 18], cli_cmd: 'python3 deploy_v5_dynamixel.py --port /dev/ttyACM0 --baud 4000000 --app bundle_v5/kkachi_v5.app' },
];

// Global App State
const state = {
  manifest: null,
  bomItems: [],
  steps: [...FALLBACK_STEPS],
  colorwayIndex: 0,
  activeChapter: 0,
  chapterFloat: 0,
  userOrbited: false,
  showProps: false,
  pointerNDC: { x: 0, y: 0 },
  clickAnimT: 0,
  activeTab: 'parts',
  bomCategory: 'all',
  bomQuery: '',
  stepPhase: 'all',
  modalStepIdx: 0,
  selectedBoardId: null,
};

// ==========================================================================
// DATA LOADING (atlas_manifest.json + CSV fallback)
// ==========================================================================
function parseCsv(text) {
  const rows = [];
  let row = [];
  let field = '';
  let inQuotes = false;
  for (let i = 0; i < text.length; i++) {
    const ch = text[i];
    if (inQuotes) {
      if (ch === '"') {
        if (text[i + 1] === '"') {
          field += '"';
          i++;
        } else {
          inQuotes = false;
        }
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
      if (row.some((c) => c.trim() !== '')) rows.push(row);
      row = [];
      field = '';
    } else {
      field += ch;
    }
  }
  if (field.length || row.length) {
    row.push(field);
    if (row.some((c) => c.trim() !== '')) rows.push(row);
  }
  if (!rows.length) return [];
  const header = rows[0].map((h) => h.trim());
  return rows.slice(1).map((r) => {
    const obj = {};
    header.forEach((k, idx) => {
      obj[k] = (r[idx] ?? '').trim();
    });
    return obj;
  });
}

async function loadDataSources() {
  let manifest = null;
  try {
    const res = await fetch('/atlas_v5/data/atlas_manifest.json', { cache: 'no-cache' });
    if (res.ok) manifest = await res.json();
  } catch (err) {
    console.warn('[atlas_v5] atlas_manifest.json not yet ready, using cad_v5_manifest.json fallback:', err);
  }

  // Fallback to cad_v5_manifest.json if atlas_manifest.json is still being generated
  if (!manifest) {
    try {
      const cadRes = await fetch('/cad_v5_manifest.json');
      if (cadRes.ok) {
        const cad = await cadRes.json();
        manifest = buildFallbackManifestFromCad(cad);
      }
    } catch (err) {
      console.error('[atlas_v5] Failed to load fallback CAD manifest:', err);
    }
  }

  state.manifest = manifest;

  if (manifest && Array.isArray(manifest.bom_items) && manifest.bom_items.length > 0) {
    state.bomItems = manifest.bom_items;
  } else {
    try {
      const csvRes = await fetch('/BOM_v5_OPEN_SOURCE.csv');
      if (csvRes.ok) state.bomItems = parseCsv(await csvRes.text());
    } catch (err) {
      console.warn('[atlas_v5] Could not fetch BOM CSV:', err);
    }
  }

  if (manifest && Array.isArray(manifest.steps) && manifest.steps.length === 30) {
    // Merge manifest steps with fallback fields to guarantee Korean/English/CLI completeness
    state.steps = manifest.steps.map((s, idx) => ({
      ...FALLBACK_STEPS[idx],
      ...s,
      image_url: s.image_url || `/atlas_v5/assets/steps/step_${String(idx + 1).padStart(2, '0')}.png`,
    }));
  }
}

function classifyPrintedPart(name, material) {
  let role = 'shell_black';
  let chapterGroup = 'legs';
  let explodeVec = [0, 0, 0];

  if (name.startsWith('v5_prop_')) {
    role = name.includes('sapphire') || name.includes('cord') || name.includes('band') || name.includes('frame')
      ? 'accent_sapphire'
      : name.includes('nest') || name.includes('scroll_ivory')
        ? 'shell_cream'
        : name.includes('wheel')
          ? 'tpu_sole'
          : 'prop';
    chapterGroup = 'props';
    explodeVec = [0, 0, 0];
  } else if (name.startsWith('v5_head_')) {
    if (name === 'v5_head_rear_lid') {
      chapterGroup = 'head_lid';
      explodeVec = [-55, 0, 88];
    } else if (name === 'v5_head_front_shell') {
      chapterGroup = 'head_shell';
      explodeVec = [12, 0, 88];
    } else {
      chapterGroup = 'head_optics';
      explodeVec = [52, 0, 92];
    }
    if (name === 'v5_head_lens_barrel') role = 'silver_lens';
    else if (name === 'v5_head_power_led') role = 'led_emerald';
    else if (name.includes('glass') || name.includes('iris_blades') || name.includes('hood') || name.includes('glint')) role = 'optical_dark';
    else role = 'shell_black';
  } else if (name.startsWith('v5_neck_') || name === 'v5_torso_neck_collar') {
    chapterGroup = 'neck';
    explodeVec = [0, 0, 52];
    role = 'shell_black';
  } else if (name === 'v5_torso_upper_dome') {
    chapterGroup = 'torso_upper';
    role = 'shell_cream';
    explodeVec = [0, 0, 54];
  } else if (name === 'v5_torso_lower_bowl') {
    chapterGroup = 'torso_lower';
    role = 'shell_cream';
    explodeVec = [0, 0, -14];
  } else if (name === 'v5_torso_battery_door') {
    chapterGroup = 'torso_door';
    role = 'shell_cream';
    explodeVec = [0, 0, -56];
  } else if (name === 'v5_torso_electronics_rack') {
    chapterGroup = 'torso_rack';
    role = 'internal_dfm';
    explodeVec = [42, 0, 12];
  } else if (name.startsWith('v5_wing_')) {
    chapterGroup = 'wings';
    const sgn = name.includes('left') ? 1 : -1;
    explodeVec = [8, sgn * 62, 16];
    if (name.includes('sapphire')) role = 'accent_sapphire';
    else if (name.includes('tpu')) role = 'tpu_sole';
    else role = 'shell_black';
  } else if (name.startsWith('v5_tail_')) {
    chapterGroup = 'tail';
    explodeVec = [-52, 0, 26];
    role = name.includes('sapphire') ? 'accent_sapphire' : 'shell_black';
  } else if (name.startsWith('v5_left_') || name.startsWith('v5_right_')) {
    chapterGroup = 'legs';
    const sgn = name.includes('left') ? 1 : -1;
    const dz = name.includes('foot') || name.includes('ankle') ? -46 : name.includes('shin') ? -32 : name.includes('thigh') || name.includes('knee') ? -18 : -8;
    explodeVec = [0, sgn * 28, dz];
    if (name.includes('tpu')) role = 'tpu_sole';
    else if (name.includes('brass')) role = 'brass';
    else if (name.includes('trim')) role = 'silver_lens';
    else role = 'shell_black';
  }
  return { role, chapterGroup, explodeVec };
}

function buildFallbackManifestFromCad(cad) {
  const printed_parts = (cad.parts || []).map((p) => {
    const cls = classifyPrintedPart(p.name, p.material);
    return {
      name: p.name,
      stl_url: `/stl_print_mm/${p.name}.stl`,
      origin_mm: p.local_origin_world_mm,
      parent: p.parent_body,
      role: cls.role,
      rgba: p.rgba,
      bbox_mm: p.bbox_mm,
      mass_g: p.est_mass_g_each,
      material: p.material,
      explode_vec_mm: cls.explodeVec,
      chapter_group: cls.chapterGroup,
      stl_is_local: true,
    };
  });
  return { printed_parts, bought_parts: [], bom_items: [], steps: FALLBACK_STEPS };
}

// ==========================================================================
// THREE.JS INTERACTIVE 3D HARDWARE ENGINE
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
    this.controls.enableZoom = false; // Keep vertical page scrolling silky smooth!
    this.controls.enablePan = false;
    this.controls.minPolarAngle = 0.25;
    this.controls.maxPolarAngle = Math.PI * 0.62;
    this.controls.target.set(0, 0.84, 0);

    this.controls.addEventListener('start', () => {
      state.userOrbited = true;
      const btn = document.getElementById('btnResetCamera');
      if (btn) btn.hidden = false;
    });

    // Studio Dieter Rams Warm Daylight Lighting Rig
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

    // Subtle floor contact shadow catcher at Y = 0
    const shadowPlane = new THREE.Mesh(
      new THREE.PlaneGeometry(14, 14),
      new THREE.ShadowMaterial({ opacity: 0.14, color: '#2b2822' })
    );
    shadowPlane.rotation.x = -Math.PI / 2;
    shadowPlane.position.y = -0.002;
    shadowPlane.receiveShadow = true;
    this.scene.add(shadowPlane);

    // CAD Root: Pure right-handed basis rotation mapping CAD Z-up (x,y,z) -> Three Y-up (y,z,x)
    // Det = +1 (NO mirroring, exact outward normals!)
    this.cadRoot = new THREE.Group();
    const basisMat = new THREE.Matrix4().makeBasis(
      new THREE.Vector3(0, 0, 1), // CAD +X -> Three +Z (front)
      new THREE.Vector3(1, 0, 0), // CAD +Y -> Three +X (robot left = viewer right)
      new THREE.Vector3(0, 1, 0)  // CAD +Z -> Three +Y (up)
    );
    this.cadRoot.quaternion.setFromRotationMatrix(basisMat);
    this.cadRoot.scale.setScalar(SCALE_MM_TO_THREE);
    this.scene.add(this.cadRoot);

    // Kinematic pivot groups inside CAD mm space (for pointer tracking, click-magpie & wing animation!)
    this.neckYawPivot = new THREE.Group();
    this.neckYawPivot.position.set(-4.0, 0.0, 161.5);
    this.cadRoot.add(this.neckYawPivot);

    this.headRollPivot = new THREE.Group();
    this.headRollPivot.position.set(0.0, 0.0, 209.8 - 161.5);
    this.neckYawPivot.add(this.headRollPivot);

    this.wingLeftPivot = new THREE.Group();
    this.wingLeftPivot.position.set(-0.2, 43.2, 142.0);
    this.cadRoot.add(this.wingLeftPivot);

    this.wingRightPivot = new THREE.Group();
    this.wingRightPivot.position.set(-0.2, -43.2, 142.0);
    this.cadRoot.add(this.wingRightPivot);

    this.tailPivot = new THREE.Group();
    this.tailPivot.position.set(-35.8, 0.0, 126.5);
    this.cadRoot.add(this.tailPivot);

    // Part registries
    this.entries = []; // { name, group, mesh, edgeLine, material, basePos, explodeVec, chapterGroup, role, isBought, isProp, parentPivot }
    this.entryByName = new Map();
    this.irisBladesMesh = null;
    this.dashedGuides = {};

    // Reusable palette materials
    this.paletteMats = this.createPaletteMaterials(COLORWAYS[0]);
    this.buildProjectionGuides();

    // Smooth camera interpolation targets
    this.targetCamPos = new THREE.Vector3(0.85, 1.38, 8.20);
    this.targetLookAt = new THREE.Vector3(0.0, 0.84, 0.0);
    this.targetFov = 32;
    this.curWingPitch = 2.30; // Master Photo swept-back pose
    this.curHeadYaw = 0;
    this.curHeadRoll = 0;
    this.curHeadPitch = 0;
    this.curTailPitch = 0;

    // Click-the-magpie raycasting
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

    // Also update any cloned per-mesh material that tracks a colorway role
    for (const entry of this.entries) {
      if (entry.isBought || !entry.material) continue;
      const roleKey = entry.name.startsWith('v5_head_') && entry.role === 'shell_black' ? 'head_black' : entry.role;
      const ref = this.paletteMats[roleKey];
      if (ref) entry.material.color.copy(ref.color);
    }
  }

  buildProjectionGuides() {
    const makeDashMat = () =>
      new THREE.LineDashedMaterial({
        color: '#234b9e',
        dashSize: 3.2,
        gapSize: 2.2,
        transparent: true,
        opacity: 0.78,
      });

    const addBoxGuide = (group, cx, cy, cz, sx, sy, sz, liftVec) => {
      // Dashed home seat rectangle + 4 projection rays to lifted position
      const hx = sx * 0.5, hy = sy * 0.5, hz = sz * 0.5;
      const corners = [
        [cx - hx, cy - hy, cz - hz],
        [cx + hx, cy - hy, cz - hz],
        [cx + hx, cy + hy, cz - hz],
        [cx - hx, cy + hy, cz - hz],
        [cx - hx, cy - hy, cz + hz],
        [cx + hx, cy - hy, cz + hz],
        [cx + hx, cy + hy, cz + hz],
        [cx - hx, cy + hy, cz + hz],
      ];
      const edges = [
        [0, 1], [1, 2], [2, 3], [3, 0],
        [4, 5], [5, 6], [6, 7], [7, 4],
        [0, 4], [1, 5], [2, 6], [3, 7],
      ];
      const pts = [];
      for (const [a, b] of edges) {
        pts.push(new THREE.Vector3(...corners[a]), new THREE.Vector3(...corners[b]));
      }
      // 4 projection lines from home corners to lifted corners
      const rayIndices = liftVec[2] > 0 ? [4, 5, 6, 7] : liftVec[2] < 0 ? [0, 1, 2, 3] : [1, 2, 5, 6];
      for (const idx of rayIndices) {
        const c = corners[idx];
        pts.push(
          new THREE.Vector3(c[0], c[1], c[2]),
          new THREE.Vector3(c[0] + liftVec[0], c[1] + liftVec[1], c[2] + liftVec[2])
        );
      }
      const geom = new THREE.BufferGeometry().setFromPoints(pts);
      const lines = new THREE.LineSegments(geom, makeDashMat());
      lines.computeLineDistances();
      group.add(lines);
    };

    // Guide 1: Chapter 3 Compute Tray lift (+56 mm Z upward out of Leica head!)
    const gCompute = new THREE.Group();
    addBoxGuide(gCompute, -23.6, 0, 219.0, 11.5, 65.0, 30.0, [0, 0, 56]);
    gCompute.visible = false;
    this.cadRoot.add(gCompute);
    this.dashedGuides.compute_tray = gCompute;

    // Guide 2: Chapter 6 Underside Battery Drop (-58 mm Z downward between legs!)
    const gBatt = new THREE.Group();
    addBoxGuide(gBatt, 2.5, 0, 113.0, 55.0, 15.5, 30.0, [0, 0, -58]);
    gBatt.visible = false;
    this.cadRoot.add(gBatt);
    this.dashedGuides.battery_drop = gBatt;

    // Guide 3: Chapter 7 Power & 4 Mbps Bus Stack (+46 mm X forward + Hub +36 mm Z)
    const gPower = new THREE.Group();
    addBoxGuide(gPower, 43.3, 0, 133.5, 11.5, 22.0, 42.0, [48, 0, 0]);
    addBoxGuide(gPower, 26.2, 0, 157.5, 10.0, 38.0, 18.0, [44, 0, 36]);
    addBoxGuide(gPower, 4.0, 0, 138.2, 48.0, 14.6, 18.0, [48, 0, 14]);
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
      // Gold 2×20 GPIO pin array along top edge + silver Broadcom SoC + Qwiic SHIM
      addBox(2.2, 51.0, 5.2, -sx * 0.5 - 0.8, 0, sz * 0.5 - 3.6, '#1a1b1d', 0.55, 0.05);
      for (let i = 0; i < 20; i++) {
        const py = -24.1 + i * 2.54;
        addBox(5.2, 0.7, 0.7, -sx * 0.5 - 2.6, py, sz * 0.5 - 2.4, '#d9b14a', 0.25, 0.88);
        addBox(5.2, 0.7, 0.7, -sx * 0.5 - 2.6, py, sz * 0.5 - 4.9, '#d9b14a', 0.25, 0.88);
      }
      // Broadcom RP3A0-AU chip
      addBox(1.6, 13.5, 13.5, sx * 0.5 + 0.4, -2, -1, '#b8bcc2', 0.25, 0.82);
      // Qwiic SHIM blue strip on pins 1..6
      addBox(1.8, 12.0, 8.0, -sx * 0.5 - 1.5, 20.0, sz * 0.5 - 3.5, '#1e52a8', 0.45, 0.12);
      // CSI latch on right edge
      addBox(3.0, 1.8, 17.0, 0, -sy * 0.5 - 0.5, 0, '#e8e4d8', 0.5, 0.05);
    } else if (name === 'battery_2s_850mah') {
      // Bright yellow XT30 plug at front-bottom + white balance plug
      addBox(9.5, 5.2, 10.2, sx * 0.5 + 4.2, 0, -sz * 0.5 + 6.5, '#e5b726', 0.42, 0.08);
      addBox(5.5, 4.5, 8.0, sx * 0.5 + 2.5, 0, sz * 0.5 - 6.0, '#eceae2', 0.5, 0.05);
      // Battery top stripe label
      addBox(sx * 0.7, sy + 0.4, 8.0, 0, 0, 2, '#234b9e', 0.55, 0.05);
    } else if (name === 'ubec_5v0_8a') {
      // Aluminum cooling ribs + 5.0V red jumper cap
      for (let i = -2; i <= 2; i++) {
        addBox(1.2, sy * 0.84, 3.2, sx * 0.5 + 0.4, 0, i * 6.5, '#3b3e45', 0.35, 0.65);
      }
      addBox(3.5, 5.0, 4.2, 0, sy * 0.5 + 1.4, -8, '#d43a2f', 0.4, 0.1); // 5.0V Jumper!
    } else if (name === 'x330_6port_hub') {
      // 6 ivory JST X330 sockets along front face
      for (let i = 0; i < 6; i++) {
        const py = -14.2 + i * 5.65;
        addBox(3.6, 4.4, 8.5, sx * 0.5 + 1.4, py, 0, '#efece2', 0.45, 0.05);
      }
      addBox(3.0, 6.0, 5.0, 0, 0, sz * 0.5 + 1.2, '#c83e31', 0.4, 0.1); // 5V PWR IN header
    } else if (name === 'u2d2_usb_ttl') {
      // Silver Micro-USB port + white 3-pin TTL socket
      addBox(4.0, 7.6, 3.6, sx * 0.5 + 1.0, 0, 0, '#c4c7cc', 0.25, 0.85);
      addBox(4.0, 7.2, 6.2, -sx * 0.5 - 1.0, 0, 0, '#f0ede4', 0.45, 0.05);
    } else if (name === 'bno085_qwiic_imu') {
      // QFN chip + twin ivory STEMMA QT sockets
      addBox(6.0, 6.0, 1.4, 0, 0, sz * 0.5 + 0.6, '#141517', 0.4, 0.2);
      addBox(4.2, 5.8, 3.0, -sx * 0.5 + 2.4, 0, sz * 0.5 + 1.0, '#f0ede4', 0.45, 0.05);
      addBox(4.2, 5.8, 3.0, sx * 0.5 - 2.4, 0, sz * 0.5 + 1.0, '#f0ede4', 0.45, 0.05);
    } else if (name === 'vl53l8cx_8x8_tof') {
      // Dark optical 8×8 dToF window facing +X
      addBox(1.4, 5.4, 7.2, sx * 0.5 + 0.5, 0, 1.5, '#0b0e16', 0.12, 0.35);
      addBox(2.4, 5.8, 4.2, -sx * 0.5 - 0.8, 0, -6.5, '#f0ede4', 0.45, 0.05);
    } else if (name === 'pn532_nfc') {
      // Gold loop antenna trace + mini white 2ch DIP switch
      addBox(sx * 0.82, sy * 0.82, 0.6, 0, 0, sz * 0.5 + 0.3, '#c99f3c', 0.3, 0.8);
      addBox(sx * 0.68, sy * 0.68, 0.7, 0, 0, sz * 0.5 + 0.32, '#8b2424', 0.5, 0.1);
      addBox(5.5, 7.0, 2.2, -7, 8, sz * 0.5 + 0.9, '#ebe8df', 0.45, 0.05);
    } else if (name === 'sk16_metal_iris') {
      // Circular metal iris ring facing +X
      const ring = new THREE.Mesh(
        new THREE.TorusGeometry(10.5, 2.4, 12, 32),
        new THREE.MeshStandardMaterial({ color: '#2b303a', roughness: 0.32, metalness: 0.78 })
      );
      ring.rotation.y = Math.PI / 2;
      group.add(ring);
    } else if (name.endsWith('_xl330')) {
      // Subtle metallic horn disc on coaxial face
      const horn = new THREE.Mesh(
        new THREE.CylinderGeometry(7.2, 7.2, 1.4, 24),
        new THREE.MeshStandardMaterial({ color: '#393d45', roughness: 0.42, metalness: 0.45 })
      );
      if (sy === 26.0) {
        horn.position.set(0, sy * 0.5 + 0.4, 0);
      } else if (sx === 26.0) {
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
    if (name === 'pi_zero_2wh_sbc' || name === 'x330_6port_hub' || name === 'pi_cam3_af') return '#1f673d';
    if (name === 'pn532_nfc') return '#942828';
    if (name === 'vl53l8cx_8x8_tof') return '#1e4a6d';
    if (name === 'bno085_qwiic_imu') return '#1e2026';
    if (name === 'battery_2s_850mah') return '#2c3240';
    if (name === 'ubec_5v0_8a') return '#22252b';
    if (name === 'u2d2_usb_ttl') return '#2b2e35';
    if (name === 'sk16_metal_iris') return '#363c48';
    if (name === 'usb_speaker_mic') return '#2e3138';
    if (name === 'iris_micro_servo') return '#234b9e';
    if (category === 'servo') return '#181a1f';
    return '#3a3d45';
  }

  getParentPivot(chapterGroup, name) {
    if (chapterGroup === 'head_shell' || chapterGroup === 'head_lid' || chapterGroup === 'head_optics') {
      return { pivot: this.headRollPivot, offset: [-4.0, 0.0, 209.8] };
    }
    if (name === 'v5_neck_pitch_clevis' || name === 'v5_neck_roll_bridge' || name === 'neck_pitch_xl330') {
      return { pivot: this.neckYawPivot, offset: [-4.0, 0.0, 161.5] };
    }
    if (chapterGroup === 'wings' || name.includes('wing_left_hug') || name.includes('wing_right_hug')) {
      if (name.includes('left')) return { pivot: this.wingLeftPivot, offset: [-0.2, 43.2, 142.0] };
      if (name.includes('right')) return { pivot: this.wingRightPivot, offset: [-0.2, -43.2, 142.0] };
    }
    if (chapterGroup === 'tail') {
      return { pivot: this.tailPivot, offset: [-35.8, 0.0, 126.5] };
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
        pillText.textContent = `88 / 88 B-Rep STL 로드 완료`;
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
            const isProp = !isBought && (item.chapter_group === 'props' || item.name.startsWith('v5_prop_'));
            let chapterGroup = item.chapter_group;
            let role = item.role;
            let explodeVec = item.explode_vec_mm;

            if (!isBought && (!chapterGroup || !role || !explodeVec)) {
              const cls = classifyPrintedPart(item.name, item.material);
              chapterGroup = chapterGroup || cls.chapterGroup;
              role = role || cls.role;
              explodeVec = explodeVec || cls.explodeVec;
            }
            if (isBought) {
              if (!chapterGroup) {
                if (item.parent === 'head') chapterGroup = 'head_optics';
                else if (item.parent === 'torso') chapterGroup = 'torso_rack';
                else if (item.parent && item.parent.includes('wing')) chapterGroup = 'wings';
                else if (item.parent && item.parent.includes('neck')) chapterGroup = 'neck';
                else chapterGroup = 'legs';
              }
              if (!explodeVec) {
                explodeVec = item.parent === 'head' ? [0, 0, 92] : item.parent === 'torso' ? [26, 0, 14] : [0, 0, -18];
              }
            }

            let mat;
            if (isBought) {
              mat = new THREE.MeshStandardMaterial({
                color: this.getBoughtColor(item.name, item.category),
                roughness: item.category === 'optics' ? 0.28 : 0.48,
                metalness: item.category === 'optics' ? 0.65 : 0.16,
              });
            } else {
              const roleKey = item.name.startsWith('v5_head_') && role === 'shell_black' ? 'head_black' : role;
              const baseMat = this.paletteMats[roleKey] || this.paletteMats.shell_black;
              mat = baseMat.clone();
            }

            const mesh = new THREE.Mesh(geometry, mat);
            mesh.castShadow = !isProp;
            mesh.receiveShadow = true;

            const group = new THREE.Group();
            group.add(mesh);

            // Optional crisp wireframe edge overlay for ghost/X-ray shell states
            let edgeLine = null;
            if (
              !isBought &&
              ['head_shell', 'head_lid', 'torso_upper', 'torso_lower', 'torso_door'].includes(chapterGroup)
            ) {
              const edgeGeom = new THREE.EdgesGeometry(geometry, 28);
              const edgeMat = new THREE.LineBasicMaterial({
                color: '#1f232c',
                transparent: true,
                opacity: 0.0,
              });
              edgeLine = new THREE.LineSegments(edgeGeom, edgeMat);
              edgeLine.visible = false;
              group.add(edgeLine);
            }

            if (isBought) {
              this.decorateBoughtModule(item.name, group, item.size_mm);
            }

            // World origin in CAD mm: stl_is_local === false means vertices already in world space!
            const rawOrigin = isBought
              ? item.center_mm || [0, 0, 0]
              : item.stl_is_local === false
                ? [0, 0, 0]
                : item.origin_mm || item.local_origin_world_mm || [0, 0, 0];

            const { pivot, offset } = this.getParentPivot(chapterGroup, item.name);
            const localBase = new THREE.Vector3(
              rawOrigin[0] - offset[0],
              rawOrigin[1] - offset[1],
              rawOrigin[2] - offset[2]
            );
            group.position.copy(localBase);
            if (isProp) group.visible = state.showProps;

            pivot.add(group);

            if (item.name === 'v5_head_iris_blades' || item.name === 'v5_head_lens_glass') {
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
              explodeVec: new THREE.Vector3(...(explodeVec || [0, 0, 0])),
              chapterGroup,
              role: role || 'bought',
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
            console.warn('[atlas_v5] STL load skipped:', url, err);
            updateProgress();
            resolve();
          }
        );
      });

    // Concurrency-throttled queue: load core robot parts first, props last so hero appears immediately!
    const coreQueue = [
      ...bought.map((it) => ({ it, isBought: true })),
      ...printed.filter((p) => !p.name.startsWith('v5_prop_')).map((it) => ({ it, isBought: false })),
      ...printed.filter((p) => p.name.startsWith('v5_prop_')).map((it) => ({ it, isBought: false })),
    ];

    const workers = 6;
    let cursor = 0;
    const runWorker = async () => {
      while (cursor < coreQueue.length) {
        const job = coreQueue[cursor++];
        await loadOne(job.it, job.isBought);
      }
    };
    await Promise.all(Array.from({ length: workers }, runWorker));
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
      state.clickAnimT = 1.0; // Trigger cute 22° curious head tilt + wing wave + SK16 iris blink!
      const hint = document.getElementById('topMicroHint');
      if (hint) {
        hint.textContent = 'KKACHI GREETED YOU · 22° TILT + IRIS BLINK';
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
    // Chapter 2: Leica Head opens cleanly front & back
    if (ch.subExplode && ch.subExplode.head_open) {
      if (entry.name === 'v5_head_rear_lid') out.x -= 36;
      else if (entry.name === 'pi_zero_2wh_sbc') out.x -= 24;
      else if (entry.name === 'v5_head_faceplate' || entry.name === 'v5_head_power_led') out.x += 18;
      else if (
        entry.name === 'v5_head_lens_barrel' ||
        entry.name === 'v5_head_lens_inner_hood' ||
        entry.name === 'v5_head_iris_blades' ||
        entry.name === 'v5_head_lens_glass' ||
        entry.name === 'v5_head_lens_glint'
      ) out.x += 34;
      else if (entry.name === 'sk16_metal_iris') out.x += 18;
      else if (entry.name === 'v5_head_aux_bezel' || entry.name === 'v5_head_aux_glass') out.x += 22;
      else if (entry.name === 'pn532_nfc') out.z += 12;
      else if (entry.name === 'v5_head_front_shell') out.z += 4;
    }
    // Chapter 3: Compute Tray lifts straight UP out of ghosted Leica head
    if (ch.liftPreset === 'compute_tray') {
      if (entry.name === 'pi_zero_2wh_sbc') out.z += 56;
      if (entry.name === 'v5_head_rear_lid') out.x -= 24;
    }
    // Chapter 6: Underside 2S LiPo + 2-screw door drop straight DOWN between legs
    if (ch.liftPreset === 'battery_drop') {
      if (entry.name === 'battery_2s_850mah') out.z -= 58;
      if (entry.name === 'v5_torso_battery_door') out.z -= 62;
    }
    // Chapter 7: UBEC + X330 6-Port Hub + U2D2 pull forward/up on dashed guides
    if (ch.liftPreset === 'power_stack') {
      if (entry.name === 'ubec_5v0_8a') out.x += 48;
      if (entry.name === 'x330_6port_hub') { out.x += 44; out.z += 36; }
      if (entry.name === 'u2d2_usb_ttl') { out.x += 48; out.z += 14; }
    }
    return out;
  }

  update(dt, nowSec) {
    const ch = CHAPTERS[state.activeChapter] || CHAPTERS[0];

    // Smooth camera glide unless user manually dragged OrbitControls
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

    // Alive magpie personality: subtle Hero pointer head tracking + click greeting!
    let targetYaw = 0;
    let targetRoll = 0;
    let targetPitch = 0;
    let targetTail = 0;
    let targetWing = ch.wingPose === 'hug' ? 0.35 + Math.sin(nowSec * 1.6) * 0.14 : 2.30;

    if (state.activeChapter === 0 || state.activeChapter === 11) {
      targetYaw = -state.pointerNDC.x * 0.28;
      targetPitch = -state.pointerNDC.y * 0.12;
      targetRoll = state.pointerNDC.x * 0.08 + Math.sin(nowSec * 1.1) * 0.025;
      targetTail = Math.sin(nowSec * 1.8) * 0.05;
    } else if (state.activeChapter === 4) {
      // Chapter 4: live gentle 4-axis head sweep preview!
      targetYaw = Math.sin(nowSec * 0.9) * 0.32;
      targetRoll = Math.sin(nowSec * 1.35) * 0.28;
      targetPitch = Math.cos(nowSec * 0.7) * 0.12;
    } else if (state.activeChapter === 8) {
      targetTail = Math.sin(nowSec * 2.6) * 0.22;
    }

    // Click-the-Magpie curious 22° tilt + cheerful wing wave + SK16 iris blink!
    if (state.clickAnimT > 0) {
      state.clickAnimT = Math.max(0, state.clickAnimT - dt * 0.62);
      const p = 1 - state.clickAnimT;
      const env = Math.sin(p * Math.PI);
      targetRoll += 0.384 * env; // +22.0° curious head roll!
      targetYaw += 0.16 * env;
      targetWing = THREE.MathUtils.lerp(targetWing, 1.35 + Math.sin(p * Math.PI * 4) * 0.35, env);
      targetTail += Math.sin(p * Math.PI * 6) * 0.24 * env;

      // SK16 iris quick blink around p=0.25..0.55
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

    // Disable joint rotation when exploded or lifted so dashed projection lines align 100.0%!
    const freezeJoints = ch.explode > 0.05 || Boolean(ch.liftPreset) || (ch.subExplode && ch.subExplode.head_open);
    this.neckYawPivot.rotation.z = freezeJoints ? 0 : this.curHeadYaw;
    this.headRollPivot.rotation.x = freezeJoints ? 0 : this.curHeadRoll;
    this.headRollPivot.rotation.y = freezeJoints ? 0 : this.curHeadPitch;
    this.wingLeftPivot.rotation.y = freezeJoints ? 2.30 : this.curWingPitch;
    this.wingRightPivot.rotation.y = freezeJoints ? 2.30 : this.curWingPitch;
    this.tailPivot.rotation.y = freezeJoints ? 0 : this.curTailPitch;

    // Toggle 3D dashed projection boxes per chapter
    for (const [key, g] of Object.entries(this.dashedGuides)) {
      g.visible = ch.liftPreset === key;
    }

    // Smoothly interpolate every part's explosion offset & ghost X-ray opacity
    const posK = 1 - Math.exp(-6.5 * dt);
    const ghostSet = new Set(ch.ghostGroups || []);
    const invWingQuat = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), -2.30);
    for (const entry of this.entries) {
      if (entry.isProp) continue;
      const delta = this.getSubExplodeOffset(entry, ch);
      if (
        (entry.group.parent === this.wingLeftPivot || entry.group.parent === this.wingRightPivot) &&
        delta.lengthSq() > 0.001
      ) {
        delta.applyQuaternion(invWingQuat);
      }
      const targetPos = entry.basePos.clone().add(delta);
      entry.group.position.lerp(targetPos, posK);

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
    const w = window.innerWidth;
    const h = window.innerHeight;
    return {
      x: (v.x * 0.5 + 0.5) * w,
      y: (-v.y * 0.5 + 0.5) * h,
      visible: v.z < 1.0,
    };
  }

  renderSvgCallouts(ch) {
    const svg = document.getElementById('calloutOverlay');
    if (!svg) return;
    const list = ch.callouts || [];
    if (!list.length || window.innerWidth < 720) {
      if (svg.childNodes.length) svg.innerHTML = '';
      return;
    }

    const w = window.innerWidth;
    const h = window.innerHeight;
    const leftItems = [];
    const rightItems = [];

    for (const c of list) {
      let pt;
      if (c.trackPart && this.entryByName.has(c.trackPart)) {
        const entry = this.entryByName.get(c.trackPart);
        const box = new THREE.Box3().setFromObject(entry.mesh);
        const center = new THREE.Vector3();
        box.getCenter(center);
        center.project(this.camera);
        pt = {
          x: (center.x * 0.5 + 0.5) * w,
          y: (-center.y * 0.5 + 0.5) * h,
          visible: center.z < 1.0,
        };
      } else {
        pt = this.cadMmToScreen(c.pos[0], c.pos[1], c.pos[2]);
      }
      if (!pt.visible) continue;
      const item = { ...c, ax: pt.x, ay: pt.y, ly: pt.y };
      if (c.side === 'left') leftItems.push(item);
      else rightItems.push(item);
    }

    // Collision-free vertical label separation (min 50px gap, stays clear of top nav & bottom-left HUD!)
    const relax = (arr, minY, maxY) => {
      arr.sort((a, b) => a.ay - b.ay);
      const minGap = 52;
      for (let i = 0; i < arr.length; i++) {
        arr[i].ly = Math.max(minY, Math.min(maxY, arr[i].ay));
        if (i > 0 && arr[i].ly - arr[i - 1].ly < minGap) {
          arr[i].ly = arr[i - 1].ly + minGap;
        }
      }
      // Pull back upward if bottom overflowed
      for (let i = arr.length - 1; i >= 0; i--) {
        if (arr[i].ly > maxY) arr[i].ly = maxY;
        if (i < arr.length - 1 && arr[i + 1].ly - arr[i].ly < minGap) {
          arr[i].ly = arr[i + 1].ly - minGap;
        }
      }
    };

    const hudEl = document.getElementById('chapterHud');
    const hudTop =
      hudEl && hudEl.classList.contains('is-visible')
        ? hudEl.getBoundingClientRect().top
        : h;
    const leftMaxY = Math.max(180, Math.min(h - 380, hudTop - 42));
    relax(leftItems, 92, leftMaxY); // Strictly above bottom-left Chapter HUD!
    relax(rightItems, 92, h - 92);

    const leftShelfX = Math.max(220, w * 0.25);
    const rightShelfX = Math.min(w - 285, Math.max(w * 0.72, w - 340));

    const measureStr = (str, pxAscii, pxCjk) => {
      let px = 0;
      for (const ch of String(str || '')) {
        px += ch.charCodeAt(0) > 255 ? pxCjk : pxAscii;
      }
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
        const bgY = it.ly - 16;
        markup += `
          <g class="callout-node">
            <path d="${pathD}" class="callout-line-halo" />
            <path d="${pathD}" class="callout-line" />
            <circle cx="${it.ax.toFixed(1)}" cy="${it.ay.toFixed(1)}" r="3.4" class="callout-dot-outer" />
            <circle cx="${it.ax.toFixed(1)}" cy="${it.ay.toFixed(1)}" r="1.4" class="callout-dot-inner" />
            <rect x="${bgX.toFixed(1)}" y="${bgY.toFixed(1)}" width="${tw.toFixed(1)}" height="34" rx="2" class="callout-bg" />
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
    const w = window.innerWidth;
    const h = window.innerHeight;
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  }
}

// ==========================================================================
// UTILITY HELPERS
// ==========================================================================
function escapeHtml(str) {
  return String(str ?? '')
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;');
}

function renderInlineCode(str) {
  return escapeHtml(str).replace(/`([^`]+)`/g, '<code>$1</code>');
}

function stripBackticks(str) {
  return String(str ?? '').replace(/`/g, '');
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
    if (!btn) return;
    jumpToChapter(Number(btn.dataset.railCh));
  });
}

function jumpToChapter(chId) {
  const el = document.getElementById(`chapter-${chId}`);
  if (!el) return;
  state.userOrbited = false;
  const resetBtn = document.getElementById('btnResetCamera');
  if (resetBtn) resetBtn.hidden = true;
  el.scrollIntoView({ behavior: 'smooth', block: 'start' });
}

function renderChapterHud(ch) {
  const hud = document.getElementById('chapterHud');
  if (!hud) return;
  if (ch.id === 0) {
    hud.classList.remove('is-visible');
    return;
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
  hud.classList.add('is-visible');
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

    // Fade Hero wordmark & colorway bar cleanly over first 55% of hero scroll
    const heroFade = Math.max(0, 1 - scrollY / (vh * 0.52));
    if (wordmark) {
      wordmark.style.opacity = String((0.42 * heroFade).toFixed(3));
      wordmark.style.transform = `translateY(${(-scrollY * 0.14).toFixed(1)}px)`;
    }
    if (heroOverlay) {
      heroOverlay.style.opacity = String(heroFade.toFixed(3));
      heroOverlay.style.pointerEvents = heroFade > 0.15 ? 'auto' : 'none';
    }

    // Top nav glass & chapter rail visibility when entering Act 2
    const act1Rect = act1.getBoundingClientRect();
    if (topNav) topNav.classList.toggle('is-scrolled', act1Rect.bottom < vh * 0.9);
    if (rail) rail.classList.toggle('is-hidden', act1Rect.bottom < vh * 0.45);

    // Find active chapter whose midpoint is closest to viewport center
    const centerY = vh * 0.48;
    let bestIdx = 0;
    let bestDist = Infinity;
    for (let i = 0; i < steps.length; i++) {
      const r = steps[i].getBoundingClientRect();
      const mid = (r.top + r.bottom) * 0.5;
      const dist = Math.abs(mid - centerY);
      if (dist < bestDist) {
        bestDist = dist;
        bestIdx = i;
      }
    }

    if (bestIdx !== state.activeChapter) {
      state.activeChapter = bestIdx;
      state.userOrbited = false;
      const resetBtn = document.getElementById('btnResetCamera');
      if (resetBtn) resetBtn.hidden = true;

      const ch = CHAPTERS[bestIdx];
      renderChapterHud(ch);
      viewer.applyChapterState(ch);

      document.querySelectorAll('.rail-btn').forEach((b) => {
        b.classList.toggle('is-active', Number(b.dataset.railCh) === bestIdx);
      });
    }
  };

  window.addEventListener('scroll', onScroll, { passive: true });
  onScroll();
}

// ==========================================================================
// ACT 2 — TAB 1: FILTERABLE 26-ITEM ZERO-SOLDER BOM TABLE
// ==========================================================================
function getBomCautionBadges(item) {
  const id = item.item_id || '';
  const badges = [];
  if (id === 'CMP-01') badges.push({ text: '필수: Pi Zero 2 WH (40핀 헤더 장착형 · W 금지)', critical: true });
  if (id === 'PWR-01') badges.push({ text: '필수: 노란 XT30 암 · 55×30×15.5mm 이내 (XT60 금지)', critical: true });
  if (id === 'PWR-03') badges.push({ text: '필수: 5.0V 점퍼 고정 확인 (6.0V 금지)', critical: true });
  if (id === 'OPT-02') badges.push({ text: '필수: Pi Zero용 22→15p 15cm FPC 포함', critical: true });
  if (id === 'ACT-01') badges.push({ text: '확인: M288-T (M077-T 아님) · 국내 로보티즈몰 추천', critical: false });
  if (id === 'SEN-03') badges.push({ text: '설정: 보드 DIP 스위치 I2C (CH1=ON, CH2=OFF)', critical: false });
  if (id === 'BUS-03') badges.push({ text: '주의: 안쪽 USB 데이터 포트 연결 (PWR IN 아님)', critical: false });
  return badges;
}

function renderBomTable() {
  const tbody = document.getElementById('bomTableBody');
  const totalEl = document.getElementById('bomTotalKrw');
  const countEl = document.getElementById('bomVisibleCount');
  if (!tbody) return;

  const q = state.bomQuery.trim().toLowerCase();
  const filtered = state.bomItems.filter((it) => {
    const catOk = state.bomCategory === 'all' || it.category === state.bomCategory;
    if (!catOk) return false;
    if (!q) return true;
    const hay = `${it.item_id} ${it.part_name} ${it.exact_model_or_spec} ${it.aliexpress_exact_search_keyword} ${it.category}`.toLowerCase();
    return hay.includes(q);
  });

  const sumKrw = filtered.reduce((acc, it) => acc + (Number(it.subtotal_krw) || 0), 0);
  if (totalEl) totalEl.textContent = formatKrw(sumKrw);
  if (countEl) countEl.textContent = `${filtered.length} / ${state.bomItems.length}개 품목 · 로봇 실장 595.8 g`;

  if (!filtered.length) {
    tbody.innerHTML = `<tr><td colspan="6" style="text-align:center; padding:32px; color:var(--muted);">검색 조건에 맞는 부품이 없습니다.</td></tr>`;
    return;
  }

  tbody.innerHTML = filtered
    .map((it) => {
      const badges = getBomCautionBadges(it)
        .map((b) => `<span class="warn-badge ${b.critical ? 'is-critical' : ''}">⚠ ${escapeHtml(b.text)}</span>`)
        .join('');
      const qtyOn = it.qty_on_robot ?? '-';
      const qtySp = it.qty_with_spares ?? '-';
      const qtyLabel = String(qtyOn) === String(qtySp) ? `${qtyOn}` : `${qtyOn} <span style="color:var(--muted)">(${qtySp})</span>`;
      const unitMass = Number(it.unit_mass_g) || 0;
      const massTotal = (unitMass * (Number(qtyOn) || 0)).toFixed(1);

      return `
        <tr>
          <td>
            <span class="bom-id-code">${escapeHtml(it.item_id)}</span>
            <span class="bom-cat-tag">${escapeHtml(it.category)}</span>
          </td>
          <td>
            <div class="bom-name">${escapeHtml(it.part_name)}</div>
            <div class="bom-spec">${escapeHtml(it.exact_model_or_spec)}</div>
            ${badges ? `<div class="bom-badges">${badges}</div>` : ''}
          </td>
          <td class="num">${qtyLabel}</td>
          <td class="num">${massTotal} g</td>
          <td class="num"><strong>${formatKrw(it.subtotal_krw)}</strong></td>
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
// ACT 2 — TAB 2: TRUE-TO-SCALE 10 VECTOR SVG MODULES ATLAS
// ==========================================================================
function buildModuleSvg(mod) {
  const S = SCALE_MODULES_PX_PER_MM;
  const W = mod.w * S;
  const H = mod.h * S;
  const pad = 2;

  let inner = '';
  const cornerHoles = (w, h, inset = 3.2, r = 1.45) => {
    const pts = [[inset, inset], [w - inset, inset], [inset, h - inset], [w - inset, h - inset]];
    return pts
      .map(
        ([x, y]) =>
          `<circle cx="${x * S}" cy="${y * S}" r="${(r + 0.7) * S}" fill="#c9a554"/>
           <circle cx="${x * S}" cy="${y * S}" r="${r * S}" fill="#f6f5f0"/>`
      )
      .join('');
  };

  switch (mod.kind) {
    case 'pi_zero': {
      // Matte PCB green + 2×20 gold header + Broadcom SoC + MicroSD + 2× Micro-USB + CSI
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
        <rect x="${5.5 * S}" y="${1.1 * S}" width="${10.5 * S}" height="${6.8 * S}" fill="rgba(35,75,158,0.88)" stroke="#d9b355" stroke-width="0.8"/>
        <text x="${10.8 * S}" y="${5.6 * S}" font-family="IBM Plex Mono" font-size="7" fill="#fff" text-anchor="middle">QWIIC</text>
        <rect x="${23 * S}" y="${10 * S}" width="${13.5 * S}" height="${13.5 * S}" rx="2" fill="#b7bbc0" stroke="#7d8187" stroke-width="0.8"/>
        <text x="${29.75 * S}" y="${17.4 * S}" font-family="IBM Plex Mono" font-size="7" fill="#2c2e33" text-anchor="middle">RP3A0</text>
        <rect x="${0}" y="${9 * S}" width="${10 * S}" height="${12 * S}" fill="#aeb3ba" stroke="#6f747b" stroke-width="0.8"/>
        <rect x="${58 * S}" y="${7 * S}" width="${7 * S}" height="${16 * S}" fill="#ede9dd" stroke="#7d7a72" stroke-width="0.8"/>
        <rect x="${38.5 * S}" y="${25.5 * S}" width="${7.5 * S}" height="${4.5 * S}" fill="#c6cacf" stroke="#6f747b" stroke-width="0.7"/>
        <rect x="${50.5 * S}" y="${25.5 * S}" width="${7.5 * S}" height="${4.5 * S}" fill="#c6cacf" stroke="#6f747b" stroke-width="0.7"/>
        <text x="${42.2 * S}" y="${24.5 * S}" font-family="IBM Plex Mono" font-size="6.5" fill="#d4e8db" text-anchor="middle">USB</text>
        <text x="${54.2 * S}" y="${24.5 * S}" font-family="IBM Plex Mono" font-size="6.5" fill="#d4e8db" text-anchor="middle">PWR</text>
        ${cornerHoles(65, 30, 3.5, 1.35)}
      `;
      break;
    }
    case 'lipo': {
      inner = `
        <rect x="0" y="0" width="${W}" height="${H}" rx="${2.4 * S}" fill="#2b303a" stroke="#181b21" stroke-width="1"/>
        <rect x="${4 * S}" y="${4 * S}" width="${W - 8 * S}" height="${H - 8 * S}" rx="2" fill="#234b9e" opacity="0.9"/>
        <text x="${W * 0.45}" y="${H * 0.46}" font-family="IBM Plex Mono" font-size="9.5" font-weight="600" fill="#f6f5f0" text-anchor="middle">2S 7.4V 850mAh</text>
        <text x="${W * 0.45}" y="${H * 0.68}" font-family="IBM Plex Mono" font-size="7.5" fill="#c7d8fa" text-anchor="middle">35C–45C · XT30-F</text>
        <rect x="${W - 9 * S}" y="${5 * S}" width="${9 * S}" height="${9 * S}" rx="1.5" fill="#e6b822" stroke="#99770e" stroke-width="0.9"/>
        <text x="${W - 4.5 * S}" y="${10.3 * S}" font-family="IBM Plex Mono" font-size="6.5" font-weight="600" fill="#181817" text-anchor="middle">XT30</text>
        <rect x="${W - 7 * S}" y="${17 * S}" width="${7 * S}" height="${7.5 * S}" rx="1" fill="#f0ede4" stroke="#8a867c" stroke-width="0.8"/>
      `;
      break;
    }
    case 'u2d2': {
      inner = `
        <rect x="0" y="0" width="${W}" height="${H}" rx="${2 * S}" fill="#272a30" stroke="#141518" stroke-width="1"/>
        <rect x="${0}" y="${5 * S}" width="${6 * S}" height="${8 * S}" fill="#bfc3c9" stroke="#6c7078" stroke-width="0.8"/>
        <rect x="${W - 9 * S}" y="${3.2 * S}" width="${8 * S}" height="${11.6 * S}" rx="1.5" fill="#f0ede4" stroke="#6f6c64" stroke-width="0.8"/>
        <circle cx="${W - 5 * S}" cy="${6.4 * S}" r="2" fill="#181817"/>
        <circle cx="${W - 5 * S}" cy="${9.0 * S}" r="2" fill="#181817"/>
        <circle cx="${W - 5 * S}" cy="${11.6 * S}" r="2" fill="#181817"/>
        <text x="${W * 0.44}" y="${H * 0.48}" font-family="IBM Plex Mono" font-size="9" font-weight="600" fill="#eceae2" text-anchor="middle">U2D2</text>
        <text x="${W * 0.44}" y="${H * 0.72}" font-family="IBM Plex Mono" font-size="6.8" fill="#9ea3ad" text-anchor="middle">4 Mbps TTL</text>
      `;
      break;
    }
    case 'ubec': {
      let fins = '';
      for (let i = 0; i < 6; i++) {
        fins += `<line x1="${(5 + i * 5.2) * S}" y1="${2.5 * S}" x2="${(5 + i * 5.2) * S}" y2="${19.5 * S}" stroke="#444852" stroke-width="2"/>`;
      }
      inner = `
        <rect x="0" y="0" width="${W}" height="${H}" rx="${2 * S}" fill="#23252b" stroke="#141518" stroke-width="1"/>
        ${fins}
        <rect x="${12 * S}" y="${5.2 * S}" width="${20 * S}" height="${11.6 * S}" rx="1.5" fill="#16181c" stroke="#535760" stroke-width="0.7"/>
        <text x="${22 * S}" y="${10.5 * S}" font-family="IBM Plex Mono" font-size="7.8" font-weight="600" fill="#f6f5f0" text-anchor="middle">UBEC 8A</text>
        <text x="${22 * S}" y="${14.5 * S}" font-family="IBM Plex Mono" font-size="6.5" fill="#a9c4ff" text-anchor="middle">5.0V FIX</text>
        <rect x="${34.5 * S}" y="${7 * S}" width="${4.5 * S}" height="${8 * S}" rx="1" fill="#c83e31"/>
      `;
      break;
    }
    case 'hub': {
      let ports = '';
      for (let i = 0; i < 6; i++) {
        const px = (3.4 + i * 5.4) * S;
        ports += `<rect x="${px}" y="${3 * S}" width="${4.3 * S}" height="${7.5 * S}" rx="1" fill="#f2efe6" stroke="#6c6960" stroke-width="0.7"/>`;
        ports += `<text x="${px + 2.15 * S}" y="${14.8 * S}" font-family="IBM Plex Mono" font-size="6.5" fill="#d9efe2" text-anchor="middle">P${i + 1}</text>`;
      }
      inner = `
        <rect x="0" y="0" width="${W}" height="${H}" rx="${1.8 * S}" fill="#1e613c" stroke="#15452a" stroke-width="1"/>
        ${ports}
        <rect x="${30 * S}" y="${12.2 * S}" width="${6 * S}" height="${4.2 * S}" rx="1" fill="#c83e31"/>
      `;
      break;
    }
    case 'pn532': {
      inner = `
        <rect x="0" y="0" width="${W}" height="${H}" rx="${1.8 * S}" fill="#932828" stroke="#691b1b" stroke-width="1"/>
        <rect x="${3 * S}" y="${3 * S}" width="${W - 6 * S}" height="${H - 6 * S}" rx="2" fill="none" stroke="#d9b252" stroke-width="1.6"/>
        <rect x="${5.5 * S}" y="${5.5 * S}" width="${W - 11 * S}" height="${H - 11 * S}" rx="1.5" fill="none" stroke="#d9b252" stroke-width="1.2"/>
        <rect x="${14.5 * S}" y="${10.5 * S}" width="${9 * S}" height="${9 * S}" rx="1" fill="#18191c"/>
        <rect x="${8 * S}" y="${22.5 * S}" width="${6.5 * S}" height="${4.5 * S}" fill="#f0ede4" stroke="#6e6b62" stroke-width="0.6"/>
        <text x="${19 * S}" y="${26 * S}" font-family="IBM Plex Mono" font-size="6.5" fill="#f7dede">I2C 1/0</text>
        ${cornerHoles(38, 30, 2.6, 1.0)}
      `;
      break;
    }
    case 'audio': {
      inner = `
        <rect x="0" y="0" width="${W}" height="${H}" rx="${2.2 * S}" fill="#2b2e35" stroke="#18191d" stroke-width="1"/>
        <circle cx="${10 * S}" cy="${10 * S}" r="${6.8 * S}" fill="#181a1f" stroke="#535761" stroke-width="1"/>
        <circle cx="${10 * S}" cy="${10 * S}" r="${3.4 * S}" fill="#2a2d34"/>
        <circle cx="${22 * S}" cy="${7 * S}" r="${2.6 * S}" fill="#16181c" stroke="#7d828c" stroke-width="0.8"/>
        <text x="${22 * S}" y="${15.5 * S}" font-family="IBM Plex Mono" font-size="6.5" fill="#b7bcc6" text-anchor="middle">UAC</text>
      `;
      break;
    }
    case 'iris_cam': {
      const cx = W * 0.5, cy = H * 0.5;
      let blades = '';
      for (let i = 0; i < 10; i++) {
        const a = (i * 36 * Math.PI) / 180;
        const x1 = cx + Math.cos(a) * 11 * S;
        const y1 = cy + Math.sin(a) * 11 * S;
        const x2 = cx + Math.cos(a + 0.95) * 4.8 * S;
        const y2 = cy + Math.sin(a + 0.95) * 4.8 * S;
        blades += `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="#4e5563" stroke-width="1.2"/>`;
      }
      inner = `
        <rect x="${0.5 * S}" y="${1 * S}" width="${25 * S}" height="${24 * S}" rx="${1.8 * S}" fill="#1e613c" stroke="#144429" stroke-width="1"/>
        <circle cx="${cx}" cy="${cy}" r="${12.8 * S}" fill="#272c35" stroke="#15181e" stroke-width="1.2"/>
        <circle cx="${cx}" cy="${cy}" r="${10.5 * S}" fill="#161920"/>
        ${blades}
        <circle cx="${cx}" cy="${cy}" r="${4.6 * S}" fill="#080a0f" stroke="#3c4352" stroke-width="0.9"/>
        <circle cx="${cx - 1.6 * S}" cy="${cy - 1.6 * S}" r="${1.1 * S}" fill="#9ab8e8" opacity="0.8"/>
        <rect x="${W - 1.5 * S}" y="${cy - 1.5 * S}" width="${2.5 * S}" height="${3 * S}" rx="1" fill="#c9a554"/>
      `;
      break;
    }
    case 'bno085': {
      inner = `
        <rect x="0" y="0" width="${W}" height="${H}" rx="${2 * S}" fill="#1e2026" stroke="#111216" stroke-width="1"/>
        <rect x="${9.5 * S}" y="${8 * S}" width="${6.6 * S}" height="${6.6 * S}" rx="0.8" fill="#101114" stroke="#595d68" stroke-width="0.8"/>
        <rect x="${1.2 * S}" y="${8.4 * S}" width="${4.2 * S}" height="${5.8 * S}" rx="0.8" fill="#f0ede4"/>
        <rect x="${W - 5.4 * S}" y="${8.4 * S}" width="${4.2 * S}" height="${5.8 * S}" rx="0.8" fill="#f0ede4"/>
        <text x="${W * 0.5}" y="${19.6 * S}" font-family="IBM Plex Mono" font-size="6.5" fill="#d9b252" text-anchor="middle">BNO085</text>
        ${cornerHoles(25.6, 22.7, 2.4, 1.0)}
      `;
      break;
    }
    case 'tof': {
      inner = `
        <rect x="0" y="0" width="${W}" height="${H}" rx="${1.5 * S}" fill="#1d496c" stroke="#13334d" stroke-width="1"/>
        <rect x="${9 * S}" y="${3.2 * S}" width="${7.2 * S}" height="${7.2 * S}" rx="0.8" fill="#0d1018" stroke="#85a6c7" stroke-width="0.8"/>
        <rect x="${1.2 * S}" y="${3.8 * S}" width="${4.2 * S}" height="${5.8 * S}" rx="0.8" fill="#f0ede4"/>
        <text x="${19.2 * S}" y="${8.2 * S}" font-family="IBM Plex Mono" font-size="6" fill="#d4e6f5" text-anchor="middle">8×8</text>
      `;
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
        <dt>무납땜 플러그</dt><dd>${escapeHtml(mod.plug)}</dd>
      </dl>`;
  };

  grid.addEventListener('click', (e) => {
    const card = e.target.closest('.board-card');
    if (card) showBoardDetail(card.dataset.boardId);
  });

  showBoardDetail('pi_zero_2wh');
}

// ==========================================================================
// ACT 2 — TAB 3: PROPORTIONAL-LENGTH HARNESS SVG & 12:1 CONNECTORS
// ==========================================================================
function renderHarnessDiagram() {
  const container = document.getElementById('harnessContainer');
  const tooltip = document.getElementById('harnessTooltip');
  if (!container) return;

  const pxPerMm = 0.96; // Exact 100 mm = 96 px!
  const busX = 408;
  const rowH = 44;
  const groupGap = 38;
  const topPad = 24;

  // Calculate total SVG height cleanly
  let y = topPad;
  const layout = [];
  for (const grp of HARNESS_GROUPS) {
    const startY = y;
    const rowsPos = [];
    for (const r of grp.rows) {
      rowsPos.push({ ...r, y: y + 18 });
      y += rowH;
    }
    const endY = y - 10;
    layout.push({ ...grp, startY, endY, rows: rowsPos });
    y += groupGap;
  }
  const totalH = y + 26;
  const totalW = 1040;

  let svg = `<svg viewBox="0 0 ${totalW} ${totalH}" xmlns="http://www.w3.org/2000/svg" role="img" aria-label="KKACHI-Droid v5.1 실척 31가닥 배선 하네스 다이어그램">`;

  for (const grp of layout) {
    // Group header right above the vertical bus bar
    svg += `
      <text x="${busX}" y="${grp.startY - 6}" font-family="IBM Plex Mono" font-size="10.5" font-weight="600" letter-spacing="0.09em" fill="#141413">${escapeHtml(grp.group)}</text>
      <text x="${busX + 180}" y="${grp.startY - 6}" font-family="IBM Plex Mono" font-size="9.5" letter-spacing="0.06em" fill="#6e6c66">${escapeHtml(grp.sub)}</text>
      <line x1="${busX}" y1="${grp.startY + 4}" x2="${busX}" y2="${grp.endY}" stroke="#141413" stroke-width="2.4" />
    `;

    for (const r of grp.rows) {
      // Left-column descriptive label & sub-route
      svg += `
        <text x="8" y="${r.y + 1}" font-family="IBM Plex Mono" font-size="10.5" font-weight="600" letter-spacing="0.06em" fill="#141413">${escapeHtml(r.label)}</text>
        <text x="8" y="${r.y + 15}" font-family="IBM Plex Mono" font-size="9" letter-spacing="0.03em" fill="#6e6c66">${escapeHtml(r.detail)}</text>
        <text x="${busX - 12}" y="${r.y + 1}" font-family="IBM Plex Mono" font-size="10" font-weight="600" fill="#141413" text-anchor="end">${escapeHtml(r.port)}</text>
        <text x="${busX - 12}" y="${r.y + 13}" font-family="IBM Plex Mono" font-size="8.5" fill="#6e6c66" text-anchor="end">${escapeHtml(r.conn)}</text>
      `;

      // Draw proportional-length segments along the row!
      let cx = busX + 2;
      const numLines = Math.min(r.conductors, 6);
      const lineSpacing = numLines >= 6 ? 1.8 : 2.3;
      const halfSpan = ((numLines - 1) * lineSpacing) / 2;

      for (const seg of r.segments) {
        const segW = Math.max(36, seg.len * pxPerMm);
        const badgeW = seg.badge.length <= 2 ? 24 : Math.max(34, seg.badge.length * 7.2 + 10);
        const x1 = cx;
        const x2 = cx + segW;

        let wires = '';
        for (let l = 0; l < numLines; l++) {
          const ly = r.y - halfSpan + l * lineSpacing;
          wires += `<line x1="${x1.toFixed(1)}" y1="${ly.toFixed(1)}" x2="${x2.toFixed(1)}" y2="${ly.toFixed(1)}" class="seg-wire" stroke="#353430" stroke-width="0.95" />`;
        }

        const badgeFill =
          seg.badgeType === 'sensor' ? '#234b9e' : seg.badgeType === 'power' ? '#8c3b20' : seg.badgeType === 'hub' ? '#2c3038' : '#141413';

        const dataAttr = `data-tt-title="${escapeHtml(r.label + ' · ' + seg.len + ' mm')}" data-tt-sku="${escapeHtml(seg.sku)}" data-tt-sig="${escapeHtml(seg.signals)}" data-tt-cond="${r.conductors} pins"`;

        svg += `
          <g class="harness-seg-hit" ${dataAttr}>
            <rect x="${x1.toFixed(1)}" y="${(r.y - 12).toFixed(1)}" width="${(segW + badgeW + 4).toFixed(1)}" height="28" fill="transparent" />
            ${wires}
            <text x="${((x1 + x2) * 0.5).toFixed(1)}" y="${(r.y + halfSpan + 12).toFixed(1)}" class="seg-len" font-family="IBM Plex Mono" font-size="9" fill="#6e6c66" text-anchor="middle">${seg.len}</text>
            <rect x="${(x2 + 2).toFixed(1)}" y="${(r.y - 8.5).toFixed(1)}" width="${badgeW}" height="17" rx="2" fill="${badgeFill}" />
            <text x="${(x2 + 2 + badgeW * 0.5).toFixed(1)}" y="${(r.y + 3.5).toFixed(1)}" font-family="IBM Plex Mono" font-size="9.5" font-weight="600" fill="#f6f5f0" text-anchor="middle">${escapeHtml(seg.badge)}</text>
          </g>
        `;
        cx = x2 + badgeW + 5;
      }
    }
  }

  // Right-side Engineering Safety & Honesty Note (placed cleanly beside short Power rows — zero overlap!)
  const noteX = 646;
  const noteY = layout[0].startY + 4;
  svg += `
    <g transform="translate(${noteX}, ${noteY})">
      <rect x="0" y="0" width="386" height="142" fill="#fbfaf7" stroke="#cbc6bb" stroke-width="1" />
      <text x="16" y="22" font-family="IBM Plex Mono" font-size="10" font-weight="600" letter-spacing="0.09em" fill="#234b9e">ENGINEERING SAFETY &amp; HONESTY NOTE</text>
      <foreignObject x="16" y="29" width="354" height="108">
        <div xmlns="http://www.w3.org/1999/xhtml" style="font-family: Pretendard, sans-serif; font-size: 11px; line-height: 1.52; color: #3a3935; word-break: keep-all;">
          <p style="margin:0 0 5px;"><strong>5.0V 고정 안전 마진:</strong> 18개 XL330-M288-T는 정격 5.0V(최대 6.0V)에서 0.42 N·m를 출력합니다. Hobbywing 8A UBEC의 <strong>5.0V 고정 점퍼</strong>로 멀티미터 없이 과전압을 차단하며, <code>--check-wiring</code>이 4.6~5.5V를 자동 검사합니다.</p>
          <p style="margin:0;"><strong>전류 여유 &amp; 공차 메모:</strong> 보행 ~2.4A 대비 UBEC 8A(피크 15A) 여유. 프린터 수축률에 따라 배선 채널(5.5×4.0mm)과 너트 포켓은 첫 출력 시 피팅 확인을 권장합니다.</p>
        </div>
      </foreignObject>
    </g>
  `;

  // Bottom-right exact 100 MM Physical Scale Bar (100 mm = 96 px!)
  const barY = totalH - 12;
  const barX2 = totalW - 10;
  const barX1 = barX2 - 100 * pxPerMm;
  svg += `
    <text x="${barX1 - 12}" y="${barY}" font-family="IBM Plex Mono" font-size="10" letter-spacing="0.08em" fill="#6e6c66" text-anchor="end">IN MM, AS BOUGHT   100 MM</text>
    <path d="M ${barX1} ${barY - 6} L ${barX1} ${barY} L ${barX2} ${barY} L ${barX2} ${barY - 6}" fill="none" stroke="#141413" stroke-width="1.2" />
  `;

  svg += `</svg>`;
  container.innerHTML = svg;

  // Interactive hover tooltips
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
      <div class="tt-meta">SKU: ${escapeHtml(hit.dataset.ttSku)}</div>
    `;
    const tx = Math.min(window.innerWidth - 330, e.clientX + 14);
    const ty = Math.max(14, e.clientY - 76);
    tooltip.style.left = `${tx}px`;
    tooltip.style.top = `${ty}px`;
  });
  container.addEventListener('mouseleave', () => {
    if (tooltip) tooltip.hidden = true;
  });
}

function buildConnectorFaceSvg(kind) {
  // Exact 12:1 scaled front-face engineering vectors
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
  if (kind === 'x330') {
    return `
      <svg width="132" height="64" viewBox="0 0 132 64" aria-hidden="true">
        <text x="28" y="13" font-family="IBM Plex Mono" font-size="9.5" fill="#6e6c66" text-anchor="middle">1</text>
        <text x="64" y="13" font-family="IBM Plex Mono" font-size="9.5" fill="#6e6c66" text-anchor="middle">2</text>
        <text x="100" y="13" font-family="IBM Plex Mono" font-size="9.5" fill="#6e6c66" text-anchor="middle">3</text>
        <rect x="8" y="20" width="112" height="38" rx="2" fill="#fbfaf7" stroke="#141413" stroke-width="1.4"/>
        <rect x="40" y="17" width="48" height="4" fill="#141413"/>
        <rect x="21" y="32" width="14" height="14" fill="#141413"/>
        <rect x="57" y="32" width="14" height="14" fill="#141413"/>
        <rect x="93" y="32" width="14" height="14" fill="#141413"/>
      </svg>`;
  }
  if (kind === 'qwiic') {
    const colors = ['#1c1c1b', '#c83e31', '#2359b8', '#d9a726'];
    const rects = colors
      .map(
        (c, i) => `
          <text x="${22 + i * 16}" y="13" font-family="IBM Plex Mono" font-size="9.5" fill="#6e6c66" text-anchor="middle">${i + 1}</text>
          <rect x="${17.5 + i * 16}" y="33" width="9" height="9" fill="${c}" stroke="#141413" stroke-width="0.8"/>`
      )
      .join('');
    return `
      <svg width="96" height="62" viewBox="0 0 96 62" aria-hidden="true">
        <rect x="8" y="22" width="76" height="30" rx="1.5" fill="#fbfaf7" stroke="#141413" stroke-width="1.3"/>
        <rect x="26" y="20" width="40" height="3.5" fill="#141413"/>
        ${rects}
      </svg>`;
  }
  if (kind === 'dupont') {
    const p3 = ['#df7822', '#c83e31', '#6a4329'];
    const p2 = ['#248a49', '#1c1c1b'];
    return `
      <svg width="152" height="62" viewBox="0 0 152 62" aria-hidden="true">
        <text x="41" y="13" font-family="IBM Plex Mono" font-size="8.5" fill="#6e6c66" text-anchor="middle">IRIS 3P</text>
        <rect x="8" y="20" width="66" height="28" fill="#1b1c1e" stroke="#141413" stroke-width="1.2"/>
        ${p3.map((c, i) => `<rect x="${15 + i * 20}" y="27" width="12" height="14" fill="${c}" stroke="#fbfaf7" stroke-width="0.9"/>`).join('')}
        <text x="115" y="13" font-family="IBM Plex Mono" font-size="8.5" fill="#6e6c66" text-anchor="middle">LED 2P</text>
        <rect x="92" y="20" width="46" height="28" fill="#1b1c1e" stroke="#141413" stroke-width="1.2"/>
        ${p2.map((c, i) => `<rect x="${99 + i * 20}" y="27" width="12" height="14" fill="${c}" stroke="#fbfaf7" stroke-width="0.9"/>`).join('')}
      </svg>`;
  }
  // CSI FFC 22-way (0.5mm pitch)
  let tracks = '';
  for (let i = 0; i < 22; i++) {
    tracks += `<rect x="${8 + i * 6}" y="30" width="3.6" height="12" fill="#c99c34"/>`;
  }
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
          <div class="conn-title">
            ${escapeHtml(c.title)}
            <span class="conn-pitch">${escapeHtml(c.pitch)}</span>
          </div>
          <div class="conn-face-box">${buildConnectorFaceSvg(c.kind)}</div>
          <ul class="conn-pin-list">
            ${c.pins
              .map(
                (p) => `
                <li>
                  <span class="pin-idx">${escapeHtml(p.n)}</span>
                  <span>${escapeHtml(p.sig)}</span>
                  <span class="wire-swatch-wrap"><span class="wire-swatch" style="background:${p.color};"></span>${escapeHtml(p.cname)}</span>
                </li>`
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
        <span>RASPBERRY PI ZERO 2 WH · 40-PIN HEADER EXACT PIN ALLOCATION (ONLY 10 PINS USED)</span>
        <span>PIN 7–32 UNUSED · ZERO SOLDERING</span>
      </div>
      <div class="gpio-pins-grid">
        <div class="gpio-pin-chip"><strong>PIN 1 · 3 · 5 · 6</strong>Qwiic Pi SHIM<br/>3.3V · SDA1 · SCL1 · GND</div>
        <div class="gpio-pin-chip"><strong>PIN 4 · PIN 6</strong>UBEC 5.0V 출력 #2<br/>+5.0V (Red) · GND (Blk)</div>
        <div class="gpio-pin-chip"><strong>PIN 33 · PIN 2 · PIN 34</strong>GH-S37D 조리개 서보<br/>GPIO13 PWM · +5V · GND</div>
        <div class="gpio-pin-chip"><strong>PIN 37 · PIN 39</strong>3mm 에메랄드 LED<br/>GPIO26 (+) · GND (−)</div>
        <div class="gpio-pin-chip"><strong>CAMERA 22P + USB OTG</strong>Pi Cam 3 (150mm FFC)<br/>U2D2 + USB Audio</div>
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
          <img src="${escapeHtml(s.image_url || `/atlas_v5/assets/steps/step_${s.code}.png`)}" alt="Step ${escapeHtml(s.code)} — ${escapeHtml(s.title_ko)}" loading="lazy" />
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
  img.src = s.image_url || `/atlas_v5/assets/steps/step_${s.code}.png`;
  img.alt = `STEP ${s.code}: ${s.title_ko}`;

  document.getElementById('stepModalTitle').innerHTML = renderInlineCode(s.title_ko);
  document.getElementById('stepModalTitleEn').innerHTML = renderInlineCode(s.title_en || '');
  document.getElementById('stepModalInstKo').innerHTML = renderInlineCode(s.instruction_ko || '');
  document.getElementById('stepModalInstEn').innerHTML = renderInlineCode(s.instruction_en || '');

  const chips = [];
  if (Array.isArray(s.servo_ids) && s.servo_ids.length) {
    const idStr = s.servo_ids.length > 6 ? `ID ${s.servo_ids[0]}..${s.servo_ids[s.servo_ids.length - 1]}` : s.servo_ids.map((i) => `ID ${i}`).join(', ');
    chips.push(`<span class="spec-chip is-servo">SERVO: ${escapeHtml(idStr)}</span>`);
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

  // Lightbox for high-res knolling plates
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

  // Global keyboard shortcuts for modals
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

// ==========================================================================
// ACT 2 TAB SWITCHER & NAV LINKS
// ==========================================================================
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
  document.querySelectorAll('.dossier-tab').forEach((btn) => {
    btn.addEventListener('click', () => activateDossierTab(btn.dataset.tab));
  });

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

// ==========================================================================
// BOOTSTRAP
// ==========================================================================
async function main() {
  const canvas = document.getElementById('viewport3d');
  const viewer = new Atlas3DViewer(canvas);

  initColorways(viewer);
  initChapterRail();
  initNavigation();
  initScrollSync(viewer);

  // Pointer head-tracking on stage
  window.addEventListener(
    'pointermove',
    (e) => {
      state.pointerNDC.x = (e.clientX / window.innerWidth) * 2 - 1;
      state.pointerNDC.y = -(e.clientY / window.innerHeight) * 2 + 1;
    },
    { passive: true }
  );

  // Stage micro controls
  const btnProps = document.getElementById('btnToggleProps');
  btnProps?.addEventListener('click', () => {
    const next = !state.showProps;
    viewer.setPropsVisible(next);
    btnProps.classList.toggle('is-active', next);
    btnProps.textContent = next ? '소품 숨기기' : '소품 보기';
  });

  document.getElementById('btnResetCamera')?.addEventListener('click', () => {
    viewer.resetCameraToActiveChapter();
  });

  // Start render loop immediately so background/lighting feel responsive
  let lastTs = performance.now();
  const loop = (ts) => {
    const dt = Math.min(0.05, (ts - lastTs) / 1000);
    lastTs = ts;
    viewer.update(dt, ts / 1000);
    requestAnimationFrame(loop);
  };
  requestAnimationFrame(loop);

  // Load manifest + BOM + 30 steps + all 88 STLs
  await loadDataSources();
  initBomControls();
  renderBoardsAtlas();
  renderHarnessDiagram();
  renderConnectorsMatrix();
  initStepsAndModals();

  await viewer.loadAllMeshes(state.manifest);

  // Instant deep-link query support (?chapter=3, ?tab=cables, ?step=18, ?colorway=1)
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
