# 까치 v6.2 Lite 최종 검수용 정리 (2026-12-12)

v6.2는 "넘어져도 혼자 일어서는 까치"를 목표로 무게를 줄이고 다리를 접히게 다시 설계한 판입니다. 이 문서는 검수하는 사람(또는 AI)이 **무엇을 컴퓨터로 확인했고, 무엇은 실물로만 확인할 수 있는지** 나눠 적은 것입니다. 바뀐 내용 전체는 `CHANGELOG_v6.2_KO.md`, v6.1까지의 검수 기록은 `REVIEW_HANDOFF_v6.1_KO.md`에 있습니다.

- 저장소 브랜치: `claude/project-thread-phvxm8` (기준 브랜치 `claude/project-thread-ma7nse`)
- 폴더: `kkachi_droid/v6_lite/`
- 용어: "정책" = 학습된 동작 프로그램(ONNX 파일). "영점 오차" = 서보 혼을 끼울 때 생기는 각도 어긋남. "겹침 검사" = 실제 출력물·서보 모양을 3D로 겹쳐 보고 1mm³ 넘게 겹치면 부딪힘으로 보는 검사.

## 1. 다시 돌려 보는 방법

```bash
cd kkachi_droid/v6_lite
pip install -r requirements.txt
export MUJOCO_GL=egl
python build_cad_v6.py          # 설계 → STL/STEP/무게표 (약 8분)
python build_mjcf_v6.py         # 시뮬레이터용 로봇 파일
python train_and_pack_v6.py     # (선택) 8개 동작 모두 다시 학습 (수 시간)
python verify_v6_all.py         # 9개 시험 → verify_v6_report.json
python tools_v61/record_skill_poses.py   # 정책이 실제로 쓰는 자세 기록 (옆 구르기 포함)
python audit_cad_v6.py          # 설계 검사 6단계 → audit_cad_v6_report.json (약 15분)
python tools_v61/robustness_check.py 8 0 # 센서 잡음만
python tools_v61/robustness_check.py 8 1 # 센서 잡음 + 영점 오차 ±1°
python tools_v61/robustness_check.py 8 2 # 센서 잡음 + 영점 오차 ±2°
python deploy_v6_pca9685.py --self-test --loopback-test   # 구동 프로그램 자체 시험(하드웨어 없이)
```

## 2. 컴퓨터로 확인한 것

| 항목 | 결과 | 근거 파일 |
|---|---|---|
| 9개 동작 시험 | **모두 통과**. 걷기 14.7cm, 공 27.1cm, 스케이트 20.8cm, 안고 나르기·밀기 통과, **일어서기 앞·뒤·오른쪽·왼쪽 4방향 통과** | `verify_v6_report.json` |
| 설계 검사 6단계 | **모두 통과**(`ALL_6_GATES=True`). 시험 자세 322개(일어서기·옆 구르기 자세 포함)에서 부딪힘 0, 서보 14개 나사 구멍 모두 맞음 | `audit_cad_v6_report.json` |
| 일어서는 전 과정 겹침 검사 | 4방향 × 5V·6V, 옆 구르기 단계 포함 전 구간에서 부품 겹침 0 | `CHANGELOG_v6.2_KO.md` 4장 |
| 날개·머리 무작위 자세 | 자세 규칙을 거친 600개 자세에서 겹침 0 | 같은 문서 3장 |
| 관절 범위 여유 | 새 한계는 처음 닿는 각도보다 모두 약 2° 이상 안쪽 (예: 골반 0.53 ↔ 닿음 0.593, 무릎 −1.11 ↔ −1.152) | `safety_v61.py` 주석 |
| 구동 프로그램 자체 시험 | 재학습한 정책으로 통과(`self_test_ok`, `loopback_test_ok` 등 모두 true) | 명령 출력 |
| 무게 | 시뮬 로봇 530.6g, 설계 검사의 출력물+부품 합계 504.7g(전선·나사 일부 제외) | `audit_cad_v6_report.json`의 `mass_and_com`, `mjcf/kkachi_v6.xml` |

### 흔들림 시험 (각 8번, `tools_v61/robustness_report_zero*.json`)

| 조건 | 걷기 | 공 차기 | 스케이트 | 안고 나르기 | 일어서기 |
|---|---|---|---|---|---|
| 센서 잡음만 | 7/8 | 8/8 | 8/8 | 8/8 | 8/8 |
| 잡음 + 영점 오차 ±1° | 6/8 | 6/8 | **2/8** | 8/8 | 8/8 |
| 잡음 + 영점 오차 ±2° | 8/8 | 8/8 | **2/8** | 8/8 | 8/8 |

일어서기와 안고 나르기는 영점 오차에 강합니다. **스케이트는 영점 오차에 약하고**, 걷기·공 차기도 ±1°에서 가끔 실패합니다(±2°가 더 나은 것은 8번 시험의 우연 범위로 봅니다). 실물에서는 조립 직후 `--center-servos`로 가운데를 맞춘 뒤 `--set-trim CH US`로 채널마다 영점을 보정하는 단계를 반드시 거쳐야 합니다.

## 3. 아직 실물로만 확인할 수 있는 것

1. 접히는 다리를 손으로 끝까지 접었을 때 실제로 안 걸리는지(출력 오차·서보 혼 두께).
2. 엎드린 자세에서 날개를 −0.92까지 내려 버티는 힘이 충분한지. −0.8로 줄이면 시뮬에서 4방향 모두 실패하므로 여유가 작습니다.
3. 옆으로 넘어졌을 때 3개 고정 자세로 엎드리는 동작은 센서 없이 정해진 순서로만 움직입니다. 매트 위에서 먼저 확인하세요.
4. 시뮬의 허벅지·정강이 충돌 모양은 원통(지름 17mm)으로 실제(폭 42mm)보다 가늡니다. 부딪힘은 겹침 검사로 따로 확인했지만, 바닥에 닿는 느낌은 실물과 다를 수 있습니다.
5. Pololu 전원 장치 2개는 납땜이 필요합니다.
6. 배터리 450mAh라 사용 시간이 짧습니다.

## 4. 검수할 때 특히 봐 주면 좋은 곳

- `safety_v61.PosePairLimiterV62`: 날개와 머리·다리 사이 자세 규칙. 시뮬과 실물이 같은 코드를 씁니다.
- `standup_v62.py`: 옆으로 넘어졌을 때 방향 판단과 엎드리기 순서.
- `build_cad_v6.py`의 허벅지·정강이·골반 깎기(`swept_about_y`): 서보가 지나가는 길을 깎은 부분이 너무 얇아지지 않았는지.
