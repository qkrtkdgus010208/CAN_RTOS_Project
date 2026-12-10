# 개루프 vs 폐루프(PI) 비교 실험

> [`CAN_RTOS_Project`](../../README.md)의 구동 모터 기동 편차 트러블슈팅을 위해 **공급 전압(8 V / 9 V)**과 **기어박스 윤활(그리스 전 / 후)** 조건을 바꿔가며 **개루프(Duty 고정)**와 **폐루프 PI(목표 RPM 고정)**를 비교 측정한 원본 데이터와 그래프입니다.

## 1. 실험 배경 및 조건

- **문제 상황**: 개루프 주행에서 정지 마찰 편차로 인해 모터 상태가 좋으면 PWM 40%부터 구동되지만, 마찰이 크면 PWM 66~67%까지 안 돌다가 70% 부근에서 급출발하는 현상이 발생했습니다.
- **측정 방법**: 바퀴를 띄운 상태에서 `Jetson_Controller/drive_controller.py --profile step --profile-repeat 1` 실행 (4회 본 실험 모두 동일 펌웨어 기준, 한 번에 한 가지 조건만 변경)
- **시험 순서**: 각 모드(`OPEN` → `PI`)마다 악셀 **30% / 60% / 100%**를 6초씩 인가(목표 RPM: **192 / 270 / 376 RPM**), 단계 사이에 브레이크 30% 1.5초 + 정지 휴식 2.5초
- **정상 상태 산출 기준**: 각 단계 마지막 2초 구간의 평균값

| 측정 | 조건 | 원본 로그 (`data/`) |
|---|---|---|
| 1 | 8 V, 그리스 전 | [`drive_20261209_173445.csv`](data/drive_20261209_173445.csv) |
| 2 | 9 V, 그리스 전 | [`drive_20261209_173816.csv`](data/drive_20261209_173816.csv) |
| 3 | 8 V, 그리스 후 | [`drive_20261209_174425.csv`](data/drive_20261209_174425.csv) |
| 4 | 9 V, 그리스 후 | [`drive_20261209_174645.csv`](data/drive_20261209_174645.csv) |
| 참고 | 첫 개루프 수동 주행 (67% 미기동 → 70% 급출발) | [`drive_20261209_133518.csv`](data/drive_20261209_133518.csv) |
| 참고 | 개선 전 PI (목표 불일치, 출발 적분 누적으로 오버슈트 최대 95%) | [`drive_20261209_165137.csv`](data/drive_20261209_165137.csv) |

---

## 2. 핵심 결과 요약

<p align="center">
  <img src="figures/07_series_summary.png" alt="4가지 조건의 정상 상태 RPM 및 PWM 요약" width="96%" />
</p>

### 개루프 vs 폐루프(PI) 종합 비교

| 비교 항목 | 개루프 (Duty 고정) | 폐루프 PI (속도 고정) |
|---|---|---|
| **출발 신뢰성** | 악셀 30%·그리스 후 조건에서 4회 중 2회 출발 실패 | 모든 조건에서 **0.10 ~ 0.20 s** 내 출발 |
| **외란(전압·마찰) 대응** | 페달 30%에서 조건에 따라 **출발 실패 ~ 306 RPM** 변동 | 듀티를 **40 ~ 48%**로 자동 조절해 목표 RPM 유지(**191~192** / 270 / 376) |
| **그리스 윤활 영향 (9 V)** | 출발 저항 증가(30% 실패, 60% 출발 2.2 s 지연), 주행 중 +6~10% 빨라짐 | 속도와 출발 시간은 유지, 필요 듀티만 **2~3%p 감소** |
| **최고 속도** | 더 빠름 (악셀 100% 최대 **536 RPM**) | 목표 RPM 수준으로 제어·제한 (**383 ~ 395 RPM**) |
| **저속 안정성** | 듀티 고정으로 속도 변화가 비교적 일정 | 엔코더 분해능 한계(~1.4 RPM)와 PI 보정이 겹쳐 미세 흔들림 존재 |

### 한계
- 조건별 1회 측정이며 측정 순서가 고정되어 모터 온도 변화 영향이 일부 섞일 수 있습니다.
- 바퀴를 띄운 무부하 벤치 조건에서 측정했습니다.

---

## 3. 그래프 목록 (`figures/`)

| 파일 | 내용 |
|---|---|
| [`01_openloop_first_drive.png`](figures/01_openloop_first_drive.png) | 첫 개루프 주행: 듀티 67%까지 정지해 있다가 70% 부근에서 급출발 |
| [`02_pi_before_fix_8V.png`](figures/02_pi_before_fix_8V.png) | 개선 전 PI: 목표 불일치 및 정지 중 적분 누적으로 큰 오버슈트 발생 |
| [`03_open_vs_pi_8V_before_grease.png`](figures/03_open_vs_pi_8V_before_grease.png) | 측정 1 (8 V, 그리스 전) 개루프 vs PI 시간 응답 |
| [`04_open_vs_pi_9V_before_grease.png`](figures/04_open_vs_pi_9V_before_grease.png) | 측정 2 (9 V, 그리스 전) 개루프 vs PI 시간 응답 |
| [`05_open_vs_pi_8V_after_grease.png`](figures/05_open_vs_pi_8V_after_grease.png) | 측정 3 (8 V, 그리스 후) 개루프 vs PI 시간 응답 (개루프 30% 출발 실패) |
| [`06_open_vs_pi_9V_after_grease.png`](figures/06_open_vs_pi_9V_after_grease.png) | 측정 4 (9 V, 그리스 후) 개루프 vs PI 시간 응답 |
| [`07_series_summary.png`](figures/07_series_summary.png) | 4가지 조건의 정상 상태 RPM·PWM 막대 요약 |
| [`08_grease_effect_9V_open_loop.png`](figures/08_grease_effect_9V_open_loop.png) | 9 V 개루프 그리스 전/후 시간 응답 비교 |
| [`09_table_grease_9V_open_loop.png`](figures/09_table_grease_9V_open_loop.png) | 9 V 개루프 그리스 전/후 수치 비교 표 |
| [`10_table_grease_9V_PI.png`](figures/10_table_grease_9V_PI.png) | 9 V PI 그리스 전/후 수치 비교 표 |
| [`11_table_grease_8V_PI.png`](figures/11_table_grease_8V_PI.png) | 8 V PI 그리스 전/후 수치 비교 표 |

---

## 4. 그래프 재생성 방법

```bash
cd Jetson_Controller
python3 compare_profile.py ../docs/experiment/data/drive_20261209_173445.csv
python3 series_summary.py \
  "8V 전=../docs/experiment/data/drive_20261209_173445.csv" \
  "9V 전=../docs/experiment/data/drive_20261209_173816.csv" \
  "8V 후=../docs/experiment/data/drive_20261209_174425.csv" \
  "9V 후=../docs/experiment/data/drive_20261209_174645.csv"
```
