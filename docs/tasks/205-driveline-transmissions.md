# 205 Driveline 변속기 (Transmissions) 6종

## 블록

| Simscape Driveline 블록 | Nuri | 구성 |
|---|---|---|
| 10-Speed | `TenSpeedTransmission` | 유성 기어 4, 디스크 클러치·브레이크 6, 중간 축 관성 2 |
| 4-Speed CR-CR | `FourSpeedCRCRTransmission` | 유성 기어 2, 디스크 클러치·브레이크 5, 관성 4 |
| 4-Speed Ravigneaux | `FourSpeedRavigneauxTransmission` | Ravigneaux 기어 1, 디스크 클러치·브레이크 5, 관성 4 |
| 6-Speed Lepelletier | `SixSpeedLepelletierTransmission` | 해 고정 유성 기어 1, Ravigneaux 기어 1, 디스크 클러치·브레이크 5, 관성 6 |
| 7-Speed Lepelletier | `SevenSpeedLepelletierTransmission` | 유성 기어 1, Ravigneaux 기어 1, 디스크 클러치·브레이크 6, 관성 7 |
| 8-Speed | `EightSpeedTransmission` | 유성 기어 4, 하중 접촉 브레이크 2, 원뿔 클러치 3, 관성 2 |

뒤로 미룬 블록: 9-Speed (도그 클러치 2개. Dog Clutch의 `.ssc`가 보호되어 식을 확인하지 못했다).

## 식의 출처

PC MATLAB 스크립트 `lib_driveline_transmission_topology.m` (PR #19, #20)이 Simscape 라이브러리에서 뽑은
변속기 연결망, 하위 블록 매개변수, 마스크의 기어별 클러치 표 (local/ssc, 저장소에 넣지 않음).

- 클러치 표 행: 최고단, …, 1단, 후진, 중립. 기어 g를 [−1, 최고단]으로 자른 뒤 내림한다.
- 작동기: 클러치마다 1차 지연 y' = (c(g) − y)/τ, 하중 L = k_L y (Simulink Integrator + Gain 되먹임).
- 마찰 한계: s = (L − L_min) k_T. 디스크 k_T = r nS A, 하중 접촉 k_T = r, 원뿔 k_T = (d_o³ − d_i³)/(d_o² − d_i²)/(3 sin θ).
- 유성 기어는 기존 `PlanetaryGear`, `RavigneauxGear` (관성 끔, 손실 없음), 마찰 핵심은 기존 `FrictionClutch` 규칙.

## 인터페이스

- 바깥 포트 (B, F) = (입력 축, 출력 축).
- 회로망 입력: 클러치마다 기어 g 하나 (클러치 순서). 모두 같은 기어 신호를 연결한다.
  합성 부품이 신호 하나를 여러 하위 부품에 나눌 방법이 아직 없어서다.

## 시험 모델 (`benchmarks/lib_driveline/bench_transmissions.jl`)

입력 토크 1 N·m → 입력 관성 0.1 kg·m² → 변속기 → 출력 관성 1 kg·m², 두 축 감쇠 0.05 N·m·s/rad.
기어 g는 0.1 s에 0 (중립)에서 바뀐다. 20 s 끝의 ω_B/ω_F를 기준 기어비와 비교한다 (한계 1e-10).

## 기준해

마디 연결표로 Willis 식 ω_S − ω_C = −r (ω_R − ω_C) (Ravigneaux 작은 해는 +r_ss)와 잠긴 클러치의
ω_B = ω_F를 따로 세우고, 입력 ω = 1에서 출력 ω를 푼다. 10단 1~10단 기어비는 4.696 … 0.636이다
(Ford/GM 10R 변속기 공개 기어비와 같다).
