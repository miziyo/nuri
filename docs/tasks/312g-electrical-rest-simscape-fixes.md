# 312g: 나머지 전기 블록을 Simscape 기록에 맞추기

## 범위
정확도 점검 스레드가 PC Simscape 기록으로 찾은 차이 (docs/problems/173-pc-electrical-rest-comparison.md, ①~③ 묶음
1~23번) 가운데 래치·플립플롭 (11번 일부, 15번)을 뺀 것을 고친다. 312e처럼 Simscape 방식을 기본으로 하고, 예전 Nuri
방식은 키워드 선택지로 남긴다. 틀렸던 사례의 CSV를 함께 넣는다 (맞은 사례 CSV는 점검 스레드가 main에 넣는다).
기준해는 173-reference-changes.diff의 바꾼 줄을 그대로 반영했다.

## 고친 식과 선택지
| 번호 | 블록 | 기본 (Simscape) | 예전 방식 선택지 |
|---|---|---|---|
| 1 | Programmable Voltage Source | 경사 변동은 멈춘 뒤 마지막 값을 유지 | `ramp_hold=false` |
| 2 | Programmable Voltage Source | 고조파 각은 θ_F = 2π∫F만 (기본파 위상 변동을 따라가지 않음) | `harmonics_follow_phase=true` |
| 3 | Circuit Breaker | 문턱을 넘으면 무장하고 전류가 0을 지날 때 열림 (`EECircuitBreaker`) | `opening=:immediate` |
| 4 | Fuse | 녹는 에너지 E_b = k² I_r² t_b, |i| > I_r이면 dE/dt = i² | `melting=:excess` |
| 5 | SPDT Relay | 코일 전류의 부호를 그대로 문턱과 비교 | `signed_coil_current=false` |
| 6 | Potentiometer | R₁ = R_min + x (R − 2 R_min) | `additive_minimum=false` |
| 7 | Constant Current/Power Load | v < 0이면 역방향 차단 i = G_rev v (G_rev 1e-6 S) | `reverse_blocking=false` |
| 8 | Supercapacitor | 자가 방전 컨덕턴스는 직렬 열 전체 양단 (생성자가 N_s를 곱함) | `discharge_across_string=false` |
| 9 | Diffusion Resistor | θ = 1/V_corner | 없음 (예전 식은 오류) |
| 10 | Constant Current Load (Three-Phase) | 중성점 접지: i_k = G v_k | `neutral=:floating` |
| 11 | CMOS 논리 게이트 | 입력 V_IL·V_IH 사이 선형 출력 비율, OR·NOR는 합 여유 모드 | `input_model=:threshold` |
| 12 | Half-Bridge Driver | 켜짐 지연 = 전파 지연 + 불감 시간, 시작에 이미 켜는 조건이면 처음부터 켜짐 | `dead_time_after_delay=false` |
| 13 | Optocoupler | LED I-V 점은 단자 전압 (312e LED 고침을 그대로 씀) | LED 키워드 |
| 14 | Schmitt Trigger | 처음 출력을 유지하다 문턱을 지나야 바뀜 | `hold_initial_output=false` |
| 16 | Gyro (동특성) | 먼저 자르고 1차 지연 (상태는 출력 전압) | `limit_before_lag=false` |
| 17 | Incremental Shaft Encoder | 오프셋은 축의 처음 각, A·B·Z 모두 θ | `offset_is_initial_angle=false` |
| 18 | Inductive Rotor Position Sensor | 각도 출력 [0, 2π) | `positive_angle=false` |
| 19 | Heatsink | 1/G의 0.1 %는 C–질량, 99.9 %는 질량–공기, 상태는 질량 온도 | `split_resistance=false` |
| 20 | Solenoid | 상태 전류, 멈춤 안 (x < 0)에서 L, L'는 x = 0 값 | `frozen_stop_inductance=false` |
| 21 | Piezo Bender | 외팔보 상수 1.875 | `cantilever_constant=1.855` |
| 22 | Machine Mechanical Power | P < 0이면 토크 0 | `block_negative_power=false` |
| 23 | Wind Turbine (Mechanical) | T = P/√(ω² + ω_thr²) | `torque_smoothing=:ratio` |

## 고치지 못한 것
- 16번 Accelerometer: Simscape는 가속도를 먼저 자르고 지연한다. 회로망은 속도의 미분을 주지 않는다. 빠른 미분 필터 상태
  (`limit_before_lag=true`, ε = `differentiator_time_constant_s`)로 만들었지만 z의 허용 오차가 1/ε배로 커지고 자르기 경계
  사건이 흔들려 기준해 대비 1e-7 정도에 머물고 강성이다. 그래서 Accelerometer 기본은 예전 식 (`false`)이고 S3 기록
  (9.1e-2)은 넣지 않았다. 고치려면 공통 회로망이 across 변수의 시간 미분을 주어야 한다.
- 11번 D Latch·S-R Latch, 15번 D Flip-Flop 클록 문턱: 다음 묶음 (PC도 15번 규칙 미확정).

## 벤치마크 바뀜 (한계는 그대로)
- 논리 게이트 기준해는 DormandPrince 구간 풀이, OR 경계 시각은 격자 + 이분법.
- B2 사건 수 24 → 23 (위 구동기가 처음부터 켜짐), R3 사건 수 15 → 14 (축이 θ_off에서 시작).
- 냉각판 (312f) 벤치 주석의 관측값을 점검 스레드 값으로 고침.
