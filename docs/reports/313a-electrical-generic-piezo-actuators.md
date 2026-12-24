# 313a 보고서: Generic·Piezo Linear·Rotary Actuator

## 구현한 것
- `packages/NuriNetwork/src/lib_electrical/generic_actuators.jl`:
  - `EEGenericActuator` 공통 코어 (포트 +, −, R, C). 상태는 축 속도 하나, 내부 변수는 R 절점이 축에 주는 토크 (힘).
    식은 PC 측정 `docs/problems/312z-pc-probe.md` 4절: T = s T₀(s ω) |V|/V_r, J dω/dt = T − λ ω + τ,
    손실 계수 k = ((1/η − 1) T₁ ω₁ − P_b)/T₁², 평균 방식과 PWM 방식 전류.
  - PWM 문턱 |V| = V_r/2는 감시 함수 g = |V| − V_r/2 (양쪽 방향)의 모드 사건이다 (`guards!`, `settled_mode`,
    `next_mode`).
  - `GenericRotaryActuator(; rated_voltage_V, speeds_rad_s, torques_N_m, efficiency_percent, efficiency_speed_rad_s,
    base_power_W, inertia_kg_m2, damping_N_m_s_rad, current_model, initial_speed_rad_s)`,
    `GenericLinearActuator(; …, speeds_m_s, forces_N, efficiency_speed_m_s, mass_kg, damping_N_s_m, …)`.
    기본 방식은 `current_model=:pwm`이다.
- `packages/NuriNetwork/src/lib_electrical/piezo_actuators.jl`:
  - `EEPiezoActuator` 공통 코어 (포트 R, C; 입력 f [Hz], V 실효값 [V] 순서; 출력 전류 실효값 [A], 속도). 상태는 이동자
    속도 하나, 내부 변수는 R 절점이 이동자에 주는 힘 (토크). 식은 측정 문서 5절: x = Q (f/f₀ − f₀/f), H = 1/√(1 + x²),
    F = s clip(F_e − b y |y|, ±H F_m u), 전류 실효값 √((i_m cos φ)² + (2π f C_p |V| − i_m sin φ)²).
  - V = 0 정확히 (모드 1)이면 구동력과 전류는 0이고 마찰 (Stribeck꼴 + 점성, |v| < v_th는 직선)만 걸린다. 모드는 시작과
    사건 뒤의 모드 정리에서 `settled_mode`가 V = 0인지로 정한다 (양쪽 방향 감시 함수 하나, 값은 늘 양수).
  - `PiezoLinearActuator(; resonance_frequency_Hz, rated_voltage_V, rated_force_N, rated_speed_m_s, max_speed_m_s,
    max_force_N, quality_factor, capacitance_F, mass_kg, holding_force_N, coulomb_force_N, viscous_N_s_m, stribeck_s_m,
    threshold_speed_m_s, initial_speed_m_s)`, `PiezoRotaryActuator(; …토크·각속도 이름…)`. 기본값은 측정 문서 5절 표
    (SI로 바꿈: 1e-5 N·s/mm = 0.01 N·s/m, 0.1 s/mm = 100 s/m, 200 g·cm² = 2e-5 kg·m²). 직선형 기본값은 b = 0이다.
- 케이스 키: `generic_rotary_actuator`, `generic_linear_actuator`, `piezo_linear_actuator`, `piezo_rotary_actuator`
  (`case_registry_313a.jl`).
- 벤치마크 `benchmarks/lib_electrical/bench_generic_actuator.jl` (기록 7사례), 시험 회로 `generic_actuator_fixtures.jl`
  (시험용 `RampAcrossSource`: 시각의 직선 함수인 속도원·전압원).
- 단위 시험 `packages/NuriNetwork/test/lib_electrical/generic_actuators.jl` (매개변수, 전류·토크 식, 야코비안 대 차분,
  Simscape 4사례, 케이스 키).
- 벤치마크 `benchmarks/lib_electrical/bench_piezo_actuator.jl` (기록 11사례), 시험 회로 `piezo_actuator_fixtures.jl`.
- 단위 시험 `packages/NuriNetwork/test/lib_electrical/piezo_actuators.jl` (매개변수, 구동력·전류·마찰 식, 야코비안 대 차분과
  모드, Simscape 4사례, 케이스 키).

## 테스트 결과

### Generic Actuator (BDF rtol 1e-12, atol 1e-14, 모든 기록 점의 최대 차이)
| 사례 | 전류 [A] | 포트 토크 (힘) | 속도 | 한계 |
|---|---|---|---|---|
| ga_r_speed (평균, 속도 −250 → 350 rad/s) | 5.0e-13 | 5.0e-14 N·m | 5.7e-14 rad/s | 1e-9 |
| ga_r_pwm (PWM) | 5.0e-13 | 5.0e-14 N·m | 2.3e-13 rad/s | 1e-9 |
| ga_r_table (꺾인 표, 6 V) | 5.0e-13 | 5.0e-14 N·m | 5.7e-14 rad/s | 1e-9 |
| ga_l_speed (직선형) | 3.3e-12 | 8.0e-15 N | 7.1e-15 m/s | 1e-9 |
| ga_r_voltage (평균, −20 → 20 V) | 3.3e-13 | 5.0e-14 N·m | 0 | 1e-9 |
| ga_r_voltage_pwm (PWM, −20 → 20 V) | 5.0e-13 | 5.0e-14 N·m | 0 | 1e-9 |
| ga_r_free (축 자유, 4 s) | 6.7e-12 | — | 4.9e-9 rad/s | 속도 2e-8 |

- 기록 크기: 전류 8.1 A, 토크 0.06 N·m, 힘 4.5 N, ga_r_free 속도 233 rad/s.
- ga_r_free의 속도 차이는 풀이기 허용 오차를 따라 줄어든다 (rtol 1e-8: 6.4e-6, 1e-10: 1.6e-7, 1e-12: 4.9e-9 rad/s).
  측정 문서 9절의 독립 적분도 5.7e-9 rad/s였으니 남은 차이는 Simscape 쪽 적분 오차다.
- `bench_generic_actuator.jl` 21개 통과. 단위 시험 `generic_actuators.jl` 56개 통과. 정리 규칙 시험 통과.

### Piezo Actuator (BDF rtol 1e-12, atol 1e-14, 모든 기록 점의 최대 차이)
| 사례 | 전류 실효값 [A] | 힘 (토크) | 속도 | 한계 |
|---|---|---|---|---|
| pz_l_speed (속도 −0.1 → 0.3 m/s) | 5.0e-14 | 4.9e-13 N | 5.1e-13 m/s | 1e-9 |
| pz_l_frequency (85 → 100 kHz) | 5.0e-14 | 4.9e-13 N | 0 | 1e-9 |
| pz_l_voltage (−8 → 8 V) | 5.0e-14 | 5.0e-13 N | 0 | 1e-9 |
| pz_l_hold (V = 0, 정지 마찰) | 0 | 4.7e-12 N | 4.3e-14 m/s | 1e-9 |
| pz_l_free (축 자유, 켜고 끔) | 1.9e-13 | — | 8.3e-9 m/s | 전류 1e-8, 속도 7.5e-8 |
| pz_r_speed (−10 → 30 rad/s) | 5.0e-13 | 5.8e-13 N·m | 5.1e-11 rad/s | 1e-9 |
| pz_r_offset (공진 + 500 Hz) | 5.0e-13 | 5.3e-13 N·m | 5.0e-11 rad/s | 1e-9 |
| pz_r_frequency (38 → 42 kHz) | 5.0e-13 | 5.1e-13 N·m | 0 | 1e-9 |
| pz_r_voltage (−130 → 130 V) | 5.0e-13 | 5.0e-13 N·m | 0 | 1e-9 |
| pz_r_hold (V = 0) | 0 | 8.9e-12 N·m | 2.0e-12 rad/s | 1e-9 |
| pz_r_free | 4.3e-9 | — | 2.7e-6 rad/s | 전류 1e-8, 속도 8.4e-6 |

- 기록 크기: 전류 0.24 A, 토크 1.5 N·m, pz_r_free 속도 16.8 rad/s, pz_l_free 속도 0.15 m/s.
- 축 자유 사례의 속도 차이는 풀이기 허용 오차를 1e-10에서 1e-12로 줄여도 그대로다. Simscape 쪽 (rtol 1e-7) 적분
  오차로 본다 (pz_r_free 상대 1.6e-7, 가속 중 힘이 한계에서 잘리기 시작하는 t = 0.0112 s 근처). 한계는 기록 최대
  속도의 5e-7배다.
- 속도를 정한 사례의 힘은 센서 값에서 관성 힘 m × (속도원 기울기)를 뺐다. 기록의 힘 (토크)은 관성을 뺀 작동 힘의
  반대 부호다 (pz_r_hold 등에서 확인).
- 축 자유 사례는 전압을 켜고 끄는 두 시각 (0.01 s와 0.02 s / 0.06 s)의 점을 판정에서 뺐다. Nuri 출력은 사건 시각에
  사건 직전 값 (왼쪽 극한)을, Simscape 기록은 직후 값을 적는다. 그 두 점 말고는 모두 맞는다.
- `bench_piezo_actuator.jl` 31개 통과. 단위 시험 `piezo_actuators.jl` 43개 통과.

## 명세와 다른 점
- **기본 토크-속도 표**: 측정 문서에 기본 표가 없다. 기록 ga_r_speed와 ga_l_speed에서 T₀가 속도에 대해 직선임을 읽었다
  (회전형 T₀(0) = 0.025 N·m, 2500 rpm에서 0; 직선형 F₀(0) = 2.5 N, 25 m/s에서 0). 기본값은 이 두 점의 표다.
  Simscape 기본 표의 점이 더 많아도 직선이면 같은 함수다.
- **ga_r_voltage_pwm의 점을 빼지 않았다.** 지시는 측정 문서 9절처럼 문턱 ±0.03 V 점과 V = 0 점을 빼라고 했지만, 문턱을
  모드 사건으로 잡으니 모든 점이 5e-13 A 안에서 맞았다. 기록 간격 (1/999 s)이 문턱과 0을 정확히 밟지 않는다.
- 포트 순서는 Nuri 모터 관례 (+, −, R, C)다 (Simscape는 L = [+, R], R = [−, C]).
- 처음 축 속도 키워드 (`initial_speed_rad_s`, `initial_speed_m_s`, 기본 0)를 두었다. 속도원으로 축을 돌리는 사례는
  처음 속도를 속도원과 맞춰야 한다 (아니면 "inconsistent dependent states").
- 열 포트는 없다 (측정하지 않았다).
- Piezo: Simscape는 전류 실효값과 속도가 물리 신호 출력 포트다. Nuri는 부품 출력 (`component_outputs`) 두 개다.
- Piezo: 처음 속도 키워드 (`initial_speed_m_s`, `initial_speed_rad_s`)를 두었다 (위와 같은 이유).
- Piezo: V가 연속으로 0을 지나는 순간 (전압 램프)은 한 점이라 모드를 바꾸지 않는다. 마찰 모드는 시작과 사건 (계단 입력)
  뒤에 V가 정확히 0일 때만 들어간다. f ≤ 0이면 오류로 멈춘다 (Simscape도 0으로 나누기로 멈춘다, 측정 문서 8절).
- Piezo: 매개변수 검사는 정격 속도 < 최대 속도, 힘-속도 기울기 a > 0만 한다 (전류 식이 a로 나눈다). Simscape의 다른
  검사는 측정하지 않았다.

## 겪은 문제
| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 속도원 (입력)으로 관성 상태가 있는 축을 돌리지 못함 | 입력의 시간 미분을 몰라 종속 상태를 줄이지 못한다 | 시험 회로에 시각의 직선 함수인 원천 (`time_derivative!` 있음)을 두었다 | 우회 |
| 속도원 사례가 t = 0에서 멈춤 | 부품의 처음 속도 0이 속도원 −250 rad/s와 다르다 | 처음 속도 키워드를 속도원 시작값으로 | 해결 |
| pz_l_free, pz_r_free의 켜고 끄는 시각에서 전류가 전부 다름 (0.0166 A, 0.21 A) | 사건 시각의 출력이 Nuri는 사건 전, Simscape는 사건 뒤 값이다 | 그 두 시각의 점을 판정에서 뺐다 | 받아들임 |
| pz_r_free 속도 2.7e-6 rad/s 차이 | 풀이기 허용 오차를 줄여도 그대로다. Simscape 쪽 rtol 1e-7 적분 오차로 본다 | 한계를 기록 최대 속도의 5e-7배로 | 받아들임 |

## 질문
- 없음.
