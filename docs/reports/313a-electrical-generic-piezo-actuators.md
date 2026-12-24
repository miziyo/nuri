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
- 케이스 키: `generic_rotary_actuator`, `generic_linear_actuator` (`case_registry_313a.jl`).
- 벤치마크 `benchmarks/lib_electrical/bench_generic_actuator.jl` (기록 7사례), 시험 회로 `generic_actuator_fixtures.jl`
  (시험용 `RampAcrossSource`: 시각의 직선 함수인 속도원·전압원).
- 단위 시험 `packages/NuriNetwork/test/lib_electrical/generic_actuators.jl` (매개변수, 전류·토크 식, 야코비안 대 차분,
  Simscape 4사례, 케이스 키).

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

## 겪은 문제
| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 속도원 (입력)으로 관성 상태가 있는 축을 돌리지 못함 | 입력의 시간 미분을 몰라 종속 상태를 줄이지 못한다 | 시험 회로에 시각의 직선 함수인 원천 (`time_derivative!` 있음)을 두었다 | 우회 |
| 속도원 사례가 t = 0에서 멈춤 | 부품의 처음 속도 0이 속도원 −250 rad/s와 다르다 | 처음 속도 키워드를 속도원 시작값으로 | 해결 |

## 질문
- 없음.
