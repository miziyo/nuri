# 305d Electrical OTA, Voltage-Controlled Oscillator, Controlled PWM Voltage

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Operational Transconductance Amplifier | `OTA(dynamics=:none / :finite_bandwidth)` | +, −, C, OUT |
| Voltage-Controlled Oscillator | `VoltageControlledOscillator(frequency_dependence=:linear / :tabulated, dynamics=:none / :tracking)` | 1+, 1−, 2+, 2− |
| Controlled PWM Voltage | `ControlledPWMVoltage(input=:electrical / :signal, simulation_mode=:pwm / :averaged)` | ref+, ref−, PWM, REF (또는 입력 u, PWM, REF) |

## 식 (MathWorks 문서)

- OTA: g_m = g_m0 i_c/i_c0, R_in = R_in0 i_c0/i_c, R_out = R_out0 i_c0/i_c, i_gm = clamp(g_m v, ±i_c),
  i_gm + i_o = v_o/R_out, 출력이 [V_min, V_max] 밖이면 R_lim 추가. 유한 띠폭이면 1차 지연과 기울기 제한 ±μ.
- VCO: v_lim = clamp(v_in, v_min, v_max), Φ̇ = 2π Δf(v_lim), v_out = A sin(2π f_nom t + Φ) − R_out i_out,
  Δf는 선형 k (v_lim − v_nom) 또는 표 보간. 추적 동특성은 v_lim과 Δf 사이 1차 지연 τ.
- PWM: D = (v_ref − V₀)/(V₁₀₀ − V₀) (또는 u). 주기 시작에서 HIGH, 폭 D T + 오프셋. 평균 모드는 A clamp(D, 0, 1).

## 가정 (문서에 없음)

- OTA: C 포트는 기준과 단락 (전압 0)이고 i_C는 C로 들어가는 전류다. i_c는 최소 제어 전류 아래로 자른다.
  띠 제한 상태는 제한 없이 움직이고 출력만 ±i_c로 자른다. 출력 제한 저항은 경계 밖 초과분에만 흐른다.
- VCO: 문서 식 Φ̇ = 2π F를 출력 사인의 f_nom t와 함께 쓰면 주파수가 두 번 더해진다. 그래서 Φ는 공칭과의 편차
  Δf만 적분한다 (표가 "공칭에서의 주파수 편차"). Initial frequency는 추적 동특성의 처음 값으로만 쓴다. 처음 Φ = 0.
- PWM: 듀티 비를 매 순간 반송파와 비교한다 (자연 표본화, 주기 첫머리 표본 아님). 폭이 최소 펄스 폭보다 짧으면
  펄스를 내지 않는다. 비동기 사건만 있다 (Discrete-time 사건 방식 없음).

## 시험 모델 (`benchmarks/lib_electrical/signal_ics_fixtures.jl`)

O1 OTA (제어 전류 변화, 전류 제한·출력 제한), O2 OTA 유한 띠폭, V1 VCO 선형 (입력 자르기), V2 VCO 표 (경사 입력),
V3 VCO 추적 동특성, P1 PWM 전기 입력, P2 PWM 평균, P3 PWM 지연·폭 오프셋·최소 폭. 기준해는 모두 닫힌 식.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해와 상대 오차 1e-8 안에 든다.
- 단위 시험: 식, 구조와 검사, 케이스 파일 등록, PWM 펄스가 여러 번 바뀜.
