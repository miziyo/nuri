# 307a Electrical Crystal, Supercapacitor, Diffusion Resistor

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Crystal | `Crystal(parameterization=:series / :parallel / :equivalent_circuit)` (합성) | +, − |
| Supercapacitor | `Supercapacitor` | +, − |
| Diffusion Resistor | `DiffusionResistor(parameterization=:simplified / :coefficients)` | +, − |

## 식 (MathWorks 문서)

- Crystal: C₀ ∥ (R₁ + L₁ + C₁). 직렬 L₁ = 1/((2π f_s)² C₁), 병렬 L₁ = (C₁ + C₀ + C_L)/((2π f_a)² C₁ (C₀ + C_L)),
  Q 방식 R₁ = 2π f L₁/Q.
- Supercapacitor: 셀마다 RC 가지 셋, V_cn = v/N_s − i_n R_n, i₁ = (C₁ + K_v V_c1) dV_c1/dt (V_c1 > 0),
  i = N_p (i₁ + i₂ + i₃ + v/R_d).
- Diffusion Resistor: R = R₀ (1 − p₂ − p₃ + p₂ √(1 + (θ₂ v)²) + p₃ ∛(1 + |θ₃ v|³)),
  단순 매개변수화 p₂ = p₃ = v_co/(2 v_crit), θ₂ = θ₃ = 1/(2 v_co).

## 가정 (문서에 없음)

- Crystal: Q 방식의 f는 고른 공진 주파수 (f_s 또는 f_a)다. C₀는 Foundation `Capacitor` (직렬 저항 1e-6 Ω)라
  이상 전압원에 바로 물려도 풀린다. 처음 전압은 C₀와 C₁ 모두에 두고 운동 전류는 0이다.
- Supercapacitor: 문서 식의 v/R_d는 셀 전압 v/N_s로 읽는다. 처음 가지 전압은 모두 initial_voltage_V/N_s다.
- Diffusion Resistor: 문서 글은 높은 전압 기울기 dR/dv ≈ R₀/v_crit, i_sat = v_crit/R₀라 하지만 문서의 p, θ 식으로는
  R₀/(2 v_crit), 2 v_crit/R₀가 된다. 식 (그리고 기본 계수 0.25와 같은 값)을 따른다. Simscape 비교로 확인한다.

빠진 선택지: Diffusion Resistor 열 포트 (온도 계수, 열 질량), 무작위 공차, 동작 한계, 고장, 열 잡음.

## 시험 모델 (`benchmarks/lib_electrical/special_passives_fixtures.jl`)

X1 Crystal 직렬 공진·Q, X2 병렬 공진·R₁ (50 Ω을 거친 사인 구동, 행렬 지수 함수 기준해), S1 Supercapacitor 사인
전류 (N_s 2, N_p 3, R_d 500 Ω), S2 처음 전압 4 V에서 5 Ω 방전 (손으로 쓴 셀 식을 rtol 1e-12로 적분),
D1·D2 Diffusion Resistor (닫힌 식).

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 기준해와 상대 오차 1e-8 안 (Crystal BDF만 5e-8, 약한 감쇠 진동의 위상 오차).
- 단위 시험: 매개변수 유도, 상태 구조, 등록, 기준해.
