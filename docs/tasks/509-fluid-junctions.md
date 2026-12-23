# 509 접합부 (T-Junction, Y-Junction, Cross-Junction; IL, TL, MA)

## 목표

Simscape Fluids의 접합부 9개를 만든다. 원본은 모두 암호화 `.sscp`다 (PC 확인, 2026-12-23).
식은 MathWorks 문서 식에서 가져오고, 문서에 없는 부분 (모드 전환 τ, 정체 처리, 흐름 비 포화)은 PC Simscape 탐침으로 맞춘다.

## 문서 식 (세 영역 공통)

- 포트: A, B는 주관 (면적 S_main), C는 옆관 (S_side). 흐름은 블록으로 들어가는 쪽이 양이다.
- 질량: ṁ_A + ṁ_B + ṁ_C = 0. TL: Φ_A + Φ_B + Φ_C = 0. MA: 물·미량 기체 유량 합도 0. 내부 체적, 열 저장은 없다.
- 압력: p_X − p_I = I_X + K_X/(2 ρ̄ S_X²) · ṁ_X √(ṁ_X² + ṁ_th²), X = A, B (S_main), C (S_side).
- 문턱: ṁ_th = Re_c ν ρ̄ √(π S_min/4). MA는 Re_c 대신 B_lam (압력비) 기준.
- 관성 (Rennels만, 기본 꺼짐): I_A = m̈_A √(π S_side)/S_main, I_B 같은 꼴, I_C = m̈_C √(π S_main)/S_side.
- 모드 (±ṁ_th로 부호 판단):

| 모드 | 부호 (A, B, C) | K_A | K_B | K_C |
|---|---|---|---|---|
| 정체 | 그 밖 | 1 또는 마지막 값 | 같음 | 같음 |
| A에서 나뉨 | +, −, − | 0 | K_main,div | K_side,div |
| B에서 나뉨 | −, +, − | K_main,div | 0 | K_side,div |
| A로 모임 | −, +, + | 0 | K_main,conv | K_side,conv |
| B로 모임 | +, −, + | K_main,conv | 0 | K_side,conv |
| C로 모임 | +, +, − | (K_main,conv + K_side,conv)/2 | 같음 | 0 |
| C에서 나뉨 | −, −, + | (K_main,div + K_side,div)/2 | 같음 | 0 |

  정체를 한 번 떠나면 다시 정체로 돌아가지 않는다. 모드가 바뀌면 K는 시정수 τ (기본 1e-4 s)로 새 값에 간다 (식은 탐침으로 확인).

### T-Junction 손실 계수

- Crane: K_main = 20 f_T(d_main), K_side = 60 f_T(d_side) (모임·나뉨 같음). f_T는 Crane 공칭 크기 표.
- Custom: K_main,conv, K_main,div, K_side,conv, K_side,div (기본 1.12).
- Constant Coefficients: 중심 마디 둘레의 Local Resistance 세 개 (loss_coeff_A, _B, _C, 기본 1).
- Rennels (r: 곡률 반지름, d1, d3: 주관·옆관 지름, ṁ1 주관 들어옴, ṁ2 주관 나감, ṁ3 옆관 나감):
  - K_main,div = 0.62 − 0.98 (ṁ1/ṁ2) + 0.36 (ṁ1/ṁ2)² + 0.03 (ṁ2/ṁ1)⁶
  - K_side,div = (0.81 − 1.13 (ṁ1/ṁ3) + (ṁ1/ṁ3)²)(d3/d1)⁴ + 1.12 (d3/d1) − 1.08 (d3/d1)³ + K*,
    K* = 0.57 − 1.07 (r/d3)^½ − 2.13 (r/d3) + 8.24 (r/d3)^{3/2} − 8.48 (r/d3)² + 2.90 (r/d3)^{5/2}
  - K_main,conv = (ṁ1/ṁ2)² − 0.95 − 2 C_xC (ṁ1/ṁ2 − 1) − 2 C_M ((ṁ1/ṁ2)² − ṁ1/ṁ2),
    C_M = 0.23 + 1.46 (r/d3) − 2.75 (r/d3)² + 1.65 (r/d3)³, C_xC = 0.08 + 0.56 (r/d3) − 1.75 (r/d3)² + 1.83 (r/d3)³
  - K_side,conv = (2 C_yC − 1) + (d3/d1)⁴ [2 (C_xC − 1) + 2 (2 − C_xC − C_M)(ṁ1/ṁ3) − 0.92 (ṁ1/ṁ3)²],
    C_yC = 1 − 0.25 (d3/d1)^{1.3} − [0.11 (r/d3) − 0.65 (r/d3)² + 0.83 (r/d3)³](d3/d1)² (문서 표기에서 지수 하나가 빠짐, 탐침으로 확인)
  - C로 모임: (0.81 − 1.16 √(r/d) + 0.5 (r/d))(ṁ1/ṁ2)² − (0.95 − 1.65 (r/d))(ṁ1/ṁ2) + 1.34 − 1.69 (r/d)
  - C에서 나뉨: 0.59 (ṁ1/ṁ2)² + (1.18 − 1.84 √(r/d) + 1.16 (r/d))(ṁ1/ṁ2) − 0.68 + 1.04 √(r/d) − 1.16 (r/d)
  - 흐름 비는 saturation_ratio (0.2)에서 포화, smoothing_factor (0.01)로 매끄럽게 (식은 탐침).

### Y-Junction 손실 계수 (Idelchik, α = 15–60°, 기본 45°, S_side 0.004)

모임은 A, C → B, 나뉨은 B → A, C만 유효하다. r = ṁ_C/ṁ_B, a = S_B/S_C.

- K_side,conv = [1 + (r a)² − 2 (1 − r)² − 2 cos α · a r²] (r a)⁻²
- K_main,conv = [1 − (1 − r)² − 2 cos α · a r²] (1 − r²)⁻¹
- K_side,div = A′ [1 + (r a)² − 2 cos α · r a] (r a)⁻²,
  A′ = ½ [1 + tanh(4 (R − 0.8)/0.8)] + 0.9/2 [1 − tanh(4 (R − 0.8)/0.8)], R = √(ṁ_C² + ṁ_th²)/√(ṁ_B² + ṁ_th²)
- K_main,div = 0.4 (1 − (ṁ_A/ṁ_B)(S_B/S_A))² (ṁ_A/ṁ_B)⁻²
- 유효하지 않은 모드: A에서 나뉨·A로 모임은 (0, 1, 1), C로 모임·C에서 나뉨은 (1, 1, 0).

### Cross-Junction

14개 모드 (나뉨 A–D, 모임 A–D, 수직 A–D 먼저, 가지로·주관으로 부딪힘), Idelchik 또는 Custom (두 원소 벡터 계수). 식은 문서를 다시 읽는다 (509c).

## 매개변수 이름 (PC 확인)

- T: area_main, area_branch, junction_spec (Crane, Rennels, Custom, Constant), k_main_converge, k_main_diverge,
  k_branch_converge, k_branch_diverge, loss_coeff_A/B/C, radius, Re_c, Re_0 (IL·TL) 또는 B_lam, B_0 (MA), tau,
  saturation_ratio, smoothing_factor, inertia, set_initial_config, initial_config.
- Y: area_main, area_branch (0.004), angle (45), junction_spec (Idelchik, Custom), flow_configuration_check, initial_config (ConvergingToB, DivergingFromB).
- Cross: area_main, area_side, enable_diverging/converging/perpendicular/colliding, k_* 두 원소 벡터.
- 포트: T, Y는 A = LConn 1, B = RConn 1, C = RConn 2.

## 시험

탐침 CSV (PC)와 비교, 독립 기준해 (정상 상태, 모드마다), 야코비안 차분 검사.

## PC 탐침으로 찾은 것 (2026-12-23, benchmarks/data/probe_509_*.csv)

- simlog에 K, 모드, p_I가 없다. 포트 압력·유량·밀도만 있다.
- ρ̄는 세 포트 밀도의 평균이다. 손실 식의 ṁ_th는 문서대로 Re_c (150)와 S_min이다 (층류 점 1e-7로 맞음).
- 모드 판정 문턱은 Re_c가 아니라 Re_0 (10)의 유량 ṁ_0 = Re_0 ν ρ̄ √(π S_min/4)이다 (Re_c로 두면 0.01 kg/s 점이 정체로 남아 틀림).
- 모드가 바뀌면 K가 시정수 τ의 1차 필터로 새 값에 간다 (계단 탐침 8.7e-6로 맞음).
- Crane: 20 f_T(d_main), 60 f_T(d_side)가 맞다 (0.3299, 1.083).
- Constant: 포트 면적의 `LocalResistanceIL` 상수 꼴 세 개 (Δp_cr 꼴)와 같다.
- Rennels: K는 포트 자신의 속도 기준이다. 문서 식에 x = ṁ1/ṁ2를 넣고 0.2 포화를 하면 대부분 3자리로 맞지만
  ±0.003 차이가 남는다 (매끄럽게 하기 식 미확인). 509b로 미룬다.

## 509에서 만든 것

T-Junction (IL)의 Crane, Custom, Constant. 509b: T-Junction (TL, MA), Rennels. 509c: Y-Junction, Cross-Junction (IL, TL, MA).
