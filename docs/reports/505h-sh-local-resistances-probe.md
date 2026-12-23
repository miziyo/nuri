# 505h Local Hydraulic Resistances (SH) 탐침 보고서

Simscape Fluids (Hydraulics) 라이브러리의 국부 저항 블록 6개다. 블록 원본은 열지 않았다.
아래 식은 모두 압력 차나 유량을 강제한 Simscape 기록 (R2026a)에서 찾았다. Nuri 구현은 아직 없다.

## 만든 것

- `benchmarks/matlab/simscape_lib_fluid_systems_sh_local_resistances_probe.m`: 탐침 전체. 변형의 매개변수는 `variants` 함수에 있다.
- `benchmarks/data/simscape_lib_fluid_systems_sh_*.csv`: 기록 10개.

| 파일 (sh_ 뒤) | 강제한 것 | 변형 수 | 줄 수 |
|---|---|---|---|
| elbow | 압력 차 | 45 | 262 |
| gradual_area_change | 압력 차 | 17 | 262 |
| local_resistance | 압력 차 | 5 | 262 |
| pipe_bend | 압력 차 (중간 절점 압력도 기록) | 52 | 262 |
| sudden_area_change | 압력 차 | 5 | 262 |
| t_junction | 세 포트의 압력 | 5 | 78 |
| gradual_area_change_table, local_resistance_table, sudden_area_change_table | 유량 | 6씩 | 121 |
| pipe_bend_compressible | 시간에 따라 바뀌는 유량 | 1 | 201 |

압력 차는 0과 ±0.1 Pa ~ ±1e7 Pa (한쪽 65점)다. 이것을 p_B = 0과 p_B = 2e6 Pa (계기)에서 한 번씩 했다. 층류, 난류, 역류가 모두 들어 있다.
유체는 Custom Hydraulic Fluid 기본값이다 (ρ = 850 kg/m³, ν = 18e-6 m²/s, E = 0.8e9 Pa, 섞인 공기 α = 0.005).

## 블록과 포트

라이브러리 경로는 `sh_lib/Local Hydraulic Resistances/<블록 이름>`이다. 블록 이름에 줄바꿈이 들어 있다.

| 블록 | SourceFile | LConn | RConn |
|---|---|---|---|
| Elbow | sh.local_resistances.elbow | A | B |
| Gradual Area Change | sh.local_resistances.gradual_area_change | A | B |
| Local Resistance | sh.local_resistances.local_resistance | A | B |
| Pipe Bend | sh.local_resistances.pipe_bend | A | B |
| Sudden Area Change | sh.local_resistances.sudden_area_change | A | B |
| T-junction | sh.local_resistances.t_junction | A, A1 | B |

유량은 A에서 B로 흐르면 양이다. Δp = p_A − p_B다. Gradual과 Sudden Area Change는 A가 작은 쪽이다 (양의 유량 = 확대).

## 매개변수와 기본값

`lam_spec`은 모든 블록에서 1 = 압력비 (B_lam), 2 = 임계 Reynolds 수 (Re_cr)다. Pipe Bend에는 이 선택이 없고 Re_cr만 쓴다.

| 블록 | 매개변수 = 기본값 |
|---|---|
| Elbow | elbow_type 1 (1 매끈한 엘보, 2 마이터), elbow_diam 0.01 m, elbow_angle 90 deg, lam_spec 1, B_lam 0.999, Re_cr 80 |
| Gradual Area Change | mdl_type 1 (1 반경험식, 2 표), small_diam 0.01 m, large_diam 0.02 m, angle 30 deg, kp_c 1, lam_spec 1, B_lam 0.999, Re_cr 350, Re_vec, loss_coeff_vec, interp_method 1, extrap_method 1 |
| Local Resistance | mdl_type 1 (1 상수, 2 표), area 1e-4 m², kp_d 2, kp_r 2, lam_spec 1, B_lam 0.999, Re_cr 150, Re_vec, loss_coeff_vec, interp_method 2, extrap_method 2, flow_rate_threshold 1e-6 m³/s |
| Pipe Bend | pipe_diam 0.01 m, bend_rad 0.04 m, bend_angle 90 deg, roughness 15e-6 m, Re_cr 350, compressibility 0, p0 0 Pa |
| Sudden Area Change | mdl_type 1, small_diam 0.01 m, large_diam 0.02 m, kp_c 1, lam_spec 1, B_lam 0.999, Re_cr 110, Re_vec, loss_coeff_vec, interp_method 2, extrap_method 2 |
| T-junction | main_diam 0.01 m, branch_diam 0.01 m, lam_spec 1, B_lam 0.999, Re_cr 120, kp_ab 1.12, kp_ba 1.12, kp_aa1 1.36, kp_a1a 1.65, kp_a1b 1.6, kp_ba1 1.8 |

표 기본값:

| 블록 | Re_vec | loss_coeff_vec |
|---|---|---|
| Local Resistance, Sudden Area Change | -4000 -3000 -2000 -1000 -500 -200 -100 -50 -40 -30 -20 -15 -10 10 20 30 40 50 100 200 500 1000 2000 4000 5000 10000 | 0.25 0.3 0.65 0.9 0.65 0.75 0.9 1.15 1.35 1.65 2.3 2.8 3.1 5 2.7 1.8 1.46 1.3 0.9 0.65 0.42 0.3 0.2 0.4 0.42 0.25 |
| Gradual Area Change | -10000 -5000 -4000 -2000 -1000 -500 -200 -100 -50 -40 -30 -20 -10 10 20 30 40 50 100 200 500 1000 2000 4000 5000 10000 | 0.05 0.05 0.06 0.09 0.15 0.26 0.4 0.61 0.91 1.12 1.48 2.23 4.4 4 1.9 1.26 0.94 0.76 0.52 0.48 0.42 0.36 0.24 0.4 0.42 0.35 |

## 공통 저항 식

모든 블록이 아래 저항 하나를 쓴다. A는 단면적, D_h = √(4A/π), K_d는 A → B 손실 계수, K_r은 B → A 손실 계수다.

1. 유량: q = A √(2/(ρ K)) · Δp / (Δp² + p_cr²)^(1/4).
2. 손실 계수: K = (K_d + K_r)/2 + (K_d − K_r)/2 · tanh(3 Δp/p_cr). 방향이 바뀌는 곳에서 매끈하다.
3. 임계 압력, lam_spec 1: p_cr = (p_avg + p_atm)(1 − B_lam), p_avg = (p_A + p_B)/2 (계기), p_atm = 101325 Pa.
4. 임계 압력, lam_spec 2: p_cr = (K_d + K_r)/2 · ρ/2 · (Re_cr ν/D_h)². K의 평균을 쓴다. 식 2의 K를 넣으면 맞지 않는다.

p_avg + p_atm에는 절댓값이 없다. 평균 절대 압력이 0보다 작으면 p_cr이 음이 되고, 식 2가 K_d와 K_r을 바꿔 고른다.
기록에서 p_B = 0, Δp ≤ −3.2e5 Pa인 줄이 그렇다. 물리적으로 없는 상태다. Nuri가 따라 할 필요는 없다.

### 표 방식 (mdl_type 2)

- 압력 차: Δp = K(Re) · ρ/(2A²) · q √(q² + q_th²), Re = q D_h/(A ν) (부호 있음), q_th = 1e-6 m³/s.
- interp_method 1은 선형, 2는 수정 Akima 보간이다. 값 3은 2와 결과가 같다.
- extrap_method 1은 선형 외삽 (2의 경우 끝점의 Akima 기울기), 2는 끝값 유지다.
- 선형 외삽은 큰 Re에서 K를 음수로 만든다. 그러면 압력 차의 부호가 뒤집힌다. Gradual Area Change는 이것이 기본값이다.
- Gradual과 Sudden Area Change도 q_th = 1e-6 m³/s를 쓴다. A는 작은 쪽 면적이다. kp_c는 표에 곱하지 않은 상태로만 시험했다 (kp_c = 1).

## 블록별 손실 계수

### Crane 마찰 계수 f_T(D)

절점 사이는 선형이고, 양 끝 밖은 끝값이다.

| D (mm) | 5 | 10 | 15 | 20 | 25 | 32 | 40 | 50 | 70 | 100 | 125 | 150 | 225 | 350 | 525 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| f_T | 0.035 | 0.029 | 0.027 | 0.025 | 0.023 | 0.022 | 0.021 | 0.019 | 0.018 | 0.017 | 0.016 | 0.015 | 0.014 | 0.013 | 0.012 |

각도 계수: g(θ) = 0.0148 θ − 3.9716e-5 θ² (θ는 도). g(90) = 1.0103이다. 1로 맞추지 않는다.

### Elbow

A = π D²/4, K_d = K_r = K.

- 매끈한 엘보: K = 30 f_T g(θ).
- 마이터: K = f_T · m(θ). m은 θ = 0, 15, 30, 45, 60, 75, 90에서 2, 4, 8, 15, 25, 40, 60이고 사이는 선형이다. g(θ)는 곱하지 않는다.
- D는 5–100 mm, 각은 0 초과 90도 이하다. 벗어나면 컴파일 오류다.

### Gradual Area Change와 Sudden Area Change

A = A_S (작은 쪽), r = A_S/A_L, α는 원뿔 각.

| | 확대 K_d | 축소 K_r |
|---|---|---|
| Gradual, α < 45도 | kp_c · 2.6 sin(α/2) · (1 − r)² | kp_c · 1.6 sin(α/2) · 0.5 (1 − r)^0.75 |
| Gradual, α ≥ 45도 | kp_c (1 − r)² | kp_c √(sin(α/2)) · 0.5 (1 − r)^0.75 |
| Sudden | kp_c (1 − r)² | kp_c · 0.5 (1 − r)^0.75 |

- 45도는 아래 줄의 식을 쓴다. 두 식은 45도에서 이어지지 않는다 (축소 K가 0.6123에서 0.6186배로 뛴다).
- 축소의 지수는 0.75다. 흔한 식 0.5 (1 − r)이 아니다.
- 큰 지름이 작은 지름보다 커야 한다. α는 0과 180도 사이다 (양 끝 제외).

### T-junction

공통 저항 3개를 삼각형으로 잇는다. 내부 절점과 부피가 없다.

| 경로 | K_d | K_r | 면적 |
|---|---|---|---|
| A → B | kp_ab | kp_ba | main_diam |
| A → A1 | kp_aa1 | kp_a1a | branch_diam |
| A1 → B | kp_a1b | kp_ba1 | branch_diam |

A로 들어오는 유량은 q_AB + q_AA1이다. 실제 접합부와 달리 세 경로가 서로 영향을 주지 않는다.

### Pipe Bend

곧은 관과 공통 저항 (lam_spec 2)의 직렬이다. 순서는 A, 곧은 관, 저항, B다.

1. 굽힘 저항: K = f_T(D) · k_b(R/D) · g(θ), K_d = K_r = K. k_b는 선형 보간이다.

| R/D | 1 | 1.5 | 2 | 3 | 4 | 6 | 8 | 10 | 12 | 14 | 16 | 20 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| k_b | 20 | 14 | 12 | 12 | 14 | 17 | 24 | 30 | 34 | 38 | 42 | 50 |

2. 곧은 관: 길이 L = R θ (라디안), Δp = f · L/D · ρ/(2A²) · q|q|.
   x = (Re − 2000)/2000을 0과 1 사이로 자르고 s = 3x² − 2x³. f = (1 − s) · 64/Re + s · f_H(Re).
   f_H = [−1.8 log₁₀(6.9/Re + (ε/(3.7 D))^1.11)]⁻². f_H는 전환 구간에서도 실제 Re로 계산한다.
3. 범위: 1 ≤ R/D ≤ 20, θ ≤ 180도. 벗어나면 컴파일 오류다. D에는 5–100 mm 제한이 없다 (1–800 mm에서 돌렸다).
4. 압축성 (compressibility 1): 순서가 A, 저항 (K/2), 관 (L/2), 부피 V = A L, 관 (L/2), 저항 (K/2), B로 바뀐다.
   - 각 저항의 p_cr도 K/2로 계산한다. 정상 유량은 압축성이 없을 때와 같다.
   - V/E(p) · dp/dt = q_A − q_B, 시작 압력은 p0다.
   - E(p) = E_l · (1 + α (p_a/(p_a + p))^(1/n)) / (1 + α p_a^(1/n) / (n (p_a + p)^((n+1)/n)) · E_l), n = 1.4, p_a = p_atm.

## 확인

기록 전체를 위 식으로 다시 계산해 비교했다.

| 블록 | 최대 상대 차이 | 비고 |
|---|---|---|
| Elbow, Gradual, Sudden, Local Resistance | 2.5e-9 | 절대 차이는 4e-15 m³/s 이하. 최댓값은 p_B = 2e6 Pa에서 Δp = 0.1 Pa인 줄이다 (뺄셈 반올림) |
| T-junction | 6.7e-16 | 세 경로 모두 |
| 표 방식 3개 | 1.8e-14 | 안쪽 9e-16, 나머지는 선형 외삽 구간 |
| Pipe Bend 굽힘 저항 | 5.2e-8 | 압력 차 1 Pa 초과인 줄 |
| Pipe Bend 곧은 관 | 2.8e-7 | 압력 차 1 Pa 초과인 줄 |
| Pipe Bend 압축성: 저항, 관 | 7e-9 | 저항 6.6e-12 m³/s, 관 1.3e-6 Pa (최대 6.0e4 Pa) |
| Pipe Bend 압축성: E(p) | 5.7e-12 | |
| Pipe Bend 압축성: 부피 | 2.6e-6 | 기록을 적분한 값. 4.93479e-6 m³ |
| Pipe Bend 압축성: 부피 압력 | 3.2e-5 Pa (최대 2e5 Pa) | 식을 따로 RK4로 적분, 간격 1e-7 s |

Nuri 패키지 코드는 바꾸지 않았다. 그래서 Julia 테스트는 실행하지 않았다.

## 구현할 때 참고

- 공통 저항 하나와 K 함수 6개로 여섯 블록을 만들 수 있다.
- 압력 차가 주어지면 q가 바로 나온다 (표 방식 제외). 표 방식은 q가 주어질 때 Δp가 바로 나온다.
- 표 방식은 Δp 하나에 q가 여러 개일 수 있다. 압력을 강제하는 회로에서 Simscape도 풀지 못했다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 표 방식에 압력 차를 강제하면 초기화가 수렴하지 않는다 (t ≈ 55) | K(Re) 표에서 q(Δp)의 해가 하나가 아니다 | 변형을 직렬로 잇고 유량을 강제해 따로 기록 | 해결 |
| lam_spec 1에서 큰 음의 Δp의 K가 K_r이 아니라 K_d로 나온다 | p_B = 0이라 평균 절대 압력이 음이 됐고 p_cr에 절댓값이 없다 | 식 3을 부호 그대로 두고 확인. p_B = 2e6 Pa 기록은 정상 | 해결 |
| 처음 가정한 축소 계수 0.5 (1 − r)이 맞지 않는다 | 지수가 0.75다 | 지름비 3개로 확인 | 해결 |
| 45도에서 축소 유량이 0.5% 다르다 | 경계가 α ≤ 45가 아니라 α < 45다 | 44, 45, 46도로 확인 | 해결 |
| f_T의 65 mm와 80 mm 값이 처음 가정한 절점과 다르다 | 절점이 50, 70, 100 mm다 | 지름을 촘촘히 추가해 절점을 확정 | 해결 |
| 압축성 비교에서 압력의 부호가 반대다 | 유량 원천의 LConn이 T가 아니라 P라서 신호의 반대 부호가 흐른다 | 적분에 실제 유량의 부호를 씀. CSV는 실제 유량을 쓴다 | 해결 |
| 시험하지 않은 것 | mdl_type 2와 kp_c ≠ 1의 조합, 표에서 q_th를 바꾼 경우, 다른 유체 | 필요하면 변형을 추가 | 받아들임 |

## 질문

없음.
