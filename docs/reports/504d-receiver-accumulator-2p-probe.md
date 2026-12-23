# 504d Receiver Accumulator (2P) 탐침 보고서

블록 원본은 보호된 파일이라 열지 않았다. 식의 뼈대 (열전달, 상변화, 영역별 질량·에너지)는 공개 문서에서 읽었다.
문서에 없는 것은 Simscape 기록 (R2026a)에서 찾았다. Nuri 구현은 아직 없다.

## 만든 것

- `benchmarks/matlab/simscape_lib_fluid_systems_receiver_accumulator_2p.m`: 동적 시험 모델 RA1, RA2.
- `benchmarks/matlab/simscape_lib_fluid_systems_receiver_accumulator_2p_probe.m`: 탐침 16개 (경우 설명은 `probe_case`의 주석).
- `benchmarks/data/simscape_lib_fluid_systems_receiver_accumulator_2p_*.csv`: RA1, RA2와 탐침 기록.

경로는 `SimscapeFluids_lib/Two-Phase Fluid/Tanks & Accumulators/Receiver Accumulator (2P)`다.
포트는 LConn [AV AL H], RConn [BV BL L]다.

| 매개변수 | 뜻 | 기본값 |
|---|---|---|
| volume, tank_area | 전체 부피 V, 단면적 S_c | 1 m³, 0.5 m² |
| area_AV, area_BV, area_AL, area_BL | 포트 면적 | 0.01 m² |
| V_frac_liq_error, V_frac_liq_min, V_frac_liq_max | 액체 부피 분율 검사 | none, 0.05, 0.95 |
| V_frac_smooth | 매끈 함수의 부피 분율 폭 z_s | 0.05 |
| p_crit_error | 임계 압력 검사 | error |
| hc_vap, hc_liq | 열전달 계수 α_V, α_L | 20, 100 W/(m² K) |
| p_init | 시작 압력 | 0.101325 MPa |
| fraction_spec, M_frac_liq_init, V_frac_liq_init | 시작 액체 분율 지정 (Volume, Mass) | Volume, 0.5, 0.5 |
| saturated_init | 두 영역을 포화로 시작 | true |
| energy_spec | 시작 에너지 지정 | SubcoolingSuperheating |
| delta_T_sub_init, delta_T_sup_init | 과냉도, 과열도 | 5, 5 deltaK |
| T_liq_init, T_vap_init | 시작 온도 | 368.15, 378.15 K |
| h_liq_init, h_vap_init, u_liq_init, u_vap_init | 시작 엔탈피, 내부 에너지 | 400, 2700, 400, 2700 kJ/kg |
| tau_vap_cond | 상변화 시간 상수 τ | 0.1 s |

## 식

상태는 영역별 질량 M_L, M_V, 내부 에너지 u_L, u_V, 공통 압력 p다. 네 포트의 압력은 모두 p다. ṁ, Φ는 탱크로 들어오면 양이다.
h_sL, h_sV, v_sL, v_sV는 압력 p의 포화값이다. A_j는 포트 면적이다.

### 물성과 부피 분율

- 액체 비체적 v_L = v(u_L, p)이고, u_L이 포화 액체보다 크면 v_sL로 자른다. 증기도 같다 (u_V가 포화 증기보다 작으면 v_sV).
- 온도 T_L, T_V는 자르지 않고 표에서 읽는다 (혼합 구간이면 포화 온도). h_L = u_L + p v_L, h_V = u_V + p v_V.
- z = M_L v_L/(M_L v_L + M_V v_V)다. 출력 L은 z다.

### 매끈 함수

s(ξ) = 3ξ² − 2ξ³ (ξ는 0과 1 사이로 자름). λ_L = s(z/z_s), λ_V = s((1 − z)/z_s). 영역이 문턱보다 두꺼우면 1이다.

### 열전달

S_s = 2 √(π S_c) V/S_c (원기둥의 옆면). α_LV = 1/(1/α_L + 1/α_V).

- 액체 벽 면적 A_L = λ_L S_c + (1 − λ_V) S_c + z S_s, 증기 벽 면적 A_V = λ_V S_c + (1 − λ_L) S_c + (1 − z) S_s.
- Q_LV = λ_L λ_V S_c α_LV (T_V − T_L).
- Q_L = A_L α_L (T_H − T_L) + Q_LV, Q_V = A_V α_V (T_H − T_V) − Q_LV, Q_H = Q_L + Q_V.

### 상변화

- 증발 ṁ_vap = M_L max(h_L − h_sL, 0)/((h_sV − h_sL) τ), 응축 ṁ_con = M_V max(h_sV − h_V, 0)/((h_sV − h_sL) τ).
- 분모는 두 식 모두 h_sV − h_sL이다 (공개 문서의 h_V − h_sL과 다르다). 경계는 매끈하게 하지 않는다. 얇은 영역에서도 λ를 곱하지 않는다.
- 에너지: 증발은 ṁ_vap h_sV, 응축은 ṁ_con h_sL을 나른다. 두 흐름이 동시에 있을 수 있다 (H2).

### 포트

- 유입 (ṁ > 0): 어느 포트든 건도로 나눈다. x = clamp(ũ(u_port, p), 0, 1), ũ는 정규화 내부 에너지다.
  액체 영역: 질량 (1 − x) ṁ, 에너지 (1 − x)(Φ − ṁ x (h_sV − h_sL)). 증기 영역: 질량 x ṁ, 에너지 x (Φ + ṁ (1 − x)(h_sV − h_sL)).
- 유출 (ṁ < 0): L 포트는 액체 몫 w = λ_L, V 포트는 액체 몫 w = 1 − λ_V다.
  액체 영역이 w ṁ를, 증기 영역이 (1 − w) ṁ를 내보낸다. 나가는 전엔탈피는 영역마다
  h_out,L = min(h_L, h_sL) + (ṁ v_L/A_j)²/2, h_out,V = max(h_V, h_sV) + (ṁ v_V/A_j)²/2다.
- 포트 에너지 유량은 Foundation (2P)의 포트 대류 식이다 (`two_phase_port_convection`): 안쪽 전엔탈피는 w h_out,L + (1 − w) h_out,V,
  면적은 그 포트의 면적, 역류 문턱은 `two_phase_reversal_flow`다.

### 질량과 에너지

- dM_L/dt = Σ (액체 몫) + ṁ_con − ṁ_vap, dM_V/dt = Σ (증기 몫) − ṁ_con + ṁ_vap.
- (M_L + 1e-4 V/v_sL) du_L/dt + u_L dM_L/dt = Σ Φ_L + ṁ_con h_sL − ṁ_vap h_sV + Q_L.
- (M_V + 1e-4 V/v_sV) du_V/dt + u_V dM_V/dt = Σ Φ_V − ṁ_con h_sL + ṁ_vap h_sV + Q_V.
- 1e-4 V의 여유 질량은 영역이 사라져도 식이 특이해지지 않게 한다. 두 영역 사이의 압축 일 (p dV)은 식에 없다.

### 압력

압력은 부피 제약의 대수식이 아니라 미분 방정식으로 정한다. M = M_L + M_V, u_m = (M_L u_L + M_V u_V)/M,
g = (M_L v_L + M_V v_V)/V, E = Q_H + Σ Φ, S = Σ ṁ일 때

K_p dp/dt + K_u (E − u_m S)/M = g S/M + 10 (g − 1)  [1/s]

K_p = (M_L v_L ρ_p,L + M_V v_V ρ_p,V)/M, K_u = (M_L v_L ρ_u,L + M_V v_V ρ_u,V)/M다.
ρ_p, ρ_u는 물성 블록의 밀도 기울기 표다. 액체 영역은 액체 표를 ũ ≤ 0, 증기 영역은 증기 표를 ũ ≥ 1로 잘라 읽는다.

- 10 (g − 1)은 부피 제약 g = 1로 되돌리는 항이다 (계수 10 1/s는 τ나 V와 무관했다).
- 이 식은 탱크를 하나의 혼합물로 보는 꼴이라 영역별 부피 식과 다르다. 그래서 g는 정확히 1이 아니다.
  g − 1은 대략 −0.1 s · S/M이다. RA와 비슷한 유량에서는 1e-4 정도, 아주 큰 유량 (D1, 23.6 kg/s)에서는 2e-2다.
- 압력의 시간 상수는 (M_V/M)/(10 (1 − z)) 정도다 (탐침에서 1e-4 s). 강성이 크다.
- 정확한 대수 제약 g = 1을 쓰면 Simscape와 압력이 상대 |g − 1|/(1 − z) 정도 달라진다.

### 시작값

- 부피 분율 지정은 z를 그대로 쓴다. 질량 분율 지정은 M_L/M을 쓴다 (I1). 전체 질량은 V/(f v_L + (1 − f) v_V)다.
- saturated_init이 false면 과냉도·과열도 (I1, I3, I4) 또는 온도 (I2)로 두 영역의 u를 정한다.
- 시작 분율 0과 1도 된다 (I3, I4). 없는 영역도 자기 u를 유지한다. 엔탈피, 내부 에너지 지정은 시험하지 않았다.

## 시험 모델

| 모델 | 회로 | 특징 |
|---|---|---|
| RA1 | 저장조 (350 K) → 유량 원천 → AL, AV → 고정 조임 → 대기 저장조, 벽 450 K | 증발, z 0.50~0.51 |
| RA2 | 저장조 (과열 20 K) → 유량 원천 → AV, BL → 고정 조임 → 대기 저장조, 벽 380 K | 액체가 문턱 아래로 (z 0.08 → 0.031), 응축 |

출력은 조임 쪽 포트의 압력과 온도, L, 조임 유량이다. 자세한 값은 스크립트 머리 주석에 있다.

## 확인 결과

탐침 기록의 식 잔차 최대. I3을 뺀 나머지는 국소 풀이기 (후진 오일러)라서 이웃한 두 줄의 차분식으로 확인했다.
Q_H 식은 1e-9 W, 상변화 유량은 1e-12 kg/s, 포트 식은 1.2e-8 W 안에서 모두 맞았다.

| 기록 | 내용 | 압력 식 [1/s] | 액체 질량 [kg/s] | 액체 에너지 [W] | 증기 에너지 [W] |
|---|---|---|---|---|---|
| A1 | 액체 → AL, 증기 → AV | 9.7e-15 | 4.5e-13 | 9.6e-7 | 4.0e-9 |
| H1, H2 | 벽 500 K, 300 K | 8.2e-15 | 7.7e-13 | 1.5e-6 | 7.5e-7 |
| M1, M2, M3 | 엇갈린 유입, 섞인 유입 | 1.0e-14 | 5.7e-13 | 9.2e-7 | 8.8e-9 |
| O1 | 유출 | 1.1e-14 | 8.1e-13 | 1.4e-6 | 7.7e-7 |
| P1 | 다른 매개변수, 네 포트 | 6.8e-15 | 5.8e-13 | 1.6e-3 | 1.6e-3 |
| D1, D3 | 액체가 문턱 아래 | 1.2e-14 | 5.3e-14 | 9.9e-8 | 6.2e-8 |
| D2, D4 | 증기가 줄어듦, 문턱 아래 | 4.5e-15 | 1.5e-12 | 4.8e-4 | 4.8e-4 |
| I1, I2, I4 | 시작값 | 2.1e-14 | 0 | 6.1e-7 | 1.0e-8 |

P1의 31줄과 D2의 77줄은 에너지 잔차에서 뺐다. 유출 유량이 역류 문턱의 5배보다 작은 줄이다 (아래 "알려진 차이").
I3 (액체만)은 포트 식만 확인했다 (1.5e-11 W).

독립 적분: 위 식을 Julia로 따로 적분하고 (4차 Runge-Kutta), 조임 유량은 Simscape 기록을 넣었다. 이 확인 코드는 저장소에 넣지 않았다.

| 모델 | 기록 간격 | p | M_L | M_V | u_L | u_V |
|---|---|---|---|---|---|---|
| RA1 | 2.5 ms | 2.7e-8 | 1.8e-10 | 2.1e-8 | 2.0e-10 | 4.4e-9 |
| RA2 | 0.5 ms | 8.1e-7 | 4.3e-8 | 1.6e-7 | 4.5e-10 | 7.9e-9 |

RA2의 차이는 6.26 s에 조임 유량이 한 번에 뛰는 순간의 보간 오차다 (간격 2.5 ms에서는 p 1.0e-5, 그 전까지는 3e-8).

## 알려진 차이

- 유출 유량이 역류 문턱 (약 1e-3 kg/s)의 몇 배 이하일 때, 두 영역 사이의 에너지 배분이 위 식과 조금 다르다 (D2 끝에서 8.3 W).
  전체 에너지와 포트 에너지 유량은 맞는다. 배분 꼴은 찾지 못했다.
- 검사 (V_frac_liq_error, p_crit_error)의 동작은 시험하지 않았다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| M_L v_L + M_V v_V가 V와 1e-4 다름 | 압력이 대수 제약이 아니라 되돌림 항을 둔 미분 방정식으로 정해짐 | 잔차를 유량, 열, 밀도 기울기로 회귀해 혼합물 식을 찾음 | 해결 |
| 얇은 영역에서 유출 엔탈피가 두 영역 평균보다 큼 | 포트 전엔탈피에 영역별 운동 에너지가 있음 | 초과분이 ṁ³에 비례함을 보고 Foundation 식으로 확인 | 해결 |
| 작은 유량에서 영역 에너지 배분이 다름 | 모름 | 차이만 적음 | 받아들임 |

## 질문

없음
