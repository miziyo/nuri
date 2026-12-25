# 508e System-Level 2상 열교환기 (2P-2P, Condenser Evaporator 2P-TL, 2P-G, 2P-MA)

> 2026-12-25에 식을 고쳤다. 지금의 식과 비교 결과는 [보고서 255](255-system-level-two-phase-accuracy.md)에 있다.
> 아래에서 구간 온도, 층류 바닥, Re의 기준 길이, 구간 사이의 섞임, 명목 맞춤, 비교 표, 남은 문제 1~3은 옛 내용이다.

날짜: 2026-12-24. 파일: `packages/NuriNetwork/src/lib_fluid_systems/system_level_heat_exchangers_2p.jl`.
비교: `benchmarks/lib_fluid_systems/bench_system_level_two_phase.jl`, 기록 `benchmarks/data/simscape_lib_fluid_systems_508e_*`.

## 무엇을 만들었나

- `SystemLevelHeatExchanger2P2P(; fluid, fluid_1, fluid_2, ...)`: 두 쪽 모두 2상 유체 (기본 R-134a 표).
  쪽 1 기본은 응축 (1 MPa, h_in 440 kJ/kg), 쪽 2 기본은 증발 (0.1 MPa, h_in 230 kJ/kg).
- `SystemLevelCondenserEvaporator2PTL(; fluid, liquid, ...)`: 쪽 1 2상, 쪽 2 열액체.
  Simscape의 응축·증발 선택 (operating_condition)은 따로 받지 않는다. 쪽 1 명목 입구 상태 (p_in, h_in)를 주면 같은 식이 된다
  (기록의 증발 행은 0.3 MPa, 250 kJ/kg). 열 방향은 명목 상태에서 정해지고, 맞춤은 |Q|로 한다.
- `SystemLevelCondenserEvaporator2PG(; fluid, gas, ...)`, `SystemLevelCondenserEvaporator2PMA(; fluid, air, ...)`:
  쪽 2가 기체 (508b 쪽) 또는 습공기 (508c 쪽, 응결 출력 W₂). 쪽 2 기본: 0.1 kg/s, 1 kPa, 101325 Pa, 293.15 K, 부피 0.1 m³.
- 모두 508b·508c의 `SystemLevelHeatExchanger{S1, S2}`에 2상 쪽 타입 `SystemLevelSide{SystemLevelTwoPhase}`를 더한 것이다.
  케이스 파일 type: `system_level_heat_exchanger_2p_2p`, `system_level_condenser_evaporator_2p_tl`,
  `system_level_condenser_evaporator_2p_g`, `system_level_condenser_evaporator_2p_ma`.
- 원본은 보호 .sscp다. 식은 공개 문서의 뼈대와 PC Simscape 블랙박스 기록 (291행 + 작은 포트 35행)으로 골랐다.

## 2상 쪽 모델 (우리 기호)

상태: 쪽 압력 p, 세 구간의 비내부 에너지 u₁, u₂, u₃ (흐름 방향 A → B 순서).
내부 미지수: 포트 A·B의 질량 유량 ṁ_A, ṁ_B, 에너지 흐름 Φ_A, Φ_B, 포트 안쪽 섞인 상태 u_X,A, u_X,B.

1. 구간 열 컨덕턴스. 한 구간을 액체 (L), 2상 (M), 기체 (V) 영역으로 나눈다.
   영역 길이 비중 w는 그 구간 끝 두 엔탈피를 영역 경계 (h_SL, h_SV)로 자른 엔탈피 폭이다.
   L·V 영역: UA = G a Reᵇ Prᶜ k / N, 물성은 영역으로 자른 두 끝 상태의 평균.
   M 영역: UA = G a_M Re_SLᵇ C_Z Pr_SLᶜ k_SL / N, C_Z = [(A x_o + 1)^(1+b) − (A x_i + 1)^(1+b)] / ((1+b) A (x_o − x_i)),
   A = √(v_SV / v_SL) − 1 (Cavallini–Zecchin 꼴을 건도 구간에서 평균).
   구간 UA_j = Σ w UA, 구간 평균 온도 T̄_j = Σ w UA T / UA_j. 층류 바닥은 없다 (2상 블록 문서에도 없음).
   Re = |ṁ| D_ref / (S_ref μ), D_ref = 0.1 m, S_ref = 0.01 m² (명목 맞춤 G가 기준을 흡수한다).
2. 열 교환: 두 쪽 구간 j끼리 E-NTU (508b와 같은 대향·병행 배치).
3. 포트: 손실 p_X − p = K ṁ √(ṁ² + ṁ_th²) / (4 ρ̄). 안쪽 섞인 상태 h(u_X) = s h_마디 + (1 − s) h_끝,
   s = (M + ṁ) / (2M), M = √(ṁ² + R²), R은 2상 역류 문턱 (`two_phase_reversal_flow`, 면적 비례).
   구간으로 들어가는 총 엔탈피는 끝 구간 엔탈피 + (ṁ v / S)² / 2를 쓴다 (섞인 상태보다 Simscape에 가깝다: 기본 포트 명목 65 W 대 72 W, Simscape 57 W).
4. 동역학: 세 구간이 한 압력을 나눈다. 미지수 (ṗ, u̇₁, u̇₂, u̇₃)를 4 × 4 선형식으로 푼다.
   r_j = (V / N)(ρ_p ṗ + ρ_u u̇_j), 구간 사이 유량 ṁ_k = ṁ_A − Σ_{i ≤ k} r_i, Σ r_j = ṁ_A + ṁ_B,
   에너지 m_j u̇_j + u_j r_j = 들어옴 − 나감 + Q_j.
   구간 사이 유량을 선형 보간으로 두면 구간 질량이 맞지 않아 가짜 에너지가 생기고 BDF가 7.7 s에서 멈췄다.
5. 명목 맞춤: 두 쪽 같은 단위 UA (G = 1, 명목 입구 상태)로 정상 해를 풀고, |Q|가 Q_N이 되도록 G를 이분법으로 찾는다.
   2상 쪽은 매번 차가운 시작 (따뜻한 시작은 Q가 G에 단조롭지 않았다). 정상 Newton은 2상 미지수 걸음을 2e4 J/kg로 제한하고,
   선 탐색이 잔차를 못 줄이면 제한한 걸음을 그대로 간다 (영역 경계 꺾임에서 멈춰 가짜 해를 내던 문제).
6. 시작값: 쪽 압력은 명목 입구·출구 압력 가운데, u는 명목 정상 해.

공통 코드 변경 (system_level_heat_exchangers_ma.jl): 쪽마다 정상 시작 (`system_level_steady_initial`), 입구 온도
(`system_level_inlet_temperature`), 따뜻한 시작 여부 (`system_level_warm_fit`), Newton 걸음 제한 (`system_level_steady_step_limits`) 훅.
G·TL·MA 쪽은 기본 메서드라 결과가 같다.

## Simscape 비교 (Q₁, 상대 오차)

PC 회로: 쪽마다 저장조 → 유량원 → 블록 → 저장조 (p_in − Δp). R-134a·물은 Nuri 표를 Simscape에 넣었다.
"작은 포트"는 블록·저장조·유량원의 2P 포트 면적을 1e-5 m²로 줄인 기록이다 (포트 역류 섞임을 없앤다).
Simscape가 정상에 이르지 않고 진동하는 행은 끝 10 % 평균끼리 비교한다.

| 기록 | 행 | 명목 | 탈명목 최대 (행) | 진동 행 최대 |
|---|---|---|---|---|
| 2P-2P 작은 포트 | 22 | 3.7e-4 | 0.26 (capacity_outlet_*, Q_N 0.2 kW) | 0.17 (m1x0.3) |
| 2P-2P 기본 포트 | 26 | 0.155 | 0.55 (in1_sup10K) | 없음 |
| 2P-TL 작은 포트 | 13 | 5.0e-5 | 0.092 (m1x0.5) | 0.36 (in1_x0.5) |
| 2P-TL 기본 포트 | 32 | 0.104 | 0.56 (Q_N 0.2 kW), 그 밖 ≤0.43 (m1x0.1) | 없음 |
| 2P-G 기본 포트 | 32 | 0.33 | 0.84 (Q_N 0.2 kW), 그 밖 ≤0.74 (inlet_spec_quality) | 없음 |
| 2P-MA 기본 포트 | 37 | 0.33 | 0.85 (Q_N 0.2 kW), 그 밖 ≤0.74 (inlet_spec_quality) | 없음 |

작은 포트 2P-2P 대표 행: m1x0.1 3.0e-2, m1x2 5.7e-2, m2x0.3 1.0e-2, in1_x0.5 1.8e-2, in2_x0.5 2.7e-3, Q_N 0.05 kW 4.4e-4.
작은 포트 2P-TL: m1x0.3 1.2e-3, m2x0.1 1.5e-2, in1_sub5K 1.9e-2, in1_sup10K 7.3e-3.
기본 포트 2P-TL 증발 행 (0.3 MPa, 250 kJ/kg): 명목 4.7e-3, m1x2 1.0e-2, 증발 온도 지정 1.2e-2, m1x0.5 0.12.
기본 포트 2P-G·2P-MA 증발 행: 명목 4.8e-3 (G)·4.2e-2 (MA), m1x2 9.9e-3, 증발 온도 지정 1.2e-2, 출구 과열 지정 5.5e-2.
2P-MA 습한 증발 (RH 0.9, 응결): 5.2e-2, RH_ws 0.9 1.2e-2, T2 303 K 0.46.
기본 포트 2P-2P 출구 조건·Q_N 0.2 kW 행은 Nuri가 모두 314.5 W를 낸다 (Simscape 440~480 W, 진동).
벤치 한계는 측정 최대의 약 1.5배다 (작은 포트 명목 1e-3, 탈명목 0.4; 기본 포트 명목 0.5, 탈명목 1.3; 진동 1.0).
기본 포트 한계는 넓어서 회귀 감시 용도뿐이다. 정확도는 위 표와 남은 문제 1을 본다.

## 남은 문제

1. 기본 포트 (0.01 m²) 응축 행 차이 10~80 %. 증발 행 (0.3 MPa, 2상 입구)은 기본 포트에서도 명목 0.5 %로 맞는다.
   응축 명목 Q는 Simscape 57 W (2P-2P), 87 W (2P-TL), 73 W (2P-G, 2P-MA)이고 Nuri는 65, 96, 97 W다.
   다른 쪽 열용량률이 작을수록 (기체 100 W/K < 물 418 W/K) 차이가 크다. 2P 포트 역류 문턱 R이 1 MPa에서 13.7 g/s로 명목 유량 1 g/s보다 훨씬 크다.
   그래서 포트 안쪽 상태가 마디 (저장조) 상태와 구간 끝 상태의 섞임이 된다. Simscape는 섞인 흐름이 열전달에 다르게 들어간다.
   예: 낮은 유량 m2x0.1에서 Simscape는 47 W, Nuri는 32 W. 작은 포트에서는 같은 식이 3~6 %로 맞으므로 남은 차이는 포트 섞임 처리다.
   확인하려면 PC에 포트 면적을 1e-5 ~ 0.01 사이로 바꾼 명목 행 기록을 받으면 된다.
2. 큰 Q_N (0.2 kW)과 출구 조건 지정 (capacity_outlet_*). 이 행들의 목표 Q는 쪽 1 명목 유량으로 낼 수 있는 한계 근처다.
   Nuri 맞춤은 G 상한에 닿아 모든 행이 같은 G를 낸다 (2P-2P 작은 포트 176 W, Simscape 140 W; 2P-TL 기본 포트 203~226 W, Simscape 136~145 W).
   Simscape도 이 행들은 정상에 이르지 않고 크게 진동한다 (작은 포트 capacity_outlet_h250: 평균 −140 W, 범위 −405 ~ −83 W).
   표의 Simscape 값은 끝 10 % 평균이다. Q_N 0.3, 0.4 kW는 Simscape가 "명목 조건으로 크기를 정하지 못함"으로 거절한다.
   Simscape는 이런 목표에서 G를 다르게 정하는 것으로 보인다 (맞춤 조건 미확인). 확인하려면 Q_N 0.12~0.18 kW 명목 행 기록이 필요하다.
3. 증발 쪽 과냉 입구 in2_sub5K: 기본 포트에서 Nuri BDF가 1.4 s에 멈춘다 (쪽 압력이 저장조 아래로 떨어지며 플래시 증발).
   Simscape도 정상에 이르지 않는다. 벤치에서 뺐다.
4. 없는 선택지: 교차 흐름 (cross), 벽 열용량 (wall_thermal_mass). 508b와 같이 미룬다.
5. 진동 행: m1x0.3 (작은 포트), in1_x0.5 (2P-TL 작은 포트)는 Simscape가 진동한다. Nuri는 정상에 이른다.
