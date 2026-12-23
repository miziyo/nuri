# 508d Cooling Tower (TL-MA)

## 목표

Simscape Fluids의 Cooling Tower (TL-MA) 블록을 Nuri 부품 `CoolingTowerTLMA`로 만든다.
원본은 보호된 .sscp라 공개 문서 식과 PC Simscape 블랙박스 탐침 (2026-12-23)으로 식을 맞춘다.

## 범위

- 공기 조건을 입력 신호로 받는 방식 (InputSignals). 습공기 포트 방식 (MoistAirPorts, 공기 체적 24 m³)은 뺀다.
- 포트: 열액체 A1 (충전재 입구), B1 (수조 출구).
- 입력: (공기 유량, p [Pa], T [K], 습도), 자동 보충을 끄면 (보충수 부피 유량 [m³/s], 온도 [K]).
  공기 유량 방식: 질량 [kg/s], 부피 [m³/s], 팬 일률 [W]. 습도 방식: 상대 습도, 비습도, 몰 분율, 습도비, 습구 온도 [K].
- 출력: (Q [W], 증발 E [kg/s], 팬 일률 [W], 수조 수위 [m]).
- 선택지: 역류·교차류, 명목 용량 4방식 (질량 유량, 부피 유량, 냉각탑 열량, 냉각기 열량 ×1.25),
  전체 명목 조건, 포화 상대 습도 RH_ws, 수조 있음·없음, 비산 비율, 자동·수동 보충.

## 식 (모든 엔탈피는 건공기 1 kg당)

1. 포화 엔탈피 h_s(T) = h_a(T) + W_s(T) (h_w(T) + Δh_vap,ref), W_s는 RH_ws의 포화 습도비다.
2. c_s = (h_s(T_in) − h_s(T_b))/(T_in − T_b), T_b는 수조 온도 (수조가 없으면 충전재 출구 온도).
   문서는 "열액체 온도에서의 포화 곡선 비열"이라고만 쓴다. 기록 CR과 1e-4 안에서 맞는 정의다.
3. C_TL = ṁ_TL c_p,TL(T_in)/c_s, C_MA = ṁ_ag, C_r = C_min/C_max, NTU = UA/(C_min c_p,MA).
4. 역류 ε = (1 − e^(−NTU(1−C)))/(1 − C e^(−NTU(1−C))), C = 0.999 C_r. 교차류 ε = 1 − exp(−(1 − e^(−C_r NTU))/C_r).
5. Q_c = ε C_min (h_s(T_in) − h_MA,in) (물이 잃는 에너지).
6. h_s,eff = h_MA,in + ε (h_s(T_in) − h_MA,in)/(1 − e^(−NTU)), T_eff = T_in − (h_s(T_in) − h_s,eff)/c_s,
   E = C_min (W_s(T_eff) − W_in)(1 − e^(−NTU)), 출력 Q = Q_c − h_TL(T_eff) E.
7. UA = UA_N (ṁ_ag μ_N/(ṁ_ag,N μ))^0.8 (Pr/Pr_N)^(1/3) (k/k_N). μ, k, Pr는 공기 입구 온도의 건공기 값.
8. 명목: Q_N = ṁ_N (h_TL(T_in,N) − h_TL(T_out,N)), c_s,N은 T_in,N과 T_out,N 사이, C_MA,N = C_TL,N (C_r = 1),
   공기 34.28 °C, 습구 25.56 °C (숨은 기본값), ε_N = Q_N/(C_min,N (h_s(T_in,N) − h_MA,N)), NTU_N은 ε 식을 거꾸로,
   UA_N = NTU_N C_min,N c_p,MA,N. 부피 유량 방식의 ṁ_N = ρ(T_in,N) q_N.
9. 수조: 상태 M, T_b. p_B1 = p_air + ρ g L − ṁ₋²/(2 ρ A_B1²), p_A1 = p_air. 자동 보충은 질량이 줄지 않게 T_makeup 물을 넣는다.
   A1 역류는 Q = E = 0이고 수조 질량을 줄이지 않는다 (B1로 들어온 물은 쌓인다).
10. 팬 일률 P_N (q/q_N)³, q_N = C_MA,N/((1 − x_N) ρ_N).

## 합격 기준

- 단위 시험 (packages/NuriNetwork/test/lib_fluid_systems/cooling_tower_tl_ma.jl): 명목 보정이 명목 조건에서 Q_N을 되돌림 (1e-9),
  충전재 식 성질, 야코비안 차분 비교, 회로망 정상의 수조 에너지 균형, 팬 일률, 수조 없음, 역류, 케이스 파일.
- Simscape 벤치 (benchmarks/lib_fluid_systems/bench_cooling_tower_tl_ma.jl): 입력 신호 방식 32행의 Q, E.

## 결과 (2026-12-23)

Simscape 기본 습공기 표 (PC가 대화 상자 기본값을 받아 적음, benchmarks/data/simscape_lib_fluid_systems_simscape_default_moist_air.txt)를
Nuri 물성으로 읽어 비교했다. Q·E 상대 오차: 명목 4e-5, 대부분 행 1.3e-4 안.

## 알려진 차이

| 행 | 오차 | 원인 |
|---|---|---|
| 냉각탑 열량·냉각기 열량 지정 | 4.0e-3 | 명목 유량과 열을 어떻게 정하는지 미확인. ṁ_N = Q_N/Δh_TL로 두었다. Simscape UA는 1.3% 더 크다. |
| RH_ws = 0.9 | 2.2e-3 | 포화 습도 RH_ws를 어디에 쓰는지 (입구 습구 변환, 명목) 다른 조합은 더 나빴다. |
| RH = 0.9 | 5e-4 | 열전달 물성 (μ, k, Pr)을 어느 상태에서 재는지 미확인 (UA 0.1~0.3%). |
| 팬 일률 | 3.5e-4 | q_N이 1.2e-4 작다 (명목 C_TL이 1e-4 작은 것과 같은 원인으로 보임). |

## 남은 것

- 습공기 포트 방식: 공기 체적 24 m³ 안의 상태로 Q를 계산한다 (Nuri 표 기록 benchmarks/data/simscape_lib_fluid_systems_508d_cooling_tower_nuri.csv의
  Q = ε C_min Δh가 입구 상태로는 0.93~0.96배). 공기 체적 상태와 압력 손실 (delta_p_nominal_MA 250 Pa)이 필요하다.
- 충전재 열전달의 층류 바닥 (Nu_lam = 3.66 k G): 기하 상수 G를 몰라 넣지 않았다 (아주 작은 공기 유량에서만 쓰인다).
