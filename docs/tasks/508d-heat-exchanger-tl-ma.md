# 508d Heat Exchanger (TL-MA)

## 범위

Simscape Fluids의 Heat Exchanger (TL-MA) 1종 (기하 기반 E-NTU 열교환기, 쪽 1 열액체, 쪽 2 습공기). 파일
`packages/NuriNetwork/src/lib_fluid_systems/heat_exchanger_tl_ma.jl` (생성 함수 `HeatExchangerTLMA`, 쪽 기하
`heat_exchanger_geometry` → `HeatExchangerGeometry`, 열 계산 `tl_ma_heat`).
케이스 파일 type: `heat_exchanger_tl_ma`. 쪽 기하 키워드는 앞에 `tl_` (열액체), `ma_` (습공기)를 붙인다
(예 `ma_flow_geometry`, `tl_tube_count`). 나머지는 생성자 키워드와 같다.

원본은 보호된 `.sscp`다. 식은 공개 문서 (E-NTU, 건·습 두 계산, 벽 응결 식 구조)와 PC Simscape 블랙박스 기록
(R2026a, 2026-12-23, 43행 중 Nuri 습공기 표 41행)으로 맞췄다. 보호 블록 내부를 여는 길은 쓰지 않는다.

## 구조

- 쪽 1 (열액체): 507 열교환기 인터페이스 (TL)를 쪽 기하 유동 모델로 부른다 (508a 조립과 같은 부분 LocalView,
  열 마디 T_H는 이 부품의 내부 미지수 8).
- 쪽 2 (습공기): 부품 안 체적 (p, T, x_w)과 포트 두 개 (포트 대류는 공통 `moist_air_port_convection`, 포트 면적
  기본 0.01 m²). 압력 손실은 반씩 각 포트 유량에 건다.
- 열 Q (열액체 → 습공기)는 내부 미지수 15. 물성은 입구 (풍상)와 체적 값의 평균.

## 식

| 항목 | 식 | 출처 |
|---|---|---|
| 관 기하 | S = N S_t, D_h = 4 S_t/P_w, A_W = N P_h L, V = S L | 문서, 탐침 (S, V, A 확인) |
| 관군 기하 | a = l_T/D, b = l_L/D, S = n l_T W (a − 1)/a, A_W = N n π D W | 문서, 탐침 |
| 일반 기하 | S, A_W, V를 준다, D_h = 4V/A_W | 탐침 (D_h 확인) |
| 관 Δp | Haaland + 층류 f_s, 섞음 Re 2000~4000 | 탐침 1e-10 |
| 관 손실 계수 Δp | ξ ṁ √(ṁ² + ṁ_0²)/(2 ρ S²), ṁ_0 = μ S/D_h | 탐침 1.2e-2 |
| 관군 Δp (Martin) | ξ N_R ρ w², ξ = Gaddis–Gnielinski (VDI 꼴 ξ N ρ w²/2의 2배) | 탐침 5.4e-2 |
| 관군 Δp (Euler) | N_R Eu ṁ √(ṁ² + ṁ_0²)/(2 ρ S²) | 탐침 1.8e-3 |
| 관 Nu | Gnielinski (Haaland f, 거칠기 15 µm/D), 층류 3.66, Colburn 0.023 Re^0.8 Pr^0.33 | 탐침 3e-5 |
| 관군 Nu (Martin) | 0.404 Lq^(1/3) (정렬은 × ((Re+1)/(Re+1000))^0.1), Lq는 Hg | 탐침 1e-5 |
| 관군 Nu (Colburn) | 0.27 Re^0.63 Pr^0.36 | 탐침 8.6e-6 |
| UA | 1/UA = 1/(U_1 A_1) + F_1/A_1 + R_W + F_2/A_2 + 1/(U_2 A_2), A = A_W + η A_F | 문서 |
| E-NTU | NTU = UA/(C_min + c₀), C_r = (C_min + c₀)/(C_max + c₀) | 탐침 (c₀ 있음) |
| ε | 평행·대향 정확 꼴 (대향은 C_r × 0.999), 교차 4종 | 탐침 |
| 전도 | Q_cond = (T_I,1 − T_I,2)/R_cond, R_cond = L_1/(k_1 A_W,1) + F_1/A_1 + R_W + F_2/A_2 + L_2/(k_2 A_W,2) | 탐침 |
| 전도 길이 | 관 D_h, 관군 l_L, 일반 4V/A_W | 탐침 |
| 습윤 | 입구 습구 온도 T_wb, C_2 = |ṁ_2| c_eq, U_2 → U_2 c_eq/c_p, c_eq = ∂h_sat/∂T (T_wb), Q는 건·습 중 습공기 냉각이 큰 쪽 | 문서 + 탐침 |
| 벽 온도 | T_wall = (T_in,1 + T_I,1)/2 − Q (1/(U_1 A_1) + F_1/A_1) | 탐침 0.05 K |
| 벽 응결 | ṁ_c = ṁ_dry (W_in − W_wall)(1 − e^(−NTU_2)), NTU_2 = U_2 A_2/(|ṁ_2| c_p) | 문서 |
| 체적 응결 | 포화 초과분을 시간 상수 1 ms로 뺀다 (RH_ws가 포화 수준) | 탐침 |

## Simscape 비교

`benchmarks/lib_fluid_systems/bench_heat_exchanger_tl_ma.jl` (41행, 164 시험).

| 묶음 | 최대 상대 오차 | 행 |
|---|---|---|
| 마른 행 Q | 2.8e-3 | m2x0.3 (명목 1.2e-3) |
| 젖은 행 Q | 2.8e-2 | cond_RH2=0.9_m2x0.3 |
| 응결 W | 3.2e-2 | cond_RH2=0.9_m2x0.3 |
| Δp 관·일반 | 1.2e-4 | TL_geometry_generic |
| Δp 관 손실 계수 | 1.2e-2 | TL_tube_losscoeff |
| Δp 관군 Euler | 1.8e-3 | MA_bank_euler |
| Δp 관군 Martin | 5.4e-2 | m2x3 |

## 알려진 차이

1. c₀ (E-NTU 바닥값): Simscape 맞춤값은 명목 0.45 W/K (TL 일반 0.16, MA 관 0.33, MA 일반 0.32). 식을 못 찾아
   507 E-NTU 꼴 (1/Σ 1/(0.1 h_min A_i), 명목 0.20 W/K)을 쓴다. 마른 행 Q 1e-3의 주 원인.
2. 교차류 ε: 4.6e-4 (UM, UU) ~ 9.5e-4 (MM, MU) 차이. 원인 미확인.
3. 습윤 c_eq: 정의 미확인. ∂h_sat/∂T (T_wb)가 가장 가깝다 (젖은 행 Q −7e-3 ~ 2.8e-2). 여러 할선 정의도 시험했지만
   모든 행을 함께 맞추지 못했다.
4. 관군 Martin Δp: VDI 꼴의 2배에서 Re에 따라 4~6% 더 남는다.
5. 벽 열용량 (wall_thermal_mass)과 fraction_entrained는 정상 상태에 영향이 없어 넣지 않았다.

## 시험

- 단위 시험 `packages/NuriNetwork/test/lib_fluid_systems/heat_exchanger_tl_ma.jl` (40개): 기하 기본값, 열 부호·배치·응결,
  야코비안 차분 비교 (마른·젖은 벽, 유량 방향 3가지), 회로망 정상 상태 에너지 보존, 케이스 파일.
- 기록 비교 `benchmarks/lib_fluid_systems/bench_heat_exchanger_tl_ma.jl`.
