# 508e Condenser Evaporator (2P-G)

날짜: 2026-12-24. 파일: `packages/NuriNetwork/src/lib_fluid_systems/condenser_evaporators_2p.jl` (블록),
`packages/NuriNetwork/src/lib_fluid_systems/heat_exchanger_interface_2p.jl` (2상 인터페이스).
비교: `benchmarks/lib_fluid_systems/bench_condenser_evaporators_2p.jl`, 기록 `benchmarks/data/simscape_lib_fluid_systems_508e_ce_2pg.csv`.

## 무엇을 만들었나

- `CondenserEvaporator2PG(; flow_arrangement=:cross, cross_flow_arrangement=:unmixed_unmixed, wall_resistance_K_W=0,
  two_phase=(;), gas=(;), mixture_coefficients=(0.05, 0.8, 0.33), 처음 상태 키워드)`:
  2상 유체와 기체 사이의 응축기·증발기. 쪽마다 기하는 508d `heat_exchanger_geometry` 키워드 (기본 25관, 지름 0.05 m,
  길이 1 m, Haaland, Gnielinski, 오염 1e-4 m²K/W, 포트 면적 0.01 m²). 2상 쪽은 관 흐름만 받는다.
  포트 (A1, B1 2상; A2, B2 기체), 상태 (p₁, u₁, ρ_c, p₂, T₂), 출력 (Q1, Q2 [W], z_L, z_M, z_V).
- 케이스 파일 type `condenser_evaporator_2p_g`. 쪽 기하 키는 앞에 `tp_` (2상), `g_` (기체)를 붙인다.
  쪽 앞말 나누기는 TL-MA와 같은 함수 `split_side_keywords`로 묶었다. NuriDiagram은 `SIDE_CASE_CONSTRUCTORS`로 기본값을 읽는다.
- 2상 인터페이스 `TwoPhaseHeatExchangerInterface` (공개 블록 아님, `two_phase_heat_exchanger_interface(geometry; ...)`):
  507 인터페이스 (TL, G)와 같은 틀의 2상 체적. 나머지 2상 블록 3종 (2P-MA, TL-2P, Plate TL-2P)이 다시 쓴다.
- 원본은 보호 .sscp다. 식은 공개 문서 뼈대와 PC Simscape 블랙박스 기록 (38행, simlog의 영역 NTU·CR·효율)으로 골랐다.

## 식 (우리 기호)

2상 인터페이스 (체적 V = S L, 상태 p_I, u_I, ρ_c):

- 운동량: p_X − p_I = Δp(ṁ_X)/2. Δp는 쪽 기하의 압력 손실 (Haaland 총 길이 L + L_add, 또는 손실 계수), 물성 ρ_I, μ_I.
- 포트 대류: 2상 포트 대류 식, 안쪽 전 엔탈피 ht_I = h_I + (ṁ_X v_I/S_port)²/2.
- 체적: 2상 체적 식 (질량 보정 시간 상수 0.1 s). 열 포트 T_H = T_I, Q_H는 블록이 정한 열.

블록 열 Q (2상 → 기체):

1. 2상 쪽을 입구부터 영역 (액 L, 2상 M, 기체 V)으로 나눈다. 한 영역은 출구 엔탈피가 영역 경계 (h_SL, h_SV)에 닿는
   길이 z에서 끝난다 (닿지 않으면 남은 길이 전부). Q_영역 = ε C_min (T_in,1 − T_in,2), z는 이분법으로 찾는다.
2. 영역 NTU = z / (C_min R), R = 1/(U₁A₁) + F₁/A₁ + R_W + F₂/A₂ + 1/(U₂A₂), A = A_W + η A_F.
3. 2상 영역: C₁ = ∞, ε = 1 − e^(−NTU). Nu = a Re_SL^b Pr_SL^c [(A x_o + 1)^(1+b) − (A x_i + 1)^(1+b)]/((1+b) A (x_o − x_i)),
   A = √(ρ_SL/ρ_SV) − 1, 층류 바닥 없음. x_i는 입구 건도, x_o는 체적 건도.
4. 단상 영역: C₁ = ṁ₁ c_p (c_p = Pr k/μ), ε는 배치 식 (병행, 대향, 교차 4종). Nu는 쪽 기하 식 (Gnielinski, Colburn).
   물성은 입구 상태와 체적 상태 (영역 경계로 자름)의 평균.
5. 기체 쪽: 일정 물성 (기본 공기), Nu는 쪽 기하 식 (관 안 또는 관군).
6. 두 체적 사이 전도: Q_cond = (T_I,1 − T_I,2)/R_cond, R_cond = D_h,1/(k_SV A_W,1) + F₁/A₁ + R_W + F₂/A₂ + L_c,2/(k₂ A_W,2).
   k_SV는 포화 증기 전도도다 (기록: 영역과 무관하게 이 값이 맞는다).
7. 입구 상태는 포트 절점 u의 풍상 섞음 (문턱 2 μ_SV S/D_h).

기록에서 찾은 것 (문서와 다른 점):
- 문서 글은 A = ρ_SL/ρ_SV − 1이지만 기록은 √가 맞는다 (2상 행 3e-5).
- 문서에 없는 전도 경로가 있다. 빼면 모든 행이 약 2 % 어긋난다.
- 단상 Nu의 층류·난류 사이는 Nu_lam과 Nu_tur(Re)의 3x² − 2x³ 섞음 (508d 쪽 기하 식 그대로).

## Simscape 비교 (37행, 벽 열용량 1행 뺌)

회로: 쪽마다 저장조 (면적 100 m²) → 유량원 → 블록 → 저장조. R-134a는 Nuri 표를 Simscape에 넣었다. 기체는 Simscape
기본 공기 (Nuri DEFAULT_GAS와 같은 상수). 정상 열 Q2를 비교한다. 적분 허용 오차는 1e-3 (아래 겪은 문제 2).

| 행 묶음 | 행 수 | 최대 상대 차이 |
|---|---|---|
| 명목 (1 MPa 440 kJ/kg 응축, 0.1/0.5 kg/s) | 1 | 2.5e-3 |
| 응축 탈명목 (유량, 입구 상태, 기체 온도) | 13 | 3.6e-3 |
| 2상 유량 0.01 kg/s (m2Px0.1) | 1 | 2.3e-2 |
| 증발 (0.3 MPa 250 kJ/kg, 유량·입구·대향·Colburn) | 9 | 2.1e-3 |
| 배치 (대향, 병행, 교차 4종), 기체 역류, 2상 역류 | 8 | 3.6e-3 |
| 2상 Colburn, 손실 계수, 오염 0, 기체 관군, 기체 Colburn | 5 | 3.1e-3 |

전체 37행이 약 2분 15초 걸린다. 0.01 kg/s 행은 기록 상태로 식을 부르면 2.3e-3이다. 차이는 열 식이 아니라 정상 상태의
2상 체적 에너지다: 포트 면적 0.01 m²의 역류 문턱 (≈ 13.7 g/s)이 유량보다 커서 출구 포트가 저장조 쪽 상태를 일부 섞는다.
System-Level 2P 보고서 (508e-two-phase-system-level.md)의 남은 문제 1과 같은 차이다.

남은 약 2e-3은 기록 상태로 식을 직접 부른 값 (2상 행 3e-5, 증기 행 2e-3)과 같은 크기다.
증기 영역의 남은 차이는 C_R이 0.2 % 크다 (c_p 평균 방식 미확인).

## 테스트 결과

- `packages/NuriNetwork/test/lib_fluid_systems/condenser_evaporators_2p.jl`: 매개변수, 열 부호·영역·배치, 야코비안 차분 비교
  (응축·역류·증발 3점), 회로망 정상 (에너지 보존 Q1 + Q2 = 0, 영역), 케이스 파일. 33개 통과.
- 벤치: 위 표.

## 명세와 다른 점

- Simscape의 벽 열용량 (wall_thermal_mass) 선택은 아직 없다.
- 2상 쪽은 관 흐름만 받는다 (Simscape 블록도 2상 쪽은 관이다).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 0.01 kg/s 행 2.3e-2 | 포트 역류 섞임 (위 표 아래 글) | 행 한계를 따로 둠 (3.5e-2) | 받아들임 |
| 2상 관 (`Pipe2P`)을 2상 쪽으로 쓰면 0.01 kg/s 행이 0.3 s에 4분 | 관 손실이 ≈ 1e-3 Pa라 압력 상태 허용 오차 (0.1 Pa) 안의 흔들림이 포트 유량을 ±0.4 kg/s 흔든다. 관 혼자서도 같다 | 507 틀의 2상 인터페이스를 새로 만들고 (Simscape 인터페이스와 같은 꼴), 벤치 허용 오차를 1e-3으로 | 우회 |
| 허용 오차 1e-5여도 0.01 kg/s 행 3000 s가 수십 분 | 같은 원인 (작은 포트 손실) | 벤치는 1e-3 (정상 Q 차이 1e-5 결과와 7e-4 안) | 받아들임 |
| 증발 행 시작 Newton이 두 점을 오가며 수렴하지 않음 | 2상 영역 건도 평균 식의 빼기: 입구·체적 건도 폭 3e-9에서 반올림 잡음이 Q 7e-6 W | 폭 < 1e-3이면 가운데 건도 전개식 g(x_m) + g''(x_m) Δx²/24 | 해결 |
| 흐름이 0이면 NTU = ∞ × 0 → NaN 야코비안 | C_min = 0 | 한 쪽이라도 흐르지 않으면 대류 열 0 (전도만) | 해결 |

## 질문

없음.
