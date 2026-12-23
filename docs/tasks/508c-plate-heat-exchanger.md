# 508c Plate Heat Exchanger (TL-TL)

## 범위

Simscape Fluids의 Plate Heat Exchanger (TL-TL) 1종. 파일
`packages/NuriNetwork/src/lib_fluid_systems/plate_heat_exchangers.jl` (생성 함수 `PlateHeatExchangerTLTL`,
쪽 유동 모델 `PlateFlowModel`, 열전달 `PlateHeatTransfer`, 기하 `plate_geometry`).
케이스 파일 type: `plate_heat_exchanger_tl_tl` (판 키워드 + `side_1_…`, `side_2_…`).

부품은 508a 조립 (`TwoFluidHeatExchanger`)을 그대로 쓴다: 쪽마다 열교환기 인터페이스 (TL) + E-NTU 열전달.
원본은 보호된 `.sscp`다. 식은 공개 문서와 PC Simscape 블랙박스 탐침 (R2026a, 2026-12-23, 70행)으로 맞췄다.
보호 블록 내부를 여는 길 (simscape.modelInfo 등)은 쓰지 않는다.

## 식

기호: 판 N장, 길이 L, 폭 W, 간격 b, 넓힘 비 φ, 쉐브론 각 β, 포트 면적 S_p, 다기관 손실 계수 ξ.

| 항목 | 식 | 출처 |
|---|---|---|
| 기하 | V = (N+1)/2 · bLW, S = (N+1)/2 · bW, A = φNLW (쪽마다), D = 2b/φ | 문서 (D는 탐침: (N+1)/N 없음) |
| 쉐브론 φ | (1 + √(1+X²) + 4√(1+X²/2))/6, X = π · 깊이/피치 비 | 문서 |
| 평균 물성 | x̄ = (x(T_in, p_I) + x(T_I, p_I))/2 (ρ, μ, k, c_p, Pr 모두), T_in = 열 포트 (풍상 포트 온도) | 탐침 (μ̄/ρ̄로 층류 Δp 1e-11) |
| Re | Re = \|ṁ\| D / (μ̄ S) | 문서, 탐침 |
| Nu | Colburn a Re*^b Pr^c, Martin c₁ (f_M(Re*) Re*² sin 2β)^c₂ Pr^c₃, Re* = √(Re² + 10²) | 문서 + 탐침 (Re* 바닥) |
| U | U = Nu k̄ / D | 문서 |
| E-NTU | 1/UA = 1/(U₁A) + F₁/A + R_w + F₂/A + 1/(U₂A), R_w = t/(NLW k_p), 대향·평행 고정 식 (흐름 방향 무관) | 문서 |
| E-NTU 바닥 | 507 E-NTU c₀ 꼴, h_min = 3.2 W/(m²·K) (c₀ ≈ 2.35 W/K) | 탐침 (C_r 열) |
| 노드 전도 | Q₁ += −(T_I1 − T_I2)/R_c, R_c = δ/(k̄₁A) + F₁/A + R_w + F₂/A + δ/(k̄₂A), δ = D | 탐침 (문서는 무시한다고 함; 기본 조건 Q의 약 30 %) |
| 풍상 문턱 | ṁ_th = 2e-3 μ_I S / D (507 HX (TL)의 1e-3배) | 탐침 (작은 유량 행 T_in) |
| Martin f | 문서 식 (Re ≤ 1000 층류 꼴, ≥ 2000 난류 꼴, 사이 3x² − 2x³) | 문서, 탐침 (난류 행 1e-4) |
| Δp (Martin) | 층류 (Re ≤ 100): C_M μ̄ L ṁ/(2ρ̄D²S) + ξ ṁ ṁ_l/(2ρ̄S_p²), C_M = 1/(cos^1.5β/8 + (1−cosβ)/√(3.8·597))², ṁ_l = 100 μ̄S/D | 탐침 |
| | 난류 (Re ≥ 200): (f_M(Re) L/(2ρ̄DS²) + ξ/(2ρ̄S_p²)) ṁ\|ṁ\|; 100~200은 Re에 대해 3x² − 2x³ | 탐침 |
| Δp (f 상수) | (f L/(2ρ̄DS²) + ξ/(2ρ̄S_p²)) ṁ √(ṁ² + ṁ_l²) | 탐침 |
| 포트 | 포트마다 Δp/2, 포트 대류 면적 S_p | 508a 인터페이스 |

## Simscape 비교 (benchmarks/lib_fluid_systems/bench_plate_heat_exchangers.jl)

기록 `benchmarks/data/simscape_lib_fluid_systems_508c_plate_{TLTL,lowflow}.csv` (정상 상태 70행: 유량 0.005~5 kg/s,
역류, 평행류, 판 10·50장, 쉐브론 30·45·60°, 판 저항, 오염 0, 온도, Colburn, 마찰 계수 상수).
회로: 저장조 → 유량원 → 블록 → 저장조, 면적 100 m², 열액체는 Nuri 물 표. 스크립트 benchmarks/matlab/simscape_lib_fluid_systems_508c_*.m.

| 값 | 최대 상대 오차 | 행 |
|---|---|---|
| Q₁, Q₂ | 1.8e-5 | 판 10장 |
| p_A − p_B (쪽마다) | 5.1e-6 | 판 10장 |

## 알려진 차이와 미룬 것

1. 판 열용량 (plate thermal mass) 선택지는 없다 (판이 바로 따라간다고 본다). 탐침 기록이 없다.
2. Re 경계 100·200, Re* 바닥 10, h_min 3.2, 문턱 계수는 기본 기하 기록에 맞춘 값이다. 판 10·50장, 쉐브론 각 행에서도 맞는다.
3. 마찰 계수 상수 방식의 층류 꼴 √(ṁ² + ṁ_l²)는 f = 1.7 한 값으로만 확인했다.
