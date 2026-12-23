# 508b System-Level Heat Exchanger (G-G, TL-TL, TL-G)

## 범위

Simscape Fluids의 System-Level Heat Exchanger (G-G), (TL-TL), (TL-G) 3종. 파일
`packages/NuriNetwork/src/lib_fluid_systems/system_level_heat_exchangers.jl` (부품 `SystemLevelHeatExchanger`,
생성 함수 `SystemLevelHeatExchangerGG`, `SystemLevelHeatExchangerTLTL`, `SystemLevelHeatExchangerTLG`).
케이스 파일 type: `system_level_heat_exchanger_g_g`, `system_level_heat_exchanger_tl_tl`, `system_level_heat_exchanger_tl_g`.

원본은 보호된 `.sscp`다. 식은 공개 문서와 PC Simscape 블랙박스 탐침 (R2026a, 2026-12-23)으로 맞췄다.
보호 블록 내부를 여는 길 (simscape.modelInfo 등)은 쓰지 않는다 (2026-12-23 결정).

## 식

쪽마다 한 몸체: 내부 압력 p 하나와 구간 온도 T_1, T_2, T_3 (N = 3, 구간 부피 V/N).

| 항목 | 식 | 출처 |
|---|---|---|
| 구간 유량 | 경계 k의 ṁ_k = ṁ_A − (k/N)(ṁ_A + ṁ_B) (포트 사이 선형) | 문서 |
| 구간 열 | Q_j = UA_j (T_w,j − T̄_j), T̄_j = (T_in,j + T_j)/2, T_in,j는 풍상 값 (끝 구간은 포트 안쪽 온도) | 문서, 탐침 |
| 벽 | 구간마다 Q_1,j + Q_2,j = 0 (벽 열용량 없음) | 문서 |
| UA | UA_j = G Nu k̄ / N, Re = \|ṁ̄_j\| D_ref/(S_ref μ̄), D_ref/S_ref = 0.1/0.01 | 문서 (Re 기준값은 G가 흡수) |
| Nu | Nu = (Nu_lam² + (a Re^b Pr^c)²)^(1/2), Nu_lam = 3 | 추정 (탐침에 맞춤) |
| 물성 | x̄ = (x(T_in,j) + x(T_j))/2 | 문서 |
| G 맞춤 | 명목점의 정상 3구간 모델에서 \|Q\| = Q_nominal. G₁:G₂는 두 쪽 명목 구간 UA (입구 온도 물성)가 같게 | 추정 (G-G 탐침: a₂를 바꿔도 Q 같음) |
| 명목 열 | Q_nominal 또는 ṁ₁ \|h(T_in, p_in) − h(T_out, p_in − Δp)\| | 탐침 (TL 출구 온도 행 7e-6) |
| 압력 손실 | p_X − p = K ṁ_X √(ṁ_X² + ṁ_th²)/(4 ρ̄), ρ̄ = (ρ(T_A, p) + ρ(T_B, p))/2, ṁ_th = 1e-4 ṁ_nom | 문서, 탐침 (ρ̄) |
| K 맞춤 | 명목 ρ̄ = 명목 입구·출구 온도 밀도 평균 (압력 p_in − Δp/2)에서 Δp_nominal | 탐침 |
| 포트 안쪽 상태 | e(T_X) = s e_node + (1 − s) e(T_end), s = ṁ⁺/M (기체 e = h + v²/2, M = √(ṁ² + ṁ_rev²); 열액체 e = h, M = √(ṁ² + 4G_c²)) | 탐침 (명목 T_A 3e-5 K) |
| 포트 대류 | 기체 `gas_port_convection`, 열액체 Nuri 포트 대류 식 | 공통 |
| 구간 사이 에너지 | 풍상 구간의 h (기체는 + (ṁ/(ρ S̄))²/2, S̄ = 포트 면적 평균) | 탐침 (기체 운동 에너지가 있어야 UA 역산이 평평) |
| 저장 | 기체 (M/N) c_v Ṫ_j + u_j(ṁ_A + ṁ_B)/N = E_j; 열액체 ∂U_j/∂p ṗ + ∂U_j/∂T Ṫ_j = E_j, 질량 합 = ṁ_A + ṁ_B | 문서 |

## Simscape 비교 (benchmarks/lib_fluid_systems/bench_system_level_heat_exchangers.jl)

기록 `benchmarks/data/simscape_lib_fluid_systems_508b_{off,off2,off3,off3b}_{gg,tltl}.csv` (정상 상태 107행).
회로: 저장조 (p_in, T_in) → 유량원 → 블록 → 저장조 (p_in − Δp), 면적 100 m², 열액체는 Nuri 물 표.

| 행 묶음 | G-G 최대 | TL-TL 최대 |
|---|---|---|
| 두 쪽 명목 유량·입구 온도 | 9.1e-5 | 1.5e-5 |
| 명목의 5% 이상 다른 유량, 다른 입구 온도·a·b·c | 8.2e-3 (b = 0.6) | 2.3e-2 (ṁ₁ = 10, ṁ₂ = 0.03) |
| 명목의 5% 아래 유량 (층류 바닥) | 1.1e-1 (ṁ = 0.001) | 3.5e-2 |

## 알려진 차이와 미룬 것

1. 낮은 유량의 Nu: 문서에는 a Re^b Pr^c만 있다. Simscape는 낮은 유량에서 열이 더 크다 (층류 바닥).
   (Nu_lam^n + Nu_t^n)^(1/n) 꼴은 기체와 열액체를 함께 맞추지 못한다 (TL rms: n = 4는 3.3e-2, n = 2·Nu_lam 3은 1.2e-2).
   TL은 a₁을 2배로 하면 초과분이 약 1/4로 준다 (n = 2와 맞음). 더 맞추려면 PC 탐침: 한 쪽 유량을 크게 두고
   다른 쪽 a, b, μ (온도)를 따로 바꾼 표가 필요하다.
2. G₁:G₂ 나눔: 명목 해의 쪽 UA 합을 같게 하는 규칙은 TL rms 1.08e-2 (지금 규칙 1.16e-2). 간단한 규칙을 남겼다.
3. 교차 흐름 (Cross) 배치: 문서는 "두 흐름이 수직, 방향과 무관"이라고만 한다. Simscape 명목 행은 Q_nominal과 같다 (G-G 1000.036 W).
   구간 구조 (3 × 3 칸 또는 한 쪽 병렬 구간)를 탐침으로 확인한 뒤 만든다.
4. TL-G는 Simscape 기록이 없다 (단위 시험의 명목 열만 확인). 벽 열용량 (wall thermal mass) 선택지도 미룸.
