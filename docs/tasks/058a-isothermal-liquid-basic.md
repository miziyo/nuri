# 058a — 등온 액체 기본 망 (Isothermal Liquid 12개)

Codex 사용량 한도 (2026-12-19까지) 동안 사용자 결정 ("그냥 너가 직접해 이 동안", 2026-12-14)에 따라 검수 에이전트가 직접 구현한다. 명세는 결정 기록과 합격 기준으로 남긴다.

유체 묶음 7의 첫 작업이다. 사용자 승인 (2026-12-14, "예, 시작"): 058a 기본 망 12개, 058b Pipe (IL)와 Liquid Properties Sensor, 058c 기계 변환기 3개, 058d 유압 23개.

참고:
- `benchmarks/matlab/isothermal_liquid_basic_models.m` (시험 모델), `isothermal_liquid_basic_reference.m` (독립 기준해), `simscape_isothermal_liquid_basic.m` (Simscape 모델).

## 목표

| Simscape 블록 | Nuri 부품 | CLI `type` |
|---|---|---|
| Isothermal Liquid Properties (IL) | `IsothermalLiquidPropertiesIL` | `isothermal_liquid_properties_il` |
| Reservoir (IL) | `ReservoirIL` | `reservoir_il` |
| Cap (IL) | `CapIL` | `cap_il` |
| Infinite Flow Resistance (IL) | `InfiniteFlowResistanceIL` | `infinite_flow_resistance_il` |
| Laminar Leakage (IL) | `LaminarLeakageIL` | `laminar_leakage_il` |
| Flow Resistance (IL) | `FlowResistanceIL` | `flow_resistance_il` |
| Local Restriction (IL) | `LocalRestrictionIL` | `local_restriction_il` |
| Constant Volume Chamber (IL) | `ConstantVolumeChamberIL` | `constant_volume_chamber_il` |
| Pressure Source (IL) | `PressureSourceIL` | `pressure_source_il` |
| Flow Rate Source (IL) | `FlowRateSourceIL` | `flow_rate_source_il` |
| Pressure Sensor (IL) | `PressureSensorIL` | `pressure_sensor_il` |
| Flow Rate Sensor (IL) | `FlowRateSensorIL` | `flow_rate_sensor_il` |

CLI 키는 Simscape 매개변수 이름과 같다 (`rho_L_atm`, `beta_L_atm`, `restriction_area`, `Cd`, `p_I` 등). 선택 값은 문자열이다 (`"constant"`, `"linear"`, `"fixed"`, `"variable"`, `"annular"` 등).

## 분야

- 새 분야 `IsothermalLiquid`: 위치량 절대 압력 p [Pa], 흐름량 질량 유량 ṁ [kg/s]. 공칭 압력 101325 Pa.
- 연결 묶음마다 물성 `IsothermalLiquidFluid`를 공유한다. 기존 분야 매개변수 구조 (PB 중력과 같음)를 쓴다. 물성 블록이 없으면 기본값이다.
- 압력은 절대값이므로 기준 절점 (p = 0)에 잇지 않는다.

## 물성 (Simscape R2026a 소스에서 확인, Nuri 기호로 다시 씀)

p는 max(p, p_min)으로 쓴다. r = α/(1 − α).
- 액체 압축 E(p): 상수 탄성 계수 exp((p − p_atm)/β_L) (밀도에서는 인수가 100을 넘으면 e¹⁰⁰(1 + 인수 − 100)), 선형 탄성 계수 (1 + K (p − p_atm)/β_L)^(1/K).
- 녹지 않은 공기 비 θ(p): 용해가 없으면 1. 있으면 p ≤ p_atm에서 1, p ≥ p_c에서 0, 사이는 1 − (3u² − 2u³), u = (p − p_atm)/(p_c − p_atm).
- 밀도: 공기가 없으면 ρ = ρ_L E. 있으면 ρ = (ρ_L + r ρ_g)/(r (p_atm/p)^(1/n) θ + 1/E).
- 체적실의 dρ/dp는 해석 미분이다: S = r (p_atm/p)^(1/n) θ + 1/E에서 dρ/dp = −(ρ_L + r ρ_g) S′/S².
- 검사: ρ_L, β_L, ν, ρ_g, p_min > 0, 0 ≤ α < 1, n ≥ 1, p_atm ≥ p_min. 선형 모델은 K > 0, p_min > p_atm − β_L/K. 용해는 p_c > p_atm.

## 부품 식

- Reservoir: p_A = p_res. 대기 (p_atm), 지정 압력, 입력 압력 max(u, p_min).
- Cap, Infinite Flow Resistance: 유량 0.
- Laminar Leakage: ṁ = G Δp/(ν L). G: 원 π d⁴/128, 고리 π (D⁴ − d⁴ − (D² − d²)²/ln(D/d))/128, 직사각형 w h³/12 (1 − 192 h/(w π⁵) tanh(π w/(2h))), 타원 π (ab)³/(64 (a² + b²)), 정삼각형 s⁴√3/320. 저항 지정: ṁ = ρ̄ Δp/R.
- Flow Resistance: Δp = k ṁ √(ṁ² + ṁ_lam²), k = Δp_nom/ṁ_nom², ṁ_lam = (층류 비) ṁ_nom.
- Local Restriction: ṁ = Δp/(Δp² + Δp_c²)^(1/4) · √(2ρ̄/(λ(1 − r²))) C_d S, Δp_c = π/4 · ρ̄/(2S) · (Re_c ν/C_d)², r = S/A_port, 압력 회복 λ. 고정 면적 또는 입력 면적 (S_min~S_max로 자름).
- Constant Volume Chamber: 상태 p, V (dρ/dp) dp/dt = ṁ.
- Pressure Source: p_B − p_A = 값 (상수 또는 입력).
- Flow Rate Source: 질량 유량 ṁ_A = 값, 또는 부피 유량 V로 V ≥ 0이면 ṁ_A = V ρ(p_B), 아니면 V ρ(p_A).
- Pressure Sensor: 압력 차 (두 포트), 절대 압력, 게이지 압력 (한 포트).
- Flow Rate Sensor: p_A = p_B, 출력 ṁ, ṁ/ρ(p_A), 또는 둘 다.

## 범위 밖 (ROADMAP 옵션 목록 ⑫)

- 압력이 p_min 아래로 내려갈 때의 오류 (`properties_range_check`). Nuri는 p_min에서 물성을 계산하고 멈추지 않는다.
- 체적실 두 개를 저항 없이 직접 잇는 망 (가변 비율 종속 상태).

## 시험 모델 (`isothermal_liquid_basic_models.m`, fixture `benchmarks/isothermal_liquid_basic_fixtures.jl`)

| 모델 | 구성 | 입력 | t_end [s] | 출력 |
|---|---|---|---|---|
| I1 | 기본 물성. 대기 저장조 → 압력 원천 → 유량 센서 → 고정 국부 조임 (1e-5 m²) → 체적실 1e-3 m³ → 유동 저항, 원형 층류 누설, 무한 저항 → 대기 저장조. 체적실에 막음과 절대 압력 센서 | 압력 6e5 + 5e5 sin(2πt) Pa | 2 | ṁ, 부피 유량, p3 |
| I2 | 물성 블록 (ρ_L 850, β_L 1.5e9, 선형 K 6, ν 4e-5, 공기 1 %, n 1.4, 용해 p_c 2e6). 지정 저장조 2e5 Pa → 부피 유량 원천 → 부피 유량 센서 → 체적실 2e-4 m³ → 가변 국부 조임 (포트 면적 1e-5, 압력 회복) → 입력 압력 저장조. 고리 누설, 저항 지정 누설, 상수 질량 유량 원천, 게이지와 압력 차 센서 | 부피 유량 2e-5 sin(πt) m³/s, 면적 2e-6 + 1.5e-6 sin(2πt) m², 압력 1.5e5 + 5e4 sin(πt) Pa | 3 | 부피 유량, 게이지 압력, 압력 차 |

- I2는 유량 방향이 바뀌고, 체적실 압력이 대기압 아래와 위를 지나고, 면적 자르기가 작동한다.
- 기준해: 체적실 압력 하나의 ODE. 다른 절점 압력은 원천과 저장조로 정해지고, 유동 저항은 ṁ²의 2차식으로 닫힌 식이다. ode89, RelTol 1e-13.

## 단위 테스트 (`packages/NuriNetwork/test/isothermal_liquid_basic.jl`)

1. 검사 오류 (물성과 부품 11개, 지정 저장조 압력 < p_min).
2. 밀도: 공기 없는 두 모델의 닫힌 식, 대기압의 (1 − α)ρ_L + αρ_g, p_min 아래 자르기, 지수 연장, dρ/dp와 중심 차분.
3. 정상 유량: 원형·저항 지정 누설, 유동 저항, 국부 조임, 부피 유량 원천, 게이지·압력 차 센서, 입력 압력 자르기의 닫힌 식.
4. 질량 보존: 일정 질량 유량을 받는 체적실에서 V (ρ(p(t)) − ρ(p₀)) = ṁ t (측정 2.9e-12 kg, 한계 2e-11).
5. 물성 전파 (저항 건너편 부품도 물성 블록의 밀도를 씀)와 출처 충돌 오류.
6. 기준해: 2개 모델 × 3방법의 rtol 1e-10 오차 ≤ B1 한계.
7. CLI: 예제 `examples/system/isothermal_liquid_basic.toml` (I2)와 I1 사례 글이 API와 `==`. 부피 0과 잘못된 조임 형식은 오류.

## 벤치마크 (`benchmarks/bench_isothermal_liquid_basic.jl`)

줄 `ISOTHERMAL_LIQUID_BASIC <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이>`. 한계는 측정값의 4배를 유효 숫자 1개로 올린 값이다.

B1 (칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| I1 | 6e-5, 7e-7, 6e-9 | 1e-5, 3e-7, 6e-9 | 9e-6, 1e-7, 5e-9 |
| I2 | 3e-4, 5e-6, 2e-8 | 2e-5, 3e-7, 7e-9 | 2e-5, 3e-7, 7e-9 |

B2 (rtol 1e-10, Simscape): I1 9e-9, I2 2e-8.

측정 (rtol 1e-6, 1e-8, 1e-10; Simscape):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| I1 | 1.3e-5, 1.7e-7, 1.4e-9; 2.1e-9 | 2.4e-6, 7.4e-8, 1.3e-9; 7.7e-10 | 2.2e-6, 2.4e-8, 1.2e-9; 6.0e-10 |
| I2 | 5.8e-5, 1.2e-6, 4.1e-9; 4.3e-9 | 3.2e-6, 6.9e-8, 1.6e-9; 1.1e-9 | 3.3e-6, 5.1e-8, 1.6e-9; 8.8e-10 |

- 기준해와 Simscape (ode15s, RelTol 1e-10)의 차이 (열마다 상대): I1 8.2e-10, 8.2e-10, 6.9e-10. I2 1.9e-11, 1.4e-9, 1.9e-9. 블록 순서를 거꾸로 해도 차이 0, 경고 없음.

## 합격 기준

1. 단위 테스트 1~7과 B1, B2가 통과한다.
2. 전체 테스트와 전체 벤치마크가 통과하고, 기존 벤치마크 출력 (실행 시간 제외)이 바뀌지 않는다. 바뀐 출력은 새 줄 `ISOTHERMAL_LIQUID_BASIC`와 새 예제의 구조 줄뿐이다.
