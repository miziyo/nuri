# 058d — 유압 (Hydraulic) 분야와 블록 21개

Codex 사용량 한도 (2026-12-19까지) 동안 사용자 결정 ("그냥 너가 직접해 이 동안", 2026-12-14)에 따라 검수 에이전트가 직접 구현한다. 명세는 결정 기록과 합격 기준으로 남긴다.

유체 묶음 7의 네 번째 작업이다 (사용자 승인 2026-12-14, "예, 시작"). 유압 23개 중 Hydro-Mechanical Converter 2개는 자체 밀도 모델을 써서 058f로 나눈다 (058e는 검출기 수정).

참고:
- `benchmarks/matlab/hydraulic_models.m` (시험 모델), `hydraulic_reference.m` (독립 기준해), `simscape_hydraulic.m` (Simscape 모델).

## 분야와 유체

- 분야 `Hydraulic`: 통과 변수는 부피 유량 q [m³/s], 횡단 변수는 계기 압력 p [Pa]다. Hydraulic Reference는 절점 `ground` (p = 0)다.
- 유체 `HydraulicFluid`: 밀도 ρ (850 kg/m³), 동점성 ν (18e-6 m²/s), 체적 탄성 계수 β (0.8e9 Pa), 갇힌 공기 비 α (0.005). Custom Hydraulic Fluid 블록이 망 안의 한 묶음에 유체를 준다. 블록이 없으면 기본값이다.
- 순간 체적 탄성 계수: p_abs = p + p_atm (p_atm = 101325 Pa, 1 Pa 아래로 내려가지 않게 자름), n = (p_atm / p_abs)^(1/k)일 때 β_inst(p) = β (1 + α n) / (1 + α n β / (k p_abs)). k는 체적실의 비열비 (`k_sh`)다.

## 목표

| Simscape 블록 | Nuri 부품 | CLI `type` | 포트 | CLI 키 |
|---|---|---|---|---|
| Custom Hydraulic Fluid | `CustomHydraulicFluid` | `custom_hydraulic_fluid` | (A) | `density`, `viscosity_kin`, `bulk`, `alpha` |
| Hydraulic Reference | 절점 `ground` | — | — | — |
| Constant Area Hydraulic Orifice | `ConstantAreaHydraulicOrifice` | `constant_area_hydraulic_orifice` | (A, B) | `area`, `C_d`, `lam_spec`, `B_lam`, `Re_cr` |
| Variable Area Hydraulic Orifice | `VariableAreaHydraulicOrifice` | `variable_area_hydraulic_orifice` | (A, B), 입력 넓이 | `C_d`, `min_area`, `lam_spec`, `B_lam`, `Re_cr` |
| Linear Hydraulic Resistance | `LinearHydraulicResistance` | `linear_hydraulic_resistance` | (A, B) | `resistance` |
| Fluid Inertia | `FluidInertia` | `fluid_inertia` | (A, B) | `area`, `length`, `q` |
| Hydraulic Cap | `HydraulicCap` | `hydraulic_cap` | (A) | — |
| Infinite Hydraulic Resistance | `InfiniteHydraulicResistance` | `infinite_hydraulic_resistance` | (A, B) | — |
| Hydraulic Resistive Tube | `HydraulicResistiveTube` | `hydraulic_resistive_tube` | (A, B) | `cs_type`, `d_in`, `area`, `D_h`, `s_factor`, `length`, `length_ad`, `roughness`, `Re_lam`, `Re_turb` |
| Constant Volume Hydraulic Chamber | `ConstantVolumeHydraulicChamber` | `constant_volume_hydraulic_chamber` | (A) | `ch_sp`, `ch_volume`, `d_in`, `length`, `wall_type`, `pr_r_coef`, `time_const`, `k_sh`, `pressure`, `diameter_incr` |
| Variable Hydraulic Chamber | `VariableHydraulicChamber` | `variable_hydraulic_chamber` | (A), 입력 체적 | `V_dead`, `k_sh`, `pressure` |
| Hydraulic Piston Chamber | `HydraulicPistonChamber` | `hydraulic_piston_chamber` | (A), 입력 변위 | `area`, `init_pos`, `or`, `V_dead`, `k_sh`, `pressure` |
| Hydraulic Pressure Source, Hydraulic Constant Pressure Source | `HydraulicPressureSource` | `hydraulic_pressure_source` | (T, P) | `source_type` (`controlled`, `constant`), `commanded_pressure` |
| Hydraulic Flow Rate Source, Hydraulic Constant Flow Rate Source | `HydraulicFlowRateSource` | `hydraulic_flow_rate_source` | (T, P) | `source_type`, `commanded_flow_rate` |
| Hydraulic Mass Flow Rate Source, Hydraulic Constant Mass Flow Rate Source | `HydraulicMassFlowRateSource` | `hydraulic_mass_flow_rate_source` | (T, P) | `source_type`, `commanded_mass_flow` |
| Hydraulic Pressure Sensor | `HydraulicPressureSensor` | `hydraulic_pressure_sensor` | (A, B) | — |
| Hydraulic Flow Rate Sensor | `HydraulicFlowRateSensor` | `hydraulic_flow_rate_sensor` | (A, B) | — |
| Interface (H-IL) | `InterfaceHIL` | `interface_h_il` | (H, IL) | — |

선택 키의 값: `lam_spec`는 `pressure_ratio` (Simscape 1), `reynolds` (2). `cs_type`는 `circular`, `noncircular`. `ch_sp`는 `volume`, `cylinder`. `wall_type`는 `rigid`, `compliant`. `or`는 `positive`, `negative`. 상수 원천과 제어 원천은 `source_type` 하나로 고른다.

## 식 (Simscape R2026a 소스에서 확인, Nuri 기호로 다시 씀)

A에서 B로 흐르는 유량 q, 압력차 Δp = p_A − p_B.

- 조임: q = C_d S √(2/ρ) Δp / (Δp² + p_cr²)^(1/4). 압력 비 방식 p_cr = (p_A + p_B + 2 p_atm)/2 · (1 − B_lam), Reynolds 방식 p_cr = π/4 (Re_cr ν / C_d)² ρ / (2 S). 가변 조임의 넓이는 입력이 S_min보다 크면 입력, 아니면 S_min이다.
- 선형 저항: Δp = R q (R ≥ 0).
- 유체 관성: Δp = ρ L / S · dq/dt. 상태 q (시작값 `q`).
- 막음, 무한 저항: q = 0.
- 저항 관: Re = |q| D_h / (S ν), 층류 Δp = s ν L_e ρ q / (2 D_h² S), 난류 Δp = f L_e ρ q |q| / (2 D_h S²) (Haaland f), L_e = L + L_add. Re_lam과 Re_turb 사이는 u = (Re − Re_lam)/(Re_turb − Re_lam)의 3u² − 2u³으로 잇는다. 원형 단면은 S = π d²/4, D_h = d. 058b Pipe (IL)의 마찰 식에 ṁ = ρ q를 넣은 것과 같다.
- 체적실: 포트로 들어가는 q = V / β_inst(p) · dp/dt. 상태 p (시작값 `pressure`). 이 블록들의 식에는 dV/dt 항이 없다 (Simscape와 같다).
  - 고정 체적: V = `ch_volume`, 또는 원통 V = π d² L / 4.
  - 탄성 벽 (원통만): 상태 Δd (시작값 `diameter_incr`), dΔd/dt = (K p − Δd)/τ, V = π (d + Δd)² L / 4, q = V/β_inst · dp/dt + π (d + Δd) L / 2 · (1 + p/β_inst) · dΔd/dt.
  - 가변 체적: V = V_dead + u (u > 0), 아니면 V_dead.
  - 피스톤: V = max(V_dead + S (x₀ + s u), V_dead), s = +1 (`positive`), −1 (`negative`).
- 원천: 압력 p_P − p_T = 값, 유량 T → P의 q = 값, 질량 유량 q = ṁ/ρ.
- 센서: 압력 y = p_A − p_B. 유량 p_A = p_B, 출력 (q, ρ q).
- H-IL 연결: p_IL = p_H + p_atm (절대 압력), H로 들어간 q는 IL에서 질량 유량 ρ_H q로 나간다.
- 검사: 넓이·길이·체적·밀도·점성·탄성 계수 > 0, 0 ≤ α < 1, 0 < B_lam < 1 (압력 비 방식일 때), Re_cr > 0 (Reynolds 방식일 때), S_min ≥ 0, R ≥ 0, L_add ≥ 0, 거칠기 ≥ 0, Re_turb > Re_lam, K > 0과 τ > 0 (탄성 벽일 때), k ≥ 1 (가변·피스톤 체적실은 k < 2도), x₀ ≥ 0. 쓰지 않는 방식의 매개변수는 검사하지 않는다.

## 범위 밖

- Simscape 유체 블록의 실행 중 압력 검사 (`range_error`, p > −1 atm)와 블록 폐기 예정 경고. ROADMAP 옵션 목록 ⑬에 더한다.
- Hydro-Mechanical Converter 2개: 058f.
- Simscape 대화 상자의 시작값 기본은 "지정 안 함"이다. Nuri는 명시적 시작값 (기본 압력 0 Pa, 관성 유량 0 m³/s)을 쓰고, 시험 모델은 모든 시작값을 지정한다.

## 시험 모델 (`hydraulic_models.m`, fixture `benchmarks/hydraulic_fixtures.jl`)

| 모델 | 구성 | 입력 | 출력 |
|---|---|---|---|
| H1 | 유체 (ρ 870, ν 3e-5, β 1.2e9, α 0.01). 압력 원천 → 유량 센서 → 고정 조임 2e-6 m² (압력 비) → 체적실 1e-4 m³ → 가변 조임 (Reynolds) → 피스톤 체적실 (S 5e-4, x₀ 0.05, V_dead 1e-5) → 선형 저항 2e10 → 접지 | 5e6 + 3e6 sin(4πt) Pa, 넓이 1e-6 + 8e-7 sin(2πt) m², 변위 0.02 sin(3πt) m | q, ρq, p₂, p₃ |
| H2 | 유체 (ρ 880, ν 1.5e-5, β 1e9, α 0.008). 유량 원천 → 탄성 벽 원통 체적실 (d 0.02, L 0.5, K 2e-11, τ 0.02) → 유체 관성 (S 1e-4, L 2, q₀ 2e-4) → 유량 센서 → 저항 관 (d 0.008, L 3, L_add 0.5, 거칠기 2e-5) → 가변 체적실 (V_dead 5e-5) → 고정 조임 2e-5 m² (Reynolds) → 접지 | 유량 2e-4 + 3e-4 sin(2πt) m³/s, 체적 2e-4 + 1e-4 sin(4πt) m³ | q, ρq, p₁, p₃ |
| H3 | 유체 (ρ 900, ν 2e-5, β 1.4e9, α 0.002). 상수 압력 원천 2e6 Pa → 선형 저항 1e10 → 원통 체적실 (d 0.02, L 0.3, 막음, 상수 질량 유량 원천 5e-3 kg/s) → 질량 유량 원천 → n₃ (상수 유량 원천 1e-5 m³/s, n₁과 무한 저항) → H-IL 연결 → IL 체적실 2e-4 m³ (p₀ 3e5 Pa) → IL 층류 누설 (d 1e-3, L 0.5) → IL 저장조 | 질량 유량 2e-3 sin(2πt) kg/s | p₂, p₃, p_IL |

- 모든 모델의 t_end는 1 s, 기록은 201점이다. 모든 블록이 기본값이 아닌 유체를 받는다.
- H2 관의 Reynolds 수는 34 ~ 5302로 층류, 천이, 난류를 모두 지난다.
- 기준해: 망을 손으로 풀어 쓴 상태 방정식 (H1 상태 2개, H2 4개, H3 2개). ode89, RelTol 1e-13.
- 기준해와 Simscape의 차이 (열마다 상대): H1 ≤ 3.5e-10, H2 ≤ 1.7e-9, H3 ≤ 4.5e-10. Simscape 블록 순서를 거꾸로 해도 차이 0, 경고 없음.
- 한 번 확인 (저장소에 넣지 않음): H1 피스톤을 `or = 2`로 바꾸고 변위 입력의 부호를 바꾸면 Simscape 결과가 H1과 같다 (차이 0). H2 관을 비원형 (S 4e-5, D_h 7e-3, s 70)으로 바꾼 모델에서 Nuri와 Simscape의 차이는 2.4e-8이다. Simscape를 RelTol 1e-11, AbsTol 1e-14로 다시 풀면 Nuri DOPRI5 (rtol 1e-12)와의 차이가 4.3e-9, Nuri BDF (rtol 1e-10)와의 차이가 2.7e-9로 줄어든다. 따라서 차이는 Simscape의 적분 오차다.

## 단위 테스트 (`packages/NuriNetwork/test/hydraulic.jl`)

1. 검사 오류 (매개변수 26개, 쓰지 않는 방식의 매개변수는 검사하지 않음, 고정 체적실의 k ≥ 2 허용).
2. 순간 체적 탄성 계수 식과 α = 0일 때 β. 두 조임 방식의 유량 닫힌 식과 사용자 유체.
3. 선형 저항, 층류 관 (양방향), 질량 유량 원천 (q = ṁ/ρ), H-IL 연결 (p_IL = p_H + p_atm, 질량 유량 = IL 층류 누설)의 닫힌 식.
4. 체적실 충전 p(t) = β q t / V, 막힌 피스톤 체적실의 압력 유지, 유체 관성 q(t) = q₀ + Δp S t/(ρ L), 무한 저항.
5. 한계 지점: 가변 조임의 S_min (입력 음수, 같음, 큼), 비원형 관의 층류, 가변 체적실의 V ≤ 0, 음 방향 피스톤과 체적 하한, 양 방향 피스톤, 강체 벽 원통 체적실.
6. 기준해: 3개 모델 × 3방법의 rtol 1e-10 오차 ≤ B1 한계.
7. CLI: 예제 `examples/system/hydraulic.toml` (H2, DOPRI5), H1 사례 글, H3 사례 글, 모든 CLI 키를 기본값이 아닌 값으로 쓴 사례 글이 API와 `==`. 체적실 지름 0과 잘못된 `source_type`는 오류.

## 벤치마크 (`benchmarks/bench_hydraulic.jl`)

줄 `HYDRAULIC <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이>`. 한계는 측정값의 4배를 유효 숫자 1개로 올린 값이다.

B1 (칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| H1 | 2e-5, 2e-7, 9e-10 | 4e-6, 6e-8, 2e-9 | 5e-6, 6e-8, 2e-9 |
| H2 | 4e-6, 2e-7, 7e-9 | 2e-5, 4e-7, 8e-9 | 2e-5, 5e-7, 8e-9 |
| H3 | 5e-6, 4e-8, 3e-10 | 6e-6, 1e-7, 3e-9 | 7e-6, 2e-7, 3e-9 |

B2 (rtol 1e-10, Simscape): H1 2e-9, H2 7e-9, H3 3e-9.
