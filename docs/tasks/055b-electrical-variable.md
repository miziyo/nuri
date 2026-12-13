# 055b — 전기 블록 5개: Switch, Variable Resistor, Memristor, Mutual Inductor, Thermal Resistor

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표와 "남은 Foundation 블록 순서", `docs/tasks/055a-electrical-twoports.md`(같은 묶음의 앞 작업: 형식, 벤치마크, 속도 측정), `docs/tasks/017b-electrical-network.md`(회로망 미지수와 식, 부품 인터페이스), `packages/NuriNetwork/src/component_interface.jl`(모드, 감시 함수, `settled_mode`, `momentum_states`), `packages/NuriNetwork/src/local_view.jl`(조립 도우미), `packages/NuriNetwork/src/diodes.jl`(모드 부품의 본보기), `packages/NuriNetwork/src/variable_efficiency_gear.jl`(입력 문턱 모드와 `settled_mode`의 본보기), `packages/NuriNetwork/src/magnetic_elements.jl`(`VariableReluctance`: 입력으로 계수가 바뀌는 부품), `packages/NuriNetwork/src/electrical_passive.jl`(`Inductor`), `packages/NuriNetwork/src/thermal_elements.jl`(`ThermalMass`: 온도 상태를 절점에 묶는 본보기), `packages/NuriNetwork/src/electrical_twoports.jl`, `packages/NuriNetwork/src/network_case.jl`(CLI 키 표, `parameterization` 문자열 변환), `benchmarks/electrical_twoports_fixtures.jl`, `benchmarks/bench_electrical_twoports.jl`, `benchmarks/compare/electrical_twoports_work_precision.jl`(fixture, 벤치마크, 속도 측정 형식)를 읽는다.

참고 (시제품은 코드 규칙을 따르지 않는다. 동작은 이 명세의 글을 따른다):
- `prototypes/055b-electrical/components.jl`: 시제품 부품 5개 (해석적 Jacobian 포함).
- `prototypes/055b-electrical/circuits.jl`: 시험 회로 C1~C5와 기준해.
- `prototypes/055b-electrical/measure.jl`: 오차 측정. `prototypes/055b-electrical/write_reference.jl`: 기준해 CSV 쓰기.
- `benchmarks/matlab/simscape_electrical_variable.m`: Simscape 시험 회로. `benchmarks/matlab/simscape_electrical_variable_timing.m`: Simscape 속도 측정.
- `benchmarks/data/simscape_electrical_variable_C*.csv` (Simscape 결과), `benchmarks/data/electrical_variable_reference_C*.csv` (기준해, 시제품 `write_reference.jl`로 씀).

이 명세에 쓰지 않은 017b~055a의 규칙은 그대로 둔다.

## 목표

Simscape Foundation 전기 블록 중 남은 다섯 개를 만든다. 이것으로 Foundation 전기 블록 17개가 끝난다 (2026-12-13 사용자 결정: 남은 Foundation 블록을 순서대로, ① 전기 묶음).

| Simscape 블록 | Nuri 부품 | CLI `type` |
|---|---|---|
| Switch | `ElectricalSwitch` | `switch` |
| Variable Resistor | `VariableResistor` | `variable_resistor` |
| Memristor | `Memristor` | `memristor` |
| Mutual Inductor | `MutualInductor` | `mutual_inductor` |
| Thermal Resistor | `ElectricalThermalResistor` | `thermal_resistor` |

`NuriSystem`에 신호 블록 `Switch`가 이미 있어서 전기 부품 이름은 `ElectricalSwitch`다. 같은 이유로 `NuriSystem`에 열 격자 부품 `ThermalResistor`가 이미 있어서 (두 패키지를 함께 쓰는 `benchmarks/system_speed_models.jl`이 모듈명 없이 쓴다) 전기 부품 이름은 `ElectricalThermalResistor`다. CLI `type` "switch"는 회로망 부품 표 (`[[block.component]]`) 안의 이름이라 시스템 블록 표와 겹치지 않는다.

## 배경: 부품 식

흐름량 q는 포트에서 부품 안으로 들어가는 쪽이 양이다. 전압 v = e₊ − e₋, 전류 i는 + 포트로 들어가 − 포트로 나가는 전류다. 식은 Simscape R2026a Foundation 블록의 지배식과 같다 (검수 에이전트가 원본을 읽고 확인, 시험 회로로 Simscape와 비교).

1. **Switch** `ElectricalSwitch(; closed_resistance_Ohm=0.01, open_conductance_S=1e-8, threshold=0.5)`, 포트 (+, −), 입력 하나 (제어 신호 v_T, 무차원).
   - 모드 1 (닫힘): v_T > 문턱. v = R_closed i, 즉 i = v/R_closed.
   - 모드 0 (열림): 그 밖 (v_T = 문턱 포함). i = G_open v.
   - 두 모드 모두 컨덕턴스 꼴 i = G v로 조립한다 (`stamp_conductance!`). 내부 미지수 없음. 각 모드에서 Jacobian이 일정하므로 `is_linear` = true.
   - 감시 함수 하나 g = v_T − 문턱, 방향 0 (양쪽). `next_mode` = 1 − 모드. `settled_mode`는 입력으로 모드를 정한다 (v_T > 문턱이면 1, 아니면 0). `initial_mode` = 0.
2. **Variable Resistor** `VariableResistor(; minimum_resistance_Ohm=0)`, 포트 (+, −), 입력 하나 (저항 R [Ω]).
   - 모드 1: R > R_min. v − R i = 0.
   - 모드 0: 그 밖. v − R_min i = 0.
   - 내부 미지수 i 하나 (R = 0도 풀리도록 전류를 미지수로 둔다). 흐름량 q₊ = i, q₋ = −i. 계수가 입력에 따라 바뀌므로 `is_linear` = false (`VariableReluctance`와 같다).
   - 감시 함수 g = R − R_min, 방향 0. `next_mode` = 1 − 모드. `settled_mode`는 입력으로 정한다. `initial_mode` = 1.
   - Simscape의 열 포트 옵션 (`thermalEnable`)은 범위 밖이다 (ROADMAP 옵션 목록 ④).
3. **Memristor** `Memristor(; resistance_a_Ohm=1, resistance_b_Ohm=100, transition_charge_C=0.01, initial_fraction=0, window_exponent=2)`, 포트 (+, −).
   - 상태 ξ (A 상태 비율, 무차원, 처음 값 initial_fraction), 내부 미지수 i 하나.
   - 식 v − M(ξ) i = 0, M(ξ) = ξ R_a + (1 − ξ) R_b [Ω].
   - 상태 미분 dξ/dt = (i/Q₀) F_clip(ξ, i).
   - F_clip = (F_g + F_l)/2 + (F_g − F_l)/2 · tanh(i/ε₂).
   - F_g = 1 − (1 − ξ − √(ξ² + 4ε₁²))^(2p), F_l = 1 − (ξ − √((1 − ξ)² + 4ε₁²))^(2p). p는 window_exponent.
   - ε₁ = 1e-4 (무차원), ε₂ = 1e-6 A. Simscape의 내부 고정값이다. 공개 매개변수로 만들지 않는다 (상수로 둔다).
   - `is_linear` = false (계수 M이 상태에 따라 바뀐다). 조립 Jacobian (∂F/∂z)은 해석적으로 쓴다: 식 행의 i 열은 −M(ξ).
4. **Mutual Inductor** `MutualInductor(; L1_H=10, L2_H=0.1, coupling=0.9, initial_current_1_A=0, initial_current_2_A=0)`, 포트 (1+, 1−, 2+, 2−).
   - 상태 i₁, i₂ (각 쌍의 + 포트로 들어가는 전류 [A]). 내부 미지수 없음.
   - 흐름량 q₁₊ = i₁, q₁₋ = −i₁, q₂₊ = i₂, q₂₋ = −i₂.
   - v₁ = L₁ di₁/dt + M di₂/dt, v₂ = M di₁/dt + L₂ di₂/dt, M = k √(L₁ L₂).
   - 상태 미분은 2×2 연립식을 푼 값이다: D = L₁L₂ − M², di₁/dt = (L₂ v₁ − M v₂)/D, di₂/dt = (L₁ v₂ − M v₁)/D.
   - `Inductor`와 달리 병렬 컨덕턴스가 없다 (Simscape 원본에 없다). 완전 결합 (`perfectCoupling`)은 범위 밖이다 (옵션 목록 ④).
5. **Thermal Resistor** `ElectricalThermalResistor(; nominal_resistance_Ohm=1, reference_temperature_K=298.15, temperature_coefficient_1_K=50e-6, parameterization=:time_constant, time_constant_s=10, dissipation_factor_W_K=1e-3, mass_kg=2.6316e-5, specific_heat_J_kg_K=380, initial_temperature_K=300)`, 포트 (+, −, H). H는 열 포트다.
   - 열 용량 mc [J/K]: `parameterization` = `:time_constant`이면 mc = τ K_d, `:mass`이면 mc = m c_p. 쓰지 않는 쪽의 인수도 검사한다 (아래 검사).
   - 상태 T [K] (처음 값 initial_temperature_K). 내부 미지수 i (전류)와 Q (H에서 부품으로 들어오는 열유량 [W]).
   - R_dem = R₀ (1 + α (T − T₀)). 모드 1: R_dem > 0, R = R_dem. 모드 0: R = 0.
   - 식 1: v − R i = 0. 식 2: e_H − T = 0 (온도 상태를 H 절점에 묶는다. `ThermalMass`와 같다).
   - 흐름량 q₊ = i, q₋ = −i, q_H = Q.
   - 상태 미분 mc dT/dt = Q + R i².
   - 감시 함수 g = R_dem, 방향 0. `next_mode` = 1 − 모드. `settled_mode`는 상태 T로 정한다. `initial_mode` = 1. `momentum_states` = (1,) (`ThermalMass`와 같다). `is_linear` = false.

조립 Jacobian은 모두 해석적으로 쓴다 (시제품과 같다). 다섯 부품 모두 `has_state_dependent_coefficients`는 기본값 (false)을 그대로 둔다 (시제품과 같다). 이 플래그는 종속 상태 축소 (019)에서만 쓰이고, 시험 회로 C1~C5에는 종속 상태가 없다.

## 구현할 것

1. 새 파일 `packages/NuriNetwork/src/electrical_switching.jl` (1, 2), `electrical_nonlinear_elements.jl` (3, 5), `electrical_mutual_inductor.jl` (4). 주 파일에 `include`와 `export`를 더한다.
2. 각 부품의 docstring에 위 식, 포트 순서, 단위, 모드를 쓴다.
3. 검사 (`ArgumentError`). 모든 수는 NaN이 아니고 유한하다.
   - Switch: R_closed > 0, G_open > 0 (Simscape assert), 문턱은 유한한 수.
   - Variable Resistor: R_min ≥ 0.
   - Memristor: R_a > 0, R_b > 0, Q₀ > 0, 0 ≤ initial_fraction ≤ 1, window_exponent는 양의 정수 (정수 값인 실수 2.0도 받는다).
   - Mutual Inductor: L₁ > 0, L₂ > 0, |k| < 1. 처음 전류는 유한한 수.
   - Thermal Resistor: R₀ > 0, T₀ > 0, α는 유한한 수, τ > 0, K_d > 0, m > 0, c_p > 0, initial_temperature_K > 0, `parameterization`은 `:time_constant` 또는 `:mass`.
4. CLI (`network_case.jl`): 위 표의 `type`. 키는 Simscape 매개변수 이름이다. 입력이 있는 부품 (Switch, Variable Resistor)은 기존 입력 번호 규칙 (회로망의 입력은 부품을 더한 순서)을 따른다.

   | type | 키 → 인수 |
   |---|---|
   | `switch` | `R_closed` → closed_resistance_Ohm, `G_open` → open_conductance_S, `Threshold` → threshold |
   | `variable_resistor` | `Rmin` → minimum_resistance_Ohm |
   | `memristor` | `Ra` → resistance_a_Ohm, `Rb` → resistance_b_Ohm, `Q0` → transition_charge_C, `x0` → initial_fraction, `pwindow` → window_exponent |
   | `mutual_inductor` | `L1` → L1_H, `L2` → L2_H, `k` → coupling, `i1` → initial_current_1_A, `i2` → initial_current_2_A |
   | `thermal_resistor` | `R0` → nominal_resistance_Ohm, `T0` → reference_temperature_K, `alpha` → temperature_coefficient_1_K, `thermalMassParameterization` → parameterization (문자열 "time_constant" 또는 "mass", 기존 `parameterization` 문자열 변환을 쓴다), `tc` → time_constant_s, `K_d` → dissipation_factor_W_K, `mass` → mass_kg, `cp` → specific_heat_J_kg_K, `T` → initial_temperature_K |

5. 예제 `examples/system/switched_rc.toml`: 시험 회로 C1 (아래). 회로망 블록 이름 "net", 제어 신호 블록 이름 "vT" (`sine_wave`, amplitude 1, bias 0, 주파수 50 Hz), 연결 "vT:1" → "net:1". method "bdf", rtol 1e-8, atol 1e-11, t_end 0.04, n_steps 100. 부품 이름과 순서는 C1 표와 같다.
6. `benchmarks/bench_system_speed.jl`의 별도 난수열 예제 이름 목록 (지금 "rack_and_pinion" … "dc_motor")에 "switched_rc"를 더한다.
7. fixture `benchmarks/electrical_variable_fixtures.jl` (모듈 `ElectricalVariableFixtures`): 회로 C1~C5의 회로망과 시스템 (C1, C2는 사인 신호 블록과 연결 포함), 끝 시각, Simscape CSV와 기준해 CSV 읽기, 상대 오차, 부품별 한계 표.
8. 벤치마크 `benchmarks/bench_electrical_variable.jl`, 속도 측정 `benchmarks/compare/electrical_variable_work_precision.jl` (C1, C2, C3, C5. `electrical_twoports_work_precision.jl`과 같은 형식과 rtol 격자 m = 4, 6, …, 48. 정확도는 기준해 CSV로 잰다), `benchmarks/compare/alternating_timing.jl`에 측정 "electrical_variable" (matlab_function `simscape_electrical_variable_timing`, 쌍 dopri5/ode45, bdf/ode15s, ndf/ode15s, report_only 없음)을 더한다. 머리 주석의 측정 이름 목록에도 더한다.

## 시험 회로 (2026-12-13, 시제품 `circuits.jl`, Simscape `simscape_electrical_variable.m`)

절점 "ground"는 e = 0이다. 커패시터는 r = 0, g = 0, 처음 전압 0. 출력은 회로망 블록의 출력 순서 (센서를 더한 순서)다. 기록 시각 101개 (n_steps = 100). 사인 신호는 `SineWave` (y = 진폭 sin(2π f t) + 바이어스)를 회로망 입력 1에 연결한다.

| 회로 | 부품 (이름: 부품, 절점) | 입력 | t_end [s] | 출력 | 기준해 |
|---|---|---|---|---|---|
| C1 Switch | Vs: DC 10 V (s, ground); R: 100 Ω (s, a); I: 전류 센서 (a, b); SW: Switch 기본값 (b, c); C: 10 µF (c, ground); RL: 1 kΩ (c, ground); V: 전압 센서 (c, ground) | v_T = sin(2π 50 t) | 0.04 | i, v_c | 구간별 지수해. 닫힘 구간 ωt mod 2π ∈ (π/6, 5π/6). 구간마다 G = 1/(R + R_closed) 또는 1/(R + 1/G_open), C v′ = G (V − v) − v/R_L. i = G (V − v) |
| C2 Variable Resistor | Vs: DC 1 V (s, ground); I: 전류 센서 (s, a); RV: Variable Resistor R_min 10 Ω (a, c); C: 10 µF (c, ground); V: 전압 센서 (c, ground) | R = 50 + 100 sin(2π 100 t) [Ω] | 0.02 | i, v_c | R_eff = max(R, R_min). v_c = V (1 − exp(−Φ/C)), Φ(t) = ∫₀ᵗ ds/R_eff(s). Φ는 자름 경계 (sin = −0.4)로 나눈 구간마다 Gauss–Legendre 20점 × 64조각으로 적분한다. i = (V − v_c)/R_eff |
| C3 Memristor | Is: AC Current Source 진폭 10 mA, 1 Hz, 위상 0 (a, ground); M: Memristor 기본값, initial_fraction 0.5 (a, ground); V: 전압 센서 (a, ground) | 없음 | 2 | v | 전류 i(t) = 0.01 sin(2π t)는 알려져 있다. 스칼라 식 dξ/dt = (i/Q₀) F_clip(ξ, i)를 고정 걸음 RK4 (h = 1e-6 s)로 풀고 v = i M(ξ). h를 2e-6, 5e-7로 바꾸면 v의 상대 차이 ≤ 8e-12. ξ는 0.5에서 0.81까지 움직인다 |
| C4 Mutual Inductor | Vs: DC 1 V (s, ground); R1: 10 Ω (s, a); I1: 전류 센서 (a, b); MI: L₁ 10 mH, L₂ 4 mH, k 0.9 (b, ground, c, ground); I2: 전류 센서 (d, c); R2: 5 Ω (d, ground) | 없음 | 5e-3 | i₁, i₂ | L [i₁, i₂]′ = [V − R₁ i₁, −R₂ i₂]. x(t) = x_∞ + exp(A t)(x(0) − x_∞), A = −L⁻¹ diag(R₁, R₂), x_∞ = [V/R₁, 0] |
| C5 Thermal Resistor | Vs: DC 1 V (s, ground); I: 전류 센서 (s, a); RT: R₀ 10 Ω, α 4e-3 1/K, 나머지 기본값 (a, ground, h); INS: PerfectInsulator (h); T: TemperatureSensor (h, ground) | 없음 | 10 | i, T | u = 1 + α (T − T₀)에서 u² = u₀² + 2 α V² t/(R₀ mc), mc = 0.01 J/K. T = T₀ + (u − 1)/α, i = V/(R₀ u) |

Simscape 쪽은 같은 회로다 (포트 배치는 `simscape_electrical_variable.m` 머리 주석). 제어 신호는 PS Sine Wave다. 커패시터 전압, 상호 인덕터 전류, 열 저항 온도의 처음 값을 우선순위 High로 둔다. 사건 시각: C1의 전환 시각은 해석해 (π/6 + 2πk)/ω, (5π/6 + 2πk)/ω와 시제품에서 1e-12 s 안이다 (4개). C2는 sin(ωt) = −0.4인 4개다.

## 단위 테스트 (`packages/NuriNetwork/test/electrical_variable.jl`, `runtests.jl`에 더한다)

1. 검사 오류: Switch R_closed 0, G_open 0, 문턱 NaN; Variable Resistor R_min −1; Memristor R_a 0, Q₀ −1, initial_fraction 1.5, window_exponent 0, window_exponent 1.5; Mutual Inductor L₁ 0, k 1, k −1; Thermal Resistor R₀ 0, T₀ 0, τ 0, `parameterization` `:other`, initial_temperature_K Inf. 오류가 아닌 것: 모든 기본값, Variable Resistor R_min 0, Memristor initial_fraction 0과 1, window_exponent 2.0, Mutual Inductor k −0.5, Thermal Resistor α −1e-3.
2. 구조: `component_internals`, `component_states`, `component_inputs`, `component_guards`, `port_domains`, `is_linear`가 "배경"과 같다 (Switch 0, 0, 1, 1, (Electrical ×2), true; Variable Resistor 1, 0, 1, 1, false; Memristor 1, 1, 0, 0, false; Mutual Inductor 0, 2, 0, 0, (Electrical ×4), true; Thermal Resistor 2, 1, 0, 1, (Electrical, Electrical, Thermal), false). Thermal Resistor 열 용량: 기본값에서 `:time_constant`는 mc = τ K_d = 0.01 J/K, `:mass`는 mc = m c_p = 2.6316e-5 × 380 = 0.01000008 J/K (각각 차이 ≤ 1e-12 상대).
3. Jacobian: 부품마다 무작위 점 (난수열 `MersenneTwister(57)`, 위치량, 내부 미지수, 상태 각 [−2, 2], 온도 상태와 H 위치량은 [250, 350], Memristor ξ는 [0, 1], 입력은 [0, 2])에서, 모드마다 해석적 Jacobian이 중앙 차분 (간격 1e-6)과 1e-8 · max(1, |원소|) 안이다.
4. 기준해: C1~C5 × DOPRI5, BDF, NDF (rtol 1e-10, atol 1e-13)의 상대 오차 ≤ 아래 B1의 rtol 1e-10 한계.
5. 희소·조밀: C1~C5를 `linear_solver=:sparse`와 `:dense`로 풀면 (BDF rtol 1e-10) 출력 차이 ≤ 1e-10 · max(1, 최대 크기).
6. 사건: C1과 C2 (BDF와 DOPRI5, rtol 1e-10)의 `result.events`가 각각 4개이고, 시각이 위 해석 시각과 1e-9 s 안이다.
7. 모드 경계:
   - Switch: 입력이 문턱과 같으면 `settled_mode` = 0, 문턱 + 1e-12이면 1.
   - Variable Resistor: R_min = 0이고 입력 R = 0으로 고정한 회로 (DC 1 V, 직렬 10 Ω, Variable Resistor, 접지)에서 전류가 0.1 A (차이 ≤ 1e-12), Variable Resistor 전압이 0 (|v| ≤ 1e-12). 입력 R = 5 (R_min 10)이면 전류 1/20 A.
   - Thermal Resistor: α = −0.01 1/K, T₀ 298.15, 처음 온도 400 K이면 R_dem < 0이라 `settled_mode` = 0이고, H에 `PerfectInsulator`를 달고 1 V를 걸면 전압 0 (|v| ≤ 1e-12)이며 직렬 10 Ω의 전류 0.1 A.
8. Memristor 포화: DC 전류원 10 mA (a, ground)와 Memristor (기본값, initial_fraction 0.5) (a, ground)의 회로에서 (C3과 같은 방향: 전류가 절점 a에서 Memristor의 + 포트로 들어가 i > 0, ξ가 커진다) 5 s 동안 흘리면 (BDF rtol 1e-8) 끝 전압 v = 0.01 M(ξ)에서 얻은 ξ가 0.99 이상 1 + 1e-9 이하다 (i > 0에서 창 함수 F_g의 영점은 ξ = 1 − ε₁² = 0.99999999다. 위 식 그대로 쓴다. ε₁ 때문에 F_g(1) ≈ −8e-8이라 ξ는 1을 넘지 않고 이 영점에 다가간다. 시제품: 5 s 뒤 ξ = 1 − 9.87e-9).
9. 할당: 5개 부품의 `evaluate!`, `state_derivatives!`, `guards!`가 한 번 부른 뒤 `@allocated == 0`이다 (055a 테스트 7과 같은 방식).
10. CLI: `examples/system/switched_rc.toml`이 fixture C1 (BDF rtol 1e-8, atol 1e-11)과 `==`. 위 키 표의 키마다 API 부품과 같은 결과 (C2~C5를 사례 글로 만들어 BDF rtol 1e-8로 비교. C5는 `thermalMassParameterization = "mass"`와 `mass`, `cp`로도 만든다). 오류: `switch`의 `G_open = 0`, `mutual_inductor`의 `k = 1`, `thermal_resistor`의 `thermalMassParameterization = "other"`.

## 기존 테스트 변경

없음. 새 예제 "switched_rc"는 예제 디렉터리를 도는 기존 테스트 세 개 (`packages/NuriNetwork/test/sparse_network.jl`의 예제 경로 비교, `packages/NuriSystem/test/system_speed.jl`의 "희소와 밀집 BDF 끝 값", `benchmarks/bench_system_speed.jl`의 예제 구조)에 들어간다. 셋 다 통과해야 한다. 통과하지 않으면 고치지 말고 보고서의 "질문"에 적는다.

## 벤치마크 (`benchmarks/bench_electrical_variable.jl`)

줄 `ELECTRICAL_VARIABLE <회로> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이>`. simscape 칸은 rtol 1e-10 줄에만 쓰고, 다른 줄은 `-`. 상대 오차는 055a와 같다 (출력 열마다 max |차이| / max |기준|의 최대).

| 검사 | 판정 |
|---|---|
| B1 기준해 | 5개 회로 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 `simscape_electrical_variable_<회로>.csv`의 상대 차이 (Simscape 열 크기로 나눔) ≤ 아래 표 |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 회로 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| C1 | 5e-7, 6e-9, 6e-11 | 9e-6, 2e-7, 3e-9 | 2e-5, 2e-7, 3e-9 |
| C2 | 2e-5, 9e-8, 1e-9 | 8e-6, 3e-7, 7e-9 | 1e-5, 3e-7, 7e-9 |
| C3 | 3e-5, 7e-8, 2e-9 | 3e-5, 7e-7, 2e-8 | 5e-5, 6e-7, 3e-8 |
| C4 | 4e-6, 5e-9, 6e-11 | 4e-6, 1e-7, 3e-9 | 5e-6, 1e-7, 3e-9 |
| C5 | 1e-13, 1e-13, 1e-13 | 5e-6, 4e-8, 2e-9 | 3e-6, 4e-8, 2e-9 |

C5의 DOPRI5 오차가 반올림 수준인 것은 실제 값이다: 해의 변화 시간 척도 (약 1/0.04 = 25 s)가 출력 간격 0.1 s보다 훨씬 길어서, 출력 간격으로 제한된 걸음의 국소 오차가 (0.1 × 0.04)⁶ 크기다. 한계 1e-13은 반올림 여유다.

시제품 측정 (`measure.jl`):

| 회로 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| C1 | 1.42e-07, 1.67e-09, 1.80e-11 | 2.83e-06, 3.48e-08, 8.69e-10 | 3.37e-06, 3.60e-08, 8.70e-10 |
| C2 | 5.47e-06, 2.76e-08, 3.25e-10 | 2.59e-06, 9.36e-08, 2.08e-09 | 3.30e-06, 9.42e-08, 2.07e-09 |
| C3 | 8.44e-06, 2.21e-08, 3.49e-10 | 8.84e-06, 2.16e-07, 6.57e-09 | 1.37e-05, 1.87e-07, 6.92e-09 |
| C4 | 1.27e-06, 1.61e-09, 1.69e-11 | 1.18e-06, 3.10e-08, 7.72e-10 | 1.38e-06, 3.12e-08, 7.72e-10 |
| C5 | 1.54e-15, 1.54e-15, 1.26e-15 | 1.38e-06, 1.09e-08, 4.02e-10 | 8.01e-07, 1.12e-08, 4.79e-10 |

B2 한계 (rtol 1e-10 세 방법의 최대 × 3, 유효 숫자 1개로 올림. 모든 방법에 같은 한계):

| 회로 | 한계 | 측정 (DOPRI5, BDF, NDF) |
|---|---|---|
| C1 | 3e-9 | 7.53e-10, 5.67e-10, 7.99e-10 |
| C2 | 5e-9 | 5.30e-10, 1.49e-9, 1.48e-9 |
| C3 | 3e-8 | 1.11e-9, 6.79e-9, 7.15e-9 |
| C4 | 3e-9 | 7.14e-10, 3.60e-10, 3.06e-10 |
| C5 | 2e-9 | 4.71e-10, 5.26e-10, 5.86e-10 |

Simscape와 기준해의 차이는 C1 7.7e-10, C2 5.9e-10, C3 7.8e-10, C4 7.3e-10, C5 4.7e-10이다 (Simscape ode15s rtol 1e-10).

## 속도 (보고만, 2026-12-13 사용자 결정)

검수 에이전트가 `alternating_timing.jl electrical_variable`로 잰다. Simscape보다 느린 점이 있어도 병합을 막지 않고 ROADMAP 개선 목록에 적는다. Simscape 측정은 검수 에이전트가 이미 돌렸다 (`benchmarks/data/simscape_electrical_variable_timing.csv`, 120줄, 실패 0).

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~10, 벤치마크 B1, B2 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다).
3. 루트 `Pkg.test()` 통과.
4. `electrical_variable_work_precision.jl`이 CSV를 쓴다 (4 회로 × 3 방법 × 23 rtol = 276줄 + 머리줄 1 = 277줄). 극소 rtol에서 풀이기가 멈춘 점은 055a처럼 `NaN`으로 기록하고 보고서에 적는다.

## 범위 밖

- 옵션 (ROADMAP 옵션 목록 ④): Variable Resistor의 열 포트 (`thermalEnable`), Mutual Inductor의 완전 결합 (`perfectCoupling`).
- 블록의 열 손실 출력 (`powerExternalThermal`, `power_dissipated`)과 저장 에너지 같은 기록 변수.
- Memristor의 ε₁, ε₂를 공개 매개변수로 만드는 것.
- Memristor, Thermal Resistor가 종속 상태 축소 (019, 예: 인덕터 직렬 연결)에 들어가는 회로의 시험.

## 결정 이유

| 결정 | 이유 | 근거 |
|---|---|---|
| Switch와 Variable Resistor를 모드로 둠 | Simscape 원본이 `if` 식이라 문턱에서 식이 바뀐다. 꺾인 법칙은 감시 함수로 경계를 잡는다 | 기억 "mode-wise smooth laws" (025), `SimpleGearVariableEfficiency`의 입력 문턱 모드 |
| Variable Resistor와 Thermal Resistor는 전류를 내부 미지수로 둠 | R = 0 (Variable Resistor R_min 0, Thermal Resistor 자름)에서도 v − R i = 0이 풀린다. 컨덕턴스 꼴 i = v/R은 R = 0에서 나뉜다 | 시험 7 |
| Switch는 컨덕턴스 꼴 | Simscape가 R_closed > 0, G_open > 0을 검사하므로 두 모드 모두 i = G v로 쓸 수 있고 미지수가 줄어든다 | Foundation 원본의 assert |
| Thermal Resistor의 R_dem ≤ 0 자름을 모드로 둠 | 같은 꺾인 법칙 규칙. α < 0이고 온도가 높을 때만 닿는다 | 시험 7 |
| Memristor 기준해는 스칼라 식의 독립 적분 | 창 함수가 비선형이라 닫힌 해가 없다. 전류원 회로에서는 전류가 알려진 시간 함수라 ξ의 식 하나만 적분하면 된다. Nuri 조립과 독립이다 | 걸음 절반 비교 8e-12 |
| C2 기준은 고정밀 구적 | ∫ dt/(a + b sin ωt)의 닫힌 꼴은 |b| > a에서 로그 꼴이라 구간 처리가 까다롭다. 매끄러운 구간마다 Gauss–Legendre로 기계 정밀도에 닿는다 | 시제품 DOPRI5 3e-10 |
| 이름 `ElectricalSwitch` | `NuriSystem.Switch` (신호 블록)와 겹치지 않게 | `packages/NuriSystem/src/event_signal_blocks.jl` |
| 이름 `ElectricalThermalResistor` | `NuriSystem.ThermalResistor` (열 격자 부품)와 겹치지 않게. 처음 명세는 `ThermalResistor`였고 Codex가 기존 벤치마크의 `UndefVarError`로 찾았다 | `packages/NuriSystem/src/thermal_components.jl`, 055b 첫 보고서 |
| 속도는 보고만 | 2026-12-13 사용자 결정 | ROADMAP 개선 목록 |
