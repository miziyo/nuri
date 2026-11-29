# 023 — Simscape Foundation 열 블록 15개

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 2), `docs/tasks/017b-electrical-network.md`(부품 인터페이스), `docs/tasks/021-mechanisms.md`(같은 형식의 이전 작업), `docs/tasks/022-sparse-network.md`(희소 코어), `docs/problems/023-thermal-blocks.md`를 읽는다. 참고: `benchmarks/matlab/simscape_thermal.m`(Simscape 모델 H1~H6), `benchmarks/matlab/simscape_thermal_timing.m`(Simscape 속도 측정), `prototypes/023-thermal/thermal_prototype.jl`(부품 인터페이스로 짧게 만든 열 부품, 모델 `build()`, BigFloat 닫힌 해, B1 측정). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~022의 규칙은 그대로 둔다.

## 목표

1. Simscape Foundation `Thermal` 라이브러리의 블록 15개를 회로망 코어(`NuriNetwork`)의 부품으로 더한다. 새 분야 `Thermal`(위치량 온도 [K], 흐름량 열유량 [W])을 만든다.
2. 열 모델의 같은 정확도 속도를 Simscape와 비교하는 측정 스크립트를 만든다.
3. 기존 `NuriSystem`의 열 회로망(`ThermalNetwork`, `ThermalNetworkBlock`, 작업 006·008·013)과 그 벤치마크는 바꾸지 않는다 (2026-11-29 사용자 결정, 문제 기록 023 1.1).

## 배경

### 식 (Simscape R2026a 소스 `+foundation/+thermal`)

모든 온도는 절대 온도다. 기준 절점(`ground`)은 0 K이고 Simscape `Thermal Reference`와 같다. 흐름량 q는 그 포트의 절점에서 부품 안으로 들어가는 열유량이다 (017b 규칙). "A → B 열유량 Q"는 포트 A로 Q가 들어가고 포트 B로 Q가 나온다는 뜻이다 (`evaluate_through_source!`와 같은 부호). ΔT = T_A − T_B.

| 부품 | 포트 | 식 | Simscape 기본값 |
|---|---|---|---|
| `ThermalMass` | M | 상태 T = T_M, 내부 흐름량 q (M에서 질량으로). m c dT/dt = q | mass 1 kg, sp_heat 447 J/(kg·K), T 300 K |
| `ThermalResistance` | A, B | ΔT = R Q (A → B). R > 0: Q = ΔT/R. R = 0: ΔT = 0 (내부 흐름량 1개). R = Inf: Q = 0 | R 1 K/W |
| `ConductiveHeatTransfer` | A, B (+ 입력 k: variable) | Q = L_c · k_eff · ΔT. 평판 L_c = area/thickness, 원통 L_c = 2π L / ln(d_out/d_in). k_eff: constant = k, variable = max(u, k_min), tabulated = 표(T_avg) | constant, planar, area 1e-4 m², thickness 0.1 m, d_in 0.05, d_out 0.1, L 1 m, k 401, k_min 10 W/(m·K) |
| `ConvectiveHeatTransfer` | A, B (+ 입력 h: variable) | Q = area · h_eff · ΔT. h_eff: constant = h, variable = max(u, h_min) | constant, area 1e-4 m², h 20, h_min 1e-3 W/(m²·K) |
| `RadiativeHeatTransfer` | A, B | Q = area · c · (T_A² + T_B²) · \|T_A + T_B\| · ΔT | area 1e-4 m², c 4e-8 W/(m²·K⁴) |
| `VariableThermalResistance` | A, B, 입력 R | ΔT = max(u, R_min) · Q. 내부 흐름량 Q (R = 0도 풀린다) | R_min 0 K/W |
| `PerfectInsulator` | A | 식 없음 (흐름량 0) | — |
| `InfiniteThermalResistance` | A, B | 식 없음 (흐름량 0) | — |
| Thermal Reference | — | 절점 이름 `ground` (부품이 아니다) | — |
| `HeatFlowRateSensor` | A, B, 출력 1 | T_A = T_B (내부 흐름량 Q, A → B). 출력 = Q | — |
| `TemperatureSensor` | A, B, 출력 1 | 출력 = T_A − T_B. 절대 온도는 B를 `ground`에 잇는다 | — |
| `HeatFlowRateSource` | A, B | A → B 열유량 = 값 (B 절점이 열을 받는다) | heat_flow 0 W |
| `ControlledHeatFlowRateSource` | A, B, 입력 1 | A → B 열유량 = u | — |
| `TemperatureSource` | A | T_A = 값 (기준에 대한 위치량 원천, 내부 흐름량 1개) | temperature 293.15 K |
| `ControlledTemperatureSource` | A, B, 입력 1 | T_B − T_A = u (B가 + 쪽). 내부 흐름량 q는 B → A 열유량 | — |

- 표 전도: T_avg = f · ΔT + T_B. f = 0.5 (평판), f = d_out/(d_out − d_in) − 1/ln(d_out/d_in) (원통). k = 표 `temp_TLU`, `th_cond_TLU`의 선형 보간, 표 밖은 가장 가까운 끝값 (Simscape `extrapolation = nearest`). 기본 표: temp_TLU = [200, 273, 400, 600, 800, 1000, 1200] K, th_cond_TLU = [413, 401, 392, 383, 371, 357, 342] W/(m·K).
- 야코비안은 식의 정확한 편미분이다. 복사: s = T_A + T_B, d = ΔT, w = T_A² + T_B²이면 ∂Q/∂T_A = c·area·(2 T_A |s| d + w sign(s) d + w |s|), ∂Q/∂T_B = c·area·(2 T_B |s| d + w sign(s) d − w |s|). 표 전도: ∂Q/∂T_A = L_c (k + ΔT k′ f), ∂Q/∂T_B = L_c (−k + ΔT k′ (1 − f)), k′는 그 구간의 기울기 (표 밖 0). `max(u, 최소)`의 꺾인 점에서는 사건을 만들지 않는다 (Simscape도 이 식에 사건을 두지 않는다).
- `is_linear`가 `false`인 부품: variable 전도·대류, `VariableThermalResistance`, tabulated 전도, `RadiativeHeatTransfer` (J가 입력이나 온도에 따라 바뀐다).
- 시제품 `thermal_prototype.jl`의 부품 구현이 위 식과 같다 (`ConductanceP`, `VariableConductanceP`, `VariableResistance2P`, `TabulatedConductionP`, `RadiationP`, `ControlledTemperatureSourceP` 등). 패키지는 위 표처럼 부품마다 따로 정의한다.
- 범위 밖 옵션: `ThermalMass`의 mass_type = variable(질량 유량 입력)과 num_ports = two (두 포트를 한 절점에 이으면 같은 회로가 된다).

### 부호와 포트 확인 (2026-11-29)

Simscape 블록의 포트는 그림의 왼쪽·오른쪽과 A·B가 블록마다 다르다. `simscape_thermal.m`을 만들 때 Simscape 기록(`simlog`)의 `A.T`로 확인했다: 두 포트 소자와 센서는 LConn(1) = A, 원천 세 개(열유량, 제어 열유량, 제어 온도)는 LConn(1) = B다 (문제 기록 023 1.2).

| 모델 | 구성 | 시간 | Simscape 대 닫힌 해 |
|---|---|---|---|
| H1 | 질량 2 kg × 500 J/(kg·K) (T0 400 K) − 대류 (area 0.5, h 20) − 주변 300 K. 열유량 원천 500 W (A = 기준, B = 질량) | 300 s | 1.9e-9 |
| H2 | 질량1 1 kg × 900 (T0 350) − 평판 전도 (k 200, area 1e-3, thickness 0.02) − 질량2 3 kg × 400 (T0 300) − 열저항 0.2 − 주변 290 K. 제어 열유량 원천 (입력 상수 100 W, A = 기준, B = 질량1). 무한 열저항 (질량1 − 질량2), 완전 단열 (질량2) | 600 s | 6.2e-9 |
| H3 | 제어 온도 원천 (A = 기준, B = 원천 절점, 입력 300 + 0.5 t) − 원통 전도 (d_in 0.05, d_out 0.1, L 1, k 0.5) − 질량 0.5 kg × 1000 (T0 300) | 300 s | 3.9e-9 |
| H4 | 질량 1 kg × 500 (T0 800) − 복사 (area 0.1, c 4.536e-8) − 주변 300 K | 600 s | 3.0e-10 |
| H5 | 질량 1 kg × 1000 (T0 500) − 열저항 0 − 절점 j − 주변 300 K 사이 세 갈래: 가변 열저항 (R = 0.5 + 0.01 t, R_min 0), 가변 대류 (area 0.2, h = 10 + 0.1 t, h_min 1e-3), 가변 평판 전도 (area 0.01, thickness 0.05, k = 50 + 0.5 t, k_min 10) | 200 s | 4.4e-9 |
| H6 | 질량 1 kg × 200 (T0 1100) − 표 전도 (평판, area 0.01, thickness 0.05, 기본 표) − 주변 300 K | 10 s | 4.4e-10 |

- 출력 세 개: 질량 온도 (절대 온도 센서), 열유량 센서, 보조. 열유량 센서는 질량(A)과 질량 쪽 소자 사이에 있다 (H3은 전도 B 쪽이 A, 질량이 B). 보조는 온도 센서 차이 모드 (A = 질량, B = 주변; H3은 A = 원천 절점, B = 질량). H2의 보조는 질량2의 절대 온도다.
- 입력 신호: 상수는 `Constant`, 경사는 `Constant` → `Integrator`(처음 값). Simulink 쪽도 같은 구성이다.
- 닫힌 해 (`thermal_prototype.jl`의 `reference`): H1·H3은 지수 함수, H2는 2×2 행렬 지수, H4는 t(T) = (F(T0) − F(T))/c′의 역 (F(x) = [ln((x − a)/(x + a)) − 2 atan(x/a)]/(4a³), 이분법), H5는 T = 300 + 200 exp(−∫G dt / 1000), H6은 표 구간마다 부분 분수 적분의 역 (이분법). 기록 101개. 파일 `benchmarks/data/thermal_reference_<이름>.csv`, Simscape는 `benchmarks/data/simscape_thermal_<이름>.csv` (열: t, 온도, 열유량, 보조).

## 구현할 것

1. `domains.jl`: `Thermal <: Domain` (docstring: 위치량 e = 온도 [K], 흐름량 q = 열유량 [W]). 내보낸다.
   - **Newton 시작값:** 분야 함수 `nominal_across(::Type{<:Domain}) = 0.0`, `nominal_across(::Type{Thermal}) = 293.15`를 더한다. `NetworkBlock`은 절점마다 이 값을 담은 시작 벡터를 만들고 (내부 미지수는 0), 조밀·희소 작업 공간은 대수 미지수 z를 이 벡터로 시작한다. 기존 분야는 0이므로 기존 결과는 비트 단위로 같다. 이유: 0 K에서는 복사의 편미분이 모두 0이라서, 다른 부품이 고정하지 않는 절점(복사 차폐의 가운데 절점)의 J 행이 0이 된다. 그러면 첫 분해에서 "dependent states in nonlinear networks" 오류가 난다 (문제 기록 023 1.6). 293.15 K는 Simscape 열 변수의 기본 공칭값이다.
2. 새 파일 `thermal_elements.jl` (질량, 열저항, 전도, 대류, 복사, 가변 열저항, 단열, 무한 열저항)과 `thermal_sources_sensors.jl` (원천 4개, 센서 2개). 키워드 생성자, docstring에 식·단위·기본값. 생성자와 CLI는 아래 표.

| 부품 | 키워드 (기본값은 위 표) | CLI 종류 | CLI 키 |
|---|---|---|---|
| `ThermalMass` | `mass_kg`, `specific_heat_J_kg_K`, `initial_temperature_K` | `thermal_mass` | `mass`, `sp_heat`, `T` |
| `ThermalResistance` | `resistance_K_W` | `thermal_resistance` | `resistance` (TOML 실수 `inf` 허용) |
| `ConductiveHeatTransfer` | `conductivity_type` (`:constant`, `:variable`, `:tabulated`), `geometry` (`:planar`, `:cylindrical`), `area_m2`, `thickness_m`, `inner_diameter_m`, `outer_diameter_m`, `length_m`, `conductivity_W_m_K`, `minimum_conductivity_W_m_K`, `table_temperatures_K`, `table_conductivities_W_m_K` | `conductive_heat_transfer` | `thermal_type` (`"constant"`, `"variable"`, `"tabulated"`), `wall_geometry` (`"planar"`, `"cylindrical"`), `area`, `thickness`, `d_in`, `d_out`, `L`, `th_cond`, `th_cond_min`, `temp_TLU`, `th_cond_TLU` |
| `ConvectiveHeatTransfer` | `coefficient_type` (`:constant`, `:variable`), `area_m2`, `coefficient_W_m2_K`, `minimum_coefficient_W_m2_K` | `convective_heat_transfer` | `thermal_type`, `area`, `heat_tr_coeff`, `min_heat_tr_coeff` |
| `RadiativeHeatTransfer` | `area_m2`, `coefficient_W_m2_K4` | `radiative_heat_transfer` | `area`, `rad_tr_coeff` |
| `VariableThermalResistance` | `minimum_resistance_K_W` | `variable_thermal_resistance` | `R_min` |
| `PerfectInsulator`, `InfiniteThermalResistance` | 없음 | `perfect_insulator`, `infinite_thermal_resistance` | 없음 |
| `HeatFlowRateSensor`, `TemperatureSensor` | 없음 | `heat_flow_rate_sensor`, `temperature_sensor` | 없음 |
| `HeatFlowRateSource` | `heat_flow_W` | `heat_flow_rate_source` | `heat_flow` |
| `ControlledHeatFlowRateSource`, `ControlledTemperatureSource` | 없음 | `controlled_heat_flow_rate_source`, `controlled_temperature_source` | 없음 |
| `TemperatureSource` | `temperature_K` | `temperature_source` | `temperature` |

   - 입력 수: variable 전도·대류 1, `VariableThermalResistance` 1, 제어 원천 1. 그 밖은 0 (constant·tabulated 전도의 입력 수는 0).
   - 내부 미지수: `ThermalMass` 1, `ThermalResistance` (R = 0이면 1, 아니면 0), `VariableThermalResistance` 1, `HeatFlowRateSensor` 1, `TemperatureSource` 1, `ControlledTemperatureSource` 1. 나머지 0.
   - 검사 (`ArgumentError`, 영어 문장): mass, sp_heat, 처음 온도 > 0; resistance ≥ 0 (Inf 허용, NaN 거부); area, thickness, L, k, k_min, h, h_min, c > 0; d_out > d_in > 0; R_min ≥ 0 (유한); temperature, heat_flow 유한; 표는 길이 2 이상, 두 표 길이 같음, 온도 엄격히 증가, 모든 값 > 0 (Simscape `assert`와 같다). 기호와 문자열은 위 표의 값만. 쓰지 않는 매개변수(예: constant의 표, planar의 지름)도 기본값이면 검사를 통과한다.
3. CLI (`network_case.jl`): 부품 표에 위 열네 부품을 더한다. 배열 키(`temp_TLU`, `th_cond_TLU`)는 숫자 배열이어야 한다. 문자열 값은 기호로 바꾼다.
4. 예제 `examples/system/thermal_mass_convection.toml`: 모델 H1, 블록 종류 `physical_network`, method = "bdf", rtol 1e-8, atol 1e-8, t_end = 300, n_steps = 100. `bench_system_speed.jl`의 예제 구조 검사에서는 `rack_and_pinion`, `rc_grid_sparse`처럼 따로 `MersenneTwister(13)`을 쓴다 (기존 줄이 바뀌지 않게). 022 단위 테스트 5(`sparse_network.jl`)는 `examples/system`의 회로망 예제를 모두 `:dense`와 `:sparse`로 비교하므로 새 예제도 자동으로 들어간다. 이것은 기존 테스트의 변경이 아니다 (새 예제가 기존 검사를 통과해야 한다).
5. 열 모델 공용 파일 `benchmarks/thermal_fixtures.jl`: H1~H6을 만드는 함수 (패키지 부품 사용)와 기준 CSV 읽기. **부품 추가 순서와 입력 연결 순서는 시제품 `build()`와 같다** (센서 세 개를 먼저 더해 출력 순서를 맞춘다). 순서가 같아야 BDF·NDF의 걸음이 측정과 같다.
6. 속도 측정 `benchmarks/compare/thermal_work_precision.jl` (Nuri 쪽). `mechanical_work_precision.jl`과 같은 형식과 시간 측정 방법: 문제 H1, H2, H4, H6, 방법 dopri5·bdf·ndf, rtol = 10^(−(3 + m/4)), m = 4, 6, ..., 40, atol = 1e-3 rtol, 정확도 scd = −log10(세 출력의 최대 상대 오차, 기준 = `thermal_reference_<이름>.csv`), CSV 열 `problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s`.
7. `benchmarks/compare/alternating_timing.jl`의 `MEASUREMENTS`에 `"thermal"`을 더한다: Nuri 스크립트 위 6번, MATLAB 함수 `simscape_thermal_timing`, 쌍 dopri5/ode45, bdf/ode15s, ndf/ode15s, 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다. 번갈아 측정은 검수 에이전트가 실행한다.

## 단위 테스트 (`packages/NuriNetwork/test/thermal.jl`)

1. 부품마다 `port_domains`, 내부 미지수 수, 상태·입력·출력 수, `is_linear` (위 표). `ThermalResistance(; resistance_K_W=0)`의 내부 미지수 1, `Inf`는 0.
2. 검사 오류: `ThermalMass(; mass_kg=0)`, `ThermalMass(; initial_temperature_K=-1)`, `ThermalResistance(; resistance_K_W=-1)`, `ThermalResistance(; resistance_K_W=NaN)`, `ConductiveHeatTransfer(; geometry=:cylindrical, inner_diameter_m=0.1, outer_diameter_m=0.1)`, `ConductiveHeatTransfer(; conductivity_type=:tabulated, table_temperatures_K=[300.0, 300.0], table_conductivities_W_m_K=[1.0, 2.0])`, `ConductiveHeatTransfer(; conductivity_type=:fixed)`, `ConvectiveHeatTransfer(; coefficient_W_m2_K=0)`, `RadiativeHeatTransfer(; area_m2=Inf)`, `VariableThermalResistance(; minimum_resistance_K_W=-1)`, `TemperatureSource(; temperature_K=NaN)`. CLI: `temp_TLU = [300.0]`(길이 1) → 오류.
3. 정적 회로 (상태 없음, `NuriSystem.outputs!(y, block, Float64[], u, 0.0)`로 출력만 계산): 절점 a에 `TemperatureSource(400)`, a − `HeatFlowRateSensor` − b, b − 시험 소자 − c, c에 `TemperatureSource(300)`. 출력 = 열유량 센서. 아래 값과 상대 1e-12 안에서 같다.

| 시험 소자 (입력 u) | 열유량 [W] |
|---|---|
| `ConvectiveHeatTransfer(; area_m2=0.5, coefficient_W_m2_K=20)` | 1000 |
| `ConvectiveHeatTransfer(; coefficient_type=:variable, area_m2=0.5)`, u = 20 | 1000 |
| 같은 부품, u = 0 (h_min 1e-3로 자름) | 0.05 |
| `ConductiveHeatTransfer(; conductivity_W_m_K=200, area_m2=1e-3, thickness_m=0.02)` | 1000 |
| `ConductiveHeatTransfer(; geometry=:cylindrical, conductivity_W_m_K=0.5)` (기본 지름·길이) | 453.23601418271943 |
| `ConductiveHeatTransfer(; conductivity_type=:variable, area_m2=1e-3, thickness_m=0.02)`, u = 1 (k_min 10로 자름) | 50 |
| `ConductiveHeatTransfer(; conductivity_type=:tabulated, area_m2=0.01, thickness_m=0.05)` (T_avg 350 K, k = 395.54330708661416) | 7910.866141732284 |
| `ConductiveHeatTransfer(; conductivity_type=:tabulated, geometry=:cylindrical)` (f = 0.5573049591110366, k = 395.1372089511816) | 358180.8272806358 |
| `RadiativeHeatTransfer(; area_m2=0.1, coefficient_W_m2_K4=4.536e-8)` | 79.38 |
| `ThermalResistance(; resistance_K_W=0.2)` | 500 |
| `ThermalResistance(; resistance_K_W=Inf)`, `InfiniteThermalResistance()` | 0 |
| `VariableThermalResistance()`, u = 0.25 | 400 |
| `VariableThermalResistance(; minimum_resistance_K_W=0.5)`, u = −1 | 200 |

4. 원천과 센서의 부호 (정적 회로, `TemperatureSensor`로 절대 온도를 읽는다):
   - c에 `TemperatureSource(300)`, b − `ThermalResistance(2)` − c. `HeatFlowRateSource(; heat_flow_W=50)` (A = `ground`, B = b)이면 T_b = 400. A = b, B = `ground`이면 T_b = 200. `ControlledHeatFlowRateSource` (A = `ground`, B = b, u = 50)이면 T_b = 400.
   - `ControlledTemperatureSource` (A = `ground`, B = b, u = 350), b − `ThermalResistance(1)` − c: T_b = 350, b − c 사이 열유량 센서 50 W. A = b, B = `ground`, u = 50이면 T_b = −50 (식만 확인).
   - `ThermalResistance(; resistance_K_W=0)`: a(400) − R 0 − b − R 1 − c(300)에서 열유량 센서(a − R 0 사이) 100 W, T_b = 400.
   - `TemperatureSensor` 차이 모드 (A = a, B = c) = 100. `PerfectInsulator`를 b에 붙여도 위 표 값이 그대로다.
5. 동적: H1 (DOPRI5 rtol 1e-10, atol 1e-13)의 끝 기록이 닫힌 해와 상대 1e-9 안. H6 (BDF rtol 1e-8)이 B1 한계 안.
   - 복사 차폐 (정적, 자유 절점): a에 `TemperatureSource(400)`, a − `RadiativeHeatTransfer(; area_m2=1, coefficient_W_m2_K4=1e-8)` − s − 같은 복사 − c, c에 `TemperatureSource(300)`, s에 절대 `TemperatureSensor`. T_s = ((400⁴ + 300⁴)/2)^(1/4) = 360.28814837220455 (상대 1e-12). 시제품에서 Newton을 0 K에서 시작하면 오류, 293.15 K에서 시작하면 이 값이 나왔다.
6. CLI 예제가 API로 만든 같은 시스템과 `==`로 같다 (021 테스트 5와 같은 방법).
7. 희소 경로: 열 격자 30×30을 `ThermalMass`(C = 1 J/K) + `ThermalResistance`(R = h²)로 만들고 경계를 `TemperatureSource(300)`에 잇는다 (`heat_grid_system(30)`과 같은 식, 출력은 모든 절점의 `TemperatureSensor`). `:auto`가 희소 경로를 고르고, BDF rtol 1e-6에서 scd가 `heat_grid_system(30)`의 scd와 0.02 안이다.

## 벤치마크 (`benchmarks/bench_thermal_blocks.jl`, 줄 `THERMAL_BLOCK <모델> <방법> rtol=<값> analytic=<상대 오차> simscape=<상대 차이>`)

| 검사 | 판정 |
|---|---|
| B1 닫힌 해 | H1~H6 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 세 출력의 상대 오차 (기록 101개의 최대 절대 오차 / 기준 최대 크기, 셋 중 최대) ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ 1e-7 |

B1 한계 (`thermal_prototype.jl` 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| H1 | 2e-6, 2e-8, 2e-10 | 3e-5, 3e-7, 7e-9 | 3e-5, 4e-7, 7e-9 |
| H2 | 4e-6, 5e-8, 6e-10 | 2e-4, 2e-6, 2e-8 | 1e-4, 7e-7, 2e-8 |
| H3 | 3e-6, 4e-8, 4e-10 | 5e-5, 5e-7, 2e-8 | 4e-5, 6e-7, 2e-8 |
| H4 | 2e-6, 4e-8, 7e-10 | 5e-5, 4e-7, 6e-9 | 1e-5, 3e-7, 6e-9 |
| H5 | 6e-6, 5e-8, 6e-10 | 3e-5, 6e-7, 2e-8 | 6e-5, 6e-7, 7e-9 |
| H6 | 3e-6, 2e-6, 6e-9 | 2e-5, 5e-8, 2e-9 | 2e-5, 8e-8, 3e-9 |

- 시제품의 BDF rtol 1e-10 결과와 Simscape의 상대 차이는 최대 1.0e-8 (H2)이다.
- H6 DOPRI5 rtol 1e-8의 오차(4.2e-7)가 1e-6(9.4e-7)과 비슷한 것은 표의 꺾인 점(사건 없음) 때문이다 (문제 기록 023 1.4).

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~7 (5의 복사 차폐 포함), 벤치마크 B1·B2 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외).
3. 루트 `Pkg.test()` 통과.
4. `thermal_work_precision.jl`이 CSV를 쓴다 (문제 4개 × 방법 3개 × rtol 19개 = 228줄). 시제품 시험 실행(2026-11-29)에서 모든 풀이가 끝났고, `alternating_timing.jl`의 판정 함수로 시험 MATLAB CSV와 비교하니 12개 쌍마다 같은 정확도 점이 13~15개, 시간 비 중앙값 0.0035~0.032 (최대 0.10, H6 DOPRI5)였다. 속도 판정(번갈아 측정 10회차, 판정 쌍마다 맞춘 점 5개 이상, 모든 점의 시간 비 중앙값 ≤ 1.0)은 검수 에이전트가 한다.

## 기존 테스트 변경

없음.

## 범위 밖

- `ThermalMass`의 variable 질량(질량 유량 입력)과 두 포트 옵션.
- 전기 라이브러리의 `Thermal Resistor`(전기 저항 + 열 포트) 같은 분야 연결 블록: 해당 묶음에서 한다.
- 기존 `NuriSystem` 열 회로망의 이전과 정리 (1.1).
- `is_linear = false`인 부품(variable 전도·대류, 가변 열저항, 표 전도, 복사)이 하나라도 있는 회로망의 한계 (019, 022 규칙 그대로): 종속 상태 줄이기가 없으므로 R = 0이나 열유량 센서로 바로 이은 두 질량은 오류다. 희소 의존 구조를 쓰지 않으므로 큰 격자는 BDF 야코비안이 조밀하다.

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 기존 열 회로망을 그대로 둠 | 013 모델을 옮기면 기존 열 블록보다 1.2~1.5배 느려져 013·016의 "기존 대비" 기준을 바꿔야 한다. 사용자가 유지를 골랐다 (2026-11-29) | 022 T1 측정, 문제 기록 022 1.5 |
| 식은 Simscape 소스 그대로 (복사의 \|T_A + T_B\|, 원통 표 전도의 평균 계수 포함) | 같은 블록·같은 매개변수의 Simscape 결과와 비교하려면 식이 같아야 한다 | 020, 021 |
| `max(u, 최소)`에 사건을 두지 않음 | Simscape 식이 사건 없는 `if` 식이다. 시험 입력은 최소값보다 크게 둔다 | Simscape `convection.ssc`, `conduction.ssc` |
| 출력과 부품 순서를 시제품과 같게 고정 | BDF·NDF의 걸음이 측정과 같아야 B1 한계(3배)가 뜻을 가진다 | 021 B1 비고 |
