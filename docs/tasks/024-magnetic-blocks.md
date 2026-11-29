# 024 — Simscape Foundation 자기 블록 12개

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 2), `docs/tasks/023-thermal-blocks.md`(같은 형식의 이전 작업), `docs/problems/024-magnetic-blocks.md`를 읽는다. 참고: `benchmarks/matlab/simscape_magnetic.m`(Simscape 모델 K1~K4), `benchmarks/matlab/simscape_magnetic_timing.m`(Simscape 속도 측정), `prototypes/024-magnetic/magnetic_prototype.jl`(부품 인터페이스로 짧게 만든 자기 부품, 모델 `build()`, BigFloat 닫힌 해, B1 측정). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~023의 규칙은 그대로 둔다.

## 목표

1. Simscape Foundation `Magnetic` 라이브러리의 블록 13개 중 12개를 회로망 부품으로 더한다. 새 분야 `Magnetic`(위치량 기자력 mmf [A], 흐름량 자속 φ [Wb])을 만든다.
2. `Reluctance Force Actuator`(자기 ↔ 직선 운동, 간격 상태, 접촉 사건)는 다음 작업으로 미룬다 (문제 기록 024 1.1).
3. 자기 모델의 같은 정확도 속도를 Simscape와 비교한다 (동적 모델 K1).

## 배경

### 식 (Simscape R2026a 소스 `+foundation/+magnetic`)

μ0 = 4π × 10⁻⁷ Wb/(m·A) (Simscape 자기 분야 매개변수). 기준 절점 `ground`는 mmf = 0이고 Simscape `Magnetic Reference`와 같다. "N → S 자속"은 포트 N으로 들어가 S로 나오는 자속이다 (`evaluate_through_source!`와 같은 부호). Δmmf = mmf_N − mmf_S.

| 부품 | 포트 | 식 | Simscape 기본값 |
|---|---|---|---|
| `FundamentalReluctance` | N, S | Δmmf = R φ (N → S). R > 0: φ = Δmmf/R. R = 0: Δmmf = 0 (내부 자속 1개) | R 8e4 1/H |
| `Reluctance` | N, S | R = g/(μ0 μr A), Δmmf = R φ | g 1 mm, A (CSA) 0.01 m², μr 1 |
| `PermanentMagnet` | N, S | φ = a (B0 + μ Δmmf / l) (N → S). brAndMu: B0 = bR, μ = μr μ0. brAndHc: B0 = bR, μ = bR/hC. muAndHc: μ = μr μ0, B0 = μ hC | a 25 mm², l 0.02 m, brAndMu, μr 1.05, bR 1.2 T, hC = 1.2/1.05/μ0 A/m |
| `VariableReluctance` | N, S, 입력 X [m] | Δmmf = R φ, R = max(X, X_min)/(μ0 μr A). 내부 자속 φ (R = 0도 풀린다) | X_min 0, A 0.01 m², μr 1 |
| `ElectromagneticConverter` | p, n (전기), N, S (자기) | 상태 φ (N → S 자속), 내부 i (p → n 전류). Δmmf = Nw i, dφ/dt = −(v_p − v_n)/Nw | Nw 1, φ(0) = 0 |
| Magnetic Reference | — | 절점 이름 `ground` | — |
| `FluxSensor` | N, S, 출력 1 | mmf_N = mmf_S (내부 자속 φ, N → S). 출력 = φ | — |
| `MMFSensor` | N, S, 출력 1 | 출력 = Δmmf | — |
| `MMFSource` | N, S | Δmmf = 값 (내부 자속 1개) | mmf0 1 A |
| `ControlledMMFSource` | N, S, 입력 1 | Δmmf = u | — |
| `FluxSource` | N, S | N → S 자속 = −값 (N 절점이 자속을 받는다) | PHI 1e-3 Wb |
| `ControlledFluxSource` | N, S, 입력 1 | N → S 자속 = −u | — |

- 야코비안은 식의 정확한 편미분이다. `VariableReluctance`만 `is_linear = false`다 (J가 입력에 따라 바뀐다).
- 시제품 `magnetic_prototype.jl`의 부품 구현이 위 식과 같다 (`ReluctanceP`, `MagnetP`, `VariableReluctanceP`, `ConverterP` 등). 패키지는 위 표처럼 부품마다 따로 정의한다.
- `PermanentMagnet`의 Simscape 실행 중 검사(B ≥ 0, H ≤ 0, 즉 자석이 B-H 곡선의 두 번째 사분면에서만 동작)는 하지 않는다. Simscape는 위반하면 오류로 멈추고, Nuri는 위 선형 식을 그대로 쓴다 (범위 밖).

### 부호와 포트 확인 (2026-11-29)

Simscape 기록(`simlog`)의 `N.mmf`로 두 포트 자기 소자와 원천의 LConn(1) = N을 확인했다. 전자기 변환기는 LConn(1), LConn(2)가 전기 (p, n), RConn(1), RConn(2)가 자기 (N, S)다. 모든 모델의 Simscape 결과가 닫힌 해와 맞아서 센서·제어 원천의 배치(LConn(1) = N, RConn(1) = 신호, RConn(2) = S)도 확인되었다.

| 모델 | 구성 | 시간 | Simscape 대 닫힌 해 |
|---|---|---|---|
| K1 | 코일: 직류 1 V − 저항 10 Ω − 전류 센서 − 변환기 (Nw 100, n = 전기 기준). 자기: 변환기 N = m1, S = 기준. m1 − 자속 센서 − m2 − 릴럭턴스 (g 1 mm, A 1e-4, μr 1) − m3 − 기본 릴럭턴스 2e6 − 기준. MMF 센서는 릴럭턴스 양단 | 0.5 ms | 1.2e-8 |
| K2 | 영구 자석 brAndMu (a 25 mm², l 0.02, μr 1.05, bR 1.2; N = m1, S = 기준). m1 − 자속 센서 − m2 − 가변 릴럭턴스 (X = 1e-3 + 2e-3 t, X_min 0, A 1e-4, μr 1) − m3 − 기본 릴럭턴스 1e6 − 기준. MMF 센서 1은 자석 양단, 2는 기본 릴럭턴스 양단 | 1 s | 6.6e-15 |
| K3 | 영구 자석 brAndHc (bR 1.2, hC 9e5). m1 − 자속 센서 − m2 − 제어 MMF 원천 (입력 100 + 200 t, N = m3, S = m2) − m3 − 기본 릴럭턴스 2e6 − 기준. MMF 센서는 K2와 같은 자리 | 1 s | 4.8e-16 |
| K4 | 절점 m1에 자속 원천 (PHI 5e-6), 제어 자속 원천 (입력 5e-6 t), 영구 자석 muAndHc (μr 1.1, hC 8e5), m1 − 자속 센서 − m2 − 기본 릴럭턴스 1e6 − 기준 (모두 N = m1 쪽, S = 기준 쪽). MMF 센서 1은 m1. 따로 MMF 원천 (mmf0 50, N = m5) − 자속 센서 2 − 기본 릴럭턴스 1e6 − 기준 | 1 s | 1.6e-16 |

- 출력 세 개: K1은 [전류, 자속 센서, MMF 센서], K2·K3은 [자속 센서, MMF 센서 1, MMF 센서 2], K4는 [자속 센서, MMF 센서 1, 자속 센서 2].
- 입력 신호: 경사는 `Constant` → `Integrator`(처음 값). Simulink 쪽도 같은 구성이다.
- 닫힌 해 (`magnetic_prototype.jl`의 `reference`): K1은 RL 회로 (L = Nw²/R_m, i = 0.1 (1 − e^{−t/τ})), K2~K4는 자속 보존과 고리 mmf 식의 1차 연립 해. 기록 101개. 파일 `benchmarks/data/magnetic_reference_<이름>.csv`, Simscape는 `benchmarks/data/simscape_magnetic_<이름>.csv` (열: t, 출력 1~3).
- K2~K4는 자기 상태가 없는 정적 회로다 (적분하는 상태는 입력 신호의 `Integrator`뿐). 오차는 반올림 수준이다.

## 구현할 것

1. `domains.jl`: `Magnetic <: Domain` (docstring: 위치량 e = 기자력 [A], 흐름량 q = 자속 [Wb]). 내보낸다. `nominal_across`는 기본값 0을 쓴다. 상수 `MAGNETIC_CONSTANT_WB_M_A = 4π × 1e-7`를 정의한다.
2. 새 파일 `magnetic_elements.jl` (기본 릴럭턴스, 릴럭턴스, 영구 자석, 가변 릴럭턴스, 전자기 변환기)과 `magnetic_sources_sensors.jl` (원천 4개, 센서 2개). 키워드 생성자, docstring에 식·단위·기본값. 생성자와 CLI는 아래 표.

| 부품 | 키워드 (기본값은 위 표) | CLI 종류 | CLI 키 |
|---|---|---|---|
| `FundamentalReluctance` | `reluctance_1_H` | `fundamental_reluctance` | `R` |
| `Reluctance` | `gap_length_m`, `area_m2`, `relative_permeability` | `reluctance` | `g`, `CSA`, `mur` |
| `PermanentMagnet` | `area_m2` (2.5e-5), `length_m`, `parameterization` (`:br_and_mu`, `:br_and_hc`, `:mu_and_hc`), `relative_permeability`, `remanent_flux_density_T`, `coercivity_A_m` | `permanent_magnet` | `a` (m²), `l`, `remanent_field_parameters` (`"brAndMu"`, `"brAndHc"`, `"muAndHc"`), `muR`, `bR`, `hC` |
| `VariableReluctance` | `minimum_length_m`, `area_m2`, `relative_permeability` | `variable_reluctance` | `Xmin`, `CSA`, `mur` |
| `ElectromagneticConverter` | `turns`, `initial_flux_Wb` | `electromagnetic_converter` | `Nw`, `phi` |
| `MMFSource` | `mmf_A` | `mmf_source` | `mmf0` |
| `FluxSource` | `flux_Wb` | `flux_source` | `PHI` |
| `ControlledMMFSource`, `ControlledFluxSource`, `FluxSensor`, `MMFSensor` | 없음 | `controlled_mmf_source`, `controlled_flux_source`, `flux_sensor`, `mmf_sensor` | 없음 |

   - CLI 값은 SI 단위다. Simscape 대화 상자의 영구 자석 `a` 기본 단위(mm²), 릴럭턴스 `g`(mm)와 다르다. docstring과 CLI 오류 문장에 단위를 적는다.
   - 포트 순서: `ElectromagneticConverter`는 (p, n, N, S) = (`Electrical`, `Electrical`, `Magnetic`, `Magnetic`). 나머지 두 포트 부품은 (N, S).
   - 내부 미지수: `FundamentalReluctance` (R = 0이면 1, 아니면 0), `VariableReluctance` 1, `ElectromagneticConverter` 1, `MMFSource` 1, `ControlledMMFSource` 1, `FluxSensor` 1. 나머지 0. 상태: `ElectromagneticConverter` 1. 입력: `VariableReluctance`, 제어 원천 1.
   - 검사 (`ArgumentError`, 영어 문장): R ≥ 0 (유한); g, A, μr, a, l, bR, hC > 0 (유한); X_min ≥ 0 (유한); Nw ≠ 0 (유한); 원천 값과 처음 자속 유한. 기호와 문자열은 위 표의 값만. 쓰지 않는 매개변수(예: brAndMu의 hC)도 기본값이면 검사를 통과한다.
3. CLI (`network_case.jl`): 부품 표에 위 열한 부품을 더한다. 문자열 값은 기호로 바꾼다.
4. 예제 `examples/system/magnetic_coil.toml`: 모델 K1, 블록 종류 `physical_network`, method = "bdf", rtol 1e-8, atol 1e-11, t_end = 5e-4, n_steps = 100. `bench_system_speed.jl`의 예제 구조 검사에서는 `rack_and_pinion`, `rc_grid_sparse`, `thermal_mass_convection`처럼 따로 `MersenneTwister(13)`을 쓴다. 022 단위 테스트 5(`sparse_network.jl`)가 이 예제도 `:dense`와 `:sparse`로 비교한다 (기존 테스트의 변경이 아니다).
5. 자기 모델 공용 파일 `benchmarks/magnetic_fixtures.jl`: K1~K4를 만드는 함수 (패키지 부품 사용)와 기준 CSV 읽기. **부품 추가 순서와 입력 연결 순서는 시제품 `build()`와 같다** (센서를 먼저 더해 출력 순서를 맞춘다).
6. 속도 측정 `benchmarks/compare/magnetic_work_precision.jl` (Nuri 쪽). `thermal_work_precision.jl`과 같은 형식: 문제 K1, 방법 dopri5·bdf·ndf, rtol = 10^(−(3 + m/4)), m = 4, 6, ..., 48 (1e-15까지. Simscape ode45의 K1 정확도가 scd 10.5~12라서 m = 40보다 넓힌다, 문제 기록 024 1.5), atol = 1e-3 rtol, scd = −log10(세 출력의 최대 상대 오차, 기준 = `magnetic_reference_K1.csv`), CSV 열 `problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s`.
7. `benchmarks/compare/alternating_timing.jl`의 `MEASUREMENTS`에 `"magnetic"`을 더한다: Nuri 스크립트 위 6번, MATLAB 함수 `simscape_magnetic_timing`, 쌍 dopri5/ode45, bdf/ode15s, ndf/ode15s, 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.

## 단위 테스트 (`packages/NuriNetwork/test/magnetic.jl`)

1. 부품마다 `port_domains`, 내부 미지수 수, 상태·입력·출력 수, `is_linear`. `FundamentalReluctance(; reluctance_1_H=0)`의 내부 미지수 1. `initial_states(ElectromagneticConverter(; initial_flux_Wb=2e-5)) == [2e-5]`.
2. 검사 오류: `FundamentalReluctance(; reluctance_1_H=-1)`, `FundamentalReluctance(; reluctance_1_H=Inf)`, `Reluctance(; gap_length_m=0)`, `PermanentMagnet(; parameterization=:br_only)`, `PermanentMagnet(; coercivity_A_m=-1)`, `VariableReluctance(; minimum_length_m=-1)`, `ElectromagneticConverter(; turns=0)`, `FluxSource(; flux_Wb=NaN)`. CLI: `remanent_field_parameters = "bad"` → 오류.
3. 정적 회로 (상태 없음, `NuriSystem.outputs!(y, block, Float64[], u, 0.0)`): 절점 a에 `MMFSource(; mmf_A=100)` (N = a, S = `ground`), a − `FluxSensor` − b, b − 시험 소자 − `ground` (또는 아래 표의 직렬 소자를 거쳐 `ground`). 출력 = 자속. 아래 값과 상대 1e-12 안에서 같다.

| 시험 소자 (입력 u) | 자속 [Wb] |
|---|---|
| `FundamentalReluctance(; reluctance_1_H=1e5)` | 1e-3 |
| `Reluctance(; gap_length_m=1e-3, area_m2=1e-4, relative_permeability=2)` | 2.513274122871835e-5 |
| `PermanentMagnet()` (brAndMu 기본값) | 3.0164933614313464e-5 |
| `PermanentMagnet(; parameterization=:br_and_hc, coercivity_A_m=9e5)` | 3.0166666666666667e-5 |
| `PermanentMagnet(; parameterization=:mu_and_hc, relative_permeability=1.1, coercivity_A_m=8e5)` | 2.7818802947537622e-5 |
| `VariableReluctance(; area_m2=1e-4)`, u = 2e-3 | 6.2831853071795875e-6 |
| `VariableReluctance(; minimum_length_m=1e-3, area_m2=1e-4)`, u = −1, 직렬 `FundamentalReluctance(1e5)` | 1.2410416718397156e-5 |
| `VariableReluctance(; area_m2=1e-4)`, u = 0 (R = 0), 직렬 `FundamentalReluctance(1e5)` | 1e-3 |

4. 원천 부호: b − `FundamentalReluctance(1e5)` − `ground`, b에 `MMFSensor` (N = b, S = `ground`). `FluxSource(; flux_Wb=1e-3)` (N = b, S = `ground`) → 100. `ControlledFluxSource`, u = 1e-3 → 100. `ControlledMMFSource` (N = b, S = `ground`), u = 50 → 50. `MMFSource(; mmf_A=50)` → 50.
5. 변환기: e1에 `DCVoltageSource(2)`, e1 − `CurrentSensor` − e2, 변환기 (p = e2, n = `ground`, N = m1, S = `ground`, Nw 100), m1 − `FundamentalReluctance(1e5)` − `ground`. 상태 φ = 1e-4에서 `NuriSystem.derivatives!`의 dφ/dt = −0.02, 전류 센서 출력 = −0.1 (상대 1e-12). (변환기 상태 φ는 변환기 안의 N → S 자속이므로 고리 자속은 −φ, mmf_m1 = −10, i = −0.1이다.)
6. 동적: K1 (DOPRI5 rtol 1e-10, atol 1e-13)이 닫힌 해와 상대 5e-8 안 (시제품 1.3e-8).
7. CLI 예제가 API로 만든 같은 시스템과 `==`로 같다.
8. 변압기 (코어 하나에 변환기 둘, 전기-자기를 건너는 종속 상태): e1에 `DCVoltageSource(1)`, e1 − `Resistor(10)` − e2, 변환기 1 (p = e2, n = `ground`, N = m1, S = `ground`, Nw 100), m1 − `FundamentalReluctance(1e6)` − m2, 변환기 2 (p = s1, n = `ground`, N = m2, S = `ground`, Nw 50), s1 − `CurrentSensor` − s2 − `Resistor(5)` − `ground`. DOPRI5 rtol 1e-10, atol 1e-16, t_end = 7.5 ms. 종속 수 1 (019 방법, `benchmarks/dependent_state_fixtures.jl`의 `traced_network`), 두 변환기 상태의 합 |φ₁ + φ₂| ≤ 1e-12 Φ∞, |φ₁(t)|가 Φ∞ (1 − e^{−t/τ})와 Φ∞ 기준 1e-9 안 (τ = (N₁²/R₁ + N₂²/R_L)/R = 1.5 ms, Φ∞ = N₁ V/(R₁ R) = 1e-5 Wb). `:sparse`로 풀어도 조밀 대체로 같은 출력이 나온다 (022 테스트 5와 같은 비교). 시제품에서 종속 수 1, 오차 1.5e-11, |φ₁ + φ₂| 1.7e-16 Φ∞.

## 벤치마크 (`benchmarks/bench_magnetic.jl`, 줄 `MAGNETIC <모델> <방법> rtol=<값> analytic=<상대 오차> simscape=<상대 차이>`)

| 검사 | 판정 |
|---|---|
| B1 닫힌 해 | K1~K4 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 세 출력의 상대 오차 (기록 101개의 최대 절대 오차 / 기준 최대 크기, 셋 중 최대) ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이: K1 ≤ 2e-6, K2~K4 ≤ 1e-13 |

B1 한계 (`magnetic_prototype.jl` 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| K1 | 3e-4, 4e-6, 4e-8 | 5e-3, 8e-5, 2e-6 | 4e-3, 6e-5, 9e-7 |
| K2, K3, K4 | 1e-13 (모든 칸) | 1e-13 | 1e-13 |

- K1의 BDF·NDF 오차가 큰 것은 자속이 1e-6 Wb 크기라서 atol = 1e-3 rtol이 자속에 대해 느슨하기 때문이다 (rtol 1e-6에서 atol 1e-9 = 자속의 0.1%). 같은 이유로 Simscape(ode15s, AbsTol 1e-12)와의 차이도 BDF에서 4.5e-7이다 (B2 한계 2e-6, 문제 기록 024 1.3).
- K2~K4의 시제품 오차는 최대 7.9e-16이다.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~8, 벤치마크 B1·B2 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 022 B4의 `build_s` 같은 실행 시간 값은 문자 비교에서 뺀다, 문제 기록 023 1.8).
3. 루트 `Pkg.test()` 통과.
4. `magnetic_work_precision.jl`이 CSV를 쓴다 (문제 1개 × 방법 3개 × rtol 23개 = 69줄). 시제품 시험 실행(2026-11-29, m = 4~48)에서 모든 풀이가 끝났고 DOPRI5의 scd가 12.8까지 올랐다. `alternating_timing.jl`의 판정 함수로 시험 MATLAB CSV와 비교하니 3개 쌍마다 맞춘 점 15개, 시간 비 중앙값 0.007~0.012 (최대 0.016)이었다. 속도 판정(번갈아 측정 10회차)은 검수 에이전트가 한다.

## 기존 테스트 변경

없음.

## 범위 밖

- `Reluctance Force Actuator` (자기 ↔ 직선 운동, 간격 상태 x, 접촉 강성과 `if x > xmin` 사건): 다음 작업에서 비선형 기구(Slider-Crank)와 함께 한다 (1.1).
- `PermanentMagnet`의 B ≥ 0, H ≤ 0 실행 중 검사.
- `VariableReluctance`(`is_linear = false`)가 있는 회로망의 한계 (019 규칙 그대로): 종속 상태 줄이기가 없으므로 코어 하나에 변환기 둘(변압기)과 가변 릴럭턴스가 함께 있으면 오류다. 희소 의존 구조도 쓰지 않는다.

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 릴럭턴스 힘 구동기를 미룸 | 이 블록만 상태 의존 비선형 결합과 접촉 사건(모드 전환)이 있다. 나머지 12개는 선형 식과 전기-자기 결합 하나뿐이다. 묶음 규칙: 새 수치 기능이 다르면 작업을 나눈다 | `docs/simscape-coverage.md` 규칙, 021에서 Slider-Crank를 미룬 것 |
| 식은 Simscape 소스 그대로 (자속 원천의 부호 φ = −PHI 포함) | 같은 블록·같은 매개변수의 Simscape 결과와 비교하려면 식이 같아야 한다 | 020, 021, 023 |
| 속도 비교는 K1만 | K2~K4는 자기 상태가 없는 정적 회로라서 적분 속도 비교의 뜻이 없다 | — |
| K1 BDF·NDF의 B1·B2 한계가 큼 | atol = 1e-3 rtol 규칙(020~023과 같음)을 지키면 1e-6 Wb 자속에서 허용 오차가 느슨하다. 규칙을 모델마다 바꾸지 않고 측정의 3배로 둔다 | 1.3 |
