# 025 — Simscape Foundation Reluctance Force Actuator

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 2), `docs/tasks/024-magnetic-blocks.md`(같은 형식의 이전 작업), `docs/problems/025-reluctance-force-actuator.md`를 읽는다. 참고: `benchmarks/matlab/simscape_actuator.m`(Simscape 솔레노이드 모델 A1, A2), `benchmarks/matlab/simscape_actuator_timing.m`(Simscape 속도 측정), `prototypes/025-actuator/actuator_prototype.jl`(부품 인터페이스로 짧게 만든 구동기 `ActuatorP`, 모델 `build()`, BigFloat 기준해, 단위 테스트 값, B1 측정). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~024의 규칙은 그대로 둔다.

## 목표

1. Simscape Foundation `Magnetic` 라이브러리의 남은 블록 `Reluctance Force Actuator`(자기 ↔ 직선 운동, 간격 상태, 접촉 사건)를 회로망 부품 `ReluctanceForceActuator`로 더한다.
2. 솔레노이드 모델 A1(접촉 없음), A2(접촉 있음)를 독립 기준해와 Simscape에 비교한다.
3. 같은 정확도 속도를 Simscape와 비교한다 (A1, A2).

## 배경

### 식 (Simscape R2026a 소스 `+foundation/+magnetic/+elements/reluctance_force_actuator.ssc`)

포트 (N, S, R, C) = (`Magnetic`, `Magnetic`, `MechanicalTranslational`, `MechanicalTranslational`). 상태는 간격 x [m] (처음 값 x0), 내부 미지수는 자속 φ [Wb] (N → S, 포트 N으로 들어가 S로 나온다). μ0 = `MAGNETIC_CONSTANT_WB_M_A`.

| 양 | 식 |
|---|---|
| 기자력 차 | Δmmf = mmf_N − mmf_S = R φ |
| 릴럭턴스 | Simscape: R = max(x, xmin)/(μ0 μr A). Nuri: 모드 0 (열림) R = x/(μ0 μr A), 모드 1 (접촉) R = xmin/(μ0 μr A) (아래 "모드별 식") |
| 속도 | u = v_R − v_C = dx/dt |
| 힘 (C → R 흐름: C로 들어가 R로 나온다) | 모드 0: f = −φ²/(2 μ0 μr A). 모드 1: f = −φ²/(2 μ0 μr A) + K (xmin − x) − D u |

- 자기 힘 f < 0은 간격을 닫는다. 접촉 힘 K (xmin − x) − D u는 간격을 연다.
- Simscape 기본값: x0 2 mm, xmin 1e-4 mm, A (CSA) 0.01 m², μr 1, K 1e6 N/m, D 500 N·s/m. Simscape 검사: x0 ≥ xmin, xmin > 0, A > 0, μr > 0, K > 0, D > 0.
- 시제품 `ActuatorP`의 `evaluate!`, `guards!`, `state_derivatives!`가 위 식과 같다. 야코비안은 정확한 편미분이다.

### 모드와 사건

- 모드 0 = 열림 (x > xmin), 모드 1 = 접촉. 처음 모드: x0 > xmin이면 0, x0 = xmin이면 1 (Simscape `if x > xmin`과 같다).
- 감시 함수 1개, 방향 +1 (상승). 모드 0: g = xmin − x. 모드 1: g = x − xmin. 교차 뒤 `next_mode = 1 − mode`.
- 모드별 식: Simscape의 `max(x, xmin)`을 그대로 쓰면 접촉을 건너는 걸음의 시험 단계가 xmin 아래로 내려갈 때 꺾인 점을 밟는다. 시제품에서 A2의 DOPRI5 오차가 허용 오차의 50배였고 rtol에 대해 단조롭지 않았다 (rtol 1e-10에서 5.0e-9, 1e-9에서 4.1e-10). 모드마다 매끄러운 식을 쓰면 rtol 1e-10에서 8.8e-11이다. 참 궤적에서는 모드 0이면 x > xmin이라서 두 식이 같다 (문제 기록 025 1.2).
- 모드 0의 시험 단계에서 x ≤ 0이 되어도 식은 정의된다 (R이 0 또는 음수가 될 뿐이다). Newton 분해가 실패하면 기존 오류 경로를 따른다.

### Simscape 모델 (`simscape_actuator.m`, 2026-11-29)

| 모델 | 구성 | 시간 | 사건 | Simscape 대 기준해 |
|---|---|---|---|---|
| A1 | 전기: 직류 12 V − 저항 5 Ω − 전류 센서 − 변환기 (Nw 200, n = 전기 기준). 자기: 변환기 N = m1, S = 기준. m1 − 자속 센서 − m2 − 구동기 (N = m2, S = m3) − m3 − 기본 릴럭턴스 1e5 − 기준. 구동기 x0 2 mm, xmin 1e-4 mm, A 1e-4, μr 1, K 1e6, D 500. 기계: 구동기 R = a, C = 기준. a에 질량 0.01 kg, a − 스프링 5e4 N/m − 기준, a − 감쇠기 50 N·s/m − 기준, a − 운동 센서 − 기준 | 5 ms | 없음 | 2.1e-10 |
| A2 | A1과 같고 스프링 2e3 N/m, 감쇠기 5 N·s/m | 10 ms | 접촉 1번, 4.707478321732e-3 s | 1.1e-9 |

- 포트 배치: 구동기 LConn(1) = N, RConn(1) = S, LConn(2) = R, RConn(2) = C. Simscape 결과가 기준해와 맞아서 확인되었다.
- 출력 세 개: [전류 센서, 자속 센서, 운동 센서 위치]. 기록 101개.
- 기준해 (`actuator_prototype.jl`의 `reference_solution`): 축소 상미분 방정식 (상태: 고리 자속 Φ, 전기자 위치 p, 속도 v)을 128비트 BigFloat 고정 간격 RK4로 풀고, 접촉은 걸음 안에서 이분법으로 찾는다. 간격 h와 h/2의 차이: A1 1.1e-16, A2 3.9e-14. 파일 `benchmarks/data/actuator_reference_<이름>.csv`, Simscape는 `benchmarks/data/simscape_actuator_<이름>.csv` (열: t, 전류, 자속, 위치).
- A2는 접촉 뒤 전기자가 xmin보다 0.49 mm 더 들어간다 (닫힌 간격의 자기 힘이 약 600 N이고 접촉 강성이 1e6 N/m이다). Simscape도 같다.

## 구현할 것

1. 새 파일 `packages/NuriNetwork/src/reluctance_force_actuator.jl`: `ReluctanceForceActuator <: Component`. 키워드 생성자, docstring에 식·단위·기본값·포트 순서·모드.

| 키워드 (기본값) | CLI 키 |
|---|---|
| `initial_gap_m` (2e-3) | `x0` |
| `minimum_gap_m` (1e-7) | `xmin` |
| `area_m2` (0.01) | `CSA` |
| `relative_permeability` (1) | `mur` |
| `contact_stiffness_N_m` (1e6) | `K_contact` |
| `contact_damping_N_s_m` (500) | `D_contact` |

   - CLI 종류 `reluctance_force_actuator`. CLI 값은 SI 단위다 (Simscape 대화 상자의 x0, xmin 기본 단위는 mm). docstring과 CLI 오류 문장에 단위를 적는다.
   - 인터페이스: `port_domains` (N, S, R, C), `component_internals` 1 (φ), `component_states` 1 (x), `initial_states` [x0], `is_linear` false, `component_guards` 1, `guard_directions` (1,), `guards!`, `next_mode`, `initial_mode`, `evaluate!`, `state_derivatives!` (dx/dt = v_R − v_C). 출력 없음.
   - 검사 (`ArgumentError`, 영어 문장): 모든 값 유한, xmin > 0, x0 ≥ xmin, A > 0, μr > 0, K > 0, D > 0.
2. CLI (`network_case.jl`): 부품 표에 더한다.
3. 예제 `examples/system/solenoid_actuator.toml`: 모델 **A1** (접촉 없음), 블록 종류 `physical_network`, `linear_solver = "sparse"`, method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 5e-3, n_steps = 100. A2가 아닌 이유: 기존 테스트 `packages/NuriSystem/test/system_speed.jl`의 "희소와 밀집 BDF 끝 값"이 모든 예제를 사건 처리 없이 `solve_ode`로 푼다. A2는 열린 모드로 남아 간격이 0을 지나 실패한다 (문제 기록 025 1.7). `bench_system_speed.jl`의 예제 구조 검사에서는 `magnetic_coil`처럼 따로 `MersenneTwister(13)`을 쓴다. 022 단위 테스트 5가 이 예제도 `:dense`와 `:sparse`로 비교한다 (기존 테스트의 변경이 아니다).
4. 공용 파일 `benchmarks/actuator_fixtures.jl`: A1, A2를 만드는 함수 (패키지 부품, **`linear_solver=:sparse`**, 부품 추가 순서는 시제품 `build()`와 같다), 기준 CSV와 Simscape CSV 읽기, 상대 오차 함수 (시제품 `relative_error`와 같다).
5. 속도 측정 `benchmarks/compare/actuator_work_precision.jl` (Nuri 쪽). `magnetic_work_precision.jl`과 같은 형식: 문제 A1, A2, 방법 dopri5·bdf·ndf, rtol = 10^(−(3 + m/4)), m = 4, 6, ..., 48, atol = 1e-3 rtol, scd = −log10(세 출력의 최대 상대 오차, 기준 = `actuator_reference_<이름>.csv`), CSV 열 `problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s`. 풀이가 실패한 점(예: BDF의 "step size too small")은 scd와 시간을 NaN으로 쓰고 계속한다.
6. `benchmarks/compare/alternating_timing.jl`의 `MEASUREMENTS`에 `"actuator"`를 더한다: Nuri 스크립트 위 5번, MATLAB 함수 `simscape_actuator_timing`, 쌍 dopri5/ode45, bdf/ode15s, ndf/ode15s, 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.

## 단위 테스트 (`packages/NuriNetwork/test/reluctance_actuator.jl`, `runtests.jl`에 더한다)

1. 인터페이스: `port_domains`, 내부 미지수 1, 상태 1, 감시 함수 1, 방향 (1,), `is_linear` false, 출력 0. `initial_mode`는 기본값에서 0, `initial_gap_m = minimum_gap_m`이면 1. `initial_states(ReluctanceForceActuator(; initial_gap_m=3e-3)) == [3e-3]`.
2. 검사 오류: `minimum_gap_m=0`, `initial_gap_m=5e-8` (xmin 1e-7보다 작음), `area_m2=0`, `relative_permeability=-1`, `contact_stiffness_N_m=0`, `contact_damping_N_s_m=0`, `initial_gap_m=NaN`. CLI에서 `x0 = 1e-8`이면 오류.
3. 정적 값 (`NuriSystem.outputs!(y, block, [x], Float64[], 0.0)`): `MMFSource(; mmf_A=100)` (N = m1, S = `ground`), m1 − `FluxSensor` − m2, 구동기 (N = m2, S = `ground`, R = a, C = `ground`, xmin 1e-7, A 1e-4, μr 1, K 1e6, D 500), a − `ForceSensor` − `ground`. 출력 [자속, 힘]. 상대 1e-12 안에서 같다.

| 경우 | 상태 x | 자속 [Wb] | 힘 [N] |
|---|---|---|---|
| 열림 (x0 2e-3) | 1e-3 | 1.2566370614359175e-5 | −0.6283185307179587 |
| 접촉 (x0 = xmin = 1e-7) | 5e-8 | 0.12566370614359176 | −6.283185302179589e7 |

4. A2 (DOPRI5 rtol 1e-10, atol 1e-13): 기준해와 상대 3e-10 안 (시제품 8.8e-11), 사건 1개, 사건 시각과 4.707478321732e-3 s의 차이 ≤ 1e-12 s (시제품 2.4e-14 s).
5. 튀어 나옴 R1 (모드 1 → 0, 닫힌 해): 자기 쪽 m1 − 구동기 (N = m1, S = `ground`), m1 − `FundamentalReluctance(1e5)` − `ground` (자속 0). 기계: a에 `Mass(; mass_kg=0.01, initial_velocity_m_s=-1)`, 구동기 R = a, C = `ground` (x0 1e-3, xmin 1e-7, A 1e-4, K 1e6, D 20), a − `TranslationalMotionSensor` − `ground` (출력 [속도, 위치]). 닫힌 해 (ωₙ = 1e4 rad/s, ζ = 0.1, ω_d = ωₙ √(1 − ζ²)):
   - 접촉 t₁ = (x0 − xmin)/1 = 9.999e-4 s. 그 전에는 위치 −t, 속도 −1.
   - 접촉 중 τ = t − t₁, 침투 y = e^{−ζωₙτ} sin(ω_d τ)/ω_d. 위치 = xmin − y − x0, 속도 = −dy/dt.
   - 떨어짐 t₂ = t₁ + π/ω_d = 1.315641941699828e-3 s. 그 뒤 속도 e^{−ζωₙπ/ω_d}로 등속.
   - 판정 (DOPRI5 rtol 1e-10, atol 1e-13, t_end = 2e-3, n_steps = 100): 사건 2개, 시각이 t₁, t₂와 각각 1e-12 s 안, 위치 오차 ≤ 1e-12 m (1 mm의 1e-9), 속도 오차 ≤ 1e-9 m/s. 시제품: 사건 시각 차이 4e-19 s와 4.6e-15 s, 위치 8.2e-14 m, 속도 1.2e-10 m/s.
6. CLI 예제(A1)가 API로 만든 같은 시스템과 `==`로 같다 (024 테스트 7과 같은 형식).

## 벤치마크 (`benchmarks/bench_reluctance_actuator.jl`, 줄 `ACTUATOR <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> event_s=<사건 시각 오차>`)

| 검사 | 판정 |
|---|---|
| B1 기준해 | A1, A2 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 세 출력의 상대 오차 (기록 101개의 최대 절대 오차 / 기준 최대 크기, 셋 중 최대) ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이 ≤ 3e-8 (시제품 최대 7.4e-9) |
| B3 사건 | A2의 rtol 1e-10 결과: 사건 1개, 시각 오차 ≤ 1e-12 s (시제품 DOPRI5 2.4e-14, BDF 3.2e-13, NDF 1.3e-13). A1은 사건 0개. `event_s`는 A1에서 `none` |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| A1 | 6e-7, 5e-9, 5e-11 | 2e-5, 3e-7, 3e-8 | 2e-5, 2e-7, 3e-8 |
| A2 | 3e-6, 2e-8, 3e-10 | 7e-5, 1e-6, 3e-8 | 2e-4, 2e-6, 3e-8 |

시제품 측정 (희소와 조밀이 같은 값):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| A1 | 1.78e-7, 1.60e-9, 1.63e-11 | 3.52e-6, 9.12e-8, 7.37e-9 | 3.39e-6, 6.07e-8, 6.87e-9 |
| A2 | 6.82e-7, 6.66e-9, 8.84e-11 | 2.03e-5, 3.01e-7, 7.32e-9 | 3.47e-5, 4.82e-7, 6.87e-9 |

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~6, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 022 B4의 `build_s` 같은 실행 시간 값은 문자 비교에서 뺀다, 문제 기록 023 1.8).
3. 루트 `Pkg.test()` 통과.
4. `actuator_work_precision.jl`이 CSV를 쓴다 (문제 2개 × 방법 3개 × rtol 23개 = 138줄). 시제품 시험 실행(2026-11-29, m = 4~48, 희소 경로)을 `alternating_timing.jl`의 판정 함수로 시험 MATLAB CSV와 비교하니 6개 쌍 모두 맞춘 점 15개, 시간 비 최대 0.54 (A2 dopri5/ode45)였다. 속도 판정(번갈아 측정 10회차)은 검수 에이전트가 한다.

## 기존 테스트 변경

없음.

## 범위 밖

- Slider-Crank (크랭크 포트의 관성과 흔한 연결이 입력 구동 종속 상태를 만든다. 019 범위 밖): 뒤로 미룬다 (1.1).
- 물리 신호 블록: 다음 작업 026.
- `linear_solver = :auto`의 기준 (미지수 100개): 바꾸지 않는다. 이 작업의 모델과 예제만 `:sparse`를 고른다 (1.4).
- Simulink `AutoScaleAbsTol`과 같은 허용 오차 자동 조정: 넣지 않는다 (1.3).

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 025는 구동기 하나만 | 상태 의존 비선형 결합과 접촉 사건(모드 전환)이 있는 유일한 자기 블록이다. Slider-Crank는 입력 구동 종속 상태가 필요해 수치 기능이 다르다. 묶음 규칙: 새 수치 기능이 다르면 작업을 나눈다 | 024 1.1, 021에서 Slider-Crank를 미룬 것 |
| 릴럭턴스를 모드별 식으로 씀 | Simscape `max(x, xmin)`은 사건 면에서 꺾인다. 참 궤적에서 같은 값이므로 비교 대상이 바뀌지 않고, 접촉을 건너는 걸음의 정확도가 허용 오차를 따른다 | 1.2. 014의 사건 규칙(감시 함수 면에서 모드를 바꾼다) |
| 내부 미지수 φ와 Δmmf = R φ (릴럭턴스 형) | Simscape 식과 같은 형이다. 투과도 형 φ = Δmmf/R은 x → 0에서 발산한다 | 024 `VariableReluctance` (내부 자속) |
| 모델과 예제가 `:sparse`를 고름 | 조밀 경로에서 우변 시간의 절반이 LU 분해였다. 022의 블록 삼각 분해가 이 13개 미지수 회로를 1×1 블록 13개로 나누어 2.7배 빠르고 결과는 같다 (022 테스트 5 형식의 비교에서 출력 차이 2.1e-14). 판정 규칙과 MATLAB 설정은 그대로다 | 1.4, 022 `rc_grid_sparse` 예제 |
| MATLAB `AutoScaleAbsTol`을 기본값(on) 그대로 둠 | 측정 규칙은 측정 전에 정했다 (`docs/timing-method.md`). Simscape 기본 동작과 비교한다 | 1.3, `timing-method.md` "측정 전에 정함" |
| B1 한계는 측정의 3배 | 023, 024와 같은 규칙 | 024 B1 |
