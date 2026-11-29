# 027a — Simscape Foundation 지연과 주기 추정기 (물리 신호 6개)

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 2), `docs/tasks/026-physical-signal-blocks.md`(같은 형식의 이전 작업), `docs/problems/027-signal-delays-discrete.md`를 읽는다. 참고: `benchmarks/matlab/simscape_delay.m`(Simscape 시험 모델 D1~D3), `benchmarks/matlab/simscape_delay_timing.m`(Simscape 속도 측정), `prototypes/027-delay/delay_prototype.jl`(과거 값 보관, 블록 6개, 걸음 제한을 덮어쓰기로 짧게 만든 시제품, 모델 `build_d1()`~`build_d3()`, 기준해, B1 측정). 시제품은 코드 규칙을 따르지 않는다 (전역 `STEP_CAP`, `P`가 붙은 짧은 이름, 한 줄 정의). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 014~026의 규칙은 그대로 둔다.

## 목표

1. NuriSystem에 과거 신호 값 보관(지연 버퍼)을 더하고, 그것을 쓰는 Simscape Foundation 물리 신호 블록 6개를 더한다: PS Constant Delay, PS Variable Delay, PS Constant Offset Estimator, PS RMS Estimator, PS Harmonic Estimator (Amplitude, Phase), PS Harmonic Estimator (Real, Imaginary). 027의 나머지 5개(Sample & Hold, Counter, 난수 2개, Repeating Sequence)와 재설정·외부 처음값은 027b다 (문제 기록 027 1.1).
2. NuriODE의 가변 간격 방법에 최대 걸음 `maximum_step_s`를 더한다 (MATLAB `MaxStep`과 같은 뜻).
3. 시험 모델 D1~D3을 독립 기준해와 Simscape에 비교하고, 같은 정확도 속도를 Simscape와 비교한다.

## 배경

### 블록과 식 (Simscape R2026a 소스 `+foundation/+signal`, 보호되지 않은 파일)

u, u₁, u₂, u₃은 입력 포트 1, 2, 3, y는 출력이다. T = 1/f0 [s]는 기본 주기다.

| Simscape 블록 | Nuri | 식 |
|---|---|---|
| PS Constant Delay | `ConstantDelay` | t ≥ τ이면 y = u(t − τ), 아니면 y = InputHistory |
| PS Variable Delay | `VariableDelay` | 입력 (u, d, h). t − d ≥ 0이면 y = u(t − d), 아니면 y = h(t) (현재 시각의 세 번째 입력). 0 ≤ d ≤ MaxDelayTime이어야 한다 |
| PS Constant Offset Estimator | `ConstantOffsetEstimator` | t ≥ T이면 y = f0 ∫_{t−T}^{t} u dt′, 아니면 0 |
| PS RMS Estimator | `RMSEstimator` | t ≥ T이면 y = √\|f0 ∫_{t−T}^{t} u² dt′\|, 아니면 0 |
| PS Harmonic Estimator (Amplitude, Phase) | `HarmonicAmplitudePhaseEstimator` | re = f0 ∫ u sin(2π n f0 t′), im = f0 ∫ u cos(2π n f0 t′) (적분 구간 [t − T, t]). A = 2√(re² + im²), Φ = A ≥ amplMin이면 atan2(im, re), 아니면 0. t < T이면 A = Φ = 0 |
| PS Harmonic Estimator (Real, Imaginary) | `HarmonicRealImaginaryEstimator` | Re = 2 f0 ∫ u sin(2π n f0 t′), Im = 2 f0 ∫ u cos(2π n f0 t′) (구간 [t − T, t]). t < T이면 0 |

- Simscape 식: 지연은 `delay(U, DelayTime, History = …)`, 추정기는 `integ(expr, T)` (T 동안의 이동 적분). Simscape는 t < T에서 추정기 출력이 0이다 (준비 조사에서 확인: 0부터 적분, 처음 값 연장, 해석적 연장이 모두 맞지 않음).
- Simscape 포트: Variable Delay는 LConn(1) = U, LConn(2) = DelayTime, LConn(3) = InputHistory. Harmonic 추정기의 출력은 RConn(1) = A 또는 Re, RConn(2) = Φ 또는 Im.
- Variable Delay의 t − d < 0 구간은 시작 뒤에 다시 올 수 있다 (D3: t − d가 0.0268 s에서 양, 0.0814 s에서 음, 0.6865 s에서 다시 양이 된다). 그 구간의 출력은 늘 현재 시각의 h다. Simscape D3과 1.1e-4 안에서 같다.

### 과거 값 보관 (시제품 `HistoryP`, `lookup`)

- **기록 시각:** 받아들인 걸음마다 왼쪽 끝 tₗ에서 오른쪽 끝 tᵣ까지 다섯 마디 tₗ, tₗ + h/4, tₗ + h/2, tₗ + 3h/4, tᵣ의 값을 보관한다 (h = tᵣ − tₗ, 안의 세 점은 풀이기의 밀집 출력 `interpolate_state!`로 만든 상태에서 계산한 값). 왼쪽 끝은 앞 걸음의 오른쪽 끝과 같은 마디다.
- **구간(segment):** 사건이 끊는다. 사건으로 끝난 걸음의 오른쪽 끝(사건 전 상태)이 구간을 닫고, 사건을 적용한 뒤의 첫 마디(같은 시각, 사건 뒤 상태)가 새 구간을 연다. 시작 시각의 첫 마디가 첫 구간을 연다.
- **조회 (시각 τ의 값):**
  1. τ가 첫 마디보다 앞이면 값이 없다 (블록이 지연 구간이 아니므로 쓰지 않는다).
  2. 시작 마디의 시각이 τ 이하인 마지막 구간을 고른다 (같은 시각이면 새 구간, 즉 사건 뒤 값).
  3. 구간에 마디가 하나뿐이면 그 값이다.
  4. τ를 품는 걸음을 고르고, 그 걸음의 마디 다섯 개로 4차 Lagrange 보간을 한다. 걸음 경계를 넘는 묶음을 쓰지 않는다 (문제 기록 027 1.4: 걸음 경계를 넘은 묶음이 D2 rtol 1e-12에서 정확도를 1000배 떨어뜨렸다).
  5. 미분을 함께 보관한 블록(주기 추정기의 상태와 그 적분 함수)은 이웃 두 마디의 3차 Hermite 보간을 쓴다.
  6. τ가 마지막 마디보다 뒤인 경우: Constant Delay와 추정기는 걸음 상한(아래) 때문에 반올림 몇 ulp만 넘으므로 마지막 걸음의 다항식을 쓴다. Variable Delay는 d가 걸음보다 짧을 수 있다. 그때는 마지막 구간의 끝 마디 최대 4개와 현재 입력 (t, u₁)을 마디로 한 Lagrange 보간을 쓴다 (d = 0이면 정확히 u₁(t), 문제 기록 027 1.6).
- **걸음 상한:** 블록마다 상한 `block_maximum_step_s`가 있다: Constant Delay τ, 추정기 T, 그 밖의 블록 Inf. 시뮬레이션은 모든 블록의 최솟값을 풀이기의 최대 걸음으로 쓴다. 이 상한이면 걸음 안의 단계 시각 t에서 t − τ와 t − T가 이미 보관한 과거 안에 있다.
- **보관 길이:** 블록마다 되돌아보는 길이 L이 있다: Constant Delay τ, Variable Delay MaxDelayTime, 추정기 T. 마지막 마디 시각에서 L을 뺀 시각보다 오른쪽 끝이 앞선 걸음은 버릴 수 있다. 그런 걸음이 256개 이상 쌓이면 한꺼번에 버린다 (구간을 통째로 비우면 그 구간도 버린다). 조회 결과는 버리기 전과 같아야 한다.

### 사건과 모드

모든 사건은 종료 사건이다. 026의 `refresh_mode!` 규칙(현재 모드의 닫힌 구간이면 지킴)을 따른다.

| 블록 | 모드 | 감시 함수 (방향) | 사건 뒤 |
|---|---|---|---|
| ConstantDelay | 0 = t < τ (InputHistory), 1 = 지연 | g = t − b₁ (+1). b₁은 끊김 목록의 첫 시각, 목록이 비면 g = −1 | 모드 1. `refresh_mode!`는 모드를 t < τ ? 0 : 1로 정하고, 시각이 t 이하인 끊김을 목록에서 뺀다 |
| VariableDelay | 0 = t − d < 0 (h), 1 = 지연 | g = t − d (0) | 모드 반대. `start_mode!`는 t − d ≥ 0이면 1. `refresh_mode!`는 t − d > 0이면 1, < 0이면 0, = 0이면 그대로 |
| 추정기 4개 | 0 = t < T (출력 0), 1 = 추정 | g = t − T (+1) | 모드 1. `refresh_mode!`는 t < T ? 0 : 1 |

- **ConstantDelay의 끊김 목록 (문제 기록 027 1.3, 1.5):** 처음 목록은 [τ]다. 새 구간을 여는 마디를 보관할 때 이 블록의 입력 값이 앞 구간을 닫은 마디의 입력 값과 다르면 (`!=`) (그 시각 + τ)를 목록 끝에 더한다. 입력이 연속이면 사건이 늘지 않는다 (D1 6개, D2 1개). 모든 구간 시작마다 + τ 사건을 두면 한 블록의 사건이 다른 블록의 구간을 다시 나누어 사건이 연쇄로 는다 (D1에서 6개 → 215개). 입력 계단을 지연한 D3에서 이 규칙은 사건 1개로 DOPRI5 적분 오차를 최대 10배 줄였다.

### Simscape 모델 (`simscape_delay.m`, 2026-11-30, ode15s RelTol 1e-6 AbsTol 1e-9)

| 모델 | 구성 (시제품 `build_d1`~`build_d3`와 같다) | 시간 | 출력 | Simscape 대 기준해 |
|---|---|---|---|---|
| D1 | u = Sine (A 1, bias 0.3, 1.3 Hz, φ 0.4). Constant Delay (τ 0.23, InputHistory 0.5)(u). Variable Delay (MaxDelayTime 1)(u, d = Sine (A 0.1, bias 0.15, 0.5 Hz), h = Ramp (기울기 2, 처음 0.5)). Constant Offset, RMS, Harmonic (A, Φ), Harmonic (Re, Im) (f0 1.3, n 1)(u) | 3 s | 8: 지연, 가변 지연, offset, rms, A, Φ, Re, Im | 6.2e-4 (가변 지연) |
| D2 | dx/dt = 1 − 2y, y = Constant Delay (x; τ 0.21, InputHistory 0.5), x(0) = 0 | 2 s | 2: x, y | 9.1e-5 |
| D3 | Step (0.3123 s, 0 → 1, 사건) → Constant Delay (τ 0.2537, InputHistory −0.5) → Integrator (x0 0). Variable Delay (MaxDelayTime 1)(sin(2π 1.7 t), d = 0.5 − 0.48 cos(2π t), h = 0.3 − t). u = 0.2 + sin(2π 1.1 t) + 0.3 sin(2π 2.2 t + 0.7) + 0.02 sin(2π 3.3 t + 1.1)에 Harmonic (A, Φ) n = 2, n = 3 (amplMin 0.05), Harmonic (Re, Im) n = 2 (f0 1.1) | 2.5 s | 9: 지연, 적분, 가변 지연, A₂, Φ₂, A₃, Φ₃, Re₂, Im₂ | 3.5e-3 (A₃, 크기 0.02에 대한 상대값) |

- 지연 시간과 끊김 시각은 기록 시각(0.03, 0.02, 0.025 s 간격)과 겹치지 않는다 (문제 기록 027 1.2).
- Simscape 지연과 추정기의 정확도는 허용 오차를 따르지 않는다 (문제 기록 027 1.7). 그래서 B2 한계가 느슨하다. 의미(식)는 D1~D3의 Simscape 비교로 확인했다: t < T의 0, 가변 지연의 h 구간과 재진입, n = 2, 3, amplMin 분기.
- 기준해 (`delay_prototype.jl`): D1과 D3은 닫힌 꼴 (D3의 추정기는 t ≥ T에서 상수: A₂ = 0.3, Φ₂ = 0.7, A₃ = 0.02, Φ₃ = 0, Re₂ = 0.3 cos 0.7, Im₂ = 0.3 sin 0.7). D2는 단계법 (구간 [kτ, (k+1)τ]마다 BigFloat 다항식).
- 파일: `benchmarks/data/delay_reference_<이름>.csv`, `benchmarks/data/simscape_delay_<이름>.csv` (열: t, 출력들. 첫 줄은 출력 이름).
- **상대 오차의 정의 (B1, B2, 속도 측정 모두):** 출력마다 (기록 101개의 최대 절대 오차) / (기준의 최대 크기)를 구하고 그중 최대를 쓴다. 기준의 최대 크기가 0인 출력(D3의 Φ₃)은 나누지 않는다 (문제 기록 027 1.9).

## 구현할 것

1. **NuriODE 최대 걸음.** `DormandPrince`, `BDF`, `NDF`에 키워드 `maximum_step_s=Inf` [s]를 더한다 (양수이거나 Inf. 0, 음수, NaN은 `ArgumentError`). 함수 `with_maximum_step(method, maximum_step_s)`는 다른 설정이 같고 최대 걸음이 min(기존, 새 값)인 방법을 돌려준다 (내보낸다).
   - DOPRI5: 적분기의 최대 걸음 = min(t_end − t₀, 방법의 최대 걸음). 시작 걸음(HINIT)의 상한에도 쓴다. 사건 뒤 재시작도 같은 방법으로 적분기를 만드므로 상한이 유지된다.
   - BDF/NDF: 시작 걸음과 간격을 바꿀 때(`change_step!`) 새 간격이 최대 걸음보다 크면 최대 걸음으로 줄이고 보간 비율도 같이 줄인다.
   - 기본값 Inf에서 기존 계산은 비트 단위로 같아야 한다 (기존 벤치마크 줄 불변).
   - CLI: `[simulation]`의 선택 키 `maximum_step` (dopri5, bdf, ndf만. 고정 간격 방법에 주면 기존 키들과 같은 형식의 `ArgumentError`).
2. **NuriSystem 과거 값 보관** (새 파일 `packages/NuriSystem/src/signal_history.jl`): 위 "과거 값 보관"의 자료 구조 `SignalHistory` (구간 → 걸음 → 마디. 마디마다 값 벡터와 선택적 미분 벡터), 보관, 조회, 버리기 함수. 블록 인터페이스 세 함수를 더한다: `records_history(block) = false`, `record_history!(internal_state, block, x, u, t, new_segment)`, `block_maximum_step_s(block) = Inf`, `history_lookback_s(block)`. 조회는 한 번에 할당 없이 하지 않아도 된다 (속도 여유가 크다: 시제품 시간 비 최대 0.08).
3. **기록 경로** (`simulate.jl`의 `record_dense_outputs!`): `records_history`가 참인 블록이 하나라도 있을 때만 아래 순서로 보관한다. 없으면 기존 반복문을 그대로 쓴다 (기존 출력과 시간 불변).
   1. 시작 시각의 기록 뒤에 모든 기록 블록에 첫 마디를 보관한다 (`new_segment = true`).
   2. `advance_step!` 뒤 시각이 앞 호출과 같으면 (사건을 적용한 재시작) 사건 뒤 상태로 새 구간의 첫 마디를 보관한다.
   3. 아니면 θ = 1/4, 1/2, 3/4의 밀집 출력 상태와 오른쪽 끝 상태로 마디 네 개를 보관한다. 사건으로 끝난 걸음도 같다 (오른쪽 끝은 사건 전 상태).
   4. 마디 하나의 보관: 그 시각과 상태로 `evaluate_all_outputs!`를 부르고, 기록 블록마다 입력을 모아 `record_history!`를 부른다.
   - 이 보관은 출력 기록 시각을 처리하기 전에 한다 (기록 시각의 출력이 그 걸음까지의 과거를 쓴다).
4. **걸음 상한과 경로 검사** (`simulate`, `simulate_events`): 모든 블록의 `block_maximum_step_s` 최솟값이 유한하면 `with_maximum_step`으로 방법을 바꾼다. `records_history`가 참인 블록이 있는데 방법이 고정 간격(Euler, Heun, RK4)이거나 연동 블록(`CoSimulationBlock`)이 있으면 `ArgumentError` ("delay and periodic estimator blocks need DormandPrince, BDF or NDF without co-simulation" 같은 영어 문장). 이 경로들은 과거를 보관하지 않아 출력이 조용히 InputHistory에 머물기 때문이다.
5. **블록** (새 파일 `signal_delays.jl`: ConstantDelay, VariableDelay; `signal_estimators.jl`: 추정기 4개). 모두 내보낸다. 키워드 생성자, docstring에 식·단위·모드. 기본값은 Simscape 기본값이다.

| 블록 | 생성자 (기본값) | 입력/출력/상태/사건, 직통 | CLI 종류와 키 (Simscape 이름) |
|---|---|---|---|
| `ConstantDelay` | `ConstantDelay(; delay_s=1, input_history=0)` | 1/1/0/1, 직통 없음 | `constant_delay`: `DelayTime`, `InputHistory` |
| `VariableDelay` | `VariableDelay(; maximum_delay_s=10)` | 3/1/0/1, 직통 있음 | `variable_delay`: `MaxDelayTime` |
| `ConstantOffsetEstimator` | `ConstantOffsetEstimator(; f0_Hz=60)` | 1/1/1/1, 직통 없음 | `constant_offset_estimator`: `f0` |
| `RMSEstimator` | `RMSEstimator(; f0_Hz=60)` | 1/1/1/1, 직통 없음 | `rms_estimator`: `f0` |
| `HarmonicAmplitudePhaseEstimator` | `HarmonicAmplitudePhaseEstimator(; f0_Hz=60, harmonic=1, amplitude_minimum=0.001)` | 1/2/2/1, 직통 없음 | `harmonic_amplitude_phase_estimator`: `f0`, `n`, `amplMin` |
| `HarmonicRealImaginaryEstimator` | `HarmonicRealImaginaryEstimator(; f0_Hz=60, harmonic=1)` | 1/2/2/1, 직통 없음 | `harmonic_real_imaginary_estimator`: `f0`, `n` |

   - 검사 (`ArgumentError`, 영어 문장): 모든 수 유한; delay_s > 0; maximum_delay_s > 0; f0_Hz > 0; harmonic는 양의 정수; amplitude_minimum ≥ 0. 실행 중 Variable Delay의 d가 [0, maximum_delay_s] 밖이면 `ArgumentError` ("delay time must be within [0, MaxDelayTime]" 같은 문장).
   - 추정기의 상태 Z는 적분 Z′ = g(u, t)이고 처음값 0이다. g는 offset u, RMS u², Harmonic 둘 (u sin(2π n f0 t), u cos(2π n f0 t)). 출력은 ΔZ = Z(t) − Z(t − T)의 함수 (위 표). 과거 마디에 Z와 g를 함께 보관한다 (Hermite).
   - ConstantDelay와 VariableDelay는 입력 u₁만 보관한다 (미분 없음, Lagrange).
   - 기본 `outputs!` (사건 경로 밖에서 부르는 정적 출력)는 모드 0의 값이다: ConstantDelay InputHistory, VariableDelay u₃, 추정기 0.
6. **CLI** (`case_solver.jl`의 `__init__`): 위 표의 종류를 등록한다. `[simulation]`의 `maximum_step` (구현 1).
7. **예제** `examples/system/ps_delay_feedback.toml`: 모델 D2, method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 2, n_steps = 100. 예제를 모두 도는 기존 검사 세 개를 확인했다 (025 1.7 교훈): `benchmarks/bench_system_speed.jl`의 구조 검사는 t = 0에서 지연 출력이 상수(InputHistory)라서 누락 0이다. 기존 예제의 난수 순서를 지키기 위해 `ps_pi_control`과 같은 이름 목록에 `ps_delay_feedback`을 더한다 (따로 `MersenneTwister(13)`). `packages/NuriSystem/test/system_speed.jl`의 "희소와 밀집 BDF 끝 값"은 사건 없이 `solve_ode`로 두 번 풀어 비교하므로 (지연 출력은 모드 0에 머문다) 같은 값이 나온다. `packages/NuriNetwork/test/sparse_network.jl`은 회로망 예제만 돈다.
8. 공용 파일 `benchmarks/delay_fixtures.jl`: D1~D3을 만드는 함수 (패키지 블록, 블록 추가 순서와 이름은 시제품 `build_d1`~`build_d3`와 같다. 시제품 `SineP(A, bias, ω, φ)`는 `SineWave(; amplitude=A, bias=bias, frequency_Hz=ω/2π, phase_rad=φ)`, `RampP(slope, initial)`은 `Ramp(; slope, initial_output=initial, zero_crossing=false)`, `EstimatorP(:offset, f0)` 등은 위 표의 블록), 출력 행렬 (시제품 `d1_outputs`~`d3_outputs`와 같은 순서), 기준 CSV와 Simscape CSV 읽기, 상대 오차 (위 정의).
9. 속도 측정 `benchmarks/compare/delay_work_precision.jl` (Nuri 쪽): 문제 D1, D2, D3, 방법 dopri5·bdf·ndf, rtol = 10^(−(3 + m/4)), **m = −8, −6, ..., 44** (rtol 1e-1~1e-14. Simscape 정확도가 낮아서 느슨한 쪽으로 넓혔다, 문제 기록 027 1.7), atol = 1e-3 rtol, scd = −log10(상대 오차), CSV 열 `problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s`. 시간 측정 방법은 `signal_work_precision.jl`과 같다. 풀이가 실패한 점은 scd와 시간을 NaN으로 쓰고 계속한다.
10. `benchmarks/compare/alternating_timing.jl`의 `MEASUREMENTS`에 `"delay"`를 더한다: Nuri 스크립트 위 9번, MATLAB 함수 `simscape_delay_timing`, 쌍 dopri5/ode45, bdf/ode15s, ndf/ode15s, 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.

## 단위 테스트 (`packages/NuriSystem/test/signal_delays.jl`, `runtests.jl`에 더한다; NuriODE 부분은 `packages/NuriODE/test/`의 알맞은 파일)

1. 블록마다 입력·출력·상태·사건 수, 직통 여부, `records_history`, `block_maximum_step_s` (ConstantDelay τ, 추정기 1/f0, VariableDelay Inf), `history_lookback_s`.
2. 검사 오류: `ConstantDelay(; delay_s=0)`, `ConstantDelay(; input_history=NaN)`, `VariableDelay(; maximum_delay_s=0)`, `RMSEstimator(; f0_Hz=0)`, `HarmonicAmplitudePhaseEstimator(; harmonic=1.5)`, `HarmonicRealImaginaryEstimator(; harmonic=0)`, `HarmonicAmplitudePhaseEstimator(; amplitude_minimum=-1)`, `DormandPrince(; maximum_step_s=0)`, `BDF(; maximum_step_s=NaN)`. D1에서 d 원천의 bias를 −0.2로 바꾸면 `simulate`가 `ArgumentError`. D2를 `RK4()`로 풀면 `ArgumentError`. CLI `method = "rk4"`에 `maximum_step` → 오류.
3. 과거 값 보관 (`SignalHistory` 직접): (a) 한 구간의 걸음 두 개에 4차 다항식 p(t)의 마디를 보관하면 걸음 안의 조회가 p와 1e-13 안. (b) 구간 경계 시각 tₑ에서 앞 구간이 1, 새 구간이 2이면 조회(tₑ) = 2, 조회(tₑ − 1e-9) = 1. (c) 미분을 함께 보관한 3차 다항식은 Hermite 조회가 1e-13 안. (d) 버리기: 걸음 300개를 보관하고 잘라낼 시각 tᶜ로 버린 뒤, tᶜ 이후 조회 결과가 버리기 전과 `==`로 같고 보관한 걸음 수가 줄었다.
4. 모델 D1, D2, D3 (DOPRI5 rtol 1e-10, atol 1e-13): 기준해와 상대 오차가 B1 한계 안. 사건 시각: D2의 사건 하나가 0.21 s와 1e-12 s 안. D3의 사건 9개에 0.2537 s와 0.5660 s (= 0.3123 + 0.2537, 끊김 전파)가 각각 1e-12 s 안에 있다.
5. d = 0 되먹임: x′ = −y, y = VariableDelay(x, d = 0, h = 1), x(0) = 1, 1 s. DOPRI5 rtol 1e-8 atol 1e-11에서 max\|x − e^{−t}\| ≤ 3e-9, BDF ≤ 6e-8 (시제품 9.5e-10, 1.96e-8).
6. 최대 걸음 (NuriODE): dy/dt = −y, y(0) = 1, 1 s를 `maximum_step_s=0.05`로 풀면 DOPRI5와 BDF 모두 받아들인 걸음 수 ≥ 20. 기존 예제 하나(사건 없음)를 `maximum_step_s=Inf`를 명시한 방법과 기본 방법으로 풀면 `==`로 같다.
7. CLI 예제 (D2)가 fixture D2와 `==`로 같다. 새 CLI 종류마다: 위 표의 키로 만든 블록 하나짜리 TOML 사례(입력은 `constant`와 `sine_wave` 블록)를 `run_case`로 풀어, 같은 매개변수의 API 시스템과 출력이 `==`로 같다.

## 벤치마크 (`benchmarks/bench_signal_delays.jl`, `benchmarks/run.jl`에 더한다, 줄 `DELAY <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<수>`)

| 검사 | 판정 |
|---|---|
| B1 기준해 | D1~D3 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이: D1 ≤ 2e-3, D2 ≤ 3e-4, D3 ≤ 2e-2 (Simscape 자체의 오차, 문제 기록 027 1.7) |
| B3 사건 | rtol 1e-10의 DOPRI5에서 사건 수: D1 6, D2 1, D3 9 (시제품). BDF·NDF는 사건 수를 출력만 한다 |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| D1 | 2e-4, 2e-6, 2e-8 | 4e-5, 6e-7, 1e-8 | 4e-5, 5e-7, 1e-8 |
| D2 | 4e-4, 2e-6, 7e-9 | 2e-5, 2e-7, 6e-9 | 2e-5, 2e-7, 4e-9 |
| D3 | 2e-4, 2e-6, 3e-8 | 2e-4, 3e-6, 5e-8 | 2e-4, 3e-6, 5e-8 |

시제품 측정 (2026-11-30): D1 DOPRI5 5.90e-5, 3.44e-7, 4.79e-9; BDF 1.23e-5, 1.73e-7, 3.26e-9; NDF 1.33e-5, 1.54e-7, 3.06e-9. D2 DOPRI5 1.13e-4, 4.76e-7, 2.21e-9; BDF 3.44e-6, 5.15e-8, 1.81e-9; NDF 5.38e-6, 5.06e-8, 1.33e-9. D3 DOPRI5 5.72e-5, 6.62e-7, 7.42e-9; BDF 4.29e-5, 7.09e-7, 1.42e-8; NDF 4.59e-5, 9.66e-7, 1.51e-8. Simscape 차이: D1 6.2e-4, D2 9.1e-5, D3 3.5e-3. D2 DOPRI5의 rtol 1e-6 값이 큰 이유는 문제 기록 027 1.10.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~7, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 022 B4의 `build_s` 같은 실행 시간 값은 문자 비교에서 뺀다).
3. 루트 `Pkg.test()` 통과.
4. `delay_work_precision.jl`이 CSV를 쓴다 (문제 3개 × 방법 3개 × rtol 27개 = 243줄). 시제품 시험 실행(2026-11-30, m = −8~44)을 판정 함수로 시험 MATLAB CSV와 비교하니 9개 쌍 모두 맞춘 점 10~13개, 시간 비 최대 0.08 (D3 ndf/ode15s)였다. 속도 판정(번갈아 측정 10회차)은 검수 에이전트가 한다.

## 기존 테스트 변경

없음. `benchmarks/bench_system_speed.jl`의 새 예제 이름 목록에 `ps_delay_feedback`을 더하는 것은 구현 7이다 (기존 줄 불변).

## 범위 밖

- 027b: PS Asynchronous Sample & Hold, PS Counter, PS Random Number, PS Uniform Random Number, PS Repeating Sequence, Integrator와 Transfer Function의 재설정과 외부 처음값 포트.
- 028: 벡터 신호.
- 고정 간격 방법과 연동 해석에서의 지연 (오류로 막는다).
- 끊김 전파의 다음 차수 (구간 시작 + 2τ, 미분의 끊김). 시제품에서 정확도 이득이 없었다 (문제 기록 027 1.3).
- Simscape의 지연 메모리 예산 같은 제한.

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 027을 027a (지연·추정기 6개)와 027b로 나눔 | 새로 필요한 수치 기능으로 나눈다: 과거 값 보관·걸음 상한 / 신호 가장자리 사건·옛 난수·입력으로 처음 상태 | 026 1.1의 묶음 규칙, 문제 기록 027 1.1 |
| 걸음 하나의 마디 5개로 보간 | 걸음 경계를 넘는 묶음은 걸음마다 다른 밀집 출력 다항식을 섞는다 | 문제 기록 027 1.4 (D2 rtol 1e-12의 scd 7.53 → 10.13) |
| 사건에서 구간을 끊고 같은 시각의 조회는 새 구간 | 사건 전후 값이 다르면 걸음 안의 보간이 끊김을 지나간다. 사건 시각 이후의 조회는 사건 뒤 값이어야 한다 | 026의 모드별 매끄러운 식 (025 1.2) |
| 끊김 전파는 첫 끊김과 입력이 실제로 뛴 경우만 | 모든 구간 시작을 전파하면 사건이 연쇄로 는다. 실제 도약만 전파하면 사건 1개로 오차가 10배 준다 | 문제 기록 027 1.3, 1.5 |
| 최대 걸음을 방법의 키워드로 둠 | 사건 뒤 재시작마다 적분기를 다시 만든다. 전역 상태는 AGENTS.md가 금지한다. MATLAB `MaxStep`과 같은 뜻이라 사용자에게도 쓸모가 있다 | 시제품의 전역 `STEP_CAP` (덮어쓰기) |
| 보관은 기록 블록이 있을 때만 | 마디마다 출력 전체를 계산하므로 기존 모델의 시간이 늘고, 대수 루프의 시작값이 바뀌면 기존 출력도 바뀔 수 있다 | 017~026의 "기존 출력 불변" |
| 고정 간격·연동 경로는 오류 | 과거를 보관하지 않으면 출력이 조용히 InputHistory에 머문다 | 014의 "조용히 건너뜀" |
| Variable Delay의 기록 끝 너머는 현재 입력을 끝 마디로 | d가 걸음보다 짧으면 외삽이 필요하다. 현재 입력은 직통 입력으로 이미 있다 | 문제 기록 027 1.6 |
| 속도 측정 격자를 느슨한 쪽으로 넓힘 | Simscape 정확도(scd 0.3~4.5)가 낮아 기존 격자(m ≥ 4)로는 같은 정확도 점이 모자란다 | 015의 격자 넓힘 (timing-method.md 4절) |
| B1 한계는 측정의 3배 | 023~026과 같은 규칙 | 026 B1 |
