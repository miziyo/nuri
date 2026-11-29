# 026 — Simscape Foundation 물리 신호 블록 (스칼라 27개)

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 2), `docs/tasks/025-reluctance-force-actuator.md`(같은 형식의 이전 작업), `docs/problems/026-physical-signal-blocks.md`를 읽는다. 참고: `benchmarks/matlab/simscape_signal.m`(Simscape 시험 모델 P1~P4), `benchmarks/matlab/simscape_signal_timing.m`(Simscape 속도 측정), `prototypes/026-signal/signal_prototype.jl`(블록 인터페이스로 짧게 만든 블록, 모델 `build_p1()`~`build_p4()`, 기준해, B1 측정). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 014~025의 규칙은 그대로 둔다.

## 목표

1. Simscape Foundation `Physical Signals` 라이브러리의 스칼라 블록 27개를 NuriSystem 신호 블록으로 더한다 (기존 블록을 쓰는 것 포함). 나머지 23개는 027, 028, 묶음 4로 나눈다 (문제 기록 026 1.1).
2. 시험 모델 P1~P4를 독립 기준해와 Simscape에 비교한다.
3. 같은 정확도 속도를 Simscape와 비교한다 (P2, P3, P4).

## 배경

### 블록과 Nuri 대응 (식은 Simscape R2026a 소스 `+foundation/+signal`)

물리 신호는 NuriSystem 블록 사이의 스칼라 신호다 (`connect!`). PS-Simulink 변환기는 항등이라서 따로 만들지 않는다. u, u₁, u₂, u₃은 입력 포트 1, 2, 3, y는 출력이다.

| Simscape 블록 | Nuri | 식 |
|---|---|---|
| PS Constant | 기존 `Constant(value)` | y = 값 |
| PS Step | 기존 `Step(t_step, before, after; zero_crossing=false)` (키워드 추가) | t < t_step이면 before, 아니면 after |
| PS Ramp | 새 `Ramp` | t < start_time이면 y0, 아니면 y0 + slope (t − start_time) |
| PS Sine Wave | 새 `SineWave` | y = A sin(ω t + φ) + bias. 주파수는 [Hz] 또는 [rad/s] 중 하나로 준다 |
| PS Add, PS Subtract | 기존 `Sum([1, 1])`, `Sum([1, -1])` | y = u₁ ± u₂ |
| PS Gain | 기존 `Gain(k)` | y = k u |
| PS Product | 기존 `Product(2)` | y = u₁ u₂ |
| PS Bias | 새 `Bias` | y = u + bias |
| PS Divide | 새 `Divide` | y = u₁ / u₂ |
| PS Math Function | 새 `MathFunction` | sin, cos, exp, log, pow10 (10^u), log10, square (u²), sqrt, reciprocal (1/u), tanh, pow (u^v) |
| PS Integrator | 기존 `Integrator(x0)` (포화 없음), 새 `LimitedIntegrator` (포화 Upper, Lower, Both) | dx/dt = u, y = x. 포화는 아래 "모드" |
| PS Transfer Function | 새 `TransferFunction` | lag: T dy/dt = u − y, y(0) = y0. leadlag: 상태 X, dX/dt = (u − X)/T2, y = X + (T1/T2)(u − X), X(0) = (T2 y0 − T1 u(0))/(T2 − T1) |
| PS State-Space | 새 `StateSpace` (단일 입출력) | E dx/dt = A x + B u, y = C x + D u. E는 정칙 |
| PS Abs | 기존 `Abs(; zero_crossing=false)` (키워드 추가) | y = \|u\| |
| PS Sign | 새 `Sign` | y = sign(u) |
| PS Max, PS Min | 새 `Max`, `Min` | Max: u₁ ≥ u₂이면 u₁, 아니면 u₂. Min: u₁ ≤ u₂이면 u₁ |
| PS Saturation | 새 `Saturation` | y = max(min(u, upper), lower) |
| PS Dead Zone | 새 `DeadZone` | y = min(u − lower, 0) + max(u − upper, 0) |
| PS Switch | 새 `ThresholdSwitch` | u₂ ≥ threshold이면 u₁, 아니면 u₃ |
| PS Floor, Ceil, Round, Fix | 새 `RoundingFunction(kind)` (`:floor`, `:ceil`, `:round`, `:fix`) | floor, ceil, 반올림 (0.5는 0에서 먼 쪽), 0 쪽으로 자름 |
| PS Terminator | 새 `Terminator` (입력 1, 출력 0) | — |
| PS Signal Specification | 새 `SignalSpecification` | y = u |

- 기존 `Switch(threshold)`는 그대로 둔다 (u₂ > threshold이면 u₁, 시작할 때 u₂ = threshold이면 u₃). PS Switch는 같음에서 u₁이라서 새 블록으로 만든다.
- 기존 `Step`과 `Abs`의 기본 동작(사건 없음)은 바꾸지 않는다. `zero_crossing=true`일 때만 아래 모드와 감시 함수를 쓴다.
- Simscape `ZeroCross` 선택 사항이 있는 블록(Ramp, Abs, Max, Min, Saturation, Dead Zone, Switch)은 키워드 `zero_crossing`을 가진다. 새 블록의 기본값은 `true` (Simscape 기본값과 같다). `false`이면 모드와 감시 함수 없이 위 식을 그대로 계산한다 (`n_events = 0`).
- Sign, Floor, Ceil, Round, Fix, Step(키워드 `true`), LimitedIntegrator에는 선택 사항이 없다 (Simscape는 늘 사건을 찾는다). Step은 Nuri 기존 블록의 호환 때문에 기본값이 `false`다.

### 모드와 감시 함수 (꺾이거나 끊기는 블록)

걸음 안에서는 모드를 고정하고 모드의 매끄러운 식을 쓴다 (`simulation_output!`). 감시 함수가 0을 지나면 사건으로 모드를 바꾸고 적분을 다시 시작한다. 시제품의 `StepP`, `RampP`, `AbsP`, `SignP`, `ExtremeP`, `LimitsP`, `PSSwitchP`, `RoundingP`, `LimitedIntegratorP`가 아래와 같다. 모든 사건은 종료(terminal) 사건이다.

| 블록 | 모드 | 감시 함수 (방향) | 사건 뒤 모드 |
|---|---|---|---|
| Step, Ramp | 0 전, 1 후 | g = t − t₀ (+1) | 1 |
| Abs | s = ±1, y = s u | g = u (0) | −s |
| Sign | ±1 (u(0) = 0이면 0), y = 모드 | g = u (0) | 부호 반대 (0은 그대로) |
| Max, Min | 1 = u₁, 2 = u₂ | g = u₁ − u₂ (0) | 반대 |
| Saturation, Dead Zone | −1 아래, 0 가운데, 1 위 | g₁ = u − upper (0), g₂ = u − lower (0) | g₁: 위 ↔ 가운데, g₂: 아래 ↔ 가운데 |
| ThresholdSwitch | 1 = u₁, 0 = u₃ | g = u₂ − threshold (0) | 반대 |
| RoundingFunction | 정수 k, 구간 [lo(k), hi(k)] | g₁ = u − hi (+1), g₂ = u − lo (−1) | g₁: k + 1, g₂: k − 1 |
| LimitedIntegrator | 0 자유 (dx/dt = u), 1 위, −1 아래 (dx/dt = 0) | g₁ = x − xu (+1), g₂ = x − xl (−1), g₃ = 모드 1이면 u 아니면 1 (−1), g₄ = 모드 −1이면 u 아니면 −1 (+1) | g₁·g₂는 모드 0에서만 1·−1로, g₃·g₄는 해당 모드에서만 0으로. 다른 모드의 교차는 모드를 바꾸지 않는다 |

- RoundingFunction 구간: floor [k, k+1], ceil [k−1, k], round [k−½, k+½], fix: k > 0이면 [k, k+1], k < 0이면 [k−1, k], k = 0이면 [−1, 1].
- LimitedIntegrator는 Simscape와 같이 포화를 시작할 때 x를 한계값으로 바꾸지 않는다 (사건 시각의 x를 그대로 둔다). Upper만이면 xl = −Inf, Lower만이면 xu = +Inf다 (그 감시 함수는 늘 같은 부호다). 검사: xl < xu (Both), xl ≤ x0 ≤ xu.
- **사건 뒤 모드 갱신 (`refresh_mode!`)**: NuriSystem은 사건마다 모든 사건 블록의 `refresh_mode!`를 부른다. 이때 입력이 경계값과 정확히 같을 수 있다 (근 찾기의 오른쪽 끝). 그래서 `refresh_mode!`는 **현재 모드의 닫힌 구간 안이면 모드를 지키고**, 밖일 때만 입력에서 모드를 다시 계산한다 (시제품의 `limits_consistent`, `RoundingP`, `SignP`, `PSSwitchP` 메서드). 처음 모드(`start_mode!`)는 입력에서 계산한다: ThresholdSwitch는 u₂ ≥ threshold이면 1, RoundingFunction은 kind 함수의 값. 시제품에서 이 규칙이 없을 때 Sign, Floor, Round의 적분이 2e-2~6e-2 틀렸다 (문제 기록 026 1.2).
- LimitedIntegrator의 감시 함수는 방향이 고정이어야 한다. 양방향(0)으로 두면 위 포화를 벗어나는 순간 x − xu가 +ε에서 내려가는 것을 다시 들어가는 교차로 센다 (문제 기록 026 1.3).

### Simscape 모델 (`simscape_signal.m`, 2026-11-29)

| 모델 | 구성 (시제품 `build_p1`~`build_p4`와 같다) | 시간 | 출력 | Simscape 대 기준해 |
|---|---|---|---|---|
| P1 | Step (0.2372 s, 1 → 3), Ramp (기울기 2, 시작 0.1013 s, 처음 0.5), Sine (A 2, bias 0.5, 1.5 Hz, φ 0.3), Constant 0.7과 2, w = Sine (A 0.5, bias 1.5, 1 Hz). y1 = Add(Step, Ramp), y2 = Subtract(Sine, 0.7), y3 = Bias 1.25 (Gain −3 (Sine)), y4 = Divide(Product(Sine, Ramp), Add(2, Step)), Math Function 11가지 (w에, pow는 v = 1.7), y16 = Signal Specification(Sine), Terminator(Ramp) | 1 s | 16 | 1.8e-16 |
| P2 | s1 = Sine (A 1.3, 0.75 Hz), Step (0.4123 s, 0 → 1), s2 = Sine (A 3, bias −0.6, 1.25 Hz). o1 = Integrator (x0 0.2)(s1), o2 = TF lag (T 0.3, y0 0.1)(Step), o3 = TF leadlag (T1 0.5, T2 0.2, y0 0.05)(s1), o4 = State-Space (A [0 1; −4 −0.8], B [0; 1], C [1 0], D 0.5, E [1 0; 0 2], x0 [0.1; −0.2])(Step), o5 = Integrator 포화 Both (x0 0, xu 0.4, xl −0.3)(s2) | 2 s | 5 | 1.2e-9 |
| P3 | u = Sine (A 1.65, bias 0.3, 1 Hz, φ 0.2), v = Sine (A 0.9, 1.6 Hz, φ 1.0), c = Constant −0.25. Abs(u), Sign(u), Max(u, v), Min(u, v), Saturation(u; 0.8, −0.6), Dead Zone(u; 0.5, −0.4), Switch(u, v, c; 0.1), Floor(u), Ceil(u), Round(u), Fix(u)의 출력을 각각 Integrator (x0 0)로 적분한다 | 2 s | 11 (적분값) | 3.0e-9 |
| P4 | 전기: 제어 전압원 − 1 kΩ − 1 mF (r = 0, g = 0) − 기준, 커패시터 전압 센서. e = Step (0.05 s, 0 → 5 V) − 센서, 명령 = Saturation(4 e + z; ±12 V), dz/dt = 20 e (Gain 20 → Integrator) | 3 s | [센서 전압, 포화 출력, z] | 2.4e-9 |

- Simscape 포트: 제어 전압원 LConn(1) = +, RConn(1) = 신호, RConn(2) = −. 서로 이어지지 않은 물리 신호 묶음마다 Solver Configuration이 하나씩 있다. P4의 물리 신호 단위는 V, 적분 이득 1/s다.
- 기준해 (`signal_prototype.jl`): P1은 닫힌 해. P2는 닫힌 해 (o1, o2, o3)와 포화 적분기의 구간별 닫힌 꼴 (사건 시각은 128비트 BigFloat 이분법, 사건 6번: 0.2603, 0.3744, 0.6542, 0.8256, 1.4082, 1.6256 s), o4는 BigFloat RK4 (h = 1e-5 s, 계단 시각에서 나눔). P3은 경계(입력의 근)를 BigFloat 이분법으로 찾고 조각마다 닫힌 꼴로 적분 (경계 수: abs 4, sign 4, max 4, min 4, saturation 8, dead_zone 8, switch 6, floor 12, ceil 12, round 12, fix 12). P4는 BigFloat RK4 (h = 1e-5 s)와 사건 이분법 (사건: 0.05 s 계단, 0.881394060965 s 포화 끝).
- 파일: `benchmarks/data/signal_reference_<이름>.csv`, `benchmarks/data/simscape_signal_<이름>.csv` (열: t, 출력들. 첫 줄은 출력 이름).

## 구현할 것

1. 새 파일 `packages/NuriSystem/src/signal_sources.jl` (Ramp, SineWave), `signal_functions.jl` (Bias, Divide, MathFunction, SignalSpecification, Terminator), `signal_linear.jl` (LimitedIntegrator, TransferFunction, StateSpace), `signal_nonlinear.jl` (Sign, Max, Min, Saturation, DeadZone, ThresholdSwitch, RoundingFunction). 이름 `Rounding`은 Julia `Base.Rounding` 모듈과 겹쳐서 쓰지 않는다. 기존 `signal_blocks.jl`의 `Step`과 `event_signal_blocks.jl`의 `Abs`에 키워드 `zero_crossing`을 더한다 (기존 위치 인자 생성자와 기본 동작은 그대로). 모두 내보낸다. 키워드 생성자, docstring에 식·단위·모드.

| 블록 | 생성자 (기본값) | CLI 종류와 키 (Simscape 이름) |
|---|---|---|
| `Step` | `Step(t_step, before, after; zero_crossing=false)` | 기존 `step` (`t_step`, `before`, `after`)에 선택 키 `zero_crossing` |
| `Ramp` | `Ramp(; slope=1, start_time_s=0, initial_output=0, zero_crossing=true)` | `ramp`: `slope`, `start_time`, `initial_output`, `ZeroCross` |
| `SineWave` | `SineWave(; amplitude=1, bias=0, frequency_Hz=nothing, angular_frequency_rad_s=nothing, phase_rad=0)` (둘 다 없으면 1 Hz, 둘 다 주면 오류) | `sine_wave`: `amplitude`, `bias`, `frequency_SI` [Hz] 또는 `frequency_angular` [rad/s], `phase` |
| `Bias` | `Bias(bias)` | `bias`: `bias` |
| `Divide` | `Divide()` | `divide` |
| `MathFunction` | `MathFunction(choice; exponent=1)` (`:sin`, …, `:pow`) | `math_function`: `fcn_choice` (문자열), `v` |
| `SignalSpecification` | `SignalSpecification()` | `signal_specification` |
| `Terminator` | `Terminator()` | `terminator` |
| `LimitedIntegrator` | `LimitedIntegrator(; x0=0, upper=Inf, lower=-Inf)` | 기존 `integrator` (`x0`)에 선택 키 `saturation_spec` (`"None"`, `"Upper"`, `"Lower"`, `"Both"`), `xu`, `xl`. `"None"`이 아니면 `LimitedIntegrator` |
| `TransferFunction` | `TransferFunction(; type=:lag, T=1, T1=2, T2=1, y0=0, initial_input=0)` | `transfer_function`: `transfer_function_type` (`"lag"`, `"leadlag"`), `T`, `T1`, `T2`, `y0`, `u0` |
| `StateSpace` | `StateSpace(A, B, C, D; E=I, x0=zeros)` | `state_space`: `A` (행 배열의 배열), `B`, `C`, `D`, `E`, `x0` |
| `Abs` | `Abs(; zero_crossing=false)` | 기존 `abs`에 선택 키 `zero_crossing` |
| `Sign` | `Sign()` | `sign` |
| `Max`, `Min` | `Max(; zero_crossing=true)`, `Min(; ...)` | `max`, `min`: `ZeroCross` |
| `Saturation` | `Saturation(; upper=0.5, lower=-0.5, zero_crossing=true)` | `saturation`: `upper_limit`, `lower_limit`, `ZeroCross` |
| `DeadZone` | `DeadZone(; upper=0.5, lower=-0.5, zero_crossing=true)` | `dead_zone`: `upper_limit`, `lower_limit`, `ZeroCross` |
| `ThresholdSwitch` | `ThresholdSwitch(; threshold=0.5, zero_crossing=true)` | `ps_switch`: `Threshold`, `ZeroCross` |
| `RoundingFunction` | `RoundingFunction(kind)` | `floor`, `ceil`, `round`, `fix` |

   - 검사 (`ArgumentError`, 영어 문장): 모든 수 유한 (포화 한계는 ±Inf 허용); lower < upper (Saturation, Dead Zone); T, T1, T2 > 0, leadlag는 T1 ≠ T2; StateSpace는 크기가 맞고 (A n×n, B 길이 n, C 길이 n, D 스칼라, E n×n, x0 길이 n) E가 정칙 (LU 피벗 0이면 오류); MathFunction의 기호는 위 11가지만; LimitedIntegrator는 lower < upper, lower ≤ x0 ≤ upper.
   - TransferFunction leadlag의 X(0)은 시작 시각의 입력 u(0)이 필요하다. 기존 블록 인터페이스는 처음 상태를 입력에서 정하지 못한다 (`initial_state(block)`만 있다). 그래서 키워드 `initial_input` (기본값 0, 입력 단위)을 두고 X(0) = (T2 y0 − T1 initial_input)/(T2 − T1)로 정한다 (시제품 `LeadLagP(…, u0)`와 같다). docstring에 "u(0)과 다르면 y(0) ≠ y0"이라고 적는다. CLI 키 `u0`. P2는 u(0) = 0이다 (문제 기록 026 1.5).
   - StateSpace는 E⁻¹A, E⁻¹B를 생성할 때 한 번 계산한다. D ≠ 0이면 직통(feedthrough)이 있다.
2. CLI (`case_solver.jl`의 `__init__`): 위 표의 종류를 등록한다.
3. **회로망 블록의 직통 (`packages/NuriNetwork/src/network_block.jl`)**: 희소 경로 블록(`NetworkBlock{<:Tuple, SparseNetworkSolver}`)의 `has_direct_feedthrough`는 `input_count > 0`이고 `output_dependencies(block)`의 입력 의존이 하나라도 비어 있지 않을 때만 `true`다. 조밀 경로는 그대로 `input_count > 0`이다 (조밀 경로의 `output_dependencies`는 `has_direct_feedthrough`를 불러 정하므로 같은 규칙을 쓰면 순환한다). 이유: P4의 net → error → sat → net이 대수 루프로 잡혀 우변마다 유한 차분 Newton을 풀었다 (시간의 86%). 이 규칙이면 루프가 없고 P4가 약 20배 빠르며 결과가 같다 (rtol 1e-12에서 scd 12.32 → 12.34). 입력이 있는 기존 희소 블록은 없어서 기존 출력은 바뀌지 않는다 (문제 기록 026 1.7).
4. 예제 `examples/system/ps_pi_control.toml`: 모델 P4, 회로망 블록은 `linear_solver`를 쓰지 않는다 (기본 `:auto` = 조밀), setpoint `step`에 `zero_crossing = true`, method = "dopri5", rtol 1e-8, atol 1e-11, t_end = 3, n_steps = 100. 희소 경로로 하지 않는 이유: 희소 P4는 루프가 없어서 `bench_system_speed.jl`의 구조 검사가 dz/dt의 z 편미분(값 0)을 반올림 1 ulp 차이(1.2e-7, 문턱 6.2e-8)로 누락이라고 센다 (시제품에서 확인, 문제 기록 026 1.7). 이 예제는 사건이 있다. **기존 테스트 중 예제를 모두 도는 것 세 개를 확인한다** (`packages/NuriNetwork/test/sparse_network.jl`의 예제 경로 비교, `packages/NuriSystem/test/system_speed.jl`의 "희소와 밀집 BDF 끝 값", `benchmarks/bench_system_speed.jl`의 예제 구조). 시제품으로 확인한 것: 조밀 P4(예제와 같음)에 `speed_check_dense_equivalence`(사건 없이 `solve_ode`), `compare_network_paths`(조밀과 희소 비교), `check_system_speed_pattern`(저장 원소 4, 누락 0)을 돌려 모두 통과했다. `bench_system_speed.jl`에서는 `magnetic_coil`처럼 따로 `MersenneTwister(13)`을 쓴다.
5. 공용 파일 `benchmarks/signal_fixtures.jl`: P1~P4를 만드는 함수 (패키지 블록, 블록 추가 순서와 이름은 시제품 `build_p1`~`build_p4`와 같다. **시제품 `StepP`는 `Step(…; zero_crossing=true)`, `AbsP`는 `Abs(; zero_crossing=true)`다.** P4 함수는 키워드 `linear_solver=:sparse`를 받는다 (벤치마크와 속도 측정은 `:sparse`, 단위 테스트 6은 예제와 같은 `:auto`)), 출력 행렬 (`output_matrix`와 같은 순서), 기준 CSV와 Simscape CSV 읽기, 상대 오차 (시제품 `relative_error`).
6. 속도 측정 `benchmarks/compare/signal_work_precision.jl` (Nuri 쪽): 문제 P2, P3, P4, 방법 dopri5·bdf·ndf, rtol = 10^(−(3 + m/4)), m = 4, 6, ..., 48, atol = 1e-3 rtol, scd = −log10(출력들의 최대 상대 오차), CSV 열 `problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s`. 풀이가 실패한 점은 scd와 시간을 NaN으로 쓰고 계속한다.
7. `benchmarks/compare/alternating_timing.jl`의 `MEASUREMENTS`에 `"signal"`을 더한다: Nuri 스크립트 위 5번, MATLAB 함수 `simscape_signal_timing`, 쌍 dopri5/ode45, bdf/ode15s, ndf/ode15s, 보고만 할 쌍 없음. 사용법 주석의 이름 목록도 고친다.

## 단위 테스트 (`packages/NuriSystem/test/physical_signals.jl`, `runtests.jl`에 더한다)

1. 블록마다 입력·출력·상태·사건 수, 직통 여부. `zero_crossing=false`이면 `n_events == 0`. 기존 `Step(1.0, 0.0, 1.0)`과 `Abs()`의 `n_events == 0`.
2. 검사 오류: `Saturation(; upper=0, lower=0)`, `DeadZone(; lower=1, upper=0)`, `TransferFunction(; T=0)`, `TransferFunction(; type=:leadlag, T1=1, T2=1)`, `StateSpace([1.0 0; 0 1], [1.0, 0], [1.0, 0], 0.0; E=[1.0 0; 0 0])` (특이 E), `MathFunction(:cube)`, `LimitedIntegrator(; x0=1, upper=0.5)`, `SineWave(; frequency_Hz=1, angular_frequency_rad_s=1)`. CLI `fcn_choice = "cube"` → 오류.
3. 정적 값 (`outputs!`): MathFunction 11가지를 u = 1.7에서 Julia 식과 같다 (pow는 v = 1.7); RoundingFunction: floor(−1.5) = −2, ceil(−1.5) = −1, round(−1.5) = −2, round(2.5) = 3, fix(−1.7) = −1, fix(1.7) = 1; Divide(3, 4) = 0.75; Bias 0.25 (1) = 1.25; DeadZone (0.5, −0.4)에 u = 0.7, 0.1, −0.9 → 0.2, 0, −0.5; Saturation (0.8, −0.6)에 u = 1, −1 → 0.8, −0.6; Max(2, 3) = 3, Min = 2; ThresholdSwitch (0.1)에 (1, 0.1, 5) → 1 (같음은 u₁).
4. 모델 P2, P3, P4 (DOPRI5 rtol 1e-10, atol 1e-13): 기준해와 상대 오차가 B1 한계 안. P2의 `o5` 사건 시각 6개가 기준값 2.602976402001962e-1, 3.743623132604100e-1, 6.542328228194210e-1, 8.256376867395899e-1, 1.408237308827848, 1.625637686739590 [s]와 각각 2e-10 s 안 (시제품 최대 차이 4.1e-11 s). P4 사건 2개 (setpoint, sat), sat 사건 시각이 8.813940609654276e-1 s와 1e-11 s 안 (시제품 2.4e-12 s).
5. `refresh_mode!` 경계: RoundingFunction(:floor) 모드 k = 1에서 u = 1.0 (경계) → 모드 1 유지, u = 0.5 → 0. Saturation 모드 1에서 u = upper → 1 유지. ThresholdSwitch 모드 0에서 u₂ = threshold → 0 유지. Sign 모드 −1에서 u = 0 → −1 유지.
6. CLI 예제 (P4)가 `linear_solver=:auto`로 만든 fixture P4와 `==`로 같다 (025 테스트 6과 같은 형식). 새 CLI 종류마다: 위 표의 키로 만든 블록 하나짜리 TOML 사례(입력은 `constant` 블록)를 `run_case`로 풀어, 같은 매개변수의 API 시스템과 출력이 `==`로 같다 (`ps_switch`, `math_function`의 `pow`, `transfer_function`의 `leadlag`, `state_space`, `integrator`의 `saturation_spec = "Both"` 포함).

## 벤치마크 (`benchmarks/bench_physical_signals.jl`, 줄 `SIGNAL <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<수>`)

| 검사 | 판정 |
|---|---|
| B1 기준해 | P1~P4 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 출력들의 상대 오차 (기록 101개의 최대 절대 오차 / 기준 최대 크기, 출력 중 최대) ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이: P1 ≤ 1e-14, P2~P4 ≤ 1e-8 |
| B3 사건 | rtol 1e-10의 DOPRI5에서 사건 수: P1 2, P2 7, P3 82, P4 2 (시제품). BDF·NDF는 사건 수를 출력만 한다 (P2 NDF는 21: 포화 중 x − xu가 보간에서 0 근처를 오가며 모드를 바꾸지 않는 사건이 생긴다, 문제 기록 026 1.4) |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10. P1은 정적이라서 모든 칸 1e-14):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| P2 | 4e-6, 7e-8, 1e-9 | 2e-5, 3e-7, 5e-9 | 2e-5, 4e-7, 5e-9 |
| P3 | 2e-5, 2e-7, 3e-9 | 6e-5, 4e-7, 6e-9 | 6e-5, 3e-7, 5e-9 |
| P4 | 2e-6, 2e-8, 2e-10 | 2e-5, 3e-7, 6e-9 | 2e-5, 3e-7, 7e-9 |

시제품 측정: P1 모든 칸 9.24e-16. P2 DOPRI5 1.08e-6, 2.13e-8, 3.13e-10; BDF 4.76e-6, 7.61e-8, 1.64e-9; NDF 4.10e-6, 1.01e-7, 1.65e-9. P3 DOPRI5 5.46e-6, 5.69e-8, 8.46e-10; BDF 1.92e-5, 1.05e-7, 1.82e-9; NDF 1.95e-5, 6.96e-8, 1.45e-9. P4 DOPRI5 3.53e-7, 4.20e-9, 4.59e-11; BDF 4.78e-6, 8.13e-8, 1.86e-9; NDF 4.93e-6, 7.14e-8, 2.09e-9.

## 허용 의존성

새 의존성 없음 (`LinearAlgebra`는 표준 라이브러리).

## 합격 기준

1. 단위 테스트 1~6, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 022 B4의 `build_s` 같은 실행 시간 값은 문자 비교에서 뺀다).
3. 루트 `Pkg.test()` 통과.
4. `signal_work_precision.jl`이 CSV를 쓴다 (문제 3개 × 방법 3개 × rtol 23개 = 207줄). 시제품 시험 실행(2026-11-29, m = 4~48)을 판정 함수로 시험 MATLAB CSV와 비교하니 9개 쌍 모두 맞춘 점 13~15개, 시간 비 최대 0.22 (P3 bdf/ode15s)였다 (구현 3의 직통 규칙과 희소 P4. 그 전에는 P4 dopri5/ode45가 0.79). 속도 판정(번갈아 측정 10회차)은 검수 에이전트가 한다.

## 기존 테스트 변경

없음.

## 범위 밖

- 027: PS Constant Delay, PS Variable Delay, PS Asynchronous Sample & Hold, PS Counter, PS Random Number, PS Uniform Random Number, PS Repeating Sequence, 주기 추정기 4개 (Constant Offset, Harmonic 2개, RMS), Integrator와 Transfer Function의 재설정(reset)과 외부 처음값 포트.
- 028: 벡터 신호 블록 (Concatenate, Dot Product, Sum of Elements, Selector, Three-Element Demux, Vector Norm)과 State-Space의 다입출력.
- 묶음 4: PS Lookup Table 6개.
- State-Space의 특이 E (미분-대수 방정식).
- 물리 신호의 단위 검사 (Simscape는 단위가 맞지 않으면 컴파일 오류다. Nuri 신호는 SI 단위의 숫자다).

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 50개를 026 (27), 027 (11), 028 (6), 묶음 4 (6)로 나눔 | 새로 필요한 수치 기능으로 나눈다: 스칼라 식과 사건 / 지연 버퍼·표본·난수 / 벡터 신호 / 표 보간 | `docs/simscape-coverage.md` 묶음 규칙, 1.1 |
| 꺾이는 블록은 모드를 걸음 안에서 고정하고 감시 함수로 바꿈 | 걸음 안의 꺾임은 오차 추정을 깨고 정확도를 허용 오차보다 크게 떨어뜨린다 | 025 1.2 (구동기의 `max(x, xmin)`) |
| 희소 회로망 블록의 직통을 출력 의존 구조로 정함 | 블록 단위 직통(늘 true)은 거짓 대수 루프를 만들어 우변마다 Newton을 푼다. 희소 경로는 출력 의존 구조가 정확하다 | 1.7, 022의 희소 의존 구조 |
| `refresh_mode!`는 현재 모드의 닫힌 구간이면 지킴 | 사건 시각의 입력이 경계값과 정확히 같으면 처음부터 계산한 모드가 사건 전 모드로 되돌아간다 | 1.2. 기존 `Switch`의 `refresh_mode!` (부호가 분명할 때만 바꿈) |
| 기존 `Step`, `Abs`, `Switch`의 기본 동작 유지 | 기존 벤치마크 줄이 바뀌면 안 된다. 같은 블록은 하나만 만들되, 같음에서 다른 Switch는 따로 만든다 | 017~025의 "기존 출력 불변" |
| PS-Simulink 변환기를 만들지 않음 | Nuri 신호는 단위 없는 SI 숫자라서 변환이 항등이다 | — |
| B1 한계는 측정의 3배 | 023~025와 같은 규칙 | 025 B1 |
