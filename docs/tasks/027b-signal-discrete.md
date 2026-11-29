# 027b — Simscape Foundation 이산·난수·반복 원천과 재설정 (물리 신호 5개와 선택 사항)

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/simscape-coverage.md`(묶음 2), `docs/tasks/027a-signal-delays.md`(같은 형식의 이전 작업), `docs/problems/027-signal-delays-discrete.md`(2절)를 읽는다. 참고: `benchmarks/matlab/simscape_discrete.m`(Simscape 시험 모델 E1, E2), `benchmarks/matlab/simscape_discrete_timing.m`(Simscape 속도 측정), `prototypes/027b-discrete/`(시제품: `discrete_prototype.jl` 원천과 E1, `edges.jl` 가장자리 블록, `simulate_hooks.jl` 두 훅을 넣은 `simulate_events` 사본과 E2, `reference_e2.jl` E2 기준해, `b1.jl` B1 측정). 시제품은 코드 규칙을 따르지 않는다 (`P`가 붙은 짧은 이름, 한 줄 정의, `simulate_events`의 사본). 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 014~027a의 규칙은 그대로 둔다.

## 목표

1. Simscape Foundation 물리 신호 블록 5개를 더한다: PS Counter, PS Random Number, PS Uniform Random Number, PS Repeating Sequence, PS Asynchronous Sample & Hold.
2. 기존 Integrator와 Transfer Function에 Simscape의 선택 사항을 더한다: 재설정(Rising, Falling, Either)과 외부 처음값 포트. 내부 처음값의 leadlag은 시작 시각의 실제 입력 u(0)을 쓴다 (문제 기록 026 1.5의 후속).
3. NuriSystem에 두 훅을 더한다: 사건 뒤 가장자리 검사 `after_events!`, 입력으로 처음 상태를 정하는 `initialize_state!`.
4. 시험 모델 E1, E2를 독립 기준해와 Simscape에 비교하고, 같은 정확도 속도를 Simscape와 비교한다.

## 배경

### Simscape 동작 (R2026a, 2026-11-30 확인)

Counter, Random Number, Uniform Random Number, Repeating Sequence의 내부 구현은 보호된 `simscape_internal` 파일이다. 아래 동작은 촘촘한 기록(0.01 s)으로 확인했다 (문제 기록 027 2.1).

| 블록 | 동작 |
|---|---|
| 표본 시각 (Counter, 난수 2개) | 표본 시간 `[P, offset]` (스칼라면 offset 0). 표본 시각 t_k = offset + k P (k = 0, 1, ...). 출력은 t_k에서 바뀌고 다음 표본 시각까지 유지된다. 기록 시각이 t_k와 같으면 새 값이다 |
| PS Counter | t < offset + P이면 init_val. t_k (k ≥ 1)마다 1씩 늘고, max_val 다음은 reset_val이다 (max_val 포함: 3, 4, 5, 6, 1, 2, ...). 검사: 정수, reset_val < max_val, init_val < max_val, P > 0 |
| PS Random Number | t < offset이면 0 (평균이 아니다). t_k에서 k번째 표본 mean + √variance · N_k. N은 MATLAB `RandStream('mcg16807', 'Seed', seed)`의 `randn`과 비트 단위로 같다 (아래). 검사: variance ≥ 0, 0 ≤ offset < P, seed는 정수 |
| PS Uniform Random Number | t < offset이면 0. t_k에서 minimum + (maximum − minimum) U_k. U는 `RandStream('mcg16807')`의 `rand`. 검사: maximum ≥ minimum |
| PS Repeating Sequence | t < offset이면 y_init. 아니면 주기 Σ durations로 되풀이한다. 구간 i의 값은 선형: 불연속(Discontinuous)은 y_start[i] → y_end[i], 연속(Continuous)은 y_start[i] → y_start[i+1] (마지막 구간은 y_start[1]로). 검사: durations > 0, 1~100개, y_start와 같은 길이 (불연속은 y_end도) |
| PS Asynchronous Sample & Hold | 입력 (U, T). 처음 출력 Y0. T > 0의 상승 가장자리(T가 0 이하에서 양으로)에서 y = U. 시작에서 T > 0이어도 잡지 않는다. 다른 블록의 사건으로 T가 뛰어도 잡는다 (E2의 sh2: Step으로 뛴 T) |
| 재설정 (Integrator, Transfer Function) | 입력 R. Rising: R > 0의 상승 가장자리. Falling: R ≤ 0이 되는 가장자리 (R이 양에서 0 이하로). Either: R의 부호가 바뀔 때. 재설정에서 Integrator는 x = IC, 포화 모드를 지운다. Transfer Function은 y = IC가 되게 상태를 정한다 (lag x = IC, leadlag X = (T2 IC − T1 U)/(T2 − T1), U는 그 시각의 입력). IC는 내부 처음값 또는 외부 처음값 포트의 그 시각 값 |
| 외부 처음값 | Integrator x(0) = X0(0), Transfer Function y(0) = Y0(0). 내부 처음값의 leadlag도 y(0) = y0가 되게 실제 u(0)을 쓴다 (`equations(Initial=true) Y == IC`) |

- Simscape 포트: Integrator LConn(1) = I, LConn(2) = R, LConn(3) = X0 (있는 것만, 이 순서). Transfer Function LConn(1) = U, LConn(2) = R, LConn(3) = Y0. Sample & Hold LConn(1) = U, LConn(2) = T. Nuri 입력 포트도 같은 순서다.
- 재설정 식은 Simscape 소스 `+foundation/+signal/+linear/integrator.ssc`, `transfer_function.ssc`에 있다 (보호되지 않음). 포화 적분기의 재설정도 같은 파일이다.

### 난수 생성기 (문제 기록 027 2.2)

- 균일수: 상태 x ← 16807 x mod (2³¹ − 1), U = x / (2³¹ − 1) (상태를 먼저 갱신하고 나눈다).
- 처음 상태: seed = 0이면 1144108930, 1 ≤ seed ≤ 2³¹ − 2이면 (seed · 2¹⁶) mod (2³¹ − 1). seed ≥ 2³¹ − 1은 MATLAB의 규칙이 다르므로 Nuri는 `ArgumentError`로 막는다 (Simscape는 2³² 미만을 허용한다).
- 정규수 (극좌표법): 균일수 두 개 U₁, U₂로 v₁ = 2U₁ − 1, v₂ = 2U₂ − 1, r = v₁² + v₂². 0 < r < 1이면 N = v₁ √(−2 ln r / r)이고 v₂는 버린다. 아니면 균일수 두 개를 새로 뽑는다.
- MATLAB 확인 (2026-11-30): seed 0 → N = 1.1649535105006568, 0.62683908263243138, 0.075080154677682892; U = 0.21895918632809036, 0.047044616214486128, 0.67886471686831895. seed 12345 → N = 0.8544906548270752, 1.187360783753705, 2.0789222497642976; U = 0.86081227467433186, 0.67190045149619715, 0.63088829658501233. seed 2147483646 → N = −0.97944887909532974, 0.26561126812383556, 0.54837272005714632; U = 0.48709106421428316, 0.53951624945714893, 0.64960462630242322. 시제품 구현은 1000개에서 1e-15 안 (곱셈 순서 차이), E1 Simscape 출력과는 정확히 같다.

### 사건 뒤 가장자리 검사 (문제 기록 027 2.3, 2.4)

- **놓치는 경우:** 사건 뒤 재시작의 첫 걸음은 감시 함수의 왼쪽 값을 사건 뒤 상태에서 읽는다. 그래서 다른 블록의 사건(Step의 계단, 재설정)으로 트리거 입력이 뛰면 교차를 잡지 못한다.
- **훅:** `after_events!(x, block, u, t, internal_state) -> Bool` (기본 `false`). NuriSystem은 사건을 적용하고 `refresh_mode!`를 부른 뒤, 모든 사건 블록에 이 훅을 부른다. 하나라도 `true`이면 사건 기록에 그 블록을 더하고 (`SimulationEvent`, 번호는 그 블록의 동작 감시 함수 번호) 모드 갱신과 검사를 되풀이한다. 100번 안에 멈추지 않으면 `ConvergenceError`. 훅이 `true`를 돌려준 블록 다음 블록은 새 출력으로 검사한다 (출력 다시 계산).
- **가장자리 상태:** 블록은 `positive` (트리거 > 0의 마지막 판정), `last_trigger` (Either의 부호 비교), `handled_s` (자기 감시 함수 사건을 적용한 시각)를 가진다. 자기 사건을 같은 시각에 적용했으면 훅은 아무것도 하지 않는다 (근의 오른쪽 끝에서 트리거가 0 근처라 판정이 흔들리기 때문).
- **감시 함수 둘:** Rising과 Sample & Hold는 g = R (+1, 동작)과 g = R (−1, 상태 갱신), Falling은 g = R (−1, 동작)과 (+1, 갱신), Either는 g = R (0, 동작) 하나. 갱신 사건이 없으면 연속으로 내려간 트리거 뒤에 `positive`가 낡아, 그 뒤 다른 블록의 사건으로 뛴 가장자리를 놓친다.
- **시작:** `start_mode!`에서 `positive`와 `last_trigger`를 입력으로 정한다. 시작에서는 동작하지 않는다.

### 입력으로 처음 상태 (`initialize_state!`)

- `initializes_from_inputs(block) = false`, `initialize_state!(x, block, u, t)` (기본 아무것도 안 함). `prepare_simulation` 뒤, 적분기를 만들기 전에 모든 시뮬레이션 경로(가변 간격, 사건, 고정 간격, 연동)에서 부른다. 블록 순서대로 출력을 계산하고 입력을 모아 부르며, 이를 두 번 되풀이한다 (외부 처음값이 다른 블록의 처음 상태에 의존하는 한 단계 사슬). 이런 블록이 없으면 아무것도 하지 않는다 (기존 출력 불변).
- 쓰는 블록: 외부 처음값의 Integrator(x = X0), Transfer Function (외부: Y0, leadlag는 내부 처음값도 실제 u(0)).

### Simscape 모델 (`simscape_discrete.m`)

| 모델 | 구성 (시제품 `build_e1`, `build_e2`와 같다) | 시간 | 출력 | Simscape 대 기준해 |
|---|---|---|---|---|
| E1 | Random Number (평균 0.5, 분산 2, seed 0, 표본 [0.1 0.03]), Uniform Random Number (−1~3, seed 7, 표본 [0.0731 0.0123]), Counter (표본 [0.1 0.05], init 3, reset 1, max 6), Repeating Sequence 불연속과 연속 (y_init −1, offset 0.13, durations [0.2 0.3 0.1], y_start [0 2 5], y_end [1 4 −1]). 원천마다 Transfer Function lag (T 0.2, y0 0) | 2 s | 10: (원천, 지연 출력) × 5 | 8.8e-10 |
| E2 | u = sin 2πt. sh1 = S&H (u, sin(6πt + 0.5), Y0 −2), sh2 = S&H (u, Step (0.4123 s, 0 → 1), Y0 0.25). int_rise: Integrator (I = cos 2πt, Rising, R = sin(3πt + 0.3), 외부 X0 = 0.5 + 0.2t). int_fall: Integrator (I = 1, x0 0.2, Falling, R = Step (0.7111 s, 1 → 0)). int_sat: Integrator (I = 2 cos 2πt, 포화 [−0.2, 0.25], x0 0, Rising, R = Step (0.4123 s, 0 → 1)). tf_lag: lag (T 0.3, U = u, Either, R = sin(2.4πt + 0.2), 외부 Y0 = 0.5 + 0.2t). tf_ll: leadlag (T1 0.5, T2 0.2, U = 1 + 0.5 sin 2πt, 외부 Y0 = 0.4). tf_ll_int: 같은 U, 내부 y0 0.3 | 2 s | 8 | 2.1e-9 |

- 표본 시각과 사건 시각은 기록 시각(0.02 s 간격)과 겹치지 않는다 (027 1.2와 같은 이유, 문제 기록 027 2.6).
- Simscape E2의 사인 원천과 외부 처음값 경사는 Simulink 블록과 Simulink-PS 변환기(입력 도함수 0)로 넣었다. 물리 신호 묶음에 PS Sine Wave가 있거나 외부 처음값이 PS Ramp이면 Simscape가 재설정 사건의 과도 초기화에서 멈춘다 (문제 기록 027 2.5). 풀이기는 두 모델 모두 ode15s, RelTol 1e-10, AbsTol 1e-12다.
- 기준해 (`prototypes/027b-discrete/`): E1은 구간별 상수·선형 입력에 대한 1차 지연의 닫힌 꼴 (구간마다 y = c0 + c1 (s − s₀) − c1 T + (y₀ − c0 + c1 T) e^{−(s−s₀)/T}, 표본 값은 같은 생성기). E1에 적분기 대신 지연을 쓰는 이유는 문제 기록 027 2.7. E2는 닫힌 꼴 (sh1의 상승 0: (2πm − 0.5)/(6π), int_rise의 재설정: (2πm − 0.3)/(3π), tf_lag의 재설정: (πm − 0.2)/(2.4π), lag의 해 y = p(t) + (y_r − p(t_r)) e^{−(t − t_r)/T}, leadlag의 해) 와 포화 적분기의 BigFloat 이분법.
- 파일: `benchmarks/data/discrete_reference_<이름>.csv`, `benchmarks/data/simscape_discrete_<이름>.csv`.
- 상대 오차는 027a와 같다 (출력마다 최대 절대 오차 / 기준 최대 크기, 0이면 나누지 않음).

## 구현할 것

1. **훅** (`block_events.jl`, `simulate_events.jl`, `simulate.jl`, `simulate_fixed_events.jl`): 위 두 훅의 기본 메서드와 호출. `after_events!`는 가변 간격 사건 경로와 고정 간격 사건 경로(`simulate_fixed_events`) 모두에서 사건 적용 뒤에 부른다. **검사 블록이 있을 때만:** `checks_edges(block) = false` (기본)를 두고, 참인 블록이 하나라도 있을 때만 가장자리 검사 반복을 돈다. 없으면 기존 사건 처리를 그대로 쓴다 (출력 계산이 늘지 않아 기존 출력과 시간 불변). `checks_edges`가 참인 블록: AsynchronousSampleHold, 재설정이 있는 LimitedIntegrator와 TransferFunction. 내보낸다.
2. **새 블록** (새 파일 `signal_discrete.jl`: Counter, RandomNumber, UniformRandomNumber, AsynchronousSampleHold; `signal_sequence.jl`: RepeatingSequence). 모두 사건 블록이다. 기본값은 Simscape 기본값이다.

| 블록 | 생성자 (기본값) | 입력/출력/사건 | CLI 종류와 키 (Simscape 이름) |
|---|---|---|---|
| `Counter` | `Counter(; sample_time_s=1, offset_s=0, initial_count=0, reset_count=0, maximum_count=2^31 - 1)` | 0/1/1 | `counter`: `sample_time` (수 또는 [P, offset]), `init_val`, `reset_val`, `max_val` |
| `RandomNumber` | `RandomNumber(; mean=0, variance=1, seed=0, sample_time_s=1, offset_s=0)` | 0/1/1 | `random_number`: `mean`, `variance`, `initial_seed`, `sample_time` |
| `UniformRandomNumber` | `UniformRandomNumber(; minimum=0, maximum=1, seed=0, sample_time_s=1, offset_s=0)` | 0/1/1 | `uniform_random_number`: `minimum`, `maximum`, `initial_seed`, `sample_time` |
| `RepeatingSequence` | `RepeatingSequence(; initial_output=0, offset_s=0, signal_type=:discontinuous, durations_s=[1, 1], start_values=[0, 2], end_values=[1, 1])` | 0/1/1 | `repeating_sequence`: `y_init`, `offset`, `sig_type` (`"Discontinuous"`, `"Continuous"`), `durations`, `y_start`, `y_end` |
| `AsynchronousSampleHold` | `AsynchronousSampleHold(; initial_output=0)` | 2/1/2, 직통 없음 | `sample_hold`: `Y0` |

   - 표본 블록의 모드는 표본 번호 k (t < offset이면 −1), 감시 함수 g = t − t_{k+1} (+1), 사건 뒤 k + 1. `refresh_mode!`는 t가 [t_k, t_{k+1}] 안이면 k를 지킨다 (026 닫힌 구간 규칙). t_k는 늘 `offset + k * P`로 계산한다.
   - 난수 블록은 표본을 순서대로 뽑아 내부 상태에 보관한다 (같은 k를 다시 물으면 같은 값). 시뮬레이션마다 처음 상태에서 다시 시작한다 (`simulation_internal_state`).
   - RepeatingSequence의 모드는 전체 구간 번호 j (주기 번호 × 구간 수 + 구간 번호 − 1, offset 전이면 −1), 감시 함수 g = t − (구간 j + 1의 시작) (+1). 구간 시작은 `offset + 주기 번호 * 주기 + 주기 안 시작`으로 계산한다. 연속형도 구간마다 사건을 둔다 (꺾임).
   - 검사 (`ArgumentError`, 영어 문장): 위 "Simscape 동작" 표의 검사, 모든 수 유한, seed는 0 ≤ seed ≤ 2³¹ − 2 정수, Counter의 init·reset·max는 정수.
3. **Integrator 선택 사항** (`LimitedIntegrator`에 키워드 더하기): `reset=:none` (`:rising`, `:falling`, `:either`), `initial_condition=:internal` (`:external`). 입력은 I, (R), (X0) 순서. 사건은 포화 4개 뒤에 재설정 감시 함수 (위 "감시 함수 둘"). 재설정은 x = IC, 모드 0. 외부 처음값은 `initialize_state!`로 x(0) = X0(0)이다. X0(0)이 [xl, xu] 밖이면 `initialize_state!`에서 `ArgumentError`를 던진다 (Simscape `assert(IC <= X_upper)`, `assert(IC >= X_lower)`는 시작에서만 검사한다). 재설정 시각의 X0는 검사하지 않는다. 키워드가 기본값이면 기존 동작과 같다.
4. **Transfer Function 선택 사항** (`TransferFunction`에 키워드 더하기): `reset=:none`, `initial_condition=:internal`, `initial_input=nothing`. 입력은 U, (R), (Y0). leadlag에서 `initial_input`이 `nothing`이면 `initialize_state!`로 실제 u(0)을 쓴다. 수를 주면 지금처럼 그 값을 쓴다 (기존 fixture P2와 CLI 키 `u0` 유지). CLI는 `u0` 키가 없으면 `nothing`을 넘긴다 (지금의 `get(params, "u0", 0)`을 바꾼다. API와 같은 기본값). 외부 처음값은 Y0(0). 재설정은 위 표.
5. **CLI**: 위 표의 새 종류. `integrator`와 `transfer_function`에 선택 키 `reset_method` (`"None"`, `"Rising"`, `"Falling"`, `"Either"`)와 `initial_condition_spec` (`"Internal"`, `"External"`). `integrator`는 `saturation_spec`, `reset_method`, `initial_condition_spec` 중 하나라도 기본값이 아니면 `LimitedIntegrator`다.
6. 공용 파일 `benchmarks/discrete_fixtures.jl`: E1, E2 (패키지 블록, 블록 추가 순서와 이름은 시제품 `build_e1`, `build_e2`와 같다), 출력 행렬, 기준·Simscape CSV 읽기, 상대 오차.
7. 속도 측정 `benchmarks/compare/discrete_work_precision.jl`: 문제 E1, E2, 방법 dopri5·bdf·ndf, m = 4, 6, ..., 48, 나머지는 027a와 같다 (CSV 2 × 3 × 23 = 138줄).
8. `alternating_timing.jl`의 `MEASUREMENTS`에 `"discrete"`: MATLAB 함수 `simscape_discrete_timing`, 쌍 셋 (dopri5/ode45, bdf/ode15s, ndf/ode15s), 보고만 할 쌍 없음.

## 단위 테스트 (`packages/NuriSystem/test/signal_discrete.jl`, `runtests.jl`에 더한다)

1. 블록마다 입력·출력·상태·사건 수, 직통, `checks_edges`. `LimitedIntegrator(; reset=:rising, initial_condition=:external)`은 입력 3, 사건 6. `TransferFunction(; reset=:either)`는 입력 2, 사건 1.
2. 검사 오류: `Counter(; initial_count=6, maximum_count=6)`, `Counter(; reset_count=1.5)`, `RandomNumber(; variance=-1)`, `RandomNumber(; seed=2^31 - 1)`, `RandomNumber(; offset_s=1, sample_time_s=1)`, `UniformRandomNumber(; minimum=2, maximum=1)`, `RepeatingSequence(; durations_s=[1, 0])`, `RepeatingSequence(; durations_s=[1], start_values=[0, 1])`, `LimitedIntegrator(; reset=:up)`, `TransferFunction(; initial_condition=:other)`.
3. 생성기: 위 "난수 생성기"의 MATLAB 값 (seed 0, 12345, 2147483646의 N과 U 각 3개)과 1e-15 안.
4. Counter (P 1, offset 0, init 3, reset 1, max 6)의 k = 0, 1, ..., 10 값이 3, 4, 5, 6, 1, 2, 3, 4, 5, 6, 1. RepeatingSequence 연속형 마지막 구간이 y_start[1]로 이어진다.
5. 모델 E1, E2 (DOPRI5 rtol 1e-10, atol 1e-13): 기준해와 상대 오차가 B1 한계 안. E2의 sh2가 사건 뒤 sin(2π · 0.4123)과 1e-12 안, int_fall이 0.7111 s 뒤 0.2 + (t − 0.7111)과 1e-12 안 (다른 블록 사건의 가장자리).
6. 처음값: E2의 출력 t = 0에서 int_rise = 0.5, tf_lag = 0.5, tf_ll = 0.4, tf_ll_int = 0.3 (1e-15 안. 시제품: 0.5, 0.5, 0.40000000000000013, 0.2999999999999998). 사건 없는 시스템 (leadlag 하나, 입력 상수 1, y0 0.3)을 `simulate`(DOPRI5)와 `RK4()`로 풀어도 t = 0 출력 0.3.
7. 가장자리 훅: Sample & Hold의 T가 시작에서 양이면 잡지 않는다 (E2 sh1의 t < 0.3068 출력이 −2). Rising 적분기의 R이 다른 블록의 사건으로 0 → 1이 되면 한 번만 재설정된다 (E2 int_sat의 사건 기록에 0.4123 s 항목이 하나). 고정 간격 경로: u = sin 2πt, sh2 = S&H(u, Step(0.4123, 0 → 1, 사건))를 `RK4()` (n_steps 200, 1 s)로 풀면 끝 출력이 sin(2π tₑ)와 1e-14 안 (tₑ는 사건 기록의 step 사건 시각. 고정 간격 경로는 시제품으로 재지 않았으므로 사건 시각에 묶은 관계로 검사한다).
8. CLI: 새 종류마다 블록 하나짜리 TOML 사례가 같은 매개변수의 API 시스템과 `==`. `integrator`의 `reset_method = "Rising"`, `initial_condition_spec = "External"`, `transfer_function`의 `reset_method = "Either"` 포함.

## 벤치마크 (`benchmarks/bench_signal_discrete.jl`, `run.jl`에 더한다, 줄 `DISCRETE <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이> events=<수>`)

| 검사 | 판정 |
|---|---|
| B1 기준해 | E1, E2 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10. 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 Simscape CSV의 상대 차이: E1 ≤ 3e-9, E2 ≤ 7e-9 |
| B3 사건 | rtol 1e-10의 DOPRI5에서 사건 수 (가장자리 검사 항목 포함): E1 88, E2 35 |

B1 한계 (시제품 측정의 3배, 유효 숫자 1개로 올림):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| E1 | 3e-7, 5e-9, 2e-10 | 2e-5, 3e-7, 3e-9 | 2e-5, 3e-7, 5e-9 |
| E2 | 3e-6, 6e-8, 8e-10 | 3e-5, 3e-7, 5e-9 | 2e-5, 3e-7, 3e-9 |

시제품 측정: E1 DOPRI5 6.70e-8, 1.66e-9, 3.95e-11; BDF 3.34e-6, 8.96e-8, 8.13e-10; NDF 5.38e-6, 7.63e-8, 1.59e-9. E2 DOPRI5 6.77e-7, 1.75e-8, 2.37e-10; BDF 7.00e-6, 9.06e-8, 1.46e-9; NDF 3.67e-6, 9.08e-8, 9.62e-10. Simscape 차이: E1 8.8e-10, E2 2.1e-9.

## 허용 의존성

새 의존성 없음 (난수는 직접 구현한다. `Random` 표준 라이브러리는 생성기가 달라 쓰지 않는다).

## 합격 기준

1. 단위 테스트 1~8, 벤치마크 B1~B3 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변.
3. 루트 `Pkg.test()` 통과.
4. `discrete_work_precision.jl`이 CSV를 쓴다 (138줄). 시제품 시험 실행을 판정 함수로 시험 MATLAB CSV와 비교하니 6개 쌍 모두 맞춘 점 13~15개, 시간 비 최대 0.096 (E2 bdf/ode15s)였다.

## 기존 테스트 변경

없음. `TransferFunction`의 `initial_input` 기본값이 0에서 `nothing`(실제 u(0))으로 바뀐다. 이것을 쓰는 기존 코드(fixture P2, 026 단위 테스트 6)는 값을 명시하므로 결과가 같다.

## 범위 밖

- 028: 벡터 신호.
- Simscape의 2³¹ − 1 이상 seed.
- Integrator의 외부 포화 한계 포트 (Simscape에서도 사용 중단 경고다).
- 재설정 입력이 정확히 0에 머무는 경우의 Either `edge(R == 0)` (부호 0에서 다른 부호로 바뀔 때만 동작한다).

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 가장자리 검사는 `checks_edges` 블록이 있을 때만 | 사건마다 출력을 한 번 더 계산하면 기존 모델의 시간이 늘고 대수 루프의 시작값이 바뀔 수 있다 | 027a의 기록 경로 (기록 블록이 있을 때만) |
| 사건 뒤 가장자리 검사를 훅으로 둠 | 재시작한 걸음의 감시 함수는 사건 뒤 값에서 시작해 다른 블록 사건의 도약을 보지 못한다. 모드는 `refresh_mode!`가 고치지만 상태 재설정과 표본 잡기는 동작이라 모드 갱신으로 할 수 없다 | 026의 `refresh_mode!` (모드만 고침), 문제 기록 027 2.3 |
| 자기 사건 시각에는 훅이 건너뜀, 반대 방향 감시 함수로 상태 갱신 | 근의 오른쪽 끝에서 트리거가 0 근처라 판정이 흔들려 같은 가장자리를 두 번 셀 수 있다. 연속으로 내려간 트리거를 모르면 다음 도약을 놓친다 | 026 1.3 (방향 고정 감시 함수), 문제 기록 027 2.4 |
| 입력으로 처음 상태를 정하는 훅 | 외부 처음값과 leadlag의 u(0)은 블록 혼자 정할 수 없다 | 문제 기록 026 1.5 (`initial_input` 우회) |
| seed를 2³¹ − 2까지로 막음 | MATLAB의 seed → 상태 규칙이 2³¹ 이상에서 다르고 확인하지 못했다. 틀린 수열보다 오류가 낫다 | 014의 "조용히 건너뜀" |
| 난수를 직접 구현 | Simscape와 같은 수열이어야 비교할 수 있다. Julia `Random`은 생성기가 다르다 | — |
| E1의 원천 뒤에 적분기 대신 1차 지연 | 구간별 상수·선형 입력의 적분은 DOPRI5와 ode45가 모든 허용 오차에서 정확해 같은 정확도 점이 없다. 판정에서 빼면 판정 기준(쌍마다 맞춘 점 5개)을 푸는 것이고 그것은 사용자 결정이다 (017의 보고만 쌍도 사용자 결정) | 문제 기록 027 2.7, timing-method.md 3절 |
| B1 한계는 측정의 3배 | 023~027a와 같은 규칙 | 027a B1 |
