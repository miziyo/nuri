# 015 — 상태 이벤트 처리 (ARGESIM C21 튀는 공)

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/timing-method.md`, `docs/tasks/014-dormand-prince.md`, `docs/problems/015-state-events.md`, `prototypes/015-state-events/README.md`를 읽는다. 이 명세에 쓰지 않은 004~014의 규칙은 그대로 둔다.

## 목표

1. `NuriODE`에 **이벤트 구동 방식**(event-driven)의 상태 이벤트 처리를 더한다. 감시 함수가 0을 지나는 시각을 걸음 안의 보간식에서 찾고, 그 시각에 상태를 바꾸고(종료 사건) 적분기를 다시 시작하거나, 시각과 상태를 기록만 한다(비종료 사건). 가변 간격 방법 `DormandPrince`, `BDF`, `NDF`만 지원한다.
2. `NuriSystem`에 블록 이벤트 인터페이스와 새 블록 5개(`Abs`, `Switch`, `Toggle`, `HitCrossing`, `LimitedSecondOrderIntegrator`)를 더한다. `simulate`와 CLI가 이벤트가 있는 블록 시스템을 푼다.
3. ARGESIM C21 튀는 공(순간 충돌 모델, 연속 접촉 모델)으로 검증한다: 해석해와 자체 고정밀 기준해로 정확도를, MATLAB(`ode45`, `ode15s` + `Events`)과 Simulink로 속도를 판정한다.

이 작업의 의도는 2026-11-25 사용자 인터뷰에서 정했다 (`docs/problems/015-state-events.md`).
- 판정 과제: ① 마지막 튐 시각 t_B,∞ ② 첫 100번 튐 시각 ③ 보정 초기 속도 v0 ④ 연속 접촉의 최대 높이·최대 눌림 ⑤ 속도. Simulink 풀이기별 오차 표, k·d 변수 연구, 화성의 튀는 공은 보고만 한다.
- ④의 정답은 검사 5개를 통과한 자체 고정밀 기준해다. 출판 표(Simulink, MapleSim)는 확인과 참고용이다.
- ③은 출판값 4.39563 m/s가 정의된 모델로 재현되지 않아(문제 기록 1.6) 기준해 v0 = 4.405230456446481 m/s로 판정한다. 출판값과의 차이는 보고서에 적는다.
- 속도는 **같은 층끼리 두 쌍**을 판정한다: NuriODE ↔ MATLAB 풀이기 + `Events`, NuriSystem ↔ Simulink. 같은 방법끼리 비교한다 (DOPRI5 ↔ `ode45`, BDF·NDF ↔ `ode15s`).
- 연속 접촉의 NuriSystem(DOPRI5) ↔ Simulink `ode45` 쌍은 이 작업에서 측정하고 **보고만** 한다. 원인이 이벤트가 아니라 기존 블록 계산 구조이기 때문이다 (문제 기록 1.15). 작업 016(블록 계산 속도)이 이 쌍으로 판정한다.
- 고정 간격 풀이기(`Euler`, `Heun`, `RK4`)의 이벤트 처리는 작업 017에서 만든다.

## 배경

### C21 튀는 공 (Körner, Breitenecker, SNE 26(2), 2016)

표준 변수: `x0 = 10 m`, `v0 = 0`, `g = 9.81 m/s²`, `μ = 0.9`, `β = 0.002 1/m`, `k = 1e6 N/m`, `d = 500 N·s/m`, 질량 1 kg로 정규화한다.

**순간 충돌 모델 (식 10, 12, 13).** 상태 `(x, v)`.

    ẋ = v,   v̇ = −g − β v |v|                      (β = 0이면 저항 없음)
    x가 아래로 0을 지나면: v ← −μ v, x ← 0          (튐)

멈춤 규칙 (이 작업의 결정, 문제 기록 1.5): 튐 직후 속도가 `v_rest = 1e-10 m/s`보다 작으면 공은 바닥에 멈춘다 (`x = 0`, `v = 0` 유지). 수치 t_B,∞는 마지막 튐 시각이다. 남은 튐 시간의 합 `2 v_rest / (g(1 − μ)) ≈ 2.0e-10 s`만큼 해석적 극한보다 이르다. 이유: 가장 짧은 비행(약 2e-11 s)도 014 풀이기의 최소 걸음(t = 27 s에서 약 6e-14 s)보다 훨씬 길어 "걸음이 너무 작다" 오류가 생기지 않는다. 기준해는 저항 없음에서 244번, 저항 있음에서 243번 튄다.

**연속 접촉 모델 (식 17~22).** 상태 `(x, v, w)`, 모드 비행/접촉.

    비행:  ẋ = v,  v̇ = −g − β v |v|,  ẇ = −(k/d) w        → 접촉: y = x + w가 아래로 0을 지남
    접촉:  ẋ = v,  v̇ = −g − k x − d v,  ẇ = −v              → 비행: f_c = −k x − d v가 아래로 0을 지남

접촉 중에는 공기 저항이 없다 (식 21). 모드를 바꿀 때 상태는 바꾸지 않는다 (접촉 중 `ẇ = −v`이므로 `y = x + w`가 유지된다; Simulink 해답의 그림 4~6과 같다). `v = 0`인 시각의 x 극대가 최대 높이 `h_max`, 접촉 중 w의 극대가 최대 눌림 `w_max`다. 10번째 접촉(4.318 s) 뒤에는 공이 접촉 상태로 남는다.

### 기준해 (`benchmarks/data/c21_reference_info.txt`)

검수 에이전트가 모든 구간을 닫힌 해로 풀고 전환 시각만 BigFloat(256비트)로 찾아 만들었다. 검사 5개를 모두 통과했다: 해석해 재현(1e-75), 식 대입 잔차(1e-95 이하), 256·512비트 비교(약 70자리), 에너지 수지(1e-17 이하), MATLAB `ode45`(1e-13) 교차 확인. 이 기준해는 Simulink 출판 표 2와 상대 약 1e-10까지 맞는다. MapleSim 표의 차이는 접촉 중 공기 저항 때문이다 (문제 기록 1.3).

| 값 | 기준해 | 출판값 (참고) |
|---|---|---|
| t_B,∞, 저항 없음 | 27.129019335614225 s (식 16) | 27.129019 (Simulink) |
| t_B,∞, 저항 있음 | 25.589457570117118 s | 25.589465 (Simulink), 25.5894 (Modelica) |
| 보정 초기 속도 v0 | 4.405230456446481 m/s | 4.39563 (두 해답 모두; 재현되지 않음) |

### 이벤트 구동 알고리즘 (검수 시제품 `prototypes/015-state-events/events_core.jl`)

시제품은 코드 규칙을 따르지 않는다. 동작은 아래 글을 따른다. 시제품은 참고로만 읽는다.

1. **감시 함수:** 사용자가 `guards!(g, x, t)`로 모든 감시 함수 값을 한 번에 쓴다. 감시 함수 i마다 방향 `d_i ∈ {−1, 0, +1}`(−1: 위에서 아래로, +1: 아래에서 위로, 0: 양쪽)과 종료 여부를 정한다.
2. **검사:** 걸음 `[t_l, t_r]`을 받아들이면 `t_r`에서 모든 g를 계산한다. 왼쪽 값은 보통 앞 걸음의 오른쪽 값이다.
3. **재시작 직후 규칙 (δ 규칙, SUNDIALS 방식, 문제 기록 1.14):** 시작 또는 재시작 뒤의 **첫 걸음**에서는 모든 감시 함수의 왼쪽 값을 `t_l + δ`의 보간값으로 쓴다. `δ = max(100 eps(t_r), 1e-9 (t_r − t_l))`. 어떤 감시 함수의 값이 정확히 0이면 그 함수만 δ를 10배씩 키워 다시 본다 (`t_r − t_l`을 넘지 않는다). 이 규칙 때문에 방금 일어난 사건의 감시 함수가 정확히 0이어도(예: 튐 뒤 x = 0) 출발 방향을 바르게 읽고, 첫 걸음 안에서 다시 0을 지나는 짧은 비행도 찾는다. 이 규칙이 없으면 시제품의 DOPRI5가 짧은 비행 22번을 놓쳤다. 감시 함수가 δ 안에서 부호를 바꾸지 못할 만큼 반대쪽에 있으면 (예: −1e-17에서 느리게 출발) 그 걸음에서는 출발 방향을 반대로 읽는다. 시제품의 두 C21 모델에서는 이 경우가 사건을 놓치게 하지 않았다 (연속 접촉의 비행 시작에서 y의 기울기가 0이지만 다음 접촉은 여러 걸음 뒤다).
4. **교차:** 방향에 맞는 부호 변화 (`d ≤ 0`: 왼쪽 > 0이고 오른쪽 ≤ 0, `d ≥ 0`: 왼쪽 < 0이고 오른쪽 ≥ 0)가 있으면, 왼쪽 시각(δ 규칙이면 `t_l + δ`)과 `t_r` 사이에서 걸음 안의 보간식으로 근을 찾는다.
5. **근 찾기:** Illinois 법(수정 할선법). 새 점이 구간 밖이거나 끝점과 같으면 중점을 쓴다. 같은 쪽이 두 번 연속 남으면 반대쪽 값을 반으로 줄인다. 구간 폭이 `4 eps(t)` 이하이면 멈춘다 (반복 상한 200). **사건 시각은 구간의 오른쪽 끝**(감시 함수가 이미 넘어간 쪽)이다.
6. **순서:** 가장 이른 종료 사건 시각 t*를 고른다. `t* + 4 eps(t*)` 안의 모든 종료 사건을 함께 처리한다 (번호 순서로 `affect!`에 넘긴다). `t* + 4 eps(t*)`까지의 비종료 사건은 종료 사건을 처리하기 **전에** 시각 순서로 `observe!`에 넘긴다 (종료 사건이 없으면 그 걸음의 모든 비종료 사건). 그 뒤의 비종료 사건은 버린다 (재시작 뒤 다시 찾는다). 같은 시각의 비종료 사건을 버리면 재시작 뒤 그 감시 함수가 0에서 출발해 다시 찾지 못한다 (시제품의 시험 15에서 확인).
7. **종료 사건:** 보간 상태 `x(t*)`를 복사해 `affect!(x, t*, indices)`가 바꾼 뒤, **새 적분기**를 `(t*, x)`에서 만든다. 시작 간격 계산(DOPRI5의 HINIT, BDF의 `starting_step!`)도 다시 한다. MATLAB의 재시작 반복문과 같다.
8. **보간식:** DOPRI5는 014의 밀집 출력. BDF·NDF는 걸음을 받아들인 직후, **간격·차수를 바꾸기 전**의 기록 q+1개(마디 `t_n − j h`, `j = 0 … q`, h와 q는 그 걸음에 쓴 값)를 지나는 q차 라그랑주 다항식이다.
9. **상한:** 종료 사건이 `max_events`(기본 100000)를 넘으면 `NuriCore.ConvergenceError("too many events: more than $max_events terminal events")`.

### 검수 시제품의 결과 (판정 기준의 근거)

`prototypes/015-state-events/ode_sweeps.jl`(NuriODE 층)과 `blocks_proto.jl`(NuriSystem 층)로 19개 허용 오차(아래 "허용 오차 격자")를 모두 풀었다.

| 항목 | NuriODE 층 | NuriSystem 층 |
|---|---|---|
| DOPRI5 튐 횟수 (저항 없음 / 있음) | 모든 허용 오차에서 244 / 243 | 같음 |
| DOPRI5 저항 없음, 첫 100번 튐 시각 최대 오차 | 9.2e-12 s | 8.9e-12 s |
| DOPRI5 저항 없음, \|t_마지막 − 27.129019335614225\| | 1.78e-10 s (멈춤 규칙 2.0e-10 포함) | 1.78e-10 s |
| DOPRI5 저항 있음, 1e-10에서 \|t_마지막 − 25.589457570117118\| | 2.6e-9 s | 1.3e-8 s |
| DOPRI5 v0 보정, 1e-10에서 \|t_마지막 − 27.129019335614225\| | 1.6e-8 s | (재지 않음) |
| 연속 접촉 1e-10, h·w 최대 상대 오차: DOPRI5 / BDF / NDF | 2.5e-9 / 1.1e-7 / 9.3e-8 | 2.4e-9 / 1.1e-7 / 9.1e-8 |

BDF·NDF는 순간 충돌 모델에서 243번보다 일찍 멈춘다 (34~139번). 재시작마다 1차로 출발해 오차가 쌓이기 때문이다. MATLAB `ode15s`도 같다 (문제 기록 1.8). 그래서 BDF·NDF에는 순간 충돌의 엄격한 정확도 기준을 두지 않는다.

## 구현할 것

### 1. `NuriODE`: 이벤트 문제와 풀이

```julia
StateEvents(guards!, directions; terminal = fill(true, length(directions)),
            affect! = nothing, observe! = nothing, max_events = 100_000)
EventProblem(problem::ODEProblem, events::StateEvents)
solve_events(problem::EventProblem, method) -> EventSolution
EventIntegrator(problem::EventProblem, method, first_stop_s = last(problem.problem.t_span))
advance_events_to!(integrator::EventIntegrator, stop_s) -> 현재 상태 벡터
```

- `guards!(g, x, t)`: 길이 `length(directions)`의 `g`에 감시 함수 값을 쓴다.
- `directions`: 정수 −1, 0, 1의 벡터. 다른 값이면 `ArgumentError("event directions must be -1, 0 or 1")`. 비어 있으면 `ArgumentError("events need at least one guard")`.
- `terminal`: `Bool` 벡터. 길이가 다르면 `ArgumentError("terminal must have one entry per guard")`.
- `affect!(x, t, indices)`: 종료 사건에서 상태 `x`를 제자리에서 바꾼다. `indices`는 함께 처리할 감시 함수 번호의 오름차순 `Vector{Int}`다. 종료 사건이 하나라도 있는데 `affect! === nothing`이면 `ArgumentError("terminal events need affect!")`.
- `observe!(x, t, index)`: 비종료 사건을 받는다 (`x`는 복사본, 바꿔도 적분에 영향이 없다). `nothing`이면 부르지 않는다.
- 모드(예: 비행/접촉)는 사용자가 닫힌 변수(closure)로 우변, 감시 함수, `affect!`에서 함께 쓴다. 재시작 뒤 우변이 바뀌어도 되는 이유는 적분기를 새로 만들기 때문이다.
- `method`: `DormandPrince`, `BDF`, `NDF`. 다른 `ODEMethod`이면 `ArgumentError("state events need method DormandPrince, BDF or NDF; fixed-step event handling is planned for task 017")`.
- `solve_events`는 `EventSolution`을 돌려준다:
  - `t::Vector{Float64}`, `x::Matrix{Float64}`: 시작점, 받아들인 모든 걸음의 끝, 종료 사건 시각(**사건 뒤** 상태). 사건 시각보다 뒤의 걸음 끝은 버린다. 마지막 시각은 `t_end`다.
  - `events::Vector{EventRecord}`: 시각 순서. `EventRecord(time_s, index, terminal, state)`, `state`는 **사건 전** 상태의 복사본. 함께 처리한 종료 사건은 번호 순서로 하나씩 적는다.
  - `statistics::ODEStatistics`: 모든 적분기(재시작 포함)의 합.
  - `restarts::Int`: 종료 사건 처리 횟수 (함께 처리한 사건은 한 번으로 센다). `guard_evaluations::Int`: `guards!` 호출 수.
- `EventIntegrator`와 `advance_events_to!`: 정해진 시각까지 사건을 처리하며 전진한다 (블록 시스템의 기록 격자용). `stop_s`에 정확히 도착한다 (014의 규칙). 재시작한 적분기의 `first_stop_s`는 지금 목표 `stop_s`다. 사건 기록, 통계, 재시작 수를 적분기에서 읽을 수 있게 한다.
- 종료 사건이 목표 시각과 같으면 사건을 처리한 뒤 그 시각에 도착한 것으로 본다.
- 재시작한 문제는 원래 `ODEProblem`의 `rhs!`, `jacobian!`, `jacobian_pattern`과 끝 시각을 그대로 쓴다.
- docstring에 위 알고리즘(δ 규칙, Illinois, 동시 사건, 재시작)과 감시 함수 식을 쓴다. 주석으로 설명할 것: 사건 시각을 구간 오른쪽 끝으로 두는 이유, δ 규칙이 막는 문제, 재시작 때 시작 간격을 다시 구하는 이유.

### 2. `NuriODE`: BDF 보간식

- `BDFIntegrator`에 보간용 필드를 더한다: 기록 사본(행렬, 생성할 때 한 번 할당), 그 걸음의 차수 q, 간격 h, 걸음 시작·끝 시각.
- `advance_bdf_step!`에서 `push_history!` 직후, `grow_bdf_step!` 전에 기록의 앞 q+1열을 사본에 복사한다 (할당 없이). 기존 걸음 결과는 바뀌지 않는다 (복사만 한다).
- `bdf_interpolate!(y, integrator, t)` (공개하지 않아도 된다): 위 사본으로 q차 라그랑주 보간. 마지막 걸음 밖이면 `ArgumentError("BDF interpolation time $t is outside the last step [t_prev, t_now]")`, 걸음 전이면 `ArgumentError("BDF interpolation needs an accepted step")`.
- 한계 (보고서에 적는다, 고치지 않는다): 재시작 뒤 첫 걸음은 q = 1이라 보간식이 직선이다. 그 걸음 안에서 0을 떠났다 돌아오는 감시 함수는 찾지 못할 수 있다 (MATLAB `ode15s`와 같은 한계).

### 3. `NuriSystem`: 블록 이벤트 인터페이스 (새 파일 `block_events.jl`)

```julia
n_events(block) -> Int                                   # 기본 0
event_directions(block) -> Vector{Int}
event_terminal(block) -> Vector{Bool}
event_values!(g, block, x, u, t, mode)                   # 감시 함수 값
apply_event!(x, block, u, t, index, mode)                # 종료 사건: 블록 상태 x와 모드를 바꾼다
refresh_mode!(mode, block, x, u, t)                      # 기본: 아무것도 하지 않음
```

- 모드는 블록별 내부 상태다: `simulation_internal_state(block)`가 가변 모드 객체를 돌려준다 (기존 연동 블록과 같은 저장소). 모드를 쓰는 블록은 `simulation_output!(y, block, x, u, t, mode, workspace)`를 정의한다.
- 새 훅 `simulation_derivatives!(dx, block, x, u, t, internal_state, workspace)`를 만든다. 기본은 `derivatives!(dx, block, x, u, t, workspace)`를 부른다. `SystemRHS`의 미분 계산이 이 훅을 부른다. 이벤트가 없는 시스템의 결과와 속도는 바뀌지 않아야 한다.
- 이벤트가 있는 블록이 하나라도 있으면 `simulate`는 이벤트 경로를 쓴다. 없으면 기존 경로를 그대로 쓴다 (결과가 비트 단위로 같다).
- 이벤트 경로 (`simulate_events.jl`):
  - 방법이 `DormandPrince`, `BDF`, `NDF`가 아니면 `ArgumentError("state events need method dopri5, bdf or ndf; fixed-step event handling is planned for task 017")`.
  - `CoSimulationBlock`과 이벤트 블록이 함께 있으면 `ArgumentError("state events cannot be combined with co-simulation blocks")`.
  - 시작 전에 모든 출력을 계산하고 이벤트 블록의 `refresh_mode!`를 블록 순서로 부른다.
  - `guards!`: 모든 출력 묶음(`rhs.groups`, 소비자가 없는 블록 포함)을 계산한 뒤, 이벤트 블록마다 입력을 읽고 `event_values!`를 부른다.
  - `affect!`: 사건 전 상태에서 출력을 계산하고, 사건 블록의 입력을 **모두 먼저 복사**한다 (리셋 값은 사건 전 값으로 읽는다). 그 뒤 블록 순서, 사건 번호 순서로 `apply_event!`를 부른다. 다시 출력을 계산하고 모든 이벤트 블록의 `refresh_mode!`를 부른다.
  - 기록 격자: `advance_events_to!(integrator, times[n + 1])` 뒤에 출력을 기록한다 (기존 경로와 같은 형식).
  - BDF·NDF는 기존처럼 `system_jacobian_pattern`으로 희소 구조를 준다. 새 블록은 `derivative_dependencies`, `output_dependencies`를 정의한다.
- `SimulationResult`에 필드 `events::Vector{SimulationEvent}`를 더한다. 인자 3개 생성자는 빈 사건 목록을 쓴다. `==`, `hash`에 사건을 넣는다.
  - `SimulationEvent(time_s, block::String, index::Int, terminal::Bool, outputs::Dict{String, Vector{Float64}})`. `outputs`는 **사건 전** 모든 블록의 출력 복사본이다. 종료·비종료 사건 모두 시각 순서로 적는다.
  - `event_times(result, block; index = 1) -> Vector{Float64}`, `event_signal(result, block, name; index = 1, port = 1) -> Vector{Float64}` (그 사건들에서 `name:port` 출력값). 없는 블록이나 출력은 `ArgumentError("unknown block $name")`, 포트가 범위 밖이면 `ArgumentError("invalid output port $name:$port")`.

### 4. `NuriSystem`: 새 블록

| 블록 | 입력 / 출력 / 상태 | 식 | 이벤트 |
|---|---|---|---|
| `Abs()` | 1 / 1 / 0 | `y = |u₁|` | 없음 (Simulink Abs의 영점 교차는 쓰지 않는다) |
| `Switch(threshold)` | 3 / 1 / 0 | `y = upper ? u₁ : u₃`, 모드 `upper`는 걸음 안에서 고정 | `g = u₂ − threshold`, 양쪽, 종료. `refresh_mode!`: `upper = u₂ > threshold` (Simulink "u2 > Threshold"). **검수 수정 (문제 기록 1.19):** `apply_event!`는 `upper ← !upper`, `refresh_mode!`는 `u₂ > threshold`이면 위, `u₂ < threshold`이면 아래, 같으면 그대로 둔다 |
| `Toggle(; direction = -1, initial = 0.0)` | 1 / 1 / 0 | `y = value` (직접 전달 없음) | `g = u₁`, 지정 방향, 종료. `apply_event!`: `value ← 1 − value` |
| `HitCrossing(; direction = 0)` | 1 / 1 / 0 | `y = u₁` | `g = u₁`, 지정 방향, **비종료** (기록만) |
| `LimitedSecondOrderIntegrator(x0, v0; lower_limit = 0.0, rest_speed = 0.0)` | 2 / 2 / 2 | 상태 `(x, v)`, `ẋ = v`, `v̇ = u₁` (가속도). 정지 모드에서는 `ẋ = v̇ = 0`. 출력 `(x, v)` (직접 전달 없음) | 1: 비정지 모드에서 `g = x − lower_limit`, 아래로, 종료 → `x ← lower_limit`, `v ← u₂`(사건 전 값). `u₂ < rest_speed`이면 `v ← 0`, 정지 모드. 정지 모드에서 g = 1. 2: 정지 모드에서 `g = u₁`, 위로, 종료 → 정지 모드를 끝낸다. 비정지 모드에서 g = −1 |

- `LimitedSecondOrderIntegrator`는 Simulink "Integrator, Second-Order Limited"의 하한과 "하한에서 dx/dt 다시 정하기"에 해당한다. `rest_speed`는 Simulink에 없는 이 작업의 멈춤 규칙이다 (위 "멈춤 규칙"). 인자 검사: `x0 < lower_limit` 또는 `rest_speed < 0` 또는 유한하지 않은 값이면 `ArgumentError`.
- `Toggle`의 `initial`은 0 또는 1, `direction`은 −1, 0, 1이 아니면 `ArgumentError`.
- 의존 구조: `Switch` 출력은 입력 1~3 모두, `LimitedSecondOrderIntegrator`의 `ẋ`는 상태 v, `v̇`는 입력 1, 출력은 각 상태 하나.
- docstring에 식과 이벤트를 쓰고, 모드가 걸음 안에서 고정되는 이유(우변이 걸음 안에서 불연속이면 오차 조절이 무너진다)를 주석으로 쓴다.

### 5. CLI와 예제

- 블록 종류: `abs`, `switch` (`threshold`), `toggle` (`direction`, `initial`), `hit_crossing` (`direction`), `limited_second_order_integrator` (`x0`, `v0`, `lower_limit`, `rest_speed`). `direction`은 문자열 `"falling"`(−1), `"rising"`(+1), `"either"`(0). 다른 값이면 `ArgumentError("invalid event direction $value; use falling, rising or either")`. 기본값: `toggle`은 `"falling"`, `hit_crossing`은 `"either"`, `initial = 0`, `lower_limit = 0`, `rest_speed = 0`.
- 요약 출력: 사건이 있으면 기존 줄들 뒤에 `events = N` 한 줄을 더한다 (N = 사건 수). 사건이 없으면 출력이 지금과 같다.
- 예제 `examples/system/bouncing_ball.toml` (순간 충돌, 공기 저항):

```toml
[case]
name = "bouncing_ball"
solver = "system"

[simulation]
t_end = 30.0
n_steps = 30
method = "dopri5"
relative_tolerance = 1e-8
absolute_tolerance = 1e-8

# 블록: ball(limited_second_order_integrator, x0 = 10, v0 = 0, lower_limit = 0, rest_speed = 1e-10),
#       speed(abs), v_speed(product, inputs = 2), drag(gain, k = -0.002), gravity(constant, value = -9.81),
#       acceleration(sum, signs = [1, 1]), restitution(gain, k = -0.9)
# 연결: ball:2 → speed:1, ball:2 → v_speed:1, speed:1 → v_speed:2, v_speed:1 → drag:1, drag:1 → acceleration:1,
#       gravity:1 → acceleration:2, acceleration:1 → ball:1, ball:2 → restitution:1, restitution:1 → ball:2
```

- 예제 `examples/system/bouncing_ball_contact.toml` (연속 접촉): `t_end = 4.5`, `n_steps = 45`, `method = "dopri5"`, `relative_tolerance = 1e-8`, `absolute_tolerance = 1e-11`.
  - 블록: `v`, `x`, `w` (integrator, x0 = 0, 10, 0), `speed` (abs), `v_speed` (product, 2), `drag` (gain −0.002), `gravity` (constant −9.81), `flight_acceleration` (sum [1, 1]), `spring` (gain −1e6), `damper` (gain −500), `force` (sum [1, 1]), `contact_acceleration` (sum [1, 1]), `acceleration` (switch 0.5), `minus_v` (gain −1), `relax` (gain −2000), `w_rate` (switch 0.5), `y` (sum [1, 1]), `guard` (switch 0.5), `mode` (toggle, falling, initial 0), `apex` (hit_crossing, either).
  - 연결: `acceleration:1 → v:1`, `v:1 → x:1`, `w_rate:1 → w:1`, `v:1 → speed:1`, `v:1 → v_speed:1`, `speed:1 → v_speed:2`, `v_speed:1 → drag:1`, `drag:1 → flight_acceleration:1`, `gravity:1 → flight_acceleration:2`, `x:1 → spring:1`, `v:1 → damper:1`, `spring:1 → force:1`, `damper:1 → force:2`, `force:1 → contact_acceleration:1`, `gravity:1 → contact_acceleration:2`, `contact_acceleration:1 → acceleration:1`, `mode:1 → acceleration:2`, `flight_acceleration:1 → acceleration:3`, `v:1 → minus_v:1`, `w:1 → relax:1`, `minus_v:1 → w_rate:1`, `mode:1 → w_rate:2`, `relax:1 → w_rate:3`, `x:1 → y:1`, `w:1 → y:2`, `force:1 → guard:1`, `mode:1 → guard:2`, `y:1 → guard:3`, `guard:1 → mode:1`, `v:1 → apex:1`.
  - 이 연결은 `prototypes/015-state-events/blocks_proto.jl`의 `contact_system()`과 같다. 최대 높이: `apex` 사건에서 `acceleration:1 < 0`이면 `x:1`. 최대 눌림: `apex` 사건에서 `acceleration:1 ≥ 0`이고 `mode:1 > 0.5`이면 `w:1`.

## 벤치마크

### 허용 오차 격자

`rtol = 10^−(3 + m/4)`, `m = 0, 2, …, 36` (1e-3 ~ 1e-12, 19점). 순간 충돌은 `atol = rtol`, 연속 접촉은 `atol = 1e-3 rtol`. MATLAB·Simulink 쪽(`benchmarks/matlab/c21_events.m`, `c21_simulink.m`)과 같다. 계산한 허용 오차를 리터럴과 `==`로 비교하지 않는다 (014 문제 2.1). 특정 허용 오차를 고를 때는 상대 차이(`isapprox(…; rtol = 1e-12)`)로 찾는다.

### 문제 정의: `benchmarks/c21_problems.jl` (새 파일)

- NuriODE 층 문제 두 개를 만드는 함수 (위 "C21 튀는 공"의 식, 멈춤 규칙 포함): 순간 충돌(`β`, `v0` 인자), 연속 접촉. 연속 접촉의 감시 함수 2는 `v`(양쪽, 비종료)다.
- 기준 데이터 읽기: `benchmarks/data/c21_bounces_linear.csv`, `c21_bounces_drag.csv`, `c21_contact_reference.csv` (형식은 `c21_reference_info.txt`).
- 정확도 지표 (MATLAB 쪽과 같은 식):
  - `bounce_drag`: `scd = −log10(첫 30번 튐 시각의 최대 절대 오차 [s])`. 튐이 30번 미만이면 NaN.
  - `contact`: `scd = −log10(max(h_max(2..10), w_max(1..10)의 최대 상대 오차))`. h_max(1)은 시작 높이 10이다. 값이 모자라면 NaN.
- NuriSystem 층: 두 예제 TOML을 읽어 `system_from_case`로 시스템을 만들고, 방법만 허용 오차에 맞게 바꿔 `simulate`한다 (`t_end`, `n_steps`는 예제 값). 저항 없음 순간 충돌은 같은 시스템에서 `drag` 블록을 `Gain(0.0)`으로 바꿔 만든다 (API로 조립).

### `benchmarks/bench_events.jl` (새 파일)

출력 줄은 모두 `EVENTS`로 시작한다. 각 줄에 층, 문제, 방법, 허용 오차, 튐 횟수 또는 극값 수, 오차, scd를 쓴다.

| 번호 | 층 | 문제와 방법 | 허용 오차 | 기준 | 시제품 |
|---|---|---|---|---|---|
| E1 | 둘 다 | 저항 없음 순간 충돌, DOPRI5 | 19개 모두 | 튐 244번 (**같아야 한다**). 첫 100번 튐 시각 최대 오차 ≤ 1e-10 s. \|t_244 − 27.129019335614225\| ≤ 1e-9 s | 244, 9.2e-12, 1.78e-10 |
| E2 | 둘 다 | 저항 있음 순간 충돌, DOPRI5 | 19개 모두 | 튐 243번 (**같아야 한다**) | 243 |
| E3 | NuriODE | 저항 있음, DOPRI5 | 1e-10 | \|t_243 − 25.589457570117118\| ≤ 2e-8 s | 2.6e-9 |
| E3s | NuriSystem | 저항 있음, DOPRI5 | 1e-10 | \|t_243 − 25.589457570117118\| ≤ 1e-7 s | 1.3e-8 |
| E4 | NuriODE | 저항 있음, v0 = 4.405230456446481, DOPRI5 | 1e-10 | \|t_마지막 − 27.129019335614225\| ≤ 1e-7 s | 1.6e-8 |
| E5 | 둘 다 | 연속 접촉, DOPRI5 | 1e-10 (atol 1e-13) | h·w 최대 상대 오차 ≤ 1e-7 | 2.5e-9 |
| E6 | 둘 다 | 연속 접촉, BDF와 NDF | 1e-10 (atol 1e-13) | h·w 최대 상대 오차 ≤ 1e-6 | 1.1e-7, 9.3e-8 |

- 보고만 (판정 없음): 출판값과의 차이 (t_B,∞ 25.589465, v0 4.39563, Simulink 표 2의 h_max·w_max 10개).
- 허용 오차 1e-10은 격자에서 `isapprox(rtol, 1e-10; rtol = 1e-12)`로 찾는다. 찾은 개수를 세어 기대 개수와 같은지도 `@test`한다 (014의 조용한 건너뜀을 막는다).

### `benchmarks/compare/events_work_precision.jl`, `events_system_work_precision.jl` (새 파일)

- 사용: `julia --project=. benchmarks/compare/events_work_precision.jl <output.csv>` (NuriODE 층), `…/events_system_work_precision.jl <output.csv>` (NuriSystem 층).
- 문제 2개 × 방법 3개(`dopri5`, `bdf`, `ndf`) × 허용 오차 19개. CSV 형식: `problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s` (`problem`은 `bounce_drag`, `contact`; scd가 NaN이면 `NaN`으로 쓴다).
- 시간은 `docs/timing-method.md`의 1단계다 (0.1 s 이상 묶음, 7번, 처음 2번 버림, 평균 / 묶음 크기). 첫 실행(JIT)은 재기 전에 한 번 한다.
  - NuriODE 층: `solve_events` 한 번.
  - NuriSystem 층: `simulate` 한 번 (시스템 준비 포함). Simulink 쪽은 Fast Restart로 컴파일을 뺀 `sim()` 한 번이다.
- 끝에 쌍(DOPRI5/`ode45`, BDF/`ode15s`, NDF/`ode15s`)과 문제마다 같은 정확도의 시간 비 중앙값, 최댓값, 맞춘 점 수를 출력한다 (`benchmarks/data/c21_matlab_events.csv`, `c21_simulink_events.csv` 대비). 오류를 던지지 않는다.
- 이 스크립트는 `benchmarks/compare/alternating_timing.jl events`, `… events_system`이 회차마다 부른다 (검수 에이전트가 이 명세 커밋에서 이미 만들었다).

## 단위 테스트 (`packages/NuriODE/test/`)

1. **톱니:** `x' = 1`, `x(0) = 0`, `t ∈ [0, 1]`, 감시 함수 `x − 0.3` (위로, 종료), `affect!`: `x ← 0`. DOPRI5, BDF, NDF 모두: 사건 시각이 0.3, 0.6, 0.9와 절대 차이 `< 1e-13`, `restarts == 3`, 마지막 상태 `0.1`과 차이 `< 1e-13`.
2. **해석해:** 저항 없음 순간 충돌 (멈춤 규칙 없이 `t ∈ [0, 20]`), DOPRI5 `rtol = atol = 1e-6`: 첫 10번 튐 시각이 식 (15) `t_m = sqrt(2 x0/g)(−1 + 2 Σ_{i<m} μ^i)`와 절대 차이 `< 1e-11`.
3. **방향:** `x' = cos t`, `x(0) = 0`, `t ∈ [0, 10]`, 감시 함수 3개 모두 `x` (방향 +1, −1, 0, 비종료), DOPRI5 `1e-10`: 위로는 2π, 아래로는 π, 3π, 양쪽은 π, 2π, 3π (t = 0의 0은 사건이 아니다). 오차 `< 1e-8`.
4. **순서:** 우변 0, `x(0) = [1.0]`, `t ∈ [0, 1]`, 감시 함수 `t − 0.2` (비종료), `t − 0.4` (종료, `affect!`는 아무것도 바꾸지 않음), `t − 0.3` (비종료), 모두 위로. DOPRI5: 사건 번호 순서가 `[1, 3, 2]`, 시각 오차 `< 1e-14`.
5. **동시 사건:** 우변 0, 감시 함수 `t − 0.5`와 `2(t − 0.5)` (둘 다 종료): `affect!`가 한 번 불리고 `indices == [1, 2]`, `restarts == 1`.
6. **δ 규칙:** 저항 없음 순간 충돌을 `x(0) = 0`, `v(0) = 1e-9`에서 시작 (DOPRI5, `rtol = atol = 1e-3`). 이때 첫 걸음(시제품 1e-4 s)이 비행 2.04e-10 s보다 길다. 테스트에서 첫 걸음 길이가 비행보다 긴지도 확인한다. 첫 사건 시각이 `2 v0/g`와 상대 차이 `< 1e-6` (시제품 2.2e-11).
7. **BDF 보간:** `x' = 1`에서 BDF 한 걸음 뒤 `bdf_interpolate!`가 걸음 안 11점에서 정확한 값과 `< 1e-14`. 마지막 걸음 밖과 걸음 전에는 위 메시지의 `ArgumentError`.
8. **상한:** 톱니에서 감시 함수 `x − 1e-3`, `max_events = 10`: `ConvergenceError`, 메시지에 `too many events`.
9. **인자 오류:** 방향 2, 길이가 다른 `terminal`, 종료 사건에 `affect!` 없음, 빈 감시 함수: 위 메시지. `solve_events(problem, Euler 같은 고정 간격 방법)`은 NuriODE에 고정 간격 방법이 없으므로, 테스트용 `ODEMethod` 하위 타입으로 위 메시지를 확인한다.
10. **적분기:** 1의 문제를 `advance_events_to!`로 `0.25, 0.5, 0.75, 1.0`에 차례로 전진한다. 매번 시각이 목표와 `==`이고, 사건 시각이 1의 결과와 절대 차이 `< 1e-13`이다.
11. **통계:** 1의 풀이에서 `statistics.steps > 0`, `guard_evaluations > 0`, DOPRI5의 `rhs_evaluations == 2 (restarts + 1) + 6 (steps + failed_steps)` (적분기마다 시작에서 2번, 시도한 걸음마다 6번; 감시 함수와 보간은 우변을 부르지 않는다).
12. **기존 결과 불변:** BDF 보간 필드를 더한 뒤에도 010~014의 BDF·NDF 테스트와 벤치마크 결과가 같다 (기존 테스트로 확인).

## 단위 테스트 (`packages/NuriSystem/test/`, 루트 `test/`)

13. **블록 식:** 각 새 블록의 입출력 수, 직접 전달, 출력, 의존 구조, 인자 오류.
14. **Switch:** `Integrator(0)`에 `Constant(1)`을 넣은 램프를 `Switch(0.5)`의 제어 입력으로, `u₁ = Constant(1)`, `u₃ = Constant(−1)`. 그 출력을 `Integrator(0)`로 적분한다 (DOPRI5 `1e-10`, `t_end = 1`, `n_steps = 10`). 끝값이 0과 `< 1e-12`, 사건이 하나 (시각 0.5와 `< 1e-14`, `terminal == true`).
15. **Toggle과 HitCrossing:** `x'' = −x` (적분기 2개, `x(0) = 0`, `x'(0) = 1`)의 `x`를 `Toggle(direction = 0)`과 `HitCrossing(direction = -1)`에 넣는다 (`t_end = 10`). Toggle 사건 시각이 π, 2π, 3π (`< 1e-8`), 끝 출력이 1 (사건 3번). HitCrossing 사건이 π, 3π.
16. **LimitedSecondOrderIntegrator:** `bouncing_ball.toml`을 `run_case`로 실행한 결과가 Julia API로 조립한 같은 시스템의 `simulate`와 `==`. `ball` 사건 1이 243번이다.
17. **연속 접촉 예제:** `bouncing_ball_contact.toml`의 `run_case` 결과가 API 조립 결과와 `==`. `mode` 사건 19번(접촉 10번, 비행 9번). `apex` 사건 중 `acceleration:1 < 0`인 첫 사건의 `x:1`(`event_signal`로 구한다)이 h_max(2) = 2.494758649222167과 상대 `< 1e-6`.
18. **BDF·NDF:** 연속 접촉 예제를 `BDF`, `NDF` (`1e-8`, atol `1e-11`)로 풀면 `mode` 사건 19번, 17과 같이 구한 h_max(2)가 상대 `< 1e-4`.
19. **이벤트 없는 시스템:** 기존 예제 결과의 `events`가 비어 있고, 인자 3개 생성자로 만든 결과와 `==`.
20. **오류:** 이벤트 블록과 `rk4`, 이벤트 블록과 연동 블록, CLI의 잘못된 `direction`: 위 메시지.
21. 루트 `test/runtests.jl`: CLI로 `bouncing_ball.toml`을 실행하면 종료 코드 0, 출력에 `events = 243`이 있다. `bouncing_ball_contact.toml`은 종료 코드 0, 출력에 `events = `가 있다.

## 검수 에이전트가 이 명세 커밋에서 이미 한 일

- 기준 데이터: `benchmarks/data/c21_bounces_linear.csv`, `c21_bounces_drag.csv`, `c21_contact_reference.csv`, `c21_reference_info.txt`.
- MATLAB·Simulink: `benchmarks/matlab/c21_events.m`, `c21_simulink.m`, 결과 `benchmarks/data/c21_matlab_events.csv`, `c21_simulink_events.csv` (MATLAB R2026a, 2026-11-25).
- `benchmarks/compare/alternating_timing.jl`: 측정 `events`, `events_system`. 풀이기 쌍별 비교, 쌍마다 맞춘 점 5개 이상, 보고만 하는 쌍. `nonstiff`의 결과는 그대로다 (014 자료로 확인).
- `docs/timing-method.md`: 쌍별 비교와 맞춘 점 규칙, 그 이유.
- `ROADMAP.md`: 015 범위, 새 016(블록 계산 속도), 017(다이오드, 고정 간격 이벤트), 018(진자).
- `prototypes/015-state-events/`: 기준해 생성기, 검사, 알고리즘 시제품, 블록 층 시제품, MATLAB 시제품.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 패키지마다 단독 `Pkg.test()`와 루트 `Pkg.test()`가 통과한다. 기존 `@test`를 삭제하거나 약하게 만들지 않는다.
2. `benchmarks/run.jl`이 통과한다. 출력에서 `Test Summary`와 그 다음 줄, `EVENTS`로 시작하는 줄, 두 새 예제(`bouncing_ball`, `bouncing_ball_contact`)의 `System speed` 줄을 뺀 나머지가 이 작업 전과 문자 단위로 같다.
3. `examples/`의 기존 케이스 파일 11개의 CLI 출력이 이 작업 전과 문자 단위로 같다.
4. 벤치마크 E1~E6과 단위 테스트 1~21을 만족한다.
5. **속도:** 검수 에이전트가 `alternating_timing.jl events 10`과 `alternating_timing.jl events_system 10`을 실행한다. 판정 쌍마다 맞춘 점이 5개 이상이고 모든 점의 10회차 중앙값이 1.0 이하이면 합격이다. `events_system`의 (연속 접촉, DOPRI5/`ode45`)는 보고만 한다 (작업 016). 시제품의 한 회차: NuriODE 층 중앙값 0.012~0.050, NuriSystem 층 0.30~0.58 (보고만 하는 쌍 1.20).
6. `test/cleanup.jl`의 규칙 검사를 새 파일도 통과한다. 새 코드는 `AGENTS.md`의 코드 규칙을 모두 따른다.
7. `docs/reports/015-state-events.md`가 있다. 보고서는 E1~E6 표, 출판값과의 비교 표 (t_B,∞, v0, Simulink 표 2), 두 work-precision 스크립트의 시간 비 표, BDF 보간의 한계를 포함한다.

## 참고 (판정에 쓰지 않음)

- Simulink 순간 충돌 모델은 자체 포화로 멈춰 약 261번 튄다 (Nuri 243번). 첫 30번 튐 지표에는 영향이 없다.
- Simulink 연속 접촉 모델의 `v = 0` 기록 수는 허용 오차에 따라 흔들린다 (문제 기록 1.12). 첫 10개 값으로 재므로 판정에는 영향이 없다.

## 범위 밖

- 고정 간격 풀이기의 이벤트 처리 (작업 017). 블록 계산 속도 (작업 016).
- 한 걸음 안에서 두 번 0을 지나는 감시 함수 (양 끝 부호가 같으면 찾지 못한다. MATLAB도 같다).
- 시간 이벤트(예정된 시각의 불연속)의 별도 처리, 대수 방정식(DAE)의 이벤트, 구조 변경(상태 수가 바뀌는 모델).
- 이벤트와 연동 해석 블록을 함께 쓰는 시스템.
