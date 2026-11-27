# 017c — 고정 간격 풀이기의 상태 이벤트

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/tasks/015-state-events.md`, `docs/tasks/017a-dense-output.md`, `docs/tasks/017b-electrical-network.md`의 6절(시작 탐침)을 읽는다. 참고 시제품은 `prototypes/017-electrical-diode/fixed_step_system.jl`(규칙), `fixed_step_system_orders.jl`, `fixed_step_linear_drag.jl`(측정)이다. 시제품은 코드 규칙을 따르지 않는다. 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 004~017b의 규칙은 그대로 둔다.

## 목표

1. `NuriSystem.simulate`가 고정 간격 방법(`Euler`, `Heun`, `RK4`)으로도 이벤트 블록이 있는 시스템을 푼다. 지금은 `ArgumentError`를 던진다.
2. 사건은 걸음 끝에서 늦게 처리하지 않는다. 사건을 지난 걸음을 버리고(되돌림, rollback), 같은 방법의 짧은 걸음으로 사건 시각을 찾고, 사건을 적용한 뒤 남은 길이를 걸어 원래 격자로 돌아간다 (2026-11-25 사용자 결정. 늦게 처리하면 사건이 최대 한 걸음 늦어 전역 오차가 1차로 떨어진다).
3. 그 결과 방법의 관측 차수(Euler 1, Heun 2, RK4 4)가 사건이 있어도 남는다.
4. 이벤트가 없는 시스템, 가변 간격 방법(`DormandPrince`, `BDF`, `NDF`)의 결과는 바뀌지 않는다.

## 배경

### 시제품 측정 (검수 에이전트, 2026-11-27)

`fixed_step_system.jl`은 NuriSystem 내부 함수(`prepare_simulation`, `system_event_layout`, `start_event_modes!`, `refresh_event_modes!`, `advance`)를 그대로 쓰고 걸음 반복문만 새로 썼다. 오차는 기준해와의 최대 절대 오차다 (C21 다이오드와 접촉 공은 기준 최대 크기로 나눈 상대 오차).

| 문제 | 방법 | 걸음 h | 관측 차수 (이웃 격자 쌍) |
|---|---|---|---|
| 선형 저항 공 (닫힌 해), 처음 10번 튐 시각 | Euler | 4e-4 … 5e-5 s | 1.00 1.00 1.00 |
| | Heun | 8e-3 … 1e-3 s | 2.00 2.00 2.00 |
| | RK4 | 8e-2 … 1e-2 s | 3.97 3.99 4.00 |
| C21 튀는 공 (이차 저항), 처음 10번 튐 시각 | Euler | 4e-4 … 5e-5 s | 1.00 1.00 1.00 |
| | Heun | 8e-3 … 1e-3 s | 2.00 2.00 2.00 |
| | RK4 | 2e-2 … 5e-3 s | 2.69 3.56 |
| C21 이상 다이오드 (`NetworkBlock`), 0.1 µs 표본의 i | Euler | 2e-8 … 2.5e-9 s | 0.52 0.84 0.94 |
| | Heun | | 2.83 2.30 2.13 |
| | RK4 | | 4.51 4.25 4.12 |
| 같은 회로의 uC | Euler, Heun, RK4 | | 1.00 1.00 1.00 / 2.00 2.00 2.00 / 4.51 4.25 4.12 |
| 접촉 공 (`bouncing_ball_contact.toml`), 두 번째 높이 | Euler | 1e-4 … 1.25e-5 s | 1.09 1.04 1.02 |
| | Heun | | 1.90 1.95 1.98 |
| | RK4 | | 3.97 3.97 3.99 |

- 시스템 시제품의 C21 튐 시각은 손으로 쓴 ODE 시제품(`fixed_step_events.jl`)과 모든 걸음에서 같다 (비 1.00).
- C21 튀는 공의 RK4가 4차에 닿지 않는 원인은 문제다: 공기 저항 −β v|v|의 v에 대한 2계 도함수가 꼭대기(v = 0)에서 끊긴다. RK4의 4차는 우변이 4번 미분 가능해야 한다. 그래서 RK4 차수는 우변이 매끄러운 선형 저항 공(닫힌 해)으로 판정한다. 가장 작은 걸음 1.25e-3 s에서 오차 1.8e-12 s는 반올림 수준이라 차수에 쓰지 않는다.
- C21 다이오드의 Euler i는 거친 격자에서 점근 영역 밖이다 (0.52). 가장 작은 쌍만 판정한다.
- 늦은 처리(걸음 끝에서 바로 적용)는 1차로 떨어진다 (`fixed_step_events.jl`의 `late`). 이 작업은 늦은 처리를 만들지 않는다.

## 구현할 것

### 1. 새 파일 `packages/NuriSystem/src/simulate_fixed_events.jl`

```julia
simulate_fixed_events(system, method::Union{Euler, Heun, RK4}; t_end, n_steps, max_events=100_000)
    -> (SimulationResult, FixedStepEventStatistics)
```

`FixedStepEventStatistics`는 불변 구조체다: `step_calls` (`advance` 호출 수, 시험·탐침·근 찾기 포함), `terminal_events` (상태를 바꾼 사건 시각 수, 동시 사건은 1), `observed_events` (관찰 사건 수), `guard_evaluations` (감시 함수 계산 수). 내보내지 않는다.

기호: 격자 tₙ = `times[n]` (`range(0, t_end; length=n_steps + 1)`), 한 걸음 Φ(x, t, h) = `advance(method, rhs, x, t, h)` (기존 함수), 감시 함수 g(x, t) = `simulate_events`의 `guards!`와 같은 계산.

**준비.** `prepare_simulation`, `system_event_layout`으로 시작한다. 연동 해석 블록 검사는 `simulate_events`와 같다. 처음 모드는 `start_event_modes!(rhs, ranges, x, times[1], times[end])`로 정한다 (017b 시작 탐침).

**격자 반복.** n = 1, …, n_steps + 1마다:
1. tₙ의 출력을 기록한다 (기존 고정 간격 경로와 같이 `evaluate_all_outputs!` 뒤 `rhs.y` 복사).
2. 대기 중인 격자 사건(아래 7)이 있으면 지금 적용한다. 기록이 먼저이므로 tₙ의 기록은 사건 전 모드다 (017a 규칙).
3. n = n_steps + 1이면 끝낸다.
4. t = tₙ에서 t_grid = tₙ₊₁까지 아래 "부분 걸음"을 되풀이한다.

**부분 걸음.** h = t_grid − t (사건이 없으면 h = tₙ₊₁ − tₙ).
1. 시험 걸음 x_trial = Φ(x, t, h)와 g_right = g(x_trial, t_grid)를 계산한다.
2. 왼쪽 감시 값 g_left: 바로 앞 부분 걸음이 사건 없이 끝났으면 그 g_right를 이어 쓴다 (탐침 시각 τ_left = 0). 시작 직후와 사건 직후에는 015의 `set_event_left!`와 같은 규칙으로 읽는다: δ = min(max(100 eps(t_grid), 1e-9 h), h), g(Φ(x, t, δ), t + δ). 값이 정확히 0인 감시 함수는 δ를 10배씩 늘려 (10 δ < h인 동안) 다시 읽는다. 감시 함수마다 마지막 δ를 τ_left로 둔다.
3. 교차 판정은 015의 `crosses_event`(방향 −1, 0, +1)와 같다.
4. 교차한 감시 함수 k마다 φₖ(τ) = gₖ(Φ(x, t, τ), t + τ)의 근 τₖ ∈ (τ_left,k, h]를 015의 `locate_event!`와 같은 Illinois 법으로 찾는다 (할선, 구간 밖이면 이분, 같은 끝이 연속으로 남으면 반대 끝 값을 절반, 구간 폭 ≤ 4 eps(t + h)에서 멈춤, 최대 200번, 오른쪽 끝 반환). 보간 대신 같은 방법의 짧은 걸음 Φ(x, t, τ)를 쓴다. Φ의 국소 오차가 O(h^{p+1})이므로 사건 시각과 상태가 방법의 차수로 맞는다.
5. 종료 사건(`event_terminal`이 `true`) 중 가장 이른 근을 τ*로 둔다. 한계 τ_lim = τ* + 4 eps(t + τ*) (종료 사건이 없으면 ∞).
6. 관찰 사건(`false`) 중 τₖ가 유한하고 ≤ τ_lim인 것을 τₖ 순서로 기록한다: 상태 Φ(x, t, τₖ), 시각 t + τₖ에서 `simulate_events`의 `observe!`와 같은 기록. 관찰 사건은 걸음을 나누지 않는다.
7. 종료 사건이 없으면 x ← x_trial로 받아들이고 부분 걸음 반복을 끝낸다.
8. 종료 사건이 있고 h − τ* ≤ 4 eps(t_grid)이면 (격자 사건): x ← x_trial, τₖ ≤ τ_lim인 종료 사건 번호들을 시각 t_grid로 대기시키고 반복을 끝낸다. 다음 격자 반복의 2단계에서 적용한다.
9. 그 밖에는 x ← Φ(x, t, τ*), t ← t + τ*로 가서, τₖ ≤ τ_lim인 종료 사건을 모두 함께 `simulate_events`의 `affect!`와 같은 방법으로 적용한다 (사건 전 출력 기록, 리셋 입력을 먼저 보관, `apply_event!`, `refresh_event_modes!`). 다음 부분 걸음의 왼쪽 값은 2단계의 탐침 규칙을 쓴다.
10. 적용한 종료 사건 시각의 합계가 `max_events`를 넘으면 `NuriCore.ConvergenceError("too many events: more than $(max_events) terminal events")`를 던진다 (015와 같은 문장).

**끝.** 사건 기록을 시각 순서로 정렬하고 (`simulate_events`와 같이) `SimulationResult(times, recorded, names, event_log)`와 통계를 돌려준다.

함수를 작게 나눈다 (예: 왼쪽 값 탐침, 근 찾기, 부분 걸음, 격자 반복). 한 걸음 함수 `advance`는 바꾸지 않는다.

### 2. `simulate_events.jl`

- `simulate_events(system, method; t_end, n_steps)`가 `method isa Union{Euler, Heun, RK4}`이면 `simulate_fixed_events(system, method; t_end, n_steps)`를 돌려준다.
- 지원하지 않는 방법의 오류 문장을 `"state events need method dopri5, bdf, ndf, euler, heun or rk4"`로 바꾼다.
- `simulate`의 docstring에 고정 간격 이벤트 처리를 한 줄 더한다 (되돌림, 사건 시각까지 짧은 걸음, 격자로 복귀).

### 3. `NuriODE`

`solve_events`(`event_integrator.jl`)의 오류 문장 `"...; fixed-step event handling is planned for task 017"`을 `"state events need method DormandPrince, BDF or NDF; fixed-step methods handle events in NuriSystem.simulate"`로 바꾼다. 다른 동작은 바꾸지 않는다.

### 4. CLI 예제 `examples/system/bouncing_ball_rk4.toml`

선형 저항 공: `limited_second_order_integrator` (x0 = 10, v0 = 0, lower_limit = 0, rest_speed = 0), `gain` drag (k = −0.1, 입력 ball:2), `constant` gravity (−9.81), `sum` acceleration (signs [1, 1]), `gain` restitution (k = −0.9, ball:2 → ball:2). `[simulation]`: t_end = 15, n_steps = 1500, method = "rk4". 머리 주석은 한국어 한 줄이다.

## 단위 테스트

새 파일 `packages/NuriSystem/test/fixed_step_events.jl` (`runtests.jl`에 추가). 1~6, 8~10은 NuriSystem 블록만 쓴다.

1. **되돌림 정확도.** 저항 없는 공 (위 예제에서 drag 없음): Heun, RK4, t_end = 12, n_steps ∈ {1200, 1197}. 일정 가속도를 두 방법이 정확히 적분하므로 처음 5번 튐 시각이 닫힌 해 t₁ = √(2·10/g), tₖ₊₁ = tₖ + 2 vₖ / g, vₖ = 0.9ᵏ √(2 g·10)와 1e-11 s 안에서 같다 (시제품 5.3e-15 s. 늦은 처리면 최대 0.01 s 틀린다).
2. **격자 사건.** `Constant(1)` → `Integrator(-0.5)` → `Toggle(direction=1)`, Euler, t_end = 1, n_steps = 8 (h = 0.125, 이진수로 정확). 사건 1개, 시각 == 0.5. 토글 출력 기록은 t = 0.5에서 0.0, t = 0.625에서 1.0. 사건 기록의 토글 출력은 0.0.
3. **한 걸음 안의 사건 2개.** x' = 1, x(0) = 0. 토글 A의 입력 x − 0.3, 토글 B의 입력 x − 0.35 (`Constant`와 `Sum`), 방향 +1. Euler, t_end = 1, n_steps = 1. 사건 순서 A, B, 시각 오차 ≤ 1e-15 s. t = 1의 두 토글 출력은 1.0.
4. **동시 사건.** 같은 신호 x − 0.3에 토글 2개. 사건 기록 2개의 시각이 같고 두 출력 모두 바뀐다.
5. **관찰 사건은 궤적을 바꾸지 않는다.** `Constant(1)` → `Integrator(-0.3)` 시스템에 `HitCrossing()`을 붙인 것과 붙이지 않은 것을 Euler, Heun, RK4 (t_end = 1, n_steps = 8)로 푼다. 적분기 출력이 `==`로 같고, 관찰 사건 1개 (terminal = false), 시각 오차 ≤ 1e-15 s.
6. **사건 수 상한.** 조화 진동자 x'' = −x (`Integrator` 2개와 `Gain(-1)`, x(0) = 1), `Toggle(direction=0)` 입력 x, RK4, t_end = 100, n_steps = 10_000. `simulate_fixed_events(...; max_events=10)`가 `ConvergenceError("too many events: more than 10 terminal events")`를 던진다. 상한이 없으면 사건 수는 32개 (t = (k − 1/2)π)이고 시각 오차 ≤ 2e-8 s (시제품 8.2e-9 s).
7. **시작 탐침 (`packages/NuriNetwork/test/circuits.jl`에 추가).** 017b의 램프 전압 회로(1000 t V → 1 kΩ → 이상 다이오드 → 접지, 문제 기록 1.33 (가))를 RK4, t_end = 1e-3, n_steps = 100으로 푼다. 다이오드가 t = 0부터 켜져서 전류 기록이 i = t [A]와 1e-12 A 안에서 같다.
8. **접촉 공.** `bouncing_ball_contact.toml`의 시스템을 Heun, RK4 (t_end = 4.5, n_steps = 180_000)로 푼다. 모드 사건 19개. 두 번째 높이가 DOPRI5 (rtol 1e-12, atol 1e-14) 결과와 상대 3e-4 (Heun), 2e-8 (RK4) 안에서 같다 (시제품 2.73e-4, 1.52e-8).
9. **CLI.** `run_case(load_case("examples/system/bouncing_ball_rk4.toml"))`가 API로 만든 같은 시스템의 `simulate` 결과와 `==`로 같다. 첫 튐 시각이 닫힌 해(벤치마크의 BigFloat 계산과 같은 식)와 1e-10 s 안에서 같다.
10. **오류 문장.** 기존 테스트 `packages/NuriSystem/test/state_events.jl`의 "지원하지 않는 이벤트 설정"에서 RK4 오류 줄을 지운다 (이제 지원한다). 대신 `struct UnsupportedEventMethod <: NuriODE.ODEMethod end`로 새 문장 `"state events need method dopri5, bdf, ndf, euler, heun or rk4"`를 확인한다. `packages/NuriODE/test/state_events.jl`의 189행 문장을 3절의 새 문장으로 바꾼다. 이 두 줄 말고 기존 테스트를 바꾸지 않는다.

## 벤치마크

새 파일 `benchmarks/bench_fixed_step_events.jl` (`benchmarks/run.jl`에 추가). 출력 줄은 `FIXEDEVENTS <문제> <방법> h=<걸음> error=<오차> order=<차수 또는 -> events=<사건 수>` 형식이다. 기존 줄은 글자 하나도 바뀌지 않는다. 차수는 이웃 격자 쌍마다 log(eₖ/eₖ₊₁)/log(hₖ/hₖ₊₁)이다. 모든 문제에서 n_steps = t_end / h는 정수다 (`round(Int, t_end / h)`로 만들고 |n_steps·h − t_end| ≤ 1e-9 t_end를 확인한다). 기준값과 출처, 허용 오차의 근거를 코드 주석에 적는다.

| 문제 | 기준 | 방법: 걸음 | 판정 (모든 쌍의 차수, 가장 작은 걸음의 오차) | 시제품 |
|---|---|---|---|---|
| B1 선형 저항 공, 처음 10번 튐 시각 [s] | 닫힌 해 x(t) = x₀ + (v₀ + g/c)(1 − e^{−ct})/c − g t/c, v(t) = (v₀ + g/c) e^{−ct} − g/c의 근을 BigFloat(256비트) Newton 법으로 (c = 0.1 1/s, g = 9.81, e = 0.9). t_end = 16 | Euler: 4e-4, 2e-4, 1e-4, 5e-5 | ≥ 0.95, ≤ 3.0e-3 | 1.00, 2.65e-3 |
| | | Heun: 8e-3, 4e-3, 2e-3, 1e-3 | ≥ 1.9, ≤ 2.0e-6 | 2.00, 1.77e-6 |
| | | RK4: 8e-2, 4e-2, 2e-2, 1e-2 | ≥ 3.8, ≤ 1.2e-11 | 3.97~4.00, 8.80e-12 |
| B2 C21 튀는 공 (`bouncing_ball.toml`의 시스템), 처음 10번 튐 시각 [s] | `benchmarks/data/c21_bounces_drag.csv`. t_end = 20 | Euler: 4e-4 … 5e-5 | ≥ 0.95, ≤ 3.5e-3 | 1.00, 3.15e-3 |
| | | Heun: 8e-3 … 1e-3 | ≥ 1.9, ≤ 7.0e-7 | 2.00, 6.01e-7 |
| | | RK4: 2e-2, 1e-2, 5e-3 | ≥ 2.5, ≤ 1.0e-10 (꼭대기의 비매끄러움, 배경 참고) | 2.69 3.56, 6.94e-11 |
| B3 C21 이상 다이오드 (`NetworkBlock`, 017b `c21_network(ideal_diode())`), 0.1 µs 표본의 i, uC 상대 오차 | `electrical_c21_ideal_reference.csv`. t_end = 500e-6, n_steps = 5000 × {5, 10, 20, 40}, factor번째 기록마다 비교. 사건 150개 | Euler | i: 가장 작은 쌍 ≥ 0.9, ≤ 8.5e-5. uC: ≥ 0.95, ≤ 7.5e-4 | 0.94, 7.73e-5 / 1.00, 6.67e-4 |
| | | Heun | i, uC: ≥ 1.9. i ≤ 3.3e-6, uC ≤ 4.0e-7 | 2.13~2.83, 2.93e-6 / 2.00, 3.55e-7 |
| | | RK4 | i, uC: ≥ 3.9. i ≤ 1.7e-9, uC ≤ 1.4e-11 | 4.12~4.51, 1.50e-9 / 1.26e-11 |
| B4 접촉 공 (`bouncing_ball_contact.toml`의 시스템), 두 번째 높이와 첫 번째 압축 깊이의 상대 오차 | 같은 시스템의 DOPRI5 (rtol 1e-12, atol 1e-14). t_end = 4.5, n_steps = 45 × {1000, 2000, 4000, 8000} | Euler | ≥ 0.95. 높이 ≤ 3.8e-2, 깊이 ≤ 9.4e-3 | 1.02~1.09, 3.45e-2 / 0.99~1.02, 8.53e-3 |
| | | Heun | ≥ 1.85, 모드 사건 19개. 높이 ≤ 7.7e-5, 깊이 ≤ 1.9e-5 | 1.88~1.98, 6.94e-5 / 1.74e-5 |
| | | RK4 | ≥ 3.8, 모드 사건 19개. 높이 ≤ 1.1e-9, 깊이 ≤ 2.7e-10 | 3.93~3.99, 9.59e-10 / 2.40e-10 |

B3의 회로와 기준 읽기는 `benchmarks/electrical_network_fixtures.jl`을 쓴다. B2, B4는 `benchmarks/c21_problems.jl`의 `c21_system_case`, `c21_system_extrema`를 쓴다.

## 허용 의존성

새 의존성 없음. NuriSystem은 이미 NuriODE, NuriCore를 쓴다.

## 합격 기준

1. 단위 테스트 1~10과 벤치마크 B1~B4가 모두 통과한다.
2. `benchmarks/run.jl`의 기존 줄과 기존 CLI 예제 출력이 글자 하나도 바뀌지 않는다. 이벤트 없는 시스템과 가변 간격 경로의 코드를 바꾸지 않는다.
3. 루트 `Pkg.test()`가 통과한다.
4. 보고서에 B1~B4의 표(걸음, 오차, 차수, 사건 수, `step_calls`)를 적는다.

## 검수 에이전트가 따로 하는 것 (구현 범위 밖)

- Simulink 고정 간격 풀이기(ode1, ode2(Heun), ode4)의 "고정 간격 영점 교차 검출" 옵션과 같은 문제(B1, B2)의 정확도 비교를 MATLAB로 실행해 보고만 한다.

## 범위 밖

- 늦은 처리(걸음 끝 적용) 선택 옵션.
- 관찰 사건에서 걸음을 나누는 것 (C21 공의 꼭대기 나눔으로 RK4가 4차에 가까워지는 것은 시제품 `ball_apex_check.jl`에서 확인했다).
- 연동 해석 블록과 이벤트를 함께 쓰는 것 (지금처럼 오류).
- 고정 간격 경로의 할당 줄이기와 속도 판정 (비교할 같은 방식의 상대가 없다).

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 되돌림 (늦은 처리 아님) | 늦은 처리는 사건이 최대 한 걸음 늦어 전역 1차로 떨어진다 | 2026-11-25 사용자 결정, 시제품 `late` |
| 근 찾기에 같은 방법의 짧은 걸음 Φ(x, t, τ) | 고정 간격 방법에는 밀집 출력이 없다. Φ를 쓰면 사건 시각과 상태가 방법의 차수로 맞는다 | `fixed_step_events.jl` 머리 주석 |
| 015의 왼쪽 탐침·교차·Illinois 규칙 재사용 | 가변 간격 경로와 같은 사건을 같은 방법으로 잡는다. 재시작 직후 g = 0의 짧은 왕복을 놓치지 않는다 | 015, 문제 기록 1.33 |
| 격자 사건은 기록 뒤 적용 | 017a: 사건 전 기록은 사건 전 모드 | 017a 명세 |
| 관찰 사건은 걸음을 나누지 않음 | 관찰 블록을 붙여도 궤적이 바뀌지 않아야 한다 (테스트 5) | — |
| RK4 차수는 선형 저항 공으로 판정 | 이차 저항은 꼭대기에서 우변의 2계 도함수가 끊겨 RK4 4차의 전제가 깨진다 | 시제품 측정 2.69, 3.56 |
| 한계는 시제품 값의 약 1.1배 | 같은 계산이면 결과가 같아야 한다. 작은 여유는 연산 순서 차이 | 017b B1 |
