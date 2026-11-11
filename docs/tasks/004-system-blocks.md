# 004 — 블록 시스템 뼈대 (신호 블록, 고정 시간 단계)

먼저 `AGENTS.md`와 `ROADMAP.md`의 "시스템 구조"를 읽는다.

## 목표

Simulink 방식의 블록 시스템을 만든다: 블록을 정의하고, 포트를 연결하고, 시간에 따라 시뮬레이션한다.
이 작업은 신호 블록과 모델 교환 방식만 다룬다. 물리 회로망(005)과 장 블록(006)은 이 인터페이스 위에 만든다.

## 수학 모델

블록 하나는 다음을 정의한다 (`x` 상태, `u` 입력, `y` 출력, `t` 시간 [s]).

```
dx/dt = f(x, u, t)
y     = g(x, u, t)
```

- **직접 관통 (direct feedthrough):** `g`가 `u`에 직접 의존하면 참이다. 예: 게인은 참, 적분기는 거짓 (`y = x`).
- 시스템 전체의 상태 벡터 `X`는 모든 블록의 상태를 이어 붙인 것이다.
- 시스템의 우변 `dX/dt = F(X, t)` 계산 순서:
  1. 실행 순서대로 각 블록의 출력을 계산한다. 블록의 입력은 연결된 출력 값이다.
  2. 모든 블록의 `dx/dt`를 계산한다.
- **실행 순서:** 직접 관통 블록은 자기 입력을 만드는 블록보다 뒤에 실행한다 (위상 정렬). 직접 관통이 아닌 블록의 출력은 상태만으로 계산하므로 먼저 계산할 수 있다.
- **대수 루프:** 직접 관통 블록만으로 이루어진 순환이다. 이 작업에서는 오류로 처리한다 (007에서 푼다).

## 만들 것

새 패키지 `packages/NuriSystem` (`NuriCore`에 의존).

### 1. 블록 인터페이스

```julia
abstract type Block end

n_inputs(b::Block)  -> Int
n_outputs(b::Block) -> Int
n_states(b::Block)  -> Int                    # 기본 구현: 0
initial_state(b::Block) -> Vector{Float64}    # 기본 구현: Float64[]
has_direct_feedthrough(b::Block) -> Bool
derivatives!(dx, b::Block, x, u, t)           # 기본 구현: 아무것도 하지 않음
outputs!(y, b::Block, x, u, t)
```

- `x`, `u`, `y`, `dx`는 그 블록의 부분 벡터다 (전체 벡터의 view를 써도 된다).

### 2. 신호 블록 라이브러리

| 타입 | 입력 | 출력 | 상태 | 수식 | 직접 관통 |
|---|---|---|---|---|---|
| `Constant(value)` | 0 | 1 | 0 | `y = value` | 거짓 |
| `Step(t_step, before, after)` | 0 | 1 | 0 | `y = t < t_step ? before : after` | 거짓 |
| `Gain(k)` | 1 | 1 | 0 | `y = k u` | 참 |
| `Sum(signs)` | `length(signs)` | 1 | 0 | `y = Σ signs[i] u[i]`, `signs`의 원소는 `+1` 또는 `-1` | 참 |
| `Integrator(x0)` | 1 | 1 | 1 | `dx/dt = u`, `y = x` | 거짓 |

- `Sum`의 `signs`가 비었거나 `±1`이 아닌 값을 가지면 `ArgumentError`.

### 3. 시스템 조립

```julia
sys = BlockSystem()
add_block!(sys, name::String, block::Block)
connect!(sys, (from_name, out_port), (to_name, in_port))   # 포트 번호는 1부터
```

다음은 모두 `ArgumentError`다. 메시지는 관련 블록 이름을 포함한다.

- 같은 이름의 블록을 두 번 추가.
- 없는 블록 이름 또는 범위를 벗어난 포트 번호로 연결.
- 한 입력 포트에 두 번 연결. (한 출력 포트는 여러 입력에 연결할 수 있다.)

### 4. 시뮬레이션

```julia
abstract type ODEMethod end
struct Euler <: ODEMethod end     # 1차: X += dt F(X, t)
struct Heun  <: ODEMethod end     # 2차: 사다리꼴 예측-수정
struct RK4   <: ODEMethod end     # 4차: 고전 Runge-Kutta

simulate(sys::BlockSystem, method::ODEMethod; t_end, n_steps) -> SimulationResult
```

- 고정 시간 단계 `dt = t_end / n_steps`, 시작 시각 0.
- 각 단계(stage)마다 `F(X, t)`를 새로 계산한다. 즉 단계의 상태로 블록 출력을 다시 계산한다.
- `simulate` 시작 시 검사: 연결되지 않은 입력 포트가 있으면 `ArgumentError` (블록 이름과 포트 번호 포함). 대수 루프가 있으면 `ArgumentError` (순환에 속한 블록 이름 포함).
- `t_end <= 0` 또는 `n_steps < 1`이면 `ArgumentError`.
- `SimulationResult`는 다음을 가진다.
  - `t::Vector{Float64}`: 길이 `n_steps + 1` (0부터 `t_end`까지).
  - 각 시각의 모든 블록 출력. 조회 함수: `signal(result, name, port = 1) -> Vector{Float64}` (길이 `n_steps + 1`).
  - 기록하는 출력은 그 시각의 상태 `X(t_n)`으로 계산한 값이다.
- 적분기 3개는 하나의 시간 루프를 공유하고, 한 단계 전진 함수만 다중 디스패치로 다르게 한다.

### 5. 케이스 파일 — 솔버 `"system"`

```toml
[case]
name = "lag"
solver = "system"

[simulation]
t_end = 1.0
n_steps = 100
method = "rk4"            # "euler" | "heun" | "rk4"

[[block]]
name = "input"
type = "step"             # "constant" | "step" | "gain" | "sum" | "integrator"
t_step = 0.0
before = 0.0
after = 1.0

[[block]]
name = "error"
type = "sum"
signs = [1, -1]

[[block]]
name = "inv_tau"
type = "gain"
k = 2.0

[[block]]
name = "x"
type = "integrator"
x0 = 0.0

[[connection]]
from = "input:1"
to = "error:1"

[[connection]]
from = "x:1"
to = "error:2"

[[connection]]
from = "error:1"
to = "inv_tau:1"

[[connection]]
from = "inv_tau:1"
to = "x:1"
```

- 블록 타입 이름 → 생성 함수의 등록 표를 만든다: `register_block_type!(name::String, constructor)`, 여기서 `constructor(params::AbstractDict) -> Block`. 005와 006이 이 표에 새 타입을 추가한다.
- 알 수 없는 `type` 또는 `method`이면 사용 가능한 이름을 포함한 `ArgumentError`.
- 블록에 필요한 키가 없으면 블록 이름과 키 이름을 포함한 `ArgumentError`.
- `NuriCore`에 솔버 `"system"`을 등록한다. 요약(`summary`)은 블록 수, 최종 시각, 각 블록 출력의 최종값을 출력한다.
- `bin/nuri.jl`이 `NuriSystem`을 불러온다. `bin/nuri.jl`에 솔버 이름과 블록 타입 이름을 쓰지 않는다.
- 위 예제를 `examples/system/first_order_lag.toml`로 저장한다.

## 허용 의존성

표준 라이브러리만.

## 합격 기준

단위 테스트 (`packages/NuriSystem/test/runtests.jl`):

1. 각 신호 블록의 `outputs!`, `derivatives!`, `has_direct_feedthrough`가 위 표와 일치한다.
2. 조립 오류 3가지와 `Sum` 입력 오류가 `ArgumentError`를 던진다.
3. **실행 순서:** `Constant(2) → Gain(3) → Gain(5)` 사슬을 **역순으로** `add_block!`해도 마지막 게인의 출력이 30이다.
4. **대수 루프:** `Sum → Gain → Sum`(적분기 없는 되먹임)에서 `simulate`가 `ArgumentError`를 던지고, 메시지가 두 블록 이름을 포함한다.
5. **적분기를 거치는 되먹임**(위 예제)은 대수 루프가 아니다. 오류 없이 실행된다.
6. 연결되지 않은 입력, 잘못된 `t_end`·`n_steps`·`type`·`method`, 누락된 키가 `ArgumentError`를 던진다.
7. `Step` 블록: `Step(0.5, 0, 1) → Integrator(0)`, `Euler`, `t_end = 1`, `n_steps = 10`의 최종 적분기 출력이 0.5다 (허용 오차 1e-12).
8. CLI로 `examples/system/first_order_lag.toml`을 실행하면 종료 코드 0이다.
9. 기존 테스트와 벤치마크가 모두 통과한다.

벤치마크 (`benchmarks/bench_system_blocks.jl`):

10. **1차 지연 계단 응답.** 위 예제의 블록 선도 (`dx/dt = (u - x)/τ`, `τ = 0.5`, `u = 1`, `x0 = 0`), `t_end = 1`.
    해석해 `x(1) = 1 - exp(-1/τ)`. `n_steps = 20, 40, 80, 160`에서 최종값 오차의 관측 차수:
    - `Euler`: 모두 0.9 이상 1.1 이하.
    - `Heun`: 모두 1.9 이상 2.1 이하.
    - `RK4`: 모두 3.9 이상 4.1 이하.
11. **질량-스프링-댐퍼.** `m x'' + c x' + k x = 0`, `m = 1`, `c = 0.4`, `k = 4`, `x(0) = 1`, `x'(0) = 0`, `t_end = 5`.
    블록 선도: 적분기 2개(속도, 위치), 게인 3개(`c`, `k`, `1/m`), `Sum` 1개. 블록으로만 만든다.
    해석해: `ω = sqrt(k/m)`, `ζ = c / (2 sqrt(k m))`, `ω_d = ω sqrt(1 - ζ²)`,
    `x(t) = exp(-ζ ω t) ( cos(ω_d t) + (ζ ω / ω_d) sin(ω_d t) )`.
    `RK4`, `n_steps = 100, 200, 400, 800`에서 `x(5)` 오차의 관측 차수가 모두 3.9 이상 4.1 이하이고, `n_steps = 800`의 오차 < 1e-8.
12. **전체 궤적.** 11번의 `n_steps = 800` 결과에서 모든 기록 시각의 위치 오차의 최댓값 < 1e-8.

참고 (검수 에이전트가 미리 계산한 예상값이다. 테스트 기준이 아니다):
10번 `n_steps = 20`의 오차는 Euler ≈ 1.38e-2, Heun ≈ 4.87e-4, RK4 ≈ 2.45e-7.
11번의 `x(5)` 정확값 ≈ -0.336852, `n_steps = 100`의 오차 ≈ 2.32e-6, `n_steps = 800`의 오차 ≈ 5.97e-10.

보고서:

13. `docs/reports/004-system-blocks.md`가 10번(기법 3개)과 11번의 오차·관측 차수 표를 포함한다.

## 범위 밖

물리 회로망, 장 블록, 연동 해석, 대수 루프 풀이, 가변 시간 단계, 이산 시간 블록, 사건(event) 검출, 벡터 신호(포트 하나는 스칼라 하나다), 하위 시스템(subsystem).
`Step`의 불연속 시각을 시간 단계에 맞추는 처리는 하지 않는다.
