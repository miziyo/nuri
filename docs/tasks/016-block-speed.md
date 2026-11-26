# 016 — 블록 계산 속도 (블록 종류별 묶음)

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/tasks/013-block-speed.md`, `docs/problems/016-block-speed.md`, `prototypes/016-block-speed/README.md`를 읽는다. 이 명세는 `NuriSystem`의 블록 평가 구조를 바꾼다. `NuriODE`, `NuriCore`, `NuriHeat`와 수치 알고리즘(적분, 이벤트, 대수 루프 풀이, 열회로망 식)은 바꾸지 않는다.

## 목표

1. 블록 시스템의 우변과 출력 계산에서 **동적 호출과 할당을 없앤다.** 블록을 구체 타입별 묶음으로 모으고, 평가 순서를 (묶음 번호, 묶음 안 위치) 목록으로 둔다. 그러면 컴파일러가 블록마다 부를 함수를 미리 안다.
2. **계산 결과는 비트 단위로 그대로다.** 블록 함수와 계산 순서를 바꾸지 않는다.
3. 패키지를 미리 컴파일할 때 작은 블록 시스템을 한 번 풀어 **첫 실행 시간도 줄인다.**
4. 속도를 세 가지로 판정한다: 015의 Simulink 쌍 (연속 접촉 DOPRI5 ↔ `ode45` 포함), 013의 Simscape 비교, 지금 main과의 비교.

이 작업의 의도는 2026-11-25 사용자 인터뷰와 결정으로 정했다 (`docs/problems/016-block-speed.md`).
- 목표는 기준 하나를 넘기는 수정이 아니라 **구조 개선**이다. 모든 블록 모델이 함께 빨라져야 한다.
- 방식은 **타입이 고정된 블록 목록**이다 (코드 생성은 하지 않는다). 방향은 Simscape 같은 1D 시스템 해석이다. 부품이 수백 개여도 컴파일이 블록 수에 비례하면 안 된다.
- 코드는 계속 읽기 쉬워야 한다. 사용자가 코드를 읽고 배운다.
- 블록이 하나인 모델에서 생기는 고정 비용(약 2~3 µs)은 받아들인다. 그 경우만을 위한 두 번째 코드 경로는 두지 않는다.

## 배경

### 지금 경로의 비용 (main, 검수 에이전트 측정)

`SystemRHS`는 `system.blocks::Vector{Block}`(추상 타입)과 `internal_states`, `workspaces::Vector{Any}`를 반복한다. 블록마다 실행 중에 메서드를 찾고 (동적 호출), `view` 인자를 상자에 담아 할당한다.

| 모델 | 블록 / 종류 | 우변 한 번 | 우변 할당 | 풀이 시간 | 첫 실행 |
|---|---|---|---|---|---|
| C21 연속 접촉 (DOPRI5) | 20 / 9 | 2,419 ns | 1,872 B | 56.8 ms | 1.82 s |
| C21 순간 충돌 (DOPRI5) | 7 / 6 | 1,340 ns | 528 B | 15.2 ms | 1.70 s |
| 건물 10방 (BDF) | 31 / 4 | 2,171 ns | 2,784 B | 0.215 ms | 3.35 s |
| 건물 100방 (BDF) | 301 / 4 | 16,312 ns | 27,264 B | 1.62 ms | 3.37 s |
| TwoMasses (BDF) | 1 / 1 | 48 ns | 0 B | 14.6 µs | 3.19 s |
| 열 격자 100 절점 (BDF) | 1 / 1 | 680 ns | 0 B | 312 µs | 3.21 s |
| 열 격자 10,000 절점 (BDF) | 1 / 1 | 66,908 ns | 0 B | 175 ms | 3.42 s |

이 표는 `benchmarks/data/block_speed_main.csv`다 (`benchmarks/compare/block_speed.jl measure`, 모델마다 새 프로세스 3개의 중앙값).

### 검수 시제품 (`prototypes/016-block-speed/`)

- **A1 (블록 전체를 튜플 하나에):** 건물 100방에서 무너졌다. 첫 실행 49 s, 풀이 70배 느림 (문제 기록 1.3). 버린다.
- **A2 (구체 타입별 묶음):** 컴파일이 블록 종류 수에 비례한다. 패키지 안에 넣어 시험한 결과 (`in_package_experiment.patch`, 미리 컴파일 포함):

| 모델 | 우변 한 번 | 우변 할당 | 풀이 시간 (main 대비) | 첫 실행 |
|---|---|---|---|---|
| C21 연속 접촉 | 151 ns | 0 B | 5.55 ms (0.10) | 1.45 s |
| C21 순간 충돌 | 69 ns | 0 B | 1.51 ms (0.10) | 1.19 s |
| 건물 10방 | 373 ns | 0 B | 0.114 ms (0.53) | 0.84 s |
| 건물 100방 | 3,219 ns | 0 B | 1.04 ms (0.64) | 0.85 s |
| TwoMasses | 61 ns | 0 B | 17.4 µs (1.19) | 0.76 s |
| 열 격자 100 절점 | 686 ns | 0 B | 326 µs (1.04) | 0.77 s |
| 열 격자 10,000 절점 | 67~70 µs | 0 B | 163~175 ms (≈1.0) | 0.95 s |

- 7개 모델 모두 출력과 사건 시각이 main과 비트 단위로 같았다. 이 시험 코드로 `benchmarks/run.jl`(432개 통과, 수치 줄 모두 같음), 예제 13개의 CLI 출력(모두 같음), NuriSystem 테스트(통과)도 확인했다.
- 블록이 하나인 모델은 조금 느리다 (문제 기록 1.4, 1.8): TwoMasses 약 +2.5 µs (+17%), 열 격자 100 절점 약 +2~4% (+7~12 µs, 풀이마다 할당 +3.6 KB). 묶음 만들기와 우변 호출마다의 고정 비용이다.
- 아래 단위 테스트 1~6의 수치는 이 시험 코드로 확인했다 (`prototypes/016-block-speed/spec_checks.jl`). 연동 해석 예제 `rod_tank`(NuriHeat 필요)에서도 커널이 같은 객체를 보았다.
- `events_system_work_precision.jl` 한 회차 (Simulink 저장값과 비교): 연속 접촉 DOPRI5 ↔ `ode45` 중앙값 0.088 (015 검수 1.32), 나머지 쌍 0.04~0.06.
- 패키지 미리 컴파일 시간: 약 1.6 s → 4.9 s (코드를 바꾼 뒤 한 번). 패키지 읽기 시간은 같다 (약 0.47 s).

`in_package_experiment.patch`는 측정용 시험 코드다. 구조는 이 명세를 따른다: 래퍼 타입과 `getproperty` 넘겨주기(`GroupedRHS`), 버린 시험 `ErasedRHS`(문제 기록 1.7 참고)는 옮기지 않는다. 묶음과 평가 순서는 `SystemRHS`의 필드로 둔다.

시제품에서 알게 된 함정 (구현에서 반드시 지킨다):
1. **함수 인자의 특수화 (문제 기록 1.2):** 연산 함수(`kernel_output!` 등)를 인자로 받아 **부르지 않고 넘기기만 하는** 함수는 Julia가 그 함수에 맞춰 특수화하지 않는다. 그러면 안쪽이 다시 동적 호출이 된다. 그런 함수는 `operation::F ... where {F}`로 쓴다.
2. **옛 경로를 남기지 않는다 (문제 기록 1.7):** `evaluate_outputs!`에 옛 동적 경로로 가는 분기를 남겼더니 첫 호출에서 0.37 s를 컴파일했다. 대수 루프도 커널 하나로 다룬다.
3. **`Sum`의 임시 배열 (문제 기록 1.6):** `sum(signs .* u)`는 블록마다 80 B를 할당한다.

## 구현할 것

### 1. 블록 커널과 묶음 (새 파일 `packages/NuriSystem/src/block_kernels.jl`)

```julia
struct BlockKernel{B, S, W}        # 블록 하나의 평가에 필요한 것
    index::Int                     # 블록 번호 (system.blocks의 위치)
    block::B
    internal_state::S              # rhs.internal_states[index]와 같은 객체 (===)
    workspace::W                   # rhs.workspaces[index]와 같은 객체 (===)
    state_range::UnitRange{Int}    # 중앙 상태 벡터에서 이 블록의 구간
    direct_feedthrough::Bool       # has_direct_feedthrough(block)
end

struct LoopKernel                  # 대수 루프 하나 (블록 묶음)
    loop::AlgebraicLoop
end
```

- `kernel_output!(kernel, context, state, t, dx)`:
  - `BlockKernel`: 지금 `evaluate_group!(context, i::Int, ...)`와 같은 일을 한다. 직접 전달이면 `inputs!`로 입력을 읽고, `simulation_output!(context.y[i], kernel.block, view(state, kernel.state_range), context.u[i], t, kernel.internal_state, kernel.workspace)`를 부른다.
  - `LoopKernel`: `solve_algebraic_loop!(context, kernel.loop, state, t)`. 루프 안의 블록 평가는 지금처럼 둔다 (범위 밖).
  - `dx`는 쓰지 않는다 (두 연산의 인자 모양을 같게 하려고 받는다).
- `kernel_derivatives!(kernel::BlockKernel, context, state, t, dx)`: 지금 `SystemRHS` 호출의 블록 반복 본문과 같다 (`inputs!` 뒤 `simulation_derivatives!`). 모드가 없는 블록의 `nothing` 분기(문제 기록 015 1.20)는 커널의 `S = Nothing`이 대신한다.
- **묶음 만들기** `build_kernel_groups(...)` (인자는 구현이 정한다):
  1. 블록 번호 순서로 블록마다 커널을 **한 번** 만든다. 커널의 구체 타입이 처음 나오면 새 묶음을 연다. 묶음 번호는 처음 나온 순서다.
  2. 대수 루프마다 `LoopKernel`을 한 번 만든다 (같은 규칙으로 묶음에 넣는다).
  3. 묶음마다 `Vector{구체 커널 타입}`을 만들고, 묶음들을 튜플로 모은다.
  4. 평가 순서 세 개를 `Vector{Tuple{Int, Int}}` (묶음 번호, 묶음 안 위치)로 만든다: `all_steps`는 `groups` 순서, `rhs_steps`는 `rhs_groups` 순서, `derivative_steps`는 상태가 있는 블록의 번호 순서. 빈 목록도 이 타입이어야 한다.
- **묶음 고르기** `run_in_group!(operation, kernel_groups::Tuple, group_number, position, context, state, t, dx)`: 튜플의 첫 묶음이면 실행하고, 아니면 `Base.tail`로 재귀한다. `@inline`을 붙인다. 빈 튜플이면 `ArgumentError("kernel group number out of range")`.
- **순서대로 실행** `run_steps!(operation::F, context, steps, state, t, dx) where {F}`: `steps`를 반복하며 `run_in_group!`을 부른다. 주석에 함정 1을 적는다. `@noinline`을 붙인다 (시제품의 측정 조건과 같게 한다).
- 커널은 `internal_state`와 `workspace`를 **복사하지 않는다.** 이벤트의 `refresh_mode!`, `apply_event!`, 연동 해석의 `advance_internal_state!`는 `rhs.internal_states[i]` 객체를 제자리에서 바꾼다. 커널이 같은 객체를 보아야 한다.

### 2. `SystemRHS` (`simulate.jl`)

- `struct SystemRHS{KernelGroups}`로 바꾸고, 지금 필드를 모두 그대로 둔 채 `kernel_groups::KernelGroups`, `all_steps`, `rhs_steps`, `derivative_steps` 필드를 더한다. 다른 파일과 테스트가 읽는 필드(`system`, `groups`, `rhs_groups`, `ranges`, `input_sources`, `y`, `u`, `internal_states`, `workspaces`)는 이름과 뜻이 같다.
- `prepare_simulation`은 지금처럼 `(rhs, x)`를 반환한다. 끝에서 묶음과 평가 순서를 만든다.
- 우변 `(context::SystemRHS)(dx, state, t)`: `run_steps!(kernel_output!, ..., rhs_steps, ...)`, `fill!(dx, 0.0)`, `run_steps!(kernel_derivatives!, ..., derivative_steps, ...)`. 계산 순서는 지금과 같다.
- `evaluate_outputs!(context, groups, state, t)`와 `evaluate_group!`을 없애고 `evaluate_all_outputs!(context, state, t)` (`all_steps` 실행) 하나로 바꾼다. 호출하는 곳: `simulate.jl` 1곳, `simulate_events.jl` 5곳. 옛 동적 경로로 가는 분기를 남기지 않는다 (함정 2).

### 3. `Sum` (`signal_blocks.jl`)

`y[1] = sum(block.signs .* u)`를 왼쪽부터 더하는 반복문으로 바꾼다 (`total = 0.0`, `total += block.signs[i] * u[i]`). 입력 16개 미만에서는 지금과 비트 단위로 같다: Base의 `sum`은 원소 16개 미만에서 왼쪽부터 더한다. 16개 이상이면 마지막 자리가 다를 수 있다 (예제와 벤치마크의 `Sum`은 모두 3개 이하).

### 4. 미리 컴파일 작업 (새 파일 `packages/NuriSystem/src/precompile_workload.jl`, `NuriSystem.jl`의 마지막 `include`)

```julia
if ccall(:jl_generating_output, Cint, ()) == 1
    # 작은 시스템: Constant → Gain → Sum(+), Integrator → Sum(−), Sum → Integrator
    # simulate를 DormandPrince(1e-6, 1e-6)와 BDF(1e-6, 1e-6)로 한 번씩 (t_end = 1, n_steps = 2)
end
```

- `jl_generating_output`은 패키지를 미리 컴파일하는 동안에만 1이다. 이때 실행한 코드의 컴파일 결과가 패키지 캐시에 들어간다. 묶음 만들기처럼 모델과 상관없는 코드가 다음 세션의 첫 실행에서 컴파일되지 않는다 (문제 기록 1.7).
- 주석에 이 뜻과 비용(패키지 미리 컴파일이 약 3 s 늘어남, 코드를 바꾼 뒤 한 번)을 적는다.
- 이 작업은 결과를 저장하거나 출력하지 않는다. 전역 상태를 만들지 않는다.

## 벤치마크

### `benchmarks/compare/block_speed.jl` (검수 에이전트가 이 명세 커밋에서 만들었다)

```
julia --project=. benchmarks/compare/block_speed.jl measure 결과.csv 3
julia --project=. benchmarks/compare/block_speed.jl judge 결과.csv benchmarks/data/block_speed_main.csv
```

- 모델 7개를 모델마다 새 프로세스 3개에서 잰다: 첫 실행 시간, 예비 실행 뒤 풀이 시간, 우변 한 번의 시간과 할당.
- 판정 (모델마다):
  - 블록 종류 2개 이상: 풀이 시간 ≤ 0.9 × main.
  - 블록 종류 1개: 풀이 시간 ≤ 1.05 × main + 3 µs (고정 비용 3 µs는 사용자 결정, 5%는 프로세스 사이 흔들림, 문제 기록 1.4, 1.8).
  - 우변 할당 0 B. 첫 실행 ≤ main + 1.0 s.
- 구현 에이전트는 이 스크립트를 고치지 않는다. 샌드박스에서 `measure`를 한 번 실행하고 `judge` 출력 전체를 보고서에 붙인다. 샌드박스에서 실행되지 않으면 그렇게 적는다.

### `benchmarks/bench_system_speed.jl` (검수 에이전트가 이 명세 커밋에서 고쳤다)

- 건물 10·100방의 우변 할당 검사가 `bytes <= 128 × 블록 수`에서 `bytes == 0`으로 바뀌었다.
- C21 예제 두 개(`bouncing_ball`, `bouncing_ball_contact`)의 우변 할당 `== 0` 검사를 더했다.
- 이 검사들은 구현 전에는 실패한다. 기대값을 바꾸지 않는다.

### `benchmarks/compare/alternating_timing.jl` (검수 에이전트가 이 명세 커밋에서 고쳤다)

`events_system`의 보고만 하는 쌍을 없앴다. 이제 연속 접촉 DOPRI5 ↔ `ode45`도 판정한다.

## 단위 테스트 (`packages/NuriSystem/test/block_kernels.jl`, 새 파일)

1. **묶음 수:** 연속 접촉 예제(`examples/system/bouncing_ball_contact.toml`)의 `prepare_simulation`에서 `length(rhs.kernel_groups) == 9` (블록 종류 수), 묶음 길이의 합 `== 20`. 모든 묶음의 원소 타입이 구체 타입이다 (`isconcretetype(eltype(group))`).
2. **평가 순서:** 같은 예제에서 `all_steps`가 가리키는 커널의 `index` 순서가 `rhs.groups`의 블록 번호 순서와 같다. `rhs_steps`도 `rhs.rhs_groups`와 같다. `derivative_steps`는 상태가 있는 블록의 번호를 오름차순으로 가리킨다.
3. **대수 루프:** `examples/system/algebraic_loop.toml`의 `all_steps`에 `LoopKernel` 묶음이 있고, 그 묶음의 길이가 루프 수와 같다.
4. **같은 객체:** 연속 접촉 예제와, 연동 해석 블록이 있는 시스템(`packages/NuriSystem/test/cosimulation.jl`의 `TestCoSimulationAccumulator`를 쓰는 시스템)에서 모든 블록 커널이 `kernel.internal_state === rhs.internal_states[kernel.index]`, `kernel.workspace === rhs.workspaces[kernel.index]`.
5. **할당 0:** 아래 시스템에서 두 번째 우변 호출과 두 번째 `evaluate_all_outputs!` 호출의 할당이 0 B: "구현할 것 4"의 미리 컴파일 작업과 같은 작은 시스템, 두 C21 예제, `thermostat.toml`, 건물 10방 (`speed_test_building(10)`).
6. **`Sum`:** 부호와 입력 길이 n = 1, 2, …, 15에서 정해진 값(예: `u[i] = (-1)^i * 10.0^(i - 8) + 0.1 * i`, 부호는 i가 3의 배수이면 −1)으로 새 출력이 `sum(signs .* u)`와 `===`로 같다. n = 20에서는 왼쪽부터 더한 값(테스트 안의 반복문)과 `===`로 같다.
7. **잘못된 묶음 번호:** `run_in_group!`에 묶음 수보다 큰 번호를 주면 `ArgumentError("kernel group number out of range")`.

## 검수 에이전트가 이 명세 커밋에서 이미 한 일

- `benchmarks/compare/block_speed.jl`과 `benchmarks/data/block_speed_main.csv` (main 기준값).
- `benchmarks/bench_system_speed.jl`의 할당 검사 (위).
- `benchmarks/compare/alternating_timing.jl`의 보고만 하는 쌍 제거.
- `ROADMAP.md`의 016 행, `docs/problems/016-block-speed.md`의 1.1~1.8.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 패키지마다 단독 `Pkg.test()`와 루트 `Pkg.test()`가 통과한다. 기존 `@test`를 삭제하거나 약하게 만들지 않는다.
2. `benchmarks/run.jl`이 통과한다 (432개). 출력에서 `Test Summary` 줄부터 끝까지와 `System speed 할당`으로 시작하는 줄을 뺀 나머지가 이 작업 전과 문자 단위로 같다. 이 명세 커밋에서 `run.jl`은 새 할당 검사 4개만 실패한다 (428 통과, 4 실패). 실패한 실행은 모든 테스트 묶음의 요약 표를 출력하므로 `Test Summary` 뒤는 비교하지 않는다. `Test Failed` 줄과 그 스택 추적도 비교에서 뺀다.
3. `examples/`의 케이스 파일 13개(`examples/system/*.toml` 11개, `heat1d_steady/rod.toml`, `heat1d_transient/rod.toml`)의 CLI 출력이 이 작업 전과 문자 단위로 같다.
4. 단위 테스트 1~7을 만족한다.
5. **속도 (검수 에이전트가 같은 컴퓨터에서 판정한다):**
   - `block_speed.jl measure … 3` 뒤 `judge`가 "합격"이다.
   - `alternating_timing.jl events_system 10`이 합격이다 (모든 쌍, 맞춘 점 5개 이상, 모든 점의 10회차 중앙값 ≤ 1.0).
   - `system_work_precision.jl`의 Simscape 대비 시간 비 최댓값이 모든 건물·격자 크기에서 1.0 미만이다 (013 합격 기준 5의 첫 항목).
6. `test/cleanup.jl`의 규칙 검사를 새 파일도 통과한다. 새 코드는 `AGENTS.md`의 코드 규칙을 모두 따른다. 속도를 위해 읽기 쉬움을 해치지 않는다: 한 줄에 한 문장, 단계마다 짧은 주석. 특수화와 인라인을 위한 표기(`where {F}`, `@inline`)에는 왜 필요한지 주석을 단다.
7. `docs/reports/016-block-speed.md`가 있다. 보고서는 `block_speed.jl judge`의 출력 전체, 합격 기준 2에서 다른 줄의 목록, 패키지 미리 컴파일 시간(이 작업 전후), "겪은 문제"를 포함한다.

## 범위 밖

- 코드 생성 방식 (2026-11-25 사용자 결정).
- 대수 루프 안의 블록 평가, 이벤트 감시 함수(`event_values!`)와 사건 처리(`apply_event!`, `refresh_mode!`)의 동적 호출. 호출 횟수가 적다.
- `NuriODE` 적분기, 이벤트 알고리즘, 열회로망 블록 내부의 계산.
- 블록이 하나인 모델만을 위한 별도 경로 (2026-11-25 사용자 결정).
- 새 블록, 고정 간격 이벤트(017), 다이오드·진자(017, 018).
