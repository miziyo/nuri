# 052 — BDF·NDF 종속 상태 어긋남 고침 (Jacobian의 상태 제약 투영)

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표 (052 행), `docs/problems/051a-gear-load-efficiency.md` (문제 0.9, 1.4)를 읽는다. 참고:

- `prototypes/052-dependent-drift/notes.md`: 조사 경위와 측정 (이 명세의 숫자 출처).
- `prototypes/052-dependent-drift/jacobian_projection_bench.jl`: 검수 에이전트의 시험 고침 (`@eval`로 덮어씀). 동작은 이 명세의 글을 따른다.
- `prototypes/052-dependent-drift/check_points.jl`: 실패 5점, CD1, 047 회귀 시험 (DS2, SY2)의 측정.
- `prototypes/052-dependent-drift/invariant_unit.jl`, `cd1_output.jl`, `diagnose.jl`: 아래 테스트의 시제품.
- `packages/NuriNetwork/src/dependent_states.jl`: 숨은 상태 제약 Wᵀ b(x) = 0과 `DependentStateReduction`.

시제품은 코드 규칙을 따르지 않는다.

## 목표

종속 상태 (회로망의 숨은 상태 제약에 묶인 상태)가 BDF·NDF 적분 중 제약에서 벗어나지 않게 한다. DOPRI5의 결과는 바꾸지 않는다. 검사 문턱 (`check_state_constraints`의 1e-9 · max(1, scale))은 바꾸지 않는다.

## 배경

- 회로망의 상태 제약은 C x + c₀ = 0이다. C = W_sᵀ ∂r/∂x (`reduction.constraint_states`, 제약 수 k × 회로망 상태 수)이고, 회로망의 ẋ = f(x, t)는 C f = 0을 만족한다 (CD1에서 |C f| / (|C| |f|) = 8e-17).
- BDF·NDF의 해 (Newton의 고정점)는 C x를 보존한다. 예측값과 이력은 계수 합이 1인 상태의 조합이고 C f = 0이기 때문이다.
- Newton은 허용치까지만 수렴한다. 차분 Jacobian의 C J는 0이어야 하지만 반올림 잡음으로 |C J| / (|C| |J|) = 2e-6 ~ 2e-5다. 그래서 남은 반복 오차가 C 방향 성분을 가지고, C x가 걸음마다 조금씩 바뀐다. 느슨한 허용치일수록 남은 오차가 크다.
- 결과 (`notes.md` 1~2절):
  - 051a 속도 CSV의 5점이 모드 재준비 검사에서 "inconsistent dependent states"로 멈춘다: SL1 BDF rtol 3.162278e-5, SL1 NDF 1e-4, SL1 NDF 3.162278e-5, ST1 BDF 1e-5, VE2 NDF 1e-4 (atol = 1e-3 rtol).
  - 모드가 없는 051 CD1은 멈추지 않지만 출력의 제약 어긋남이 상대 1.4e-10 (BDF rtol 1e-4), 4.9e-10 (NDF rtol 1e-4)이다.
- 고침: Newton 행렬에 쓰는 Jacobian을 제약 방향으로 투영한다. J ← J − Cᵀ (C Cᵀ)⁻¹ C J. 그러면 C J = 0이 되어 Newton 수정량이 C 방향 성분을 갖지 않는다. Newton 행렬만 바뀌므로 Newton의 고정점 (BDF 해)은 같다.
- 버린 방법: Newton 수정량 투영 (δ ← δ − Cᵀ (C Cᵀ)⁻¹ C δ). 고정점을 바꿔 크게 나빴다 (`notes.md` 3절). 쓰지 않는다.

## 구현할 것

### A. NuriODE: 상태 제약 콜백과 Jacobian 투영

1. `ODEProblem`에 키워드 `state_constraints = nothing`을 더한다 (`ode_problem.jl`). 값은 `nothing` 또는 인수 없는 함수다. 함수는 `nothing` 또는 `k × N` 행렬 `C` (`Matrix{Float64}`)를 돌려준다. 뜻: 현재 모드에서 우변이 C f(x, t) = 0을 만족한다. 필드 이름도 `state_constraints`다. docstring에 위 식과 "Newton 행렬의 Jacobian을 J ← J − Cᵀ (C Cᵀ)⁻¹ C J로 투영한다. DOPRI5는 이 값을 쓰지 않는다"를 쓴다.
2. 사건 재시작 (`event_integrator.jl`의 `restart_event_solver!`)이 새 `ODEProblem`을 만들 때 `state_constraints`를 넘긴다. NuriODE 안에서 `ODEProblem`을 다시 만드는 다른 곳이 있으면 모두 같게 한다.
3. `evaluate_jacobian!(work, problem, x, t, floor)` (`bdf_newton.jl`, 평가 횟수를 세는 함수)에서 Jacobian을 채운 뒤 (차분과 `jacobian!` 콜백 두 경로 모두) 새 함수 `project_state_constraints!(work.jacobian, work, problem)`를 부른다.
4. `project_state_constraints!`:
   - `problem.state_constraints === nothing`이면 아무것도 하지 않는다. 콜백이 `nothing`을 돌려주거나 `size(C, 1) == 0`이어도 아무것도 하지 않는다.
   - `size(C, 2) != N`이면 `ArgumentError("state_constraints must return a matrix with N columns")`.
   - Cᵀ (C Cᵀ)⁻¹ (N × k, 아래 H)를 만든다. C C ᵀ (k × k)는 LU로 푼다 (NuriCore 또는 표준 라이브러리 `LinearAlgebra`). H는 `BDFWork`에 보관하고, 콜백이 앞과 같은 행렬 객체 (`===`)를 돌려주면 다시 만들지 않는다. C C ᵀ가 특이하면 `ArgumentError("state_constraints rows must be linearly independent")`.
   - P = C J (k × N)를 만든 뒤 J[i, j] −= Σ_r H[i, r] P[r, j]를 적용한다.
   - 조밀 `Matrix`: 모든 원소에 적용한다.
   - 희소 `ColoredJacobian`: P는 구조 안의 원소로 계산한다. 갱신도 구조 안의 원소 (i, j)에만 한다. 구조 밖의 값은 버린다. 연결된 회로망의 상태 행은 같은 열 집합을 가지므로 버리는 값이 생기지 않는다 (시제품 전체 벤치마크에서 최대 0, `notes.md` 4절). 주석에 이 이유를 쓴다.
   - C의 크기가 같으면 할당하지 않는다 (P, H 같은 작업 배열은 `BDFWork`에 두고 크기가 바뀔 때만 다시 만든다).
5. DOPRI5 (`dormand_prince*.jl`)는 바꾸지 않는다.

### B. NuriSystem: 전체 상태의 C를 만든다

1. 블록의 상태 제약을 묻는 일반 함수 `state_constraint_rows(block, internal_state)`를 NuriSystem에 정의한다. 기본 방법은 `nothing`을 돌려준다. 돌려주는 값은 그 블록 상태 수만큼의 열을 가진 행렬이다.
2. BDF·NDF용 `ODEProblem`을 만드는 두 곳 (`simulate_bdf.jl`의 `simulation_integrator`, `simulate_events.jl`의 `event_ode_problem(::Union{BDF, NDF}, ...)`)에서 `state_constraints`를 넘긴다. DOPRI5용 문제에는 넘기지 않는다.
3. 넘기는 함수는 블록마다 `state_constraint_rows(rhs.system.blocks[i], rhs.internal_states[i])`를 모아 전체 C (k × 전체 상태 수)를 만든다. 블록 i의 행렬은 열 `rhs.ranges[i]`에 놓는다. 모든 블록이 `nothing`이면 `nothing`을 돌려준다.
4. 전체 C는 보관한다. 블록이 돌려준 행렬 객체들이 지난번과 모두 같으면 (`===`) 보관한 같은 객체를 돌려준다 (NuriODE의 H 재사용이 이 동일성에 기댄다). 하나라도 바뀌면 새 행렬을 만든다.

### C. NuriNetwork: 회로망 블록의 C

1. `NuriSystem.state_constraint_rows(block::NetworkBlock, workspace::NetworkWorkspace)`: `workspace.reduction === nothing`이면 `nothing`, 아니면 `workspace.reduction.constraint_states`를 돌려준다 (복사하지 않는다. 모드를 다시 준비하면 새 `DependentStateReduction`이 생기므로 객체가 바뀐다).
2. 희소 회로망 작업 공간은 종속 상태를 지원하지 않는다 (지금 `ArgumentError`). 기본 방법 (`nothing`)을 쓴다.
3. Jacobian 평가는 그 상태에서 우변을 먼저 부르므로 (차분의 기준값) 모드와 `reduction`이 이미 준비되어 있다. 우변을 부르지 않는 경로 (`jacobian!` 콜백)는 NuriSystem이 쓰지 않는다.

## 테스트

### NuriODE (`packages/NuriODE/test/`에 새 파일 `state_constraints.jl`, `runtests.jl`에 더함)

시험 문제 (`invariant_unit.jl`): ẋ₁ = g, ẋ₂ = −g, ẋ₃ = x₁ − x₃, g = −10 (x₁ − x₂) + cos 3t, x(0) = (1, 0.25, 0), t ∈ [0, 5]. 불변량 x₁ + x₂ = 1.25, C = [1 1 0]. `jacobian!`은 참 Jacobian의 J[1, 1]에 섭동 p를 더한다 (C J ≠ 0). 측정값은 `solve_ode`의 기록에서 max |x₁ + x₂ − 1.25|.

1. p = 0.5, `state_constraints = () -> C`: BDF rtol 1e-4, NDF rtol 1e-4, BDF rtol 1e-8 (atol 1e-3 rtol)에서 ≤ 1e-13 (시제품 6.7e-16, 8.9e-16, 3.6e-15).
2. 같은 문제를 `state_constraints` 없이 풀면 BDF rtol 1e-4에서 ≥ 1e-7 (시제품 9.9e-7. 시험이 어긋남을 볼 수 있음을 확인한다).
3. p = 0이면 투영해도 걸음 수가 같고 (81, 78, 296), 기록의 차이가 1e-14 이하다.
4. 오류: 열 수가 N이 아닌 C, 일차 종속인 두 행 ([1 1 0; 2 2 0])은 위 `ArgumentError` 문장.
5. 희소 구조 경로: 같은 문제를 `jacobian_pattern` (조밀 3×3 구조)과 함께 풀어 1과 같은 판정.
6. 사건 재시작 뒤에도 투영한다: `EventProblem`으로 x₃ − 0.3 = 0을 종료 사건 (재설정 없음)으로 두고 BDF rtol 1e-4로 풀어 1과 같은 판정.
7. 할당: C가 같은 객체인 동안 `project_state_constraints!` 두 번째 호출부터 할당 0바이트.

### NuriNetwork (`packages/NuriNetwork/test/`에 새 파일 `dependent_state_drift.jl`, `runtests.jl`에 더함)

8. 051 CD1 (`benchmarks/gear_fixtures.jl`의 `gear_records("CD1", method)`): max |0.2 ω₁ + ω₃| / max |ω₁| (출력 기록 1행, 3행) ≤ 1e-14. BDF rtol 1e-4, NDF rtol 1e-4, BDF rtol 1e-6 (시제품 2.0e-16, 4.0e-16, 4.3e-16. 지금 1.4e-10, 4.9e-10, 1.3e-12).
9. `state_constraint_rows`: 종속 상태가 있는 회로망 (CD1)에서 첫 우변 호출 뒤 C가 `k × 상태 수`이고 C f = 0 (상대 1e-12)이다. 종속 상태가 없는 회로망 (RC 회로)에서는 `nothing`이다.

### 기존 테스트

종속 상태가 없는 모드에서는 투영하지 않는다 (`reduction === nothing`). 첫 시제품이 이 모드에서 지난 모드의 C로 투영해 047 회귀 시험 (DS2 BDF rtol 1e-12, `recording.jl`)이 4.67e-10 > 4e-10으로 실패했다. 고친 시제품은 DS2, SY2 값이 지금과 같다 (`notes.md` 7절).

투영은 BDF·NDF의 Newton 행렬만 바꾼다. 종속 상태가 없는 모델과 DOPRI5는 비트 단위로 같아야 한다. 종속 상태가 있는 모델의 BDF·NDF 값은 반올림 수준으로 바뀐다. 기존 테스트의 기준값과 허용 오차를 바꾸지 않는다.

## 벤치마크 (`benchmarks/bench_dependent_drift.jl`, 새 파일)

줄 `DEPENDENT_DRIFT <모델> <방법> rtol=<값> reference=<상대 오차> events=<사건 수>` (gear_load 5점)과 `DEPENDENT_DRIFT CD1 <방법> rtol=<값> violation=<상대 어긋남>`.

| 검사 | 판정 (시제품 값) |
|---|---|
| D1 051a 실패 5점이 끝까지 풀린다 (`gear_load_records`, atol 1e-3 rtol) | 기준해 상대 오차 ≤ SL1 BDF 3.162278e-5: 2e-4 (7.40e-5), SL1 NDF 1e-4: 6e-4 (3.00e-4), SL1 NDF 3.162278e-5: 2e-4 (8.01e-5), ST1 BDF 1e-5: 1.5e-4 (5.31e-5), VE2 NDF 1e-4: 4e-4 (1.81e-4). 사건 수 = 7, 7, 7, 17, 2 |
| D2 CD1 출력 어긋남 (테스트 8과 같은 셋) | ≤ 1e-14 |

rtol 값은 속도 CSV의 점과 같게 `10.0^(-4.5)` 등이 아니라 `3.1622776601683795e-5`로 적는다.

기존 벤치마크: 모두 통과해야 한다. 한계는 바꾸지 않는다. 벤치마크가 검사하는 사건 수는 같아야 한다. 검사하지 않는 사건 수가 바뀌면 보고서에 적는다. 시제품 (`jacobian_projection_bench.jl`)에서 바뀐 줄은 BDF·NDF 194줄뿐이고 (종속 상태가 있는 모델: GEARS, GEARS_LOAD, PLANETARY, CLUTCH, SLIDER 등), 바뀐 값의 새/옛 비는 0.874 ~ 1.688, 중앙값 1.00이었다 (`bench_diff.txt`). DOPRI5 줄, 종속 상태가 없는 모델의 줄, 모든 사건 수는 같았다.

보고서에 실행 전 (main)과 뒤의 벤치마크 줄 비교를 적는다: DOPRI5 줄과 종속 상태가 없는 모델의 줄이 같음, 바뀐 줄의 수, 새/옛 비의 범위, 사건 수가 바뀐 줄.

## 속도

`benchmarks/compare/gears_load_work_precision.jl`을 다시 실행해 CSV를 `.codex-depot/052-gears-load-work-precision.csv`에 쓴다. "inconsistent dependent states" 실패가 0이어야 한다 (남는 실패는 rtol 3.162278e-15의 "BDF step size too small"). 교대 측정은 검수 에이전트가 한다 (gears_load, gears, synchronizer).

## 범위 밖

- 검사 문턱 (1e-9 · max(1, scale))을 바꾸지 않는다.
- 모드 재준비 때 상태를 제약 위로 옮기는 투영 (상태 재설정)은 하지 않는다. Jacobian 투영으로 어긋남이 반올림 수준이 되기 때문이다.
- rtol 3.162278e-15의 "BDF step size too small"은 이 작업의 대상이 아니다.
- 051a 문제 0.8 (낮은 효율·큰 동력에서 시작 Newton 실패)은 다른 결함이다.

## 결정 이유

| 결정 | 이유 | 과거 예 |
|---|---|---|
| 상태 투영이 아니라 Jacobian 투영 | 고정점 (BDF 해)을 바꾸지 않고 원인 (Newton 행렬의 C 방향 잡음)을 없앤다. 모드가 없는 CD1의 어긋남도 고친다. 상태 투영은 모드 재준비 때만 돌아 CD1을 고치지 못한다 | 050: 차분 하한 atol → atol/rtol로 잡음을 줄였지만 느슨한 rtol에서 남았다 (051a 문제 0.9) |
| Newton 수정량 투영을 버림 | 고정점이 바뀌어 크게 나빴다 (CD1 BDF rtol 1e-6 오차 0.71) | `notes.md` 3절 |
| 검사 문턱을 그대로 둠 | 문턱을 넓히면 실제 결함도 가린다. 어긋남이 2e-15로 줄면 문턱 1e-9와 충분히 멀다 | 045 문제 2.2 (문턱 대신 원인을 고침) |
| C를 콜백으로 묻고 객체 동일성으로 캐시 | C는 모드마다 바뀐다. 모드 재준비마다 새 `DependentStateReduction`이 생기므로 `===`로 바뀜을 알 수 있다 | 050b 구조 검사 건너뛰기 (지난 검사 결과 재사용) |
