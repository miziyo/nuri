# 013 — 블록 시스템 경로의 속도 (배열 재사용, 야코비안 구조 자동 추출)

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/tasks/011-large-sparse.md`(야코비안 구조, 띠 LU, 열 묶음), `docs/problems/013-block-speed.md`(준비 중 겪은 문제)를 읽는다. 이 명세는 `NuriSystem`의 `simulate` 경로를 고친다. 적분기(`NuriODE`)와 `NuriCore`는 바꾸지 않는다.

## 목표

1. `simulate(system, BDF(...))`와 CLI(`run_case`)가 **블록 연결과 열회로망 인접 관계에서 야코비안 구조를 자동으로 구해** 011의 `jacobian_pattern` 경로(RCM, 띠 LU, 열 묶음)를 쓴다.
2. 우변 평가에서 배열을 새로 만들지 않는다. 열회로망만 있는 시스템은 우변 호출 한 번의 할당이 0 byte다.
3. 열회로망 블록은 희소 컨덕턴스를 쓰고, 선형 회로망의 대수 절점 행렬을 한 번만 분해한다.
4. 열회로망 조립(`add_component!`)이 부품 수에 대해 선형 시간이다 (10,000 절점 격자를 케이스 파일로 만들 수 있다).
5. Simulink/Simscape(`daessc`, `ode15s`)와 같은 허용 오차의 정확도, 같은 정확도의 속도를 비교한다. 지금의 main과도 속도를 비교한다.

이 작업의 의도는 2026-11-24 사용자 인터뷰와 결정으로 정했다.
- 블록 경로(`simulate`와 CLI)가 빨라야 한다. 코드는 배우기 쉽게 읽혀야 한다.
- 비교 모델 세 가지: 균일 2D 열 격자(100~10,000 절점, 케이스 파일은 스크립트로 만든다), Modelica TwoMasses(정확도만), 건물(방 10~100개, 방마다 비례 제어기).
- 정확도: 같은 허용 오차에서 전체 점의 평균 scd 차이 −0.1 이상, 최악 −2.0 이상. 속도: 같은 정확도의 시간 비 최댓값이 모든 격자·건물 크기에서 1.0 미만. 시간은 예비 실행 뒤의 실행 시간이다. 첫 실행 시간은 보고만 한다.
- main 대비 기준, 할당 기준, 첫 실행 보고 방식은 사용자가 "권장대로 진행"으로 정했다 (아래 합격 기준 5·6).
- 이벤트 처리와 출판 제어 예제(House Heating) 비교는 014다.

## 배경: 지금 경로의 비용

검수 에이전트가 main 코드에서 확인한 비용이다.

| 위치 | 지금 하는 일 | 비용 |
|---|---|---|
| `SystemRHS(state, t)` | 호출마다 `zeros(N)`, 입력마다 연결 사전 조회 | 할당, 사전 조회 |
| `simulation_integrator` (BDF) | `jacobian_pattern` 없음 | 차분 야코비안에 `f` N번, 밀집 LU O(N³) |
| `ThermalNetworkBlock` | 밀집 `Matrix` 컨덕턴스 6개, 호출마다 `copy`, 행렬-벡터 곱이 새 배열 | 메모리 O(N²), 곱 O(N²), 할당 |
| 대수 절점 | 호출마다 `solve_dense(G_aa, b)` (분해 포함) | O(n_a³) |
| `add_component!` | 부품·절점 이름을 `findfirst`로 찾음 | 부품마다 O(N), 조립 O(N²) |

검수 시제품(이 명세의 설계)의 결과 (AMD Ryzen 5 7600, 허용 오차 1e-6):

| 모델 | main | 시제품 | Simulink 실행 시간 |
|---|---|---|---|
| 격자 900 절점 | 0.158 s | 0.0046 s | 0.38~0.49 s |
| 격자 2,500 절점 | (측정 안 함) | 0.016 s | 12~15 s |
| 격자 10,000 절점 | (측정 안 함) | 0.17 s | 메모리 부족 |
| 건물 100방 | 0.0045 s | 0.0017 s | 약 0.07 s |

## 구현할 것

### 1. 블록의 의존 구조 (`block_dependencies.jl`, 새 파일)

```julia
derivative_dependencies(block) -> (state_rows, input_rows)
output_dependencies(block) -> (state_rows, input_rows)
```

- 반환값은 행마다 0이 아닐 수 있는 열 번호의 목록이다 (`Vector{Vector{Int}}`).
  - `derivative_dependencies`: 행 r = 상태 r. `state_rows[r]`는 ∂(dx_r/dt)/∂x에서, `input_rows[r]`는 ∂(dx_r/dt)/∂u에서 0이 아닐 수 있는 열(상태 번호, 입력 포트 번호)이다.
  - `output_dependencies`: 행 p = 출력 포트 p. ∂y_p/∂x와 ∂y_p/∂u의 구조다.
- **약속:** 목록은 실제 0이 아닌 위치를 모두 포함해야 한다 (더 많아도 된다). 빠뜨리면 차분 야코비안이 틀린다.
- 기본값 (`Block`): `derivative_dependencies`는 모든 상태와 모든 입력. `output_dependencies`는 모든 상태, 그리고 `has_direct_feedthrough(block)`이면 모든 입력, 아니면 입력 없음.
- `Integrator`: 상태 의존 없음, 입력 1에 의존 (`dx/dt = u`).
- 상태가 없는 신호 블록(`Constant`, `Step`, `Gain`, `Sum`, `Product`)은 기본값으로 충분하다.
- 두 함수를 export하고 docstring에 약속과 예를 쓴다. 사용자 정의 블록이 이 메서드로 구조를 줄일 수 있다고 쓴다.
- `NuriSystem.jl`에서 `signal_blocks.jl` 다음에 include한다.

### 2. 시뮬레이션별 작업 공간 (`block_dependencies.jl` 또는 `block_interface.jl`)

```julia
simulation_workspace(block) -> 작업 공간 또는 nothing
derivatives!(dx, block, x, u, t, workspace)
outputs!(y, block, x, u, t, workspace)
```

- `simulate`가 시뮬레이션마다 블록별로 한 번 `simulation_workspace(block)`를 부르고, 우변 평가에서 6인자 함수에 넘긴다.
- 기본값: `simulation_workspace(::Block) = nothing`. 작업 공간이 `nothing`이면 6인자 함수는 기존 5인자 함수를 부른다. 그래서 기존 블록과 사용자 정의 블록은 바꾸지 않아도 된다.
- 작업 공간은 시뮬레이션마다 새로 만든다. 블록 객체는 바꾸지 않는다 (같은 블록을 두 시뮬레이션에서 써도 결과가 같다).
- 5인자 `derivatives!`, `outputs!`는 공개 API로 그대로 둔다. `ThermalNetworkBlock`의 5인자 함수는 새 작업 공간을 만들어 6인자 함수를 부른다.
- `simulation_workspace`를 export하고 docstring을 쓴다.
- 연동 해석의 `simulation_output!`와 대수 루프(`algebraic_loop.jl`)도 작업 공간을 받아 넘긴다.

### 3. 열회로망 조립 (`thermal_network.jl`)

- `ThermalNetwork`에 사전 색인을 더한다: 절점 이름 → 번호, 부품 이름 → 번호, 절점 번호 → 그 절점의 열용량 또는 온도원 부품 번호.
- `add_component!`, `add_temperature_output!`, `add_heat_flow_output!`, `thermal_connection_index`가 `findfirst`와 전체 순회 대신 이 사전을 쓴다. 부품 하나 추가는 O(1)이다 (사전 연산 기준).
- **바뀌면 안 되는 것:** 절점과 부품의 번호 순서, 모든 오류의 종류와 메시지, 오류가 나면 회로망을 바꾸지 않는 성질 (기존 테스트가 확인한다).
- 열용량·온도원 중복 검사는 별도 함수(예: `check_anchor`)로 뺀다.

### 4. 열회로망 블록 (`thermal_network_block.jl`)

**조립.**
- 조립 저장소는 밀집 행렬 대신 삼중항 `(행, 열, 값)`을 쌓는다. 끝에 `SparseArrays.sparse`가 같은 위치의 값을 더한다. 열저항 하나는 삼중항 4개다: `(a,a,+G)`, `(b,b,+G)`, `(a,b,−G)`, `(b,a,−G)`.
- 블록의 컨덕턴스 6개(`G_ss`, `G_sa`, `G_sf`, `G_aa`, `G_as`, `G_af`)를 `SparseMatrixCSC{Float64, Int}`로 저장한다.
- 선형 회로망(복사 부품 없음)이고 대수 절점이 있으면 생성자에서 `G_aa`를 한 번 분해해 저장한다 (`NuriCore.lu_factorize(Matrix(G_aa))`). 주석에 이유를 쓴다: G_aa는 시간에 따라 변하지 않는다. 복사가 있으면 지금처럼 Newton으로 푼다 (`thermal_nonlinear.jl`의 밀집 야코비안은 `Matrix(G_aa)`에서 시작한다).
- 절점 → 상태 번호 표(`state_index`, 상태가 아니면 0)와 인접 목록(`adjacency`, 열저항과 복사 부품의 양 끝)을 블록에 저장한다. `output_has_direct_feedthrough`의 `∉ state_nodes` 검색을 이 표로 바꾼다.

**희소 행렬-벡터 곱.** `LinearAlgebra`를 쓰지 않는다. CSC 열 순회로 직접 쓴다.

```julia
subtract_product!(result, matrix::SparseMatrixCSC, vector)   # result .-= matrix * vector, 할당 없음
```

- 열 `j`마다 `nzrange(matrix, j)`의 `(row, value)`에 대해 `result[row] -= value * vector[j]`. 주석에 CSC 저장 방식(열마다 행 번호와 값)을 설명한다.

**작업 공간.** `ThermalWorkspace`에 절점 온도, 절점 열량, 고정 절점 온도, 대수 우변, 대수 온도, 상태 절점의 순열량 배열을 둔다. `simulation_workspace(block::ThermalNetworkBlock)`가 만든다.

**값 계산.** `thermal_values!(workspace, block, x, u)`가 작업 공간 배열에 덮어쓴다.
1. 절점 온도 ← 고정 온도, 절점 열량 ← 고정 열원. 상태 절점 온도 ← x. 입력 포트: 온도 입력이면 그 절점 온도, 열량 입력이면 그 절점 열량에 더한다.
2. 대수 절점이 있으면: `b_a = q_a − G_as T_s − G_af T_f`. 선형이면 저장한 분해로 `NuriCore.lu_solve!`. 비선형이면 지금의 Newton 풀이.
3. `derivatives!`: `ΣQ_s = q_s − G_ss T_s − G_sa T_a − G_sf T_f − ΣQ_s,nonlinear`, `dT_s/dt = ΣQ_s / C_s`.
- 선형 회로망에서 2·3단계는 배열을 새로 만들지 않는다. 비선형(복사)은 지금처럼 할당해도 된다.

**의존 구조.** 절점 온도가 어떤 상태와 입력에 의존하는지 먼저 구한다.
- 상태 절점: 자기 상태.
- 고정 절점: 온도 입력 포트가 있으면 그 포트, 없으면 없음.
- 대수 절점: 대수 절점끼리 인접 관계로 이어진 연결 성분마다, 성분 안 모든 절점의 열량 입력 포트, 그리고 성분 안 절점의 모든 이웃의 상태와 온도 입력 포트. (성분 안의 대수 온도는 연립방정식의 해이므로 성분 전체를 하나로 본다.)

그다음:
- `derivative_dependencies`: 상태 절점 s의 행 = s의 의존 ∪ s의 열량 입력 포트 ∪ s의 모든 이웃 절점의 의존.
- `output_dependencies`: 온도 출력 = 그 절점의 의존. 열유량 출력 = 두 끝 절점의 의존의 합집합.
- 각 행의 목록은 정렬하고 중복을 없앤다.

**바뀌면 안 되는 것:** 공개 함수의 동작, docstring(식과 단위), 오류 메시지. 기존 docstring을 지우지 않는다. 바뀐 내부 구조는 docstring과 주석에 반영한다.

### 5. 우변 평가 (`simulate.jl`)

- **입력 원천 표:** 시뮬레이션 시작 때 한 번 `input_sources[i][port] = (원천 블록, 원천 포트)`를 만든다. 우변 평가에서는 이 표로 입력을 모은다 (`system.connections` 사전 조회를 하지 않는다).
- **제자리 우변:** `SystemRHS`를 `(context)(dx, state, t)`로 호출할 수 있게 한다. `dx`에 덮어쓰고 배열을 새로 만들지 않는다. 고정 단계 방법(`Euler`, `Heun`, `RK4`)이 쓰는 `(context)(state, t)`는 `dx = zeros(...)`를 만들어 제자리 우변을 부른다 (고정 단계 경로는 이 작업에서 최적화하지 않는다).
- **필요한 출력만:** 우변 평가에서는 다른 블록의 입력에 연결된 출력을 가진 묶음만 계산한다 (`rhs_groups`). 대수 루프 묶음은 블록 하나라도 소비자가 있으면 포함한다. 기록 시각에는 지금처럼 모든 묶음을 계산한다.
- 상태가 없는 블록(구간이 빈 블록)은 미분 계산을 건너뛴다.
- 주석으로 설명할 것: 왜 필요한 출력만 계산해도 미분이 같은가 (미분은 입력만 읽고, 입력은 연결된 출력만 읽는다).

### 6. 시스템 야코비안 구조 (`simulate.jl` 또는 새 파일 `system_jacobian_pattern.jl`)

```julia
system_jacobian_pattern(system, groups, ranges, input_sources) -> SparseMatrixCSC
```

1. 각 블록의 각 출력 포트가 의존하는 **전체 상태 번호 집합**을 실행 순서(`groups`)대로 구한다.
   - 루프가 아닌 블록 i, 포트 p: `output_dependencies`의 상태 열을 전체 번호(`ranges[i]`)로 바꾸고, 입력 열마다 그 입력의 원천 출력의 집합을 더한다. 원천은 실행 순서상 앞에 있으므로 이미 구했다.
   - 대수 루프 묶음: 보수적으로, 루프의 모든 출력이 루프 블록의 모든 상태와 루프 밖에서 들어오는 모든 입력의 원천 집합에 의존한다고 본다.
2. 상태 블록 i의 지역 행 r(전체 행 `ranges[i][r]`)에: `derivative_dependencies`의 상태 열(전체 번호로)과, 입력 열마다 그 원천 출력의 집합을 넣는다.
3. 크기 N×N(N = 전체 상태 수)의 `SparseMatrixCSC`로 만든다. 값은 1.0이다 (구조만 쓴다).

- `simulation_integrator(method::Union{BDF, NDF}, ...)`가 이 구조를 `NuriODE.ODEProblem(rhs, x, t_span; jacobian_pattern = pattern)`에 넘기고, 제자리 우변을 그대로 넘긴다 (`copyto!` 감싸기를 없앤다).
- 구조 계산은 시뮬레이션마다 한 번이다. 작은 모델에서 이 시간이 풀이 시간을 넘지 않게 행 목록으로 계산한다 (희소 행렬 곱으로 계산하면 작은 모델에서 느렸다; `docs/problems/013-block-speed.md` 2.2).
- docstring에 전파 규칙과 루프의 보수적 처리를 쓴다.

### 7. CLI

- 새 케이스 키는 없다. `run_case`는 `simulate`를 쓰므로 자동으로 같은 경로를 쓴다.
- 열 격자 케이스 파일을 만드는 스크립트 `examples/system/make_heat_grid_case.jl`를 둔다: `julia --project=. examples/system/make_heat_grid_case.jl <n> <output.toml>`. 모델은 `benchmarks/system_speed_models.jl`의 `heat_grid_network(n)`과 같다 (절점 이름, 부품 이름, 값, 순서, 모든 절점 온도 출력). `method = "bdf"`, `t_end = 0.1`, `n_steps = 1`, 허용 오차 1e-6. 이 스크립트는 `.jl`이므로 `test/cleanup.jl` 규칙을 따른다.

## 벤치마크

### 공통 모델: `benchmarks/system_speed_models.jl` (검수 에이전트가 만들었다)

- 열 격자, 건물, TwoMasses 모델과 정확한 해, scd 함수, 허용 오차 목록(1e-3 … 1e-8)이 있다. Simscape 모델(`benchmarks/matlab/simscape_*.m`)과 같은 값이다.
- 이 파일을 바꾸지 않는다. 고쳐야 할 곳을 찾으면 보고서의 "질문"에 쓴다.

### `benchmarks/bench_system_speed.jl` (새 파일)

출력 줄은 모두 `System speed`로 시작한다. 기본 `BDF`(가변 차수)를 쓰고 `n_steps = 1`이다.

**벤치마크 1 — Simulink 대비 같은 허용 오차의 정확도.**
- 모델: TwoMasses, 건물 10·20·50·100, 격자 100·400·900·2,500 절점. 허용 오차 1e-3 … 1e-8 (`atol = rtol`, `simulate`의 `BDF`).
- 각 점의 차이 = `scd(Nuri) − max(scd(daessc), scd(ode15s))` (`benchmarks/data/simscape_013.csv`의 같은 모델·크기·허용 오차).
- 합격: 전체 54점의 평균 `−0.1` 이상, 최악 `−2.0` 이상. 시제품: 평균 +0.276, 최악 −1.475 (TwoMasses 1e-3).
- 모델별 평균과 최악도 출력한다 (합격 판정은 전체 점으로 한다; 시제품의 모델별 평균은 TwoMasses −0.02, 격자 2,500 −0.117이다).

**벤치마크 2 — 야코비안 구조.**
- 건물 10: 구조의 0이 아닌 원소 28개 (삼중 대각). 격자 5×5: 105개 (5점 구조). `==`로 같다.
- 포함 검사: 아래 시스템에서, 상태를 무작위로 흔든 세 점(고정 시드)의 차분 야코비안 `(f(x + h e_j) − f(x))/h`의 0이 아닌 원소(절댓값이 `1e-8 · max|f| / max(1, |x_j|)`보다 큰 원소)가 모두 구조 안에 있다. 빠진 원소 0개.
  - `examples/system/*.toml`의 모든 블록 시스템 케이스 (`make_heat_grid_case.jl`은 케이스가 아니다).
  - 대수 절점 성분, 제어 온도원, 제어 열원, 복사, 열유량 출력 되먹임이 함께 있는 회로와 신호 블록(적분기, 게인)으로 만든 대수 루프 시스템 (검수 시제품의 시험 회로: 열용량 3개, 대수 절점 2개, 열저항 5개, 복사 1개, 제어 온도원과 고정 온도, 제어 열원; 온도 출력 → 게인 → 적분기 → 제어 온도원, 열유량 출력 → 게인 → 제어 열원).
  - 건물 10, 격자 5×5.

**벤치마크 3 — 우변 할당량.** 제자리 우변을 두 번 부른 뒤 세 번째 호출의 `@allocated` [byte]. 측정은 함수 안에서 한다 (전역 범위의 `@allocated`는 전역 변수 때문에 할당을 더 센다).
- 격자 2,500 절점, TwoMasses: `0`.
- 건물 10·100: `128 × 블록 수` 이하 (블록 31개, 301개). 시제품: 건물 10에서 2,784 byte, 건물 100에서 27,264 byte (블록당 약 90 byte; 원인은 `docs/problems/013-block-speed.md` 2.4).

### `benchmarks/compare/system_work_precision.jl` (검수 에이전트가 만들었다, 실행기에 넣지 않는다)

```
julia --project=. benchmarks/compare/system_work_precision.jl task013 benchmarks/data/nuri_system_013.csv 10000 benchmarks/data/nuri_system_main.csv
```

- 모든 모델(격자는 10,000 절점까지)을 6개 허용 오차로 재고 CSV를 쓴다. 시간은 첫 실행 뒤 10번 재고 양 끝을 버린 8개의 중앙값이다. 한 번의 풀이가 20 ms보다 짧으면 같은 풀이를 여러 번 묶어 한 번의 측정으로 삼고 횟수로 나눈다 (수십 µs 풀이의 잡음을 줄인다; `docs/problems/013-block-speed.md` 2.7).
- 세 표를 출력한다: 같은 허용 오차의 정확도, Simulink 대비 같은 정확도의 시간 비(Simulink 두 풀이기의 Pareto 전선, 순수 실행 시간), 기준 측정(`nuri_system_main.csv`, main 코드, 격자 900까지) 대비 같은 허용 오차의 시간 비.
- 이 스크립트를 실행하고 출력 전체를 보고서에 붙인다. 고치지 않는다.

### 첫 실행 시간 (보고만)

새 프로세스에서 다음 두 명령의 시간을 보고서에 쓴다 (PowerShell `Measure-Command` 또는 같은 방법).

```
julia --project=. bin/nuri.jl run <make_heat_grid_case.jl로 만든 50×50 케이스>
julia --project=. -e "using NuriSystem, NuriODE; include(\"benchmarks/system_speed_models.jl\"); s = building_system(100); @time simulate(s, BDF(relative_tolerance=1e-6, absolute_tolerance=1e-6); t_end=600.0, n_steps=1); @time simulate(s, BDF(relative_tolerance=1e-6, absolute_tolerance=1e-6); t_end=600.0, n_steps=1)"
```

## 단위 테스트 (`packages/NuriSystem/test/`)

- `NuriSystem` 테스트는 표준 라이브러리 `Test`만 쓴다 (단독 `Pkg.test()`의 테스트 의존성이 `Test`뿐이다). `benchmarks/system_speed_models.jl`을 include하지 않는다. 건물·격자 모델은 테스트 안에서 작은 크기로 직접 만든다. 무작위 대신 정해진 흔들기(예: `x_j + 0.37 j`)를 쓴다.

1. **의존 구조 기본값과 적분기:** `Gain`(직접 전달), `Integrator`, 상태 2개·입력 1개인 사용자 정의 블록(메서드 없음)의 두 함수 반환값.
2. **열회로망 의존 구조:** 대수 절점 2개가 이어진 회로(상태 절점 3개, 고정 절점, 제어 온도원, 대수 절점의 제어 열원)에서 `derivative_dependencies`와 `output_dependencies`가 손으로 구한 목록과 `==`.
3. **시스템 구조:** 벤치마크 2의 건물 10과 격자 5×5의 0이 아닌 원소 개수와 위치. 대수 루프가 있는 시스템에서 구조가 차분 야코비안의 0이 아닌 원소를 모두 포함한다.
4. **구조 경로와 밀집 경로의 동등성:** `examples/system/*.toml` 케이스 중 상태가 있고 연동 해석 블록이 없는 블록 시스템, 건물 10, 격자 10×10, 벤치마크 2의 혼합 대수 루프 시스템(t_end = 50 s)에서, 같은 `SystemRHS`와 초기 상태로 만든 `NuriODE.ODEProblem`을 `jacobian_pattern` 있이/없이 `solve_ode(problem, BDF(relative_tolerance = 1e-8, absolute_tolerance = 1e-8))`로 풀면 끝 값의 상대 차이가 `< 1e-8`이다. (`SystemRHS`와 초기 상태를 만드는 내부 도우미를 `simulate`와 테스트가 함께 쓴다. 두 경로의 LU는 반올림 순서가 달라 걸음 수까지 같다고 요구하지 않는다.)
5. **작업 공간 독립성:** 같은 `ThermalNetworkBlock`을 가진 시스템을 두 번 `simulate`하면 결과가 `==`. 5인자 `derivatives!`, `outputs!`가 6인자 함수와 같은 값을 준다.
6. **할당:** 격자 10×10 시스템의 제자리 우변 두 번째 호출이 0 byte.
7. **조립 시간:** 50×50 격자 회로망(`add_component!` 약 7,500번)의 조립이 선형 시간이다: 100×100 조립 시간 ÷ 50×50 조립 시간 `< 8` (이상적으로 4, O(N²)이면 16). 각 시간은 3번 잰 최솟값이다.
8. **오류 메시지:** 기존 `thermal_network.jl` 테스트의 오류 경로가 그대로 통과한다 (중복 부품, 같은 절점, 열용량 두 개, 온도원 두 개, 열용량과 온도원, 없는 절점·부품). 오류 뒤 회로망의 절점·부품 수가 그대로다.
9. **CLI:** `make_heat_grid_case.jl`로 만든 6×6 케이스를 `run_case`로 실행한 결과가, 같은 회로망을 테스트 안에서 Julia API로 만들어 같은 BDF 설정으로 `simulate`한 결과와 `==`. (스크립트는 테스트에서 `run(`$(Base.julia_cmd()) --startup-file=no --project=... make_heat_grid_case.jl 6 path`)`로 실행한다.)
10. 루트 `test/runtests.jl`: CLI로 위 6×6 케이스를 실행하면 종료 코드 0이다.

## 검수 에이전트가 이 명세 커밋에서 이미 한 일

- `packages/NuriSystem/Project.toml`의 `[deps]`에 표준 라이브러리 `SparseArrays`를 추가하고 `Pkg.resolve()`를 실행했다.
- `benchmarks/system_speed_models.jl`, `benchmarks/compare/system_work_precision.jl` (위 설명).
- `benchmarks/data/nuri_system_main.csv`: main 코드(커밋 8bbe9f7)로 잰 기준 측정 (격자 900 절점까지).
- `benchmarks/matlab/simscape_heat_grid.m`, `simscape_building.m`, `simscape_two_masses.m`, `simscape_reference.m`과 `benchmarks/data/simscape_013.csv` (MATLAB R2026a, Simscape, 2026-11-24).
- `docs/problems/013-block-speed.md` (준비 중 겪은 문제), `docs/benchmarks.md`, `ROADMAP.md`(013 행, 014 행), `AGENTS.md`(보고서에 "겪은 문제" 항목 추가).

## 허용 의존성

새 외부 의존성 없음. 표준 라이브러리 `SparseArrays`를 `NuriSystem`에서 쓴다. `NuriSystem` 패키지 코드에서 `LinearAlgebra`를 쓰지 않는다 (희소 곱은 4절처럼 직접 쓴다). 테스트에서는 써도 된다.

## 합격 기준

1. 패키지마다 단독 `Pkg.test()`와 루트 `Pkg.test()`가 통과한다 (검수 에이전트가 실행한다; 구현 에이전트는 샌드박스 방법으로 전체 테스트를 실행한다). 기존 `@test`를 삭제하거나 약하게 만들지 않는다. 테스트가 새 표준 라이브러리를 쓰면 보고서에 적는다.
2. `benchmarks/run.jl`이 통과한다. 출력에서 `Test Summary`와 그 다음 줄, `System speed`로 시작하는 줄을 뺀 나머지가 이 작업 전과 문자 단위로 같다. **예외:** 희소 곱은 합의 순서가 달라 반올림이 다를 수 있다. 시제품에서는 `Rod monolithic RK4`, `Radiating body`, `Radiating surface` 세 줄의 마지막 자릿수만 달랐다. 이 세 줄은 수치마다 다음을 만족하면 같다고 본다: 온도·시간은 이전 값과 상대 차이 `1e-12` 이하, 오차 [K]는 절대 차이 `1e-11` 이하, 관측 차수(`orders:`)는 절대 차이 `1e-5` 이하 (시제품의 최대 차이 5.4e-7; 오차가 반올림 크기에 가까워 차수가 흔들린다). 보고서에 다른 줄 목록과 최대 차이를 쓴다.
3. `examples/`의 기존 케이스 파일 10개의 CLI 출력이 이 작업 전과 문자 단위로 같다 (시제품에서 모두 같았다).
4. 벤치마크 1~3과 단위 테스트 1~10을 만족한다.
5. **속도** (검수 에이전트가 같은 컴퓨터에서 main과 이 작업을 연달아 다시 재고 판정한다; `system_work_precision.jl`의 표. 구현 에이전트는 커밋된 `nuri_system_main.csv`와 비교한 숫자를 보고하고, 잡음 때문에 기준을 넘는 작은 모델이 있으면 숫자만 보고한다):
   - Simulink 대비 같은 정확도의 시간 비 최댓값이 모든 건물·격자 크기에서 `1.0` 미만 (Simulink 값이 있는 크기).
   - main 대비 같은 허용 오차의 시간 비: 격자 900 절점의 최댓값 `≤ 0.1` (시제품 약 0.04), 모든 모델과 크기의 최댓값 `≤ 1.0`.
   - **주의 (건물 10방):** 검수 시제품은 main과 연달아 세 번 잰 결과 건물 10방에서 최댓값 1.01~1.09였다 (허용 오차 1e-3, 풀이 약 0.2 ms). 나머지는 모두 0.97 이하였다. 원인은 시뮬레이션마다 한 번 하는 준비 비용이다: 시스템 야코비안 구조 계산이 약 24 µs다 (그중 블록 의존 구조는 약 4 µs, 나머지는 출력 집합 전파의 임시 배열과 희소 행렬 조립). 구조 계산의 임시 배열을 줄여 이 기준을 맞춘다. 방법의 예: 블록 출력 포트의 집합을 한 번만 만들고 소비자가 같은 배열을 읽기만 한다, 행마다 정렬·중복 제거 대신 표시 배열(마지막으로 넣은 행 번호)로 중복을 막는다. 읽기 쉬움을 해치지 않는 방법만 쓴다. 맞추지 못하면 숫자를 보고하고 멈춘다.
6. **할당**은 벤치마크 3과 단위 테스트 6이다.
7. `test/cleanup.jl`의 규칙 검사를 새 파일도 통과한다. 새 코드는 `AGENTS.md`의 코드 규칙을 모두 따른다. 속도를 위해 읽기 쉬움을 해치지 않는다: 반복문은 한 줄에 한 문장, 수식 단계마다 짧은 주석.
8. `docs/reports/013-block-speed.md`가 있다. 보고서는 벤치마크 1~3의 숫자, `system_work_precision.jl`의 출력 전체, 첫 실행 시간, 합격 기준 2의 다른 줄 목록, "겪은 문제"를 포함한다.

## 범위 밖

- 이벤트(영점 교차) 처리, 켜짐/꺼짐 제어기, House Heating 비교 (014).
- 고정 단계 방법(`Euler`, `Heun`, `RK4`)의 할당 제거.
- 블록 목록을 타입별 튜플로 바꿔 동적 디스패치를 없애는 일 (사용자 결정: 할당은 블록 수 비례 상한으로 받아들인다).
- 사전 컴파일(PrecompileTools 등)과 첫 실행 시간 단축.
- 비선형(복사) 회로망의 할당 제거, 대수 절점 행렬의 희소 LU.
- OpenModelica 비교, DAE, 일반 희소 LU, GUI.
