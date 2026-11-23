# 009 — 블록 사이의 대수 루프

먼저 `AGENTS.md`와 `ROADMAP.md`의 "시스템 구조" 절을 읽는다.

## 목표

1. 블록 시스템에서 **대수 루프**를 찾는다 (강결합 성분).
2. 대수 루프를 오류로 멈추지 않고 Newton 반복법(008의 `NewtonSolver`)으로 푼다.
3. 비선형 신호 블록 `Product`를 추가한다.
4. 해석해와 제조해로 검증한다.

## 배경: 대수 루프란

출력이 현재 입력에 직접 의존하는 블록(직접 전달 블록)이 고리 모양으로 연결되면, 각 블록의 출력이 자기 출력에 다시 의존한다.

    y = k (c − y)

이런 고리를 **대수 루프**라고 부른다. 블록을 하나씩 차례로 계산하는 방법으로는 풀 수 없다. 첫 블록을 계산하려면 마지막 블록의 출력이 이미 필요하기 때문이다. 지금 `execution_order`는 이 경우 `ArgumentError("algebraic loop: …")`를 던진다.

이 작업은 Simulink와 같은 방법을 쓴다.
1. 루프를 이루는 블록 묶음을 찾는다.
2. 루프 안쪽 연결의 신호 값을 미지수 `z`로 둔다 (**찢기 변수**, tearing variable).
3. `z`를 넣고 루프 블록을 한 번 계산하면 같은 연결의 새 값 `s(z)`가 나온다. 잔차 `r(z) = z − s(z) = 0`을 Newton 반복법으로 푼다.

블록은 해석적 야코비안을 제공하지 않는다. 그래서 야코비안은 **전진 차분**으로 근사한다.

## 구현할 것

### 1. `NuriCore`: 전진 차분 야코비안 (`finite_difference.jl`)

```julia
finite_difference_jacobian(residual, x, residual_at_x) -> Matrix{Float64}
```

    h_j = sqrt(eps(Float64)) · max(|x_j|, 1)
    J[:, j] = (residual(x + h_j e_j) − residual_at_x) / h_j

- `residual_at_x`는 `residual(x)`의 값이다. 다시 계산하지 않도록 호출자가 넘긴다.
- 입력 `x`를 바꾸지 않는다.
- 간격 `h_j`의 이유를 주석에 쓴다: 간격이 크면 절단 오차 `O(h)`가, 작으면 반올림 오차 `O(eps/h)`가 커진다. 두 오차가 비슷해지는 간격이 약 `sqrt(eps)` 배다.
- export한다.

### 2. `NuriSystem`: 실행 순서와 루프 찾기 (`execution_order.jl`)

`execution_order(system) -> Vector{Int}`를 다음 함수로 바꾼다.

```julia
evaluation_groups(system) -> Vector{Vector{Int}}
```

- **의존 관계:** 블록 `i`가 직접 전달 블록이면, `i`의 각 입력 포트에 연결된 원천 블록에 `i`가 의존한다. 직접 전달이 없는 블록은 아무 블록에도 의존하지 않는다.
- 이 의존 그래프의 **강결합 성분**(strongly connected component)을 Tarjan 알고리즘으로 찾는다.
  - 방문 순서: 블록 번호 `1, 2, …` 순서로 시작한다. 한 블록 안에서는 입력 포트 번호 순서로 원천 블록을 방문한다.
  - Tarjan 알고리즘은 성분을 "원천이 먼저" 순서(위상 순서)로 내보낸다. 이 순서를 그대로 반환한다.
  - 한 성분 안의 블록 순서는 블록 번호의 오름차순이다.
- **기존 순서 보존:** 대수 루프가 없는 시스템에서 반환값은 `[[b₁], [b₂], …]`이고, `b₁, b₂, …`는 기존 `execution_order`의 결과와 같다. 기존 함수는 같은 방문 순서의 깊이 우선 후위 순서였다.
- 다음 경우 그 묶음은 **대수 루프**다.
  - 블록이 2개 이상인 묶음.
  - 블록 1개인 묶음에서 그 블록이 직접 전달 블록이고 자기 출력이 자기 입력에 연결된 경우 (자기 루프).
- 연결되지 않은 입력의 검사와 오류 메시지는 바꾸지 않는다.

### 3. `NuriSystem`: 대수 루프 풀기 (`algebraic_loop.jl`)

**찢기 변수.** 루프 묶음의 블록을 묶음 순서대로, 각 블록 안에서는 입력 포트 번호 순서로 본다. 원천 블록이 같은 묶음에 있는 입력 `(블록, 포트)`가 찢기 변수다. 이 목록의 순서가 `z`의 순서다.

**잔차 `r(z)` 계산.**
1. 루프 블록의 입력을 채운다. 찢기 변수 입력에는 `z`의 값을, 나머지 입력에는 이미 계산한 원천 출력 `y`를 쓴다.
2. 루프 블록마다 출력을 계산한다 (`simulation_output!`).
3. 찢기 변수마다 그 원천 블록의 새 출력값 `s_k(z)`를 읽는다.
4. `r(z) = z − s(z)`를 반환한다.

**풀이.**
- `NuriCore.solve_nonlinear(NewtonSolver(), residual, jacobian, z0)`를 쓴다. 야코비안은 `finite_difference_jacobian`이다.
- 초기값 `z0`는 영벡터다. 매 호출마다 새로 만든다. 이전 해를 저장하지 않는다.
- 수렴한 `z`로 1단계와 2단계를 한 번 더 계산한다. 그래서 루프 블록의 출력 `y`는 최종 `z`와 일치한다.
- **오류 메시지:** 루프 블록 이름을 묶음 순서대로 `", "`로 이어 붙인 문자열을 `names`라고 한다.
  - `ConvergenceError`를 잡으면 `ConvergenceError("algebraic loop $names: $(원래 메시지)")`를 던진다.
  - 특이 야코비안의 `ArgumentError`를 잡으면 `ArgumentError("algebraic loop $names: $(원래 메시지)")`를 던진다.
  - 다른 예외는 그대로 다시 던진다.

### 4. `NuriSystem`: `simulate`의 변경 (`simulate.jl`)

- `evaluate_outputs!`는 `evaluation_groups`의 묶음 순서대로 계산한다. 루프가 아닌 묶음은 지금과 같이 계산한다. 루프 묶음은 위 3절로 푼다.
- 묶음 목록은 `simulate` 시작 때 한 번 만든다.
- **대수 루프가 없는 시스템의 결과는 이 작업 전과 비트 단위로 같다.** 블록 계산 순서와 부동소수점 연산 순서를 바꾸지 않는다.
- 미분 계산(`SystemRHS`)과 연동 해석 순서는 바꾸지 않는다.

### 5. `NuriSystem`: 곱 블록 (`signal_blocks.jl`)

```julia
Product(n_inputs)
```

    y = u_1 · u_2 · … · u_n

- `n_inputs`가 양의 정수가 아니면 `ArgumentError`를 던진다.
- 직접 전달 블록이다. 상태가 없다.
- 케이스 파일: 블록 종류 `"product"`, 키 `inputs` (입력 수).

## 기존 테스트의 변경 (검수 에이전트가 이 명세 커밋에서 이미 바꿨다)

대수 루프가 이제 풀리므로 루프 오류를 기대하던 테스트 2개를 바꿨다. 구현 에이전트는 이 테스트를 다시 바꾸지 않는다.

1. `packages/NuriSystem/test/runtests.jl`의 `sum_loop`/`gain_loop` 시스템 (`y = 2y`): 해 `y = 0`을 확인한다. 이름이 오류 메시지에 들어가는지는 특이 루프(`Gain(1)`과 `Sum([1])`, `y = y`)로 확인한다.
2. `packages/NuriSystem/test/thermal_network.jl`의 열유량 출력 온도 조절 시스템: 루프를 풀고 해석해와 비교한다.

       Q_wall = 2 (T − 300),  Q_heater = 8 (350 − Q_wall)
       1 · dT/dt = 2800 − 18 (T − 300)
       Q_wall(t) = (2800/9) (1 − e^(−18 t))

## 벤치마크 (`benchmarks/bench_system_algebraic_loop.jl`)

- 이 파일 이름은 `bench_system_blocks.jl`보다 이름순으로 앞에 온다. 그래서 새 출력 줄이 기존 줄 사이에 들어간다.
- **새 출력 줄은 모두 `Algebraic loop`로 시작한다.** 검수 에이전트는 이 줄을 뺀 나머지 출력이 작업 전과 문자 단위로 같은지 확인한다.
- 시스템을 만드는 코드는 이름 있는 도우미 함수로 쓴다. 각 벤치마크는 기준값, 수치값, 오차를 출력한다. 정상 상태 벤치마크(1~3)는 `simulate(...; t_end = 1.0, n_steps = 1)`, `RK4()`의 마지막 출력을 쓴다.

### 벤치마크 1 — 선형 루프

- `Constant(3.0)` → `Sum([1, -1])` 입력 1. `Sum` → `Gain(4.0)`. `Gain` → `Sum` 입력 2.
- 해석해: `y = k c/(1 + k) = 2.4` (Gain 출력), `e = c/(1 + k) = 0.6` (Sum 출력).
- 합격: 두 출력의 오차 `< 1e-12`.

### 벤치마크 2 — 비선형 루프

- `Constant(6.0)` → `Sum([1, -1])` 입력 1. `Sum` 출력 → `Product(2)`의 입력 1과 2. `Product` → `Sum` 입력 2.
- 식: `x = 6 − x²`. 초기값 0에서 Newton 반복법은 양의 근 `x = 2`로 간다.
- 합격: `|x − 2| < 1e-12`.

### 벤치마크 3 — 열회로망과 제어기의 루프 (Newton 안의 Newton)

- 열회로망: 절점 `plate`에 `ControlledHeatSource()`. `ThermalRadiation(1.0, 0.8)`: `plate` → `space`. `space`: `FixedTemperature(3.0)`. 출력은 `plate` 온도 (대수 절점이므로 직접 전달).
- 제어기: `Constant(T_set)` → `Sum([1, -1])` 입력 1. 회로망 출력 → `Sum` 입력 2. `Sum` → `Gain(10.0)` → 회로망 입력 1.
- 제조해: 해 `T = 400 K`를 먼저 정한다. `T_set = 400 + εσA(400⁴ − 3⁴)/K`, `K = 10 W/K`. 벤치마크 코드에서 이 식으로 계산한다 (약 516.1293 K).
- 루프의 각 잔차 계산 안에서 회로망이 다시 Newton 반복법으로 판 온도를 푼다.
- 합격: `|T − 400| < 1e-9` K.

### 벤치마크 4 — 상태가 있는 시스템의 루프

- `Integrator(2.0)` 출력 `x` → `Sum([1, -1])` 입력 1. `Sum` 출력 `y` → `Product(3)`의 입력 1, 2, 3. `Product` → `Sum` 입력 2. `Sum` 출력 → `Gain(-1.0)` → `Integrator` 입력.
- 식: `y + y³ = x`, `dx/dt = −y`.
- 해석해: `x = y + y³`을 미분하면 `(1 + 3y²) dy/dt = −y`다. 변수 분리하면

      t(y) = ln(y0/y) + (3/2)(y0² − y²)

- `y0 = 1` (`x0 = 2`), `y_end = 0.5`로 정한다. `t_end = ln 2 + 1.125` (약 1.8181 s). 기준값은 `x(t_end) = 0.625`, `y(t_end) = 0.5`다.
- `n_steps = [5, 10, 20, 40]`.
- 합격: `x`와 `y` 모두 관측 차수가 [3.9, 4.15]. `n_steps = 40`의 오차 `< 1e-8`.
- 시제품 값: `x` 오차 1.345e-5, 7.879e-7, 4.757e-8, 2.921e-9. 관측 차수 4.093, 4.050, 4.026.

## 단위 테스트

1. **`finite_difference_jacobian`**: 선형 함수에서 정확한 야코비안과 상대 차이 `< 1e-7`. 2차 함수에서 상대 차이 `< 1e-6`. 입력 `x`가 바뀌지 않는다.
2. **`evaluation_groups`**
   - 의존 순서와 반대로 추가한 사슬 (`Gain` ← `Gain` ← `Constant`, 추가 순서 3, 2, 1번이 원천 쪽): `[[3], [2], [1]]`.
   - 원천 → 루프 2블록 → 하류 블록: 묶음 순서가 원천, 루프, 하류다. 루프 묶음 안의 블록은 번호 오름차순이다.
   - 자기 루프 블록은 루프로 판정된다. 직접 전달이 없는 블록(`Integrator`)이 고리 안에 있으면 루프가 아니다.
3. **루프 풀이**
   - `y = 2y` 루프의 출력은 0이다 (기존 테스트를 바꾼 것).
   - 특이 루프 `y = y`: `ArgumentError`. 메시지에 `algebraic loop`와 두 블록 이름이 있다.
   - 수렴 실패: 테스트 파일 안에 출력이 `u < 0`이면 `1`, 아니면 `−1`인 블록을 정의하고 자기 입력에 연결한다. 선 탐색이 실패하여 `ConvergenceError`가 난다. 메시지에 `algebraic loop`와 블록 이름이 있다.
   - 같은 루프 시스템을 두 번 시뮬레이션한 결과가 `==`로 같다.
4. **`Product`**: 출력값, 직접 전달, 상태 0, 생성자 오류 조건 각각, 케이스 키 `inputs`의 빠진 키 오류.
5. **케이스 파일**: `examples/system/algebraic_loop.toml` (벤치마크 2의 시스템, 블록 이름 `c`, `x`, `square`, `t_end = 1.0`, `n_steps = 1`, `method = "rk4"`)을 `run_case`로 실행한 결과가 같은 시스템을 Julia API로 만든 결과와 `==`로 같다.
6. 루트 `test/runtests.jl`: CLI로 `examples/system/algebraic_loop.toml`을 실행하면 종료 코드 0이고 출력에 `x:1 = `이 있다.

## 허용 의존성

새 의존성 없음. 패키지 코드에서 `LinearAlgebra`를 쓰지 않는다.

## 합격 기준

1. 전체 테스트가 통과한다. 기존 `@test`를 삭제하거나 약하게 만들지 않는다 (위 "기존 테스트의 변경"은 검수 에이전트가 이미 했다).
2. `benchmarks/run.jl`이 통과한다. 출력에서 `Test Summary`와 그 다음 줄, `Algebraic loop`로 시작하는 줄을 뺀 나머지가 이 작업 전과 문자 단위로 같다.
3. `examples/`의 기존 케이스 파일 7개의 CLI 출력이 이 작업 전과 문자 단위로 같다.
4. 벤치마크 1~4와 단위 테스트 1~6을 만족한다.
5. `test/cleanup.jl`의 규칙 검사를 새 파일도 통과한다. 새 코드는 `AGENTS.md`의 코드 규칙을 모두 따른다.
6. `docs/reports/009-algebraic-loops.md`가 있다. 보고서는 벤치마크 1~4의 숫자와 관측 차수를 포함한다.

## 범위 밖

- 찢기 변수를 최소로 고르는 방법. 이 작업은 루프 안쪽 연결을 모두 찢기 변수로 쓴다.
- 이전 시각의 해를 초기값으로 쓰는 방법 (warm start).
- 블록이 제공하는 해석적 야코비안.
- 연동 해석 블록은 직접 전달이 없으므로 루프에 들어가지 않는다. 바꿀 것이 없다.
