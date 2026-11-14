# 008 — 비선형 열 부품 (복사)과 Newton 반복법

먼저 `AGENTS.md`와 `ROADMAP.md`의 "시스템 구조" 절을 읽는다.

## 목표

1. `NuriCore`에 **Newton 반복법** 솔버를 추가한다. 선 탐색(line search)으로 먼 초기값에서도 수렴하게 한다.
2. 열회로망에 **비선형 부품** `ThermalRadiation`(복사 열교환)을 추가한다.
3. 비선형 부품이 있으면 대수 절점의 열수지를 Newton 반복법으로 푼다.
4. 복사 평형과 복사 냉각의 해석해로 검증한다.

## 범위

- 이 작업은 열회로망 안의 비선형 방정식만 다룬다.
- 블록 사이의 대수 루프는 다음 작업 009에서 다룬다. 이 작업에서 `execution_order`의 대수 루프 오류는 바꾸지 않는다.

## 배경: 왜 Newton 반복법이 필요한가

006의 열회로망은 선형이다. 대수 절점의 온도는 연립 일차방정식 `G_aa T_a = b`를 한 번 풀어서 구한다.

복사 열유량은 온도의 4제곱에 비례한다. 그래서 대수 절점의 열수지가 비선형 방정식 `r(T_a) = 0`이 된다. 이 식은 한 번에 풀 수 없다. Newton 반복법은 현재 추정값에서 식을 선형화하고, 그 일차방정식을 풀어 추정값을 고친다.

    J(T_k) ΔT = -r(T_k)
    T_{k+1} = T_k + λ ΔT

- `J = ∂r/∂T`는 야코비안 행렬이다.
- `λ`는 선 탐색이 정하는 단계 비율이다 (0 < λ ≤ 1).

해 근처에서 Newton 반복법은 **2차 수렴**한다. 오차가 반복마다 대략 제곱으로 줄어든다. 초기값이 멀면 완전한 단계(λ = 1)가 오히려 잔차를 키울 수 있다. 선 탐색은 잔차가 충분히 줄어들 때까지 λ를 절반으로 줄인다.

## 구현할 것

### 1. `NuriCore`: Newton 반복법 (`nonlinear_solve.jl`)

```julia
abstract type NonlinearSolver end

struct NewtonSolver <: NonlinearSolver
    absolute_tolerance::Float64    # 단계 크기의 절대 허용값 (x의 단위)
    relative_tolerance::Float64    # 단계 크기의 상대 허용값 [무차원]
    max_iterations::Int
    max_halvings::Int              # 한 반복에서 λ를 절반으로 줄이는 최대 횟수
end

NewtonSolver(; absolute_tolerance = 1e-10, relative_tolerance = 1e-12,
               max_iterations = 50, max_halvings = 40)

struct NonlinearSolution
    x::Vector{Float64}
    iterations::Int
end

struct ConvergenceError <: Exception
    msg::String
end

solve_nonlinear(solver::NewtonSolver, residual, jacobian, x0; admissible = x -> true)
    -> NonlinearSolution
```

- `residual(x)`는 잔차 벡터를, `jacobian(x)`는 `∂residual/∂x` 행렬을 반환한다.
- `admissible(x)`는 물리적으로 허용되는 `x`이면 `true`를 반환한다. 예: 온도 [K]는 양수다.
- 일차방정식은 `solve_dense`로 푼다. `LinearAlgebra`를 쓰지 않는다. 2-노름은 `sqrt(sum(abs2, r))`로 계산한다.
- 입력 `x0`를 바꾸지 않는다.

**알고리즘 (이 순서와 기준을 그대로 구현한다).** `x = copy(x0)`에서 시작한다. `k = 1, 2, …, max_iterations`마다:

1. `r = residual(x)`, `J = jacobian(x)`를 계산하고 `J Δ = -r`를 푼다.
2. **수렴 검사:** `maximum(abs, Δ) <= absolute_tolerance + relative_tolerance * maximum(abs, x)`이면 `NonlinearSolution(x + Δ, k)`를 반환한다.
3. **선 탐색:** `λ = 1`에서 시작한다. 시험점 `x + λΔ`가 다음 세 조건을 모두 만족하면 받아들이고 `x`를 그 점으로 바꾼다.
   - `admissible(x + λΔ)`가 `true`다.
   - 시험점의 잔차가 모두 유한하다.
   - Armijo 조건: `‖r(x + λΔ)‖₂ <= (1 - 1e-4 λ) ‖r(x)‖₂`
4. 조건을 만족하지 않으면 `λ`를 절반으로 줄이고 다시 시험한다. `max_halvings`번 줄여도 실패하면 `ConvergenceError`를 던진다.

`max_iterations`번 반복해도 수렴하지 않으면 `ConvergenceError`를 던진다. 반복 횟수 `iterations`는 수행한 일차방정식 풀이의 수다.

**오류 메시지 (그대로 쓴다)**

| 조건 | 예외 | 메시지 |
|---|---|---|
| 반복 횟수 초과 | `ConvergenceError` | `Newton did not converge in $max_iterations iterations` |
| 선 탐색 실패 | `ConvergenceError` | `Newton line search failed after $max_halvings halvings` |
| `x0`가 `admissible`이 아님 | `ArgumentError` | `initial guess is not admissible` |
| 초기 잔차가 유한하지 않음 | `ArgumentError` | `initial residual is not finite` |
| 생성자: 허용값이 음수이거나 유한하지 않음, 두 허용값이 모두 0 | `ArgumentError` | 자유 |
| 생성자: `max_iterations < 1` 또는 `max_halvings < 0` | `ArgumentError` | 자유 |

- 특이 야코비안에서 `solve_dense`가 던지는 `ArgumentError`는 그대로 전달한다.
- `ConvergenceError`에 `Base.showerror`를 정의하여 메시지를 출력한다.
- `NonlinearSolver`, `NewtonSolver`, `NonlinearSolution`, `ConvergenceError`, `solve_nonlinear`를 export한다.

### 2. `NuriSystem`: 복사 부품 (`thermal_components.jl`)

```julia
ThermalRadiation(area_m2, emissivity)
```

    Q_ab = ε σ A (T_a⁴ − T_b⁴)

- `σ = 5.670374419e-8 W/(m² K⁴)` (Stefan-Boltzmann 상수, CODATA 2018, SI 정의상 정확한 값). 이름 있는 상수로 정의하고 출처를 주석에 쓴다.
- `ε`는 **유효 교환 계수**다. docstring에 두 경우를 쓴다.
  - 큰 공간 안의 작은 물체: `ε`는 물체 표면의 방사율이다.
  - 마주 보는 무한 평행 평판: `ε = 1 / (1/ε₁ + 1/ε₂ − 1)`이다.
- `area_m2`가 유한한 양수가 아니면, `emissivity`가 `0 < ε <= 1`이 아니면 `ArgumentError`를 던진다.
- 두 절점 부품이다. 첫째 절점에서 둘째 절점으로 흐르면 양수다.

**두 절점 부품의 열유량 인터페이스.** 다중 디스패치로 정의하고 export한다.

```julia
heat_flow(component, T_a, T_b) -> Q_ab [W]
heat_flow_derivatives(component, T_a, T_b) -> (∂Q_ab/∂T_a, ∂Q_ab/∂T_b) [W/K]
```

- `ThermalResistor`: `Q_ab = (T_a − T_b)/R`, 미분 `(1/R, −1/R)`. 이 식은 기존 출력 계산식과 연산 순서가 같아야 한다.
- `ThermalRadiation`: `Q_ab = εσA(T_a⁴ − T_b⁴)`, 미분 `(4εσA T_a³, −4εσA T_b³)`.

### 3. `NuriSystem`: 회로망과 블록의 변경

두 절점 비선형 부품이 지나가는 곳을 모두 고친다. 아래 목록을 빠뜨리지 않는다.

1. `node_count(::ThermalRadiation) = 2`.
2. **같은 절점 검사:** 지금은 `is_resistor`로만 검사한다. 두 절점 부품 모두 검사한다. 열저항의 기존 메시지는 바꾸지 않는다. 복사 부품의 메시지는 `radiation $name has identical nodes $node`다.
3. **열유량 출력:** `add_heat_flow_output!`가 복사 부품도 받는다. 두 절점 부품이 아니면 `ArgumentError("heat flow output $name is not a two-node component")`를 던진다. 출력값은 `heat_flow(component, T_a, T_b)`로 계산한다.
4. **기준점 검사:** 복사 부품도 `adjacency`에 두 절점을 서로 추가한다. 복사로만 고정 절점에 연결된 대수 절점도 기준점에 닿은 것으로 본다.
5. **조립:** `add_to_assembly!(assembly, ::ThermalRadiation, nodes)`는 부품과 절점 번호를 비선형 부품 목록에 추가한다. 비선형 부품은 `G` 행렬에 넣지 않는다.
6. **상태 미분:** 상태 절점의 열수지에서 비선형 부품의 유출 열유량을 뺀다. 대수 절점이 없어도 적용된다.

       C_s dT_s/dt = (기존 선형 항) − Σ (절점 s에서 나가는 비선형 열유량)

7. **직접 전달:** 기존 규칙을 그대로 쓴다. 열유량 출력은 직접 전달이 있다.
8. **케이스 파일:** 부품 종류 `"radiation"`, 키 `A` [m²], `emissivity`. 빠진 키의 오류 메시지는 기존 부품과 같은 형식이다.
9. 블록은 필드 `nonlinear_solver`에 `NewtonSolver()`(기본값)를 저장한다. 생성자 서명 `ThermalNetworkBlock(network)`는 바꾸지 않는다.

**대수 절점의 비선형 열수지.** 비선형 부품 목록이 비어 있지 않고 대수 절점이 있으면 다음을 푼다.

    r_a(T_a) = (절점 a에서 나가는 열유량의 합) − (절점 a로 들어오는 열원과 제어 열유량)      [W]
             = G_aa T_a + G_as T_s + G_af T_f − q_a + Σ_비선형 (절점 a에서 나가는 Q)
    J = ∂r_a/∂T_a = G_aa + Σ_비선형 (나가는 Q의 대수 절점 온도 미분)

- **부호 규약:** 잔차는 "유출 − 유입"이다. 야코비안은 정확히 이 잔차의 미분이다. 부호가 틀리면 Newton 단계가 잔차를 키우는 방향이 되고 선 탐색이 실패한다.
- 두 절점 부품 `Q_ab`는 절점 a에서 `+Q_ab`, 절점 b에서 `−Q_ab`만큼 나간다. 야코비안에 더할 때도 같은 부호를 쓴다.
- **초기값 (매번 새로 계산한다):** 모든 대수 절점 온도를 `T_ref`로 둔다. `T_ref`는 현재 상태 절점 온도와 고정 절점 온도(제어 온도원 입력 포함)의 산술 평균이다.
  - 이전 호출의 해를 저장하여 초기값으로 쓰지 않는다. 블록에 숨은 가변 상태가 생기고, 같은 시스템의 두 시뮬레이션 결과가 달라질 수 있다.
  - `T_ref <= 0`이면 `ArgumentError("nonlinear thermal network needs a positive mean known temperature")`를 던진다.
  - 뜻: 모든 절점이 `T_ref`이면 비선형 부품의 열유량이 0이다. 그래서 첫 Newton 단계는 복사를 `4εσA T_ref³` 컨덕턴스로 선형화한 회로를 푸는 것과 같다.
- **허용 조건:** 모든 대수 절점 온도가 양수 [K]여야 한다 (`admissible`).
- **비트 동일성:** 비선형 부품이 없으면 기존 `solve_dense(G_aa, b)` 경로를 그대로 쓴다. Newton 한 단계는 `x0 + G \ (b − G x0)`이므로 `G \ b`와 비트 단위로 같지 않다.

## 벤치마크 (`benchmarks/bench_thermal_stefan_boltzmann.jl`)

이 파일 이름은 기존 벤치마크 파일보다 이름순으로 뒤에 온다. 기존 출력 줄은 바뀌지 않고 새 줄이 뒤에 붙는다.
시스템을 만드는 코드는 이름 있는 도우미 함수로 쓴다. 각 벤치마크는 기준값, 수치값, 오차를 출력한다. 기준값의 출처와 유도를 주석에 쓴다.

모든 시스템은 `ThermalNetworkBlock` 하나다. 정상 상태 벤치마크(1~3)는 열용량이 없으므로 `simulate(...; t_end = 1.0, n_steps = 1)`의 마지막 출력을 쓴다. 중앙 적분기는 `RK4()`다.

### 벤치마크 1 — 우주 공간의 평판 (복사 평형)

- 절점 `plate`: `HeatSource(1000.0)`. 절점 `space`: `FixedTemperature(3.0)`.
- `ThermalRadiation(1.0, 0.8)`: `plate` → `space`.
- 해석해: `εσA(T⁴ − T_space⁴) = Q` → `T = (Q/(εσA) + T_space⁴)^(1/4)` (약 385.3227 K).
- 이 문제의 초기값은 `T_ref = 3 K`라서 해와 멀다. 선 탐색이 필요한 경우다.
- 합격: `|T − T_exact| < 1e-9` K.

### 벤치마크 2 — 복사 차폐 3장

- `hot`: `FixedTemperature(600.0)`, `cold`: `FixedTemperature(300.0)`.
- 차폐 절점 `shield_1`, `shield_2`, `shield_3`. 복사 부품 4개 `gap_1 … gap_4`가 `hot → shield_1 → shield_2 → shield_3 → cold`를 잇는다. 모두 `ThermalRadiation(1.0, 1.0)`.
- 해석해 (각 간격의 열유량이 같다): `T_i⁴ = T_hot⁴ − i (T_hot⁴ − T_cold⁴)/(N+1)`, `q = σA(T_hot⁴ − T_cold⁴)/(N+1)`, `N = 3`.
- 출처: 복사 차폐의 교과서 결과. 차폐 `N`장은 열유량을 `1/(N+1)`로 줄인다 (Incropera 외, *Fundamentals of Heat and Mass Transfer*, 표면 사이 복사 교환 장).
- 출력: 차폐 온도 3개, 간격 열유량 4개.
- 합격: 차폐 온도 오차 `< 1e-9` K. 네 간격 열유량과 `q`의 차이 `< 1e-8` W. `(N+1) q`와 차폐 없는 열유량 `σA(T_hot⁴ − T_cold⁴)`의 상대 차이 `< 1e-14`.

### 벤치마크 3 — 전도와 복사의 혼합 (제조해)

- 회로: `hot`(고정) —`ThermalResistor(0.02)`— `a` —`ThermalRadiation(0.5, 0.9)`— `b` —`ThermalResistor(0.05)`— `cold`(고정).
- 제조해: 해 `T_a = 700 K`, `T_b = 400 K`를 먼저 정한다. `Q = εσA(T_a⁴ − T_b⁴)`, `T_hot = T_a + 0.02 Q`, `T_cold = T_b − 0.05 Q`로 고정 온도를 계산한다. 그러면 정확한 해는 정한 값이다.
- 벤치마크 코드에서 `T_hot`, `T_cold`를 이 식으로 계산한다.
- 합격: `|T_a − 700| < 1e-9` K, `|T_b − 400| < 1e-9` K.

### 벤치마크 4 — 열용량의 복사 냉각 (Stefan 냉각)

- 절점 `body`: `ThermalCapacitor(1000.0, 1000.0)`. 절점 `room`: `FixedTemperature(300.0)`. `ThermalRadiation(1.0, 1.0)`: `body` → `room`. 대수 절점이 없다.
- 식: `C dT/dt = −εσA(T⁴ − T_e⁴)`, `c = εσA`.
- 해석해 (변수 분리):

      t(T) = (C/c) (Φ(T0) − Φ(T)),   Φ(T) = [ln((T − T_e)/(T + T_e)) − 2 atan(T/T_e)] / (4 T_e³)

- 시각을 거꾸로 정한다: `T_end = 500 K`가 되는 시각 `t_end = t(500)`을 위 식으로 계산한다 (약 43.979 s). 그러면 `T(t_end) = 500 K`가 정확한 기준값이다.
- `n_steps = [10, 20, 40, 80]`.
- 합격: 오차가 단계 수에 따라 줄어든다. 모든 관측 차수 `>= 3.9`. `n_steps = 80`의 오차 `< 1e-6` K.
- 참고: 시제품의 관측 차수는 5.32, 5.17, 5.03이다. 이 문제에서는 4차 오차 항의 계수가 작아서, 이 단계 범위에서 차수가 4보다 크게 보인다. 그래서 상한을 두지 않는다. 4차 수렴의 정확한 확인은 벤치마크 5에서 한다.

### 벤치마크 5 — 열용량 + 복사 표면 (대수 절점 안의 Newton)

- 절점 `body`: `ThermalCapacitor(1000.0, T0)`. `ThermalResistor(0.01)`: `body` → `surface`. `surface`는 열용량이 없다 (대수 절점). `ThermalRadiation(1.0, 1.0)`: `surface` → `space`. `space`: `FixedTemperature(0.0)`.
- 매 RK 단계마다 표면 온도를 Newton 반복법으로 푼다.
- 해석해: 표면 온도 `T_s`를 변수로 쓴다. `c = εσA`, `R = 0.01`, `C = 1000`.

      T = T_s + R c T_s⁴                       (표면의 순간 열수지)
      C dT/dt = −c T_s⁴                        (물체의 열수지)
      dT/dt = (1 + 4 R c T_s³) dT_s/dt
      → t(T_s) = (C/c) [ (T_s⁻³ − T_s0⁻³)/3 + 4 R c ln(T_s0/T_s) ]

- `T_s0 = 800 K`, `T_s_end = 500 K`로 정한다. `T0 = T_s0 + R c T_s0⁴` (약 1032.2585 K), `t_end = t(500)` (약 54.3467 s)을 위 식으로 계산한다. 기준값은 `T_body(t_end) = 500 + R c 500⁴` (약 535.4398 K)와 `T_surface(t_end) = 500 K`다.
- 출력: `body` 온도와 `surface` 온도.
- `n_steps = [10, 20, 40, 80]`.
- 합격: 물체와 표면 온도 모두 관측 차수가 [3.9, 4.1]. `n_steps = 80`의 오차 `< 1e-6` K.
- 시제품 값: 물체 오차 1.275e-3, 7.880e-5, 4.866e-6, 3.019e-7 K. 관측 차수 4.016, 4.017, 4.011.

## 단위 테스트

1. **`solve_nonlinear`**
   - `x² − 2 = 0`, `x0 = 1`: `|x − √2| <= 1e-15`, 반복 횟수 `<= 6`.
   - `atan(x) = 0`, `x0 = 10`: `|x| <= 1e-12`, 반복 횟수 `<= 20`. 뜻: 선 탐색이 없으면 이 문제의 Newton 반복은 발산한다.
   - 2원 연립방정식 `x² + y² = 4`, `x − y = 0`, `x0 = (1, 0.5)`: 해 `(√2, √2)`와의 차이 `<= 1e-14`.
   - `max_iterations = 3`으로 `x² − 2 = 0`을 풀면 `ConvergenceError`.
   - 부호가 틀린 야코비안 (`x² + 1`의 잔차에 `−2x`): 선 탐색이 실패하여 `ConvergenceError`.
   - `x0`가 `admissible`이 아니면, 초기 잔차가 `NaN`이면 `ArgumentError`.
   - 생성자 오류 조건 각각.
   - `x0`가 바뀌지 않는다.
2. **`ThermalRadiation`**: 생성자 오류 조건 각각. 같은 절점 오류. `heat_flow`와 `heat_flow_derivatives`의 값 (미분은 중심 차분과 상대 차이 `< 1e-6`).
3. **회로망**
   - 복사로만 고정 절점에 연결된 대수 절점은 기준점 오류가 없다.
   - 복사로만 다른 대수 절점에 연결된 절점 묶음은 `floating algebraic node` 오류다.
   - 복사 부품의 열유량 출력을 등록할 수 있다. 한 절점 부품(예: 열용량)의 열유량 출력은 `ArgumentError`.
   - `T_ref <= 0`인 회로 (열원이 있는 판과 `FixedTemperature(0.0)`만 있음)는 `ArgumentError`.
   - 같은 비선형 시스템을 두 번 시뮬레이션한 결과가 `==`로 같다.
4. **케이스 파일**: `examples/system/radiation_shield.toml` (벤치마크 2의 회로, `t_end = 1.0`, `n_steps = 1`, `method = "rk4"`, 블록 이름 `shield`)을 `run_case`로 실행한 결과가 같은 회로를 Julia API로 만든 결과와 `==`로 같다. 빠진 키의 오류 조건 각각.
5. 루트 `test/runtests.jl`: CLI로 `examples/system/radiation_shield.toml`을 실행하면 종료 코드 0이고 출력에 `shield:1 = `이 있다.

## 허용 의존성

새 의존성 없음. `LinearAlgebra`는 쓰지 않는다.

## 합격 기준

1. 전체 테스트가 통과한다. 기존 `@test`를 삭제하거나 약하게 만들지 않는다.
2. `benchmarks/run.jl`이 통과한다. 출력에서 `Test Summary`와 그 다음 줄을 뺀 기존 줄이 이 작업 전과 문자 단위로 같고, 새 줄은 그 뒤에 온다.
3. `examples/`의 기존 케이스 파일 6개의 CLI 출력이 이 작업 전과 문자 단위로 같다.
4. 벤치마크 1~5와 단위 테스트 1~5를 만족한다.
5. `test/cleanup.jl`의 규칙 검사를 새 파일도 통과한다. 새 코드는 `AGENTS.md`의 코드 규칙을 모두 따른다. 부품 종류의 구분은 `isa` 사슬이 아니라 다중 디스패치로 한다.
6. `docs/reports/008-nonlinear-thermal-newton.md`가 있다. 보고서는 벤치마크 1~5의 숫자와 관측 차수를 포함한다.

## 범위 밖

- 블록 사이의 대수 루프 (작업 009).
- 다른 비선형 부품 (자연 대류, 온도에 따라 변하는 열전도율).
- 형태 계수(view factor)와 여러 표면의 복사 교환 행렬.
- 해석적 야코비안 대신 수치 미분 야코비안.
- 이전 해를 초기값으로 쓰는 방법 (warm start).
