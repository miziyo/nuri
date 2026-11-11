# 003 — 막대의 비정상 열전도와 시간 적분 기법 교체

먼저 `AGENTS.md`를 읽는다. 이 작업은 002 위에 만든다.

## 목표

1. 비정상 열전도를 푼다. 공간 이산화는 002의 FVM을 재사용한다.
2. 시간 적분 기법 3개를 타입으로 구현한다. 호출하는 쪽이 기법을 바꿀 수 있어야 한다.
3. 각 기법의 시간 정확도 차수를 숫자로 증명한다.
4. CLI에서 솔버 이름 검사를 제거한다 (002 검수에서 찾은 문제).

## 지배방정식

```
ρc ∂T/∂t = ∂/∂x( k ∂T/∂x ) + q(x),   0 < x < L,  0 < t ≤ t_end
T(0,t) = T_left,  T(L,t) = T_right,  T(x,0) = T0(x)
```

- `ρc` 체적 열용량 [J/(m³·K)] (상수, 양수). 열확산계수 `α = k/(ρc)` [m²/s].
- `q`, `T_left`, `T_right`는 시간에 따라 변하지 않는다.

## 이산화

### 공간 (002와 같다)

002의 정상 문제는 `A T = b`다 (`A`는 삼중대각, 내부 대각 `2c`, 경계 대각 `3c`, 비대각 `-c`, `c = k/dx`).
셀 `i`의 반이산 방정식:

```
ρc · dx · dT_i/dt = b_i - (A T)_i
```

### 시간 (θ 기법)

`m = ρc · dx / dt`, 시간 단계 `dt = t_end / n_steps` (균일).

```
m (T^{n+1} - T^n) = θ ( b - A T^{n+1} ) + (1 - θ) ( b - A T^n )
→ ( m I + θ A ) T^{n+1} = ( m I - (1-θ) A ) T^n + b
```

| 기법 | θ | 시간 차수 | 안정 조건 |
|---|---|---|---|
| `ExplicitEuler` | 0 | 1 | `dt ≤ ρc · dx² / (2k)` |
| `ImplicitEuler` | 1 | 1 | 무조건 안정 |
| `CrankNicolson` | 1/2 | 2 | 무조건 안정 |

좌변 행렬은 삼중대각이다. 002의 `solve_tridiagonal`로 푼다.

## 만들 것

### 1. `NuriHeat` — 리팩터링

```julia
assemble(problem::SteadyHeat1D) -> (lower, diag, upper, rhs)   # A 와 b
```

- 002의 `solve(::SteadyHeat1D)`는 `assemble`을 호출하도록 바꾼다. 002의 결과는 변하지 않아야 한다.

### 2. `NuriHeat` — 비정상 문제

```julia
abstract type TimeIntegrator end
struct ExplicitEuler  <: TimeIntegrator end
struct ImplicitEuler  <: TimeIntegrator end
struct CrankNicolson  <: TimeIntegrator end
theta(::ExplicitEuler) = 0.0;  theta(::ImplicitEuler) = 1.0;  theta(::CrankNicolson) = 0.5

struct TransientHeat1D     # steady::SteadyHeat1D, rho_c, T0 (함수 x -> T), t_end, n_steps
solve(problem::TransientHeat1D, integrator::TimeIntegrator) -> Vector{Float64}   # t_end 의 셀 온도
```

- 시간 전진 루프는 하나만 만든다. 기법의 차이는 `theta(integrator)`로만 들어온다.
- `rho_c <= 0`, `t_end <= 0`, `n_steps < 1`이면 `ArgumentError`를 던진다.
- `ExplicitEuler`에서 `dt > ρc · dx² / (2k)`이면 `ArgumentError`를 던진다. 메시지는 `dt`와 한계값을 포함한다.
- 초기 조건은 셀 중심 값 `T0(x_i)`로 넣는다.

### 3. 케이스 파일 — 솔버 `"heat1d_transient"`

002의 형식에 아래를 추가한다.

```toml
[case]
name = "rod_transient"
solver = "heat1d_transient"

[material]
k = 1.0
rho_c = 1.0

[initial]
T = 300.0                  # 균일 초기 온도 [K]

[time]
t_end = 0.1
n_steps = 100
scheme = "crank_nicolson"  # "explicit_euler" | "implicit_euler" | "crank_nicolson"
```

- 알 수 없는 `scheme`이면 사용 가능한 이름을 포함한 `ArgumentError`를 던진다.
- 예제 파일 `examples/heat1d_transient/rod.toml`을 만든다.

### 4. `NuriCore` — 결과 요약 (CLI에서 솔버 이름 검사 제거)

```julia
register_solver!(name::String, f; summary = nothing)   # summary(result) -> String
result_summary(case::Case, result) -> String
```

- `summary`가 `nothing`이면 `result_summary`는 `repr(MIME"text/plain"(), result)`를 돌려준다.
- `bin/nuri.jl`은 `result_summary`만 호출한다. `bin/nuri.jl` 안에 솔버 이름 문자열이 없어야 한다.
- `heat1d_steady`와 `heat1d_transient`는 셀 수, 최소 온도, 최대 온도를 요약으로 등록한다. `heat1d_steady`의 CLI 출력은 002와 같아야 한다.

### 5. 002 정리

- `benchmarks/bench_heat1d_steady.jl`에서 보고서 파일 존재 검사(`isfile(...)`)를 제거한다. 수치 검사는 바꾸지 않는다.

## 허용 의존성

표준 라이브러리만.

## 합격 기준

단위 테스트:

1. 입력 오류 3가지(`rho_c`, `t_end`, `n_steps`)와 알 수 없는 `scheme`이 `ArgumentError`를 던진다.
2. `ExplicitEuler` 안정 조건: `N = 10`, `L = 1`, `k = 1`, `rho_c = 1`, `t_end = 0.1`에서 `n_steps = 10` (`dt = 0.01 > 0.005`)이면 `ArgumentError`, `n_steps = 20` (`dt = 0.005`)이면 정상 실행.
3. `assemble`의 결과가 `N = 4`, `k = 1`, `L = 1`, `q = 0`, `T_left = 1`, `T_right = 2`에서 `diag = [12, 8, 8, 12]`, `lower = upper = [-4, -4, -4]`, `rhs = [8, 0, 0, 16]`이다.
4. CLI로 `examples/heat1d_transient/rod.toml`을 실행하면 종료 코드 0이다. `bin/nuri.jl` 파일에 `"heat1d"` 문자열이 없다.
5. 002의 기존 테스트와 벤치마크가 모두 통과한다.

벤치마크 (`benchmarks/bench_heat1d_transient.jl`). 공통 설정: `L = 1`, `k = 1`, `rho_c = 1`, `q = 0`, `T_left = T_right = 0`, `T0(x) = sin(πx)`, `t_end = 0.1`.

6. **시간 차수 (기법 3개):** `N = 10` 고정, `n_steps = 40, 80, 160, 320`.
   기준해는 **반이산 정확해**다: `T_i = sin(π x_i) · exp(-λ_h · t_end)`, `λ_h = (4α/dx²) · sin²(π dx / (2L))`.
   (`sin(π x_i)`는 행렬 `A`의 정확한 고유벡터다. 그래서 이 비교는 시간 오차만 측정한다.)
   L∞ 오차의 관측 차수:
   - `ExplicitEuler`: 모두 0.9 이상 1.1 이하.
   - `ImplicitEuler`: 모두 0.9 이상 1.1 이하.
   - `CrankNicolson`: 모두 1.9 이상 2.1 이하.
7. **기법 간 정확도:** 6번의 `n_steps = 40`에서 `CrankNicolson`의 오차가 `ImplicitEuler`의 오차의 1/50보다 작다.
8. **공간+시간 수렴:** `CrankNicolson`, `N = 20, 40, 80, 160`, `n_steps = N`.
   기준해는 **연속 정확해** `T = sin(πx) · exp(-π² α t_end)`.
   L2 오차의 관측 차수가 모두 1.9 이상 2.1 이하.
9. **정상 상태 극한:** `ImplicitEuler`, `N = 20`, `k = 2`, `rho_c = 2`, `q = 1000`, `T_left = T_right = 300`, `T0 = 300`, `t_end = 5`, `n_steps = 50`.
   결과와 002의 정상해 `solve(::SteadyHeat1D)`의 최대 차이 < 1e-8 K.

참고 (검수 에이전트가 스칼라 증폭 계수로 미리 계산한 예상값이다. 테스트 기준이 아니다):
6번 `n_steps = 40`의 오차는 EE ≈ 4.5e-3, IE ≈ 4.5e-3, CN ≈ 1.8e-5. 8번 `N = 20`의 진폭 오차는 ≈ 6.8e-4.

보고서:

10. `docs/reports/003-heat1d-transient.md`가 6번(기법 3개)과 8번의 오차·관측 차수 표를 포함한다.

## 범위 밖

시간에 따라 변하는 열원·경계조건, Neumann·Robin 경계조건, 가변 시간 단계, 중간 시각 결과 저장, 고차 시간 적분(RK, BDF2).
