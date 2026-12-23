# 010 — 고정 차수 BDF 강성 적분기 (가변 단계)

먼저 `AGENTS.md`와 `ROADMAP.md`의 "시스템 구조" 절을 읽는다.

## 목표

1. 새 패키지 `NuriODE`에 **BDF 강성 적분기**를 만든다. 단계 크기는 오차 추정으로 자동 조절한다. 최고 차수는 사용자가 정한다 (기본 5).
2. `NuriCore`에 **LU 분해**를 추가한다. 한 번 분해하고 여러 번 푼다.
3. 블록 시스템의 `simulate`와 CLI에서 `method = "bdf"`로 고를 수 있게 한다.
4. IVP Test Set 3문제(VDPOL, ROBER, HIRES)를 풀고 MATLAB `ode15s`와 정확도를 비교한다. 속도는 재서 보고만 한다.

이 작업의 의도는 2026-11-23 사용자 인터뷰로 정했다: 상용 도구(`ode15s`) 수준의 기능, 다양한 적분 방법의 선택, Julia의 속도 장점. 가변 차수와 NDF는 011, 블록 시스템 경로의 속도 개선은 012다.

## 배경

### 강성과 암시적 방법

빠른 변화와 느린 변화가 함께 있으면 **강성** 문제다. RK4 같은 명시적 방법은 가장 빠른 변화에 맞춰 단계를 아주 작게 잡아야 발산하지 않는다. 암시적 방법은 매 단계에서 방정식을 풀어 다음 값을 정하므로 큰 단계를 쓸 수 있다.

### BDF (후진 차분 공식)

차수 q의 BDF는 새 값 `y_{n+1}`과 과거 값 `y_n, …, y_{n+1-q}`를 지나는 다항식을 만들고, 새 점에서 그 다항식의 기울기가 `f(y_{n+1})`과 같도록 `y_{n+1}`을 정한다. 간격이 `h`로 일정하면 다음 식이 된다.

    a_0 y_{n+1} + a_1 y_n + … + a_q y_{n+1-q} = h f(t_{n+1}, y_{n+1})

| q | a_0, a_1, …, a_q |
|---|---|
| 1 | 1, −1 |
| 2 | 3/2, −2, 1/2 |
| 3 | 11/6, −3, 3/2, −1/3 |
| 4 | 25/12, −4, 3, −4/3, 1/4 |
| 5 | 137/60, −5, 5, −10/3, 5/4, −1/5 |

### 준등간격 방식 (이 작업의 설계)

이 작업은 `ode15s`처럼 **간격을 바꿀 때만 과거 값을 새 간격으로 다시 보간**한다. 그래서 매 단계의 식은 항상 위 표의 등간격 BDF다.
- 간격이 매 단계 바뀌는 가변 계수 BDF는 간격 비율이 크면 불안정해질 수 있다. 준등간격 방식은 간격을 드물게 바꾸므로 이 문제를 피한다.
- 오차 추정 식도 등간격 BDF의 식을 그대로 쓸 수 있다.

## 구현할 것

### 1. `NuriCore`: LU 분해 (`lu_factorization.jl`)

```julia
lu_factorize(matrix) -> LUFactorization
lu_solve(factorization::LUFactorization, right_hand_side) -> Vector{Float64}
```

- 부분 피벗팅 Doolittle 분해다: `P A = L U`. `L`은 대각이 1인 하삼각, `U`는 상삼각이다. 두 행렬을 한 배열에 저장하고 행 교환 순서를 정수 벡터로 저장한다.
- `lu_solve`는 전진 대입(`L z = P b`)과 후진 대입(`U x = z`)으로 푼다. 계산량은 분해가 O(N³), 풀이가 O(N²)다. 이 차이를 docstring에 쓴다.
- 입력 행렬과 우변을 바꾸지 않는다.
- 정사각이 아니거나 피벗이 0이면 `ArgumentError`를 던진다. 피벗이 0일 때의 메시지는 `solve_dense`와 같다: `singular matrix at pivot column $column`.
- `LinearAlgebra`를 쓰지 않는다. `LUFactorization`, `lu_factorize`, `lu_solve`를 export한다.

### 2. `NuriCore`: 전진 차분 간격의 하한 (`finite_difference.jl`)

`finite_difference_jacobian(residual, x, residual_at_x; floor = 1.0)`로 키워드를 추가한다.

    h_j = sqrt(eps(Float64)) · max(|x_j|, floor_j)

- `floor`는 스칼라 또는 `x`와 길이가 같은 벡터다.
- 기본값 1.0에서는 지금과 비트 단위로 같은 결과를 낸다 (009의 대수 루프가 쓴다).
- 이유를 주석에 쓴다: 값이 아주 작은 성분(예: ROBER의 y₂ ≈ 10⁻¹³)에 1 기준의 간격(약 1.5×10⁻⁸)을 쓰면 교란이 값 자체보다 훨씬 커진다. 검수 시제품에서 이 때문에 ROBER가 실패했고, `ode15s`처럼 절대 허용 오차를 하한으로 쓰니 해결되었다.

### 3. `NuriODE`: 문제와 방법 타입

```julia
abstract type ODEMethod end            # NuriSystem에서 옮겨 온다 (아래 4절)

ODEProblem(rhs!, x0, t_span; jacobian! = nothing)
BDF(; order = 5, relative_tolerance = 1e-6, absolute_tolerance = 1e-9)
solve_ode(problem::ODEProblem, method::BDF) -> ODESolution
ODESolution(t, x, statistics)
ODEStatistics(steps, failed_steps, rhs_evaluations, jacobian_evaluations, lu_factorizations, linear_solves)
```

- `rhs!(dx, x, t)`는 `dx = f(x, t)`를 제자리에 쓴다. `jacobian!(J, x, t)`는 `J = ∂f/∂x`를 제자리에 쓴다. 없으면 전진 차분으로 구한다.
- `t_span = (t0, t_end)`이고 `t_end > t0`, 둘 다 유한해야 한다.
- `order`는 1~5의 정수다. `relative_tolerance`와 `absolute_tolerance`는 유한한 양수다 (스칼라). 어기면 `ArgumentError`.
- `ODESolution.t`는 초기 시각과 받아들인 모든 단계의 시각이다. `x`는 열마다 한 시각의 상태인 행렬이다. 마지막 시각은 정확히 `t_end`다.
- 통계의 뜻 (`ode15s`의 `stats`와 비교할 수 있게 한다):

| 필드 | 뜻 | `ode15s` |
|---|---|---|
| `steps` | 받아들인 단계 수 | `nsteps` |
| `failed_steps` | 오차 검사 실패와 Newton 실패로 다시 한 단계 수 | `nfailed` |
| `rhs_evaluations` | `rhs!` 호출 수 (차분 야코비안 포함) | `nfevals` |
| `jacobian_evaluations` | 야코비안 계산 수 | `npds` |
| `lu_factorizations` | LU 분해 수 | `ndecomps` |
| `linear_solves` | `lu_solve` 호출 수 | `nsolves` |

- 모든 적분 상태(과거 값, 간격, 야코비안, LU, 통계)는 `solve_ode` 호출 안에서 새로 만든다. 방법 객체 `BDF`는 설정만 가진다. 같은 문제를 두 번 풀면 결과가 `==`로 같다.
- `ODESolution`에 `==`와 `hash`를 정의한다.

### 4. `NuriODE`와 `NuriSystem`: 방법 타입의 위치

- 추상 타입 `ODEMethod`를 `NuriODE`로 옮긴다. `NuriSystem`은 이것을 가져와 다시 export한다. 사용자 코드의 `ODEMethod`, `Euler`, `Heun`, `RK4`는 지금과 같이 동작한다.
- `Euler`, `Heun`, `RK4`와 `advance`는 `NuriSystem`에 그대로 둔다. 연산 순서를 바꾸지 않는다.
- `BDF <: ODEMethod`는 `NuriODE`에 둔다.

### 5. `NuriODE`: BDF 알고리즘 (`bdf.jl`와 보조 파일)

검수 시제품과 같은 결과를 내도록 **아래 순서와 상수를 그대로** 구현한다. 파일은 주제별로 나눈다 (예: 계수, 과거 값 재보간, 시작 간격, 한 단계, 풀이 함수).

**기호.** 최고 차수 `k = method.order`. 현재 차수 `q`. 간격 `h`. 과거 값 목록 `history = [y_n, y_{n-1}, …]` (등간격 `h`, 최대 `k+1`개). 허용 오차 `rtol`, `atol`. 가중 최대 노름 `‖v‖_w = max_i |v_i| / w_i`.

**계수.**
- BDF 계수: 마디 `1, 0, −1, …, −(q−1)` (단위 `h`)에서 라그랑주 다항식의 미분을 점 1에서 계산한 값이다. 위 표와 같다.
- 예측 계수: 마디 `0, −1, …, −q`를 지나는 다항식을 점 1에서 계산한 값이다 (외삽). `q = 2`이면 `(3, −3, 1)`이다.
- 두 계수표는 풀이를 시작할 때 `q = 1 … k`에 대해 한 번 계산한다.

**과거 값 재보간.** 간격을 `h`에서 `r h`로 바꿀 때, `history`의 점들(마디 `0, −1, −2, …`)을 지나는 다항식을 새 마디 `0, −r, −2r, …`에서 계산한 값으로 `history`를 바꾼다. 점의 수는 그대로다.

**시작 간격** (Hairer–Wanner의 방법, 최대 노름). `w = max.(atol, rtol .* |x0|)`, `f0 = f(x0, t0)`.

    d0 = ‖x0‖_w,  d1 = ‖f0‖_w
    h0 = (d0 < 1e-5 또는 d1 < 1e-5) ? 1e-6 : 0.01 d0/d1
    h0 = min(h0, t_end − t0)
    d2 = ‖f(x0 + h0 f0, t0 + h0) − f0‖_w / h0
    h1 = (max(d1, d2) <= 1e-15) ? max(1e-6, 1e-3 h0) : (0.01 / max(d1, d2))^(1/2)
    h  = min(100 h0, h1, t_end − t0)

**시작.** `history = [x0, x0 − h f0]` (둘째 점은 기울기로 만든 가상의 과거 값이다). 시작할 때 야코비안을 한 번 계산한다. `q = 1`.

**한 단계** (목표 시각 `t_stop`까지 반복):

1. **도착 맞추기:** `t + h >= t_stop − 1e-14 |t_stop|`이면 이 단계의 간격을 `t_stop − t`로 한다. 간격이 바뀌면 과거 값을 재보간하고 `h`를 바꾼다. 같은 간격 단계 수 `steps_at_h = 0`.
2. `q = min(k, length(history) − 1)`.
3. 예측값 `x_pred = Σ_j p_j history_j` (j = 1 … q+1). 알려진 항 `known = Σ_{j=1}^{q} a_j history_j`.
4. 반복 행렬 `M = a_0 I − h J`. `(h, q)`나 `J`가 마지막 분해 이후 바뀌었으면 다시 분해한다.
5. 가중치 `w = max.(atol, rtol .* max.(|history_1|, |x_pred|))`.
6. **단순 Newton** (`x = x_pred`에서 시작, 최대 4회): `R = a_0 x + known − h f(x, t+h)`, `δ = −M⁻¹ R`, `x += δ`, `ν = ‖δ‖_w`.
   - 1회째: `ν <= 0.01`이면 수렴.
   - 2회째부터: `ρ = ν / ν_이전`. `ρ >= 0.9`이면 실패. `ρ/(1−ρ) · ν <= 0.1`이면 수렴.
   - 4회 안에 수렴하지 않으면 실패.
7. **Newton 실패:** 야코비안이 이번 단계에서 새로 계산한 것이 아니면, `(history_1, t)`에서 야코비안을 다시 계산하고 같은 간격으로 다시 시도한다. 이미 새것이면 간격을 1/4로 줄이고(재보간) `failed_steps += 1` 후 다시 시도한다.
8. **오차 검사:** `w = max.(atol, rtol .* max.(|history_1|, |x|))`, `err = ‖x − x_pred‖_w / (q + 1)`.
   - `err > 1`이면 실패: `failed_steps += 1`, 간격 비율 `r = max(0.1, 0.833 err^(−1/(q+1)))`로 재보간하고 다시 시도한다.
9. **받아들임:** `t += h`, `history` 앞에 `x`를 넣고 `k+1`개를 넘으면 마지막을 버린다. 야코비안을 "이전 것"으로 표시한다. `steps_at_h += 1`. `steps += 1`.
10. **간격 늘리기:** `steps_at_h >= q + 1`이면 `r = (err > 0) ? min(10, 1/(1.2 err^(1/(q+1)))) : 10`. `r >= 1.2`이면 재보간하고 `h *= r`, `steps_at_h = 0`.
11. **간격 하한:** `h < 16 eps(max(|t|, 1))`이면 `ConvergenceError("BDF step size too small at t = $t")`를 던진다. (작업 136에서 하한을 `16 eps(|t|)`로 바꿈.)

**야코비안.** `jacobian!`이 있으면 그것을 쓴다 (`rhs_evaluations`를 늘리지 않는다). 없으면 `finite_difference_jacobian`을 `floor = atol`로 쓴다. 기준 잔차 `f(x, t)`의 계산도 `rhs_evaluations`에 센다.

**주석으로 설명할 것.** 오차 추정 `(x − x_pred)/(q+1)`의 뜻(예측값과 수정값의 차이는 (q+1)차 도함수에 비례한다), 준등간격 방식을 쓰는 이유, 오차 추정이 실제 국소 오차의 약 1.5~2.5배라는 점(`ode15s`와 같은 규약이며 안전한 쪽이다).

### 6. 차수 검증용 내부 함수

```julia
NuriODE.bdf_fixed_step(problem, order, step_s, starting_history) -> Vector{Float64}
```

- export하지 않는다. docstring을 쓴다.
- 등간격 `step_s`로 `t_end`까지 차수 `order`의 BDF만 쓴다 (단계 조절, 차수 올림 없음). `starting_history`는 시각 `t0 + (order−1) h, …, t0`의 정확한 값이다.
- 수정 단계는 5절과 같은 Newton 코드를 쓰되, `‖δ‖_∞ <= 1e-14 (1 + ‖x‖_∞)`까지 반복한다 (최대 50회).
- 마지막 시각의 값을 반환한다.

### 7. `NuriSystem`: `simulate`에 BDF 연결

- `simulate(system, method::BDF; t_end, n_steps)`. 기록 시각은 지금과 같은 등간격 격자다.
- 격자 구간마다 BDF가 **정확히 다음 격자 시각에 도착**한다 (5절 1단계). 격자 시각은 연동 해석의 매크로 시각이기도 하다. 격자 시각을 넘어 보간하지 않는다.
- BDF의 적분 상태(과거 값, 간격, 야코비안)는 `simulate` 호출 안에서 만들고 격자 구간 사이에 이어서 쓴다. 블록 객체와 방법 객체에 저장하지 않는다.
- 블록 시스템의 미분 함수는 새 벡터를 반환하는 형태다. 제자리 형태 `rhs!(dx, x, t)`로 감싸서 BDF에 넘긴다.
- 고정 단계 방법(Euler, Heun, RK4)의 경로와 결과는 바꾸지 않는다 (비트 단위로 같다).

### 8. CLI (케이스 파일)

```toml
[simulation]
t_end = 1.0
n_steps = 100
method = "bdf"
order = 5                    # 선택, 기본 5
relative_tolerance = 1e-8    # 선택, 기본 1e-6
absolute_tolerance = 1e-10   # 선택, 기본 1e-9
```

- `method`의 오류 메시지 목록에 `bdf`를 더한다: `unknown method $name; available methods: euler, heun, rk4, bdf`.
- `method`가 `bdf`가 아닌데 `order`, `relative_tolerance`, `absolute_tolerance` 중 하나라도 있으면 `ArgumentError("simulation key $key is only for method bdf")`.
- 예제 `examples/system/thermal_rc_bdf.toml`: `thermal_rc.toml`과 같은 회로, `method = "bdf"`, `relative_tolerance = 1e-8`, `absolute_tolerance = 1e-10`.

## 벤치마크

### `benchmarks/bench_ode_bdf.jl`

- 이 파일 이름은 기존 파일 사이에 들어간다. **새 출력 줄은 모두 `BDF`로 시작한다.** 검수 에이전트는 이 줄을 뺀 나머지 출력이 작업 전과 같은지 확인한다.
- 문제 정의는 이름 있는 도우미 함수로 쓰고, 출처를 주석에 쓴다: Test Set for IVP Solvers release 2.4 (Mazzia, Magherini), `src/problems/vdpol.f`, `rober.f`, `hires.f`.

**벤치마크 1 — 차수 검증 (Prothero–Robinson).** `y' = λ (y − sin t) + cos t`, `y(0) = 0`, 해 `y = sin t`, `t_end = 2`.
- `bdf_fixed_step`, `h = [0.1, 0.05, 0.025, 0.0125]`, 정확한 시작값, 차수 1~5.
- `λ = −1` (비강성): 모든 관측 차수가 `[q − 0.1, q + 0.2]`.
- `λ = −10⁴` (강성): 마지막 관측 차수가 `[q − 0.1, q + 0.2]`. 처음 값은 점근 영역 밖일 수 있다 (시제품 q=4: 3.61, 3.84, 3.93).
- 시제품 마지막 차수 (λ = −1): 0.997, 2.033, 2.994, 4.066, 4.988. (λ = −10⁴): 1.003, 1.969, 3.009, 3.928, 5.020.

**벤치마크 2 — IVP Test Set, `ode15s`와 정확도 비교.** 기본 `BDF()` (최고 차수 5).

| 문제 | 식 | 구간 | 허용 오차 격자 |
|---|---|---|---|
| VDPOL | `y1' = y2`, `y2' = ((1 − y1²) y2 − y1)/10⁻⁶`, `y(0) = (2, 0)` | [0, 2] | `rtol = 10^−(4+m/4)`, m = 0…24, `atol = rtol` |
| ROBER | `y1' = −0.04 y1 + 10⁴ y2 y3`, `y2' = 0.04 y1 − 10⁴ y2 y3 − 3·10⁷ y2²`, `y3' = 3·10⁷ y2²`, `y(0) = (1, 0, 0)` | [0, 10¹¹] | `rtol = 10^−(4+m/4)`, m = 0…24, `atol = 10⁻⁴ rtol` |
| HIRES | `hires.f`의 8개 식, `y(0) = (1, 0, 0, 0, 0, 0, 0, 0.0057)` | [0, 321.8122] | `rtol = 10^−(5+m/4)`, m = 0…20, `atol = rtol` |

기준해 (`solut`, RADAU로 `rtol = atol = 1.1·10⁻¹⁸`에서 계산):
- VDPOL: `y1 = 0.1706167732170483e+01`, `y2 = −0.8928097010247975e+00`
- ROBER: `0.2083340149701255e-07`, `0.8333360770334713e-13`, `0.9999999791665050e+00`
- HIRES: `0.7371312573325668e-3`, `0.1442485726316185e-3`, `0.5888729740967575e-4`, `0.1175651343283149e-2`, `0.2386356198831331e-2`, `0.6238968252742796e-2`, `0.2849998395185769e-2`, `0.2850001604814231e-2`

정확도 지표 (Test Set prologue의 식):

    scd   = −log10( max_i |y_i − yref_i| / |yref_i| )
    mescd = −log10( max_i |y_i − yref_i| / (atol/rtol + |yref_i|) )

- `ode15s`의 값은 `benchmarks/data/ode15s_ivp_testset.csv`에서 읽는다 (`variant = ndf` 행). 이 파일은 `benchmarks/matlab/ode15s_ivp_testset.m`으로 만들었다 (MATLAB R2026a).
- **합격 (2026-11-23 사용자 결정, 평균 기준):** 문제마다
  1. 허용 오차 격자 전체의 평균 `scd(Nuri) − scd(ode15s NDF)`가 `−0.1` 이상.
  2. 어느 점에서도 `scd(Nuri) − scd(ode15s NDF)`가 `−2.0` 이상.
- 점별 비교를 쓰지 않는 이유: `ode15s`의 두 설정(NDF와 BDF)끼리도 같은 허용 오차에서 scd가 최대 2자리 오르내린다.
- 시제품 값 (평균 / 최악): VDPOL +0.33 / −0.84, ROBER +0.11 / −1.61, HIRES +0.19 / −0.60.
- 출력: 문제마다 평균 차이, 최악 차이, 그리고 `rtol = 10⁻⁴, 10⁻⁷, 10⁻¹⁰` (HIRES는 `10⁻⁵, 10⁻⁷, 10⁻¹⁰`)의 scd, 단계 수, 통계.

**벤치마크 3 — 블록 시스템 경로.**
- `thermal_rc` 회로 (`R = 0.5 K/W`, `C = 1 J/K`, `T0 = 400 K`, 바깥 300 K)를 `BDF(relative_tolerance = 1e-8, absolute_tolerance = 1e-10)`, `t_end = 1`, `n_steps = 100`으로 시뮬레이션한다.
- 해석해 `T(t) = 300 + 100 e^(−2t)`와 모든 격자 시각에서 비교한다. 합격: 최대 오차 `< 1e-4` K. (시제품의 연속 풀이 끝 시각 오차: 5.8e-6 K.)
- 009 벤치마크 4의 상태가 있는 대수 루프 (`y + y³ = x`, `dx/dt = −y`)를 같은 허용 오차의 BDF로 시뮬레이션한다 (`n_steps = 40`). 합격: `x`의 끝 시각 오차 `< 1e-6`.

### `benchmarks/compare/ivp_work_precision.jl` (벤치마크 실행기에 넣지 않는다)

- 파일 이름이 `bench_`로 시작하지 않으므로 `run.jl`이 실행하지 않는다.
- 벤치마크 2의 모든 허용 오차에서 `BDF()`로 풀고, `ode15s` CSV와 같은 열을 `benchmarks/data/nuri_bdf_ivp_testset.csv`에 쓴다. `variant` 열은 `nuri_bdf5`다. 통계 열은 위 표의 대응을 따른다.
- **시간 측정** (Test Set prologue의 방법): 한 번 실행해 컴파일한 뒤 10번 실행하고, 최대와 최소를 버린 8개의 중앙값 [s]을 쓴다.
- 이 파일은 합격 판정을 하지 않는다. 010에서 속도는 보고만 한다.

## 단위 테스트

1. **LU** (`NuriCore`): `solve_dense`와 상대 차이 `< 1e-12` (3×3, 8×8 행렬). 첫 피벗이 0인 행렬. 특이 행렬의 `ArgumentError`와 메시지. 한 분해로 우변 3개를 푼다. 입력이 바뀌지 않는다.
2. **차분 간격 하한**: 기본값의 결과가 지금과 `==`로 같다. 벡터 `floor`에서 시험점이 `x_j + sqrt(eps) max(|x_j|, floor_j)`인지 기록하여 확인한다.
3. **계수**: 위 BDF 표와 예측 계수(`q`차: 이항계수 `(−1)^j C(q+1, j+1)`)와 상대 차이 `< 1e-14`. 재보간은 차수 이하의 다항식을 정확히 옮긴다 (상대 차이 `< 1e-12`).
4. **`solve_ode`**: `y' = −y`, `y(0) = 1`, `t_end = 1`, `rtol = 1e-8`, `atol = 1e-10`: 끝 오차 `< 1e-6`, `t[end] == 1.0`, 두 번 푼 결과가 `==`. `x0`가 바뀌지 않는다. 해석적 `jacobian!`을 넘기면 결과가 수렴하고 통계의 `rhs_evaluations`가 차분 경우보다 작다.
5. **오류**: `order` 0·6·2.5, 허용 오차 0·음수·`Inf`, `t_end <= t0`, 길이가 다른 초기값과 야코비안. 해가 유한 시간에 발산하는 문제 (`y' = y²`, `y(0) = 1`, `t_end = 2`)는 `ConvergenceError`.
6. **`simulate`**: BDF로 같은 시스템을 두 번 시뮬레이션한 결과가 `==`. 연동 해석 블록이 있는 시스템(`rod_tank`)도 BDF로 실행된다. 고정 단계 방법의 결과는 바뀌지 않는다 (기존 테스트).
7. **케이스 파일**: `thermal_rc_bdf.toml`을 `run_case`로 실행한 결과가 Julia API 결과와 `==`. `order`를 `rk4`와 함께 쓰면 오류. 알 수 없는 `method`의 메시지에 `bdf`가 있다.
8. 루트 `test/runtests.jl`: CLI로 `examples/system/thermal_rc_bdf.toml`을 실행하면 종료 코드 0이고 출력에 `room:1 = `이 있다.

## 검수 에이전트가 이 명세 커밋에서 이미 한 일

- `packages/NuriODE/` 뼈대 (`Project.toml`, 빈 모듈). 루트 `Project.toml`의 `[workspace]`, `[deps]`, `[sources]`와 `NuriSystem`의 의존성에 `NuriODE`를 추가하고 `Pkg.resolve()`를 실행했다.
- `AGENTS.md`의 샌드박스 `JULIA_LOAD_PATH`에 `packages\NuriODE`를 추가했다.
- `test/cleanup.jl`의 문서 검사 대상에 `NuriODE`를 추가했다. 다시 export한 이름(예: `NuriSystem`의 `ODEMethod`)은 정의한 모듈에서 문서를 찾도록 검사를 고쳤다.
- `benchmarks/matlab/ode15s_ivp_testset.m`, `benchmarks/data/ode15s_ivp_testset.csv`, `benchmarks/data/ode15s_ivp_testset_info.txt`.

## 허용 의존성

새 외부 의존성 없음. 패키지 코드에서 `LinearAlgebra`를 쓰지 않는다. `NuriSystem → NuriODE → NuriCore` 의존은 이미 연결했다.

## 합격 기준

1. 전체 테스트가 통과한다. 기존 `@test`를 삭제하거나 약하게 만들지 않는다.
2. `benchmarks/run.jl`이 통과한다. 출력에서 `Test Summary`와 그 다음 줄, `BDF`로 시작하는 줄을 뺀 나머지가 이 작업 전과 문자 단위로 같다.
3. `examples/`의 기존 케이스 파일 8개의 CLI 출력이 이 작업 전과 문자 단위로 같다.
4. 벤치마크 1~3과 단위 테스트 1~8을 만족한다.
5. `benchmarks/compare/ivp_work_precision.jl`이 오류 없이 실행되고 CSV를 쓴다.
6. `test/cleanup.jl`의 규칙 검사를 새 파일도 통과한다. 새 코드는 `AGENTS.md`의 코드 규칙을 모두 따른다. 반복문 안에서 불필요한 배열을 만들지 않는다 (미리 만든 배열을 다시 쓴다). 다만 읽기 쉬움을 해치는 최적화는 하지 않는다. 속도 개선은 011과 012에서 한다.
7. `docs/reports/010-bdf-fixed-order.md`가 있다. 보고서는 벤치마크 1~3의 숫자, 문제별 평균·최악 scd 차이, 작업량-정밀도 CSV의 요약(같은 허용 오차의 시간 비)을 포함한다.

## 범위 밖

- 가변 차수, NDF (011).
- OpenModelica 비교, 큰 문제와 희소 행렬 (011 또는 012).
- 블록 시스템 경로의 속도 개선 (012).
- 성분별 허용 오차 벡터, 사건(event) 처리, 중간 시각 보간 출력.
- DAE (질량 행렬), Radau IIA, Rosenbrock.
