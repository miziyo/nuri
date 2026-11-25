# 014 — Dormand–Prince 5(4) 비강성 풀이기

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/timing-method.md`, `docs/tasks/010-bdf-fixed-order.md`, `docs/tasks/011-large-sparse.md`를 읽는다. 이 명세는 `NuriODE`에 새 방법 하나를 더한다. 이 명세에 쓰지 않은 010~013의 규칙은 그대로 둔다.

## 목표

1. `NuriODE`에 비강성 가변 간격 방법 `DormandPrince`를 더한다. 알고리즘은 Hairer–Wanner의 **DOPRI5**(기본 설정)와 같다. MATLAB `ode45`와 같은 Dormand–Prince 5(4) 계열이다.
2. **밀집 출력**(걸음 사이의 4차 보간)을 만든다. 작업 015의 이벤트 처리가 이것으로 전환 시각을 찾는다.
3. 정해진 시각까지 전진하는 적분기 객체를 만들고, 블록 시스템(`simulate`)과 CLI(`method = "dopri5"`)에서 쓴다.
4. 출판된 기준으로 검증한다: Pleiades의 출판 DOPRI5 통계와 **정확히 같은** 걸음 수, DETEST D1~D5(케플러 궤도)와 Arenstorf 궤도의 정확한 해, MATLAB `ode45`와의 정확도·속도 비교.

이 작업의 의도는 2026-11-25 사용자 인터뷰에서 정했다.
- 순서: 014 Dormand–Prince → 015 튀는 공 → 016 다이오드 RLC → 017 진자 (ARGESIM C21). 출판된 Simulink 해답에서 세 사례 모두 `ode45`가 가장 정확했다. 그래서 같은 방법끼리 공정하게 비교하려고 이 풀이기를 먼저 만든다.
- 속도는 **같은 방법끼리** 비교한다 (Dormand–Prince ↔ `ode45`). 측정과 판정은 `docs/timing-method.md`를 따른다.
- 정확도는 출판값과 정확한 해로 판정한다.

## 배경

### Dormand–Prince 5(4)

한 걸음 `x → x + h`에서 7개의 단계를 계산한다 (Dormand & Prince, J. Comput. Appl. Math. 6 (1980); Hairer, Nørsett, Wanner, *Solving Ordinary Differential Equations I*, 2nd ed., 1993, 2장).

**출처 확인:** 이 절의 계수(`CDOPRI`), 걸음 조절(`DOPCOR`), 시작 간격(`HINIT`), 밀집 출력(`CONTD5`)은 Hairer와 Wanner의 원본 코드 `dopri5.f`(1996-04-25 판, 2005-08-08 수정)와 한 줄씩 대조했다 (2026-11-25, 사용자가 원문을 제공). 또 이 식으로 만든 시제품이 IVP Test Set에 출판된 DOPRI5 실행 통계(Pleiades, 아래 표)를 **모든 숫자까지** 재현했다.

    k_1 = f(x, y)
    k_i = f(x + c_i h, y + h Σ_{j<i} a_ij k_j),   i = 2 … 6
    y_1 = y + h (b_1 k_1 + b_3 k_3 + b_4 k_4 + b_5 k_5 + b_6 k_6)       (5차 해)
    k_7 = f(x + h, y_1)                                                  (다음 걸음의 k_1, FSAL)
    err_i = h (e_1 k_1 + e_3 k_3 + e_4 k_4 + e_5 k_5 + e_6 k_6 + e_7 k_7)_i   (5차 해 − 4차 해)

| 계수 | 값 |
|---|---|
| c | `1/5, 3/10, 4/5, 8/9, 1` (단계 2~6) |
| a₂ | `1/5` |
| a₃ | `3/40, 9/40` |
| a₄ | `44/45, −56/15, 32/9` |
| a₅ | `19372/6561, −25360/2187, 64448/6561, −212/729` |
| a₆ | `9017/3168, −355/33, 46732/5247, 49/176, −5103/18656` |
| b (= a₇) | `35/384, 0, 500/1113, 125/192, −2187/6784, 11/84` |
| e | `71/57600, 0, −71/16695, 71/1920, −17253/339200, 22/525, −1/40` |

- **FSAL** (first same as last): `k_7 = f(y_1)`은 다음 걸음의 `k_1`이다. 받아들인 걸음은 f를 6번만 부른다.
- 5차 해로 전진하고 4차 해와의 차이를 오차로 쓴다 (국소 외삽).
- 선형 문제 `y' = λ y`에서 한 걸음은 `y_1 = R(z) y`, `z = h λ`, `R(z) = 1 + z + z²/2 + z³/6 + z⁴/24 + z⁵/120 + z⁶/600`이다.

### 오차 노름과 걸음 크기 조절 (DOPRI5 기본값)

    sk_i = atol + rtol · max(|y_i|, |y_1,i|)
    err  = sqrt( (1/N) Σ_i (err_i / sk_i)² )                     (RMS 노름)

PI 조절의 상수: `safe = 0.9`, `fac1 = 0.2`, `fac2 = 10`, `β = 0.04`, `expo1 = 0.2 − 0.75 β`.

    fac11 = err^expo1
    fac   = fac11 / facold^β
    fac   = max(1/fac2, min(1/fac1, fac / safe))
    h_new = h / fac

- **받아들임 (`err ≤ 1`):** `facold = max(err, 1e-4)`. 바로 앞 걸음이 거부되었으면 `h_new = min(h_new, h)`로 키우지 않는다. `y ← y_1`, `k_1 ← k_7`.
- **거부 (`err > 1`):** `h_new = h / min(1/fac1, fac11 / safe)`. 같은 시작점에서 다시 시도한다.
- `facold`의 초기값은 `1e-4`다.
- 받아들인 걸음 뒤의 제안은 `h_new = min(h_new, t_end − t_0)`로 제한한다 (DOPRI5의 기본 `HMAX`; `t_end`, `t_0`는 `ODEProblem`의 구간). 시제품에는 이 제한이 없었지만 Pleiades 통계가 출판값과 같았다. 이 문제들에서는 걸음이 구간 길이보다 훨씬 작기 때문이다.
- **마지막 걸음:** `x + 1.01 h > x_end`이면 `h = x_end − x`로 맞춘다 (1% 이내의 짧은 잔여 걸음을 만들지 않는다).
- **너무 작은 걸음:** `0.1 |h| ≤ |x| · 2.3e-16`이면 (`dopri5.f`의 기본 `UROUND`) `NuriCore.ConvergenceError("DormandPrince step size too small at t = $t")`를 던진다.

### 시작 간격 (DOPRI5의 HINIT)

`sk_i = atol + rtol |y_i(0)|`, `f_0 = f(x_0, y_0)`.

    dnf = Σ (f_0,i / sk_i)²,   dny = Σ (y_i / sk_i)²                 (N으로 나누지 않는다)
    h   = 1e-6                    (dnf ≤ 1e-10 또는 dny ≤ 1e-10)
        = 0.01 sqrt(dny / dnf)    (그 밖)
    h   = min(h, h_max)
    f_1 = f(x_0 + h, y_0 + h f_0)                                   (명시 Euler 시험점)
    der2  = sqrt( Σ ((f_1,i − f_0,i) / sk_i)² ) / h
    der12 = max(|der2|, sqrt(dnf))
    h_1 = max(1e-6, 1e-3 |h|)     (der12 ≤ 1e-15)
        = (0.01 / der12)^(1/5)    (그 밖)
    h   = min(100 |h|, h_1, h_max)

- `h_max`는 첫 목표 시각까지의 길이다 (`solve_ode`에서는 `t_end − t_0`).
- 010의 BDF `starting_step!`과 비슷하지만 노름(RMS 합)과 지수(1/5)가 다르다. BDF 코드를 바꾸지 않는다.

### 호출 횟수와 통계

- 시작에서 f를 2번 부른다 (`f_0`, HINIT의 `f_1`). 시도한 걸음마다 6번 부른다 (거부된 걸음 포함).
- 그래서 `rhs_evaluations = 2 + 6 × (받아들인 걸음 + 거부된 걸음)`이다.
- `ODEStatistics`: `steps` = 받아들인 걸음 (`dopri5.f`의 `NACCPT`), `failed_steps` = 시도한 걸음 − 받아들인 걸음 (`NSTEP − NACCPT`), `rhs_evaluations` = 위 값 (`NFCN`), 나머지 셋(야코비안, LU, 선형 풀이)은 0이다.
- 주의: `dopri5.f`의 `NREJCT`는 첫 걸음의 거부를 세지 않는다. `failed_steps`는 첫 걸음의 거부도 센다. 그래서 위 식 `rhs_evaluations = 2 + 6 (steps + failed_steps)`가 항상 성립한다.
- 출판 통계의 "steps"는 시도한 걸음 수(받아들임 + 거부)이고 "accept"는 받아들인 걸음 수다. 예: Pleiades `rtol = 10⁻⁴`에서 steps 100, accept 74, #f 602 = 2 + 6 × 100.

### 밀집 출력 (DOPRI5의 CONTD5, Shampine의 연속 확장)

받아들인 걸음 `[x, x + h]`에서 `θ = (t − x) / h ∈ [0, 1]`, `θ₁ = 1 − θ`.

    r_1 = y,  r_2 = y_1 − y,  r_3 = h k_1 − r_2,  r_4 = r_2 − h k_7 − r_3
    r_5 = h (d_1 k_1 + d_3 k_3 + d_4 k_4 + d_5 k_5 + d_6 k_6 + d_7 k_7)
    y(x + θ h) ≈ r_1 + θ (r_2 + θ₁ (r_3 + θ (r_4 + θ₁ r_5)))

| d | 값 |
|---|---|
| d₁ | `−12715105075/11282082432` |
| d₃ | `87487479700/32700410799` |
| d₄ | `−10690763975/1880347072` |
| d₅ | `701980252875/199316789632` |
| d₆ | `−1453857185/822651844` |
| d₇ | `69997945/29380423` |

- θ = 0에서 `y`, θ = 1에서 `y_1`이다. 양 끝의 기울기는 `h k_1`, `h k_7`이다 (연속이고 미분도 연속).
- 4차 보간이다. 해가 4차 이하 다항식이면 걸음 안의 모든 점에서 정확하다.
- `r_5`는 받아들인 걸음에서만 쓴다 (f 호출이 늘지 않는다). `dopri5.f`는 `k_4` 저장소를 오차 벡터로 다시 쓰기 전에 `r_5`를 계산한다. 같은 방식으로 저장소를 재사용하면 `r_5`를 먼저 계산해야 한다.

### 검수 시제품

검수 에이전트가 위 식을 그대로 옮긴 시제품(스크래치, 커밋하지 않음)으로 Pleiades를 풀었다. 출판 통계와 **모든 숫자가 같았다.**

| rtol = atol | 출판 (steps / accept / #f / scd) | 시제품 |
|---|---|---|
| 10⁻⁴ | 100 / 74 / 602 / 0.50 | 100 / 74 / 602 / 0.50 |
| 10⁻⁷ | 295 / 244 / 1772 / 3.49 | 295 / 244 / 1772 / 3.49 |
| 10⁻¹⁰ | 940 / 940 / 5642 / 7.83 | 940 / 940 / 5642 / 7.83 |

같은 시제품으로 확인한 것: 한 걸음이 `R(z)`와 반올림 수준으로 같다. 밀집 출력이 `y = t⁴`에서 오차 3e-16이다. `y' = −y`의 한 걸음 밀집 출력 최대 오차가 h를 반으로 줄일 때마다 39, 36, 34배 줄었다. 목표 시각 규칙(위 2절)을 넣은 시제품의 단위 테스트 값: 시험 5의 끝 오차 1.3e-11 (91걸음), 시험 7의 최대 오차 4.7e-10 (101걸음, 매번 시각이 목표와 `==`), 시험 11과 같은 RC 식을 100개 목표로 풀었을 때 최대 오차 3.4e-11 K.

## 구현할 것

### 1. `NuriODE`: 방법 타입 `DormandPrince`

```julia
DormandPrince(; relative_tolerance = 1e-6, absolute_tolerance = 1e-9)
solve_ode(problem::ODEProblem, method::DormandPrince) -> ODESolution
```

- `DormandPrince <: ODEMethod`. export한다.
- 허용 오차 검사와 오류 메시지는 `BDF`와 같다 (`bdf_tolerance`를 그대로 쓰거나 같은 메시지를 낸다).
- `ODEProblem`의 `jacobian!`, `jacobian_pattern`은 쓰지 않는다. 주어져도 무시한다 (명시 방법이므로 야코비안이 필요 없다). docstring에 적는다.
- `solve_ode`는 초기값과 받아들인 모든 걸음을 반환한다. 마지막 시각은 `t_end`와 같다.
- docstring에 한 걸음 식, 오차 식, 걸음 크기 식, 밀집 출력 식, 출처를 쓴다.
- 주석으로 설명할 것: FSAL로 f 호출이 6번인 이유, 5차 해로 전진하는 이유(국소 외삽), PI 조절의 `facold` 항이 걸음 크기의 진동을 줄이는 이유, 거부 직후 걸음을 키우지 않는 이유.

### 2. `NuriODE`: 적분기와 밀집 출력

```julia
DormandPrinceIntegrator(problem::ODEProblem, method::DormandPrince, first_stop_s = last(problem.t_span))
advance_dopri5_to!(integrator, stop_s) -> 현재 상태 벡터
dense_output!(y, integrator, t) -> y
```

- 적분기는 상태, 시각, 다음 걸음 제안 `h`, `facold`, 직전 거부 여부, 단계 벡터, 밀집 출력 계수, 통계를 가진다. 010의 `BDFIntegrator`처럼 `mutable struct`이고 배열은 생성할 때 한 번만 만든다. 걸음마다 메모리를 할당하지 않는다 (우변이 할당하지 않으면 걸음도 0 byte).
- `first_stop_s`는 시작 간격의 `h_max`를 정한다 (`h_max = first_stop_s − t_0`).
- `advance_dopri5_to!`: `stop_s`에 정확히 도착할 때까지 걸음을 진행한다. 마지막 걸음 규칙은 위 "마지막 걸음"과 같다 (`x_end` 대신 `stop_s`).
  - 마지막 걸음 규칙으로 `h`를 바꾼 걸음(줄인 경우와 1% 이내로 늘린 경우 모두)을 받아들이면, 적분기의 시각은 `x + h`가 아니라 **`stop_s` 자체**로 둔다 (010의 BDF와 같다. `x + (stop_s − x)`는 반올림으로 한 ulp 어긋날 수 있다). `k_7`도 `stop_s`에서 계산한다.
  - **이 걸음을 받아들였으면, 다음 걸음 제안은 바꾸기 전의 제안 `h`를 유지한다.** 바꾼 걸음의 오차로 제안을 다시 계산하면 목표 시각마다 걸음이 작아지기 때문이다. 이 걸음에서도 `facold`와 거부 여부는 평소처럼 갱신한다. 이 걸음이 거부되면 평소의 거부 규칙을 쓴다.
  - `solve_ode`는 목표가 `t_end` 하나이므로 이 규칙이 결과에 영향을 주지 않는다. 그래서 `solve_ode`의 결과는 DOPRI5와 같다.
- `dense_output!`: 마지막으로 받아들인 걸음 `[t_prev, t_now]` 안의 `t`에서 위 보간을 `y`에 쓴다. 범위 밖이면 `ArgumentError("dense output time $t is outside the last step [t_prev, t_now]")`. 아직 받아들인 걸음이 없으면 `ArgumentError("dense output needs an accepted step")`.
- 적분기의 통계를 `ODEStatistics`로 돌려주는 함수를 하나 둔다 (`solve_ode`와 테스트가 쓴다).
- 파일은 주제별로 나눈다. 예: `dormand_prince_tableau.jl`(계수), `dormand_prince_start.jl`(시작 간격), `dormand_prince.jl`(걸음, 조절, 적분기, `solve_ode`), `dormand_prince_dense.jl`(밀집 출력). 주 파일 `NuriODE.jl`은 `include`와 `export`만 가진다.

### 3. `NuriSystem`: 블록 시스템과 CLI

- `simulate(system, method::DormandPrince; t_end, n_steps)`: 기록 시각마다 `advance_dopri5_to!`로 전진한다. 011의 `simulation_integrator`, `advance_simulation!` 디스패치에 메서드를 더한다 (새 파일 `simulate_dopri5.jl`). 첫 목표 시각은 `times[2]`다.
- CLI: `method = "dopri5"`. `relative_tolerance`, `absolute_tolerance` 키를 받는다 (기본값은 Julia API와 같다).
- 오류 메시지 (기존 테스트의 기대값은 검수 에이전트가 이 명세 커밋에서 이미 바꿨다):
  - `unknown method $name; available methods: euler, heun, rk4, bdf, ndf, dopri5`
  - `order`, `variable_order`를 `bdf`, `ndf`가 아닌 방법과 쓰면: `simulation key $option is only for methods bdf and ndf` (그대로)
  - `relative_tolerance`, `absolute_tolerance`를 `euler`, `heun`, `rk4`와 쓰면: `simulation key $option is only for methods bdf, ndf and dopri5`
- 예제 `examples/system/thermal_rc_dopri5.toml`: `thermal_rc_ndf.toml`과 같은 회로와 허용 오차, `method = "dopri5"`.

## 벤치마크

### 문제 정의: `benchmarks/nonstiff_problems.jl` (새 파일)

`benchmarks/matlab/ode45_nonstiff.m`과 **같은 식과 같은 값**을 쓴다. 각 문제는 이름, `ODEProblem`, 정확도 함수를 가진다.

| 이름 | 식과 초기값 | 구간 | 기준 | 정확도 |
|---|---|---|---|---|
| `kepler_e1` … `kepler_e9` (DETEST D1~D5, e = 0.1, 0.3, 0.5, 0.7, 0.9; Hull, Enright, Fellen, Sedgwick, SIAM J. Numer. Anal. 9(4), 1972, 부록 I 문제군 D) | `x'' = −x/r³`, `y'' = −y/r³`, `r = sqrt(x² + y²)`. 상태 `(x, y, x', y')`. 초기값 `(1 − e, 0, 0, sqrt((1 + e)/(1 − e)))` | [0, 20] | 정확한 해 (DETEST 부록 I의 식): `E − e sin E = t`를 Newton으로 풀고 (`E₀ = t`, 50번 반복) `x = cos E − e`, `y = sqrt(1 − e²) sin E` | `scd = −log10(max(|x − x_ref|, |y − y_ref|))` |
| `arenstorf` | Hairer–Nørsett–Wanner I, 2장 첫 절의 제한 삼체 문제 (원문을 직접 열지 못함; MATLAB `ode45`가 10⁻¹⁰에서 궤도를 약 5e-9 이내로 닫아 값을 확인함). `μ = 0.012277471`, `μ' = 1 − μ`, `D_1 = ((y_1 + μ)² + y_2²)^{3/2}`, `D_2 = ((y_1 − μ')² + y_2²)^{3/2}`. `y_1'' = y_1 + 2 y_2' − μ'(y_1 + μ)/D_1 − μ(y_1 − μ')/D_2`, `y_2'' = y_2 − 2 y_1' − μ' y_2/D_1 − μ y_2/D_2`. 초기값 `(0.994, 0, 0, −2.00158510637908252240537862224)` | [0, T], `T = 17.0652165601579625588917206249` | 주기 해: `y(T) = y(0)` | 위치 두 성분의 절대 오차 (케플러와 같은 식) |
| `pleiades` | IVP Test Set release 2.4, `report/plei.pdf` 식 (II.6.1~3). 7개 별, `m_i = i`. 상태 `(x_1…x_7, y_1…y_7, x'_1…x'_7, y'_1…y'_7)` | [0, 3] | `plei.pdf` 표 II.6.2의 앞 14개 값 | `scd = −log10(max_{i ≤ 14} |y_i − yref_i| / |yref_i|)` (문서 규약) |

- 허용 오차: `rtol = atol = 10^−(4 + m/4)`, `m = 0, 2, …, 24` (13개, 10⁻⁴ ~ 10⁻¹⁰).
- 정확한 해를 계산하는 Newton 반복은 테스트 코드가 아니라 기준값 계산이므로 고정 횟수(50)를 쓴다. 주석에 이유를 쓴다 (e = 0.9에서도 50번이면 반올림 수준으로 수렴한다).

### `benchmarks/bench_ode_dopri5.jl` (새 파일)

출력 줄은 모두 `DOPRI5`로 시작한다.

1. **Pleiades 출판 통계 (주 기준, 출처 `plei.pdf` 표 II.6.3의 DOPRI5 행).** `rtol = atol = 10⁻⁴, 10⁻⁷, 10⁻¹⁰`에서:
   - 받아들인 걸음 + 거부된 걸음 = 100, 295, 940 (**같아야 한다**)
   - 받아들인 걸음 = 74, 244, 940 (**같아야 한다**)
   - `rhs_evaluations` = 602, 1772, 5642 (**같아야 한다**)
   - `|scd − 출판값| ≤ 0.005`, 출판값 0.50, 3.49, 7.83 (출판값이 소수 둘째 자리이므로 반올림 범위)
2. **정확한 해 (케플러 5개, Arenstorf).** 13개 허용 오차 모두에서:
   - `scd ≥ −log10(tol) − 4` (오차 ≤ 10⁴ × tol). 시제품의 가장 작은 여유: `kepler_e1`의 −3.58.
   - `tol = 10⁻¹⁰`에서 `scd ≥ 7.0`. 시제품의 가장 작은 값: `kepler_e9`의 7.54.
3. **Pleiades 13개 허용 오차:** 같은 두 조건 (시제품 여유 −3.63 ~ −2.17, 10⁻¹⁰에서 7.83).
4. 각 줄에 문제, 허용 오차, scd, 받아들인 걸음, 거부된 걸음, f 호출 수를 출력한다.

### `benchmarks/compare/nonstiff_work_precision.jl` (새 파일)

- 사용: `julia --project=. benchmarks/compare/nonstiff_work_precision.jl <output.csv>`
- 위 7개 문제 × 13개 허용 오차를 `DormandPrince`로 풀어 CSV를 쓴다. 형식은 MATLAB 쪽과 같다:
  `problem,solver,rtol,atol,scd,nsteps,nfailed,nfevals,time_s` (`solver = dopri5`, `nsteps` = 받아들인 걸음, `nfailed` = 거부된 걸음, `nfevals` = f 호출 수).
- 시간은 `docs/timing-method.md`의 1단계다: 한 번의 풀이가 0.1 s보다 짧으면 묶어서 0.1 s 이상으로 만든다. 묶음을 7번 재고 처음 2번을 버린 뒤 5번의 평균을 묶음 크기로 나눈다 [s]. 첫 실행(JIT)은 재기 전에 한 번 한다.
- 끝에 문제마다 같은 정확도의 시간 비(`benchmarks/data/ode45_nonstiff.csv` 대비)의 중앙값과 최댓값을 출력한다. 오류를 던지지 않는다.
- 이 스크립트는 `benchmarks/compare/alternating_timing.jl nonstiff`가 회차마다 부른다 (검수 에이전트가 이 명세 커밋에서 이미 만들었다).

## 단위 테스트 (`packages/NuriODE/test/`)

1. **계수:** `Σ b = 1`, 각 행 `Σ_j a_ij = c_i`, `Σ e = 0`이 상대 차이 `< 1e-14`.
2. **한 걸음:** `y' = λ y`, `y(0) = 1`에서 한 걸음 함수를 `h = 1`, `λ = −0.5, −1, −2`로 한 번 부른 결과가 `R(z)`와 절대 차이 `< 1e-14`. (한 걸음 함수를 테스트에서 직접 부를 수 있게 만든다. 공개하지 않아도 된다.)
3. **다항식:** `y' = 4 t³`, `y(0.3) = 0.3⁴`, `h = 0.7` 한 걸음: 끝값과 `θ = 0, 0.05, …, 1`의 밀집 출력이 `t⁴`과 절대 차이 `< 1e-14`.
4. **밀집 출력의 차수:** `y' = −y`, `y(0) = 1`, 한 걸음 `h = 0.4, 0.2, 0.1, 0.05`: `θ = 0, 0.01, …, 1`의 최대 오차가 h를 반으로 줄일 때마다 24배 이상 줄어든다 (시제품 39, 36, 34배).
5. **수렴과 재현:** `y' = −y`, `t ∈ [0, 10]`, `rtol = 1e-8`, `atol = 1e-10`: 끝 오차 `< 1e-7`. 두 번 푼 `ODESolution`이 `==`.
6. **통계:** 5의 풀이에서 `rhs_evaluations == 2 + 6 (steps + failed_steps)`, 야코비안·LU·선형 풀이 횟수는 0.
7. **목표 시각:** 5의 문제를 `advance_dopri5_to!`로 `t = 1, 2, …, 10`에 차례로 전진한다. 매번 적분기의 시각이 목표와 `==`이고, 상태와 `exp(−t)`의 차이가 `< 1e-7`.
8. **밀집 출력 범위:** 7의 적분기에서 마지막 걸음 밖의 시각과 걸음 전의 적분기에 `dense_output!`를 부르면 위 메시지의 `ArgumentError`.
9. **오류:** `DormandPrince(relative_tolerance = 0)` 등 인자 오류가 `BDF`와 같은 메시지를 낸다.
10. **메모리:** 할당하지 않는 우변(예: `y' = −y`의 제자리 함수)으로 만든 적분기에서, 한 번 데운 뒤 `advance_dopri5_to!`의 할당이 0 byte (함수 안에서 `@allocated`로 잰다).

## 단위 테스트 (`packages/NuriSystem/test/`, 루트 `test/`)

11. **블록 시스템과 CLI:** `thermal_rc_dopri5.toml`을 `run_case`로 실행한 결과가 Julia API `simulate(..., DormandPrince(relative_tolerance = 1e-8, absolute_tolerance = 1e-10); t_end = 1.0, n_steps = 100)`와 `==`. 해석해 `T(t) = 300 + 100 e^(−2t)`와의 최대 오차 `< 1e-4` K.
12. **CLI 오류:** `dopri5`와 `order` 또는 `variable_order`를 함께 쓰면 `simulation key $key is only for methods bdf and ndf`. `rk4`와 허용 오차 키를 쓰면 위 새 메시지. 알 수 없는 방법은 위 새 메시지.
13. 루트 `test/runtests.jl`: CLI로 `thermal_rc_dopri5.toml`을 실행하면 종료 코드 0이고 출력에 `room:1 = `이 있다.

## 검수 에이전트가 이 명세 커밋에서 이미 한 일

- `benchmarks/matlab/ode45_nonstiff.m`, `benchmarks/data/ode45_nonstiff.csv`, `benchmarks/data/ode45_nonstiff_info.txt` (MATLAB R2026a, 2026-11-25).
- `benchmarks/compare/alternating_timing.jl` (번갈아 측정과 판정, `docs/timing-method.md`).
- `docs/timing-method.md` (측정 규칙과 이유).
- `packages/NuriSystem/test/bdf_simulation.jl`의 오류 메시지 기대값을 3절의 새 메시지로 바꿨다.
- `docs/benchmarks.md`에 이 작업의 벤치마크를 추가했다. `ROADMAP.md`의 014~017 행을 썼다.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 패키지마다 단독 `Pkg.test()`와 루트 `Pkg.test()`가 통과한다 (검수 에이전트가 실행한다; 구현 에이전트는 샌드박스 방법으로 전체 테스트를 실행한다). 기존 `@test`를 삭제하거나 약하게 만들지 않는다.
2. `benchmarks/run.jl`이 통과한다. 출력에서 `Test Summary`와 그 다음 줄, `DOPRI5`로 시작하는 줄을 뺀 나머지가 이 작업 전과 문자 단위로 같다.
3. `examples/`의 기존 케이스 파일 10개의 CLI 출력이 이 작업 전과 문자 단위로 같다.
4. 벤치마크와 단위 테스트 1~13을 만족한다. 특히 Pleiades의 걸음 수와 f 호출 수가 출판 통계와 **같다.**
5. **속도:** 검수 에이전트가 `julia --project=. benchmarks/compare/alternating_timing.jl nonstiff 10`을 실행한다. 모든 점에서 10회차 시간 비(Nuri ÷ `ode45`)의 중앙값이 1.0 이하이면 합격이다 (`docs/timing-method.md`). 시제품의 한 회차 측정: 문제별 최댓값 0.09 ~ 0.19.
6. `test/cleanup.jl`의 규칙 검사를 새 파일도 통과한다. 새 코드는 `AGENTS.md`의 코드 규칙을 모두 따른다.
7. `docs/reports/014-dormand-prince.md`가 있다. 보고서는 Pleiades 통계 비교 표, 7개 문제의 scd 표, `nonstiff_work_precision.jl`의 시간 비 표를 포함한다.

## 참고 (판정에 쓰지 않음)

- 같은 허용 오차에서 DOPRI5는 `ode45`보다 scd가 평균 약 0.4~1.0 낮다 (시제품). 오차 노름이 다르기 때문이다: DOPRI5는 RMS 노름, `ode45`는 최대 노름이다. 그래서 정확도는 같은 허용 오차가 아니라 정확한 해와 출판 통계로 판정하고, 속도는 같은 정확도에서 비교한다.
- 같은 정확도의 f 호출 수 비(Nuri ÷ `ode45`)는 시제품에서 0.98 ~ 1.12였다. `alternating_timing.jl`이 함께 보고한다.

## 범위 밖

- 이벤트 처리 (015). 이 작업은 밀집 출력까지만 만든다.
- DOPRI5의 강성 감지(NSTIFF), 사용자 지정 `h_max`·초기 간격, 성분별 허용 오차.
- `ode45`와 같은 최대 노름이나 다른 걸음 조절. 고차 방법(DOP853), Adams 방법.
- BDF·NDF 코드의 변경.
