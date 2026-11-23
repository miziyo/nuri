# 011 — 가변 차수 BDF와 큰 희소 문제 (띠 행렬 LU)

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/tasks/010-bdf-fixed-order.md`를 읽는다. 이 명세는 010의 BDF를 고친다. 이 명세에 쓰지 않은 010의 규칙은 그대로 둔다.

## 목표

1. BDF가 **계산하는 동안 걸음마다 차수(1~최고 차수)를 스스로 고른다** (가변 차수). `ode15s`와 같은 방식이다. 고정 차수도 선택할 수 있다.
2. 걸음 크기와 차수를 정하는 규칙을 `ode15s`의 규칙으로 바꾼다 (아래 5절).
3. 사용자가 **야코비안의 희소 구조**(`jacobian_pattern`, MATLAB의 `JPattern`)를 주면 다음을 쓴다.
   - RCM 재정렬로 띠폭을 줄인다.
   - 띠 행렬 LU로 Newton 행렬을 분해한다.
   - 열 묶음(column coloring)으로 차분 야코비안의 `f` 평가 횟수를 줄인다.
4. 큰 강성 문제 두 개(MEDAKZO 400개 미지수, 2D 열전도 100~10,000개 미지수)를 풀고 MATLAB `ode15s`(JPattern 사용)와 **정확도와 속도를 모두** 비교한다.

이 작업의 의도는 2026-11-23 사용자 인터뷰와 결정으로 정했다.
- 상용 도구(`ode15s`)와 같은 기능을 갖추고, 같은 정확도에서 더 빠르다.
- 정확도와 속도를 모두 합격 기준으로 쓴다. 기준은 엄격하게 둔다.
- 가변 차수를 포함한다 ("예, 가변 차수 포함"). 차수 선택 규칙을 먼저 개선해 기존 정확도 기준(−0.1)을 지킨다 ("권장으로 진행").
- 2D 열전도의 정확도는 같은 정확도의 속도 기준으로 판정한다 ("1: 같은 정확도 속도 기준").
- NDF는 012, 블록 시스템 경로의 속도는 013이다.

## 배경

### 가변 차수

- 해가 부드러운 구간에서는 높은 차수가 유리하다. 큰 걸음으로도 오차가 작다.
- 해가 급하게 바뀌는 구간이나 시작 직후에는 낮은 차수가 유리하다. 높은 차수는 안정 영역이 좁고 과거 값이 부족하다.
- 걸음마다 차수 q−1, q, q+1의 국소 오차를 추정하고, 가장 큰 걸음을 허용하는 차수를 고른다.
- 차수 p의 오차 추정에는 등간격 과거 값의 (p+1)차 후진 차분 `∇^{p+1} x`를 쓴다. `∇x_n = x_n − x_{n−1}`, `∇^{m} x_n = ∇^{m−1} x_n − ∇^{m−1} x_{n−1}`이다. BDF 오차 상수는 `1/(p+1)`이다.

### 띠 행렬 LU와 RCM

- 야코비안의 0이 아닌 원소가 대각선 근처의 띠 안에만 있으면 띠 밖은 분해해도 0으로 남는다. 아래 띠폭 `kl`, 위 띠폭 `ku`의 N×N 행렬의 분해는 O(N·kl·(kl+ku)), 풀이는 O(N·(2kl+ku))다. 밀집 LU의 O(N³), O(N²)보다 훨씬 작다.
- 미지수 번호가 흩어져 있으면 띠가 넓다. RCM(역 Cuthill–McKee) 재정렬은 연결된 미지수끼리 가까운 번호를 주어 띠폭을 줄인다. 예: 2D 열전도 30×30 격자의 번호를 섞으면 띠폭이 890이지만 RCM 후에는 30이다.
- 부분 피벗팅의 행 교환은 위 띠폭을 최대 `kl + ku`까지 늘린다. 저장 공간은 LAPACK `gbtrf`처럼 `2kl + ku + 1`행을 둔다.

### 열 묶음 차분 야코비안

- 두 열 j₁, j₂가 같은 행에 0이 아닌 원소를 갖지 않으면 두 성분을 동시에 교란해도 각 행의 차분은 한 열에서만 온다. 그래서 한 번의 `f` 평가로 두 열을 함께 구한다.
- 이런 열을 묶는 일은 그래프 색칠이다 (Curtis–Powell–Reid). 2D 5점 차분이면 7묶음이다 (검수 시제품). 묶지 않으면 10,000번이다.
- 같은 묶음의 다른 열은 그 행에 영향을 주지 않으므로, 결과는 열마다 따로 교란한 차분과 비트 단위로 같다.

## 구현할 것

### 1. `NuriCore`: 띠 행렬 LU (`banded_lu.jl`)

```julia
BandedLUFactorization                 # 공개 타입
banded_lu_factorize(matrix, lower_bandwidth, upper_bandwidth) -> BandedLUFactorization
banded_lu_solve(factorization, right_hand_side) -> Vector{Float64}
```

- 저장 방식은 LAPACK `gbtrf`와 같다: `(2kl + ku + 1) × N` 배열에서 `A[i, j]`는 `ab[kl + ku + 1 + i − j, j]`에 있다. 위쪽 `kl`행은 행 교환으로 생기는 채움(fill-in) 자리다.
- 분해는 부분 피벗팅을 하는 비블록 `gbtf2` 알고리즘이다. 열 j에서 행 `j … min(N, j+kl)` 중 절댓값이 가장 큰 원소를 피벗으로 고른다 (같으면 위쪽 행). 행 교환 순서는 LAPACK과 같아야 한다 (단위 테스트 1).
- 분해하면서 U의 **실제 위 띠폭** `upper_fill = max_j (ju_j − j)`를 기록한다 (`ju_j`는 j번째 단계까지 행 교환이 닿은 가장 먼 열, `gbtf2`의 `ju`). 행 교환이 없으면 `ku`다. 후진 대입은 이 폭만 돈다. 이 최적화로 10,000개 미지수 열전도의 시간이 약 40% 줄었다 (검수 시제품).
- 입력: `matrix`는 N×N `AbstractMatrix`다 (밀집 또는 `SparseMatrixCSC`). 띠 밖의 0이 아닌 원소가 있으면 `ArgumentError("matrix has an entry outside the band")`.
- 입력 행렬과 우변을 바꾸지 않는다. 정사각이 아니면 `ArgumentError("A must be square")`. 띠폭이 음수이거나 정수가 아니면 `ArgumentError`. 피벗이 0이면 `ArgumentError("singular matrix at pivot column $column")` (밀집 LU와 같은 메시지).
- 호출자가 준비한 저장 배열을 덮어써 분해하는 내부 함수 `factorize_banded_lu!`와 내부 풀이 `banded_lu_solve!`를 둔다 (`NuriODE`가 쓴다, 010의 `factorize_lu!`·`lu_solve!`와 같은 역할).
- docstring에 계산량을 쓴다: 분해 O(N·kl·(kl+ku)), 풀이 O(N·(2kl+ku)).

### 2. `NuriCore`: 재정렬과 열 묶음 (`sparsity_pattern.jl`)

```julia
reverse_cuthill_mckee(pattern) -> Vector{Int}
matrix_bandwidths(pattern, permutation) -> (lower_bandwidth, upper_bandwidth)
column_coloring(pattern) -> Vector{Int}
```

`pattern`은 N×N `SparseMatrixCSC`다. 저장된 원소의 위치가 구조다 (값이 0이어도 구조로 본다).

**RCM** (결과가 결정적이어야 한다):
1. 무방향 그래프를 만든다: `i ≠ j`이고 `(i, j)`나 `(j, i)`가 구조에 있으면 i와 j를 잇는다. 차수 = 이웃 수.
2. 방문하지 않은 정점이 남아 있는 동안: 방문하지 않은 정점 중 차수가 가장 작은 것(같으면 번호가 작은 것)에서 너비 우선 탐색을 시작한다.
3. 큐에서 정점 v를 꺼내 순서 목록에 넣는다. v의 방문하지 않은 이웃을 (차수, 번호) 순으로 정렬해 방문 표시하고 큐에 넣는다.
4. 끝나면 순서 목록 전체를 뒤집는다. 반환값 `permutation[k]`는 새 순서 k번째에 오는 원래 번호다.

**띠폭:** `pos[permutation[k]] = k`일 때, 구조의 모든 `(i, j)`에 대해 `kl = max(pos[i] − pos[j])`, `ku = max(pos[j] − pos[i])`. 대각을 포함하므로 둘 다 0 이상이다.

**열 묶음** (탐욕 색칠, 결정적): 열 1부터 N까지 차례로, 그 열과 같은 행에 구조 원소를 가진 앞선 열들이 쓰지 않은 가장 작은 색(1부터)을 준다. 반환값은 열마다의 색 번호다.

### 3. `NuriCore`: 희소 차분 야코비안 (`finite_difference.jl`)

```julia
finite_difference_jacobian!(jacobian::SparseMatrixCSC, residual, x, residual_at_x, colors; floor = 1.0)
```

- 색마다 한 번, 그 색의 모든 열 j를 `h_j = sqrt(eps(Float64)) · max(|x_j|, floor_j)`만큼 함께 교란하고 `residual`을 한 번 평가한다.
- 구조의 모든 `(i, j)`에 `J[i, j] = (r(x_교란)_i − residual_at_x_i) / h_j`를 쓴다. `jacobian`의 구조(`colptr`, `rowval`)를 바꾸지 않는다.
- `colors`가 같은 행을 공유하는 두 열에 같은 색을 주면 `ArgumentError`.
- 결과는 같은 구조 위치에서 밀집 `finite_difference_jacobian`(같은 `floor`)의 값과 `==`로 같다 (단위 테스트 3).

### 4. `NuriODE`: 문제와 방법의 새 인자

```julia
ODEProblem(rhs!, x0, t_span; jacobian! = nothing, jacobian_pattern = nothing)
BDF(; order = 5, variable_order = true, relative_tolerance = 1e-6, absolute_tolerance = 1e-9)
```

- `variable_order = true`(기본): `order`는 **최고 차수**다. 차수는 1에서 시작해 5절의 규칙으로 바뀐다.
- `variable_order = false`: 010처럼 과거 값이 쌓이는 동안만 차수를 올리고 그 뒤에는 `order`를 유지한다. 걸음 크기 규칙은 5절을 따른다.
- `variable_order`가 `Bool`이 아니면 `ArgumentError("variable_order must be true or false")`.
- `jacobian_pattern`은 N×N `SparseMatrixCSC`다 (N = 상태 수). 크기가 다르면 `ArgumentError("jacobian_pattern must be an N×N sparse matrix")`. 대각은 자동으로 구조에 넣는다 (Newton 행렬에 필요하다). 입력 행렬은 바꾸지 않는다.
- `jacobian_pattern`이 있고 `jacobian!`도 있으면, `jacobian!(J, x, t)`의 `J`는 그 구조(대각 포함)를 가진 `SparseMatrixCSC{Float64, Int}`다. 호출 전에 값을 0으로 채운다. 호출 후 구조가 바뀌었으면 `ArgumentError("jacobian! must keep the jacobian_pattern structure")`.
- docstring에 두 인자의 뜻과 수식을 쓴다.

### 5. `NuriODE`: BDF 걸음과 차수 규칙 (010의 5절을 고친다)

**검수 시제품과 같은 결과를 내도록 아래 순서와 상수를 그대로** 구현한다. 시제품은 MATLAB R2026a `ode15s.m`의 BDF 걸음·차수 규칙을 확인하고 만들었다 (`nconhk >= k+2`, 증가할 때만 바꿈, 연속 실패에서 반으로 줄임). 바뀐 곳만 쓴다. 나머지(계수, 시작 간격, 단순 Newton, 야코비안 재계산, 도착 맞추기, 간격 하한)는 010과 같다.

**기호.** 최고 차수 `k = method.order`. 현재 차수 `q`(적분기 상태로 저장). `history`는 최대 **`k + 2`개**(010은 `k + 1`개). `failures_this_step`은 이번 걸음에서 오차 검사에 실패한 횟수.

**A. 과거 값 재보간 (010과 다름).** 간격을 `h`에서 `r h`로 바꿀 때, **최근 `q + 1`개 점만** 지나는 q차 다항식(마디 `0, −1, …, −q`)으로 `history`의 모든 점(마디 `0, −r, −2r, …`)을 다시 계산한다. 이때의 q는 바꾼 뒤의 차수다.
- 이유를 주석에 쓴다: 모든 과거 점을 쓰는 고차 다항식으로 `r = 10`까지 외삽하면 값이 크게 틀린다. 검수 시제품에서 이 때문에 MEDAKZO의 실패 걸음이 수백 번 생겼다.
- 차수 이상의 점(`q + 2`번째부터)은 이 다항식의 값이 되므로 고차 차분 추정에 쓸 수 없다. 그래서 차수 올림은 같은 간격으로 `q + 2`걸음을 간 뒤에만 본다 (C).

**B. 차수 (걸음 시작).** `variable_order`이면 `q = min(q, history 개수 − 1)`, 아니면 `q = min(k, history 개수 − 1)`. 처음 `q = 1`.

**C. 받아들인 뒤 (010의 9·10단계를 바꾼다).**
1. `t += h`, `history` 앞에 `x`를 넣고 `k + 2`개를 넘으면 마지막을 버린다. 야코비안을 "이전 것"으로 표시한다. `steps_at_h += 1`, `steps += 1`, `failures_this_step = 0`.
2. `steps_at_h >= q + 2`일 때만 다음을 한다. 가중치 `w`는 오차 검사(8단계)의 것을 그대로 쓴다.
   - `r = (err > 0) ? min(10, 1 / (1.2 err^(1/(q+1)))) : 10`, `q_new = q`.
   - `variable_order`이고 `q > 1`이면: `e₋ = ‖∇^q x_{n+1}‖_w / q` (`history`의 1 … q+1번째 점), `r₋ = (e₋ > 0) ? min(10, 1/(1.3 e₋^(1/q))) : 10`. `r₋ > r`이면 `r = r₋`, `q_new = q − 1`.
   - `variable_order`이고 `q < k`이고 `history`가 `q + 3`개 이상이면: `e₊ = ‖∇^{q+2} x_{n+1}‖_w / (q+2)` (1 … q+3번째 점), `r₊ = (e₊ > 0) ? min(10, 1/(1.4 e₊^(1/(q+2)))) : 10`. `r₊ > r`이면 `r = r₊`, `q_new = q + 1`.
   - `r > 1`이면: `q = q_new`, 재보간(A, 새 q)하고 `h *= r`, `steps_at_h = 0`. **`r <= 1`이면 걸음도 차수도 바꾸지 않는다** (`ode15s`는 걸음이 커질 때만 차수를 바꾼다).
3. 010의 `steps_at_h >= q + 1`과 `r >= 1.2` 조건은 없앤다.

**D. 오차 검사 실패 (010의 8단계를 바꾼다).** `err > 1`이면 `failed_steps += 1` 후:
- `failures_this_step == 0`이면:
  - `r = max(0.1, 0.833 err^(−1/(q+1)))`.
  - `variable_order`이고 `q > 1`이면: 거부한 `x`와 `history`의 1 … q번째 점으로 `e₋ = ‖∇^q‖_w / q`, `r₋ = (e₋ > 0) ? max(0.1, 0.769 e₋^(−1/q)) : 1`. `r₋ > r`이면 `r = min(1, r₋)`, `q = q − 1` (차수를 낮출 때는 걸음을 키우지 않는다).
- 아니면 `r = 0.5`.
- `failures_this_step += 1`. 재보간(A, 현재 q)하고 `h *= r`, `steps_at_h = 0`. 같은 시각에서 다시 시도한다.

Newton 실패(010의 7단계)는 그대로다. `failures_this_step`을 바꾸지 않는다.

**주석으로 설명할 것.** 세 차수의 오차 추정식과 안전 계수 1.2·1.3·1.4의 뜻(차수를 바꾸는 쪽에 더 큰 여유를 두어 불필요한 변경을 막는다), `q + 2`걸음을 기다리는 이유(A), 연속 실패에서 반으로 줄이는 이유(같은 걸음의 오차 추정이 이미 믿을 수 없다).

### 6. `NuriODE`: Newton 행렬의 두 저장 방식

야코비안 저장, Newton 행렬 `M = a₀ I − h J`의 조립·분해·풀이를 **타입으로 나누고 다중 디스패치로 고른다**.

| 경우 | 저장 | 분해 | 차분 야코비안 |
|---|---|---|---|
| `jacobian_pattern = nothing` | 밀집 N×N | `factorize_lu!` | 010과 같음 (N번 평가) |
| 구조 있음, `2kl + ku + 1 < N` | `J`: 희소(원래 번호), `M`: 띠(RCM 번호) | `factorize_banded_lu!` | 열 묶음 (색 수만큼 평가) |
| 구조 있음, `2kl + ku + 1 >= N` | `J`: 희소, `M`: 밀집 | `factorize_lu!` | 열 묶음 |

- 구조가 있으면 풀이를 시작할 때 한 번: 대각을 넣은 구조 → RCM → 띠폭 → 열 묶음(원래 번호의 구조로)을 계산한다.
- 띠 경우의 조립: `J`의 모든 구조 원소 `(i, j, v)`에 대해 `M[pos[i], pos[j]] = −h v`, 그리고 대각에 `a₀`를 더한다. 풀이: 우변을 RCM 순서로 옮기고, 띠 풀이 후 원래 순서로 되돌린다. 순서 변환용 배열은 미리 만든다.
- 통계는 010과 같다. 열 묶음 차분의 `f` 평가(기준값 1번 + 색 수)도 `rhs_evaluations`에 센다.
- 반복문 안에서 배열을 새로 만들지 않는다. 걸음마다 필요한 배열은 적분기를 만들 때 한 번 만든다.

### 7. CLI (케이스 파일)

```toml
[simulation]
method = "bdf"
variable_order = false    # 선택, 기본 true
```

- `variable_order`도 `bdf` 전용 키다. 다른 방법과 함께 쓰면 010과 같은 `ArgumentError("simulation key variable_order is only for method bdf")`.
- `jacobian_pattern`은 CLI 키로 만들지 않는다. 블록 시스템의 야코비안 구조는 블록 연결에서 자동으로 구해야 하며, 이는 013(블록 시스템 경로의 속도)에서 다룬다.
- 기존 예제 `thermal_rc_bdf.toml`의 출력은 기본값이 가변 차수로 바뀌어 달라진다. 이것만 허용한다.

## 벤치마크

### 공통: `benchmarks/large_stiff_problems.jl`

벤치마크와 비교 스크립트가 함께 쓰는 문제 정의다. 이름 있는 도우미 함수로 쓰고 출처를 주석에 쓴다.

**MEDAKZO** (Test Set for IVP Solvers release 2.4, `src/problems/medakzo.f`, `report/medakzo.pdf`).
- `neqn = 400`, `N = 200`, `k = 100`, `c = 4`, `dzeta = 1/N`. 식은 `benchmarks/matlab/ode15s_large_problems.m`의 `medakzo_rhs`와 같다 (`medakzo.f`의 `feval`). `phi = 2` (`t <= 5`), `phi = 0` (`t > 5`).
- 초기값: 홀수 성분 0, 짝수 성분 1. 구간 [0, 20].
- `ode15s`와 같게 **[0, 5]와 [5, 20]을 차례로 푼다** (불연속). 통계는 두 구간의 합이다.
- `jacobian_pattern`: `|i − j| <= 2`인 모든 원소 (MATLAB 스크립트의 `spdiags(ones(neqn,5), -2:2, …)`와 같다).
- 기준해 (`solut`, 성분 79, 80, 133, 134, 171, 172, 199, 200): `0.2339942217046434e-003`, `−0.1127916494884468e-141`, `0.3576835958481664e-003`, `0.5931668289615909e-108`, `0.3085949832350532e-003`, `0.6193143746524996e-046`, `0.1173741304462833e-003`, `0.6190822732534586e-005`.
- 정확도: 문서 규약대로 **절대** 오차. `scd = −log10(max_i |y_i − yref_i|)` (위 8개 성분).
- 허용 오차: `rtol = 10^−(4 + m/8)`, `m = 0 … 40`, `atol = rtol`.

**2D 열전도** (해석해).
- 단위 정사각형, 경계 온도 0, 내부 `n × n` 격자, 간격 `h = 1/(n+1)`, 5점 차분 `du/dt = Δ_h u`. 번호는 `i + (j−1) n` (i: x 방향).
- 초기값 `u0 = sin(π x) sin(π y)`는 이산 라플라시안의 고유벡터다. 해: `u(t) = u0 exp(−λ t)`, `λ = (8/h²) sin²(π h/2)`. `t_end = 0.1`.
- `jacobian_pattern`: 5점 차분의 구조.
- 정확도: 모든 성분의 상대 오차. `scd = −log10(max_i |u_i − u_exact,i| / |u_exact,i|)`.
- 크기 `n = 10, 20, 30, 50, 70, 100` (미지수 100 ~ 10,000). 허용 오차 `rtol = 10^−(4 + m/2)`, `atol = rtol`. 벤치마크는 `m = 0 … 8`, 비교 스크립트는 `m = 0 … 10`.

`ode15s`의 값은 `benchmarks/data/ode15s_large_problems.csv`에서 읽는다 (`benchmarks/matlab/ode15s_large_problems.m`, MATLAB R2026a, JPattern 사용, 수치 야코비안). 열: `problem,size,variant,rtol,atol,scd,mescd,nsteps,nfailed,nfevals,npds,ndecomps,nsolves,time_s`.

### `benchmarks/bench_ode_bdf.jl` (바꾼다)

- 벤치마크 2(IVP Test Set)를 두 설정으로 실행한다: `BDF()`(가변 차수)와 `BDF(variable_order = false)`(고정 5차). **두 설정 모두** 010의 합격 기준(문제마다 평균 `−0.1` 이상, 최악 `−2.0` 이상)을 만족한다.
- 시제품 값 (평균 / 최악, `ode15s` NDF 대비):

| 문제 | 가변 차수 | 고정 5차 |
|---|---|---|
| VDPOL | +0.12 / −1.23 | +0.43 / −0.64 |
| ROBER | +0.08 / −1.66 | +0.24 / −1.57 |
| HIRES | −0.005 / −0.72 | +0.18 / −0.74 |

- HIRES 가변 차수의 여유가 0.095로 작다. 구현이 시제품과 다르면 이 기준에서 먼저 드러난다.
- 출력 줄은 010처럼 `BDF`로 시작한다. 두 설정을 구별하는 말(예: `variable`, `fixed`)을 넣는다.
- 벤치마크 1(Prothero–Robinson)과 3(블록 시스템)은 그대로다.

### `benchmarks/bench_ode_large.jl` (새 파일)

- 이 파일 이름은 기존 파일 사이에 들어간다. **새 출력 줄은 모두 `BDF large`로 시작한다.**
- 기본 `BDF`(가변 차수)와 `jacobian_pattern`을 쓴다.

**벤치마크 4 — MEDAKZO, 같은 허용 오차의 정확도.** 41개 허용 오차 전체에서 `scd(Nuri) − scd(ode15s)`의 평균 `−0.1` 이상, 최악 `−2.0` 이상. 시제품: 평균 −0.003, 최악 −0.85.

**벤치마크 5 — 2D 열전도, 같은 허용 오차의 정확도.** 크기마다 9개 허용 오차에서 평균 `−0.3` 이상, 최악 `−2.0` 이상 (2026-11-23 사용자 결정). 시제품: 평균 −0.22 ~ −0.25, 최악 −1.16.
- 이 문제는 20~60걸음으로 끝나므로 허용 오차를 조금 바꿔도 scd가 ±1 흔들린다. `ode15s`도 `rtol = 3.16e-6`에서 5.85, `1e-6`에서 5.32다. 그래서 평균 기준을 쓰고, 속도는 같은 정확도에서 비교한다 (비교 스크립트).

**벤치마크 6 — 띠폭.** RCM 후의 띠폭: MEDAKZO `kl = ku = 2`, 2D 열전도 `kl = ku = n`. 열 묶음의 색 수: MEDAKZO 5 이하, 2D 열전도 9 이하 (시제품의 탐욕 색칠: 5, 모든 크기에서 7).

출력: 문제(와 크기)마다 평균·최악 차이, 그리고 `rtol = 10⁻⁴, 10⁻⁶, 10⁻⁸`의 scd와 통계.

### `benchmarks/compare/large_work_precision.jl` (새 파일, 벤치마크 실행기에 넣지 않는다)

- 위 두 문제의 모든 허용 오차에서 기본 `BDF`로 풀고, `ode15s` CSV와 같은 열을 `benchmarks/data/nuri_bdf_large_problems.csv`에 쓴다. `variant` 열은 `nuri_bdf`다.
- **시간 측정** (010과 같다): 한 번 실행해 컴파일한 뒤 10번 실행하고, 최대와 최소를 버린 8개의 중앙값 [s]. MEDAKZO는 두 구간을 합한 시간이다.
- **같은 정확도의 시간 비:** 문제(와 크기)마다, `ode15s`의 각 점 `(scd_o, time_o)`에 대해 Nuri 점들을 scd 순으로 정렬하고 `log(time)`을 scd에 대해 선형 보간해 `time_n(scd_o)`를 구한다. Nuri의 scd 범위 밖의 점은 건너뛴다. 비 `time_n / time_o`의 개수, 중앙값, 최댓값을 출력한다.
- **속도 합격 기준 (검수 에이전트가 판정한다):** 모든 문제와 크기에서 시간 비의 최댓값 `< 1.0`. 시제품 (최댓값): MEDAKZO 0.39, 열전도 100: 0.19, 900: 0.24, 2,500: 0.42, 4,900: 0.68, 10,000: 0.91.
- 이 스크립트는 오류를 던지지 않는다. 기준을 넘는 경우에도 끝까지 실행하고 결과를 출력한다.

### `benchmarks/compare/ivp_work_precision.jl` (바꾼다)

- 두 설정을 모두 기록한다: `variant = nuri_bdf`(가변 차수), `nuri_bdf5`(고정 5차).

## 단위 테스트

1. **띠 LU** (`NuriCore`): 무작위 띠 행렬(대각을 0.01배로 줄여 행 교환을 강제한다; `(N, kl, ku) = (40, 3, 1), (40, 1, 4), (60, 5, 5)`, 고정 시드)에서 풀이가 `lu_solve`와 상대 차이 `< 1e-10`이고, 행 교환 순서가 `LinearAlgebra.lu(A).p`와 같다. 행 교환이 없는 대각 우세 행렬에서 `upper_fill == ku`. 한 분해로 우변 3개. 입력이 바뀌지 않는다. 오류 3가지(정사각 아님, 띠 밖 원소, 0인 피벗)의 `ArgumentError`와 메시지.
2. **RCM과 띠폭**: 2D 열전도 `n = 10, 30`의 번호를 `k ↦ (7k mod N) + 1`(`k = 0 … N−1`)로 섞은 구조에서 RCM 후 `kl, ku <= n`. 같은 입력에서 결과가 `==`로 같다. 연결 성분이 둘인 그래프와 대각만 있는 구조도 처리한다.
3. **열 묶음과 희소 차분**: 같은 행을 공유하는 두 열의 색이 다르다. 2D 5점 구조의 색 수 `<= 9`. 희소 차분 야코비안이 구조 위치에서 밀집 차분과 `==`. 잘못된 색은 `ArgumentError`.
4. **차수 선택**: `y' = −y` (`rtol = 1e-8`)를 가변 차수로 풀면 최고 차수 5에 도달한다 (적분기의 `q`를 내부에서 확인한다). `BDF(order = 2)`이면 2를 넘지 않는다. 같은 문제를 두 번 풀면 결과가 `==`.
5. **재보간 (A)**: q차 이하의 다항식으로 만든 과거 값을 `r = 0.3, 2.5, 10`으로 재보간하면 모든 점이 상대 차이 `< 1e-12`로 정확하다 (점이 `q + 1`개보다 많아도).
6. **띠 경로와 밀집 경로**: 2D 열전도 `n = 10`(`rtol = 1e-6`)을 `jacobian_pattern` 있이/없이 풀면 끝 값의 상대 차이 `< 1e-8`이다. 구조가 있으면 `rhs_evaluations`가 더 작다. (두 경로의 LU는 반올림 순서가 달라 걸음 수까지 같다고 요구하지 않는다.)
7. **해석 야코비안과 구조**: 2D 열전도 `n = 10`을 구조 + 해석 `jacobian!`(5점 차분의 상수 행렬)으로 풀면 구조 + 차분과 끝 값의 상대 차이 `< 1e-8`. `jacobian!`이 구조 밖 원소를 쓰면 `ArgumentError`.
8. **오류**: `variable_order = 1`, 크기가 다른 `jacobian_pattern`, 희소가 아닌 `jacobian_pattern`.
9. **케이스 파일**: `variable_order = false`인 케이스를 `run_case`로 실행한 결과가 Julia API의 `BDF(variable_order = false)` 결과와 `==`. `variable_order`를 `rk4`와 함께 쓰면 오류.

## 검수 에이전트가 이 명세 커밋에서 이미 한 일

- `NuriCore`, `NuriODE`, 루트 `Project.toml`의 `[deps]`에 표준 라이브러리 `SparseArrays`를 추가하고 `Pkg.resolve()`를 실행했다.
- `ROADMAP.md`: 011~013 작업 표를 고쳤다 (011 희소·가변 차수, 012 NDF, 013 블록 속도, OpenModelica 비교는 그 뒤).
- `docs/benchmarks.md`: MEDAKZO, 2D 열전도, `ode15s` 큰 문제 결과를 추가했다.
- `benchmarks/matlab/ode15s_large_problems.m`, `benchmarks/data/ode15s_large_problems.csv`, `benchmarks/data/ode15s_large_problems_info.txt` (이전 커밋).

## 허용 의존성

새 외부 의존성 없음. 표준 라이브러리 `SparseArrays`를 쓴다. 패키지 코드에서 `LinearAlgebra`를 쓰지 않는다 (테스트에서는 행 교환 순서 비교에 쓴다).

## 합격 기준

1. 전체 테스트가 통과한다. 기존 `@test`를 삭제하거나 약하게 만들지 않는다.
2. `benchmarks/run.jl`이 통과한다. 출력에서 `Test Summary`와 그 다음 줄, `BDF`로 시작하는 줄을 뺀 나머지가 이 작업 전과 문자 단위로 같다.
3. `examples/`의 기존 케이스 파일 중 `thermal_rc_bdf.toml`을 뺀 나머지의 CLI 출력이 이 작업 전과 문자 단위로 같다.
4. 벤치마크 1~6과 단위 테스트 1~9를 만족한다.
5. `benchmarks/compare/large_work_precision.jl`과 `ivp_work_precision.jl`이 오류 없이 실행되고 CSV를 쓴다. 같은 정확도의 시간 비 최댓값이 모든 문제와 크기에서 `1.0` 미만이다 (검수 에이전트가 같은 컴퓨터에서 다시 측정해 판정한다).
6. `test/cleanup.jl`의 규칙 검사를 새 파일도 통과한다. 새 코드는 `AGENTS.md`의 코드 규칙을 모두 따른다. 걸음 반복 안에서 배열을 새로 만들지 않는다. 다만 읽기 쉬움을 해치는 최적화는 하지 않는다.
7. `docs/reports/011-large-sparse.md`가 있다. 보고서는 벤치마크 2(두 설정)·4·5·6의 숫자와 같은 정확도의 시간 비 표를 포함한다.

## 범위 밖

- NDF (012).
- 블록 시스템 경로의 속도와 야코비안 구조 자동 추출, CLI의 `jacobian_pattern` (013).
- OpenModelica 비교 (013 이후).
- 일반 희소 LU (중첩 분할 등). 띠 LU가 더 큰 문제에서 속도 기준을 못 맞추면 그때 다룬다.
- `ode15s` 방식의 Newton 수렴 판정 (검수 시제품에서 작은 문제의 정확도가 떨어져 쓰지 않는다).
- 성분별 허용 오차 벡터, 사건 처리, 중간 시각 보간 출력, DAE.
