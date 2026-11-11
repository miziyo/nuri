# 002 — 막대의 정상 열전도 (FVM)

먼저 `AGENTS.md`를 읽는다. 작업 001이 병합된 뒤에 시작한다.

## 목표

막대의 정상 열전도를 셀 중심 유한체적법(FVM)으로 푼다. 2차 수렴을 숫자로 증명한다.
이 작업은 이후 모든 FVM 솔버의 기본 구조(격자 → 조립 → 선형 풀이 → 검증)를 정한다.

## 지배방정식

```
-d/dx( k dT/dx ) = q(x),   0 < x < L
T(0) = T_left,  T(L) = T_right
```

- `T` 온도 [K], `k` 열전도도 [W/(m·K)] (상수, 양수), `q` 체적 열원 [W/m³], `L` 길이 [m].

## 이산화

- 균일 격자, 셀 `N`개, `dx = L/N`, 셀 중심 `x_i = (i - 1/2) dx`.
- 셀 `i`에서 적분: `F_{i+1/2} - F_{i-1/2} = q(x_i) dx`, 여기서 열유속 `F = -k dT/dx`.
- 내부 면: `F_{i+1/2} = -k (T_{i+1} - T_i) / dx`.
- 경계 면 (Dirichlet): 셀 중심에서 경계까지 거리는 `dx/2`다.
  `F_{1/2} = -k (T_1 - T_left) / (dx/2)`, `F_{N+1/2} = -k (T_right - T_N) / (dx/2)`.
- 열원은 셀 중심 값으로 적분한다 (중점 규칙).
- 결과는 삼중대각 선형계다. Thomas 알고리즘을 직접 구현해서 푼다.

## 만들 것

새 패키지 `packages/NuriHeat` (`NuriCore`에 의존).

```julia
struct UniformGrid1D            # L, N, dx 그리고 cell_centers(grid)
struct SteadyHeat1D             # grid, k, q (함수 x -> q), T_left, T_right
solve(problem::SteadyHeat1D) -> Vector{Float64}    # 셀 중심 온도, 길이 N
solve_tridiagonal(lower, diag, upper, rhs)         # Thomas 알고리즘
```

- `N < 2`, `L <= 0`, `k <= 0`이면 `ArgumentError`를 던진다.
- `NuriCore`에 솔버 `"heat1d_steady"`를 등록한다. 케이스 파일 형식:

```toml
[case]
name = "rod"
solver = "heat1d_steady"

[grid]
L = 1.0
N = 50

[material]
k = 1.0

[source]
q = 0.0          # 균일 열원 [W/m³]. 케이스 파일은 상수만 지원한다.

[boundary]
T_left = 300.0
T_right = 400.0
```

- CLI `run`은 최소·최대 온도와 셀 수를 출력한다.
- 예제 케이스 파일 `examples/heat1d_steady/rod.toml`을 만든다.

## 허용 의존성

표준 라이브러리만.

## 합격 기준

단위 테스트 (`packages/NuriHeat/test/runtests.jl`):

1. `solve_tridiagonal`: 알려진 4×4 계의 해를 맞힌다 (허용 오차 1e-12).
2. 입력 오류 3가지가 `ArgumentError`를 던진다.
3. CLI로 `rod.toml`을 실행하면 종료 코드 0이다.

벤치마크 (`benchmarks/bench_heat1d_steady.jl`):

4. **선형 분포:** `q = 0`, `T_left = 300`, `T_right = 400`, `L = 1`, `k = 1`, `N = 10`.
   해석해 `T = 300 + 100x`. 최대 오차 < 1e-10.
5. **균일 열원:** `q = 1000`, `k = 2`, `L = 1`, `T_left = T_right = 300`.
   해석해 `T = 300 + q x (L - x) / (2k)`.
   `N = 20, 40, 80, 160`에서 L2 오차의 관측 차수가 모두 1.9 이상이다.
6. **제조해 (MMS):** `T = sin(πx/L)`, 따라서 `q = k (π/L)² sin(πx/L)`, `T_left = T_right = 0`, `k = 1`, `L = 1`.
   `N = 20, 40, 80, 160`에서 L2 오차의 관측 차수가 모두 1.9 이상이고 2.1 이하다.
7. **에너지 보존:** 5번 문제의 `N = 40`에서 `F_{N+1/2} - F_{1/2}`와 `q L`의 상대 차이 < 1e-10.

보고서:

8. `docs/reports/002-heat1d-steady.md`가 5번과 6번의 격자별 오차와 관측 차수 표를 포함한다.

## 범위 밖

비정상 항, 위치에 따라 변하는 `k`, Neumann·Robin 경계조건, 비균일 격자, 범용 희소 선형 솔버.
이것들은 다음 작업에서 다룬다.
