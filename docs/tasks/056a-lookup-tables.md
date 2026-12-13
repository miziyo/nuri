# 056a — PS Lookup Table (1D~4D): 격자 조회 표

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, "남은 Foundation 블록 순서", "기능 우선", `docs/tasks/026-physical-signal-blocks.md`(물리 신호 블록의 형식: 모드, 감시 함수, 기준해, 벤치마크, CLI), `packages/NuriSystem/src/block_interface.jl`, `packages/NuriSystem/src/signal_nonlinear.jl`(`RoundingFunction`: 정수 모드와 위·아래 경계 감시 함수의 본보기), `packages/NuriSystem/src/case_solver.jl`(`register_block_type!`), `benchmarks/signal_fixtures.jl`, `benchmarks/bench_physical_signals.jl`(fixture와 벤치마크 형식)를 읽는다.

참고 (시제품은 코드 규칙을 따르지 않는다. 동작은 이 명세의 글을 따른다):
- `prototypes/056a-lookup/lookup_prototype.jl`: 시제품 블록 `LookupP`, 시험 모델 T1~T6, 독립 기준해, 측정.
- `benchmarks/matlab/simscape_lookup_tables.m`: Simscape 시험 모델.
- `benchmarks/data/simscape_lookup_table_T*.csv` (Simscape 결과), `benchmarks/data/lookup_table_reference_T*.csv` (기준해, 시제품 `write`로 씀).

이 명세에 쓰지 않은 026~055b의 규칙은 그대로 둔다.

## 목표

Simscape Foundation의 PS Lookup Table (1D), (2D), (3D), (4D)를 하나의 신호 블록 `LookupTable`로 만든다 (2026-12-13 사용자 결정: 남은 Foundation 블록 ② PS 조회 표).

| Simscape 블록 | Nuri | CLI `type` |
|---|---|---|
| PS Lookup Table (1D) | `LookupTable` (D = 1) | `ps_lookup_table_1d` |
| PS Lookup Table (2D) | `LookupTable` (D = 2) | `ps_lookup_table_2d` |
| PS Lookup Table (3D) | `LookupTable` (D = 3) | `ps_lookup_table_3d` |
| PS Lookup Table (4D) | `LookupTable` (D = 4) | `ps_lookup_table_4d` |

2026-12-14 사용자 결정 ("일단 작동이 되도록하는 완성 방향으로 가면서 나중에 최적화")에 따라 이 작업에는 속도 측정이 없다 (Simscape 시간 스크립트, 정확도별 시간 측정, 교대 측정 모두 없음).

## 배경: 식 (Simscape R2026a `foundation.signal.lookup_tables`, 검수 에이전트가 MATLAB에서 확인)

입력 D개 u₁…u_D (무차원 신호), 출력 하나 y. 축 d의 격자 x_d,1 … x_d,N_d는 엄격히 오름차순이거나 엄격히 내림차순이다. 표 값 f는 크기 (N₁, …, N_D)의 배열이고 f[i₁, …, i_D]는 격자점 (x_1,i₁, …, x_D,i_D)의 값이다. 내림차순 축은 생성할 때 격자와 표를 그 축으로 뒤집어 오름차순으로 바꾼다 (결과가 같다, 2026-12-14 Simscape에서 확인).

1. **보간 `:linear`** (모든 D): 칸 (c₁, …, c_D)에서 다중선형 보간. w_d = (v_d − x_d,c_d)/(x_d,c_d+1 − x_d,c_d), y = Σ_{모서리 b ∈ {0,1}^D} Π_d (b_d w_d + (1 − b_d)(1 − w_d)) f[c₁ + b₁, …, c_D + b_D].
2. **보간 `:smooth`** (D = 1만): MATLAB `makima`와 같은 구간 3차 Hermite. 격자점 기울기 d_i는
   - δ_j = (f_{j+1} − f_j)/(x_{j+1} − x_j) (j = 1…N−1), 양 끝을 δ₀ = 2δ₁ − δ₂, δ₋₁ = 2δ₀ − δ₁, δ_N = 2δ_{N−1} − δ_{N−2}, δ_{N+1} = 2δ_N − δ_{N−1}로 늘린다.
   - w₁ = |δ_{i+1} − δ_i| + |δ_{i+1} + δ_i|/2, w₂ = |δ_{i−1} − δ_{i−2}| + |δ_{i−1} + δ_{i−2}|/2.
   - d_i = (w₁ δ_{i−1} + w₂ δ_i)/(w₁ + w₂). w₁ + w₂ = 0이면 d_i = 0.
   - 칸 c에서 h = x_{c+1} − x_c, s = (u − x_c)/h, y = h₀₀ f_c + h₀₁ f_{c+1} + h (h₁₀ d_c + h₁₁ d_{c+1}). h₀₀ = 2s³ − 3s² + 1, h₀₁ = −2s³ + 3s², h₁₀ = s³ − 2s² + s, h₁₁ = s³ − s².
   - D ≥ 2의 `:smooth`는 이 작업의 범위 밖이다 (아래 "범위 밖"). 생성자는 `ArgumentError`를 던진다.
3. **외삽** (격자 밖의 입력):
   - `:linear`: `:linear` 보간은 끝 칸의 다중선형 식을 그대로 연장한다 (여러 축이 동시에 밖이어도 같다. 3D, 4D 모서리 영역까지 Simscape와 9e-16 안). `:smooth` (1D)는 끝점 기울기로 연장한다: u < x₁이면 y = f₁ + d₁ (u − x₁), u > x_N이면 y = f_N + d_N (u − x_N).
   - `:nearest`: 각 입력을 [x_d,1, x_d,N_d]로 자른 뒤 보간한다.
   - `:error`: 입력이 격자 범위 밖 (u < x₁ 또는 u > x_N)으로 나가면 시뮬레이션을 오류로 멈춘다. 경계값 자체는 허용한다 (Simscape assert는 x_min ≤ u ≤ x_max).
4. 크기 조건 (Simscape assert와 같다): `:linear`는 축마다 N_d ≥ 2, `:smooth`는 N ≥ 3. 표 크기는 (N₁, …, N_D).

### 모드와 감시 함수

꺾임 (격자점)은 감시 함수로 잡고 걸음 안에서는 칸을 고정한다 (`RoundingFunction`과 같은 꼴, 026).

- 모드: 축마다 칸 번호 k_d ∈ {0, 1, …, N_d}. k = 0은 u < x₁, k = N은 u > x_N, 그 밖은 x_k ≤ u ≤ x_{k+1}.
- 칸 찾기 `locate(x, u)`: u < x₁이면 0, u > x_N이면 N, 그 밖은 x_k ≤ u인 가장 큰 k를 쓰되 k = N이면 N − 1 (u = x_N은 칸 N − 1). 따라서 u = x_k (k < N)는 칸 k다.
- 출력에 쓰는 칸은 c_d = clamp(k_d, 1, N_d − 1)이다. `:nearest`는 자른 입력으로, `:linear`는 원래 입력으로 w_d를 계산한다. `:smooth` 1D는 k = 0과 k = N에서 위 외삽 식을 쓴다.
- 감시 함수 2D개, 축 d마다 둘:
  - g_{2d−1} = u_d − x_d,k_d+1 (방향 +1, 상승). k_d = N_d이면 상수 −1.
  - g_{2d} = u_d − x_d,k_d (방향 −1, 하강). k_d = 0이면 상수 +1.
- 사건 뒤 모드: g_{2d−1}이면 k_d + 1, g_{2d}이면 k_d − 1. `:error`에서 새 k_d가 0 또는 N_d이면 `ArgumentError`를 던진다.
- `refresh_mode!`: u_d가 현재 칸의 닫힌 구간 [x_k, x_{k+1}] (k = 0의 아래, k = N의 위는 ±Inf) 밖이면 `locate`로 다시 찾는다. `start_mode!`: 축마다 `locate`로 찾는다. 단, 입력이 정확히 격자점 x_k이면 탐침 입력 `u_probe` (시작 직후 시각의 입력, `start_event_modes!`가 준다)로 진행 방향의 칸을 고른다: `u_probe[d] < u[d]`이면 x_k의 왼쪽 칸 k − 1, `u_probe[d] > u[d]`이면 오른쪽 칸 k (k = N이면 칸 N), 같으면 `locate`를 따른다. 이렇게 해야 시작점의 감시 함수 값 0이 첫 걸음에서 바로 교차로 잡힌다 (Codex 1회차가 찾음: 반대 칸을 고르면 첫 교차를 놓친다). 두 함수 모두 `:error`에서 칸 0 또는 N이면 `ArgumentError`.
- `outputs!` (모드 없는 평가)는 매번 `locate`로 칸을 찾는다. `:error`에서 범위 밖이면 `ArgumentError`.

## 구현할 것

1. 새 파일 `packages/NuriSystem/src/signal_lookup_tables.jl`. 주 파일에 `include`와 `export LookupTable`을 더한다.
2. `LookupTable(grids, values; interpolation=:linear, extrapolation=:linear)`. `grids`는 D개 (1~4) 실수 벡터의 튜플 또는 벡터, `values`는 D차원 실수 배열 (D = 1이면 벡터). docstring에 위 식, 모드, 단위 (입출력은 같은 SI 단위 또는 무차원)를 쓴다.
3. 검사 (`ArgumentError`): D가 1~4, 모든 수가 유한, 축마다 엄격히 단조, 위 크기 조건, `interpolation` ∈ (`:linear`, `:smooth`), `:smooth`는 D = 1만, `extrapolation` ∈ (`:linear`, `:nearest`, `:error`).
4. 블록 인터페이스: `n_inputs` = D, `n_outputs` = 1, `has_direct_feedthrough` = true, `n_events` = 2D, `event_directions` = [1, −1, 1, −1, …], `event_terminal` 모두 true, `simulation_internal_state`, `outputs!`, `simulation_output!`, `event_values!`, `apply_event!`, `refresh_mode!`, `start_mode!`. `simulation_output!`, `event_values!`, `apply_event!`는 할당이 없어야 한다 (아래 시험 8).
5. CLI (`case_solver.jl`의 `register_block_type!`):

   | type | 키 → 인수 |
   |---|---|
   | `ps_lookup_table_1d` | `x` → 격자, `f` → 표 (배열), `interp_method` → interpolation (문자열 "linear" 또는 "smooth"), `extrap_method` → extrapolation (문자열 "linear", "nearest", "error") |
   | `ps_lookup_table_2d` | `x1`, `x2` → 격자, `f` → 표 (배열의 배열, `f[i][j]` = f(x1_i, x2_j)), `interp_method` ("linear"만), `extrap_method` |
   | `ps_lookup_table_3d` | `x1`, `x2`, `x3`, `f` (`f[i][j][k]`), `interp_method`, `extrap_method` |
   | `ps_lookup_table_4d` | `x1`~`x4`, `f` (`f[i][j][k][l]`), `interp_method`, `extrap_method` |

   `interp_method`, `extrap_method`가 없으면 "linear". 모르는 문자열은 `ArgumentError`. 중첩 배열의 길이가 격자와 다르면 `ArgumentError`.
6. 예제 `examples/system/lookup_table_2d.toml`: 시험 모델 T4 (아래). 블록 이름 "u1", "u2" (`sine_wave`), "table" (`ps_lookup_table_2d`), "integral" (`integrator`, x0 0). 연결 "u1:1" → "table:1", "u2:1" → "table:2", "table:1" → "integral:1". method "bdf", rtol 1e-8, atol 1e-11, t_end 1, n_steps 100.
7. `benchmarks/bench_system_speed.jl`의 별도 난수열 예제 이름 목록 (지금 "rack_and_pinion" … "dc_motor", "switched_rc")에 "lookup_table_2d"를 더한다.
8. fixture `benchmarks/lookup_table_fixtures.jl` (모듈 `LookupTableFixtures`): 모델 T1~T6의 시스템, 끝 시각, Simscape CSV와 기준해 CSV 읽기, 상대 오차, 한계 표.
9. 벤치마크 `benchmarks/bench_lookup_tables.jl`.

## 시험 모델 (2026-12-14, 시제품 `lookup_prototype.jl`, Simscape `simscape_lookup_tables.m`)

입력 u_d(t) = A sin(2π f t + φ) + b는 `SineWave(; amplitude=A, bias=b, frequency_Hz=f, phase_rad=φ)`다. 출력 두 개: y₁ = 표 출력, y₂ = `Integrator(0)`(y₁). t_end = 1 s, 기록 시각 101개 (n_steps = 100). 시작 시각 0의 입력은 격자점에 있지 않다.

표 값 식 (첨자는 1부터): table3(i, j, k) = sin(i + 2j) + 0.3k − 0.1ik, table4(i, j, k, l) = cos(i + j) + 0.2kl − 0.1il + 0.05j.

| 모델 | 격자 | 표 | 보간, 외삽 | 입력 (A, b, f [Hz], φ [rad]) | 꺾임 수 |
|---|---|---|---|---|---|
| T1 | x = [0, 1, 2.5, 3, 5] | [0, 2, 1, 1.5, 0.5] | linear, linear | (3, 2.4, 1.5, 0) | 16 |
| T2 | T1과 같다 | T1과 같다 | smooth, linear | (3, 2.4, 1.5, 0) | 16 |
| T3 | x = [5, 4, 2.5, 2, 1] (내림차순) | [4, 1.5, 1, 3, 0] | smooth, nearest | (3.5, 3.1, 1, 0) | 10 |
| T4 | x1 = [0, 1, 2.5, 3, 5], x2 = [0, 0.5, 2, 4] | 행 x1: [0 1 0 2; 1 3 2 0; 2 0 1 1; 0 1 3 2; 1 2 0 4] | linear, linear | (3, 2.4, 1, 0), (2.5, 2.1, 1.7, 0.3) | 23 |
| T5 | x1 = [0, 1, 2.5, 4], x2 = [3, 2, 0.5, 0] (내림차순), x3 = [0, 0.7, 1.5] | table3 (4×4×3) | linear, nearest | (2.6, 2.1, 1.1, 0), (2, 1.4, 1.75, 0.4), (1.2, 0.8, 0.8, 0.2) | 26 |
| T6 | x1 = [0, 1, 2], x2 = [0, 0.5, 1.5], x3 = [2, 1, 0] (내림차순), x4 = [0, 1, 3] | table4 (3×3×3×3) | linear, linear | (1.3, 1.1, 1.1, 0), (1, 0.8, 1.75, 0.4), (1.2, 0.9, 0.8, 0.2), (1.8, 1.4, 0.6, 0.1) | 23 |

꺾임 수는 0 < t < 1에서 입력이 격자값을 지나는 횟수의 합이다 (모든 격자점, 바깥 격자점 포함).

**기준해:** y₁은 위 식을 그 시각에 바로 계산한다. y₂ = ∫₀ᵗ y₁은 꺾임 시각 (u_d(t) = x를 asin으로 푼 해)과 기록 시각으로 나눈 조각마다 Gauss–Legendre 20점 × 8조각으로 적분한다. 조각 안에서 피적분 함수는 매끄럽다.

**Simscape:** 같은 모델 (PS Sine Wave → PS Lookup Table → PS Integrator), ode15s, RelTol 1e-10, AbsTol 1e-13, MaxStep 0.02 s. Simscape y₁과 기준해 y₁의 차이는 6개 모델 모두 6.2e-16 이하다 (보간, 외삽, 내림차순 처리가 같다). y₂의 차이 (상대): T1 3.7e-10, T2 7.9e-10, T3 5.2e-10, T4 1.3e-9, T5 1.5e-9, T6 1.5e-9.

## 단위 테스트 (`packages/NuriSystem/test/lookup_tables.jl`, `runtests.jl`에 더한다)

1. 검사 오류: D = 0, D = 5, 격자에 NaN, 격자 [1, 1, 2] (단조 아님), 격자 [1, 3, 2], `:linear`에 점 1개, `:smooth`에 점 2개, 표 크기가 다름, 표에 Inf, `interpolation` `:cubic`, D = 2에 `:smooth`, `extrapolation` `:clip`. 오류가 아닌 것: T1~T6의 표, 내림차순 격자, `:linear`에 점 2개, `:smooth`에 점 3개.
2. 구조: T1, T4, T5, T6의 블록에서 `n_inputs` (1, 2, 3, 4), `n_outputs` 1, `has_direct_feedthrough` true, `n_events` 2D, `event_directions` [1, −1, …].
3. 값 (`outputs!`, MATLAB R2026a로 얻은 값, 차이 ≤ 1e-13):
   - x = [1, 2, 2.5, 4, 5], f = [0, 3, 1, 1.5, 4], `:smooth`: 격자점 기울기 [4.875, −1.80508474576271, −1.06766917293233, 1.45454545454545, 3.17512077294686]. u = 1.3, 2.2, 3.7, 4.6에서 y = 1.47834533898305, 2.21728201860584, 1.11747915242652, 2.80241897233201. `:linear` 외삽에서 u = 0.5이면 y = 4.875 × (−0.5), u = 6이면 y = 4 + 3.17512077294686.
   - T4의 표 (`:linear`, `:linear`): (2.7, 1.1) → 0.96, (−0.4, 4.5) → 3.7, (5.6, −0.3) → 0.7.
   - T4의 표, `:nearest`: (−0.4, 4.5) → f(0, 4) = 2, (5.6, −0.3) → f(5, 0) = 1.
   - 내림차순: T3의 표와 그것을 뒤집은 오름차순 표 ([1, 2, 2.5, 4, 5], [0, 3, 1, 1.5, 4])가 u = −1, 0.5, 1.7, 3.3, 5.5에서 같은 값 (`==`).
4. 기준해: T1~T6 × DOPRI5, BDF, NDF (rtol 1e-10, atol 1e-13)의 상대 오차 ≤ 아래 B1의 rtol 1e-10 한계.
5. 사건: T1~T6 × 세 방법 (rtol 1e-10)의 `result.events` 수가 위 꺾임 수와 같고, 정렬한 사건 시각이 해석 시각 (asin 해)과 1e-12 s 안이다. 시제품 최대 5.6e-16 s.
6. `:error` 외삽: 격자 [1, 2, 3], 표 [0, 1, 0], 입력 `SineWave(; amplitude=1.5, bias=2, frequency_Hz=6/(2π))`이면 `simulate`가 `ArgumentError`를 던진다 (u가 t ≈ 0.1216 s에 3을 넘는다. Simscape도 그 시각에 assert로 멈춤). 진폭 0.9이면 끝까지 돈다. 처음 입력이 범위 밖 (bias 5, 진폭 0.5)이면 `ArgumentError`. 입력이 정확히 x_N = 3인 상수이면 오류가 아니고 y = 0이다.
7. 칸 경계: `start_mode!`에 `u_probe = u`를 주면 `locate` 규칙대로 u = x_k (k < N)에서 칸 k, u = x_N에서 칸 N − 1을 고른다 (축마다 검사). `u_probe`가 작으면 x_k에서 칸 k − 1 (x₁에서 칸 0), 크면 칸 k (x_N에서 칸 N)를 고른다. 격자 [1, 2, 3], 표 [0, 1, 0]에서 세 방법 (rtol 1e-10, atol 1e-13, t_end 0.1, n_steps 10): 입력 u = 3 + sin(t) (`SineWave(; amplitude=1, bias=3, angular_frequency_rad_s=1)`), `:error`이면 `ArgumentError`. 입력 u = 2 − sin(t) (`SineWave(; amplitude=-1, bias=2, angular_frequency_rad_s=1)`), `:linear`이면 사건 0개이고 끝 y = 1 − sin(0.1) = 0.9001665833531718 (차이 ≤ 1e-12). 처음 입력이 격자점 2.5인 T1 변형 (bias 2.5, 나머지는 T1과 같다)을 세 방법 (rtol 1e-10, atol 1e-13)으로 풀면 사건이 14개, 처음 y₁ = 1 (= f(2.5)), DOPRI5 rtol 1e-12, atol 1e-15 결과 대비 상대 오차 ≤ 1e-8이다. 시제품: 사건 14개, 오차 3.6e-10 (DOPRI5), 1.5e-9 (BDF), 7.4e-10 (NDF).
8. 할당: T6 블록의 `simulation_output!`, `event_values!`, `apply_event!` (칸을 다시 되돌리는 두 번)이 한 번 부른 뒤 `@allocated == 0`.
9. CLI: `examples/system/lookup_table_2d.toml`이 fixture T4 (BDF rtol 1e-8, atol 1e-11)와 `==`. T1, T2, T3, T5, T6을 사례 글로 만들어 API와 같은 결과 (BDF rtol 1e-8, `==`). 오류: `interp_method = "cubic"`, `extrap_method = "clip"`, 2D의 `interp_method = "smooth"`, `f`의 행 길이가 `x2`와 다름.

## 기존 테스트 변경

없음. 새 예제 "lookup_table_2d"는 예제 디렉터리를 도는 기존 테스트 세 개 (`packages/NuriNetwork/test/sparse_network.jl`의 예제 경로 비교, `packages/NuriSystem/test/system_speed.jl`의 "희소와 밀집 BDF 끝 값", `benchmarks/bench_system_speed.jl`의 예제 구조)에 들어간다. 셋 다 통과해야 한다. "희소와 밀집 BDF 끝 값"은 사건 없이 풀어 칸이 처음 값에 머문다. T4는 `:linear` 보간이라 처음 칸의 쌍선형 식을 연장해도 값이 유한하다. 통과하지 않으면 고치지 말고 보고서의 "질문"에 적는다.

## 벤치마크 (`benchmarks/bench_lookup_tables.jl`)

줄 `LOOKUP_TABLE <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이>`. simscape 칸은 rtol 1e-10 줄에만 쓰고, 다른 줄은 `-`. 상대 오차는 출력 열 (y₁, y₂)마다 max |차이| / max |기준|의 최대다 (055a와 같다).

| 검사 | 판정 |
|---|---|
| B1 기준해 | 6개 모델 × DOPRI5, BDF, NDF × rtol 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 상대 오차 ≤ 아래 표 |
| B2 Simscape | rtol 1e-10 결과와 `simscape_lookup_table_<모델>.csv`의 상대 차이 (Simscape 열 크기로 나눔) ≤ 아래 표 |

B1 한계 (시제품 측정의 3배를 유효 숫자 1개로 올림. 칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| T1 | 3e-8, 6e-8, 2e-9 | 2e-5, 4e-7, 4e-9 | 3e-5, 3e-7, 3e-9 |
| T2 | 5e-6, 8e-8, 3e-9 | 2e-5, 7e-7, 8e-9 | 2e-5, 5e-7, 8e-9 |
| T3 | 9e-7, 3e-7, 9e-10 | 3e-5, 2e-7, 5e-9 | 3e-5, 4e-7, 4e-9 |
| T4 | 5e-7, 2e-7, 2e-9 | 3e-5, 2e-7, 8e-9 | 4e-5, 2e-7, 6e-9 |
| T5 | 8e-5, 2e-6, 7e-8 | 3e-5, 6e-7, 3e-9 | 3e-5, 4e-7, 3e-9 |
| T6 | 3e-7, 1e-7, 3e-9 | 2e-4, 2e-6, 2e-8 | 6e-5, 4e-7, 8e-9 |

시제품 측정 (`lookup_prototype.jl`):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| T1 | 9.98e-9, 1.70e-8, 4.17e-10 | 4.62e-6, 1.12e-7, 1.12e-9 | 8.46e-6, 7.71e-8, 7.35e-10 |
| T2 | 1.48e-6, 2.48e-8, 7.38e-10 | 5.21e-6, 2.06e-7, 2.35e-9 | 5.80e-6, 1.60e-7, 2.37e-9 |
| T3 | 2.69e-7, 8.66e-8, 2.69e-10 | 6.68e-6, 6.59e-8, 1.35e-9 | 7.22e-6, 1.17e-7, 1.22e-9 |
| T4 | 1.42e-7, 3.87e-8, 5.73e-10 | 8.13e-6, 6.07e-8, 2.45e-9 | 1.16e-5, 4.41e-8, 1.86e-9 |
| T5 | 2.56e-5, 4.34e-7, 2.25e-8 | 7.68e-6, 1.68e-7, 9.60e-10 | 8.13e-6, 1.04e-7, 9.88e-10 |
| T6 | 7.10e-8, 3.32e-8, 6.90e-10 | 3.36e-5, 3.58e-7, 4.47e-9 | 1.73e-5, 1.26e-7, 2.37e-9 |

오차는 모두 적분 y₂에서 나온다 (y₁은 원천 입력의 닫힌 식이라 오차 0). T5 DOPRI5 rtol 1e-10의 2.25e-8은 적분 오차이고 rtol 1e-12에서 1.8e-11로 줄어든다 (수렴 확인). DOPRI5 T1의 rtol 1e-8이 1e-6보다 큰 것은 측정값 그대로다.

B2 한계 (rtol 1e-10 세 방법의 최대 × 3, 유효 숫자 1개로 올림. 모든 방법에 같은 한계):

| 모델 | 한계 | 측정 (DOPRI5, BDF, NDF) |
|---|---|---|
| T1 | 3e-9 | 3.20e-10, 9.12e-10, 8.69e-10 |
| T2 | 1e-8 | 4.99e-10, 2.82e-9, 3.08e-9 |
| T3 | 6e-9 | 6.66e-10, 1.71e-9, 1.56e-9 |
| T4 | 4e-9 | 8.76e-10, 1.13e-9, 1.03e-9 |
| T5 | 8e-8 | 2.34e-8, 2.12e-9, 1.61e-9 |
| T6 | 2e-8 | 1.95e-9, 5.22e-9, 3.07e-9 |

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 단위 테스트 1~9, 벤치마크 B1, B2 통과.
2. 기존 벤치마크 줄과 기존 CLI 예제 출력 불변 (새 예제의 구조 줄 하나는 예외. 실행 시간 값은 문자 비교에서 뺀다).
3. 루트 `Pkg.test()` 통과.

## 범위 밖

- D ≥ 2의 `:smooth` 보간. Simscape의 N차원 smooth는 MATLAB `griddedInterpolant(..., 'makima')`와 같다 (2D에서 1.3e-15). 격자선 위에서는 1D makima와 같지만, 칸 안의 교차 미분 규칙이 1D makima를 차례로 적용한 것이나 격자점 기울기의 makima와 다르다 (차이 0.08~0.31). 규칙을 확인한 뒤 옵션 목록에서 한다.
- PS Scattered Lookup Table (2D), (3D): 들로네 삼각분할이 필요해서 작업 056b로 나눈다.
- 벡터·행렬 입력 (Simscape는 입력이 배열이면 원소마다 조회한다). 이 작업의 입력은 스칼라다.
- 속도 측정 (2026-12-14 사용자 결정).

## 결정 이유

| 결정 | 이유 | 근거 |
|---|---|---|
| 1D~4D를 한 타입 `LookupTable`로 | 식이 차원만 다르다. CLI type은 Simscape 블록마다 하나씩 둔다 | Simscape 블록 4개의 식이 같은 `tablelookup` |
| 격자점마다 감시 함수 (칸 모드) | `:linear`는 격자점에서 꺾이고, `:smooth`는 2계 미분이 끊긴다. 꺾임은 걸음 안에 두지 않는다 | 기억 "mode-wise smooth laws" (025), 050 표 꺾임의 칸 모드, `RoundingFunction` |
| 바깥 격자점 (x₁, x_N)도 경계로 둠 | `:nearest`, `:error`, `:smooth`의 외삽에서 바깥 격자점이 꺾임이다. `:linear`에서는 사건이 늘 뿐 결과가 같아서 규칙을 하나로 둔다 | 시험 5의 꺾임 수 |
| D ≥ 2 smooth와 산포 표를 뺌 | 사용자 결정 "일단 작동이 되도록하는 완성 방향". 작업을 작게 둔다. N차원 smooth 규칙은 아직 모른다 | 2026-12-14, 위 범위 밖 |
| `:error`는 사건에서 오류 | 뉴턴 반복의 시험값이 범위를 잠깐 넘는 것으로 멈추지 않게, 받아들인 궤적의 경계 교차에서만 멈춘다. Simscape도 교차 시각에 멈춘다 | 시험 6 (Simscape t = 0.121621 s) |
