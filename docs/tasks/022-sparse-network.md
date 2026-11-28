# 022 — 희소 회로망 코어 (BLT 분해와 블록별 LU)

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/tasks/017b-electrical-network.md`(회로망 핵심), `docs/tasks/019-dependent-states.md`(종속 상태), `docs/problems/022-sparse-network.md`를 읽는다. 참고 시제품은 `prototypes/022-sparse-network/sparse_network_prototype.jl`이다. 시제품은 코드 규칙을 따르지 않고 선형·모드 없는 회로망만 다룬다. 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 017b~021의 규칙은 그대로 둔다.

## 목표

1. 지금 회로망 코어(`NetworkBlock`)는 대수 야코비안 J = ∂F/∂z를 조밀 행렬로 조립하고 조밀 LU로 푼다. 미지수 N개에 O(N³)이 들어서 열 격자 10,000절점(미지수 약 20,000개) 같은 큰 회로망을 풀 수 없다. 다음 작업 023(Simscape 열 블록 15개)은 013의 열 격자·건물 모델을 이 코어로 옮긴다.
2. 이 작업은 코어에 희소 경로를 더한다: J의 비영 구조 기록 → 최대 매칭과 강연결 성분(SCC)으로 블록 하삼각(BLT) 순서 → 블록마다 스칼라, 조밀 LU, RCM + 띠 LU 중 하나로 분해. 같은 BLT 순서로 상태 미분의 의존 구조를 계산해 BDF가 희소 야코비안을 쓰게 한다.
3. 기존 회로망의 결과와 시간은 바뀌지 않는다. 작은 회로망은 지금의 조밀 경로를 그대로 쓴다.

## 배경

### 방법 (시제품 머리 주석)

1. **구조 기록:** 부품의 `evaluate!`는 J를 모두 `add_jacobian!`로 쓴다 (017b 도우미 `stamp_*`, `evaluate_*`도 이것을 부른다). `add_jacobian!`의 첫 인자 J의 타입으로 디스패치해 세 가지 받개를 만든다: 구조 기록기, 희소 기록기, 아무것도 하지 않는 받개. 부품 코드는 바꾸지 않는다.
2. **값이 0인 도장은 구조가 아니다:** `evaluate_across_store!`는 r = 0이어도 (식 행, 흐름 열)에 −r = −0.0을 쓴다. 이것을 구조로 넣으면 r = 0 커패시터의 식 행이 흐름 열과 묶여 격자 전체가 SCC 하나가 된다 (시제품: ESR 0이면 블록 20,000개가 모두 1×1, ESR 1e-3이면 블록 하나). 그래서 구조는 **일반점 두 곳에서 값이 0이 아닌 위치의 합집합**이다. 일반점은 우연한 0을 피하려고 고른 값이다 (구현할 것 2절).
3. **BLT:** 최대 매칭으로 각 열(미지수)에 행(식)을 짝짓고, "행 r이 정하는 열 c는 행 r의 다른 열에 의존한다"는 그래프의 SCC를 Tarjan 방법으로 구한다. Tarjan은 의존하는 SCC를 먼저 내므로 그 순서가 풀이 순서다.
4. **풀이:** 블록을 순서대로 푼다. 블록의 미지수를 구하면 그 열의 기여를 남은 행의 잔차에서 뺀다. 블록이 모두 1×1이면 비용은 O(nnz)다.
5. **의존 구조:** 블록 순서로 "이 미지수가 의존하는 상태·입력 집합"을 전파한다. 행 r의 직접 의존은 행 r에 쓰는 부품의 상태·입력 전체다 (보수적). 상태 미분 행의 의존은 그 부품의 상태·입력과 그 부품이 읽는 미지수(포트 절점, 내부 미지수)의 의존의 합집합이다.

### 시제품 측정 (2026-11-28)

전기 RC 격자: 절점 n×n, C = 1 F (`Capacitor`, `series_resistance_Ohm` = r), 이웃·경계 저항 R = h² Ω (h = 1/(n+1)), 경계는 300 V 직류 전원 절점, 절점마다 `VoltageSensor`. 처음 전압 300 + 100 sin(π i h) sin(π j h) V. 013 열 격자(`heat_grid_system(n)`)와 같은 식이다. 닫힌 해: μ = (8/h²) sin²(π h/2), 센서 전압 v_ij(t) = 300 + 100 sin(π i h) sin(π j h) exp(−μ t/(1 + r μ)) / (1 + r μ). scd = −log10(max_ij |v_ij − v_exact,ij| / |v_exact,ij − 300|), t = 0.1 s. BDF, atol = rtol.

| n | r | 가장 큰 블록 | rtol 1e-4 / 1e-6 / 1e-8 시간 비 (RC 격자 ÷ 열 격자) | scd (RC 격자 = 열 격자) |
|---|---|---|---|---|
| 10 | 0 | 1 | 1.68 / 1.63 / 1.58 | 4.81 / 4.70 / 6.38 |
| 30 | 0 | 1 | 1.40 / 1.44 / 1.32 | 4.68 / 4.71 / 6.38 |
| 50 | 0 | 1 | 1.65 / 1.52 / 1.29 | 4.67 / 4.71 / 6.38 |
| 100 | 0 | 1 | 1.50 / 1.48 / 1.46 | 4.66 / 4.71 / 6.38 |
| 10 | 1e-3 | 200 (띠 LU) | 10.1 / 8.5 / 7.2 | 5.08 / 4.70 / 6.39 (닫힌 해) |

- 시간은 각 3번 중 최소다. 두 모델의 scd는 소수 둘째 자리까지 같다.
- T1 방법(한 번 실행 뒤 번갈아 7번, 처음 2번을 버린 중앙값)으로 다시 재면 r = 0 시간 비는 n = 10: 1.56 / 1.65 / 1.75, 30: 1.42 / 1.50 / 1.58, 50: 1.23 / 1.85 / 1.53, 100: 1.81 / 1.89 / 1.98 (rtol 1e-4 / 1e-6 / 1e-8).
- 10,000절점 만들기: 이름 검사를 뺀 회로망 0.05 s, 블록과 구조 분석 0.18 s, 시스템 준비 0.13 s (두 번째 실행). B4 한계 1.0 s의 근거다.
- 기존 테스트·벤치마크의 회로망 블록 122개의 미지수는 최대 10개다 (`:auto` 경계 100의 근거).
- 5×5 격자의 의존 구조 원소 수는 105로 열 격자(`bench_system_speed.jl`의 105)와 같다.
- 작은 격자(n = 3, 5, r = 0.01)에서 조밀 경로와 상태 미분의 상대 차이는 3e-15 이하다.
- r > 0이면 대수 부분이 큰 SCC 하나가 되어 상태 미분이 모든 상태에 의존한다 (닫힌 해의 (I + rL/R)⁻¹이 조밀하다). 그래서 BDF 야코비안이 조밀하다. 이것은 "대수 미지수를 우변 안에서 풀고 상태만 적분"하는 구조의 성질이다 (문제 기록 022 1.2). n = 30, r = 1e-3에서 시간 비가 200을 넘었다. 이 경우는 판정하지 않고 정확도만 본다.
- 10,000절점 격자를 만드는 데 4.4 s가 들었다. `add_component!`의 중복 이름 검사가 `name in network.names`(목록 선형 탐색)라서 O(N²)이다 (문제 기록 022 1.1).

## 구현할 것

### 1. `NuriCore`: BLT 분해와 블록별 LU (새 파일 `block_triangular.jl`)

```julia
maximum_matching(pattern::SparseMatrixCSC) -> Vector{Int}
block_triangular_form(pattern::SparseMatrixCSC) -> (column_match::Vector{Int}, blocks::Vector{Vector{Int}})
BlockTriangularLU(pattern::SparseMatrixCSC; banded_minimum_size=64)
factorize_block_triangular!(factorization::BlockTriangularLU, matrix::SparseMatrixCSC; pivot_tolerance=1e-12) -> Bool
block_triangular_solve!(solution, factorization::BlockTriangularLU, right_hand_side)
```

- `maximum_matching`: 정사각 구조의 열마다 짝 행 번호를 돌려준다 (`column_match[c]`, 짝이 없으면 0). 저장된 위치를 모두 구조로 본다 (값은 보지 않는다). 방법: 먼저 탐욕 배정(열 순서, 첫 빈 행), 그다음 짝 없는 열마다 증가 경로를 깊이 우선 탐색으로 찾는다 (MC21). 탐색은 재귀 없이 명시적 스택으로 한다 (미지수 20,000개에서 스택 넘침을 막는다). 같은 입력에는 항상 같은 결과를 낸다.
- `block_triangular_form`: 매칭이 완전하지 않으면 `ArgumentError("structurally singular matrix: structural rank $k of $N")`. 완전하면 열 c → (행 `column_match[c]`의 다른 열들) 그래프의 SCC를 반복형(비재귀) Tarjan으로 구한다. `blocks`는 풀이 순서의 SCC 목록이고 각 원소는 열 번호 목록이다. 블록 b의 행이 참조하는 열은 블록 b 또는 앞 블록에만 있다.
- `BlockTriangularLU(pattern)`: 기호 분석. `block_triangular_form`을 부르고 블록마다 종류를 정한다: 크기 1은 스칼라. 크기 k ≥ `banded_minimum_size`이고 블록 부분 행렬의 RCM 순서 띠폭이 2 kl + ku + 1 < k/2이면 띠 LU (`reverse_cuthill_mckee`, `matrix_bandwidths`, 기존 `BandedLUFactorization`). 나머지는 조밀 LU (기존 `LUFactorization`). 값 분해와 풀이에 쓰는 저장소를 모두 여기서 할당한다.
- `factorize_block_triangular!`: `matrix`는 기호 분석에 쓴 구조와 같은 `colptr`, `rowval`을 가져야 한다 (다르면 `ArgumentError`). 블록마다 부분 행렬 값을 모아 분해한다. 블록의 U 대각 중 |U_kk| ≤ `pivot_tolerance` · max|A_block|인 것이 있거나 기존 LU가 0 피벗 오류를 내면 `false`를 돌려준다 (특이). 아니면 `true`. 이 함수와 풀이는 할당 0 B다.
- `block_triangular_solve!`: A x = b를 블록 순서로 푼다 (배경 4번). `solution`과 `right_hand_side`는 같은 배열이 아니어야 한다. 할당 0 B.
- docstring에 매칭의 뜻, BLT 순서 조건, 블록 풀이 식 x_b = A_bb⁻¹ (b_b − Σ_{c<b} A_bc x_c), 특이 판정식을 적는다. 내보낸다.
- `SparseArrays`의 `lu`, `\`, `qr`, `cholesky`, `ldlt`를 희소 행렬에 쓰지 않는다 (SuiteSparse C 라이브러리를 부른다. AGENTS.md 코드 규칙). `sparse`, `transpose`, `nzrange`, `rowvals`, `nonzeros`는 순수 Julia이므로 써도 된다.

### 2. `NuriNetwork`: J 받개 (`local_view.jl` 또는 새 파일 `jacobian_sinks.jl`)

`add_jacobian!(J, row, column, value)`의 J 타입별 메서드를 더한다. 기존 행렬 메서드는 그대로 둔다.

| 받개 | 동작 |
|---|---|
| 구조 기록기 | row, column이 0이 아니고 value ≠ 0이면 (row, column)을 목록에 더한다 |
| 희소 기록기 | 고정 구조의 CSC 행렬에서 (row, column) 위치를 열 안의 이진 탐색으로 찾아 value를 더한다. 위치가 구조에 없으면: value = 0이면 무시, 아니면 "구조 밖" 표시를 켠다 (값은 버린다) |
| 빈 받개 | 아무것도 하지 않는다 (잔차만 필요할 때) |

- **일반점:** 구조는 현재 모드에서 두 점 s ∈ {0, 0.37}의 합집합으로 기록한다: z_k = 1 + s + 0.1 sin(k), x = (처음 상태) + 1 + s, u = 1 + s (모든 입력), t = 0.3 + s.
- 구조 밖 표시가 켜지면 (비선형 부품의 값이 일반점에서만 0이었던 경우) 현재 점을 세 번째 기록점으로 더해 구조를 다시 만들고, 기호 분석부터 다시 한 뒤 다시 조립한다.

### 3. `NuriNetwork`: 풀이기 타입과 희소 경로

```julia
abstract type NetworkLinearSolver end
struct DenseNetworkSolver <: NetworkLinearSolver end
struct SparseNetworkSolver <: NetworkLinearSolver end
NetworkBlock(network::PhysicalNetwork; linear_solver=:auto)   # :auto, :dense, :sparse
```

- `NetworkBlock`은 풀이기 타입을 타입 매개변수로 가진다. `:auto`는 미지수 수가 `SPARSE_NETWORK_MINIMUM_UNKNOWNS = 100` 이상이면 희소, 아니면 조밀이다. 다른 기호는 `ArgumentError`. 구현 에이전트는 기존 예제·벤치마크·테스트의 회로망이 모두 미지수 100개 미만인지 확인하고 가장 큰 수를 보고서에 적는다.
- **조밀 경로:** 지금 코드를 그대로 쓴다. `NetworkWorkspace`, `solve_network!`, 019 종속 상태 처리의 동작과 결과는 비트 단위로 같아야 한다.
- **희소 경로:** 새 작업 공간 타입 (예: `SparseNetworkWorkspace`). 모드, 감시 함수, 사건, 캐시, 시작 탐침(`settle_network_modes!`, `apply_event!` 등)은 조밀 경로와 같은 규칙이다.
  1. 새 모드에서 처음 풀 때: 2절 방법으로 구조를 기록하고 `BlockTriangularLU`를 만든다. 매칭이 불완전하면 (`ArgumentError`) 특이로 본다.
  2. 희소 기록기로 J를 조립하고 `factorize_block_triangular!`로 분해한다. `false`이면 특이로 본다.
  3. **특이일 때:** 미지수 수가 `DENSE_FALLBACK_MAXIMUM_UNKNOWNS = 2000` 이하이면 그 모드는 조밀 경로(019 종속 상태 처리 포함)로 푼다. 희소 J를 조밀 행렬로 옮겨 조밀 작업 공간의 기존 함수에 넘긴다. 결과는 같은 회로망을 `:dense`로 푼 것과 같아야 한다 (단위 테스트 7). 2000보다 크면 `ArgumentError("dependent states in large sparse networks are not supported ($N unknowns > 2000): ...")` (끝에 기존 모드 목록). 모드가 바뀌면 다시 1번부터 한다.
  4. 선형 회로망: 017b의 재사용 규칙(모드가 같으면 분해 재사용)을 따른다. 분해를 재사용하는 풀이에서는 빈 받개로 잔차만 조립한다.
  5. 비선형 회로망: Newton 반복마다 희소 기록기로 J를 조립하고 값만 다시 분해한다 (기호 분석 재사용). 걸음 줄이기(`newton_step_scale`)와 수렴 판정은 조밀 경로와 같다. 비선형 회로망의 종속 상태는 019처럼 오류다.
  6. 할당: 새 모드의 준비와 구조 다시 만들기에서만 할당한다. 매 우변 계산은 0 B다 (선형·비선형 모두).
- **의존 구조:** `NuriSystem.derivative_dependencies`와 `output_dependencies`를 `NetworkBlock`에 정의한다. 희소 경로이고, 감시 함수가 없고 (`component_guards`가 모두 0), 선형이고, 생성할 때 처음 모드·처음 상태에서 기호 분석과 값 분해가 특이 없이 끝나면 배경 5번의 희소 의존 구조를 돌려준다. 같은 BLT 블록의 열들은 한 의존 목록을 공유해도 된다 (읽기 전용). 그 밖의 경우(조밀 경로 포함)는 지금처럼 기본값(모든 상태·입력)이다. 그래서 기존 예제의 `bench_system_speed.jl` 구조 줄은 바뀌지 않는다.
- `has_direct_feedthrough`는 그대로다.

### 4. `NuriNetwork`: 큰 회로망 만들기

- `add_component!(network::PhysicalNetwork, ...)`의 중복 이름 검사를 사전(또는 집합)으로 바꾼다. 부품 번호, 절점 번호, 오류 문장과 오류 조건은 그대로다. 10,000절점 RC 격자 만들기가 1 s 안에 끝나야 한다 (벤치마크 B4).

### 5. CLI

- 블록 종류 `electrical_network`, `physical_network`에 선택 키 `linear_solver` ("auto", "dense", "sparse", 기본 "auto")를 더한다. 다른 값은 `ArgumentError`.
- 새 예제 `examples/system/rc_grid_sparse.toml`: 3×3 RC 격자 (배경의 값, r = 0, 경계 300 V 직류 전원), `linear_solver = "sparse"`, BDF rtol 1e-8, t_end = 0.1 s, 가운데 절점 전압 출력. 만드는 스크립트가 필요하면 `examples/system/make_rc_grid_case.jl` (기존 `make_heat_grid_case.jl`과 같은 방식).
- `benchmarks/bench_system_speed.jl`은 `examples/system/*.toml`을 이름 순서로 돌며 회로망 예제에 같은 난수열(`electrical_random`)을 쓴다. 새 예제는 `rc_ramp`, `rectifier`보다 앞에 오므로 그대로 두면 두 예제의 표본과 출력 줄이 바뀐다. 새 예제에는 `rack_and_pinion`처럼 따로 `MersenneTwister(13)`을 쓴다 (문제 기록 021 1.8과 같은 처리). 기존 줄은 글자 하나도 바뀌지 않아야 한다.

## 단위 테스트

`packages/NuriCore/test/block_triangular.jl` (새 파일):
1. 매칭: (i) 열을 섞은 5×5 대각 구조 → 완전 매칭, 모든 c에서 pattern[column_match[c], c]가 구조에 있다. (ii) 탐욕 배정이 실패하는 구조 (열 1: 행 {1, 2}, 열 2: 행 {1}) → 완전 매칭 (증가 경로). (iii) 행 1, 2가 열 1에만 있는 3×3 → 0이 하나 있다.
2. BLT: (i) 하삼각 50×50 구조(시드 고정)의 행과 열을 같은 무작위 순열로 섞은 것 → 블록 50개 모두 크기 1, BLT 순서 조건(위 1절)이 성립. (ii) 3-순환 (1→2→3→1)과 그것에 의존하는 1×1 하나 → 블록 크기 [3, 1] 순서. (iii) 구조 특이 → `ArgumentError`, 메시지에 "structurally singular".
3. 풀이: 시드 고정 무작위 300×300 정칙 행렬. 구조: 1×1 블록 여러 개, 5×5 조밀 블록 하나, 띠 구조 150×150 SCC 하나 (띠 LU 경로), 블록 사이 하삼각 결합. `block_triangular_solve!`의 해가 조밀 `lu_solve` 해와 상대 1e-12 안에서 같다. 세 종류의 블록이 모두 쓰였는지 확인한다 (블록 종류를 읽는 내부 함수 또는 필드를 써도 된다). 값 분해와 풀이의 할당이 0 B다 (한 번 실행한 뒤 `@allocated`).
4. 특이: (i) [1 −1; 1 −1] 블록을 가진 행렬 → `factorize_block_triangular!`가 `false`. (ii) 1×1 블록 값이 0 → `false`. (iii) 구조가 다른 행렬 → `ArgumentError`.

`packages/NuriNetwork/test/sparse_network.jl` (새 파일):
5. **경로 일치:** `benchmarks/electrical_network_fixtures.jl`, `benchmarks/mechanical_fixtures.jl`, `benchmarks/dependent_state_fixtures.jl`의 모든 회로망과 `examples/system/`의 회로망 예제를 `:dense`와 `:sparse`로 만들어 같은 방법으로 푼다 (각 픽스처가 쓰는 방법과 허용 오차 하나씩). 모든 기록에서 max|y_sparse − y_dense| ≤ 1e-9 · max(1, max|y_dense|), 사건 수가 같고 사건 시각 차이 ≤ 1e-9 · max(1, |t|). 019 단위 테스트 6(두 r = 0 커패시터 사이의 이상 다이오드, 모드가 바뀌며 종속 상태가 생긴다)과 017b `assembly.jl` 테스트 4의 다섯 회로도 포함한다. **경로 확인:** 회로망마다 "희소 작업 공간이 조밀 대체를 쓴 적이 있다" ⇔ "같은 회로망의 `:dense` 풀이에서 종속 수가 0보다 컸던 모드가 있다"가 성립한다 (거짓 특이 판정으로 조밀 대체에 빠져 일치하는 경우를 막는다). 테스트에서 벤치마크 픽스처 파일을 `include`해도 된다 (021 방식). 통과하지 않는 회로망이 있으면 허용 오차를 바꾸지 말고 보고서의 질문에 적는다.
6. **의존 구조:** 배경의 RC 격자 5×5 (r = 0, 경계 300 V): `:sparse`의 `derivative_dependencies` 원소 수 합 = 105. `:dense`는 625 (기본값). `:sparse`의 구조가 유한 차분 야코비안(상태 섭동 1e-6, 선형이므로 정확)의 비영 위치를 모두 포함한다.
7. **특이 대체:** (i) 019 (가) 병렬 커패시터 r = 0 회로를 `:sparse`로 풀면 오류 없이 풀리고 `:dense` 결과와 1e-12 안에서 같다. 작업 공간이 조밀 대체를 쓰고 있음을 확인한다. (ii) RC 격자 33×33 (미지수 2,000개 초과)의 한 절점에 r = 0 커패시터를 하나 더 붙이면 첫 풀이에서 `ArgumentError`, 메시지에 "dependent states in large sparse networks". `NetworkBlock` 생성은 오류를 던지지 않는다 (생성할 때의 시험 분해가 특이이면 의존 구조만 기본값으로 둔다). (iii) 모드가 바뀌며 조밀 대체에 들어가고 나오는 경우: 019 단위 테스트 6 회로에서 1 V 원천을 `ACVoltageSource`(진폭 1 V, 50 kHz, `shift_deg` = 90)로 바꾸고 b − 10 Ω − 접지를 더한다. 위상 0은 t = 0에서 원천 전압과 다이오드 전류가 0이라서 기존 조밀 경로도 시작 모드가 정해지지 않는다 (문제 기록 022 1.7). 위상 90°이면 기존 조밀 경로(DOPRI5 rtol 1e-10, atol 1e-13)의 사건은 6개다 (3.443, 16.824, 22.563, 37.170, 42.518, 57.184 µs). 0~60 µs에서 다이오드가 켜지고(종속 상태 → 조밀 대체) 꺼진다(희소 경로). `:sparse`와 `:dense`(DOPRI5 rtol 1e-10)의 사건 수가 같고 사건 시각과 출력이 1e-9 안에서 같다. 희소 작업 공간이 조밀 대체에 들어간 횟수와 나온 횟수가 각각 2 이상이다.
8. **구조 키우기:** 테스트 파일 안에 부품 `DelayedConductance`를 정의한다: 두 포트, `is_linear = false`, t ≥ 2 s일 때만 q = g (e₊ − e₋)와 그 J 도장을 쓴다 (t < 2 s에서는 아무것도 쓰지 않는다). 1 V − 1 Ω − 절점 a − C 1 F (r = 0) − 접지, a − `DelayedConductance`(g = 2 S) − 절점 b, b − 1 Ω − 접지. 위치 (a, b), (b, a)는 t < 2 s의 구조에 없으므로 t = 2 s에서 구조 밖 표시가 켜진다. `:sparse`와 `:dense`의 DOPRI5 rtol 1e-10 결과 (t = 0~3 s, 기록 31개)가 1e-9 안에서 같다. 희소 작업 공간이 구조를 다시 만든 횟수가 1 이상이다.
9. **할당:** RC 격자 50×50 `:sparse`의 우변 계산 할당 0 B (`bench_system_speed.jl`의 `measure_system_speed_rhs_allocation` 방식). 지수 다이오드 정류기(`electrical_network_fixtures.jl`) `:sparse`의 우변 할당 0 B (첫 두 번 호출 뒤).
10. **CLI:** `rc_grid_sparse.toml`이 돌고, 같은 내용에서 `linear_solver = "dense"`로 바꾼 사례와 출력이 1e-10 안에서 같다. `linear_solver = "fast"`는 `ArgumentError`.
11. **생성자:** `NetworkBlock(network; linear_solver=:auto)`는 미지수 99개 회로망에서 조밀, 100개에서 희소다 (작업 공간 타입으로 확인).

## 벤치마크

새 파일 `benchmarks/bench_sparse_network.jl` (RC 격자 픽스처는 새 파일 `benchmarks/sparse_network_fixtures.jl`). 줄 형식은 `SPARSE_NETWORK <검사> n=<값> r=<값> rtol=<값> <측정>=<값>`이다. 기존 줄은 글자 하나도 바뀌지 않는다.

| 검사 | 판정 |
|---|---|
| B1 정확도: RC 격자 (r = 0, 경계 300 V) n = 10, 30, 50, 100 × BDF rtol 1e-4, 1e-6, 1e-8 (atol = rtol) | 같은 n, rtol의 `heat_grid_system(n)` scd와 차이 ≤ 0.02 |
| B2 큰 블록: RC 격자 n = 10, r = 1e-3 × BDF rtol 1e-4, 1e-6, 1e-8 | scd ≥ 4.98, 4.60, 6.29 (시제품 − 0.1). 가장 큰 BLT 블록이 띠 LU를 쓴다 |
| B3 의존 구조: RC 격자 5×5 | 원소 수 105 |
| B4 만들기 시간: RC 격자 n = 100 (`rc_grid_network` + `NetworkBlock` + 시스템 준비) | ≤ 1.0 s (두 번째 실행) |

시간 판정 (구현 에이전트는 한 번 실행해 보고서에 적고, 검수 에이전트가 다시 잰다):

| 검사 | 판정 |
|---|---|
| T1 열 격자 대비: B1의 12개 (n, rtol) | 시간 비 (RC 격자 ÷ 열 격자) ≤ 2.5. 각 풀이를 한 번 실행한 뒤 두 모델을 번갈아 7번 재고 처음 2번을 버린 중앙값끼리 나눈다 |
| T2 Simscape 대비: RC 격자 n = 10, 20, 30, 50, 70 × rtol 1e-3~1e-8 | `benchmarks/data/simscape_013.csv`의 같은 크기 `heat_grid`와 같은 정확도의 시간 비 중앙값 ≤ 1.0 (`system_work_precision.jl`의 Pareto 전선 보간과 같은 방법). 새 스크립트 `benchmarks/compare/sparse_network_work_precision.jl` |
| T3 기존 경로 | `alternating_timing.jl electrical 10`, `alternating_timing.jl mechanical 10` 합격 (검수 에이전트). 기존 우변 할당 0 B 줄 유지 |

## 허용 의존성

`NuriNetwork`의 `[deps]`에 표준 라이브러리 `SparseArrays`를 더한다 (검수 에이전트가 명세 커밋에서 더하고 `Pkg.resolve()`를 실행했다). 다른 새 의존성은 없다.

## 합격 기준

1. 단위 테스트 1~11과 벤치마크 B1~B4가 통과한다. T1, T2의 표를 보고서에 적는다.
2. `benchmarks/run.jl`의 기존 줄과 기존 CLI 예제 출력이 글자 하나도 바뀌지 않는다.
3. 루트 `Pkg.test()`가 통과한다.
4. T1, T2, T3이 합격한다 (검수 에이전트 측정).

## 기존 테스트 변경

없음.

## 범위 밖

- 큰 대수 블록이 만드는 조밀 ODE 야코비안 (r > 0 격자, 열용량 없는 절점이 큰 덩어리를 이루는 회로). 해결하려면 대수 미지수까지 BDF가 푸는 DAE 형식이 필요하다 (문제 기록 022 1.2). 필요해지면 따로 작업을 만든다.
- 희소 종속 상태 줄이기 (2000 미지수를 넘는 회로망의 종속 상태는 위 3-3의 오류).
- 감시 함수가 있거나 비선형인 회로망의 희소 의존 구조 (모드마다 구조가 달라 모든 모드의 합집합을 미리 알 수 없다. 이 경우 희소 LU는 쓰지만 의존 구조는 기본값이다).
- Simscape 열 블록, `ThermalNetwork`(NuriSystem)의 이전과 정리 (023).

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| BLT + 블록별 LU (전체 띠 LU가 아님) | 열 격자는 BLT로 1×1 블록만 남아 우변 비용이 O(nnz)다. 전체를 띠 LU로 풀면 우변마다 O(N·띠폭)이 들어 10,000절점에서 수백 배 느리다 | 시제품: r = 0 격자는 열 격자의 1.3~1.7배, r = 1e-3(블록 하나)은 7~10배 (n = 10) |
| 값이 0인 도장은 구조에서 뺌 (일반점 두 곳) | r = 0 같은 매개변수 0이 구조로 들어가면 거짓 SCC가 생긴다. 일반점 두 곳은 비선형 값의 우연한 0을 피한다. 그래도 놓치면 구조 밖 표시로 다시 만든다 | 문제 기록 022 1.3 |
| 작은 회로망은 조밀 경로 그대로 (`:auto` 경계 100) | 소거 순서가 바뀌면 마지막 자리가 바뀐다. 기존 결과를 비트 단위로 지키는 것이 합격 기준이다 (016, 019와 같은 규칙). 기존 회로망은 미지수가 최대 10개라서 경계 100과 겹치지 않는다 | 019 합격 기준 2 |
| 특이하면 2000 미지수까지 조밀 대체 | 종속 상태(병렬 커패시터, 기어로 묶인 관성)는 019 방법으로만 풀린다. 2000 미지수의 조밀 LU는 모드마다 약 1 s, 행렬 32 MB로 감당할 수 있다. 그보다 크면 오류로 알린다 | 019, 021 모델은 모두 종속 상태 1~2개 |
| 의존 구조는 선형·모드 없는 회로망만 | 의존 구조는 시뮬레이션 전에 한 번 정해진다. 모드나 비선형 값에 따라 바뀌는 구조는 미리 합집합을 알 수 없다 | 016 구조 추출 규칙 (실제 비영 위치를 모두 포함) |
| 열 격자 대비 시간 한계 2.5 (2026-11-28 사용자 결정) | 회로망은 부품마다 식을 조립하고 BLT로 푼다. 열 블록은 행렬-벡터 곱 하나다. 시제품을 T1 방법(번갈아 7번 중앙값)으로 재면 1.23~1.98이다 (최소값 방법은 1.29~1.68). 큰 격자(n = 100)에서 1.98이 나와 2.0은 잡음에 걸린다. Simscape 대비 판정(T2)이 공개 기준이다 | 시제품 표와 T1 재측정 |
