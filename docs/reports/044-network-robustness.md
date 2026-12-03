# 044 보고서

## 구현한 것

| 파일 | 설명 |
|---|---|
| `packages/NuriNetwork/src/dependent_states.jl` | A: 비선형 회로망 오류를 없애고 `check_constraint_linearity` (Wᵀ B_x를 섭동 1, 1e-3으로 비교), `check_structural_null` (Wᵀ J(z) = 0 검사), `solve_nonlinear_dependent_states!` (줄인 식의 Newton 반복)를 더했다. B: 겹친 제약 α (Cᵀ α = 0)를 찾아 W_s = W · null(αᵀ)만 미분하고, `add_overlap_rows`가 오른쪽 영공간 V를 구해 행 Vᵀ z = 0을 더한다 (V에 절점 성분이 있으면 `singular_network`). `DependentStateReduction`에 `full_left_null`, `identity_rows`, `newton_step` 필드를 더했다. `residual_partial!`에 `step` 키워드를 더했다 (기본 1.0, 결과 불변) |
| `packages/NuriNetwork/src/algebraic_solve.jl` | `solve_network!`이 줄임이 있을 때 선형이면 `solve_dependent_states!`, 비선형이면 `solve_nonlinear_dependent_states!`를 부른다 |
| `packages/NuriNetwork/src/impulse_reset.jl` | C: 상대 속도 기울기가 1e-12 max(1, \|v_before\|, \|v_unit\|) 이하이고 이미 목표이면 충격량 0으로 진행한다. 목표가 아니면 지금과 같은 오류 |
| `packages/NuriNetwork/src/detents.jl` | D: `newton_step_scale(::MechanicalDetent, ...)`. a = 4v/v_thr가 0 쪽으로 가는 걸음을 \|Δa\| ≤ max(2, \|a\| − 1)로 줄인다 |
| `packages/NuriNetwork/src/cone_clutch.jl` | E: `cone_next_link_mode`에서 빈 구간의 감시 2가 링 속도 dir v_S < −1e-12일 때만 뒤 접촉 (−1)으로 간다 |
| `packages/NuriNetwork/test/network_robustness.jl` | 새 단위 테스트 1~9 (R1~R5, 병렬 dog와 cone, A 검사, D 직접 검사, E 직접 검사) |
| `packages/NuriNetwork/test/runtests.jl` | `network_robustness.jl`을 포함한다 |
| `packages/NuriNetwork/test/dependent_states.jl` | 기존 테스트 변경 (명세 표): 비선형 RC가 오류 없이 돌고 두 커패시터 전압 차 ≤ 1e-12 |
| `packages/NuriNetwork/test/cone_clutch.jl` | 기존 테스트 변경 (명세 표): `next_mode(... (2, 0), 2, ...)` 검사를 v_S = −0.1 m/s, 위치 −1e-6 m 점으로 한다. 기대값 (2, −1)은 그대로 |

디버그 출력 (`NURI_DEBUG_NULL`)은 옮기지 않았다.

### 후속 작업 (명세의 C 문턱과 시험 10)

| 파일 | 설명 |
|---|---|
| `packages/NuriNetwork/src/impulse_reset.jl` | C 문턱: `check_impulse_response(block, response, free_rates)`의 문턱을 1e-12 max(max\|response\|, max\|free_rates\|)로 바꿨다. `impulse_reset!`이 자유 모드 상태 미분 `free_rates`를 인자로 넘긴다. 이유는 함수 위 주석에 썼다 |
| `packages/NuriNetwork/test/network_robustness.jl` | 단위 테스트 10 ("C 문턱"): `double_sided_system("clutch")`를 NDF rtol 1e-8 (atol 1e-11), t_end 3, `n_steps` 3000으로 풀어 오류가 없고 끝 ω_HA가 Simscape 0.0432495184와 상대 1e-5 안인지 검사한다. 도우미 `double_sided_dog`, `double_sided_detent`, `double_sided_system`을 `prototypes/046-synchronizer/ds_nuri.jl`의 `ds_dog`, `ds_system`과 `sy_nuri_defs.jl`의 `sy_detent`에서 옮겼다 (prototype 파일은 include하지 않는다). 파일 맨 위 주석의 경로를 `prototypes/046-synchronizer`로 고쳤다 |

## 테스트 결과

테스트를 실행하지 못했다. 이 세션에는 파일 읽기와 쓰기 도구만 있었고 Julia와 셸 명령을 실행할 수 없었다. 전체 테스트, 벤치마크, 관측 수렴 차수를 확인하지 못했다. 검수 에이전트가 `Pkg.test()`와 `benchmarks/run.jl`을 실행해야 한다.

후속 작업 (C 문턱, 시험 10)도 실행하지 못했다. 시험 10이 오류 없이 돌고 끝 ω_HA가 0.0432495184와 상대 1e-5 안인지, 기존 충격량 되맞춤 시험과 벤치마크가 바뀌지 않는지는 검수 에이전트가 확인해야 한다.


코드는 `prototypes/044-network-robustness/experiment_core.patch`의 동작을 명세 글에 맞춰 옮겼고, 그 패치가 통과한 벤치마크 결과를 근거로 한다. 아래는 실행해 확인해야 할 점이다.

- 새 단위 테스트의 허용 오차는 모두 명세의 값이다. 바꾸지 않았다.
- 벤치마크에서 바뀌는 줄은 `expected_benchmark_changes.diff`의 DETENT rtol 1e-6 네 줄이어야 한다.

## 명세와 다른 점

- `check_structural_null`의 서명은 `(left_null, jacobian, block, modes, t)`다. 명세 단위 테스트 7이 함수를 직접 부르므로 오류 문장의 모드 목록을 위해 `block`과 `modes`를 받는다. 테스트는 작은 회로망의 `NetworkBlock`과 `work.modes`로 부른다.
- 명세의 B.5는 `DependentStateReduction`에 "W 전체와 Vᵀ"를 더한다고 썼다. 필드 이름은 `full_left_null`, `identity_rows`로 정했다. 비선형 풀이용 작업 벡터 `newton_step`도 더했다.
- 명세 단위 테스트 6의 기록 개수는 쓰지 않았다. `n_steps=10`으로 했다.
- 후속 작업의 시험 10은 `double_sided_detent`를 따로 두었다. `synchronizer_detent`와 같은 표이지만 명세가 `sy_detent`를 옮기라고 해서 초기 위치 인자를 가진 복사본을 만들었다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Julia를 실행할 수 없어 새 코드와 테스트를 확인하지 못했다 | 이 세션에는 파일 읽기와 쓰기 도구만 있다 | 검수 에이전트의 시험 패치와 기존 코드의 패턴을 따라 옮겼다. 실행 확인은 검수 에이전트가 한다 | 결정 대기 중 |
| 상태가 없는 회로망 (예: 같은 전압의 전압원 둘이 병렬)에서 C = Wᵀ B_x가 열이 0개인 행렬이다 | 겹친 제약 검사 `null_space(transpose(C))`가 W 전체를 겹친 제약으로 본다 | 시험 패치와 같은 코드다. 그런 회로가 지금 "singular network equations"로 끝나는지 풀리는지는 확인하지 못했다. 땅에 연결되지 않은 섬 (R5)은 V에 절점 성분이 있어 오류로 남는다 | 결정 대기 중 |

두 번째 행의 설명: 같은 전압의 병렬 전압원 둘은 새 규칙에서 전류를 똑같이 나눠 풀릴 수 있다 (지금은 오류). 명세의 "지금 오류로 끝나는 경우만 바꾼다"에 맞는 변화이지만 기존 테스트가 그 오류를 단언하면 실패한다. 기존 `packages/NuriNetwork/test`에서 "singular network equations"를 단언하는 곳은 찾지 못했다 (검색: `singular`).

## 질문

없음
