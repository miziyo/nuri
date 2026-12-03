# 045 보고서

## 구현한 것

- `packages/NuriNetwork/src/component_interface.jl`: 인터페이스 함수 `probes_zero_guard_after_events(component, local_guard)` (기본 `false`)와 docstring.
- `packages/NuriNetwork/src/NuriNetwork.jl`: 위 함수를 `resets_while_settling`이 있는 export 문에 더했다.
- `packages/NuriNetwork/src/cone_clutch.jl`: `probes_zero_guard_after_events(::ConeClutch{:conserving}, local_guard) = local_guard <= 2` (연결 감시 함수 1, 2). 이유는 주석에 썼다.
- `packages/NuriNetwork/src/mode_settling.jl`: `settle_network_modes!` (키워드)와 `settle_one_mode!` (인자)에 `after_event=false`를 더했다. 참이면 값이 정확히 0이고 시험점이 있고 선언된 감시 함수만 본다. 거짓이면 이전과 같다.
- `packages/NuriNetwork/src/network_block.jl`: `NuriSystem.refresh_mode!`를 규칙대로 바꿨다 (첫 정리, 선언한 0 감시 함수 검사, 국소 시험점, 두 번째 정리). 도우미 `has_declared_zero_guard`, `declared_zero_guard_moved`, `zero_guard_probe_point`를 더했다. 희소·밀집 작업 공간 모두 같은 메서드이며 `solve_network!`, `guards!`(`visit_groups!`), `work.guard_values`를 같은 이름으로 쓴다.
- `packages/NuriNetwork/test/event_zero_guard.jl`: 새 단위 테스트 1~4. `packages/NuriNetwork/test/runtests.jl`에 `network_robustness.jl` 다음에 include했다.

## 테스트 결과

테스트를 실행하지 못했다. 이 세션에는 파일 읽기·쓰기 도구만 있고 Julia나 셸 명령을 실행할 수 없다. 전체 테스트, 벤치마크 2324줄 불변, 관측 수렴 차수 확인은 검수 에이전트가 실행해야 한다.

작성한 테스트 (검수 에이전트가 실행):

1. 재현 모델, DOPRI5·BDF·NDF (rtol 1e-8, atol 1e-11), t_end 1, `n_steps` 10: cone X 끝 값이 0.0005와 1e-8 안, 센서 속도가 −0.01과 1e-8 안, 사건 1개.
2. 계단 +0.01 N: 세 방법 모두 끝 cone X > 0.003.
3. 인터페이스: `ConeClutch(; shift_linkage=:conserving)`에서 1, 2는 true, 3~5는 false. `Inertia()`, `FrictionDogClutch()`는 1~3 모두 false.
4. SY3 (dog dynamicmodal), BDF rtol 1e-6, atol 1e-9, t_end 3, `n_steps` 3000: `result.t[2005]` = 2.004, 2005번째 행 6 (cone X)이 −3.68768e-6과 1e-6 안, 끝 ω_H가 0.0258236113과 상대 1e-4 안.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Julia를 실행할 수 없어 코드와 테스트를 검증하지 못했다 | 이 세션에는 파일 읽기·쓰기 도구만 있다 | 기존 코드 (`mode_settling.jl`, `network_block.jl`, `network_robustness.jl`)의 패턴을 따라 썼고 `experiment.patch`와 동작을 대조했다 | 결정 대기 중 |
| 새 메서드 docstring의 첫 줄 형식 | `test/cleanup.jl`이 첫 줄을 `^    [A-Za-z][A-Za-z0-9_!]*(\(|$)`로 검사하므로 `NuriSystem.refresh_mode!(...)`처럼 점이 있는 서명은 걸린다 | 첫 줄을 `    refresh_mode!(work, block::NetworkBlock, x, u, t)`로 썼다 | 해결 |

표 아래 설명:

- 시험 고침과 달라진 점: 시험 고침 (`experiment.patch`)의 `refresh_mode!` 본문을 명세 글대로 도우미 함수 셋으로 나눴다. 제어 흐름과 값은 같다. 시험점이 선언한 0 감시 함수를 하나도 움직이지 못한 채 δ 단계를 모두 지나면 마지막 시험점을 그대로 쓴다 (명세 3번).
- 테스트 2는 명세가 방법을 정하지 않아 테스트 1과 같은 세 방법으로 돌린다. 한 방법이 실패하면 검수 때 어느 방법인지 드러난다.
- 테스트 4의 행 번호는 `sy_nuri.jl`의 주석 (출력: sh (ω, θ), sr (ω, θ), dog X, cone X)에 따라 cone X를 6행으로 했다.

## 질문

없음
