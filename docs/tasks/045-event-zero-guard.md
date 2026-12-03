# 045 — 사건 뒤 정확히 0인 감시 함수의 방향 (경계에 붙어 쉰 상태가 사건 순간 떠나는 경우)

먼저 `AGENTS.md`, `docs/tasks/034-cone-clutch.md`(`ConeClutch{:conserving}`의 연결 모드와 감시 함수), `docs/tasks/042-friction-clutch-settling.md`(범위 밖의 D3), `docs/problems/044-network-robustness.md`(2.2)를 읽는다. 참고: `prototypes/045-event-zero-guard/notes.md`(결함 경위와 시험 고침의 변천), `prototypes/045-event-zero-guard/experiment.patch`(검수 에이전트의 시험 고침. 동작은 이 명세의 글을 따른다), `prototypes/045-event-zero-guard/repro.jl`(재현 모델), `packages/NuriNetwork/src/mode_settling.jl`(모드 정리, 시작 시험점), `packages/NuriSystem/src/simulate_events.jl`(`start_event_modes!`: 시작 시험점을 만드는 방법).

## 목표

부품 상태가 감시 함수 경계에 정확히 붙어 쉬다가 (감시 값 = 0) 사건 순간부터 경계를 떠나면, 지금은 그 떠남을 놓친다. 모드 정리는 0을 양수로 보지 않고, 적분기의 교차 판정 (왼쪽 < 0, 오른쪽 ≥ 0)도 0에서 양수로 가는 변화를 교차로 보지 않는다. 그러면 옛 모드의 식이 경계 밖으로 이어져 틀린 힘을 낸다. 시작 때는 시험점 (t + δ)으로 이 방향을 정한다 (`start_event_modes!`). 같은 판정을 사건 뒤에도 하되, 그 판정을 선언한 부품의 감시 함수에만 쓴다.

## 배경

- 재현 (`repro.jl`): 질량 0.5 kg (s), `ConeClutch(; shift_linkage=:conserving, initial_position_m=0.003, linkage_viscous_N_s_m=0.0)` (B = b, F = f, S = s, 관성 1 kg·m² 둘), 힘 원천 (s) 입력 `Step(0.5, 0.0, -0.01; zero_crossing=true)`. 링은 간격 경계 (x = gap = 3 mm, 연결 모드 1, 감시 함수 1 = gap − x = 0)에 서 있다. 0.5 s부터 링은 접촉을 바로 떠나 자유 운동해야 한다: x(1) = 0.003 − ½ (0.01/0.5) 0.5² = 0.0005, v(1) = −0.01. 지금 (DOPRI5, BDF, NDF rtol 1e-8): 링이 연결 모드 1에 남아 스프링 k (x − gap)이 x = gap − 1e-8에 붙든다 (x(1) = 0.00299999).
- Synchronizer 손 조립 (`prototypes/046-synchronizer/sy_nuri.jl`, dog dynamicmodal, SY3) BDF rtol 1e-6: cone이 detent를 넘은 뒤 간격 경계에 붙어 쉬다가 2.0 s 힘 계단 뒤 약 5 ms 동안 경계에 붙든다. Simscape와 X2 상대 차이 0.857 (다른 적분법은 1e-5 아래).
- 시험 고침의 변천 (`notes.md`): (1) 042의 D3 고침 (재시작 점 값 < 0)은 값이 정확히 0이라 잡지 못한다. (2) 사건 뒤 모든 0 감시 함수에 시험점을 쓰면 cone 처음 잠김 테스트와 이상 다이오드 C21이 깨지고 기존 줄 65개가 바뀐다 (두 번째 정리에서 상관없는 감시 함수의 반올림 값이 모드를 바꾼다). (3) 선언한 감시 함수만 보는 지금 규칙: 기존 테스트와 벤치마크 2324줄이 문자까지 같다. (4) 재현 모델에서 δ = 1e-9 s의 위치 변화 (2e-20 m)가 0.003의 반올림 간격 (4.3e-19 m)보다 작아 판정이 안 된다. 감시 값이 그대로 0이면 δ를 100배씩 늘린다.

## 구현할 것

1. `component_interface.jl`: 새 인터페이스 함수 `probes_zero_guard_after_events(component, local_guard)` (기본 `false`). docstring: 사건 뒤 정확히 0인 감시 함수 local_guard의 방향을 시험점으로 정할지. 경계에 붙어 쉴 수 있는 위치 감시 함수에만 true를 쓴다. `NuriNetwork.jl`의 export 목록 (다른 인터페이스 함수와 같은 줄)에 더한다.
2. `cone_clutch.jl`: `probes_zero_guard_after_events(::ConeClutch{:conserving}, local_guard) = local_guard <= 2` (연결 감시 함수 1, 2). 이유를 주석에 쓴다.
3. `mode_settling.jl`: `settle_network_modes!`와 `settle_one_mode!`에 키워드 (또는 인자) `after_event=false`를 더한다. `after_event`가 참이면 `settle_one_mode!`는 감시 값이 정확히 0이고 시험점이 있고 `probes_zero_guard_after_events`가 참인 감시 함수만 본다 (나머지는 건너뛴다). 거짓이면 지금과 같다.
4. `network_block.jl` `NuriSystem.refresh_mode!(work, block::NetworkBlock, x, u, t)`:
   1. 지금처럼 `settle_network_modes!(work, block, x, u, t; reset=true)`.
   2. `work.guard_values` 중 정확히 0이고 그 부품이 선언한 감시 함수가 없으면 끝.
   3. 있으면 국소 시험점을 만든다: 입력 u를 고정하고 오일러 세 걸음 (x₀ = x, x_{i+1} = x_i + δ ẋ(x_i, t + i δ), `NuriSystem.simulation_derivatives!`), t_probe = t + 3δ. δ = s max(1, |t|) [s], s는 1e-9부터. 시험점에서 회로망을 풀고 감시 함수를 계산해, 선언한 0 감시 함수 중 하나라도 0이 아니면 그 시험점을 쓴다. 모두 그대로 0이면 s를 1e-7, 1e-5, 1e-3으로 늘려 되풀이한다 (마지막 시험점을 그대로 쓴다).
   4. `settle_network_modes!(work, block, x, u, t, (x_probe, u, t_probe); reset=true, after_event=true)`.
   5. docstring 또는 주석에 규칙과 이유 (경계에 붙어 쉰 상태, 반올림보다 작은 시험점 변화)를 쓴다.
5. `SparseNetworkWorkspace`에도 같은 메서드가 쓰인다 (지금 서명이 `Union{NetworkWorkspace, SparseNetworkWorkspace}`). 희소 경로에서 `solve_network!`, `guards!` 호출이 같은 이름으로 되는지 확인한다.

## 단위 테스트 (`packages/NuriNetwork/test/event_zero_guard.jl`, `runtests.jl`에 더한다)

1. 재현 모델 (`repro.jl`의 `zero_guard_system`), DOPRI5, BDF, NDF × rtol 1e-8 (atol 1e-11), t_end 1, `n_steps` 10: cone X (출력 3행) 끝 값이 0.0005와 1e-8 안, 센서 속도 (출력 1행) 끝 값이 −0.01과 1e-8 안. 사건 1개.
2. 0.5 s 계단을 +0.01 N (미는 쪽)으로 바꾸면 링은 링 접촉 쪽으로 간다: 끝 cone X > 0.003 (모드가 빈 구간으로 가지 않는다).
3. 인터페이스: `probes_zero_guard_after_events(ConeClutch(; shift_linkage=:conserving), 1)`과 `2`는 true, `3`~`5`는 false. 다른 부품 (예: `Inertia()`, `FrictionDogClutch()`)의 기본값은 false.
4. Synchronizer 손 조립 SY3 (044 테스트 `network_robustness.jl`의 R4 도우미를 다시 쓰거나 같은 모델을 옮긴다. dog dynamicmodal, 하중은 R4와 같다), BDF rtol 1e-6 (atol 1e-9), t_end 3, `n_steps` 3000: 2.004 s 기록 (2005번째)의 cone X (X2)가 Simscape 값 −3.68768e-6과 1e-6 안 (고치기 전 0.00299488). 끝 ω_H가 Simscape 0.0258236113과 상대 1e-4 안.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 새 단위 테스트 통과, 루트 `Pkg.test()` 통과.
2. 벤치마크 2324줄이 문자까지 불변 (실행 시간 값 제외). 기존 CLI 예제 출력 불변.

## 기존 테스트 변경

없음.

## 범위 밖

- 0이 아닌 반올림 수준 값 (예: −4e-30)에서 시작하는 교차: 042의 D3 고침 (재시작 점 값)은 c21_cutoff를 깨서 버렸다. Synchronizer의 detent 중심 매듭은 046에서 표로 피한다.
- 다른 부품의 선언 (hard stop, dog clutch 등): 필요한 결함이 나오면 그 작업에서 한다.
- 시스템 블록 (`NuriSystem`의 신호 블록)의 사건 뒤 시험점: 하지 않는다.

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 부품이 선언한 감시 함수에만 쓴다 | 모든 0 감시 함수에 쓰면 두 번째 정리가 상관없는 반올림 값으로 모드를 바꿔 기존 결과 65줄과 테스트 2곳이 깨졌다 | 042 D3 일반 고침 (c21_cutoff) |
| 시험점은 시작과 같은 오일러 세 걸음 | 정지 상태에서 떠나면 1차 도함수 (속도)가 0이라 가속도까지 봐야 한다 | `start_event_modes!` |
| δ를 0이 아닐 때까지 키운다 | 1e-9 s의 위치 변화가 상태 값의 반올림보다 작을 수 있다 (재현 2e-20 m < 4.3e-19 m) | `set_event_left!`의 0 감시 함수 처리 (δ를 10배씩) |
| cone은 연결 감시 함수만 | 간격 경계 (x = gap)와 뒤 멈춤 (x = 0)에 붙어 쉴 수 있는 것은 위치다. 클러치 감시 함수 (미끄럼, 토크 한계)는 032~042의 규칙이 맡는다 | 034, 042 |
