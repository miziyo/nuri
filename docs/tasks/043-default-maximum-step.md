# 043 — 사건이 있는 시스템의 기본 최대 걸음 t_end/50 (Simulink 기본값)

먼저 `AGENTS.md`, `docs/problems/042-friction-clutch-settling.md`(0.4 D4: 결함과 사용자 결정), `docs/problems/040-modal-dog-clutch.md`(0.8), `docs/tasks/032-driveline-clutches.md`(C6의 최대 걸음)를 읽는다. 참고: `prototypes/043-default-maximum-step/experiment.patch`(검수 에이전트의 시험 고침), `prototypes/043-default-maximum-step/expected_benchmark_changes.diff`(시험 고침으로 바뀐 기존 벤치마크 줄).

## 목표

사건 (감시 함수 또는 영점 교차 블록)이 있는 시스템을 가변 간격 적분법 (DormandPrince, BDF, NDF)으로 풀 때, 사용자가 최대 걸음을 주지 않으면 최대 걸음을 t_end/50으로 둔다. Simulink 가변 간격 풀이기의 기본 최대 걸음 ("auto" = (t_end − t_start)/50)과 같다.

## 배경 (결함 D4, 사용자 결정 2026-12-03)

- 상태가 거의 변하지 않는 동안 (예: 링이 멈춤에 붙은 동안) 걸음이 한없이 커진다. 입력에만 기대는 감시 함수 (예: 사인 힘이 정하는 접촉 반력)가 한 걸음 안에서 0을 두 번 지나면 걸음 양 끝이 모두 음수라 사건을 놓친다. 040 MD3 DOPRI5 rtol 1e-7~1e-9가 0.75 s의 떠남을 놓쳐 끝 값이 1.18 틀렸다. 032 C6도 같은 결함이라 fixture가 최대 걸음 t_end/50을 따로 준다.
- 사용자 결정: 두 안 중 (a) "사건이 있는 시스템의 기본 최대 걸음 t_end/50". Simscape 비교 모델은 이미 Simulink 기본값 (MaxStep auto)으로 돈다. 그래서 같은 조건이 되고, 사인만이 아니라 모든 입력에 효과가 있다.
- 검수 에이전트의 시험 고침 (`experiment.patch`): 테스트 모두 통과, 벤치마크 2324개 모두 통과 (한계 안). 기존 줄 121개의 값이 바뀌었다 (`expected_benchmark_changes.diff`). 오차를 가진 값 807개 중 같음 683, 작아짐 76, 커짐 48 (최대 CONE K1 DOPRI5 rtol 1e-6: 3.2e-6 → 6.3e-6, 한계 안). 사건 수가 바뀐 줄 1개 (FRICTION_DOG_CLUTCH FC1 NDF rtol 1e-6: 11 → 10, 이 줄은 B3 검사 대상이 아니다). 전체 벤치마크 시간 11분 35초 → 11분 53초. 039 backlash_dog_clutch 번갈아 속도 판정 3회차: 최대 0.55 (039의 10회차 최대 0.55와 같다).

## 구현할 것

1. `packages/NuriSystem/src/simulate_events.jl` `simulate_events`: 적분법을 정하는 단계 (지금 `history_simulation_method` 다음)에서 아래 규칙을 쓴다. 한 곳의 도우미 함수 (예: `event_simulation_method(system, method, t_end)`)로 만들고 docstring에 규칙과 이유 (D4, Simulink 기본값)를 쓴다.
   - 적분법이 DormandPrince, BDF, NDF이고 사용자가 준 최대 걸음이 없으면 (받은 `method.maximum_step_s`가 Inf), 최대 걸음 = min(블록이 요구하는 최대 걸음 (`block_maximum_step_s`의 최소), t_end/50).
   - 사용자가 최대 걸음을 주었으면 (유한) 지금처럼 min(사용자 값, 블록 최대 걸음)을 쓴다 (t_end/50을 더하지 않는다. Simulink에서 사용자 MaxStep이 auto를 대신하는 것과 같다).
   - 고정 간격 적분법 (Euler, Heun, RK4)은 바꾸지 않는다.
   - 사건이 없는 시스템 (`simulate`의 사건 없는 경로)은 바꾸지 않는다.
2. `simulate`의 docstring과 `simulate_events`의 주석에 기본 최대 걸음을 적는다. 케이스 파일의 `simulation.maximum_step` 키 설명 (있으면)도 고친다.
3. 기존 fixture의 최대 걸음 도우미 (`clutch_fixtures.jl`의 C6, `modal_dog_clutch_fixtures.jl`의 MD3)는 그대로 둔다 (같은 값이라 결과가 같다). docstring에 "043 뒤에는 기본값과 같다"는 한 줄을 더한다.
4. 단위 테스트 (`packages/NuriSystem/test/default_maximum_step.jl`, `runtests.jl`에 더한다):
   1. 도우미 직접 검사: 사건이 있는 시스템 (예: `Step` 블록 하나와 적분기)에서 `DormandPrince()` → maximum_step_s = t_end/50 (t_end 4이면 0.08). `BDF(; maximum_step_s=1.0)` → 1.0. `NDF(; maximum_step_s=0.01)` → 0.01. 지연 블록 (`ConstantDelay`, 지연 0.03 s)이 있는 사건 시스템, t_end 10 → 0.03. 같은 시스템 t_end 1 → 0.02. `RK4()`는 그대로.
   2. 040 MD3 (`build_modal_dog_clutch_system("MD3")`)을 최대 걸음 도우미 없이 `DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)`로 풀면 사건 6개이고 기준해 상대 오차 ≤ 6e-10 (040 B1 한계). 고치기 전에는 끝 값이 1.18 틀렸다.
   3. 032 C6을 `clutch_method` 없이 `DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)`로 풀면 `clutch_method`를 쓴 결과와 `==`이다 (같은 최대 걸음).

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 새 단위 테스트 통과, 루트 `Pkg.test()` 통과.
2. 벤치마크 2324개 통과. 기존 줄 중 바뀌는 줄은 `expected_benchmark_changes.diff`의 121줄이고, 그 값과 같아야 한다 (실행 시간 값 제외). 위 "구현할 것" 1의 규칙이 시험 고침 (블록 최대 걸음이 유한하면 t_end/50을 더하지 않음)과 다른 경우 (사건과 지연 블록이 함께 있는 시스템)에 다른 줄이 바뀌면 보고서에 적는다.
3. 기존 CLI 예제 출력: 사건이 있는 예제는 값이 바뀔 수 있다. 예제 출력을 문자 비교하는 기존 테스트가 실패하면 기준값을 바꾸지 말고 보고서의 "질문"에 적는다.

## 기존 테스트 변경

없음 (검수 에이전트의 시험 고침으로 기존 테스트가 모두 통과했다).

## 범위 밖

- 사건이 없는 시스템의 기본 최대 걸음 (Simulink는 이때도 t_end/50을 쓴다): 사건 놓침 결함이 없으므로 바꾸지 않는다.
- 최대 걸음을 끄는 방법 (사용자가 "제한 없음"을 고르는 키): 필요하면 다른 작업.
- D3 (사건 재시작 δ 안의 교차): 042에서 버림.

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 기본 최대 걸음 t_end/50 | 사용자 결정 (042 0.4). Simulink 기본값과 같아 속도 비교 조건이 같다 | 032 C6, 040 MD3의 모델별 우회 |
| 사건이 있는 시스템에만 | 결함은 사건 탐지에서만 생긴다. 사건 없는 결과는 바꾸지 않는다 | 사용자에게 설명한 안 (a) |
| 사용자 최대 걸음이 있으면 기본값을 더하지 않는다 | Simulink에서 사용자 MaxStep은 auto를 대신한다 | Simulink 설정 |
| 기존 fixture 도우미를 남긴다 | 같은 값이라 결과가 같고, 지우면 벤치마크·테스트 코드를 많이 고쳐야 한다 | — |
