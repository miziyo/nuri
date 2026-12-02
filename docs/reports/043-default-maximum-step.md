# 043 보고서

## 구현한 것

| 파일 | 내용 |
|---|---|
| `packages/NuriSystem/src/simulate_events.jl` | 도우미 `event_simulation_method(system, method, t_end)`를 더했다. `simulate_events`가 `history_simulation_method` 호출 대신 이 도우미를 부른다. 사용자 값은 `history_simulation_method`가 블록 상한과 합치기 전에 읽는다. 사용자 값이 없는 DormandPrince, BDF, NDF는 `with_maximum_step(method, t_end/50)`을 쓴다 (기존 상한이 블록 상한이면 min이 된다). 사용자 값이 유한하면 그대로 둔다. Euler, Heun, RK4는 바꾸지 않는다. docstring에 규칙과 이유 (D4, Simulink 기본값)를 적었다. |
| `packages/NuriSystem/src/simulate.jl` | `simulate` docstring에 사건이 있는 시스템의 기본 최대 걸음을 적었다. |
| `benchmarks/clutch_fixtures.jl`, `benchmarks/modal_dog_clutch_fixtures.jl` | `clutch_method`와 `modal_dog_clutch_method`의 docstring에 "043 뒤에는 기본값과 같다"를 더했다. 코드는 그대로다. |
| `packages/NuriSystem/test/default_maximum_step.jl` | 새 단위 테스트 (아래). |
| `packages/NuriSystem/test/runtests.jl` | `include("default_maximum_step.jl")` 한 줄을 더했다. |

케이스 파일의 `simulation.maximum_step` 키는 코드와 문서 어디에도 설명 문장이 없어서 (`case_solver.jl`은 값을 읽기만 한다) 고치지 않았다.

새 테스트 (`default_maximum_step.jl`):

1. 도우미 직접 검사: `Step` 블록과 `Integrator` 시스템에서 `DormandPrince()`, `BDF()`, `NDF()`는 t_end 4일 때 4/50 (0.08). `BDF(; maximum_step_s=1.0)`은 1.0, `NDF(; maximum_step_s=0.01)`은 0.01. `RK4()`, `Euler()`, `Heun()`은 그대로. 허용 오차 설정은 유지된다. `ConstantDelay` (0.03 s) 시스템에서 t_end 10은 0.03, t_end 1은 0.02. 사용자 값 0.5와 0.01일 때는 0.03과 0.01 (명세 목록에는 없고 규칙 확인용으로 더했다).
2. 040 MD3: `modal_dog_clutch_method` 없이 `DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)`로 풀면 사건 6개, 기준해 상대 오차 ≤ 6e-10.
3. 032 C6: `clutch_method` 없이 같은 DOPRI5 설정으로 풀면 `clutch_method`를 쓴 결과와 `==`이다. 사건 목록이 비어 있지 않은 것도 검사한다.

fixture 모듈은 다른 패키지 시험 (NuriNetwork)이 같은 이름의 모듈을 Main에 만들기 때문에, 모듈 재정의를 피하려고 이 파일 전용 모듈 `DefaultMaximumStepFixtures` 안에서 `include`한다.

## 테스트 결과

이 세션에서는 파일 읽기와 쓰기 도구만 있어서 Julia를 실행하지 못했다. 단위 테스트, 루트 `Pkg.test()`, 벤치마크, CLI 예제를 하나도 실행하지 않았다. 관측 수렴 차수도 없다. 검수 에이전트가 실행해야 한다.

코드는 읽기만으로 확인했다. 확인한 내용:
- `with_maximum_step`은 min(기존, 새 값)을 돌려준다 (`dormand_prince.jl`, `ode_problem.jl`).
- 새 코드에 `if !(`, `== true`, `== false`, 삼항 연산자, 한 줄 `&&`/`||` 사슬이 없다. 새 파일은 `#`로 시작하고 docstring 첫 줄이 4칸 들여 쓴 함수 서명이다 (`test/cleanup.jl` 규칙).

## 명세와 다른 점

없음. 단, 아래 "겪은 문제" 1번은 합격 기준 2의 예상과 같은 경우가 실제로 있다는 보고다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 테스트를 실행하지 못했다 | 이 세션에는 파일 읽기와 쓰기 도구만 있다 | 코드를 읽고 기존 패턴을 따라 썼다. 검수 에이전트가 실행한다 | 결정 대기 중 |
| 지연·추정기 블록이 있는 벤치마크 줄이 `expected_benchmark_changes.diff`와 다를 수 있다 | 시험 고침은 블록 상한이 유한하면 t_end/50을 더하지 않았다. 명세 규칙은 min(블록 상한, t_end/50)이다. `benchmarks/delay_fixtures.jl`의 D1 (t_end 3 s, 블록 상한 0.23 s), D2 (2 s, 0.21 s), D3 (2.5 s, 0.2537 s)는 모두 t_end/50 (0.06, 0.04, 0.05 s)이 더 작다 | 명세 규칙대로 구현했다. 시험 고침 diff에 `DELAY` 줄이 없으므로 `bench_signal_delays.jl`의 `DELAY D1~D3` 27줄 (3모델 × 3방법 × 3 허용 오차)은 값이 바뀔 것이다. 기준해 오차 한계 (`REFERENCE_LIMITS`)를 넘는지 알 수 없다 | 결정 대기 중 |
| `examples/system/ps_delay_feedback.toml` (지연 0.21 s, t_end 2 s)과 지연 블록이 있는 다른 시스템의 최대 걸음도 0.21 s에서 0.04 s로 줄어든다 | 위와 같다 | 사용자가 `maximum_step`을 준 시험 (`signal_delays.jl`의 0.05)은 그대로다. 예제 출력을 문자로 비교하는 시험이 있으면 값이 바뀔 수 있다. 실행하지 못해서 확인하지 못했다 | 결정 대기 중 |
| 새 시험의 3, 4번이 `NuriNetwork` fixture를 쓰는데 `NuriSystem`의 `Project.toml`에는 `NuriNetwork`가 없다 (NuriNetwork가 NuriSystem에 의존한다) | 명세가 시험 파일을 `packages/NuriSystem/test/`에 두라고 했다. `Project.toml`은 고칠 수 없다 | 명세대로 두었다. 루트 `Pkg.test()`와 `test/runtests.jl`은 루트 환경에서 모든 패키지 시험을 `include`하므로 동작할 것이다. `NuriSystem`만 따로 시험하면 `NuriNetwork`를 찾지 못해 실패한다 | 결정 대기 중 |

## 질문

1. 시험 3, 4번 (MD3, C6)은 `NuriNetwork` fixture가 필요하다. `packages/NuriNetwork/test/`로 옮기는 편이 맞는가? 지금은 명세대로 `NuriSystem/test/default_maximum_step.jl`에 있다.
2. 시험 고침과 명세 규칙의 차이로 `DELAY D1~D3` 줄이 바뀐다. 이 줄이 기존 한계를 넘으면 한계를 바꾸지 않고 보고한다. 명세 규칙 (min)을 유지하는가, 시험 고침 (블록 상한이 유한하면 t_end/50을 더하지 않음)으로 바꾸는가?
