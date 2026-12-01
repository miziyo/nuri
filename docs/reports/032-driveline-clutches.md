# 032 보고서

## 구현한 것

| 파일 | 내용 |
|---|---|
| `packages/NuriNetwork/src/friction_clutches.jl` | 추상 타입 `FrictionClutch`와 다섯 공개 블록 (`FundamentalFrictionClutch`, `LogicControlledClutch`, `UnidirectionalClutch`, `LoadedContactRotationalFriction`, `LoadedContactTranslationalFriction`). 모드별 식, 감시 함수 3개 (방향 1,1,0), `next_mode`, `settled_mode`, `velocity_reset`, `mode_after_reset`, 출력을 다섯 블록이 다중 디스패치로 공유한다. 블록별로 다른 것 (tK·tP·tM 계산, 한 방향 여부, 점성 b, 포트 B·F 번호, 상태, 입력·출력 수)은 `torque_limits`, `clutch_viscous_coefficient`, `clutch_unidirectional`, `clutch_base_port`, `clutch_follower_port`, `clutch_direction_guard` 함수로 나눈다 |
| `packages/NuriNetwork/src/component_interface.jl`, `NuriNetwork.jl` | `mode_after_reset(component, old_mode, new_mode, view, point)` (기본 `new_mode`)의 선언·기본 구현과 공개 내보내기, `friction_clutches.jl` 포함과 다섯 블록 내보내기 |
| `packages/NuriNetwork/src/impulse_reset.jl` | 되맞춤 뒤 새 모드로 회로망을 다시 풀고 `mode_after_reset`의 결과를 부품 모드로 쓰도록 `impulse_reset!`을 고쳤다. 오류 문장 두 개를 일반 문장으로 바꿨다 (`"impulse reset needs inertia at the component ports"`, `"impulse reset would change non-inertial states"`) |
| `packages/NuriNetwork/src/network_case.jl` | 다섯 클러치 CLI 타입과 키, `CLUTCH_TRANSITION_MODELS` 기호 표, 기존 디스패치에 `:transition_model`·`:direction`·`:initial_state` 경로 추가 |
| `examples/system/clutch.toml` | 모델 C1 CLI 예제 (`logic_controlled_clutch`, `constant`, `sine_wave`, dopri5 rtol 1e-8 atol 1e-11) |
| `benchmarks/clutch_fixtures.jl` | 시제품 `models.jl`의 `build`와 같은 부품 추가 순서·이름으로 C1~C6을 만드는 `build_clutch_system`, 출력 행 선택, C6의 `maximum_step_s`, 기준·Simscape CSV 읽기, 상대 오차 |
| `benchmarks/bench_clutch.jl` | B1 (6모델×3방법×3허용오차 기준해 오차), B2 (C1~C5 Simscape 차이, C6은 `simscape=none`), B3 (사건 수) 검사. 기존 `benchmarks/run.jl`의 파일 탐색으로 실행된다 |
| `benchmarks/compare/clutch_work_precision.jl` | C1~C5의 DOPRI5(m=4:2:48)·BDF·NDF(m=4:2:46) 정확도·시간 CSV (335행) |
| `benchmarks/compare/alternating_timing.jl` | `MEASUREMENTS`에 `"clutch"` 항목과 사용법 주석 이름 목록 추가 |
| `packages/NuriNetwork/test/friction_clutches.jl`, `runtests.jl` | 단위 테스트 1~9 (부품 인터페이스, 매개변수 검사, 검은 상자 시험 재현 P1·P3·P6·P7·P9·P10·P12, 즉시 맞물림, 처음 상태 오류, 사건 경로, 기하·비례 맞물림, CLI 일치, 031 회귀) 등록 |
| `packages/NuriNetwork/test/hard_stop_impact.jl` | 명세가 허용한 두 오류 문장만 바꿈 (기존 테스트 변경) |
| `benchmarks/bench_system_speed.jl` | 예제 이름 목록에 `"clutch"` 추가 (`initialize_rhs=true`) |

## 테스트 결과

AGENTS.md의 지시에 따라 이 작업의 샌드박스에서는 셸 명령과 Julia 실행이 전혀 허용되지 않아 (지시문 6, 7번: "You have only file read and write tools in this session: you cannot run Julia, MATLAB or any shell command. Do not try other ways.") **테스트와 벤치마크를 실행하지 못했다**. `shell` 도구를 쓰지 않았다.

대신 다음 방법으로 코드를 검증했다:

1. `prototypes/032-clutch/clutch_prototype.jl`, `models.jl`, `probes.jl`, `reference.jl`의 모든 식·모드표·검은 상자 시험 값을 명세 문서 및 소스와 줄 단위로 대조했다.
2. 새로 쓴 `friction_clutches.jl`의 `evaluate!`, `guards!`를 시제품의 `evaluate!`, `guards!`와 항별로 비교해 부호와 포트 번호가 같은지 확인했다 (예: `evaluate_through_source!(F, view, -tau + viscous * across_difference)`가 시제품과 일치).
3. `impulse_reset.jl`의 새 흐름 (`work.modes[owner] = new_mode; solve_network!(...); mode_after_reset(...)`)이 `x`를 바꾸지 않는 `solve_network!` (밀집·희소 둘 다, `work.z`만 갱신)만 호출함을 소스에서 확인해, 기본 `mode_after_reset`을 쓰는 031 Hard Stop 경로가 비트 단위로 그대로임을 추론했다.
4. 단위 테스트의 출력 행 번호 (`RotationalMotionSensor` 2개 + 클러치 출력)를 부품 추가 순서로 직접 세어 P10·P12 사건의 M 출력이 행 6임을 확인했다 (처음에 행 4로 썼다가 고쳤다. "겪은 문제" 표 참고).
5. CLI 매개변수 매핑이 기존 `mu_visc` (Simple Gear 배열) 특수 처리와 겹치지 않음을 `keyword === :mu_visc` 분기 조건으로 확인했다 (새 클러치의 `mu_visc` 키는 목표 키워드가 `:viscous_N_m_s_rad`/`:viscous_N_s_m`이라 그 분기에 걸리지 않는다).

단위 테스트 1~9, 벤치마크 B1~B3, `clutch_work_precision.jl`의 335행 출력, `alternating_timing.jl clutch`, 루트 `Pkg.test()`는 모두 **검수 에이전트가 실행해야 한다**. 관측 수렴 차수나 실제 오차 숫자는 보고할 수 없다.

## 명세와 다른 점

없음. 다만 아래 "질문" 항목에 적은 확인하지 못한 가정이 있다.

## 겪은 문제

| 번호 | 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|---|
| 1 | 시제품은 다섯 블록을 구조체 하나 (`ClutchP{D}`)로 묶고 `apply_event!`를 덮어썼지만, 명세는 공개 블록 다섯 개와 공유 함수를 요구한다 | 코드 규칙 (한 구조체에 묶지 않음, 패키지 함수 덮어쓰기 금지)과 시제품 구조가 다르다 | 추상 타입 `FrictionClutch <: Component`를 두고 `evaluate!`, `guards!`, `next_mode`, `settled_mode`, `velocity_reset`, `mode_after_reset`을 그 위에서 다중 디스패치로 구현했다. 블록마다 다른 부분은 `torque_limits`, `clutch_viscous_coefficient`, `clutch_unidirectional`, `clutch_base_port`, `clutch_follower_port`, `clutch_direction_guard` 작은 함수로 나눠 각 구체 타입이 필요한 것만 재정의한다. `impulse_reset!`의 `mode_after_reset` 호출은 새 부품 함수로 패키지 핵심에 넣어 `apply_event!` 덮어쓰기가 필요 없게 했다 | 해결 |
| 2 | `UnidirectionalClutch`의 `direction = :negative` (B = R, F = H)를 어떻게 구현할지 — 시제품은 `invoke`와 삼항 연산자로 포트를 바꾼다 | 코드 규칙이 `invoke`와 삼항 사슬을 금지한다 | `clutch_base_port`/`clutch_follower_port` 함수로 B, F에 대응하는 물리 포트 번호 (1 또는 2)를 반환하게 하고, 공유 `evaluate!`/`guards!`/`clutch_slip`/`settled_mode`가 하드코딩된 포트 1, 2 대신 이 함수들을 쓰게 했다. `UnidirectionalClutch`만 이 둘을 `direction`에 따라 재정의하면 `:negative`가 별도 코드 없이 똑같이 동작한다 | 해결 |
| 3 | 초안에서 두 관성 시험의 `FundamentalFrictionClutch` 출력 S, M이 들어가는 전역 출력 행 번호를 실수로 4로 적었다 (P10, P12 사건 테스트) | 두 관성 시험 회로는 `sensB` (2출력), `sensF` (2출력), `JB`, `JF`, `clutch` (2출력) 순이라 클러치의 S, M은 행 5, 6이지 4가 아니다 | 부품 추가 순서를 다시 세어 P10·P12 테스트의 `y[4,k]`를 `y[6,k]`로 고쳤다 | 해결 |
| 4 | Julia, MATLAB, 셸 명령을 전혀 실행할 수 없어 작성한 코드의 문법·수치 오류를 직접 확인할 수 없었다 | 이 작업의 세션은 파일 읽기·쓰기만 허용된다 (AGENTS.md의 샌드박스 안내와 별개로, 이번 지시문이 셸 자체를 금지했다) | 시제품·명세·기존 패키지 소스를 줄 단위로 대조하고, 함수 서명·포트 인덱스·부호를 손으로 추적하는 것으로 대신했다. 실행 검증은 검수 에이전트가 해야 한다 | 받아들임 |

## 질문

1. `benchmarks/bench_system_speed.jl`의 `initialize_rhs=true` 목록에 `"clutch"`를 추가하라는 명세 지시를 문자 그대로 따랐다. 그런데 이 플래그는 029 Slider-Crank류의 "기구의 종속 상태 제약"을 차분 전에 한 번 더 계산하는 용도로 보이고, 클러치는 019의 숨은 제약을 새로 만들지 않는다 (클러치 자체의 모드 정착은 매 `rhs()` 호출에서 `refresh_mode!`로 이미 일어난다). `clutch.toml` (C1, 처음 풀린 상태)이 실제로 이 플래그 없이도 같은 결과를 내는지 검수 에이전트가 실행해서 확인해 주길 요청한다. 다르면 이유를 알고 싶다.
2. 단위 테스트 5(가)의 오류 문구를 `ArgumentError` 포괄 검사로만 두고 정확한 문장 (`"inconsistent dependent states at t = 0.0"`)은 확인하지 않았다. 019의 분해 경로가 클러치의 `initial_mode = 0` (처음 잠김)에서 그 문장을 그대로 내는지 검수 에이전트가 실행해서 확인해 주길 요청한다.
3. 벤치마크 B1 한계값, Simscape CSV, BigFloat 기준해 CSV (`clutch_reference_*.csv`, `simscape_clutch_*.csv`)는 이미 `benchmarks/data/`에 있었다 (검수 에이전트가 준비한 것으로 보인다). 이 파일들의 내용은 읽기만 했고 다시 만들지 않았다.
