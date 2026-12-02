# 041 보고서

## 구현한 것

| 파일 | 내용 |
|---|---|
| `packages/NuriNetwork/src/friction_dog_clutch.jl` (새 파일) | `FrictionDogClutch{L}` (L = `:ps`, `:conserving`), `FrictionClutch`의 하위 타입. 생성자 키워드와 기본값, 검사 (`backlash_positive_parameter`, `finite_mechanical_parameter` 재사용), 모드 인코드·디코드 (`friction_dog_mode`, `friction_dog_mode_parts`), zone·speed 판정, 한계 (tK, tP = 1.1 tK, tM), `evaluate!` (L마다 하나, 배열을 만들지 않는다), `state_derivatives!`, `component_outputs!`, `guards!` (감시 함수 7개), `next_mode` 5인자 (zone 맞춤과 작은 미끄럼 규칙 포함), `settled_mode`, `velocity_reset`, `reset_free_mode`, `reset_probe_mode`, `mode_after_reset`, `initial_mode`. 파일 머리 주석과 docstring에 식, 모드, 감시 함수를 적었다. 기존 `FrictionClutch` 코드는 바꾸지 않았다. |
| `packages/NuriNetwork/src/NuriNetwork.jl` | `include("friction_dog_clutch.jl")` (modal 다음)와 `FrictionDogClutch` 내보내기. |
| `packages/NuriNetwork/src/network_case.jl` | `DOG_CLUTCH_COMPONENTS`에 넷째 항목 `clutch=(FrictionDogClutch, (...))`. 키 14개는 명세 표대로다. 기존 `Symbol(value)` 분기가 `shift_linkage`와 `direction`을 처리한다. |
| `packages/NuriNetwork/test/friction_dog_clutch.jl` (새 파일), `packages/NuriNetwork/test/runtests.jl` | 단위 테스트 1~9와 `include`. |
| `packages/NuriNetwork/test/backlash_dog_clutch.jl`, `dog_clutch.jl`, `modal_dog_clutch.jl` | 명세 "기존 테스트 변경" 표대로 `model = "clutch"` 오류 검사를 `model = "rigid"`로 바꿨다 (오류 문장은 "unknown Dog Clutch model rigid; available: twomode, backlash, dynamicmodal, clutch"). 기준값과 허용 오차는 그대로다. |
| `benchmarks/friction_dog_clutch_fixtures.jl` (새 파일) | 모듈 `FrictionDogClutchFixtures`. FC1~FC3 (`build_friction_dog_clutch_system`), 검은 상자 시험 11개 (`build_friction_probe_system`), 시험 모델 조립 함수 (`friction_ps_probe_system`, `friction_conserving_probe_system`), 출력 행 [1, 3, 5, 6]과 [1, 2, 3, 5], 기준·Simscape·시험 CSV 읽기, 상대 오차, 끝 시각, 사건 시각 빼기 도우미. 부품 추가 순서와 이름은 시제품 `build_fc_system`, `friction_probe`, `conserving_probe`와 같다. |
| `benchmarks/bench_friction_dog_clutch.jl` (새 파일) | B1~B4. 줄 `FRICTION_DOG_CLUTCH ...`와 `FRICTION_PROBE ...`. 한계는 명세 표 그대로다. 사건 수는 rtol 1e-10에서만 검사한다 (명세 B3). |
| `benchmarks/compare/friction_dog_clutch_work_precision.jl` (새 파일) | FC1~FC3, dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46 (CSV 201줄). 자동 절대 허용치는 끈 기본값이다. |
| `benchmarks/compare/alternating_timing.jl` | `MEASUREMENTS`에 `"friction_dog_clutch"`와 사용법 주석의 이름 목록. |
| `benchmarks/bench_system_speed.jl` | 이름 목록에 `"friction_dog_clutch"`. |
| `examples/system/friction_dog_clutch.toml` (새 파일) | 모델 FC2 (fixture와 같은 부품, 순서, 이름). dopri5, rtol 1e-8, atol 1e-11, t_end 4, n_steps 100. |

## 테스트 결과

이 세션에는 파일 읽기·쓰기 도구만 있어서 Julia, MATLAB과 어떤 셸 명령도 실행하지 못했다. 테스트와 벤치마크를 실행하지 못했다. 관측 수렴 차수와 벤치마크 값도 없다. 검수 에이전트가 아래 명령으로 확인해야 한다.

```
julia --project=. -e "using Pkg; Pkg.test()"
julia --project=. benchmarks/run.jl
julia --project=. benchmarks/compare/friction_dog_clutch_work_precision.jl <결과.csv>
```

코드는 시제품 `fc_conserving.jl`의 동작과 기존 `ConeClutch{:conserving}`, `BacklashDogClutch`의 패턴을 읽고 옮겼다. 실행으로 확인하지 못한 곳은 아래 "겪은 문제"에 적었다.

## 명세와 다른 점

1. 단위 테스트 1의 "X0 0.0131 → 53"은 만들 수 없다 (아래 질문 1). 이 값은 `initial_mode`로 확인하지 않고 zone 판정 함수 `friction_dog_zone_of(clutch, 0.0131) == 5`로 확인하고, 생성 가능한 가장 큰 처음 위치 X0 = 0.013이 모드 43인 것을 `initial_mode`로 확인한다.
2. `next_mode`의 zone 맞춤 (아래 질문 2): "바뀌지 않을 때까지 되풀이"를 한 방향으로만 움직이게 했다. 허용 거리 안의 경계에서 무한 되풀이하지 않기 위해서다. 시제품이 멈추지 않는 경우에만 결과가 다르다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 테스트 1의 "X0 0.0131 → 53"과 테스트 2의 "X0 0.0131은 오류"가 서로 맞지 않는다 | 검사 규칙 0 ≤ dir X(0) ≤ gap + h가 zone 5 (u > gap + h)의 처음 위치를 막는다. zone 5는 처음 모드로 갈 수 없다 | 생성자는 검사 규칙대로 두고, 테스트 1은 zone 판정 함수와 X0 = 0.013 (모드 43)로 대신 확인했다 | 결정 대기 중 |
| 시제품 zone 맞춤 반복이 끝나지 않는 경우가 있다. u가 아래 경계 위 1e-12 (gap + h) 안에 있고 u′ < 0이면 zone − 1로 내려가고, 그 zone의 위 경계를 u가 넘었으므로 zone + 1로 되돌아와 되풀이한다 | 아래·위 조건이 같은 경계의 양쪽에서 동시에 참이 된다 | 처음 움직인 방향으로만 계속 움직이게 했다 (`moved`). 되풀이가 없는 경우는 시제품과 같다 | 결정 대기 중 |
| 테스트와 벤치마크를 실행하지 못했다 | 세션에 실행 도구가 없다 | 시제품과 기존 부품 (`ConeClutch`, `BacklashDogClutch`, `ModalDogClutch`)의 패턴을 그대로 따랐다. 호출하는 함수의 인자 순서 (`clutch_slip(component, point, view)`)와 TOML 키 (`ramp`의 `start_time`, `sine_wave`의 `frequency_angular`)는 기존 테스트에서 확인했다 | 우회 |
| 명세는 `direction`, `back_stop`을 "conserving만" 검사 목록에 두지만 "PS는 conserving 매개변수를 검사하지 않는다 (`BacklashDogClutch{:ps}`와 같다)"고도 쓴다 | `BacklashDogClutch`는 `direction`, `back_stop`의 종류를 PS에서도 검사하고 수치 매개변수만 PS에서 검사하지 않는다 | `BacklashDogClutch`와 같게 `direction`, `back_stop`, `initial_engaged`의 종류는 PS에서도 검사한다. 수치 매개변수는 PS에서 검사하지 않는다. 테스트는 두 해석 모두 통과한다 | 받아들임 |

## 질문

1. 단위 테스트 1은 "conserving 처음 모드: X0 0.0131 → 53"인데, 테스트 2와 "검사 (0 ≤ dir X(0) ≤ gap + h)"는 X0 0.0131을 오류로 정한다. 처음 위치가 zone 5일 수는 없으므로 53은 `initial_mode`로 나올 수 없다. 이 행을 지우거나 zone 판정 함수 시험으로 바꾸는 것이 맞는가, 아니면 검사 규칙을 바꾸는가? 지금은 전자로 구현했다.
2. zone 맞춤의 되풀이를 한 방향으로 제한한 것 (위 "겪은 문제" 2)을 명세 글에 반영할까?
