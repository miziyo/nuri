# 040 보고서

이 세션에서는 파일 읽기와 쓰기 도구만 쓸 수 있었다. Julia, MATLAB, 셸 명령을 실행하지 못했다. 아래 코드는 한 번도 실행하지 않았다. 검수 에이전트가 전체 테스트와 벤치마크를 처음 실행한다.

## 구현한 것

| 파일 | 내용 |
|---|---|
| `packages/NuriNetwork/src/component_interface.jl` | `velocity_reset` docstring에 넷째 값(경로)을 적었다. 새 공개 함수 `reset_channel_velocity(component, channel, view, point)` (기본값 `across_difference`), `reset_channel_state(component, channel)` (기본값 1), `reset_free_mode(component, mode, channel)`, `reset_probe_mode(component, mode, channel)` (기본값은 각각 경로를 보지 않는 2인자 판)을 docstring과 함께 더했다. |
| `packages/NuriNetwork/src/impulse_reset.jl` | 요청을 인덱스로 읽는다 (3개 또는 4개 값, 넷째 값이 경로, 없으면 1). 위 네 함수를 경로와 함께 부른다. 계산 순서는 그대로다. 경로 1의 기본값은 이전 코드와 같은 식이다 (`across_difference(point, view)`, 상태 1, 2인자 모드 함수). |
| `packages/NuriNetwork/src/modal_dog_clutch.jl` (새 파일) | `ModalDogClutch`: 생성자 키워드와 기본값, 검사, 모드 인코드·디코드 (`modal_dog_mode`, `modal_dog_mode_parts`), `evaluate!` (J 포함, 배열을 만들지 않는다), `state_derivatives!`, `component_outputs!`, `guards!` (감시 함수 7개), `velocity_reset` (4개 값), `next_mode` (5인자), `initial_mode`, 경로별 `reset_free_mode`, `reset_probe_mode`, `reset_channel_velocity`. 파일 머리 주석과 docstring에 모드 표와 감시 함수 표를 적었다. 시제품의 `CONTACT_SIGN`과 `@eval` 패치는 없다. |
| `packages/NuriNetwork/src/NuriNetwork.jl` | `include("modal_dog_clutch.jl")` (backlash 다음)과 `ModalDogClutch`, `reset_channel_velocity`, `reset_channel_state` 내보내기. |
| `packages/NuriNetwork/src/network_case.jl` | `DOG_CLUTCH_COMPONENTS`에 `dynamicmodal=(ModalDogClutch, (...))`를 셋째로 더했다. 키 13개는 명세 표와 같고 `shift_linkage` 키는 없다. |
| `examples/system/modal_dog_clutch.toml` | 모델 MD1 예제 (dopri5, rtol 1e-8, atol 1e-11, t_end 4, n_steps 100). 부품과 블록의 순서와 이름은 fixture MD1과 같다. |
| `benchmarks/modal_dog_clutch_fixtures.jl` | 모듈 `ModalDogClutchFixtures`. `build_modal_dog_clutch_system`, `modal_dog_clutch_method` (MD3에만 `with_maximum_step(method, 1.0 / 50)`, docstring에 이유), 검은 상자 시험 `build_modal_probe_system` (8개), 일반 시험 모델 `modal_probe_system`, 출력 행 [1, 3, 5, 6]과 [1, 2, 3, 5], 기준·Simscape·시험 CSV 읽기, 상대 오차, 사건 시각 빼기 (`modal_probe_keep_mask`, `modal_probe_differences`). |
| `benchmarks/bench_modal_dog_clutch.jl` | B1~B4. 줄 `MODAL_DOG_CLUTCH ...`와 `MODAL_PROBE ...`. |
| `benchmarks/compare/modal_dog_clutch_work_precision.jl` | MD1~MD3, dopri5 m = 4..48, bdf·ndf m = 4..46 (3 × 67 = 201줄). 자동 절대 허용치는 끈 기본값이고 `modal_dog_clutch_method`를 쓴다. |
| `benchmarks/compare/alternating_timing.jl` | `MEASUREMENTS`에 `"modal_dog_clutch"`와 사용법 주석의 이름 목록. |
| `benchmarks/bench_system_speed.jl` | 예제 이름 목록에 `"modal_dog_clutch"`. |
| `packages/NuriNetwork/test/modal_dog_clutch.jl` (새 파일), `packages/NuriNetwork/test/runtests.jl` | 단위 테스트 1~9와 `include`. |
| `packages/NuriNetwork/test/backlash_dog_clutch.jl`, `packages/NuriNetwork/test/dog_clutch.jl` | 명세 "기존 테스트 변경" 표대로 `model = "dynamicmodal"` 오류 검사를 `model = "clutch"`로 바꿨다 (오류 문장은 "unknown Dog Clutch model clutch; available: twomode, backlash, dynamicmodal"). 기준값과 허용 오차는 그대로다. |

Project.toml, Manifest.toml, `benchmarks/data`의 파일, `docs/tasks/`는 건드리지 않았다.

## 테스트 결과

테스트와 벤치마크를 실행하지 못했다. 이 세션에서 셸을 쓸 수 없어 Julia를 실행할 방법이 없었다. 따라서 관측 수렴 차수, 벤치마크 줄, 단위 테스트 통과 여부를 확인하지 못했다. 코드는 시제품 `dm_prototype.jl`, `dm_models.jl`, 039의 `backlash_dog_clutch*.jl`을 읽고 같은 패턴으로 썼다.

검수 에이전트가 실행할 명령:

```
julia --project=. -e "using Pkg; Pkg.test()"
julia --project=. benchmarks/run.jl
julia --project=. benchmarks/compare/modal_dog_clutch_work_precision.jl <결과.csv>
```

파일 내용을 읽어서 확인한 것: `test/cleanup.jl`이 금지하는 표기 (`if !(`, `== true`, `== false`)와 삼항 연산자는 새 파일에 없다. 새 파일은 모두 `#`로 시작하고 docstring 첫 줄은 4칸 들여쓴 서명이다.

## 명세와 다른 점

없음. 다만 명세에 정확한 이름이 없어 내가 정한 것이 아래에 있다.

- 모드 도우미 이름은 `modal_dog_mode`, `modal_dog_mode_parts`다. 단위 테스트가 이 이름을 쓴다.
- fixtures 파일에 `build_modal_probe_system` 외에 `modal_probe_system(clutch; ...)`를 내보냈다. 단위 테스트 4 (N2, S1, S5, 뒤 멈춤 없음, 거울)가 B4 표에 없는 값으로 시험 모델을 만들어야 해서 필요하다.
- `ModalDogClutch`는 `reset_channel_state`를 재정의하지 않는다. 명세가 두 경로 모두 상태 1이라고 했고 기본값이 1이다.
- B3은 명세 표대로 9개 풀이 모두의 사건 수를 검사한다 (039는 rtol 1e-10만 검사).
- B4의 뺀 기록 수는 `skipped <= 표의 값`으로 검사한다 (039와 같다). 사건 수는 `==`다.
- 단위 테스트 5의 "T = 0" 검사는 `<= 1e-12`로 썼다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 테스트와 벤치마크를 실행하지 못했다 | 이 세션에는 파일 읽기·쓰기 도구만 있고 셸이 없다 | 시제품과 039 구현을 읽고 같은 패턴으로 썼다. 실행 검증은 검수 에이전트가 한다 | 결정 대기 중 |
| `impulse_reset!`의 `new_mode, target_velocity, snapped_position = request` 구조 분해가 4개 값 요청에서 실패한다 | 튜플 길이가 3이 아니다 | 인덱스로 읽고 `length(request) >= 4`일 때만 넷째 값을 경로로 쓴다. 3개 값이면 경로 1이다 | 해결 |
| 시제품의 `CONTACT_SIGN[]` (항상 1.0)과 `@eval` 패치를 패키지에 둘 수 없다 | 코드 규칙 (전역 가변 상태, 패치 금지) | `CONTACT_SIGN`을 없애고 접촉 반력 부호를 직접 썼다. 패치는 `component_interface.jl`과 `impulse_reset.jl`의 일반 메서드가 대신한다 | 해결 |
| 단위 테스트 4의 거울 검사가 1e-12 안에서 맞는지 확인하지 못했다 | 실행하지 못했다 | `direction = -1`이면 모든 곱이 정확히 부호만 바뀌어 계산이 대칭이므로 걸음 선택이 같을 것으로 보고 명세 값 (1e-12)을 그대로 썼다. 실패하면 허용 오차를 바꾸지 않고 결과를 보고해야 한다 | 결정 대기 중 |

## 질문

없음. 위 "겪은 문제"의 첫 행과 마지막 행은 실행 결과를 본 뒤 검수 에이전트가 확인해야 한다.
