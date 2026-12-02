# 038 보고서

## 구현한 것

| 파일 | 설명 |
|---|---|
| `packages/NuriNetwork/src/dog_clutch.jl` | `DogClutch` (Two-mode. 포트 H, R, 입력 S, 출력 X, 내부 미지수 τ, 상태 없음, 감시 함수 셋 (1, 1, 1), 모드 1 잠김 / 2 풂 / 3 시험). `evaluate!`, `guards!`, `next_mode` (5인자), `velocity_reset`, `component_outputs!`, `reset_free_mode`, `reset_probe_mode`, `resets_while_settling` (true). 검사와 오류 문장은 명세 그대로다. docstring에 식, 모드, 단위, 검사를 적었다. |
| `packages/NuriNetwork/src/component_interface.jl` | `resets_while_settling(component)` (기본 false, docstring). |
| `packages/NuriNetwork/src/mode_settling.jl` | `settle_network_modes!`에 키워드 `reset=false`, `settle_one_mode!`에 인자 `reset=false`. 부품이 `resets_while_settling`이고 방향이 0이 아닌 감시 함수의 값이 양수이면, 회로망을 현재 점 p에서 다시 풀고 `velocity_reset`을 부른다. 요청이 있으면 `reset`이 참일 때 `impulse_reset!(p.x, ...)`를 하고 모드 바뀜으로 센다. `reset`이 거짓이면 그 감시 함수를 건너뛴다 (`continue`). 요청이 없으면 지금처럼 `next_mode`를 쓴다. |
| `packages/NuriNetwork/src/network_block.jl` | `refresh_mode!`, `start_mode!`의 `NetworkBlock` 메서드는 `reset=true`, `derivatives!`, `outputs!` 감싸개는 `settle_network_modes!`를 `reset=false`로 직접 부른다. |
| `packages/NuriNetwork/src/NuriNetwork.jl` | `include("dog_clutch.jl")` (`detents.jl` 뒤), `DogClutch`와 `resets_while_settling` export. |
| `packages/NuriNetwork/src/network_case.jl` | CLI 타입 `dog_clutch` (키 `model`, `shift_linkage_twomode`, `w_threshold`, `ring_hub_gap`, `tooth_height`, `engagement_overlap`). 새 표 `DOG_CLUTCH_MODELS = (twomode=:two_mode,)`와 `DOG_CLUTCH_LINKAGES = (logic=:logic, PS=:position)`. 키 `model`과 `shift_linkage_twomode`는 `constructor === DogClutch &&` 분기를 Hard Stop 분기 (`key === :model`) 앞에 두어 가른다. 알 수 없는 값은 `case_entry`의 기존 오류 문장 ("unknown Dog Clutch model ..."). `w_threshold`에는 유한 검사 도우미를 쓰지 않는다. |
| `examples/system/dog_clutch.toml` | 모델 G1 (`step` 셋 → `sum` → `physical_network`, `constant` 둘, dopri5, rtol 1e-8, atol 1e-11, t_end 5, n_steps 100, 계단 `zero_crossing = true`). 부품 순서와 블록 이름은 fixture G1과 같다. |
| `benchmarks/dog_clutch_fixtures.jl` | G1~G3 (시제품 `build_model`과 같은 부품 추가 순서와 이름), 출력 행 `[1, 3, 5]`, 기준·Simscape CSV 읽기, 상대 오차. |
| `benchmarks/bench_dog_clutch.jl` | B1~B3 (`DOG_CLUTCH` 줄). 한계는 명세 표 그대로다. |
| `benchmarks/compare/dog_clutch_work_precision.jl` | G1~G3 × dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46 (모델당 67줄, 모두 201줄). 자동 절대 허용치는 끈 기본값이다. |
| `benchmarks/compare/alternating_timing.jl` | `MEASUREMENTS`에 `"dog_clutch"` (MATLAB `simscape_dog_clutch_timing`, 쌍 셋, 보고만 할 쌍 없음)와 사용법 주석의 이름 목록. |
| `benchmarks/bench_system_speed.jl` | 별도 난수열 이름 목록에 `"dog_clutch"` 추가 (`system_speed.jl` "희소와 밀집 BDF 끝 값"과 `sparse_network.jl`은 `examples/system`을 모두 돌므로 코드를 바꾸지 않았다). |
| `packages/NuriNetwork/test/dog_clutch.jl`, `runtests.jl` | 단위 테스트 1~8 (`runtests.jl`에 `include` 추가). |
| `docs/reports/038-dog-clutch.md` | 이 보고서. |

구현 내용:

- 법칙은 명세와 같다. 잠김 (모드 1)은 ω_H − ω_R = 0, 풂 (모드 2)은 τ = 0, 시험 (모드 3)은 τ = −1이다. H → R 흐름은 −τ다.
- 결합 조건 E는 논리 S == 1 (또는 위치 z ≥ gap + overlap)과 |Δω| ≤ w_thr이다. 풂 조건은 논리 S == 0, 위치 z < gap이다.
- `next_mode` (5인자)는 풂 모드의 감시 1, 2에서 E가 참이면 1, 잠김 모드의 감시 3에서 2, 그 밖은 모드를 그대로 돌려준다. `velocity_reset`은 풂 모드의 감시 1, 2에서 E가 참일 때만 `(1, 0.0, nothing)`을 돌려준다.
- 위치 방식의 값은 시제품과 같은 계산 순서를 쓴다 (`signal - gap - overlap`, `gap + overlap`). 이벤트 시각이 시제품과 비트 단위로 같아야 B1~B3 한계 (시제품 측정의 3배)가 성립한다.
- 논리 방식은 위치 매개변수를 검사하지 않고 `Float64`로만 바꾼다. 위치 방식은 유한 검사 뒤 gap > 0, overlap > 0, h > 0, overlap < h를 확인한다.
- 단위 테스트 1에는 명세 "결합 규칙"의 S 값 규칙 (0.999, 1.001, 2, 0.5, −1)과 감시 함수 값을 국소 점에서 직접 확인하는 항목을 더했다. 명세의 법칙을 더 좁은 단위로 확인하는 것이고 새 기능은 아니다.

## 테스트 결과

**테스트를 실행하지 못했다.** 이 세션에는 파일 읽기·쓰기 도구만 있고 Julia, MATLAB, 셸 명령을 실행할 수 없었다 (셸 호출은 권한 오류로 거부되었다). 단위 테스트, 벤치마크 B1~B3, 관측 수렴 차수, `dog_clutch_work_precision.jl`의 CSV 생성은 모두 확인하지 못했다. 검수 에이전트가 아래를 실행해야 한다.

```
julia --project=. -e "using Pkg; Pkg.test()"
julia --project=. benchmarks/run.jl
julia --project=. benchmarks/compare/dog_clutch_work_precision.jl <결과.csv>
```

코드를 읽어서만 확인한 것:

- `test/cleanup.jl`의 금지 표기 (`if !(`, 논리값 `==` 비교, 줄 처음의 "별도")가 새 파일에 없고, 새 `.jl` 파일은 모두 `#`로 시작하며 docstring 첫 줄이 4칸 들여쓰기 서명이다. 내보낸 `DogClutch`와 `resets_while_settling`에 docstring이 있다.
- 기존 결과 불변: 기존 부품은 `resets_while_settling`이 false라서 `settle_one_mode!`의 새 분기를 타지 않고 (회로망을 다시 푸는 호출도 없다), `value > 0 ? next_mode(...) : mode`는 이전과 같다. `derivatives!`와 `outputs!`는 이전에 `refresh_mode!`를 거쳐 `settle_network_modes!(work, block, x, u, t)`를 불렀고, 지금은 같은 함수를 `reset=false`로 직접 부른다. 기존 부품에서는 같은 계산이다.
- 기존 테스트의 `refresh_mode!`, `start_mode!` 감싸개는 위치 인자만 쓰므로 그대로 동작한다. `NuriNetwork` 밖의 `NetworkBlock` 감싸개 (`interface.jl`, `sparse_network.jl`, `dependent_state_fixtures.jl`)는 `refresh_mode!`, `start_mode!`를 `trace.block`에 넘기므로 `reset=true` 경로를 탄다.
- 예제 `dog_clutch.toml`에서 `w_threshold`를 쓰지 않았다. TOML에 옮긴 5 · 2π / 60의 마지막 비트가 API 기본값과 달라지면 단위 테스트 8의 `==`가 깨질 수 있기 때문이다 (G3 케이스 글은 `$(5 * 2pi / 60)`을 넣어 왕복 가능한 표기로 쓴다).

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 테스트와 벤치마크를 실행하지 못했다 | 이 세션에서 Julia, MATLAB, 셸 실행이 불가능했다 | 시제품 `dog_prototype.jl`, `dog_models.jl`과 037 (`detents.jl` 테스트, `detent_fixtures.jl`, `bench_detent.jl`, `detent_work_precision.jl`)의 패턴을 그대로 따라 썼다 | 결정 대기 (검수 에이전트가 실행) |
| 예제 `dog_clutch.toml`이 기존 검사 세 개 (`system_speed.jl` "희소와 밀집 BDF 끝 값", `sparse_network.jl` 예제 반복, `bench_system_speed.jl` 구조 검사)에 들어가는데 통과를 확인하지 못했다 | 이 검사들이 `examples/system`의 모든 예제를 돈다 | 허용치는 바꾸지 않았다. 명세의 설계 (사건 없이 풀 때 풂 모드에 머문다. `derivatives!`의 `reset=false`는 요청이 있는 모드 바뀜을 건너뛴다)에 기댄다 | 결정 대기 |
| 명세는 `next_mode` (5인자)가 풂 모드에서 E가 참일 때 무엇을 돌려주는지 적지 않았다 ("`velocity_reset`이 ... 돌려주고 거짓이면 모드를 바꾸지 않는다"만 있다) | 모드 정리는 요청이 있으면 `next_mode`를 거치지 않으므로 E가 참인 `next_mode`는 직접 부를 때만 쓰인다 | 시제품 `next_mode`와 같이 풂 + 감시 1, 2 + E 참이면 잠김 1을 돌려준다 | 받아들임 |
| 단위 테스트 3 (g)에서 사건 수를 정확히 세지 못한다 | 결합 때 감시 1, 2가 같은 시각에 0을 지나 (z − gap − overlap이 둘 다 최솟값) 회로망 사건이 한 개인지 두 개인지 실행해 보아야 안다 | 회로망 블록 (`net`)의 사건 시각 중 0.6과 3.7에 1e-9 안으로 맞는 것이 있는지만 검사했다 (명세는 "결합 사건 t = 0.6, 풂 사건 t = 3.7"만 적었다) | 우회 |
| 단위 테스트 3 (a2)의 허용치를 명세가 따로 적지 않았다 | 명세 3의 머리말 (1e-12 · max(1, \|값\|))이 모든 항목에 적용된다고 읽었다 | BDF rtol 1e-8 풀이도 (a)와 같은 1e-12로 비교했다. 속도가 일정하고 충격 한 번뿐이라 풀이기 오차가 끝 값에 들어가지 않는다고 본다. 실패하면 허용치를 늘리지 않고 질문으로 올린다 | 결정 대기 |
| 단위 테스트 5의 풀이는 명세 머리말대로 atol 1e-12이고, B1 한계는 atol = 1e-3 rtol (1e-13)에서 잰 시제품 측정의 3배다 | 두 설정이 다르다 | 명세대로 테스트 5는 rtol 1e-10, atol 1e-12로 풀고 한계는 B1의 DOPRI5 rtol 1e-10 칸 (G1 3e-11, G2 1e-9, G3 8e-10)을 썼다 | 결정 대기 |
| 단위 테스트 6에서 도함수 값은 검사하지 못했다 | 회로망 상태에 센서 각 θ가 있어 dθ/dt = ω가 0이 아니다. 관성 상태만 골라 0을 확인하려면 상태 순서를 알아야 한다 | `x`가 바뀌지 않고, `y`의 X가 0, 센서 각속도가 1과 0.8이며, 도함수가 유한한지만 확인했다 (명세 6의 요구 범위) | 받아들임 |
| 단위 테스트 4의 X 시각 (t = 0.3, 1.0, 1.9)은 기록 간격 0.1 s (t_end 4, n_steps 40)에서 정했다 | 명세는 "n_steps로 맞춘다"고만 적었다 | 같은 실행에서 사건 시각도 검사한다. t = 0.6, 2.5가 기록 시각과 겹치지만 검사하는 값은 사건 시각과 끝 값, 겹치지 않는 세 시각의 X뿐이다 | 받아들임 |
| 단위 테스트 8의 G3, 논리 케이스 글은 API와 비트 단위로 같아야 한다 | 문자열에 옮길 때 Float64가 달라지면 `==`가 깨진다 | 테스트 문자열에 `$(5 * 2pi / 60)`을 넣어 Julia가 왕복 가능한 최단 표기로 쓰게 했다. 다른 값은 API 기본값과 같은 소수 리터럴이다 | 해결 |

## 질문

없음
