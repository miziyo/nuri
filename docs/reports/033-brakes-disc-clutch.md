# 033 보고서

## 구현한 것

| 파일 | 설명 |
|---|---|
| `packages/NuriNetwork/src/drum_brakes.jl` (새 파일) | `DrumBrake` 상위 타입 (토크 τ_b = F⁺ L tanh(4ω/ω_thr) + bω와 Jacobian을 두 블록이 공유), `BandBrake`, `DoubleShoeBrake` (`double_shoe_geometry`로 팔 L과 자기 잠김 수준 λ 계산, Simscape assert와 같은 검사) |
| `packages/NuriNetwork/src/friction_clutches.jl` | `DiscFrictionClutch` (`FrictionClutch` 하위 타입, 압력 입력 P [Pa]). 유효 반지름 계산을 `clutch_effective_radius`로 빼서 `LoadedContactRotationalFriction`과 공유 (검사와 오류 문장은 그대로). 머리말과 `FrictionClutch` docstring의 "다섯 블록"을 "여섯 블록"으로 고침 |
| `packages/NuriNetwork/src/NuriNetwork.jl` | `drum_brakes.jl` include, `BandBrake`, `DoubleShoeBrake`, `DiscFrictionClutch` export |
| `packages/NuriNetwork/src/network_case.jl` | CLI 타입 `band_brake`, `double_shoe_brake`, `disc_friction_clutch`. 디스크 클러치의 `unidirectional`은 "bidirectional" / "unidirectional" 문자열을 받아 false / true로 바꾼다 (`CLUTCH_DIRECTIONALITIES`, 그 밖의 값은 `ArgumentError`) |
| `packages/NuriODE/src/ode_problem.jl` | `BDF`, `NDF`에 `auto_scale_absolute_tolerance` 필드와 키워드 (docstring 서명 줄과 atolᵢ 식), `with_maximum_step` 복사, 도우미 `component_absolute_tolerance`, `update_state_peak!` |
| `packages/NuriODE/src/dormand_prince.jl` | `DormandPrince`의 같은 필드와 키워드, `with_maximum_step` 복사, 적분기 필드 `state_peak`, 오차 척도 scᵢ = atolᵢ + rtol max(\|yᵢ\|, \|y_newᵢ\|), 걸음을 받아들일 때 pᵢ 갱신 (켠 경우만) |
| `packages/NuriODE/src/bdf.jl` | 적분기 필드 `state_peak`, 오차 가중치 wᵢ = max(atolᵢ, rtol max(\|x_histᵢ\|, \|estimateᵢ\|)), 걸음을 받아들일 때 pᵢ 갱신 (켠 경우만) |
| `packages/NuriODE/src/event_integrator.jl` | `restart_event_solver!`가 새 적분기의 `state_peak`를 `max.(새, 옛)`으로 이어 감 (켠 경우만) |
| `packages/NuriSystem/src/case_solver.jl` | `[simulation]` 키 `auto_scale_absolute_tolerance` (`auto_scale_option`이 논리값 검사). dopri5, bdf, ndf에 넘기고 다른 방법에서는 "only for methods bdf, ndf and dopri5" 오류 |
| `examples/system/brake.toml` | 모델 D2 (bdf, rtol 1e-8, atol 1e-11, t_end 6, n_steps 100) |
| `benchmarks/brake_fixtures.jl` | D1~D4 (패키지 부품, 시제품 `build`와 같은 부품 순서와 이름, Gain 블록 없음), 출력 행 선택, 기준·Simscape CSV 읽기, 상대 오차 |
| `benchmarks/bench_brake.jl` | B1 (기준해, 3 방법 × rtol 3개 × 4 모델), B2 (Simscape), B3 (사건 수). 줄 `BRAKE <모델> <방법> rtol=… reference=… simscape=… events=…` |
| `benchmarks/compare/brake_work_precision.jl` | 속도 측정 (세 방법 모두 `auto_scale_absolute_tolerance=true`, dopri5 m = 4..48, bdf·ndf m = 4..46, 4 × 67 = 268줄) |
| `benchmarks/compare/alternating_timing.jl` | `MEASUREMENTS`에 `"brake"` (함수 `simscape_brake_timing`, 쌍 셋, 보고만 할 쌍 없음), 사용법 주석의 이름 목록 |
| `benchmarks/bench_system_speed.jl` | 예제 이름 목록에 `brake` |
| `packages/NuriNetwork/test/drum_brakes.jl`, `runtests.jl` | 단위 테스트 1~8 |
| `packages/NuriODE/test/auto_scale_tolerance.jl`, `runtests.jl` | 단위 테스트 9 (기본값, 걸음 수와 정확도, 사건 재시작 이어 가기) |
| `packages/NuriSystem/test/bdf_simulation.jl` | 단위 테스트 9의 CLI 부분 (아래 "명세와 다른 점" 참고) |

Project.toml, Manifest.toml, `docs/tasks/`, `docs/benchmarks.md`, `ROADMAP.md`, `AGENTS.md`는 고치지 않았다.

## 테스트 결과

**테스트를 실행하지 못했다.** 이 세션에는 파일 읽기·쓰기 도구만 있어 Julia, MATLAB, 셸 명령을 실행할 수 없었다. 단위 테스트 1~9, 벤치마크 B1~B3, `brake_work_precision.jl`, 기존 벤치마크 줄과 기존 예제 출력의 불변은 모두 확인하지 못했다. 관측 수렴 차수도 구하지 못했다. 구문과 이름은 기존 코드의 패턴 (`clutch_fixtures.jl`, `bench_clutch.jl`, `friction_clutches.jl`)을 읽고 맞췄다. 검수 에이전트가 실행해야 하는 명령은 다음과 같다.

```
julia --project=. -e "using Pkg; Pkg.test()"
julia --project=. benchmarks/run.jl
julia --project=. benchmarks/compare/brake_work_precision.jl out.csv
```

끈 상태 (기본값)의 결과가 지금과 비트 단위로 같도록 한 방법: 끈 경우 `component_absolute_tolerance`는 `state_peak`를 읽지 않고 `method.absolute_tolerance`를 그대로 돌려준다. DOPRI5의 `atol + rtol max(...)`와 BDF의 `max(atol, rtol state_scale)`에 들어가는 값이 같은 Float64이므로 연산 순서가 바뀌지 않는다. `state_peak` 갱신과 사건 재시작 이어 가기는 켠 경우에만 실행한다.

## 명세와 다른 점

- 단위 테스트 9의 "CLI" 항목 (키 true가 방법 필드 true가 됨, euler의 오류 문장, 값 "yes"의 논리값 오류)을 `packages/NuriODE/test/auto_scale_tolerance.jl`이 아니라 `packages/NuriSystem/test/bdf_simulation.jl`에 두었다. `simulation_method`는 NuriSystem의 함수인데 NuriODE 패키지는 NuriSystem에 의존하지 않고 Project.toml을 고칠 수 없기 때문이다.
- 단위 테스트 8 (회귀)은 "032 병합 출력의 줄과 같다"를 줄 문자열로 비교하지 못한다. 저장소에 032 병합 출력의 CLUTCH, IMPACT 줄이 없어 기준 문자열을 만들 수 없다. 대신 CLUTCH C1과 IMPACT I2를 세 방법으로 풀어 키워드를 주지 않은 방법과 `auto_scale_absolute_tolerance=false`를 준 방법의 결과가 `==`인지만 검사한다. 줄 문자열의 불변은 검수 에이전트가 `benchmarks/run.jl` 출력을 032 병합 출력과 대조해야 한다 (질문 1).
- 단위 테스트 7의 "세 CLI 타입의 키가 API 부품과 같은 결과를 낸다 (D1, D2, D4)"는 다음과 같이 구현했다. 세 타입의 키를 부품 `==`으로 비교하고, D2는 예제 파일, D1과 D4는 테스트 안에서 쓴 케이스 TOML로 `run_case`를 돌려 fixture 결과와 `==`로 비교한다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Julia를 실행하지 못해 아무 테스트도 돌리지 못했다 | 세션에 파일 읽기·쓰기 도구만 있다 | 기존 코드의 패턴을 읽고 맞췄다. 실행은 검수 에이전트가 한다 | 결정 대기 |
| 단위 테스트 9의 CLI 부분을 NuriODE 테스트에 둘 수 없다 | NuriODE는 NuriSystem에 의존하지 않고 Project.toml을 고칠 수 없다 | NuriSystem 테스트 (`bdf_simulation.jl`)에 두었다 | 우회 |
| 단위 테스트 8의 기준 문자열이 없다 | 032 병합 출력의 벤치마크 줄이 저장소에 없다 | 켠 방법과 끈 방법의 결과 `==` 비교로 대신하고 줄 대조는 검수에 남겼다 | 결정 대기 |
| `brake.toml`이 기존 검사 세 개 (`system_speed.jl`의 "희소와 밀집 BDF 끝 값" 허용치 상대 1e-8, `sparse_network.jl`의 `compare_network_paths` 허용치 1e-9, `bench_system_speed.jl`의 구조 누락 검사)에 들어간다 | 이 검사들은 `examples/system`의 모든 예제를 돈다. 브레이크는 비선형이라 문제 기록 1.4처럼 희소·조밀 차이가 반올림보다 클 수 있다 | 실행하지 못해 허용치 안인지 확인하지 못했다. 허용치는 바꾸지 않았다 | 결정 대기 |
| `LoadedContactRotationalFriction`과 `DiscFrictionClutch`가 같은 유효 반지름 검사를 쓴다 | 같은 코드를 두 번 쓰면 오류 문장이 어긋날 수 있다 | 반지름 계산을 `clutch_effective_radius`로 빼서 두 생성자가 부른다. 검사 순서와 오류 문장은 그대로 두었다 | 해결 |

## 질문

1. 단위 테스트 8의 "032 병합 출력과 같다"는 어떤 기준으로 검사하는가? 저장소에 기준 줄이 없어 `==` 비교로 대신했다. 기준 줄 파일 (`benchmarks/data/` 등)을 주시면 줄 문자열 비교로 바꾼다.
2. `brake.toml` (비선형 브레이크)이 `system_speed.jl` 희소·조밀 끝 값 (상대 1e-8)과 `sparse_network.jl` (1e-9)의 기존 허용치 안에 드는지 실행하지 못해 확인하지 못했다. 안 들면 허용치를 바꾸지 않고 결과를 알려 주십시오.
