# 034 보고서

## 구현한 것

- `packages/NuriNetwork/src/component_interface.jl`: 5인자 `next_mode(component, mode, guard, view, point)` (기본값은 3인자 호출), 2인자 `reset_free_mode(component, mode)`, `reset_probe_mode(component, mode)` (기본값은 1인자 호출). docstring을 달았다.
- `packages/NuriNetwork/src/network_block.jl`: `apply_event!`가 5인자 `next_mode`를 부른다.
- `packages/NuriNetwork/src/mode_settling.jl`: `settle_one_mode!`가 5인자 `next_mode`를 부른다 (점은 probe를 쓰면 probe 점, 아니면 지금 점).
- `packages/NuriNetwork/src/impulse_reset.jl`: `old_mode`를 먼저 읽고 2인자 `reset_free_mode`, `reset_probe_mode`를 부른다.
- `packages/NuriNetwork/src/cone_clutch.jl` (새 파일): `ConeClutch{L} <: FrictionClutch` (L = `:ps` 또는 `:conserving`)와 생성자, 유효 반지름 `cone_effective_radius`, 모드 묶음 도우미 `cone_clutch_mode`, `clutch_mode_part`, `link_mode_part`, conserving 부품 함수 전부 (`port_domains`, `component_inputs/states/internals/outputs/guards`, `guard_directions`, `initial_states`, `initial_mode`, `evaluate!`, `state_derivatives!`, `component_outputs!`, `guards!`, 5인자 `next_mode`, `settled_mode`, `velocity_reset`, 2인자 `reset_free_mode`, `reset_probe_mode`, `mode_after_reset`). `invoke`를 쓰지 않았다. 032의 `settled_mode`, `mode_after_reset` 규칙은 도우미 `cone_settled_clutch_mode`, `cone_clutch_mode_after_reset`로 옮겨 썼고 `friction_clutches.jl`은 바꾸지 않았다.
- `packages/NuriNetwork/src/NuriNetwork.jl`: `cone_clutch.jl`을 `include`하고 `ConeClutch`를 내보낸다.
- `packages/NuriNetwork/src/network_case.jl`: CLI 타입 `cone_clutch` (`d_o`, `d_i`, `theta`, `shift_linkage`, `back_stop`, `ring_hub_gap`, `transl_stiffness`, `transl_damping`, `visc_fric_transl`, `direction`, `mu_static`, `mu_coulomb`, `force_min`, `initial_state_locked`, `init_pos`). `mu_visc`는 받지 않는다. `shift_linkage` 값을 기호로 바꾸는 목록에 더했다.
- `examples/system/cone_clutch.toml`: 모델 K3 (dopri5, rtol 1e-8, atol 1e-11, t_end 8, n_steps 100).
- `benchmarks/cone_fixtures.jl`: K1~K4 (시제품 `build`와 같은 부품 순서와 이름), 출력 행 선택, 기준·Simscape CSV 읽기, 상대 오차. 단위 테스트가 부품이나 힘 신호를 바꿀 수 있도록 `build_cone_system`에 `clutch`, `linkage_force` 키워드를 두었다 (기본값 `nothing`이면 K1~K4 그대로).
- `benchmarks/bench_cone.jl`: 줄 `CONE <모델> <방법> rtol=… reference=… simscape=… events=…`와 B1~B3 판정.
- `benchmarks/compare/cone_work_precision.jl`: 문제 K1~K4, dopri5 m = 4, 6, …, 48, bdf·ndf m = 4, 6, …, 46, 세 방법 모두 `auto_scale_absolute_tolerance=true`. CSV는 4 × 67 = 268줄이다 (코드 구조로 확인, 실행하지 못했다).
- `benchmarks/compare/alternating_timing.jl`: `MEASUREMENTS`에 `"cone"` (MATLAB 함수 `simscape_cone_timing`, 쌍 셋), 사용법 주석의 이름 목록에 `cone`.
- `benchmarks/bench_system_speed.jl`: 예제 이름 목록에 `cone_clutch`.
- `packages/NuriNetwork/test/cone_clutch.jl` (새 파일), `packages/NuriNetwork/test/runtests.jl`: 단위 테스트 1~9.

## 테스트 결과

**테스트를 실행하지 못했다.** 이 세션에서는 파일 읽기·쓰기 도구만 쓸 수 있고 Julia, MATLAB, 셸 명령을 실행할 수 없었다. 따라서 전체 테스트, 벤치마크 줄, 관측값, CSV 268줄 모두 실행으로 확인하지 못했다. 검수 에이전트가 아래를 실행해야 한다.

```
julia --project=. -e "using Pkg; Pkg.test()"
julia --project=. benchmarks/run.jl
julia --project=. benchmarks/compare/cone_work_precision.jl <결과.csv>
```

코드를 쓸 때 시제품 `cone_prototype.jl`과 산술 순서를 맞췄고 (수직력 N, 한계, 연결 힘, 감시 함수, 전환, 되맞춤), 읽기만으로 확인한 것은 다음과 같다.

- 기존 부품의 5인자 `next_mode`, 2인자 `reset_free_mode`, `reset_probe_mode`는 기본값이 3인자·1인자 함수를 그대로 부르므로 기존 결과의 연산 순서가 바뀌지 않는다. `settle_one_mode!`는 `point` 계산을 분기 밖으로 옮겼을 뿐 기존 식과 같다.
- 새 파일의 모든 `.jl` 첫 글자는 `#`이고 docstring 첫 줄은 4칸 들여 썼으며 `== true`, `== false`, `if !(`는 없다 (`test/cleanup.jl` 규칙).
- 관측 수렴 차수를 계산하는 시험은 이 작업에 없다 (명세의 B1은 고정 허용치 아래 오차 한계 검사다).

## 명세와 다른 점

없음. 명세가 정하지 않은 해석 하나는 "질문"에 적었다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 테스트, 벤치마크, CSV 생성을 실행하지 못함 | 이 세션에 셸과 Julia 실행 권한이 없다 (명세 8번) | 시제품과 기존 코드를 읽고 같은 패턴으로 썼다. 검수 에이전트가 실행한다 | 결정 대기 |
| 단위 테스트 9 "회귀"는 033 병합 출력의 줄과 문자 비교를 해야 하지만 테스트 안에서 그 출력을 읽을 수 없다 | 병합 출력은 파일로 저장돼 있지 않고 `run.jl`의 표준 출력이다 | 테스트에서는 031 I2, 032 C1, 033 D3의 DOPRI5 rtol 1e-10 한계와 사건 수를 다시 확인했다 (기존 B1 한계 값을 그대로 썼다). 줄 비교는 검수 에이전트가 `run.jl` 출력으로 한다 | 우회 |
| 단위 테스트 6 (방향 대칭)과 3 (하중 접촉 교체)은 K3의 힘 신호나 클러치 부품만 바꾼 모델이 필요하다 | 시험 모델을 테스트마다 복사하면 부품 순서가 어긋날 수 있다 | `build_cone_system`에 `clutch`, `linkage_force` 키워드를 두어 K1~K4의 한 구현을 같이 쓴다 | 해결 |
| 부품 하나가 두 모드 (클러치 c, 연결 l)를 가져 032의 일반 함수가 그대로 불리면 모드 값을 잘못 읽는다 | 묶음 정수의 부호와 `== 0`이 032 규칙과 맞지 않는다 | `ConeClutch{:conserving}`에 `settled_mode`, `velocity_reset`, `mode_after_reset`, `reset_*_mode`, 5인자 `next_mode`를 따로 정의했다. 3인자 `next_mode`는 정의하지 않아 `FrictionClutch` 메서드로 보통 디스패치된다 | 해결 |

## 질문

- 잘못된 `direction`(예: `:up`)을 PS 연결에서도 `ArgumentError`로 처리했다. 명세의 "구현할 것 2"는 "잘못된 `shift_linkage`, `direction`, `initial_state`는 `ArgumentError`"라고 쓰고, 단위 테스트 2의 `direction = :up`은 "`shift_linkage = :conserving`에서만" 목록에 있다. PS에서 `direction`을 검사하지 않기를 원하면 알려 달라. 단위 테스트는 conserving에서만 확인한다.
