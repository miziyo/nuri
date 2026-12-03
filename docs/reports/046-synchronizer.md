# 046 보고서

## 구현한 것

| 파일 | 내용 |
|---|---|
| `packages/NuriNetwork/src/composite_component.jl` (새 파일) | `abstract type CompositeComponent`, 인터페이스 함수 `composite_port_domains`, `composite_parts`, 합성 부품용 `add_component!` (하위 부품을 `"name/suffix"`로, 안쪽 마디를 `"name/inner"`로 펼치고 하위 부품 번호 벡터를 반환한다). 회로망을 바꾸기 전에 마디 수, 하위 이름 중복, 안쪽 마디 중복, 마디 분야를 모두 검사한다. 오류 문장은 명세 그대로다. |
| `packages/NuriNetwork/src/synchronizer.jl` (새 파일) | `Synchronizer`와 `DoubleSidedSynchronizer` (`<: CompositeComponent`). 키워드와 기본값은 명세 표 그대로다. 공용 검사 `validate_synchronizer_parameters` (유한 값, Simscape `assert`, peak와 폭), 하위 부품 생성 함수 `synchronizer_dog_part`, `synchronizer_cone_part`, `synchronizer_detent_part` (`:tlu` 12점, 가운데 매듭 제거), `composite_port_domains`, `composite_parts`. |
| `packages/NuriNetwork/src/NuriNetwork.jl` | `include("composite_component.jl")` (`physical_network.jl` 다음), `include("synchronizer.jl")` (`friction_dog_clutch.jl` 다음), `CompositeComponent`, `composite_port_domains`, `composite_parts`, `Synchronizer`, `DoubleSidedSynchronizer` 내보내기. |
| `packages/NuriNetwork/src/network_case.jl` | `NETWORK_COMPONENT_TYPES`에 `synchronizer`와 `double_sided_synchronizer`, 표 `SYNCHRONIZER_DOG_MODELS`, `SYNCHRONIZER_INITIAL_STATES`, `DOUBLE_SYNCHRONIZER_INITIAL_STATES`, `network_component_from_params`에 `model`과 `initial_state_locked`를 먼저 처리하는 분기 셋. `physical_network_from_params`는 바꾸지 않았다. |
| `packages/NuriNetwork/test/synchronizer.jl` (새 파일), `packages/NuriNetwork/test/runtests.jl` | 단위 테스트 1~8과 `include`. 도우미 함수 이름은 모두 `sync_test_`로 시작해 기존 테스트 파일 (`synchronizer_dog` 등)과 겹치지 않는다. |
| `benchmarks/synchronizer_fixtures.jl` (새 파일) | 모듈 `SynchronizerFixtures`. SY1~SY6, DS1~DS3 (`build_synchronizer_system(name; linear_solver, assembly)`, `assembly=:composite` 또는 `:hand`), 처음 상태 시험 SI1, SI3, SI4, DY1, DY2, DY4, DY5 (`build_initial_state_system`), 출력 행 [1, 3, 5, 6]과 [1, 3, 5, 7, 8], 기준·Simscape·처음 상태 CSV 읽기, 상대 오차. 부품 순서와 이름, 매개변수는 시제품 `sy_nuri.jl`, `ds_nuri.jl`, `init_nuri.jl`과 같다. 손 조립은 하위 부품 생성자를 직접 부르고 `Synchronizer` 생성자를 거치지 않는다. |
| `benchmarks/bench_synchronizer.jl` (새 파일) | B1~B4. 줄 `SYNCHRONIZER ...`와 `SYNCHRONIZER_INIT ...`. 한계와 사건 수는 명세 표 그대로다. 사건 수는 rtol 1e-10에서만 검사하고 SY3, SY4, SY6은 DOPRI5만 검사한다. SI3 = SI4, DY1 = DY2, DY4 = DY5는 출력 `==`를 검사한다. |
| `benchmarks/compare/synchronizer_work_precision.jl` (새 파일) | SY1~SY6, DS1~DS3, dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46 (CSV 9 × 67 + 1 = 604줄). 자동 절대 허용치는 끈 기본값이다. |
| `benchmarks/compare/alternating_timing.jl` | `MEASUREMENTS`에 `"synchronizer"` (MATLAB 함수 `simscape_synchronizer_timing`, 쌍 셋)와 사용법 주석의 이름 목록. |
| `benchmarks/bench_system_speed.jl` | 이름 목록에 `"synchronizer"`. `system_speed.jl`의 "희소와 밀집 BDF 끝 값"과 `sparse_network.jl`은 예제 폴더를 읽어 모두 도는 검사라서 고치지 않았다. |
| `examples/system/synchronizer.toml` (새 파일) | 모델 SY1 (fixture와 같은 부품, 순서, 이름, `type = "synchronizer"`, `model = "clutch"`). dopri5, rtol 1e-8, atol 1e-11, t_end 3, n_steps 100. |

## 테스트 결과

이 세션에는 파일 읽기·쓰기 도구만 있어서 Julia, MATLAB과 어떤 셸 명령도 실행하지 못했다. **테스트와 벤치마크를 실행하지 못했다.** 관측 수렴 차수와 벤치마크 값도 없다. 검수 에이전트가 아래 명령으로 확인해야 한다.

```
julia --project=. -e "using Pkg; Pkg.test()"
julia --project=. benchmarks/run.jl
julia --project=. benchmarks/compare/synchronizer_work_precision.jl <결과.csv>
```

코드는 기존 `add_component!`, `FrictionDogClutch`, `BacklashDogClutch`, `ModalDogClutch`, `ConeClutch{:conserving}`, `TranslationalDetent`의 생성자와 시제품 `sy_nuri.jl`, `ds_nuri.jl`, `init_nuri.jl`을 읽고 옮겼다. 파일마다 `test/cleanup.jl`의 금지 표기 (`if !(`, 부울 상수와의 `==` 비교), 첫 줄 `#`, docstring 첫 줄 형식, 내보낸 이름의 docstring을 눈으로 확인했다. 실행으로 확인하지 못한 곳은 아래 "겪은 문제"에 적었다.

## 명세와 다른 점

1. `composite_port_domains`와 `composite_parts`도 내보냈다 (명세는 `CompositeComponent`만 "내보낸다"고 적었다). 합성 부품 타입이 정의하는 인터페이스라서 `port_domains`와 같이 내보냈고 docstring이 있다.
2. 합성 부품의 `add_component!`는 명세의 검사 네 가지에 하나를 더했다. 하위 부품 포트 목록 길이가 그 부품의 `port_domains` 길이와 같은지 검사한다. 합성 부품 타입을 잘못 만들었을 때 하위 부품을 더하는 도중에 오류가 나서 회로망이 일부만 바뀌는 일을 막기 위해서다.
3. Double-Sided의 `initial_state_locked` 오류 문장은 "unknown Double-Sided Synchronizer initial state …; available: …"이다 (명세는 Synchronizer 문장만 적었다).
4. `build_initial_state_system(name; linear_solver=:auto)`에 `linear_solver` 키워드를 더했다 (명세는 `name`만 적었다). 기본값을 쓰면 명세와 같다.
5. `Synchronizer`의 `engagement_threshold_rad_s`는 유한해야 한다 (명세 "모든 실수 키워드는 유한, `engagement_speed_rad_s`만 Inf 허용"). `ModalDogClutch`는 Inf를 받으므로 합성 부품이 더 좁다. 아래 질문 1.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Julia, MATLAB과 셸을 실행하지 못했다 | 이 세션에는 파일 읽기·쓰기 도구만 있다 | 기존 코드와 시제품을 읽고 맞춰 썼다. 검수 에이전트가 모두 실행한다 | 결정 대기 중 |
| 단위 테스트 3에서 풀린 cone의 처음 위치를 0.0035 m로 두면 `ConeClutch`가 "initial position must not pass the ring gap when the clutch starts unlocked" 오류를 낸다 | cone gap 3 mm보다 앞에서 시작해야 풀림이다 | 처음 위치 시험의 풀린 cone은 0.0025 m, 잠긴 cone은 0.0035 m로 썼다 | 해결 |
| 손 조립과 합성 부품의 `==` 일치 (테스트 5)는 두 경로가 만든 하위 부품의 모든 실수가 비트까지 같아야 한다 | 손 조립은 하위 부품 생성자를 직접 부르고 합성 부품은 `Synchronizer` 생성자를 거친다 | 기본값 식을 부품 생성자의 기본값 식과 같은 모양으로 썼다 (`12 * pi / 180`, `10 * pi / 180`, `5 * 2pi / 60`, detent 위치 `비율 .* (폭 / 2)`와 `비율 .* 0.0015`). 읽어서 확인했다 | 결정 대기 중 (실행으로 확인 필요) |
| 테스트 3의 detent 힘 차이 ≤ 1e-12 N은 곡선이 수학적으로 같아도 반올림이 남는다 | 12점 표는 가운데 구간을 한 구간 (±1/6 비율)으로 보간하고 13점 표는 두 구간으로 보간한다. 힘이 최대 500 N이라 반올림이 1e-13 N 정도다 | 명세 한계 1e-12 그대로 두었다. 손으로 확인하지 못했다 | 결정 대기 중 |

## 질문

1. `Synchronizer`의 `engagement_threshold_rad_s`가 유한 값만 받는 것이 맞는가? `ModalDogClutch`는 Inf를 허용하고 (속도 조건 없음), Simscape의 `w_threshold`도 Inf를 줄 수 있는지 확인하지 못했다. 이 구현은 명세 문장대로 Inf를 오류로 낸다 ("engagement_threshold_rad_s must be finite"). Inf를 허용하려면 `validate_synchronizer_parameters`의 예외에 이 키워드를 더하면 된다.
