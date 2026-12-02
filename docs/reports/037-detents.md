# 037 보고서

## 구현한 것

| 파일 | 설명 |
|---|---|
| `packages/NuriNetwork/src/detents.jl` | `RotationalDetent`, `TranslationalDetent` (두 포트, 상태 1, 감시 함수 2, 표 구간 모드). 공용 도우미: 합친 표 만들기 `merge_detent_knots` (점마다 감은 뒤 정렬), makima 기울기 `makima_slopes`, 구간 경계 `detent_boundaries`, 구간의 표 구간 번호 `detent_segment_intervals`, 구간 안 위치 `detent_segment_position` (2π 정수배만 뺌), 보간 `detent_interval_value`, Simscape 검사 도우미. 두 타입은 `DetentTable` 하나를 필드로 갖고 `MechanicalDetent` 별칭 하나로 `evaluate!`, `guards!`, `next_mode`, `initial_mode`를 공유한다. docstring에 식, 단위, 표 규칙, 검사를 적었다. |
| `packages/NuriNetwork/src/NuriNetwork.jl` | `include("detents.jl")`과 두 타입 export. |
| `packages/NuriNetwork/src/network_case.jl` | CLI 타입 `rotational_detent`, `translational_detent` (키는 Simscape 이름, 값은 SI). 문자열 → Symbol 키워드 목록에 `:interpolation`, `:spacing` 추가. 기존 `mu_visc` 특별 처리는 `keyword === :mu_visc`로 고르므로 이 작업의 `mu_visc` 키(`:viscous_N_m_s_rad`)에 걸리지 않는다. |
| `examples/system/detent.toml` | 모델 N2 (`sine_wave` → `physical_network`, dopri5, rtol 1e-8, atol 1e-11, t_end 5, n_steps 100). 표와 노치 중심은 키를 쓰지 않고 기본값을 쓴다 (API 기본값과 비트 단위로 같아야 단위 테스트 8의 `==`가 성립한다). |
| `benchmarks/detent_fixtures.jl` | N1~N3 (시제품 `build`와 같은 부품 순서와 이름), 출력 행 `[1, 2]`, 기준·Simscape CSV 읽기, 상대 오차. |
| `benchmarks/bench_detent.jl` | B1~B3 (`DETENT` 줄). 한계는 명세 표 그대로다. |
| `benchmarks/compare/detent_work_precision.jl` | N1~N3 × dopri5 m = 4, 6, ..., 48, bdf·ndf m = 4, 6, ..., 46 (모델당 67줄, 모두 201줄). 자동 절대 허용치는 끈 기본값이다. |
| `benchmarks/compare/alternating_timing.jl` | `MEASUREMENTS`에 `"detent"` (MATLAB `simscape_detent_timing`, 쌍 셋, 보고만 할 쌍 없음)와 사용법 주석의 이름 목록. |
| `benchmarks/bench_system_speed.jl` | 별도 난수열 이름 목록에 `"detent"` 추가 (`system_speed.jl` "희소와 밀집 BDF 끝 값"과 `sparse_network.jl`은 `examples/system`을 모두 돌므로 코드를 바꾸지 않았다). |
| `packages/NuriNetwork/test/detents.jl`, `runtests.jl` | 단위 테스트 1~8 (`runtests.jl`에 `include` 추가). |
| `docs/reports/037-detents.md` | 이 보고서. |

구현 내용:

- 법칙은 명세와 같다. q = q_d + μ_v v + r_f q_pk tanh(4v/v_thr)를 소산형 `evaluate_dissipator!`로 조립한다 (G = ∂q/∂v, offset = q_d + r_f q_pk tanh + (μ_v − G) v. 시제품 `detent_evaluate!`와 같은 식).
- 합친 표: 노치 중심마다 표 점을 옮기고 점마다 `mod(a + π, 2π) − π`로 감은 뒤 `sortperm`으로 정렬한다 (시제품과 같은 기본 알고리즘).
- 구간 위치: `d = φ − 2π round((φ − m_s)/(2π))`. mod 식은 쓰지 않았다.
- 검사: 상수 기호 세 개는 쓰는 방식과 관계없이 항상 확인한다 (peak 방식에서 `interpolation = :pchip`도 오류. 단위 테스트 2의 요구). 그 밖의 쓰지 않는 방식의 매개변수 (peak 방식의 표, 표 방식의 peak와 폭, `:regular`의 중심 벡터, `:vector`의 노치 수)는 검사하지 않고 무시한다.
- peak 방식은 `interpolation`과 관계없이 linear다.
- 직선 `:geometry`는 "geometry parameterization is not supported" 오류다.

## 테스트 결과

**테스트를 실행하지 못했다.** 이 세션에는 파일 읽기·쓰기 도구만 있고 Julia, MATLAB, 셸 명령을 실행할 수 없었다 (셸 호출은 권한 오류로 거부되었다). 단위 테스트, 벤치마크 B1~B3, 관측 수렴 차수, `detent_work_precision.jl`의 CSV 생성은 모두 확인하지 못했다. 검수 에이전트가 아래를 실행해야 한다.

```
julia --project=. -e "using Pkg; Pkg.test()"
julia --project=. benchmarks/run.jl
julia --project=. benchmarks/compare/detent_work_precision.jl <결과.csv>
```

코드를 읽어서만 확인한 것:

- `test/cleanup.jl`의 금지 표기 (`if !(`, 논리값 `==` 비교, 줄 처음의 "별도")가 새 파일에 없고, 새 `.jl` 파일은 모두 `#`로 시작하며 docstring 첫 줄이 4칸 들여쓰기 서명이다. 내보낸 두 타입에 docstring이 있다.
- 기본 노치 하나 (K = 1, 13점)의 구조를 손으로 따져 단위 테스트 1에 넣었다: 합친 표 13점, 구간 경계 15개 (구간 14개), φ0 = 0의 처음 모드 8 (X_7 = 0이 경계 8번). 직선 x0 = ±1 m는 모드 14와 1이다. 실행으로 확인하지 못했다.
- 단위 테스트 6 (c)의 부등식(센서 위치 − 0.02 m가 ±15 mm 밖에서 시작해 안으로 들어왔다 나가는 횟수 ≥ 4, 최대 > 15 mm, 최소 < −15 mm)은 `benchmarks/data/detent_reference_N3.csv`의 값을 읽고 정했다 (t = 0.1 s, 1.5 s에서 범위 안, 그 사이와 뒤에 범위 밖).
- 기존 벤치마크 줄과 CLI 출력: 기존 파일은 `bench_system_speed.jl`의 이름 목록 한 단어, `alternating_timing.jl`의 항목과 주석, `NuriNetwork.jl`·`network_case.jl`의 추가뿐이다. 기존 부품은 바꾸지 않았다. 예제 이름 `detent`를 별도 난수열 목록에 넣었으므로, 파일 이름 순서에서 `detent.toml` 뒤에 오는 기존 전기 예제의 표본이 바뀌지 않는다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 테스트와 벤치마크를 실행하지 못했다 | 이 세션에서 Julia, MATLAB, 셸 실행이 불가능했다 | `hard_stops.jl`, `disc_brake.jl`, `drum_brakes.jl` 테스트, `disc_brake_fixtures.jl`, `bench_disc_brake.jl`, `disc_brake_work_precision.jl`의 패턴을 그대로 따라 썼다 | 결정 대기 (검수 에이전트가 실행) |
| 예제 `detent.toml`이 기존 검사 세 개 (`system_speed.jl` "희소와 밀집 BDF 끝 값", `sparse_network.jl` 예제 반복, `bench_system_speed.jl` 구조 검사)에 들어가는데 통과를 확인하지 못했다 | 이 검사들이 `examples/system`의 모든 예제를 돈다 | 허용치는 바꾸지 않았다. 명세의 시제품 측정 (N2 희소·조밀 차이 0)에 기댄다 | 결정 대기 |
| 예제의 표와 중심을 TOML에 풀어 쓰면 단위 테스트 8의 `==`가 깨질 수 있다 | deg 값에 π/180을 곱한 Float64를 TOML 숫자로 옮기면 마지막 비트가 달라질 수 있다 | 예제에는 표, 중심 키를 쓰지 않고 기본값을 쓴다 (주석으로 밝혔다) | 우회 |
| 단위 테스트 8의 N1 케이스 파일은 폭 20°의 Float64가 API와 같아야 한다 | 문자열에 옮길 때 값이 바뀌면 `==`가 깨진다 | 테스트 문자열에 `$(20 * pi / 180)`을 넣어 Julia가 왕복 가능한 최단 표기로 쓰게 했다 | 해결 |
| 단위 테스트의 정적 시험은 센서 부호에 기댄다 (`TorqueSensor`/`ForceSensor` (n − a)가 Detent가 받는 q를 양수로 낸다는 가정) | 033 단위 테스트 3과 같은 배치라 같다고 보았으나 실행하지 못했다 | 033의 배치를 그대로 썼다 (속도 원천 n − 기준, 센서 n − a, Detent a − 기준) | 결정 대기 |
| 명세가 `TranslationalDetent` 기본 표의 mm 값을 Float64로 어떻게 만드는지 적지 않았다 | 회전 기본값은 "deg × π/180"으로 정해져 있다 | 소수 리터럴 (`-0.0123` 등)로 두었다. 단위 테스트 3, 4는 1e-12 허용치라 마지막 비트 차이는 영향이 없다 | 받아들임 |
| 단위 테스트 6 (b)의 모델 (±π에 걸친 회전)은 공용 fixture에 없다 | 명세가 모델 사양만 적었다 | 테스트 파일에 `detent_crossing_system()`을 두었다 (센서, 관성, Detent 순서. n_steps 100). "803°까지 돈다"는 `> 2π`로만 확인한다 (정확한 각은 실행해 보아야 안다) | 받아들임 |
| 단위 테스트 6 (d)의 거울 모델도 공용 fixture에 없다 | 같은 이유 | 테스트 파일에 `detent_n1_with_velocity(w)`를 두었다. N1과 부품 순서와 이름이 같고 처음 속도만 다르다 | 받아들임 |

## 질문

없음
