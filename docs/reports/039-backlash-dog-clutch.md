# 039 보고서

## 구현한 것

| 파일 | 내용 |
|---|---|
| `packages/NuriNetwork/src/backlash_dog_clutch.jl` (새 파일) | `BacklashDogClutch{L}` (L = `:ps` 또는 `:conserving`). 생성자 키워드와 기본값, 검사, 토크 법칙, conserving 축 힘 (멈춤, 막힘, 이빨 축 마찰), Jacobian, 감시 함수 7개, `next_mode` (5인자), 처음 모드. 모드 인코드·디코드는 `backlash_dog_mode`와 `backlash_dog_mode_parts` 두 함수에서만 계산한다. 파일 머리 주석에 모드 표를 요약했다. |
| `packages/NuriNetwork/src/NuriNetwork.jl` | `include("backlash_dog_clutch.jl")` (dog_clutch.jl 다음)와 `BacklashDogClutch` 내보내기. |
| `packages/NuriNetwork/src/detents.jl` | Detent 회전 수 고침. 회전 모드 = s + S n. 도우미 `detent_mode_segment`, `detent_mode_turn`, `detent_segment_mode`. `detent_segment_position`은 d = φ − 2π n이다. `evaluate!`의 표 구간은 `table.intervals[s]`다. `guards!`, `next_mode`, `initial_mode`와 docstring과 주석을 고쳤다. 직선 Detent는 모드 = s 그대로다. |
| `packages/NuriNetwork/src/network_case.jl` | 새 표 `DOG_CLUTCH_COMPONENTS = (twomode=…, backlash=…)`. `kind == "dog_clutch"`이면 `model`로 생성자와 키 표를 고르고 `model`을 metadata에 넣는다. `DOG_CLUTCH_MODELS`와 `constructor === DogClutch && key === :model` 분기는 없앴다. `NETWORK_COMPONENT_TYPES.dog_clutch`는 Two-mode 표 (model 뺌)로 남겼다. |
| `examples/system/backlash_dog_clutch.toml` | 모델 BK2 예제 (dopri5, rtol 1e-8, atol 1e-11, t_end 4, n_steps 100). 부품 이름과 순서는 fixture BK2와 같다. |
| `benchmarks/backlash_dog_clutch_fixtures.jl` | 모듈 `BacklashDogClutchFixtures`. `build_backlash_dog_clutch_system` (BK1~BK3), `build_backlash_probe_system` (검은 상자 9개), 출력 행 [1, 3, 5, 6]과 [1, 2], 기준·Simscape·시험 CSV 읽기, 상대 오차, 끝 시각, 사건 시각을 뺀 차이 (`backlash_probe_keep_mask`, `backlash_probe_differences`). 단위 테스트가 쓰는 시험 모델 조립 함수 셋 (`backlash_ps_probe_system`, `backlash_conserving_probe_system`, `backlash_rattle_system`)도 내보낸다. |
| `benchmarks/bench_backlash_dog_clutch.jl` | B1~B3 (`BACKLASH_DOG_CLUTCH` 줄 27개)와 B4 (`BACKLASH_PROBE` 줄 18개). |
| `benchmarks/compare/backlash_dog_clutch_work_precision.jl` | BK1~BK3 속도 측정. dopri5 m = 4, 6, …, 48, bdf·ndf m = 4, 6, …, 46. CSV 3 × 67 = 201줄. 자동 절대 허용치는 끈 기본값이다. |
| `benchmarks/compare/alternating_timing.jl` | `MEASUREMENTS`에 `"backlash_dog_clutch"`와 사용법 주석의 이름 목록. |
| `benchmarks/bench_system_speed.jl` | 예제 이름 목록에 `backlash_dog_clutch`. |
| `packages/NuriNetwork/test/backlash_dog_clutch.jl` (새 파일), `packages/NuriNetwork/test/runtests.jl` | 단위 테스트 1~11. |
| `packages/NuriNetwork/test/detents.jl` | "기존 테스트 변경" 표대로 `next_mode`를 고쳤다: 회전 `next_mode(rotational, 14, 2) == 15`, 직선 `next_mode(translational, 14, 2) == 1` (반복문을 나눔), `next_mode(rotational, 1, 1) == 0`. |
| `packages/NuriNetwork/test/dog_clutch.jl` | CLI 오류 검사를 `model = "dynamicmodal"`로 바꿨다. |

Project.toml, Manifest.toml, `benchmarks/data`의 파일은 건드리지 않았다.

## 테스트 결과

**테스트를 실행하지 못했다.** 이 세션에는 파일 읽기·쓰기 도구만 있고 Julia, MATLAB, 셸 명령을 실행할 수 없었다. 단위 테스트, 벤치마크, 루트 `Pkg.test()`, 속도 측정 CSV, 기존 벤치마크 줄과 예제 출력의 문자 비교, `DETENT` 줄의 불변은 모두 확인하지 못했다. 관측 수렴 차수도 구하지 못했다 (이 작업의 합격 기준은 기준해 대비 오차 한계라 차수 계산은 없다).

검수 에이전트가 실행할 명령:

```
julia --project=. -e "using Pkg; Pkg.test()"
julia --project=. benchmarks/run.jl
julia --project=. benchmarks/compare/backlash_dog_clutch_work_precision.jl <결과.csv>
```

코드를 읽고 시제품 (`bl_guarded.jl`, `bl_prototype.jl`, `bl_models.jl`)과 식 하나씩 대조했다. 수식의 계산 순서 (stop → friction, `μ * s * T / R_m`, `scale * 4 / v_th * (1 − θ²)` 등)는 시제품과 같은 순서로 썼다.

## 명세와 다른 점

1. **처음 모드를 7로 했다 (명세는 2).** 명세는 "처음 모드는 zone 2, region 2, speed 1, sign 1, n 0 (= 2)"이고 단위 테스트 1도 "처음 모드 2"라고 쓴다. 그런데 명세의 식 mode = zone + 5 (region − 1) + 15 (speed − 1) + 45 (sign − 1) + 90 n에 (2, 2, 1, 1, 0)을 넣으면 2 + 5 = 7이다. 시제품 `initial_mode`도 `encode_mode(ZONE_RETRACTED, 2, 1, 1, 0)` = 7이다. 모드 2는 디코드하면 region 1 (음의 면)이라 "region 2가 기본값, 같은 상태가 한 모드 번호"라는 명세 문장과도 맞지 않는다. 명세의 (= 2)는 오타로 보고 식과 시제품을 따랐다. 단위 테스트 1은 `initial_mode == 7`로 썼다. 질문 1 참고.
2. B4에 명세에 없는 검사를 하나 더했다: 뺀 기록 수 ≤ 명세 표의 "뺀 기록" (K1 0, L3 3, L8 1, 나머지 0). 사건 시각을 잘못 빼서 비교를 가리는 일을 막으려는 것이다. 실패하면 이 줄만 지우면 된다.
3. fixture 모듈이 시험 모델 조립 함수 셋을 더 내보낸다 (위 표). 단위 테스트가 ω, X0, 방향 등을 바꿔 쓰기 때문이다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 처음 모드 값이 명세 안에서 어긋난다 (2 대 7) | 명세의 "(= 2)"와 모드 식이 다르다 | 식과 시제품을 따라 7로 구현하고 테스트도 7로 썼다 | 결정 대기 중 |
| Julia를 실행하지 못해 코드가 돌아가는지 확인하지 못했다 | 이 세션에 실행 도구가 없다 | 시제품과 기존 부품 (ConeClutch, DogClutch, Detent)의 패턴을 그대로 따르고 문법과 이름을 손으로 대조했다 | 우회 |
| 기존 `DETENT` 벤치마크 줄이 문자까지 같은지 확인하지 못했다 | 같은 이유 | 정상 구간에서 새 d = φ − 2π n이 옛 d와 같은 부동소수점 식이 되게 썼다 (n = 0이면 φ − 0.0). 직선 Detent는 φ를 그대로 쓴다 | 결정 대기 중 |

표 아래 설명:

- Detent `initial_mode`는 옛 `wrap_detent_angle(φ0)` 대신 명세대로 n = fld(φ0 + π, 2π), d = φ0 − 2π n을 쓴다. 노치 경계에서 1 ulp 안쪽으로 시작하는 드문 경우를 빼면 결과가 같다.
- 단위 테스트 3 (PS 토크)에서 토크 센서 `ts` 출력의 부호가 T와 같다고 가정했다 (B4와 같은 비교 방식이라 시제품과 같다).
- 단위 테스트 11의 BK1, BK3 사례 글은 fixture와 같은 부품 순서, 블록 순서, 연결 순서로 썼다. TOML의 `sum` 부호가 정수라 fixture의 실수 부호와 형이 다르지만 계산은 같다 (038 테스트도 같은 방식이다).

## 질문

1. 처음 모드는 7이 맞는가? 명세 "구현할 것"의 "(= 2)"와 단위 테스트 1의 "처음 모드 2"는 명세의 모드 식과 시제품 (7)에 맞지 않아 7로 구현했다. 2가 의도라면 모드 식의 region 부호 규칙을 어떻게 바꿀지 알려 달라 (인코드를 바꾸면 단위 테스트 1의 −211, 215도 달라진다).
