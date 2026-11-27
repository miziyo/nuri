# 020 보고서

## 구현한 것

- `packages/NuriNetwork/src/domains.jl`, `NuriNetwork.jl` — 기계 직선·회전 분야의 위치량과 흐름량을 정의하고 분야와 부품 16개를 내보냈다.
- `packages/NuriNetwork/src/mechanical_translational.jl`, `mechanical_rotational.jl`, `mechanical_sources_sensors.jl` — 분야별 질량·관성, 스프링, 감쇠기, 관성기, 원천과 센서를 구현했다. 기존 회로망 조립과 종속 상태 처리를 사용한다.
- `packages/NuriNetwork/src/network_case.jl`, `examples/system/mass_spring_damper.toml` — `physical_network`와 `electrical_network`가 같은 부품 표를 쓰도록 등록하고 M2 예제를 추가했다.
- `packages/NuriNetwork/test/mechanical.jl`, `runtests.jl` — 단위 테스트 1~6을 추가하고 M2 전체 기록과 CLI 출력을 API 결과와 비교했다.
- `benchmarks/bench_mechanical.jl` — 시제품과 같은 부품 추가 순서로 10개 모델을 조립했다. M3의 마지막 원천은 시제품처럼 0 N을 가한다. 닫힌 해, Simscape CSV와 종속 상태 수를 검사한다.

## 테스트 결과

Julia 1.13.3에서 `AGENTS.md`의 `JULIA_DEPOT_PATH`, `JULIA_LOAD_PATH`와 실행 경로를 사용했다.

| 명령 또는 검사 | 결과 |
|---|---|
| `& $julia --startup-file=no test\runtests.jl` | 전체 패키지 검사 4,634개, 정리 규칙 검사 1,406개, CLI 및 벤치마크 통합 검사 통과. 기계 단위 테스트 1~6의 단언 126개를 포함한다. |
| `& $julia --startup-file=no benchmarks\run.jl` | 984개 통과. 새 `MECHANICAL` 결과 90줄, 새 예제의 구조 줄 1개, 마지막 테스트 요약을 제외한 기존 출력 605줄이 문자 단위로 일치했다. |
| `& $julia --startup-file=no benchmarks\bench_mechanical.jl` | B1 90개, B2 30개, B3 10개, 기록 시각 비교 10개 통과. |
| `& $julia --startup-file=no bin\nuri.jl run <케이스>` | 기존 TOML 예제 18개 출력의 SHA-256이 변경 전과 일치했다. 새 M2 예제도 실행했고 API 결과와 같았다. |

두 CLI 블록 종류에서 기계 부품 16개의 매개변수 매핑도 확인했다. 기존 코어 자체 검사의 관측 수렴 차수는 2.0과 2.0이었다.

| 검사 | 관측 결과 |
|---|---|
| B1 닫힌 해 | 전체 90개 조합이 각 한계 이내였다. 가장 큰 상대 오차는 `rtol = 1e-6`에서 6.958e-5 (R1 NDF), `1e-8`에서 1.446e-6 (R1 BDF), `1e-10`에서 3.167e-8 (R2 BDF)이었다. |
| B2 Simscape | `rtol = 1e-10`에서 최대 상대 차이는 3.111e-8 (R1 DOPRI5)로 한계 1e-7 이내였다. |
| B3 종속 수 | M4, M5, M6, R3은 각각 1개, 나머지 6개 모델은 0개였다. |

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 기존 벤치마크 출력에 구조 줄이 한 줄 더 나타났다. | 기존 구조 검사가 새 M2 예제를 자동으로 읽는다. | 명세가 허용한 `ELECTRICAL 구조 mass_spring_damper 저장 원소: 9 누락: 0` 한 줄을 비교에서 제외하고 기존 줄의 일치를 확인했다. | 해결 |
| 루트 `Pkg.test()`는 검수 단계에 남아 있다. | 샌드박스 작업 지침에서 Pkg 명령을 금지한다. | 지정된 샌드박스 명령으로 전체 테스트와 벤치마크를 직접 실행했다. | 받아들임 |

## 질문

없음.
