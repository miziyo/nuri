# 021 보고서

## 구현한 것

- `packages/NuriNetwork/src/mechanisms.jl`, `gears.jl`, `NuriNetwork.jl`에서 기구 5종의 속도 제약, 포트 유입 흐름량, 야코비안과 매개변수 검사를 정의하고 공개했다.
- `packages/NuriNetwork/src/network_case.jl`에 CLI 매개변수 매핑을 추가했다. `examples/system/rack_and_pinion.toml`은 모델 P1을 BDF로 푼다.
- `packages/NuriNetwork/test/mechanisms.jl`, `runtests.jl`에 단위 테스트 1~5를 추가했다.
- `benchmarks/mechanical_fixtures.jl`에 020과 021의 모델 18개와 닫힌 해를 모았다. `benchmarks/bench_mechanical.jl`은 공용 모델과 닫힌 해를 사용하고, `benchmarks/bench_mechanisms.jl`은 B1~B3를 검사한다. `benchmarks/bench_system_speed.jl`에는 새 P1의 구조 검사 준비 절차를 추가했다.
- `benchmarks/compare/mechanical_work_precision.jl`에서 Nuri 정확도와 시간을 CSV로 기록한다. `benchmarks/compare/alternating_timing.jl`에 `mechanical` 측정을 등록했다.

## 테스트 결과

Julia 1.13.3에서 `AGENTS.md`에 지정된 실행 경로와 `JULIA_DEPOT_PATH`, `JULIA_LOAD_PATH`를 사용했다.

| 실행 명령 또는 검사 | 결과 |
|---|---|
| `& $julia --startup-file=no test\runtests.jl` | 전체 패키지 검사 4,712개와 정리 규칙 검사 1,452개가 통과했다. 021 단위 검사 74개와 벤치마크 및 CLI 통합 검사를 포함한다. |
| `& $julia --startup-file=no benchmarks\run.jl` | 전체 1,097개가 통과했다. 새 기구 벤치마크는 B1 72개, B2 24개, B3 8개와 기록 시각 검사 8개가 통과했다. |
| 기존 벤치마크 출력 대조 | 마지막 테스트 요약과 새 결과를 제외한 기존 696줄이 문자 단위로 일치했다. 새 결과는 `MECHANISM` 72줄과 `ELECTRICAL 구조 rack_and_pinion 저장 원소: 16 누락: 0` 한 줄이다. |
| `& $julia --startup-file=no bin\nuri.jl run <케이스>` | 기존 TOML 예제 19개의 출력이 변경 전과 바이트 단위로 일치했다. P1의 기록 시각, 블록 이름, 출력, 사건, CLI 출력은 API 결과와 일치했다. |
| `& $julia --startup-file=no benchmarks\compare\mechanical_work_precision.jl .codex-depot\task-021\mechanical_work_precision.csv` | 한 번 실행해 헤더와 데이터 285행을 확인했다. 모델·풀이기 15쌍마다 `rtol` 19개가 기록됐다. 모든 행의 정확도와 시간이 유한했고 시간은 양수, 통계 열은 0이었다. |

| 검사 | 관측 결과 |
|---|---|
| B1 닫힌 해 | 최대 상대 오차는 `rtol = 1e-6`에서 1.334e-5 (S2 NDF), `1e-8`에서 3.249e-7 (S2 BDF), `1e-10`에서 7.047e-9 (S2 NDF)였다. 72개 조합이 각 한계 이내였다. |
| B2 Simscape | `rtol = 1e-10`의 최대 상대 차이는 5.707e-9 (S2 NDF)였다. 한계는 1e-7이다. |
| B3 종속 상태 | 8개 모델 모두 종속 상태 1개를 확인했다. |
| 기존 기준해 수렴 | 전체 벤치마크의 관측 수렴 차수는 2.0과 2.0이었다. |

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 첫 전체 벤치마크의 P1 구조 검사에서 `inconsistent dependent states at t = 0.0`이 발생했다. | 기존 구조 검사는 첫 우변 계산부터 상태를 교란한다. P1은 처음 계산에서 피니언과 랙의 속도 제약을 검사한다. | P1은 일관된 초기 상태에서 회로망을 준비한 뒤 차분 검사에 들어간다. P1에 별도 난수열을 사용해 기존 사례의 표본과 판정 기준을 유지했다. | 해결 |
| 첫 CSV 후처리에서 `Double.IsFinite` 호출에 실패했다. | 실행 환경의 Windows PowerShell에 해당 메서드가 없다. | 생성된 CSV를 `IsNaN`과 `IsInfinity`로 다시 검사했다. 시간 측정은 한 번 실행했다. | 해결 |
| 루트 `Pkg.test()` 검증은 검수 단계에 남았다. | `AGENTS.md`는 구현 샌드박스에서 Pkg 명령을 금지한다. | 지정된 샌드박스 명령으로 전체 테스트와 벤치마크를 실행했다. | 받아들임 |
| MATLAB 교대 측정은 검수 단계에 남았다. | 이번 작업에서 MATLAB 실행은 사용자 지시로 제외됐다. | Nuri 쪽 측정을 한 번 실행하고 CSV의 행과 값을 확인했다. | 받아들임 |

## 질문

없음.
