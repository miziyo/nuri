# 030 보고서

## 구현한 것

| 파일 | 내용 |
|---|---|
| `packages/NuriNetwork/src/friction.jl` | 직선·회전 마찰, Stribeck·쿨롱·점성 항과 정확한 속도 편미분 |
| `packages/NuriNetwork/src/hard_stops.jl` | 직선·회전 Hard Stop의 세 모델, 모드별 힘·토크, 상승 방향 감시 함수와 전환 |
| `packages/NuriNetwork/src/NuriNetwork.jl`, `network_case.jl` | 네 부품을 내보내고 CLI의 Simscape 키와 모델 이름을 연결 |
| `packages/NuriNetwork/test/friction_stop.jl`, `runtests.jl` | 단위 테스트 1~6과 음의 마찰 편미분 검사 |
| `examples/system/hard_stop.toml`, `benchmarks/bench_system_speed.jl` | H3 예제와 별도 난수열을 쓰는 희소 구조 검사 |
| `benchmarks/friction_stop_fixtures.jl`, `benchmarks/bench_friction_stop.jl` | 시제품과 부품 순서·이름이 같은 F1·F2·H1·H2·H3, 기준·Simscape CSV 비교와 B1~B3 검사. 기존 `benchmarks/run.jl`의 파일 탐색으로 실행된다. |
| `benchmarks/compare/friction_stop_work_precision.jl`, `benchmarks/compare/alternating_timing.jl` | Nuri 정확도·시간 CSV와 MATLAB 교대 측정 설정 |

## 테스트 결과

Julia 1.13.3과 AGENTS.md의 `JULIA_DEPOT_PATH`, `JULIA_LOAD_PATH`로 실행했다.

- `& $julia --startup-file=no test\runtests.jl` — 종료 코드 0, 총 10,149개 통과. 패키지 검사 8,036개를 포함한다. 실행을 시작한 뒤 지역 변수 이름을 정리했고, 최종 코드에서 030 단위 테스트 130개를 별도로 다시 실행해 모두 통과했다.
- `& $julia --startup-file=no benchmarks\run.jl` — 종료 코드 0, 1,530개 통과. 030의 B1 기준해 45개, B2 Simscape 15개, B3 사건 수 15개가 통과했다. 전체 벤치마크의 열전도 관측 수렴 차수는 `[2.0, 2.0]`, 공간·시간 결합 관측 차수는 `[2.0006880, 2.0001723, 2.0000431]`이다.
- `& $julia --startup-file=no benchmarks\compare\friction_stop_work_precision.jl .codex-depot\task030\friction_stop_work_precision.csv` — 헤더와 데이터 335행을 확인했다. 각 모델에 DOPRI5 23점(`m=4:2:48`), BDF·NDF 각각 22점(`m=4:2:46`)이 들어 있다. 수치가 기록된 행은 327개다.
- 기존 CLI 예제 28개는 변경 전후 stdout의 SHA-256이 일치했다. 기존 벤치마크 1,010줄은 시간 측정값과 그 비를 제외하고 문자 단위로 일치했다. 새 예제 구조 줄은 `ELECTRICAL 구조 hard_stop 저장 원소: 9 누락: 0`이다. H3의 희소·밀집 회로망 경로에서 센서 출력의 최대 절대 차이는 `1.215e-10`이었다. 사건 처리 없이 푼 두 BDF 경로의 끝 상태는 일치했다.

rtol `1e-10`에서 세 풀이기 중 가장 큰 상대 오차와 각 풀이기의 공통 사건 수는 다음과 같다.

| 모델 | 기준해 대비 최대 | Simscape 대비 최대 | 사건 수 |
|---|---:|---:|---:|
| F1 | 4.6870e-10 | 7.7288e-10 | 0 |
| F2 | 2.9612e-9 | 1.7345e-9 | 0 |
| H1 | 5.1964e-8 | 9.6793e-8 | 15 |
| H2 | 2.7813e-6 | 3.9551e-6 | 43 |
| H3 | 9.1316e-9 | 5.5164e-9 | 21 |

루트 `Pkg.test()`와 MATLAB 교대 측정은 샌드박스 밖 검수 항목이다. 이번 Nuri CSV는 행과 격자 확인에 사용했으며, 전체 테스트와 실행 시간이 겹쳤다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 이전 실행에서 `x0 = 0.1001`의 초기 모드가 기대와 달랐다 | Float64의 `0.1 + 1e-4`는 `0.10010000000000001`이다 | 갱신된 명세대로 `0.10005`와 `0.1002`를 검사하고 초기 모드 판정에는 계산한 경계를 사용했다 | 해결 |
| 속도 측정의 H1~H3에서 BDF·NDF 측정점 8개가 `BDF step size too small`로 종료됐다 | rtol이 `1e-14` 이하인 측정점의 적분이 최소 걸음 조건에 도달했다 | 029와 같은 규칙으로 해당 행의 `scd`와 `time_s`에 `NaN`을 쓰고 격자 전체를 기록했다. B1~B3의 허용 오차는 명세 값을 사용했다 | 받아들임 |

## 질문

없음.
