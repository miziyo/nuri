# 050 보고서

## 구현한 것

| 파일 | 내용 |
|---|---|
| `packages/NuriNetwork/src/planetary_mesh.jl`, `planetary_gears.jl`, `NuriNetwork.jl` | 세 가지 유성 맞물림의 운동학, 토크·발열, 해석 Jacobian, 온도표 구간 모드와 합성 기어 7개를 추가했다. |
| `packages/NuriNetwork/src/network_case.jl`, `examples/system/planetary_gear.toml` | Simscape 키를 CLI에 연결하고 PG3 예제를 추가했다. |
| `packages/NuriNetwork/test/planetary_gears.jl`, `runtests.jl` | 단위 테스트 1~11을 추가했다. |
| `benchmarks/planetary_fixtures.jl`, `bench_planetary.jl`, `bench_system_speed.jl` | 모델 8개의 합성·손 조립과 B1~B3를 구현하고 PG3를 기존 구조 검사에 등록했다. |
| `benchmarks/compare/planetary_work_precision.jl`, `alternating_timing.jl` | 정확도·시간 CSV 생성과 Simscape 교대 측정 항목을 추가했다. |

## 테스트 결과

AGENTS.md의 Julia 1.13.3, 저장소 depot, 패키지 로드 경로로 실행했다.

| 실행 | 결과 |
|---|---|
| `& $julia --startup-file=no test/runtests.jl` | 종료 코드 0. 패키지 검사 11,983개, CLI 정상·오류 경로 12개, 벤치마크 호출과 수렴 차수 확인 2개, 정리 규칙과 공개 문서 2,742개, 나머지 CLI 검사까지 모두 통과했다. |
| `& $julia --startup-file=no benchmarks/run.jl` | 2,697개 모두 통과했다. B1 72개, B2·B3 각 24개를 포함한다. 기존 격자 수렴 벤치마크의 관측 차수는 2.0, 2.0이었다. |
| `& $julia --startup-file=no benchmarks/compare/planetary_work_precision.jl .codex-depot/planetary_work_precision.csv` | 한 번 실행해 데이터 536줄과 헤더 1줄을 확인했다. 모델마다 DOPRI5 23점, BDF·NDF 각 22점이며 키 536개가 모두 고유하다. |
| 변경 전후 출력 비교 | 실행 시간 값을 제외한 기존 벤치마크 출력 1,551줄이 일치했다. 새 PG3 구조 줄은 저장 원소 49개, 누락 0개였다. 기존 CLI 예제 38개의 출력은 바이트 단위로 일치했다. |

새 단위 테스트 364개와 PG3의 기존 희소·조밀 검사 29개를 개별 실행으로도 확인했다. [루트 테스트 로그](../../.codex-depot/050-full-tests.log) · [전체 벤치마크 로그](../../.codex-depot/050-full-bench.log)

`rtol=1e-10`에서 8개 모델과 세 방법을 통틀어 기준해 대비 최대 상대 오차는 3.8774e-9, Simscape 대비 최대 상대 차이는 4.0862e-9였다. 같은 허용 오차에서 사건 수는 PG3 6, RV2 12, ST1 6이며 다른 모델은 0이었다. ST1 NDF의 `rtol=1e-6` 상대 오차는 5.8848e-6으로 한계 2e-5 안이었다.

정확도·시간 CSV의 530개 점에 수치가 기록됐다. PG3, RV2, ST1의 BDF·NDF에서 `rtol=3.162278e-15`인 6개 점은 `NaN`으로 기록됐다. 시제품 CSV에서도 실패한 점이며, 구현에서 새로 실패한 점은 없었다. 속도 판정은 검수 단계에서 한다. [CSV](../../.codex-depot/planetary_work_precision.csv)

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| ST1 NDF `rtol=1e-6`에서 300 K 교차가 중복 기록되고 상대 오차가 7.24e-3이었다. | 첫 교차 약 3.9e-14 s 뒤 재시작에서 같은 표 경계를 다시 감지했다. 올바른 온도표 모드에서 벗어나 이후 각속도와 온도에 오차가 생겼다. | 손실 식의 상쇄를 줄인 뒤에도 중복이 남았고, 회전 흐름 합산 순서를 바꾸는 방법도 통과하지 못했다. 발열을 동치인 `Q = (Trq + μw)w`로 계산해 BDF와 NDF 모두 사건 6회와 B1 한계를 확인했다. | 해결 |
| 변경 전 벤치마크 실행에서 시스템 구조 검사가 새 PG3 파일을 만났다. | 벤치마크가 시작할 때 로드한 기존 패키지에서 실행 도중 추가된 예제를 읽었다. | 작업 시작 커밋의 파일을 임시 폴더에 펼쳐 기존 시스템 구조 검사 출력을 보완한 뒤 1,551줄을 대조했다. | 해결 |
| 정확도·시간 측정에서 6개 점의 BDF·NDF 풀이가 종료됐다. | 가장 엄격한 허용 오차에서 첫 효율표 경계 부근의 적분 간격이 하한에 닿았다. | 시제품 CSV에서도 실패한 점임을 확인하고 정의된 CSV 형식으로 기록했다. | 받아들임 |

## 질문

없음
