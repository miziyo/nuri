# 056a 보고서

## 구현한 것

| 파일 | 내용 |
| --- | --- |
| `packages/NuriSystem/src/signal_lookup_tables.jl`, `packages/NuriSystem/src/NuriSystem.jl` | 1~4차원 선형 보간, 1차원 수정 Akima 보간, 세 외삽 방식, 내림차순 축 정규화, 격자 칸 모드와 감시 함수를 추가했다. 시작 입력이 격자점이면 탐침 방향으로 칸을 고른다. |
| `packages/NuriSystem/src/signal_case.jl`, `packages/NuriSystem/src/case_solver.jl` | 조회 표 CLI 타입 네 개를 등록하고 TOML 중첩 배열을 축 순서대로 읽는다. 전체 패키지의 공개 이름과 CLI 등록에서 충돌이 없음을 확인했다. |
| `examples/system/lookup_table_2d.toml`, `benchmarks/bench_system_speed.jl` | T4 예제를 추가하고 기존 구조 검사의 별도 난수열 목록에 이름을 넣었다. |
| `packages/NuriSystem/test/lookup_tables.jl`, `packages/NuriSystem/test/runtests.jl` | 명세의 단위 테스트 1~9를 추가했다. 테스트 7은 모든 축의 격자점과 두 시작 사례를 검사한다. |
| `benchmarks/lookup_table_fixtures.jl`, `benchmarks/bench_lookup_tables.jl` | T1~T6 시스템을 만들고 기존 기준해와 Simscape CSV에 비교하는 B1·B2를 추가했다. |

## 테스트 결과

Julia 1.13.3에서 `AGENTS.md`의 depot 및 load path 설정으로 실행했다. 구현 전 기준본은 명세 직전 커밋 `fd8dab1`을 `.codex-depot/056a-comparison/baseline`에 추출해 사용했다. 기준본과 `main`의 벤치마크 실행 코드 및 CLI 예제는 같다.

| 실행 | 결과 |
| --- | --- |
| `julia --startup-file=no test/runtests.jl` | 18,353개 통과. 전체 패키지 15,224개, 코드 형식과 공개 문서 검사 3,095개, 내장 벤치마크 및 CLI 검사를 포함한다. 종료 코드 0. |
| `julia --startup-file=no .codex-depot/056a-comparison/final-diagnostics.jl` | 조회 표 검사 209개 통과. T1~T6의 사건 수는 풀이기 세 개 모두 16, 16, 10, 23, 26, 23개였고, 해석 시각과의 최대 차이는 `5.551115123125783e-16 s`였다. T6의 `simulation_output!`, `event_values!`, 왕복 `apply_event!`는 첫 호출 이후 각각 0바이트를 할당했다. |
| `julia --startup-file=no benchmarks/run.jl` | 기준본 3,396개, 구현 후 3,469개 검사 통과. 두 실행 모두 종료 코드 0이었다. B1 54개와 B2 18개가 통과했다. B1의 최대 상대 오차는 T6 BDF의 `rtol=1e-6`에서 `3.362158718e-5`였다. `rtol=1e-10`에서 기준해와 Simscape 대비 최대 상대 오차는 T5 DOPRI5의 `2.249385091e-8`과 `2.339890635e-8`이었다. |
| 전체 벤치마크 출력 비교 | `SPARSE_NETWORK B4`의 `build_s` 실행 시간 값을 제외한 기존 출력 2,078줄이 순서와 문자까지 같았다. 추가 출력은 `LOOKUP_TABLE` 54줄과 `ELECTRICAL 구조 lookup_table_2d 저장 원소: 0 누락: 0` 한 줄이었다. 총계의 증가분 73개는 B1·B2 검사 72개와 구조 검사 1개에 해당한다. |
| 기존 CLI 예제 출력 비교 | 기존 예제 46개가 모두 정상 종료했고, 구현 전후 출력이 바이트 단위로 같았다. 새 T4 예제는 CLI와 API가 정확히 같은 값을 내는 것을 확인했다. |

테스트 7에서 상한에서 밖으로 출발한 `:error` 모델은 세 풀이기 모두 `ArgumentError`로 끝났다. 내부 격자점에서 왼쪽으로 출발한 모델은 세 풀이기 모두 사건이 0개이고 마지막 표 출력이 `0.9001665833531718`이었다. 격자점에서 출발하는 T1 변형은 세 풀이기 모두 사건 14개와 처음 표 출력 1을 기록했다. 고정밀 DOPRI5 결과에 대한 상대 오차는 DOPRI5 `3.588164680e-10`, BDF `1.536062231e-9`, NDF `7.427089823e-10`이었다.

056a에는 새 격자 수렴 검사가 없다. 전체 벤치마크의 기존 관측 수렴 차수 `[2.0, 2.0]`은 구현 전후 같았다. 루트 테스트의 DOPRI5 한 걸음 보간 관측 차수는 4차 보간에서 `[4.997663408372351, 4.999418073556248]`, 5차 보간에서 `[6.00089794132432, 6.0003694954664555]`였다. 실행 기록과 출력 비교 결과는 `.codex-depot/056a-comparison`에 있다.

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
| --- | --- | --- | --- |
| 격자점에서 반대편으로 출발할 때 첫 교차가 빠졌다. | 기존 시작 칸 규칙으로는 첫 걸음의 탐침에서 이미 경계 반대편에 있었다. | 갱신된 명세 `ab992e9`에 따라 `start_mode!`가 탐침 방향의 칸을 고르게 하고 테스트 7에서 확인했다. | 해결 |
| 기준본 압축 해제가 실패했다. | `tar`가 Windows 절대 경로의 드라이브 문자를 원격 호스트로 해석했다. | 저장소 기준 상대 경로에서 다시 추출하고 아카이브와 파일 내용을 대조했다. | 해결 |
| 첫 단독 테스트 명령에서 `UndefVarError: packages`가 발생했다. | PowerShell이 Julia `-e` 인자의 문자열 따옴표를 전달하지 않았다. | 같은 테스트 진입점을 Julia 스크립트로 실행했다. | 해결 |
| 비교 스크립트 파일의 직접 실행이 거부됐다. | PowerShell 실행 정책이 `.ps1` 파일 실행을 막았다. | 같은 출력을 PowerShell 명령에서 직접 비교했다. | 우회 |

## 질문

명세 116행의 회로망 예제 경로 비교 적용 범위를 확인할 필요가 있다. `packages/NuriNetwork/test/sparse_network.jl`의 예제 순회는 T4의 TOML을 읽고, `electrical_network`나 `physical_network` 블록이 있는 경우에만 경로를 비교한다. T4는 신호 블록으로 구성돼 경로 비교 대상에서 제외됐다. 기존 순회 테스트는 통과했고, T4에 적용되는 희소·밀집 BDF 끝 값 검사와 예제 구조 검사도 통과했다.
