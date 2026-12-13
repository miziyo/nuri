# 056b 보고서

## 구현한 것

| 파일 | 내용 |
| --- | --- |
| `packages/NuriSystem/src/delaunay.jl` | 순수 Julia로 2D 삼각형과 3D 사면체의 들로네 분할을 만들고, 단체 이웃과 볼록 껍질을 계산했다. |
| `packages/NuriSystem/src/signal_scattered_lookup_tables.jl`, `packages/NuriSystem/src/NuriSystem.jl` | `ScatteredLookupTable`의 선형 보간, 두 외삽 방식, 모드 전환, 감시 함수, 탐침 시작 처리를 추가했다. |
| `packages/NuriSystem/src/signal_case.jl`, `packages/NuriSystem/src/case_solver.jl` | 두 CLI 타입을 등록하고 좌표, 값, 외삽 방식의 TOML 입력을 연결했다. 추가 전에 모든 패키지의 공개 이름과 CLI 등록 이름에 충돌이 없음을 확인했다. |
| `examples/system/scattered_lookup_2d.toml`, `benchmarks/bench_system_speed.jl` | S1 CLI 예제를 추가하고 기존 구조 검사의 별도 난수열 예제 목록에 넣었다. |
| `benchmarks/scattered_lookup_fixtures.jl`, `benchmarks/bench_scattered_lookup_tables.jl` | S1~S5 시스템, 기존 기준 CSV 읽기와 B1~B3 검사를 추가했다. |
| `packages/NuriSystem/test/scattered_lookup_tables.jl`, `packages/NuriSystem/test/runtests.jl` | 명세의 단위 테스트 1~9를 추가했다. |

분할에는 권장된 Bowyer–Watson 점 삽입을 사용했다. 점 집합의 지름 L을 기준으로 `1e4 L` 크기의 보조 단체를 만들었다. 외접원·외접구의 포함 여부는 부호 있는 행렬식으로 판단한다. 행렬식이 반올림 오차 범위에 가까우면 원래 좌표를 정확한 유리수로 변환해 부호를 확인한다. 연결 목록 네 개가 MATLAB 자료와 정확히 일치했고, 난수 점 두 집합의 빈 외접원·외접구와 껍질 부피 검사도 통과했다.

## 테스트 결과

`AGENTS.md`의 depot과 load path 설정으로 Julia 1.13.3을 실행했다. 구현 전 기준본은 명세 직전 커밋 `72bd4c9`를 저장소 기준 상대 경로 `.codex-depot/056b-baseline`에 추출했다.

| 실행 | 결과 |
| --- | --- |
| `julia --startup-file=no test/runtests.jl` | 110,015개 통과, 종료 코드 0. 전체 패키지 106,850개와 정리 규칙·공개 문서 3,131개를 포함한다. 루트 테스트 안의 전체 벤치마크 실행도 통과했다. |
| 산포 조회 표 단위 테스트 단독 실행 | 91,625개 통과. S4의 안과 밖 모드에서 `simulation_output!`과 `event_values!`는 첫 호출 이후 각각 0바이트를 할당했다. |
| `julia --startup-file=no benchmarks/run.jl` | 구현 전 3,469개, 구현 후 3,545개 통과. 종료 코드는 모두 0이었다. 증가분 76개는 B1 45개, B2 15개, B3 15개, 새 예제 구조 검사 1개다. |
| 기존 벤치마크 출력 비교 | `SPARSE_NETWORK B4`의 `build_s` 실행 시간 값을 제외한 기존 결과 2,133줄이 순서와 문자까지 같았다. 결과 출력에는 `SCATTERED_LOOKUP` 45줄과 `ELECTRICAL 구조 scattered_lookup_2d 저장 원소: 0 누락: 0` 한 줄이 추가됐다. Julia 테스트 요약의 총계에는 위 76개가 반영됐다. |
| CLI 예제 출력 비교 | 기존 47개 예제를 양쪽에서 `bin/nuri.jl`의 `main`으로 실행했고, 출력의 SHA-256이 일치했다. 새 S1 예제는 CLI subprocess와 BDF API 결과가 정확히 같았다. S2~S5도 TOML을 읽은 결과와 BDF API 결과가 정확히 같았다. |

B1 전체의 최대 상대 오차는 S4 BDF의 `rtol=1e-6`에서 `2.882109175e-5`였다. 아래 표는 `rtol=1e-10`에서 풀이기 세 개의 최대 상대 오차와 공통 사건 수다.

| 모델 | 독립 기준해 | Simscape | 사건 수 |
| --- | ---: | ---: | ---: |
| S1 | 3.313049682e-9 | 4.717021348e-9 | 18 |
| S2 | 3.706114873e-10 | 5.617265026e-10 | 11 |
| S3 | 1.798140523e-11 | 2.835024451e-11 | 8 |
| S4 | 1.959582585e-9 | 2.274384347e-9 | 24 |
| S5 | 2.103638784e-9 | 2.608308869e-9 | 19 |

기준 사건 시각과의 최대 차이는 `4.440892098500626e-16 s`였다. 새 예제의 희소·밀집 BDF 끝 값은 모두 `0.17519998354466573`이었다. 이 작업에는 새 수렴 차수 검사가 없다. 기존 벤치마크의 관측 차수 `[2.0, 2.0]`은 구현 전후 같았고, 루트 테스트의 DOPRI5 한 걸음 보간 관측 차수는 4차 보간에서 `[4.997663408372351, 4.999418073556248]`, 5차 보간에서 `[6.00089794132432, 6.0003694954664555]`였다.

실행·비교 기록은 `.codex-depot/056b-full-test.log`, `.codex-depot/056b-bench-before.log`, `.codex-depot/056b-bench-after.log`, `.codex-depot/056b-comparison.log`와 `.codex-depot/056b-cli-*.log`에 있다.

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
| --- | --- | --- | --- |
| S1 예제의 표 값을 생성하는 첫 명령이 `UndefVarError: benchmarks`로 끝났다. | PowerShell을 거치면서 Julia `-e`의 경로 문자열 따옴표가 없어졌다. | 작업 영역의 임시 Julia 스크립트에서 fixture를 읽어 값을 생성했다. | 해결 |
| 실행 도중 CLI 출력 파일의 해시를 읽을 수 없었다. | PowerShell의 출력 리디렉션이 실행 중인 로그 파일을 사용하고 있었다. | 두 CLI 실행이 정상 종료한 후 해시를 비교했다. | 해결 |

## 질문

없음
