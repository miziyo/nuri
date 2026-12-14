# 057a 보고서

## 구현한 것

| 파일 | 변경 내용 |
| --- | --- |
| `packages/NuriNetwork/src/domains.jl`, `component_interface.jl`, `NuriNetwork.jl` | 각도 기반 회전 영역과 시작 변위 인터페이스를 정의하고 공개했다. |
| `packages/NuriNetwork/src/initial_displacements.jl`, `physical_network.jl` | 기준점에서 연결 그래프를 너비 우선으로 풀고 포트 변위로 초기 상태를 조립한다. 연결이 모순되면 부품 이름과 함께 오류를 던진다. |
| `packages/NuriNetwork/src/mechanical_rotational_ab.jl` | AB 관성, 스프링, 감쇠기, 관성기, 간격 블록, 시작 상대각 부품을 구현했다. |
| `packages/NuriNetwork/src/mechanical_rotational_ab_sources_sensors.jl`, `rotational_interface_ab.jl` | 토크·각속도 원천, 운동·토크 센서, 기존 회전 영역과의 인터페이스를 구현했다. AB의 기준 절점은 `ground`다. |
| `packages/NuriNetwork/src/network_case.jl`, `examples/system/ab_rotational.toml` | AB 부품 13개의 CLI 종류와 매개변수 매핑, A1 예제를 추가했다. |
| `packages/NuriNetwork/test/ab_rotational.jl`, `runtests.jl` | 명세의 단위 테스트 1~7을 추가했다. |
| `benchmarks/ab_rotational_fixtures.jl`, `bench_ab_rotational.jl`, `bench_system_speed.jl` | A1~A3 공유 구성과 기준 기록 비교를 추가했다. 기존 구조 검사에는 새 예제 이름만 추가했다. |

모든 패키지의 공개 이름과 CLI 등록을 검색했으며 충돌은 없었다.

## 테스트 결과

AGENTS.md의 Julia 1.13.3 실행 파일과 `JULIA_DEPOT_PATH`, `JULIA_LOAD_PATH` 설정을 사용했다. 비교 기준은 명세 커밋 직전의 `main` 커밋 `923c97d`를 저장소 아래 별도 디렉터리에 푼 소스다.

| 검사 | 결과 |
| --- | --- |
| `julia --startup-file=no test/runtests.jl` | 110,174개 통과, 종료 코드 0. 전체 패키지 검사 106,929개, 문서 형식 검사 3,211개, 루트에서 다시 실행한 전체 벤치마크를 포함한다. |
| `julia --startup-file=no benchmarks/run.jl` | 기준판 3,545개, 변경판 3,582개 전부 통과했다. 양쪽 종료 코드는 0이다. |
| 057a 단위 테스트 | 63개 통과했다. A1~A3의 CLI와 API 결과가 정확히 같고, A2의 인터페이스 방향과 A3의 각도 감싸기 검사도 통과했다. |
| 기존 예제 자동 검사 | `NuriNetwork`의 희소·밀집 경로 비교 2,426개와 `NuriSystem`의 희소·밀집 BDF 끝값 검사가 통과했다. 새 예제 구조는 저장 원소 36개, 누락 0개였다. |
| 기존 벤치마크 출력 | `SPARSE_NETWORK B4`의 `build_s` 실행 시간 값과 Julia 집계 행을 제외한 기존 2,179줄이 순서와 문자까지 같았다. `AB_ROTATIONAL` 27줄과 `ELECTRICAL 구조 ab_rotational 저장 원소: 36 누락: 0` 한 줄이 추가됐다. Julia 집계에는 정확도 검사 36개와 새 예제 구조 검사 1개가 추가됐다. |
| 기존 CLI 출력 | 기존 TOML 예제 48개의 CLI 표준 출력과 표준 오류가 SHA-256 기준으로 일치했다. 별도로 6×6 열 격자의 생성된 TOML과 실제 CLI 출력도 일치했다. |
| 기존 물리망 초기 상태 | 기존 CLI 예제의 물리망 29개에서 초기 미분 상태 125개와 초기 대수값 204개를 `UInt64`로 재해석해 기준판과 비교했고 모든 비트가 같았다. 기존 물리망을 만드는 `NuriNetwork` 테스트에서도 `network_layout` 호출 1,325건의 초기 상태 값 10,118개를 변경 전의 `initial_states(component)` 연결 방식과 비트 단위로 비교했다. 전부 일치했다. |

B1의 기준해 비교 27개와 B2의 Simscape 비교 9개가 명세의 한계 안에 들었다. 아래는 rtol `1e-10`에서 DOPRI5, BDF, NDF 중 가장 큰 상대 오차다.

| 모델 | 기준해 대비 | Simscape 대비 |
| --- | ---: | ---: |
| A1 | 3.667648e-9 | 7.860672e-9 |
| A2 | 1.792839e-9 | 1.804801e-9 |
| A3 | 8.410544e-9 | 8.503156e-9 |

기존 격자 수렴 검사에서 관측 차수 `[2.0, 2.0]`과 열 과도 해석의 공간·시간 관측 차수 `[2.000688003950335, 2.0001723307713366, 2.000043108458663]`가 기준판과 같았다. 057a의 B1과 B2는 고정 기록 격자에서 허용 오차를 바꾸어 판정한다.

실행 로그, 출력 비교, 초기 상태의 비트 기록은 `.codex-depot/057a-check/`에 있다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
| --- | --- | --- | --- |
| `test/cleanup.jl`의 문서 서명 검사 1개가 실패했다. | 새 테스트의 여러 줄 TOML 문자열 끝에 있는 따옴표가 줄 맨 앞에서 문서 문자열 시작으로 인식됐다. | 닫는 따옴표를 들여쓴 뒤 057a 단위 테스트 63개와 문서 형식 검사 3,211개를 다시 실행해 통과했다. | 해결 |
| CLI 출력 파일의 상대 경로 계산이 실패했다. | Windows PowerShell 5.1의 `.NET`에 `Path.GetRelativePath`가 없다. | 확인된 기준 디렉터리 접두사를 경로에서 잘라 같은 상대 파일을 비교했다. | 해결 |
| 출력 비교용 `.ps1`을 직접 실행할 수 없었다. | Windows PowerShell의 스크립트 실행 정책이 직접 실행을 막았다. | 같은 비교 명령을 현재 셸에서 실행해 결과를 기록했다. | 우회 |

## 질문

없음.
