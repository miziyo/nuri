# 057b 보고서

## 구현한 것

| 파일 | 변경 내용 |
| --- | --- |
| `packages/NuriNetwork/src/domains.jl`, `component_interface.jl`, `NuriNetwork.jl` | 위치 기반 병진 영역과 영역 매개변수 인터페이스를 추가했다. |
| `packages/NuriNetwork/src/domain_parameters.jl`, `network_block.jl` | PB 포트를 연결 묶음으로 모아 중력과 경사를 전파하고, 망 복사본에 적용한다. 출처가 겹치면 두 부품 이름을 표시한다. |
| `packages/NuriNetwork/src/mechanical_translational_pb.jl`, `mechanical_translational_pb_sources_sensors.jl`, `translational_interface_pb.jl` | PB 부품 14개를 추가했다. World는 기존 `ground` 절점을 사용한다. |
| `packages/NuriNetwork/src/network_case.jl`, `examples/system/pb_translational.toml` | PB 부품의 CLI 등록과 P1 예제를 추가했다. |
| `packages/NuriNetwork/test/pb_translational.jl`, `runtests.jl` | 명세의 단위 테스트 1~7을 추가했다. |
| `benchmarks/pb_translational_fixtures.jl`, `bench_pb_translational.jl`, `bench_system_speed.jl` | P1~P3의 기준해와 Simscape 비교를 추가하고 기존 구조 검사 목록에 P1 예제 이름을 넣었다. |

모든 패키지의 공개 이름과 CLI 등록 이름을 검색했고 충돌이 없었다.

## 테스트 결과

AGENTS.md의 Julia 1.13.3 실행 파일과 `JULIA_DEPOT_PATH`, `JULIA_LOAD_PATH` 설정을 사용했다. 비교 기준은 명세 커밋 직전의 `main` 커밋 `21ac22f`다. 기준판 소스를 저장소 안의 `.codex-depot/057b-verification/before`에 풀어 실행했다.

| 검사 | 결과 |
| --- | --- |
| `julia --startup-file=no test/runtests.jl` | 110,363개 통과, 종료 코드 0. 전체 패키지 검사 107,032개와 공개 문서 검사 3,297개를 포함한다. 루트 테스트 내부에서도 전체 벤치마크가 통과했다. |
| `julia --startup-file=no benchmarks/run.jl` | 기준판 3,582개, 변경판 3,619개 모두 통과, 양쪽 종료 코드 0. |
| 057b 단위 테스트 | 87개 통과. P1~P3의 CLI와 API 결과가 정확히 같았다. DOPRI5, BDF, NDF의 자유 낙하 속도와 위치 오차는 모두 절대 1e-10 이내였고 P2의 인터페이스 방향 차이는 모두 상대 1e-12 이내였다. |
| 기존 예제의 자동 검사 | 희소·밀집 경로 비교 2,436개와 시스템의 희소·밀집 BDF 끝값 검사가 통과했다. 새 예제의 구조는 저장 원소 36개, 누락 0개다. |
| 기존 벤치마크 출력 | Julia 집계 행을 따로 확인하고 `SPARSE_NETWORK B4`의 `build_s` 실행 시간 값을 제외해 비교한 기존 2,208줄은 문자와 순서가 일치했다. `PB_TRANSLATIONAL` 27줄과 `ELECTRICAL 구조 pb_translational 저장 원소: 36 누락: 0` 한 줄이 추가됐다. Julia 집계는 기준해·Simscape 검사 36개와 구조 검사 1개만큼 늘었다. |
| 기존 CLI 출력 | 기존 TOML 예제 49개의 표준 출력과 표준 오류가 SHA-256 기준으로 일치했다. 6×6 열 격자의 생성된 TOML과 실제 CLI 출력도 일치했다. |
| 기존 물리망 | CLI 예제 물리망 30개에서 부품 275개의 타입과 필드, 초기 미분 상태 131개, 초기 대수값 216개, 시작 변위 값 132개가 일치했다. 각 부동소수점 값은 비트로 비교했다. |
| 기존 물리망 조립 회귀 | AB 망을 포함한 `NuriNetwork` 테스트의 조립 1,345건에서 조립 전후 부품 값 29,584개가 일치했다. 기준판과 변경판의 초기 미분 상태 10,220개, 초기 대수값 19,157개, 시작 변위 값 10,347개를 `UInt64` 비트로 비교해 모두 일치했다. |
| PB 원본 망 | `resolve_domain_parameters`가 새 부품 목록을 반환했다. 함수 호출과 `NetworkBlock` 조립 뒤에도 P1 원본의 부품과 연결 정보가 같았고, 원본 두 질량의 `gravity_force_N`은 0이었다. |

B1의 기준해 비교 27개와 B2의 Simscape 비교 9개가 모두 명세의 한계 안에 들었다. 아래 수치는 rtol `1e-10`에서 세 풀이기 중 가장 큰 상대 오차다.

| 모델 | 기준해 대비 | Simscape 대비 |
| --- | ---: | ---: |
| P1 | 4.053699636e-9 | 1.289065608e-8 |
| P2 | 1.948468380e-9 | 5.473498316e-9 |
| P3 | 1.904708696e-8 | 2.512443316e-8 |

기존 격자 수렴 검사의 관측 차수 `[2.0, 2.0]`과 열 과도 해석의 공간·시간 관측 차수 `[2.000688003950335, 2.0001723307713366, 2.000043108458663]`가 기준판과 일치했다. PB 검사는 고정 기록 격자에서 풀이기의 허용 오차를 바꿔 판정했다.

실행 로그, 출력 비교, 초기 상태 기록은 `.codex-depot/057b-verification/`에 있다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
| --- | --- | --- | --- |
| 첫 P1 CLI 실행에서 `domain_parameters.jl`의 절점 키 삽입이 `TypeError`로 실패했다. | 튜플 키에 실제 분야 값과 맞지 않는 타입 제약을 걸었다. | 키의 분야 타입을 `Type`으로 바꿨다. P1 CLI와 PB 단위 테스트가 통과했다. | 해결 |
| 물리망 초기 상태를 기록하는 보조 도구가 생성자 소스를 찾지 못했다. | Windows의 CRLF 줄 끝이 생성자 마지막 행을 찾는 정규식과 일치하지 않았다. | 보조 도구에서 줄 끝을 LF로 맞춘 뒤 비교를 다시 실행했다. | 해결 |
| 부품의 일반 직렬화 해시가 두 실행에서 달랐다. | 일반 직렬화가 부품의 필드값과 함께 실행별 타입 식별 정보를 기록했다. | 각 실행 안에서 망의 조립 전후 부품을 확인하고, 실행 간에는 CLI 예제 부품의 타입·필드·부동소수점 비트를 직접 기록해 비교했다. | 해결 |
| 기존 CLI 예제의 부품 기록 도중 열 블록 종류를 찾지 못했다. | 부품 기록용 보조 도구가 CLI에서 로드하는 `NuriHeat`를 불러오지 않았다. | 실제 CLI와 같이 `NuriHeat`를 로드한 뒤 CLI 예제 49개의 기록을 다시 만들었다. | 해결 |

## 질문

없음.
