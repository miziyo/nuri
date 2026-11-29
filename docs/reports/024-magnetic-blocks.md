# 024 보고서

## 구현한 것

- `packages/NuriNetwork/src/domains.jl`과 `NuriNetwork.jl`에 자기 분야 `Magnetic`을 연결했다. 기준 절점 `ground`는 0 A이고 Newton 시작값은 기본값 0이다. `magnetic_elements.jl`과 `magnetic_sources_sensors.jl`에 자기 부품 11개의 식, 편미분, 생성자 검사를 구현했다.
- `packages/NuriNetwork/src/network_case.jl`에 부품의 CLI 종류와 SI 매개변수를 등록했다. `examples/system/magnetic_coil.toml`에 K1을 추가했고 `benchmarks/bench_system_speed.jl`에서 이 예제의 구조를 별도 난수열로 검사한다.
- `packages/NuriNetwork/test/magnetic.jl`에 단위 테스트 1~8을 추가하고 패키지의 `test/runtests.jl`에 연결했다. 변압기의 종속 상태와 희소 경로의 조밀 대체를 검사한다.
- `benchmarks/magnetic_fixtures.jl`은 시제품의 부품 추가·입력 연결 순서로 K1~K4를 구성하고 기준 CSV를 읽는다. `benchmarks/bench_magnetic.jl`은 B1과 B2를 검사한다.
- `benchmarks/compare/magnetic_work_precision.jl`은 K1의 정확도와 실행 시간을 CSV에 기록한다. `benchmarks/compare/alternating_timing.jl`에 `magnetic` 항목과 Simscape 비교 쌍 세 개를 등록했다.

## 테스트 결과

`AGENTS.md`에 명시된 Julia 1.13.3 실행 파일과 `JULIA_DEPOT_PATH`, `JULIA_LOAD_PATH`를 사용했다.

| 실행 명령 | 결과 |
|---|---|
| `& $julia --startup-file=no test/runtests.jl` | 8,664개 통과, 종료 코드 0. 전체 패키지 검사 6,973개 중 새 자기 단위 검사는 118개다. K1의 기존 조밀·희소 경로 비교와 CLI·API 결과의 정확 일치도 통과했다. |
| `& $julia --startup-file=no benchmarks/run.jl` | 1,239개 통과, 종료 코드 0. B1 36건과 B2 12건을 통과했다. |
| `& $julia --startup-file=no benchmarks/compare/magnetic_work_precision.jl .codex-depot/task024/magnetic_work_precision.csv` | 한 번 실행해 종료 코드 0을 확인했다. 명세의 헤더와 풀이기별 허용 오차 23개를 확인했다. CSV 데이터는 총 69행이고 최대 scd는 DOPRI5 12.8144, BDF 10.7030, NDF 10.7137이다. |
| `git diff --check` | 통과. 변경 파일의 BOM 없는 UTF-8 인코딩을 확인했다. |

K1의 B1 최대 상대 오차는 BDF `rtol=1e-6`에서 `1.533410027e-3`이었다. 단위 테스트 6과 같은 DOPRI5 `rtol=1e-10`에서는 `1.275809093e-8`이었다. K1의 B2 최대 상대 차이는 BDF에서 `4.507261249e-7`이었다. K2~K4의 최대값은 B1 `7.921235684e-16`, B2 `6.609538219e-15`였다. B2는 저장소에 있는 Simscape 기록과 비교했다.

변압기의 종속 상태는 1개였다. 정상 자속으로 정규화한 두 자속 합의 최대 절댓값은 `1.694065895e-16`, 닫힌 해와의 최대 상대 오차는 `1.499942884e-11`이었다. 희소 경로는 조밀 풀이로 대체되었고 출력이 일치했다.

기존 CLI 예제 22개의 표준 출력은 파일별로 바이트 단위까지 같았다. 기존 벤치마크 842줄은 022 B4의 `build_s` 실측값만 가린 뒤 순서와 문자가 모두 같았다. 새 출력은 K1~K4 수치 36줄과 K1 예제 구조 1줄이다. 기존 자체 검사에서 관측한 수렴 차수는 `2.0, 2.0`이고 정상 열전도 MMS의 공간 차수는 `2.0013355, 2.0003338, 2.0000834`였다.

루트 `Pkg.test()`와 MATLAB 교대 측정은 검수 단계의 실행 항목이다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 기존 CLI 예제의 첫 출력 수집에서 파일 이름이 겹쳤다 | 정상·비정상 열전도 예제에 각각 `rod.toml`이 있다 | 비교 파일 이름에 예제의 상대 경로를 포함해 두 출력을 따로 수집했다. 예제 22개를 모두 비교했다 | 해결 |
| 022 B4의 `build_s` 값이 두 벤치마크 실행에서 달랐다 | 준비 시간을 매번 다시 잰다 | 명세대로 비교에서 실측값만 가렸다. 두 실행의 준비 시간 `0.249498 s`, `0.216911 s`는 모두 `1.0 s` 한계를 통과했다 | 받아들임 |

## 질문

없음.
