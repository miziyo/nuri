# 025 보고서

## 구현한 것

- `packages/NuriNetwork/src/reluctance_force_actuator.jl`에 자기 자속과 직선 운동을 결합하는 구동기를 구현했다. 열린 모드는 현재 간격, 접촉 모드는 최소 간격으로 릴럭턴스를 계산한다. 정확한 편미분과 상승 방향 감시 함수로 접촉과 떨어짐을 처리한다.
- `packages/NuriNetwork/src/NuriNetwork.jl`과 `packages/NuriNetwork/src/network_case.jl`에 Julia API와 CLI 종류를 등록했다. `examples/system/solenoid_actuator.toml`은 접촉이 없는 A1을 희소 풀이로 실행한다. 스프링 강성은 5e4 N/m, 감쇠 계수는 50 N·s/m, 종료 시각은 5e-3 s다. `benchmarks/bench_system_speed.jl`에서 별도 난수열로 구조를 검사한다.
- `packages/NuriNetwork/test/reluctance_actuator.jl`에 명세의 단위 테스트 1~6을 추가하고 `packages/NuriNetwork/test/runtests.jl`에 연결했다. 테스트 6은 A1의 CLI 예제와 Julia API 결과를 비교한다.
- `benchmarks/actuator_fixtures.jl`은 시제품 순서로 희소 A1·A2를 구성하고 기준 CSV를 읽는다. `benchmarks/bench_reluctance_actuator.jl`은 기준해 B1, Simscape B2, 사건 B3을 검사한다.
- `benchmarks/compare/actuator_work_precision.jl`은 A1·A2의 정확도와 실행 시간을 CSV에 기록한다. `benchmarks/compare/alternating_timing.jl`에 `actuator`와 Simscape 비교 쌍 세 개를 등록했다.

## 테스트 결과

`AGENTS.md`의 Julia 1.13.3 실행 파일과 `JULIA_DEPOT_PATH`, `JULIA_LOAD_PATH`를 사용했다.

| 실행 명령 | 결과 |
|---|---|
| `& $julia --startup-file=no test/runtests.jl` | 종료 코드 1. 패키지 검사 7,018개 전부 통과. 기존 BDF 끝 값 비교, 025 단위 테스트 34개, 벤치마크 하위 프로세스 실행 검사가 통과했다. `test/cleanup.jl:34`의 정리 검사에서 1,692개 통과, 1개 실패로 중단됐다. 뒤에 있는 CLI 검사 4개 그룹은 실행되지 않았다. |
| `& $julia --startup-file=no benchmarks/run.jl` | 종료 코드 0. 1,279개 통과. B1~B3 검사 39개와 A1 예제의 구조 검사도 통과했다. 저장 원소는 25개, 누락은 0개였다. |
| `& $julia --startup-file=no benchmarks/compare/actuator_work_precision.jl .codex-depot/task025/actuator_work_precision.csv` | 한 번 실행해 종료 코드 0을 확인했다. 명세의 헤더와 데이터 138행을 확인했다. 모델·풀이기 조합 6개마다 서로 다른 허용 오차 23개를 기록했다. |
| `git diff --check` | 통과. 구현 변경 파일의 BOM 없는 UTF-8 인코딩을 확인했다. |

B1의 최대 상대 오차는 A2 NDF `rtol=1e-6`에서 `3.469247282e-5`였다. A2 DOPRI5 `rtol=1e-10`에서는 `8.843335902e-11`이었다. B2의 최대 상대 차이는 A1 BDF에서 `7.374628448e-9`였다.

B3에서 A1은 모든 방법과 허용 오차에서 사건이 0개였다. A2의 `rtol=1e-10`에서는 방법마다 사건이 1개였다. 시각 오차는 DOPRI5 `2.392183673e-14 s`, BDF `3.234461310e-13 s`, NDF `1.270502800e-13 s`였다. R1의 첫 접촉과 떨어짐 시각 오차는 각각 `4.337e-19 s`, `4.610e-15 s`였고, 위치와 속도의 최대 절대 오차는 각각 `8.174e-14 m`, `1.235e-10 m/s`였다.

기존 CLI 예제 23개는 `bin/nuri.jl`의 `main`으로 다시 실행했다. 표준 출력 기록 `cli-a1.txt`는 구현 전 `cli-before.txt`와 바이트 단위로 같았다. 테스트 6에서 실제 A1 CLI 프로세스의 표준 출력도 Julia API 요약과 일치했다. 벤치마크 기록 `bench-a1.txt`와 구현 전 `bench-before.txt`를 비교했다. 기존 벤치마크 출력 879줄은 022 B4의 `build_s` 실측값을 가린 뒤 순서와 문자가 모두 같았다. 새 출력은 A1·A2 수치 18줄과 구조 1줄이다. 기록은 `.codex-depot/task025/`에 있다. 기존 자체 검사의 관측 수렴 차수는 `2.0, 2.0`이고 정상 열전도 MMS의 공간 차수는 `2.0013355, 2.0003338, 2.0000834`였다.

속도 측정의 최대 scd는 A1에서 DOPRI5 `14.5872`, BDF `12.0730`, NDF `12.0732`였고, A2에서는 차례대로 `14.2529`, `11.9519`, `11.9686`이었다. 이 실행은 CSV 생성 검증에 사용했다. 루트 `Pkg.test()`와 MATLAB 교대 측정은 실행하지 않았다.

## 명세와 다른 점

루트 테스트 합격 기준은 구동기 소스의 파일 첫 줄에 대한 정리 검사 실패로 충족하지 못했다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| `packages/NuriSystem/test/system_speed.jl:118`의 기존 조밀·희소 BDF 끝 값 비교에서 새 A2 예제가 `BDF step size too small at t = 0.006090213654743368`로 중단됐다 | 이 검사는 `solve_ode`를 직접 호출하므로 A2의 접촉 시각에도 초기 열림 모드가 유지된다 | 명세 구현 3과 단위 테스트 6을 따라 예제와 API 비교를 접촉 없는 A1로 맞췄다. 기존 BDF 테스트의 통과를 확인했다 | 해결 |
| `test/cleanup.jl:34`의 파일 첫 줄 검사가 `packages/NuriNetwork/src/reluctance_force_actuator.jl:1`에서 실패했다 | 첫 줄이 docstring의 `"""`로 시작한다. 기존 정리 검사는 Julia 파일이 `#` 주석으로 시작해야 한다고 검사한다 | 구동기 소스 첫 줄에 한국어 파일 설명 주석을 추가하면 된다. 이번 수정 범위는 예제, 테스트 6, 보고서다 | 결정 대기 |
| 속도 측정의 BDF·NDF 5점에서 `BDF step size too small`이 발생했다 | `rtol=1e-15`인 A1·A2의 BDF·NDF 네 점과 A2 BDF의 `rtol=3.162278e-15` 한 점에서 최소 걸음 크기 한계에 도달했다 | 명세대로 해당 행의 scd와 시간을 `NaN`으로 쓰고 모든 조합의 행을 기록했다 | 받아들임 |
| 022 B4의 `build_s` 실측값이 구현 전후에 달랐다 | 두 번의 실행에서 조립 시간을 각각 쟀다 | 명세대로 문자 비교에서 실측값만 가렸다. 구현 전 `0.293669 s`와 A1 재실행 `0.252158 s` 모두 `1.0 s` 한계를 통과했다 | 받아들임 |

## 질문

정리 검사를 통과하도록 `packages/NuriNetwork/src/reluctance_force_actuator.jl`의 첫 줄에 파일 설명 주석 한 줄을 추가해도 되는가?
