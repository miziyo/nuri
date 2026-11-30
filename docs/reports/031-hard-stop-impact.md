# 031 보고서

## 구현한 것

| 파일 | 내용 |
|---|---|
| `packages/NuriNetwork/src/hard_stops.jl`, `network_case.jl` | 직선·회전 Hard Stop의 `:impact` 모드, 감시 함수, 반발·접촉·해제 규칙과 CLI의 `modechart` 매개변수 |
| `packages/NuriNetwork/src/component_interface.jl`, `NuriNetwork.jl` | 속도 되맞춤과 운동량 상태를 지정하는 부품 함수 네 개의 기본 구현과 공개 인터페이스 |
| `packages/NuriNetwork/src/mechanical_translational.jl`, `mechanical_rotational.jl`, `slider_crank.jl` | 질량, 관성, 직선·회전 관성기, Slider-Crank의 운동량 상태 번호 |
| `packages/NuriNetwork/src/impulse_reset.jl`, `network_block.jl` | 자유·시험 모드의 상태 미분 차로 충격량을 분배하는 밀집·희소 회로망 공통 사건 처리 |
| `packages/NuriNetwork/test/hard_stop_impact.jl`, `friction_stop.jl`, `runtests.jl` | 031 단위 테스트 1~8 등록과 명세에서 허용한 030 CLI 오류 검사 수정 |
| `examples/system/hard_stop_impact.toml`, `benchmarks/bench_system_speed.jl` | I1 CLI 예제와 독립 난수열을 쓰는 희소 구조 검사 등록 |
| `benchmarks/impact_fixtures.jl`, `benchmarks/bench_impact.jl` | 시제품과 같은 부품 이름·순서를 쓰는 I1~I4, 출력 선택과 기준·Simscape CSV 비교. 기존 `benchmarks/run.jl`의 파일 탐색으로 실행된다. |
| `benchmarks/compare/impact_work_precision.jl`, `alternating_timing.jl` | Nuri 정확도·시간 CSV와 Simscape 풀이기 비교 쌍 셋 |

## 테스트 결과

Julia 1.13.3과 AGENTS.md의 `JULIA_DEPOT_PATH`, `JULIA_LOAD_PATH`로 실행했다.

- `& $julia --startup-file=no test\runtests.jl` — 종료 코드 0, 총 10,327개 통과. 패키지 검사는 8,170개였다. 전체 실행을 시작한 뒤 충격량 계산의 미분 버퍼를 0으로 초기화하도록 정리했다. 최종 코드로 031 단위 검사 80개를 별도로 실행했고, 루트 테스트에서 최종 코드의 벤치마크 실행도 통과했다.
- `& $julia --startup-file=no benchmarks\run.jl` — 종료 코드 0, 1,591개 통과. B1 기준해 36개, B2 Simscape 12개, B3 사건 수 12개가 모두 통과했다.
- `& $julia --startup-file=no benchmarks\compare\impact_work_precision.jl .codex-depot\impact_work_precision.csv` — 종료 코드 0, 데이터 268행과 헤더 1행을 확인했다. 각 모델은 DOPRI5 23점(`m=4:2:48`), BDF·NDF 각각 22점(`m=4:2:46`)이다. 유한한 측정값을 기록한 행은 258개다.
- 기존 CLI 예제 29개의 stdout SHA-256이 모두 일치했다. 기존 벤치마크 1,056줄은 실행 시간 값과 테스트 집계, 새 충돌 결과 및 예제 구조 한 줄을 제외한 뒤 문자 단위로 일치했다. 새 예제의 구조 줄은 `ELECTRICAL 구조 hard_stop_impact 저장 원소: 9 누락: 0`이다.

rtol `1e-10`에서 세 풀이기의 최대 상대 오차와 공통 사건 수를 기록했다.

| 모델 | 기준해 대비 최대 | Simscape 대비 최대 | 사건 수 |
|---|---:|---:|---:|
| I1 | 1.964260032e-8 | 5.448089244e-8 | 22 |
| I2 | 6.322929743e-7 | 6.148765878e-7 | 7 |
| I3 | 1.619918880e-8 | 3.041280006e-8 | 7 |
| I4 | 2.090986329e-8 | 1.203490528e-8 | 5 |

I1의 떨어짐 시각은 `4.001273239597789 s`로 닫힌 해와 `1.7764e-15 s` 차이였다. 밀집·희소 DOPRI5 출력의 최대 차이는 0이고 사건은 각각 22개였다. I1의 RK4 1,500·3,000·6,000걸음에서 기준해와 시각이 같은 101개 기록의 오차는 각각 `2.6267e-12`, `2.3306e-13`, `7.8617e-14`였다. 인접 격자에서 관측한 차수는 3.4944와 1.5678이고 세 격자에서 사건 수는 22개였다.

루트 `Pkg.test()`와 MATLAB 교대 측정은 샌드박스 밖 검수 항목이다. Nuri CSV 실행은 루트 테스트 및 벤치마크와 겹쳤으며 행 수와 격자 확인에 사용했다.

## 명세와 다른 점

없음. 031 명세의 모드식과 허용 오차를 적용했다. 그 규칙으로 정의되지 않는 경계에서의 사건은 아래 질문에 적었다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 변경 전 작업 복사본의 Julia 패키지 로딩이 처음에 실패했다 | 패키지 경로만 복사해 상위 워크스페이스 설정이 빠졌다 | 루트 프로젝트와 매니페스트 원본을 비교용 복사본에 함께 복사했다 | 해결 |
| 벤치마크 비교용 PowerShell 파일 실행이 제한됐다 | 셸 실행 정책이 스크립트 파일 실행을 차단했다 | 같은 정규화와 문자 비교를 셸에서 직접 실행했다 | 우회 |
| 6,000걸음 RK4 기록과 기준해 기록의 간격이 달랐다 | 적분 격자는 6,000칸이고 기준 CSV는 100칸이다 | 시각이 같은 60걸음 간격의 101개 기록을 골랐다. 상대 오차 `7.8617e-14`는 명세의 시제품 결과 `7.9e-14`와 맞는다 | 해결 |
| 속도 격자의 BDF·NDF 10점에서 `BDF step size too small`이 발생했다 | rtol `3.162278e-15`인 BDF·NDF 8점과 rtol `1e-14`인 I3·I4 NDF 2점이 최소 걸음 크기에 닿았다 | 해당 행의 `scd`, `time_s`에 `NaN`을 기록해 지정 격자를 보존했다 | 받아들임 |
| 벽 경계에서 벽 쪽 속도로 시작하면 첫 충돌이 잡히지 않는다 | 초기 모드는 자유이고 기존 사건 탐색은 첫 탐침의 감시 함수가 양수이면 상승 교차를 만들지 않는다 | DOPRI5와 RK4에서 재현했다. 시작 시각의 사건 규칙 확인이 필요하다 | 결정 대기 |
| 반발 계수 0의 충돌 뒤 계속 벽 쪽으로 힘을 주면 벽을 통과한다 | 명세대로 속도 0인 자유 모드로 돌아가면 감시 함수가 음수 쪽을 거치지 않는다 | DOPRI5와 RK4에서 재현했다. 속도 0에서의 접촉 전환 규칙 확인이 필요하다 | 결정 대기 |

## 질문

1. 초기 위치가 위 경계이고 속도가 벽 쪽이면 초기 시각에 충돌을 처리해야 하는가? 질량 1 kg, `x0 = 0.1 m`, `v0 = 1 m/s`, 외력 0에서 DOPRI5와 RK4는 사건 0개와 `x(0.2 s) ≈ 0.3 m`를 반환했다.
2. 반발 계수가 0이고 충돌 뒤 힘이 계속 벽 쪽으로 작용하면 같은 시각에 접촉 모드로 전환해야 하는가? 질량 1 kg, `x0 = 0`, `v0 = 1 m/s`, 외력 1 N에서 두 풀이기는 반발 사건 1개와 `x(0.2 s) ≈ 0.105466 m`를 반환했다.
