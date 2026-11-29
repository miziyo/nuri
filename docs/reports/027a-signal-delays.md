# 027a 보고서

## 구현한 것

- `packages/NuriODE/src/`의 `ode_problem.jl`, `dormand_prince.jl`, `dormand_prince_start.jl`, `bdf.jl`, `bdf_start.jl`, `NuriODE.jl`에 세 가변 간격 방법의 `maximum_step_s`와 `with_maximum_step`을 추가했다.
- `packages/NuriSystem/src/`의 `signal_history.jl`, `signal_delays.jl`, `signal_estimators.jl`에 걸음별 과거 값 보간과 물리 신호 블록 6개를 구현했다. `simulate.jl`, `simulate_events.jl`, `case_solver.jl`, `NuriSystem.jl`에 기록 경로, 걸음 상한, 지원 경로 검사와 CLI 등록을 연결했다.
- `packages/NuriODE/test/maximum_step.jl`, `packages/NuriSystem/test/signal_delays.jl`에 단위 검사를 추가하고 각 패키지의 `test/runtests.jl`에 연결했다.
- `examples/system/ps_delay_feedback.toml`에 D2 예제를 작성했다. `benchmarks/delay_fixtures.jl`에 시제품의 이름과 블록 추가 순서를 유지한 D1~D3 모델 및 CSV 비교 함수를 작성했다. `benchmarks/bench_signal_delays.jl`은 기존 벤치마크 실행기가 자동으로 찾으며, `benchmarks/bench_system_speed.jl`에는 별도 난수열을 쓰는 예제 목록에 D2를 추가했다.
- `benchmarks/compare/delay_work_precision.jl`에 Nuri 측 정확도·시간 측정을 구현하고 `benchmarks/compare/alternating_timing.jl`에 `delay` 비교 설정을 추가했다.

## 테스트 결과

AGENTS.md의 샌드박스 환경 변수와 Julia 1.13.3 실행 파일을 사용했다.

```powershell
& $julia --startup-file=no test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
& $julia --startup-file=no bin\nuri.jl run examples\system\ps_delay_feedback.toml
& $julia --startup-file=no benchmarks\compare\delay_work_precision.jl "$env:TEMP\nuri-027a-delay-work-precision.csv"
```

- 루트 검사 9,434개가 모두 통과했다. 패키지 판정 7,533개에 추가된 지연·추정기 판정 115개와 최대 걸음 판정 24개가 포함된다.
- 전체 벤치마크 1,372개가 통과했다. B1~B3의 39개 판정을 명세의 한계 그대로 통과했다. 기존 벤치마크 출력의 관측 차수는 `[2.0, 2.0]`이며 MMS 공간 수렴 차수는 `[2.0013354950084463, 2.000333760419587, 2.0000834331017723]`이다.
- 기존 예제 25개의 CLI 출력은 전후 SHA-256이 같다. 기존 벤치마크 935줄은 실행 시간 값과 테스트 요약을 제외하고 문자 단위로 일치했다. 새 구조 줄의 저장 원소와 누락은 모두 0이다. 새 D2 예제는 5개 블록, 종료 시각 2.0 s, 사건 1개를 출력했다.
- 시간 측정 스크립트를 한 번 실행했다. CSV 헤더와 모델·방법 9개 조합당 27행, 총 243개 데이터 행을 확인했다. 두 행에 `NaN`이 기록됐으며 나머지 행도 생성됐다.
- 루트 검증은 샌드박스의 `test/runtests.jl`로 수행했다. `Pkg.test()`와 MATLAB 교대 측정은 실행하지 않았다. B2는 저장된 Simscape CSV를 사용했다.

아래 기준해 오차와 Simscape 차이는 `rtol=1e-10`에서 세 방법 중 최댓값이다.

| 모델 | 기준해 상대 오차 | Simscape 상대 차이 | DOPRI5 사건 수 |
|---|---:|---:|---:|
| D1 | 4.789e-9 | 6.211e-4 | 6 |
| D2 | 2.206e-9 | 9.125e-5 | 1 |
| D3 | 1.514e-8 | 3.493e-3 | 9 |

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 종료 시각이 걸음 상한보다 1 ulp 뒤일 때 세 방법이 모두 실패했다. | 상한만큼 전진한 뒤 남은 한 걸음이 최소 간격보다 작았다. 첫 루트 실행은 이 수정 전의 모듈을 적재한 상태에서 새 회귀 검사를 읽어 같은 오류를 냈다. | 상한을 넘어야 종료 시각에 닿는 경우 남은 간격을 나누었다. 세 방법의 회귀 검사와 최종 루트 실행으로 확인했다. | 해결 |
| NDF의 D1과 D3에서 `rtol=1e-14`인 시간 측정 두 점이 실패했다. | 각각 0.7692307692419382 s와 0.3123000001289889 s에서 BDF 계열의 최소 걸음 한계에 도달했다. | 명세대로 두 점의 `scd`와 `time_s`를 `NaN`으로 기록하고 243행을 모두 썼다. | 받아들임 |
| 첫 CLI 일괄 비교 호출이 구문 오류로 멈췄다. | PowerShell 작은따옴표가 Julia에 스크립트 변수의 이름을 그대로 전달했다. | 임시 Julia 파일을 만들어 같은 CLI 진입 함수로 모든 예제를 실행했다. | 해결 |
| CLI 비교 도중 한 번은 해시를 읽을 수 없었다. | 실행 중인 PowerShell 리디렉션이 출력 파일을 열고 있었다. | 출력이 닫힌 뒤 SHA-256을 비교했다. | 해결 |
| 별도 PowerShell 출력 비교 스크립트 실행이 차단됐다. | 시스템 실행 정책이 임시 `.ps1` 파일 호출을 막았다. | 같은 비교를 현재 PowerShell 명령으로 실행했고 새 구조 줄을 정확히 식별해 기존 935줄을 대조했다. | 해결 |

## 질문

없음
