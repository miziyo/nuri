# 027b 보고서

## 구현한 것

| 파일 | 변경 |
|---|---|
| `packages/NuriSystem/src/signal_discrete.jl`, `signal_sequence.jl` | Counter, RandomNumber, UniformRandomNumber, RepeatingSequence, AsynchronousSampleHold를 구현했다. 주기 표본은 닫힌 구간에서 현재 모드를 유지하며, mcg16807 난수의 표본은 실행별로 저장한다. |
| `packages/NuriSystem/src/signal_edges.jl`, `signal_linear.jl` | LimitedIntegrator와 TransferFunction에 재설정과 외부 처음값을 추가했다. 상승과 하강은 동작 및 상태 갱신 감시 함수를 둔다. 앞섬-지연은 처음 출력값을 맞추도록 시작 입력으로 상태를 정한다. |
| `packages/NuriSystem/src/block_events.jl`, `simulate.jl`, `simulate_events.jl`, `simulate_fixed_events.jl`, `NuriSystem.jl` | 입력 초기화와 사건 뒤 가장자리 검사 훅을 공개하고 시뮬레이션 경로에 연결했다. 사건 뒤 검사는 `checks_edges` 블록이 있을 때 실행하며, 동작한 감시 함수 번호와 동작 전 출력을 기록한다. |
| `packages/NuriSystem/src/case_solver.jl`, `signal_case.jl` | 새 TOML 블록 종류와 재설정·처음값 선택 키를 연결했다. `u0`가 생략되면 TransferFunction에 `nothing`을 전달한다. |
| `packages/NuriSystem/test/signal_discrete.jl`, `runtests.jl` | 명세의 단위 테스트 1~8을 추가했다. |
| `benchmarks/discrete_fixtures.jl`, `bench_signal_discrete.jl` | E1·E2의 블록 이름과 추가 순서를 시제품에 맞추고, 기준해·Simscape CSV 비교와 B1~B3 검사를 추가했다. `benchmarks/run.jl`의 기존 자동 탐색으로 실행된다. |
| `benchmarks/compare/discrete_work_precision.jl`, `alternating_timing.jl` | Nuri 정확도·시간 측정 및 MATLAB 교대 측정용 `discrete` 항목을 추가했다. |

## 테스트 결과

AGENTS.md의 Julia 1.13.3 실행 파일, `JULIA_DEPOT_PATH`, `JULIA_LOAD_PATH` 설정을 사용했다.

```powershell
& $julia --startup-file=no test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
& $julia --startup-file=no benchmarks\compare\discrete_work_precision.jl "$env:TEMP\nuri-027b-discrete-work-precision.csv"
```

- 전체 테스트 9,647개 통과. 패키지 검증 7,682개와 CLI 실행, 벤치마크 실행 및 수렴 차수 출력, 공개 문서 검사 등이 포함된다.
- 전체 벤치마크 1,398개 통과. 새 단위 테스트 149개와 B1~B3 검사 26개가 통과했다. 기존 1차 지연 RK4의 관측 차수는 4.06022, 4.03008, 4.01503이다. E1·E2는 허용 오차를 바꿔 검증했다.
- 기존 예제 TOML 26개의 CLI 출력이 바이트 단위로 같았다. 기존 벤치마크 962줄이 문자 단위로 같았고, 1줄은 실시간 측정 필드인 `build_s` 값만 달랐다.
- 속도 측정 스크립트를 한 번 실행했다. CSV의 데이터 138행과 헤더 1행, 모델·방법 6개 조합별 23행을 확인했다. rtol 1e-14 이하의 9개 BDF·NDF 지점은 풀이기 걸음 크기 하한에 도달해 scd와 시간을 NaN으로 기록했다. 129행은 정상 측정됐다.
- 환경의 실행 규칙에 따라 `Pkg.test()`는 미실행이다. MATLAB을 쓸 수 없어 `alternating_timing.jl`의 교대 측정도 미실행이다.

B1의 기준해 상대 오차와 B2의 Simscape 상대 차이다. B3의 DOPRI5 사건 수는 rtol 1e-10에서 E1 88개, E2 35개다.

| 모델 | 방법 | B1 (rtol 1e-6 / 1e-8 / 1e-10) | B2 (rtol 1e-10) |
|---|---|---|---|
| E1 | DOPRI5 | 6.700e-8 / 1.661e-9 / 3.949e-11 | 8.839e-10 |
| E1 | BDF | 3.341e-6 / 8.957e-8 / 8.129e-10 | 1.043e-9 |
| E1 | NDF | 5.381e-6 / 7.627e-8 / 1.590e-9 | 1.597e-9 |
| E2 | DOPRI5 | 6.767e-7 / 1.755e-8 / 2.365e-10 | 2.189e-9 |
| E2 | BDF | 6.996e-6 / 9.061e-8 / 1.456e-9 | 9.724e-10 |
| E2 | NDF | 3.668e-6 / 9.078e-8 / 9.620e-10 | 1.436e-9 |

## 명세와 다른 점

합격 기준 2의 문자 단위 비교에서 `SPARSE_NETWORK B4`의 벽시계 측정 필드 `build_s`는 기준 실행에서 0.249556 s, 최종 실행에서 0.279344 s로 측정됐다. B4의 나머지 문자는 일치했다. 기존 기준값과 허용 오차는 그대로 사용했다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 표본 시각과 기록 시각이 같을 때 직전 표본이 기록됐다 | 가변 간격의 사건 근이 몇 ulp 뒤에 잡힐 수 있고, 고정 간격은 격자의 종료 사건을 적용하기 전에 기록한다 | 새 원천의 기록에서만 시각에 해당하는 표본 번호를 적용하고 적분 모드를 복원했다. 두 적분 경로를 Counter 테스트로 검증했다 | 해결 |
| 첫 전체 테스트가 앞섬-지연의 Switch 입력 사례 두 건에서 실패했다 | 먼저 로드된 초기화 구현은 Switch의 초기 모드를 갱신하기 전에 입력을 읽어 y(0) = 2.3을 냈다 | 초기화 훅이 필요한 모델에서만 초기 상태 순회 전에 사건 모드를 갱신한다. Switch가 입력인 경우를 가변 및 고정 간격에서 검증했다 | 해결 |
| 기존 CLI 기준 수집이 `rectifier.toml`에서 중단됐다 | 같은 작업 트리에서 여러 Julia 프로세스로 기준을 수집하는 동안 패키지 `include` 구성이 바뀌었다 | 기준 HEAD의 파일을 임시 디렉터리에 추출해 예제 26개를 다시 실행했다 | 해결 |
| 속도 측정 중 BDF·NDF 9점에서 적분이 중단됐다 | 가장 작은 허용 오차에서 풀이기가 걸음 크기 하한에 닿았다 | 명세의 실패 처리대로 NaN을 기록하고 나머지 지점을 계속 측정했다 | 받아들임 |
| 기존 B4 벤치마크 줄의 실측값이 달랐다 | 회로망 구성 시간은 실행 환경과 계측 시점에 따라 변한다 | 다른 기존 줄과 B4의 나머지 필드를 문자 단위로 비교했다 | 받아들임 |

## 질문

없음
