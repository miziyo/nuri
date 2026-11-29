# 026 보고서

## 구현한 것

| 파일 | 내용 |
|---|---|
| `packages/NuriSystem/src/signal_sources.jl` | Ramp, SineWave와 시간 경계 감시를 구현했다. |
| `packages/NuriSystem/src/signal_functions.jl` | Bias, Divide, MathFunction의 11가지 연산, SignalSpecification, Terminator를 구현했다. |
| `packages/NuriSystem/src/signal_linear.jl` | LimitedIntegrator의 네 고정 방향 감시 함수, TransferFunction의 지연과 앞섬-지연, StateSpace의 단일 입출력을 구현했다. StateSpace는 NuriCore의 LU를 재사용해 생성 시 한 번 E⁻¹A와 E⁻¹B를 구한다. |
| `packages/NuriSystem/src/signal_nonlinear.jl` | Sign, Max, Min, Saturation, DeadZone, ThresholdSwitch와 네 가지 반올림을 구현했다. 사건 뒤 입력이 현재 모드의 닫힌 구간에 있으면 모드를 유지한다. |
| `packages/NuriSystem/src/signal_blocks.jl`, `event_signal_blocks.jl` | Step과 Abs에 기본값이 `false`인 `zero_crossing`을 추가했다. |
| `packages/NuriSystem/src/NuriSystem.jl`, `case_solver.jl`, `event_case.jl`, `signal_case.jl` | 블록을 공개 API에 연결하고 TOML 종류와 매개변수를 등록했다. |
| `packages/NuriNetwork/src/network_block.jl` | 희소 회로망의 직통 여부를 출력의 입력 의존으로 결정한다. 조밀 경로에는 기존 직통 규칙을 적용한다. |
| `examples/system/ps_pi_control.toml`, `benchmarks/bench_system_speed.jl` | 조밀 경로를 쓰는 P4 PI 제어 예제를 추가하고 구조 검사의 난수열을 예제에 따로 배정했다. |
| `benchmarks/signal_fixtures.jl`, `benchmarks/bench_physical_signals.jl` | P1~P4 모델, 출력 순서, 기준 CSV 및 상대 오차 계산을 공유하고 B1~B3를 검사한다. 네 모델의 블록 이름과 추가 순서, 출력 순서를 시제품과 대조했다. |
| `packages/NuriSystem/test/physical_signals.jl`, `runtests.jl` | 단위 테스트 1~6을 추가했다. 새 케이스 종류와 P4 예제의 CLI/API 결과 일치를 검증한다. |
| `benchmarks/compare/signal_work_precision.jl`, `alternating_timing.jl` | P2~P4의 Nuri 정확도와 시간을 재고 적분 통계를 CSV로 기록한다. MATLAB 교대 측정에 `signal` 항목과 세 풀이기 쌍을 등록했다. |

## 테스트 결과

Julia 1.13.3에서 `AGENTS.md`에 지정된 `JULIA_DEPOT_PATH`와 `JULIA_LOAD_PATH`를 사용했다.

```powershell
& $julia --startup-file=no test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
& $julia --startup-file=no benchmarks\compare\signal_work_precision.jl "$env:TEMP\nuri-026-baseline\signal_work_precision.csv"
```

- 전체 테스트 9,212개 통과. 패키지 검증 7,393개에 물리 신호 단위 검증 349개가 포함된다. 새 예제의 조밀·희소 회로망 경로 비교와 희소·밀집 BDF 끝값 비교가 통과했다.
- 전체 벤치마크 1,332개 통과. 물리 신호의 B1 36개, B2 12개, B3 4개가 모두 통과했다. P4 예제 구조의 저장 원소는 4개, 누락은 0개였다.
- 실행 시간과 테스트 요약을 제외한 기존 벤치마크 출력 898줄이 순서와 문자 단위까지 일치했다. 기존 CLI 예제 24개의 출력은 바이트 단위로 일치했다.
- 기존 정상 열전도 벤치마크의 관측 차수는 2.0, 2.0이었다. 기존 고정 간격 사건 B1에서 가장 작은 두 걸음으로 관측한 차수는 Euler 1.0000, Heun 1.9995, RK4 3.9966이었다.
- Nuri 속도 스크립트는 한 번 실행했고, 헤더를 제외한 207행과 문제·풀이기 조합별 23행을 확인했다. 유효 측정은 193행이었고, 실패한 14행에는 `scd`와 `time_s`가 모두 `NaN`으로 기록되었다.

`rtol = 1e-10`에서 세 풀이기 중 최대 상대 오차와 DOPRI5 사건 수는 다음과 같다.

| 모델 | 기준해 상대 오차 | Simscape 상대 차이 | DOPRI5 사건 수 |
|---|---:|---:|---:|
| P1 | 9.24e-16 | 1.84e-16 | 2 |
| P2 | 1.65e-9 | 1.23e-9 | 7 |
| P3 | 1.82e-9 | 3.05e-9 | 82 |
| P4 | 2.09e-9 | 2.35e-9 | 2 |

P2 포화 적분기의 사건 6개는 기준 시각과 최대 4.13e-11 s 차이가 났다. P4 사건은 `setpoint`와 `sat` 순이었고 포화 해제 시각의 차이는 2.41e-12 s였다.

루트 `Pkg.test()` 및 MATLAB 교대 측정은 검수 단계에 남아 있다. 샌드박스 검증 로그와 Nuri 측정 CSV는 `$env:TEMP\nuri-026-baseline`에 있다.

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 희소 회로망에서 출력 의존 구조를 얻지 못한 경우 직통 판정이 재귀 호출될 수 있었다. | 기본 출력 의존 계산이 직통 여부를 다시 호출한다. | 희소 경로에서 의존 구조가 없으면 모든 입력과 상태를 포함하는 보수적인 구조를 직접 반환한다. | 해결 |
| 입력이 없는 Step, Ramp, SineWave의 TOML 단위 테스트에서 케이스 작성이 실패했다. | 빈 입력 튜플의 배열 내포에서 `Vector{Union{}}`가 만들어져 시험 블록을 추가할 수 없었다. | 테스트 도우미에서 블록과 연결 배열의 원소 타입을 명시했다. 수정 후 단위 테스트 349개가 통과했다. | 해결 |
| 속도 측정의 BDF·NDF 14점에서 `BDF step size too small` 오류가 났다. | 매우 작은 허용 오차에서 풀이기가 스텝 크기 한계에 도달했다. | 명세대로 해당 점의 정확도와 시간을 `NaN`으로 기록하고 다음 점을 측정했다. | 받아들임 |

## 질문

없음
