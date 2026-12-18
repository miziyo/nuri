# 310l 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/faults.jl`: `FaultTrigger`, `fault_trigger_mode`, `Fault`,
  `FaultThreePhase`, `fault_three_phase_conductances`.
- `case_registry_310l.jl`: 케이스 파일 type `fault`, `fault_three_phase`.
- `benchmarks/lib_electrical/faults_fixtures.jl`, `bench_faults.jl`: F1~F3.
- `packages/NuriNetwork/test/lib_electrical/faults.jl`.

## 테스트 결과

단위 시험 26개 통과. 기준해 상대 오차: DOPRI5 1.6e-11~3.3e-11, BDF 1.2e-9~1.6e-9.

## 명세와 다른 점

- 행동 조건과 보고 선택지는 없다. 3상 기준점 포트 g와 고장 전 접지 가지 열림은 가정이다 (docs/tasks/310l-faults.md).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| F1 X 출력이 20 ms 기록 점에서 기준해와 다름 | 고장 시각이 기록 점과 겹쳐 사건 앞·뒤 중 어느 값을 기록하는지 다름 | 고장 시각을 20.05 ms로 옮김 | 우회 |

## 질문

없음
