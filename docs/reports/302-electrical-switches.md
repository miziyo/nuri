# 302 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/switches.jl`: `GangedSwitch`와 생성 함수 6개, `SPMTSwitch`, `Fuse`.
- `packages/NuriNetwork/src/lib_electrical/relays.jl`: `Relay` (`SPSTRelay`, `SPDTRelay`), `SpiceControlledSwitch`
  (`VoltageControlledSwitch`, `CurrentControlledSwitch`), `SpiceResistor`.
- `packages/NuriNetwork/src/lib_electrical/case_registry_302.jl`: 케이스 파일 type 14개 등록.
- `benchmarks/lib_electrical/switches_fixtures.jl`, `bench_switches.jl`: 시험 모델 X1~X4.
- `packages/NuriNetwork/test/lib_electrical/switches.jl`.

## 테스트 결과

`julia --project=. test/run_changed.jl`. 기준해 상대 오차 (rtol 1e-10): X1 1.8e-16, X2 0 (사건 1개),
X3 1.7e-12 (DOPRI5), 7.6e-11 (BDF) (사건 23개), X4 1.5e-21 (사건 16개).

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 퓨즈 시험이 BoundsError로 멈췄다 | `initial_states(::Fuse)`를 정의하지 않아 회로망의 상태 수가 0이었다 | `initial_states(::Fuse) = [0.0]` | 해결 |
| 기록 시각이 스위치 전환 시각과 겹치면 기준해와 모드가 다를 수 있다 | 문턱에서 u > threshold의 판정이 한쪽으로 정해진다 | X1은 101구간으로 기록해 전환 시각을 피한다 | 우회 |
| 차단기의 전류 0 지남 열기, 아크 모델이 없다 | 문서만으로 선택지와 기본값을 확정할 수 없다 | 즉시 열림만 구현, 아크 차단기는 뒤로 미룸 | 결정 대기 |

## 질문

없음
