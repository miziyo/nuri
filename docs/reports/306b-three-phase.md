# 306b 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/three_phase.jl`: 3상 원천 3종 (`ThreePhaseVoltageSource`, `ThreePhaseCurrentSource`,
  `ControlledThreePhaseSource`), `RLCBranch`, `RLCThreePhase`, `ThreePhaseLoad`, 연결 블록 8종.
- `packages/NuriNetwork/src/lib_electrical/case_registry_306b.jl`: 케이스 파일 type 13개.
- `benchmarks/lib_electrical/three_phase_fixtures.jl`, `bench_three_phase.jl`: 시험 모델 T1~T6.
- `packages/NuriNetwork/test/lib_electrical/three_phase.jl`.

## 테스트 결과

단위 시험 27개 통과. 기준해 상대 오차 (DOPRI5 / BDF): T1 1.6e-11 / 9.1e-10, T2 2.5e-11 / 8.9e-10, T3 1.6e-11 / 8.7e-10,
T4 3.5e-11 / 5.3e-11, T5 2.5e-16 / 2.5e-16, T6 4.4e-16 / 4.4e-16. 벤치마크 실행 약 1분.

## 명세와 다른 점

- 고장 선택지, 정격 전력 모드의 정상 상태 시작, 직렬 구조의 정격 전력 매개변수화가 없다 (docs/tasks/306b).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| `RLCBranch` 바깥 생성자가 기본 생성자를 덮어써 사전 컴파일 오류 | 인수 수와 타입이 기본 생성자와 같음 | 검사하는 생성자를 struct 안 (`new`)으로 옮김 | 해결 |
| T5가 "singular" | 시험 모델의 전압계가 이어지지 않은 절점 (a, b, c)에 붙음 | a2, b2, c2에 붙임 | 해결 |

## 질문

없음
