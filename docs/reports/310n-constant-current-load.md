# 310n 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/constant_current_load.jl`: `ConstantCurrentLoadThreePhase`,
  `constant_current_load_conductance`.
- `case_registry_310n.jl`: 케이스 파일 type `constant_current_load_three_phase`.
- `benchmarks/lib_electrical/constant_current_load_fixtures.jl`, `bench_constant_current_load.jl`: C1~C3.
- `packages/NuriNetwork/test/lib_electrical/constant_current_load.jl`.

## 테스트 결과

단위 시험 16개 통과. 기준해 상대 오차: C1 2.3e-15, C2 6.2e-16, C3 3.5e-14.

## 명세와 다른 점

- 떠 있는 중성점 기준 전류와 행동 고장 제외는 가정이다 (docs/tasks/310n-constant-current-load.md).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| C3 고장 뒤 오차 0.94 | 고장 시각 30.5 ms가 기록 점과 겹쳐 사건 앞 값이 기록됨 | 고장 시각을 30.55 ms로 옮김 | 우회 |
| 야코비안 차분 시험이 0을 줌 | 시험 클로저 안 변수 이름이 바깥 변수와 같아 같은 배열을 덮어씀 | 안쪽 변수 이름을 바꿈 | 해결 |

## 질문

없음
