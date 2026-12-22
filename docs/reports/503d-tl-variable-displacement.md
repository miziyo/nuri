# 503d 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/tl_displacement_machines.jl`: `VariableDisplacementPumpTL`,
  `VariableDisplacementMotorTL`. 503c와 같은 열액체 식에 `variable_displacement_flows` (누설 배율 인자 추가)를 쓴다.
- `packages/NuriNetwork/test/lib_fluid_systems/tl_variable_machines.jl`: 단위 시험.
- `benchmarks/lib_fluid_systems/tl_variable_machines_fixtures.jl`, `bench_tl_variable_machines.jl`: W1 (펌프 5), W2 (모터 5).
- `benchmarks/matlab/simscape_lib_fluid_systems_tl_variable_machines.m`: Simscape 기록 (PC 대기).

## 테스트 결과

기준해와의 상대 오차: W1 5.0e-15 (모든 풀이기), W2 BDF rtol 1e-10에서 4.2e-10, DOPRI5 3.6e-9.
Simscape 비교: 기록 대기.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 야코비안 시험 1건 실패 (손실 표, ∂τ/∂ω_C) | ω_C = 0이면 차분 폭 1e-7이 작아 토크의 반올림 잡음이 덮음 | 시험점 ω_C = 5 | 해결 |

## 질문

없음.
