# 502d 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/rotating_actuators.jl`: `RotatingChannelIL`, `RotatingCylinderForceIL`,
  `RotatingSingleActingActuatorIL` (회전 관과 원심 힘을 입력 W 하나로 묶은 `RotatingChannelForceIL` + `SingleActingActuatorIL`).
- 단위 시험 `packages/NuriNetwork/test/lib_fluid_systems/rotating_actuators.jl` 15개.
- 벤치마크 `benchmarks/lib_fluid_systems/rotating_actuators_fixtures.jl`, `bench_rotating_actuators.jl` (W1, W2, 18개).
- MATLAB `benchmarks/matlab/simscape_lib_fluid_systems_rotating_actuators.m` (PC 큐).

## 테스트 결과

독립 기준해와의 차이 (W1, W2 같음; rtol 1e-6, 1e-8, 1e-10): DOPRI5 1.5e-5, 1.1e-7, 1.2e-10.
BDF 2.2e-6, 2.3e-8, 4.7e-10. NDF 2.1e-6, 3.9e-8, 4.8e-10. Simscape 기록은 PC 대기다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 작동기 안의 두 부품 (회전 관, 원심 힘)이 입력 W를 따로 받음 | 회로망 입력은 부품마다 따로 매긴다 | 두 부품을 `RotatingChannelForceIL` 하나로 묶음 | 해결 |
| 문서 힘 식이 압력 적분의 2배 | 문서 식 그대로인지 확인 필요 | 문서 식을 쓰고 Simscape로 확인 | 결정 대기 |

## 질문

없음.
