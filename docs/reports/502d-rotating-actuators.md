# 502d 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/rotating_actuators.jl`: `RotatingChannelIL`, `RotatingCylinderForceIL`,
  `RotatingSingleActingActuatorIL` (회전 관과 원심 힘을 입력 W 하나로 묶은 `RotatingChannelForceIL` + `SingleActingActuatorIL`).
- 단위 시험 `packages/NuriNetwork/test/lib_fluid_systems/rotating_actuators.jl` 15개.
- 벤치마크 `benchmarks/lib_fluid_systems/rotating_actuators_fixtures.jl`, `bench_rotating_actuators.jl` (W1, W2, 18개).
- MATLAB `benchmarks/matlab/simscape_lib_fluid_systems_rotating_actuators.m` (PC 큐).

## 테스트 결과

독립 기준해와의 차이 (W1, W2 같음; rtol 1e-6, 1e-8, 1e-10): DOPRI5 1.5e-5, 1.1e-7, 1.2e-10.
BDF 2.2e-6, 2.3e-8, 4.7e-10. NDF 2.1e-6, 3.9e-8, 4.8e-10 (W2). W1은 BDF rtol 1e-10에서 9.0e-10이다.

Simscape 기록 (R2026a, ode15s rtol 1e-10)과의 차이 (rtol 1e-10): W1 1.4e-9, W2 1.1e-9. 한계 6e-9.

Simscape에서 확인한 것 (PC, 원본은 커밋하지 않음):
- 회전 관은 압력원 P = ρ_A W² r_B²/2 (A 쪽)와 Local Restriction (IL) (고정 면적, 포트 면적 ∞, 압력 회복 없음)의 직렬이다.
  처음 추정 (저항이 p_A와 p_B − P 사이)은 평균 밀도가 달라 W2에서 1.4e-5 차이가 났다. 저항을 p_A + P와 p_B 사이로 고쳤다.
- 원심 힘은 문서 식 그대로 (압력 적분의 2배)이고 방 압력과 같은 방향이다. ρ는 X 포트 압력의 밀도다.
  블록은 r_i ≤ r_p < √((r_i² + r_o²)/2)를 검사한다 (Nuri도 같게 고침).
- 피스톤 면적은 π (r_o² − r_i²)다.
- 포트: 회전 작동기 LConn [W C A], RConn [p R], 회전 관 LConn [W B], RConn [A], 원심 힘 LConn [W C X], RConn [R].
- 회전 작동기의 방은 블록 안에 있어 밖에서 이을 수 없다. 그래서 W1은 누설을 축 a에 두고 p_c를 simlog에서 읽는다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 작동기 안의 두 부품 (회전 관, 원심 힘)이 입력 W를 따로 받음 | 회로망 입력은 부품마다 따로 매긴다 | 두 부품을 `RotatingChannelForceIL` 하나로 묶음 | 해결 |
| 문서 힘 식이 압력 적분의 2배 | 문서 식 그대로인지 확인 필요 | Simscape 원본이 문서 식과 같음 | 해결 |
| W2 Simscape 차이 1.4e-5 | 회전 관 저항 위치 추정이 틀림 | 저항을 p_A + P와 p_B 사이로 | 해결 |
| W1 Simscape 차이 8.6e-2 | Simscape 작동기의 방에 누설을 이을 수 없음 | W1 누설을 축 쪽에 둠 | 해결 |

## 질문

없음.
