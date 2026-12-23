# 502f 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/ilpb_actuators.jl`: `ILPBActuator`, `SingleActingActuatorILPB`,
  `DoubleActingActuatorILPB`. `add_component!`가 Spacer 2개, 방 1~2개, Hard Stop 2개, (선택) Initial Length로 펼친다.
  안쪽 마디는 `name/piston`, `name/casing_end`다.
- 단위 시험 `packages/NuriNetwork/test/lib_fluid_systems/ilpb_actuators.jl` 15개 (매개변수, 펼친 부품, 기준해, 피스톤 쪽, 방향).
- 벤치마크 `benchmarks/lib_fluid_systems/ilpb_actuators_fixtures.jl`, `bench_ilpb_actuators.jl` (P1, P2, 18개).
- MATLAB `benchmarks/matlab/simscape_lib_fluid_systems_ilpb_actuators.m` (PC 큐).

## 테스트 결과

독립 기준해와의 차이 (rtol 1e-6, 1e-8, 1e-10):
P1 DOPRI5 2.0e-7, 1.5e-9, 1.7e-11. BDF 2.4e-5, 1.1e-6, 3.4e-8. NDF 7.4e-5, 1.2e-6, 3.6e-8.
P2 DOPRI5 1.4e-6, 1.3e-8, 1.1e-10. BDF 1.7e-4, 2.9e-6, 1.4e-8. NDF 3.0e-4, 2.4e-6, 6.7e-8.
BDF, NDF는 502 L1, L2처럼 행정 끝의 꺾인 힘 때문에 천천히 준다.

Simscape 기록 (R2026a, ode15s rtol 1e-10)과의 차이 (rtol 1e-10): P1 2.6e-7, P2 3.2e-7. 한계 2e-6.
Simscape의 502 L1, L2 기록에 막대 길이를 더한 값과 P1, P2 기록끼리도 2.6e-7, 9.2e-8 다르므로 Simscape 풀이 오차 수준이다.
두 모델 모두 신장 쪽 행정 끝에 닿는다 (L 최대 약 0.2001 m).

## 명세와 다른 점

없음.

## 겪은 문제

없음.
