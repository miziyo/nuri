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
BDF, NDF는 502 L1, L2처럼 행정 끝의 꺾인 힘 때문에 천천히 준다. Simscape 기록은 PC 대기다.

## 명세와 다른 점

없음.

## 겪은 문제

없음.
