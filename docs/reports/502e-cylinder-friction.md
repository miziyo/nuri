# 502e 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/cylinder_friction.jl`: `CylinderFrictionIL`, `CylinderFrictionTL`,
  `CylinderFrictionILPB` (공통 식 `cylinder_friction_force`, `add_cylinder_friction!`).
- 단위 시험 `packages/NuriNetwork/test/lib_fluid_systems/cylinder_friction.jl` 15개.
- 벤치마크 `benchmarks/lib_fluid_systems/cylinder_friction_fixtures.jl`, `bench_cylinder_friction.jl` (F1, F2, 18개).
- MATLAB `benchmarks/matlab/simscape_lib_fluid_systems_cylinder_friction.m` (PC 큐, 502·502b 모델에 마찰 블록을 더함).

## 테스트 결과

기준해와의 차이 (rtol 1e-6, 1e-8, 1e-10):
F1 (독립 식) DOPRI5 1.4e-6, 1.3e-8, 9.0e-11. BDF 5.2e-7, 1.3e-8, 2.8e-10. NDF 6.7e-7, 1.7e-8, 2.7e-10.
F2 (같은 회로 BDF 1e-12) DOPRI5 2.3e-6, 1.6e-8, 2.7e-10. BDF 5.3e-6, 1.1e-7, 2.1e-9. NDF 5.3e-6, 1.0e-7, 2.2e-9.
IL-PB 미끄럼 질량은 IL과 1e-9 안에서 같다. Simscape 기록은 PC 대기다.

## 명세와 다른 점

없음.

## 겪은 문제

없음.

## 질문

없음.
