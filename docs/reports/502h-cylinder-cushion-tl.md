# 502h 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/cylinder_cushion_tl.jl`: `CylinderCushionTL` (펼침), `CushionOrificeTL`
  (IL 꼴 열액체 오리피스, 플런저 틈·체크 밸브), 식과 편미분 `cushion_tl_orifice_flow`.
- 단위 시험 `packages/NuriNetwork/test/lib_fluid_systems/cylinder_cushion_tl.jl` 27개 (매개변수, IL 식 대조, 편미분, 쿠션 효과, 기준해).
- 벤치마크 `benchmarks/lib_fluid_systems/cylinder_cushion_tl_fixtures.jl`, `bench_cylinder_cushion_tl.jl` (K3, 9개).
- MATLAB `benchmarks/matlab/simscape_lib_fluid_systems_cylinder_cushion_tl.m` (PC 큐).

## 테스트 결과

같은 회로 기준해 (BDF rtol 1e-12)와의 차이 (rtol 1e-6, 1e-8, 1e-10):
DOPRI5 1.6e-5, 2.4e-7, 2.4e-9. BDF 2.0e-6, 5.0e-8, 1.0e-9. NDF 3.1e-6, 6.5e-8, 9.9e-10.
쿠션을 빼면 변위가 1.7e-3 m 달라진다. Simscape 기록은 PC 대기다.

## 명세와 다른 점

없음.

## 겪은 문제

없음.
