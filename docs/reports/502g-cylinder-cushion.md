# 502g 보고서 (IL, IL-PB)

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/cylinder_cushion.jl`: `CylinderCushionIL`, `CylinderCushionILPB` (같은 식, 플런저 위치 = 블록 길이), 매끈한 열림 비 `cushion_smoothed_opening`,
  저항 하나의 유량과 면적 기울기 `cushion_orifice_flow`, 합 `cylinder_cushion_flow`.
- 단위 시험 `packages/NuriNetwork/test/lib_fluid_systems/cylinder_cushion.jl` 64개 (매개변수, 열림 비 연속성, 유량 기울기 수치 미분 대조, 방향, 기준해).
- 벤치마크 `benchmarks/lib_fluid_systems/cylinder_cushion_fixtures.jl`, `bench_cylinder_cushion.jl` (K1, 9개).
- MATLAB `benchmarks/matlab/simscape_lib_fluid_systems_cylinder_cushion.m` (PC 큐).

## 테스트 결과

독립 기준해와의 차이 (rtol 1e-6, 1e-8, 1e-10):
K1 DOPRI5 4.7e-7, 4.1e-9, 5.0e-11. BDF 2.6e-5, 2.5e-7, 1.3e-9. NDF 2.7e-6, 6.9e-7, 2.6e-9.
K2 DOPRI5 7.9e-7, 4.9e-9, 9.7e-11. BDF 5.8e-6, 3.4e-7, 1.8e-9. NDF 9.2e-6, 4.5e-7, 2.6e-9.
K2 (IL-PB)는 Simscape 모델을 따로 만들지 않았다. PC가 블록에 압력과 길이를 강제로 준 기록에서 틈 면적이 IL 식과 1.2e-13 안에서 같았다.
Simscape 기록 (R2026a, ode15s rtol 1e-10)과의 차이 (rtol 1e-10): DOPRI5 9.3e-9, BDF 8.1e-9, NDF 6.8e-9. 한계 4e-8.
PC가 쿠션에 압력과 변위를 강제로 준 기록으로 세 저항을 따로 확인했다: 플런저 틈 면적 4.5e-13, 체크 밸브 면적 3.1e-11,
유량 (Δp_c 식 포함) 1e-12 안에서 같다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| BDF rtol 1e-6에서 t = 0.153 s 회로망 Newton 실패 | 유량이 정해진 공급 마디에서 √Δp 꼴 유량 때문에 Δp 부호가 번갈아 뒤집힘 | `limit_newton_step!`로 부호를 바꾸는 걸음을 Δp/4로 줄임 (TL 이음과 같은 방법) | 해결 |
