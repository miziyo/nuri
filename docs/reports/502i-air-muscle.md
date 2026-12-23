# 502i 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/air_muscle.jl`: `AirMuscleActuatorG`, 부피 `air_muscle_geometry`, 힘 계수
  `air_muscle_force_factor`, 정지 장치 힘, 상태 범위 검사.
- 단위 시험 `packages/NuriNetwork/test/lib_fluid_systems/air_muscle.jl` (점검점, 정지 장치, 매개변수, 기준해).
- 벤치마크 `benchmarks/lib_fluid_systems/air_muscle_fixtures.jl`, `bench_air_muscle.jl` (U1, U2, 18개).
- MATLAB `benchmarks/matlab/simscape_lib_fluid_systems_air_muscle.m` (PC 큐).

## 테스트 결과

독립 기준해 (DOPRI5 rtol 1e-12)와의 차이 (rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| U1 | 6.1e-7, 5.8e-9, 5.5e-11 | 3.1e-6, 8.4e-8, 2.0e-9 | 3.4e-6, 8.3e-8, 2.0e-9 |
| U2 | 1.2e-5, 9.7e-8, 2.2e-9 | 1.3e-5, 2.7e-7, 5.9e-9 | 1.3e-5, 2.9e-7, 6.5e-9 |

U2는 긴 끝 정지 장치에 0.8 mm 들어간다. Simscape 기록은 PC 큐 대기.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| U2 DOPRI5 rtol 1e-6이 "singular network equations"로 멈춤 | 딱딱한 정지 장치에 큰 걸음으로 들어간 시험 단계에서 압력이 음수가 되어 기체 밀도가 0, Jacobian이 무한대 | 근육이 p ≤ 0, T ≤ 0, L ∉ (0, l*)인 시험 상태에서 `ConvergenceError`를 던져 적분기가 걸음을 거부하게 함 (공통 파일은 안 고침) | 해결 |
