# 503g 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/pressure_compensated_pump.jl`: `PressureCompensatedPumpIL`.
- 단위 시험 `packages/NuriNetwork/test/lib_fluid_systems/pressure_compensated_pump.jl` (탐침 기록 8개 재현, 매개변수, 기준해).
- 벤치마크 `benchmarks/lib_fluid_systems/pressure_compensated_pump_fixtures.jl`, `bench_pressure_compensated_pump.jl` (P1–P3).
- MATLAB 동적 기록 `simscape_lib_fluid_systems_pressure_compensated_pump.m` (PC 큐).

## 테스트 결과

탐침 재현: 용량 5.7e-12, ṁ 7.2e-12, 토크 2.8e-8 (아주 작은 토크 행; 나머지는 1e-11 수준).
기준해와의 차이 (rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| P1 | 1.5e-5, 1.4e-7, 1.1e-9 | 3.8e-6, 3.0e-8, 4.2e-10 | 5.9e-6, 1.3e-7, 4.3e-10 |
| P2 | 7.1e-6, 6.6e-8, 4.4e-10 | 1.7e-6, 1.7e-8, 3.2e-10 | 4.2e-6, 4.8e-8, 5.2e-10 |
| P3 | 1.3e-5, 1.4e-7, 1.1e-9 | 6.4e-6, 3.1e-8, 3.9e-10 | 2.3e-5, 3.6e-8, 1.2e-9 |

Simscape 기록과의 차이 (rtol 1e-10, DOPRI5 / BDF / NDF): P1 1.1e-9 / 4.4e-10 / 4.2e-10, P2 4.2e-10 / 2.1e-10 / 5.0e-10,
P3 1.0e-9 / 3.7e-10 / 1.2e-9. 세 모델 모두 용량이 줄어드는 제어 구간을 지난다 (101점 중 40~44점).

## 명세와 다른 점

용량 동특성 (displacement_dynamics)과 입력 효율·입력 손실 방식은 아직 없다 ("일단 만들고 최적화" 방침). 탐침 기록
(dynamics, dynamics_start)은 저장소에 있다.

## 겪은 문제

없음.
