# 504b 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/tl_accumulators.jl`: `GasChargedAccumulatorTL` (상태 V_L, T),
  `TankTL` (상태 M, T, 입구 1–6, 열 포트, 출력 V·L·T).
- `packages/NuriNetwork/test/lib_fluid_systems/tl_accumulators.jl`: 단위 시험 25개.
- `benchmarks/lib_fluid_systems/tl_accumulators_fixtures.jl`, `bench_tl_accumulators.jl`: C1.
- `benchmarks/matlab/simscape_lib_fluid_systems_tl_accumulators.m`: Simscape 기록 (PC 큐).

## 테스트 결과

기준해와의 상대 오차, rtol 1e-10: BDF 9.4e-10, NDF 3.1e-9, DOPRI5 1.7e-7 (위 멈춤 뒤 축압기 압력).
Simscape 기록은 PC 실행 대기다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 야코비안 시험 1건 (∂p/∂ṁ) | 멈춤 안 시험점 압력 2.7e9 Pa라 차분 반올림 잡음 | V_dead를 키운 시험점 | 해결 |
| 탱크 기준해 8e-5 차이 | 기준해 V 상태의 V α Ṫ 항과 블록 질량 상태의 ρ(T) 표 기울기 차이 | 기준해도 질량 상태 | 해결 |

## 질문

없음.
