# 504 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/il_accumulators.jl`: `GasChargedAccumulatorIL`,
  `SpringLoadedAccumulatorIL` (`AccumulatorIL{K}`), `TankIL` (입구 1–6개, 압력 3방식, 단면적 일정·표).
- `packages/NuriNetwork/test/lib_fluid_systems/il_accumulators.jl`: 단위 시험 32개.
- `benchmarks/lib_fluid_systems/il_accumulators_fixtures.jl`, `bench_il_accumulators.jl`: A1 (축압기 4), T1 (탱크 3).
- `benchmarks/matlab/simscape_lib_fluid_systems_il_accumulators.m`: Simscape 기록 (PC 큐).

## 테스트 결과

기준해 (NuriODE DOPRI5 rtol 1e-12)와의 상대 오차, rtol 1e-10: A1 BDF 2.1e-8, NDF 1.8e-8, DOPRI5 3.9e-7;
T1 BDF 2.4e-9, NDF 2.9e-9, DOPRI5 8.3e-9. A1 DOPRI5는 멈춤의 꺾인 점 때문에 rtol을 줄여도 천천히 준다.
Simscape 기록은 PC 실행 대기다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| T1 탱크 2, 3 기준해와 큰 차이 | 탱크 2, 3 회로가 물성 블록 회로와 떨어져 기본 물 (ν 1e-6)을 씀 | 회로마다 물성 블록 | 해결 |
| 스프링 시작 부피가 V_C에서 멈춤 | 이분법 위 끝이 V_C라 멈춤 안 압력에 못 미침 | 위 끝을 넓힘 | 해결 |

## 질문

없음.
