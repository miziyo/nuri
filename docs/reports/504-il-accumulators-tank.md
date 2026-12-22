# 504 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/il_accumulators.jl`: `GasChargedAccumulatorIL`,
  `SpringLoadedAccumulatorIL` (`AccumulatorIL{K}`), `TankIL` (입구 1–6개, 압력 3방식, 단면적 일정·표).
- `packages/NuriNetwork/test/lib_fluid_systems/il_accumulators.jl`: 단위 시험 32개.
- `benchmarks/lib_fluid_systems/il_accumulators_fixtures.jl`, `bench_il_accumulators.jl`: A1 (축압기 4), T1 (탱크 3).
- `benchmarks/matlab/simscape_lib_fluid_systems_il_accumulators.m`: Simscape 기록 (PC 큐).

## 테스트 결과

기준해 (NuriODE DOPRI5 rtol 1e-12)와의 상대 오차, rtol 1e-10: A1 BDF 2.3e-8, NDF 2.1e-8, DOPRI5 7.3e-8;
T1 BDF 1.3e-9, NDF 1.1e-9, DOPRI5 1.1e-8. A1 DOPRI5는 멈춤의 꺾인 점 때문에 rtol을 줄여도 천천히 준다.
Simscape 기록 (R2026a, PC)과의 상대 오차 (rtol 1e-10): A1 BDF 2.2e-8, DOPRI5 8.0e-8; T1 BDF 1.5e-9, DOPRI5 1.1e-8.
한계는 4e-7이다. 기준해와 Simscape는 A1 8.4e-9, T1 4.5e-10으로 맞는다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| T1 탱크 2, 3 기준해와 큰 차이 | 탱크 2, 3 회로가 물성 블록 회로와 떨어져 기본 물 (ν 1e-6)을 씀 | 회로마다 물성 블록 | 해결 |
| 스프링 시작 부피가 V_C에서 멈춤 | 이분법 위 끝이 V_C라 멈춤 안 압력에 못 미침 | 위 끝을 넓힘 | 해결 |
| Simscape 대조 A1 0.72 | 축압기 기본 압력이 절대압 1 MPa (스프링 1·3 MPa)인데 문서 표기 1.101325 MPa를 씀 | 기본값 고침 | 해결 |
| Simscape 대조 T1 0.18 | 탱크 상태가 질량 (입력 압력의 Ṗ 항), 동압 밀도 ρ(P), 빈 탱크 멈춤 | 질량 상태, ρ(P), 빈 탱크 감시 함수 모드 | 해결 |
| 빈 탱크에서 BDF 걸음이 너무 작음 | dM/dt의 불연속 | 감시 함수 (모드 0: −M, 모드 1: Σṁ)로 사건 처리 | 해결 |
| Simscape 스크립트 | 탱크 입력 P는 출력 V, L 뒤, 압력 신호는 단위 Pa 필요, 다른 시작값 변수 (liquid_volume, level)의 기본 우선순위 High | PC에서 스크립트 고침 | 해결 |

## 질문

없음.
