# 504c 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/gas_liquid_tanks.jl`: `TankGIL` (상태 p, T_G, M_L), `TankGTL` (상태 p, T_G, M_L, T_L).
  기체 입구 A1, B1, 액체 입구 1–6, 열 포트 H1 (G-TL은 H2 추가), 출력 V, L.
- `packages/NuriNetwork/test/lib_fluid_systems/gas_liquid_tanks.jl`: 단위 시험 34개.
- `benchmarks/lib_fluid_systems/gas_liquid_tanks_fixtures.jl`, `bench_gas_liquid_tanks.jl`: GL1, GL2.
- `benchmarks/matlab/simscape_lib_fluid_systems_gas_liquid_tanks.m`: Simscape 기록 (PC 큐).

## 테스트 결과

기준해와의 상대 오차, rtol 1e-10: GL1 BDF 2.1e-9, NDF 2.1e-9, DOPRI5 3.0e-11. GL2 BDF 1.2e-9, NDF 1.4e-9, DOPRI5 1.6e-11.
Simscape 기록은 PC 실행 대기다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 야코비안 시험 2건 (기체 출구 온도 식의 ∂/∂ṁ) | 기울기가 작아 (4e-3) 1e-7 차분의 반올림 잡음 | 차분 걸음 1e-6 | 해결 |
| Tank (TL)의 Simscape 식 (1 mm 열용량, g L)이 G-TL에도 있는지 | 문서에는 다른 꼴 (Σ ṁ_i g (h_i − L)) | 문서 식으로 두고 Simscape 기록으로 확인 | 결정 대기 |

## 질문

없음.
