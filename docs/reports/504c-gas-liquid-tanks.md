# 504c 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/gas_liquid_tanks.jl`: `TankGIL` (상태 p, T_G, M_L), `TankGTL` (상태 p, T_G, M_L, T_L).
  기체 입구 A1, B1, 액체 입구 1–6, 열 포트 H1 (G-TL은 H2 추가), 출력 V, L.
- `packages/NuriNetwork/test/lib_fluid_systems/gas_liquid_tanks.jl`: 단위 시험 34개.
- `benchmarks/lib_fluid_systems/gas_liquid_tanks_fixtures.jl`, `bench_gas_liquid_tanks.jl`: GL1, GL2.
- `benchmarks/matlab/simscape_lib_fluid_systems_gas_liquid_tanks.m`: Simscape 기록 (PC 큐).

## 테스트 결과

기준해와의 상대 오차, rtol 1e-10: GL1 BDF 2.1e-9, NDF 2.1e-9, DOPRI5 3.0e-11. GL2 BDF 1.2e-9, NDF 1.4e-9, DOPRI5 1.6e-11.
Simscape 기록 (R2026a, ode15s rtol 1e-10)과의 상대 오차, rtol 1e-10: GL1 BDF 1.8e-9, NDF 2.1e-9, DOPRI5 9.3e-10.
GL2 BDF 5.8e-9, NDF 5.8e-9, DOPRI5 5.8e-9. 한계 3e-8.
처음 기록과의 차이는 GL1 1.3e-4, GL2 9.5e-5였다. PC 분석으로 열용량 항 두 개를 넣어 맞췄다 (아래 명세와 다른 점).

## 명세와 다른 점

문서 식에 없는 두 항을 Simscape 기록에 맞춰 넣었다. 단면적 일정 탱크에서만 확인했다 (표 부피, 빈 탱크는 확인 안 함).

1. 기체 에너지식의 Ṫ_G 계수에 C_0 = c_v ρ_G(p₀, T₀) V(1 mm)를 더한다. ρ_G는 시작 압력·온도의 값이고 시간에 따라 바뀌지 않는다.
   PC가 시작 압력·온도, 단면적, 시작 부피, 전체 부피, c_p를 바꾼 G-IL 모델 7개로 확인했다.
2. G-TL 액체 에너지식의 열용량은 c_p (M_L + ρ_L V(1 mm))다 (문서 c_p ρ_L V_L). 현재 ρ_L을 쓴다 (시작 밀도보다 조금 잘 맞음, 5.9e-9 대 1.6e-8).
   Tank (TL)과 달리 ∂u/∂T가 아니라 c_p이고, 높이 항은 문서 식 Σ ṁ_i g (h_i − L)이 맞다 (h + gL 아님).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 야코비안 시험 2건 (기체 출구 온도 식의 ∂/∂ṁ) | 기울기가 작아 (4e-3) 1e-7 차분의 반올림 잡음 | 차분 걸음 1e-6 | 해결 |
| Tank (TL)의 Simscape 식 (1 mm 열용량, g L)이 G-TL에도 있는지 | 문서에는 다른 꼴 (Σ ṁ_i g (h_i − L)) | Simscape 기록: 1 mm 열용량만 있고 c_p, 문서 높이 항이 맞음 | 해결 |
| Simscape 차이 GL1 1.3e-4, GL2 9.5e-5 | 기체 에너지의 1 mm 열용량 항, 액체 열용량의 ρ V(1 mm) 항이 빠짐 | 두 항을 구현과 기준해에 넣음 | 해결 |
| 스크립트 이름 추정 | 기체 입구 면적은 inlet_areas_A1B1, 포트는 LConn [A1 B1 A2 B2 V L], RConn [H1 (H2)], 시작값 p_gas, T_gas, volume_liquid, T_liquid | PC가 스크립트를 고침 | 해결 |

## 질문

없음.
