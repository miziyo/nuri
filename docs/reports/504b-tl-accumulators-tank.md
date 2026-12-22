# 504b 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/tl_accumulators.jl`: `GasChargedAccumulatorTL` (상태 p_L, T),
  `TankTL` (상태 M, T, 입구 1–6, 열 포트, 출력 V·L·T).
- `packages/NuriNetwork/test/lib_fluid_systems/tl_accumulators.jl`: 단위 시험 31개.
- `benchmarks/lib_fluid_systems/tl_accumulators_fixtures.jl`, `bench_tl_accumulators.jl`: C1.
- `benchmarks/matlab/simscape_lib_fluid_systems_tl_accumulators.m`: Simscape 기록 (PC 큐).

## 테스트 결과

기준해와의 상대 오차, rtol 1e-10: BDF 9.8e-9, NDF 7.4e-9, DOPRI5 2.6e-8 (위 멈춤 뒤 축압기 압력).
Simscape 기록 (PC R2026a, `simscape_lib_fluid_systems_tl_accumulators_C1.csv`)과의 오차: BDF 5.1e-8, NDF 5.0e-8,
DOPRI5 4.9e-8 (가장 큰 것은 탱크 온도). 한계 3e-7.

## 명세와 다른 점

첫 구현 (PR #80)은 Simscape와 2.4e-3 차이가 났다. PC가 기록과 비교해 원인 다섯 가지를 찾았고 모두 고쳤다.

1. 축압기 에너지의 부피 항은 ρ h V̇다 (ρ u V̇는 기체를 미는 일이 빠진다).
2. 축압기 물성과 감쇠의 ρ는 전체 압력 p_L에서 계산한다.
3. 축압기 상태는 p_L이다. V는 p_L = p_G(V) + p_HS(V, ṁ)에서 구하고 V̇ = ṗ_L/S다.
4. 탱크 열용량은 (M + ρ A 1 mm)(∂u/∂T)다 (c_p가 아니다).
5. 탱크 에너지의 Σṁ에는 h + g L을 곱한다.

4와 5는 문서에 없는 식이고 기록에 맞춘 것이다. 대기압·단면적 일정 탱크에서만 확인했다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 야코비안 시험 1건 (∂p/∂ṁ) | 멈춤 안 시험점 압력 2.7e9 Pa라 차분 반올림 잡음 | V_dead를 키운 시험점 | 해결 |
| 탱크 기준해 8e-5 차이 | 기준해 V 상태의 V α Ṫ 항과 블록 질량 상태의 ρ(T) 표 기울기 차이 | 기준해도 질량 상태 | 해결 |
| Simscape와 2.4e-3 차이 | 위 다섯 가지 식 차이 | PC 분석대로 고침, 5.1e-8 | 해결 |
| 탱크 식 4, 5의 근거 | 문서에 없고 기록에 맞춘 식 | 표 부피·입력 압력·빈 탱크는 다른 모델로 확인 필요 | 받아들임 |

## 질문

없음.
