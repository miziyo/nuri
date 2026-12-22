# 503c 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/tl_displacement_machines.jl`: `FixedDisplacementPumpTL`, `FixedDisplacementMotorTL`.
  질량 유량·토크는 등온 액체 기계의 `displacement_machine_flows`에 누설 배율 μ_nom/μ̄를 넘겨 쓴다.
- `tl_fittings.jl`: 국부 저항·엘보 (TL)의 Δp 부호 뒤집힘 걸음 제한.
- `packages/NuriNetwork/test/lib_fluid_systems/tl_machines.jl`: 단위 시험.
- `benchmarks/lib_fluid_systems/tl_machines_fixtures.jl`, `bench_tl_machines.jl`: H1 (펌프 5), H2 (모터 5).
- `benchmarks/matlab/simscape_lib_fluid_systems_tl_machines.m`: Simscape 기록 (PC 대기).

## 테스트 결과

기준해와의 상대 오차: H1 4.0e-15 (모든 풀이기), H2 BDF rtol 1e-10에서 3.5e-10, DOPRI5 3.3e-9.
H2 온도 행은 t = 0을 뺀다 (축이 멈춰 ṁ = 0이면 T_B가 포트 열전도로 정해지고 기준해는 열전도를 넣지 않는다).
Simscape 비교: 기록 대기.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 첫 시험에서 T_B가 기준해보다 낮음 | 에너지 균형의 Φ 항을 두 번 더함 | 공통 포트 식이 더한 Φ 항을 쓰고 유압 일만 더함 | 해결 |
| 기준해 압력이 0.5% 다름 | 출구 쪽 저항의 풍상 온도를 저장조 온도로 둠 | 나가는 포트는 부품 안 온도 (h_b, p_out)로 고침 | 해결 |
| H2 t = 0 Newton 발산 | 국부 저항 ṁ ∝ √|Δp|에서 Δp 부호가 번갈아 뒤집힘 | 부호 뒤집힘 걸음 제한 | 해결 |

## 질문

없음.
