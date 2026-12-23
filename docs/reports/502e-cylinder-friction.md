# 502e 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/cylinder_friction.jl`: `CylinderFrictionIL`, `CylinderFrictionTL`,
  `CylinderFrictionILPB` (공통 식 `cylinder_friction_force`, `add_cylinder_friction!`).
- 단위 시험 `packages/NuriNetwork/test/lib_fluid_systems/cylinder_friction.jl` 15개.
- 벤치마크 `benchmarks/lib_fluid_systems/cylinder_friction_fixtures.jl`, `bench_cylinder_friction.jl` (F1, F2, 18개).
- MATLAB `benchmarks/matlab/simscape_lib_fluid_systems_cylinder_friction.m` (PC 큐, 502·502b 모델에 마찰 블록을 더함).

## 테스트 결과

기준해와의 차이 (rtol 1e-6, 1e-8, 1e-10):
F1 (독립 식) DOPRI5 1.4e-6, 1.3e-8, 9.0e-11. BDF 6.0e-6, 1.6e-7, 4.0e-9. NDF 1.4e-5, 4.5e-7, 1.8e-9.
F2 (같은 회로 BDF 1e-12) DOPRI5 1.5e-6, 1.5e-8, 2.1e-10. BDF 3.8e-6, 6.9e-8, 1.3e-9. NDF 3.7e-6, 7.1e-8, 1.3e-9.
IL-PB 미끄럼 질량은 IL과 1e-9 안에서 같다.

Simscape 기록 (R2026a, ode15s rtol 1e-10)과의 차이 (rtol 1e-10): F1 1.2e-8, F2 1.9e-9. 한계 F1 5e-8, F2 8e-9.
Simscape에서 확인한 것 (PC, IL 원본): 세 항의 합, v = v_R − v_C, 힘은 R에서 C로. 게이지 압력은 포트마다 0에서
자른 뒤 더한다: F_c = F_pre + f_c (max(p_A − p_env, 0) + max(p_B − p_env, 0)). 포트 LConn [A C], RConn [B R].
IL-PB 원본은 암호화되어 IL과 같다고 둔다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| F1 Simscape 차이 3.4e-1 (t > 0.51 s) | 게이지 압력을 자르지 않음 (p_B < 대기압) | 포트마다 max(·, 0) | 해결 |
| 마찰 (TL)이 작용하지 않음 (F2 1.5e-1) | 열액체 포트의 에너지 마디를 빼서 슬롯 번호가 어긋남 | 포트 6칸 (압력, 에너지 ×2, 기계 ×2)과 이름 끝 #T | 해결 |
| NuriNetwork 미리 컴파일 실패 (Method overwriting) | 위치 인자 7개 바깥 생성자가 기본 생성자를 덮어씀 | 검사를 키워드 함수 `cylinder_friction_parameters`로 옮김 | 해결 |

F2 기준해가 같은 회로라 TL 오류를 잡지 못했다. 마찰 없는 T2와 다른지 보는 단위 시험을 더했다.

## 질문

없음.
