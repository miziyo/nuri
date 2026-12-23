# 510 보고서 (2상 유체 기계)

## 구현한 것

- 510a `FixedDisplacementPump2P`, `VariableDisplacementPump2P` (two_phase_displacement_pumps.jl): 등온 액체 펌프의 기계 식을
  다시 쓰고, 해석 누설에 점성 배율 μ_nom/μ̄, 에너지 행과 2상 포트 대류를 더했다.
- 시험: packages/NuriNetwork/test/lib_fluid_systems/two_phase_pumps.jl (27개).
- 벤치마크: benchmarks/lib_fluid_systems/bench_two_phase_pumps.jl, 회로 Q1, Q2.
- Simscape 스크립트: benchmarks/matlab/simscape_lib_fluid_systems_two_phase_pumps.m (PC 큐).
- 케이스 파일 등록: fixed_displacement_pump_2p, variable_displacement_pump_2p.
- 510b `CentrifugalPump2P` (two_phase_centrifugal_pump.jl, 명세 docs/tasks/510b-two-phase-centrifugal-pump.md): 503e 곡선 + ρ_A + 2P 포트 대류. 시험 12개 더함 (합 39), 벤치마크 Q3, 케이스 type centrifugal_pump_2p.

## 테스트 결과

- 단위 시험 39/39 통과 (510a 27, 510b 12).
- 기준해 (BDF rtol 1e-12)와의 차이 (행 변동 폭 기준): rtol 1e-10에서 Q1 2.6e-10, Q2 2.6e-10–3.9e-10 (DOPRI5, BDF, NDF), Q3 6.7e-10 (BDF, NDF).
- Simscape R2026a 기록 (PR 242)과 rtol 1e-10: Q1 5.0e-7, Q2 4.8e-7, Q3 1.2e-6. 최대는 모두 u_b 행 (절대 2.4e-6 J/kg 이하)이고 ṁ, τ, p_b, T_b는 1e-8 미만.

## 명세와 다른 점

- 510a 명세 (docs/tasks/510-two-phase-machines.md)의 평균 꼴은 Simscape와 달랐다 (PC simlog, PR 242). 맞는 꼴:
  ρ̄ = 1/((v_A + v_B)/2) (비체적 평균의 역수, 누설과 유압 일 모두), μ̄ = (μ_A + μ_B)/2, μ는 표 격자점에서 ν/v를 먼저 만들고 보간한다.
  고친 뒤 Simscape 차이 Q1 3.7e-4 → 5.0e-7, Q2 5.6e-4 → 4.8e-7. 명세 파일은 고치지 않고 여기에 적는다.
- 510b 원심 펌프의 ρ_A 가정은 맞았다 (Q3 1.2e-6).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| t = 0에서 회로망 Newton이 수렴하지 않음 | 2상 절점 시작값 u = 1.5 MJ/kg에서 밀도가 아주 작아 ṁ = ρDω가 0 근처를 오가고, ht_I가 계속 올라감 | 펌프 식의 포트 밀도·점성은 ũ를 0 이하로 잘라 읽는다 (블록의 액체 입구 가정) | 해결 (11번 반복에 수렴) |
| 절점 u 걸음 한도로 액체 쪽에 붙잡기 | 한도만으로는 b, n0 절점 u가 계속 흔들림 | 버림. 2상 두 포트 공통 한도만 쓴다 | 해결 |
| Simscape 포트 순서와 매개변수 이름 | 원본이 .sscp | PC 실행으로 확인: 펌프 LConn [(D) B], RConn [R C A] (IL 펌프 꼴), 토크 센서 LConn [R], RConn [C 신호] | 해결 |
| 원심 펌프 체적실 없는 회로의 시작 Newton 실패 | 2상 시작값에서 조임 밀도가 작아 ṁ이 곡선의 평평한 곳 (q ≤ 0)으로 감 | 포트 u 상한은 효과 없어 버림. 시험 회로에 체적실을 둠 | 우회 |
| 원심 펌프 Q3 DOPRI5 특이 행렬 | 시험 단계에서 p_b가 차단 양정을 넘으면 ∂Δp/∂ṁ = 0 | Q3는 BDF, NDF만 비교 | 받아들임 |
| ρ̄, μ̄ 정의 | 문서에 "평균"만 있음 | 처음엔 ρ 산술 평균, μ̄ = ρ̄ν̄ (3.7e-4 차이). PC simlog로 비체적 평균과 μ 표 보간을 찾음 | 해결 |

## 질문

없음.
