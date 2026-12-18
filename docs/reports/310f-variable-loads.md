# 310f 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/variable_loads.jl`: `VariableLoadThreePhase`, `variable_load_conductance`,
  `VariableLoadLaggingThreePhase`, `variable_load_lagging_rl`.
- `case_registry_310f.jl`: 케이스 파일 type `variable_load_three_phase`, `variable_load_lagging_three_phase`.
- `benchmarks/lib_electrical/variable_loads_fixtures.jl`, `bench_variable_loads.jl`: V1~V3.
- `packages/NuriNetwork/test/lib_electrical/variable_loads.jl`.
- 같은 묶음에서 310b·310c 기계에 `has_state_dependent_coefficients = true`를 더했다 (Park 각과 회전자 자속이 포트 전압
  계수에 들어가므로, 종속 상태 축약이 매번 계수를 다시 계산해야 한다).

## 테스트 결과

단위 시험 17개 통과. 기준해 상대 오차: V1 0, V2 3.3e-16, V3 6.0e-10 (BDF)~1.2e-9 (DOPRI5).

## 명세와 다른 점

- Q_min 처리와 처음 자속은 가정이다 (docs/tasks/310f-variable-loads.md).

## 겪은 문제

없음

## 질문

없음
