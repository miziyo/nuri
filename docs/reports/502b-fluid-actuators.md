# 502b 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/fluid_actuators.jl` (`il_actuators.jl`에서 이름 바꿈): 공통 `FluidActuator`와
  `SingleActingActuatorTL`, `DoubleActingActuatorTL`, `SingleActingActuatorG`, `DoubleActingActuatorG`,
  `SingleActingActuatorMA` (습공기 키워드는 moist_air), `DoubleActingActuatorMA` (moist_air_A, moist_air_B).
- 단위 시험 `packages/NuriNetwork/test/lib_fluid_systems/il_actuators.jl` "502b" 19개.
- 벤치마크 `benchmarks/lib_fluid_systems/fluid_actuators_fixtures.jl`, `bench_fluid_actuators.jl` (6 모델, 54개).
- MATLAB `benchmarks/matlab/simscape_lib_fluid_systems_fluid_actuators.m` (PC 큐).

## 테스트 결과

Foundation 직접 연결 (BDF rtol 1e-10)과의 차이: BDF rtol 1e-10은 0 (같은 식). 다른 풀이기·rtol은 수렴 오차
(예: rtol 1e-10에서 T1 DOPRI5 1.0e-8, G2 DOPRI5 5.0e-8, M2 NDF 4.7e-7). Simscape 기록은 PC 대기다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 기체 모델이 t = 0.007 s에 Newton 실패 | 등엔트로피 원천이 작은 사체적 (1e-5 m³) 기체를 1700 K까지 데움 | 원천 일률 없음, 사체적 1e-4 m³ | 해결 |
| 습공기 출력 순서 | 습공기 변환기가 방마다 출력 10개를 냄 | 비교할 행만 고르는 `fluid_actuators_outputs` | 해결 |
| M2 DOPRI5 rtol 1e-6 오차 1e-1 | 습공기 응축 시간 상수 (1e-3 s)의 강성 | 측정값으로 한계를 둠 | 기록 |

## 질문

없음.
