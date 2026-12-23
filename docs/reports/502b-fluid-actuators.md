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
(예: rtol 1e-10에서 T1 DOPRI5 1.0e-8, G2 DOPRI5 5.0e-8, M2 NDF 4.7e-7).

Simscape 기록 (R2026a, ode15s rtol 1e-10, MaxStep 0.01 s)과의 차이 (rtol 1e-10): T1 2.6e-7, T2 3.1e-9, G1 4.9e-8,
G2 4.8e-8, M1 1.1e-8, M2 4.7e-6. 한계는 모델마다 측정값의 4배다. M2는 t = 0.49 s의 T_B 한 점이다. 방 B 유량이
뒤집혀 포트 온도가 1 ms에 37 K 바뀐다. Nuri BDF rtol을 1e-11, 1e-12로 줄이면 Simscape 값 (317.10143 K)에 수렴한다.

Simscape에서 확인한 것 (PC):
- 포트: 단동 LConn [H C A], RConn [p R], 복동 LConn [HA C A], RConn [p HB R B] (IL 작동기와 다르다).
- 시작값 이름: TL·G는 p0, T0 (_A, _B), MA는 p_init, T_init (_A, _B). G·MA 작동기 포트 면적 area_A, area_B는 맞았다.
- Simscape 기본 습공기 표는 Nuri 기본 표와 다르다 (20 °C 포화 수증기압 상대 5e-5). 물성 블록 없이 풀면 M1 1.4e-3,
  M2 2.1e-2다. 스크립트는 Moist Air Properties (MA)로 Nuri 기본 표 (moist_air_tables.csv)를 준다. 기체 기본 물성,
  저장조 습도 0.5, 방 시작 습도 0.5는 같다.
- 식에서 고칠 것은 없다. 추정 1~3 모두 맞음 (포트 순서만 다름).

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
