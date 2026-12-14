# 057c 보고서

구현 에이전트 (Codex)가 구현과 검사를 마친 뒤 사용량 한도로 멈춰 보고서를 쓰지 못했다. 검수 에이전트가 Codex의 실행 기록과 자신의 전체 실행으로 이 보고서를 썼다.

## 구현한 것

- `packages/NuriNetwork/src/friction_ab_pb.jl`: `RotationalFrictionAB`, `InertiaWithFrictionAB`, `TranslationalFrictionPB`, `MassWithFrictionPB`, `MassWithLengthFrictionPB`. 마찰 식은 `friction.jl`에서 뺀 `stribeck_flow_and_slope`를 함께 쓴다. 결합 부품 세 개는 평평한 구조체이고, 마찰 흐름을 관성 (질량) 절점에 바로 넣는다.
- `packages/NuriNetwork/src/hard_stops_ab_pb.jl`: `RotationalHardStopAB`, `TranslationalHardStopPB`. 간격 g = s_F − s_B를 상태로 두는 한쪽 Hard Stop. 모델 네 개의 규칙은 기존 Hard Stop의 아래쪽 경계와 같다. 기존 `hard_stop_blend`, `evaluate_dissipator!`, `evaluate_impact_stop!`, `reset_free_mode`를 다시 쓴다.
- `friction.jl`: Stribeck 식을 보조 함수 `stribeck_flow_and_slope`로 뺐다. 계산 순서는 같다.
- `mechanical_rotational_ab.jl`, `mechanical_translational_pb.jl`: `evaluate_ab_inertia!`, `evaluate_pb_mass_length_link!` 보조 함수를 뺐다.
- `component_interface.jl`, `physical_network.jl`: `initial_mode(component, port_displacements)`를 더했다. 기본 정의는 기존 `initial_mode(component)`를 부른다. Hard Stop은 시작 간격으로 시작 모드를 정한다.
- `network_case.jl`: CLI 형식 7개. `model` 문자열 분기를 Hard Stop 네 부품으로 좁혔다 (`model` 키를 쓰는 다른 부품은 Synchronizer 계열뿐이고 앞쪽 분기에서 처리된다).
- `NuriNetwork.jl`: `include` 두 개와 `export` 7개.
- `examples/system/ab_pb_friction_stop.toml`: 시험 모델 H3.
- `benchmarks/ab_pb_friction_stop_fixtures.jl`, `benchmarks/bench_ab_pb_friction_stop.jl`: 모델 9개, 기준해와 Simscape 비교, 한계 표.
- `benchmarks/bench_system_speed.jl`: 별도 난수열 예제 목록에 "ab_pb_friction_stop".
- `packages/NuriNetwork/test/ab_pb_friction_stop.jl`, `runtests.jl`: 명세의 단위 테스트 1~5, 7.

## 테스트 결과

- `julia --project=. -e "using Pkg; Pkg.test()"`: 통과, 110,590개 (057b 110,363개).
- `julia --project=. benchmarks/run.jl`: 통과, 3,755개 (057b 3,619개).
- 057b 벤치마크 출력과 비교 (실행 시간 줄만 뺌, 수치는 그대로 비교): 지운 줄 0개. 더한 줄은 `AB_PB_FRICTION_STOP` 81줄과 구조 줄 "ELECTRICAL 구조 ab_pb_friction_stop 저장 원소: 16 누락: 0"뿐이다.
- Codex 기록: 기존 마찰·충돌 시뮬레이션 81건의 결과 해시가 바뀌기 전과 같다. CLI 출력 파일 103개 (예제 50개와 생성 열 격자)가 같다.
- rtol 1e-10의 상대 오차 (기준해 / Simscape / 사건 수):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| F1, F1b, F1c | 3.4e-11 / 4.2e-10 / 0 | 2.1e-10 / 3.8e-10 / 0 | 2.8e-10 / 4.4e-10 / 0 |
| F2 | 6.1e-11 / 1.0e-9 / 0 | 3.0e-9 / 2.0e-9 / 0 | 2.6e-9 / 1.6e-9 / 0 |
| F2b | 6.1e-11 / 1.3e-9 / 0 | 3.0e-9 / 1.9e-9 / 0 | 2.6e-9 / 1.5e-9 / 0 |
| H1 | 7.5e-10 / 8.7e-8 / 15 | 5.2e-8 / 3.4e-8 / 15 | 4.5e-8 / 4.0e-8 / 15 |
| H2 | 2.5e-8 / 3.7e-6 / 43 | 2.3e-6 / 1.4e-6 / 43 | 2.2e-6 / 1.6e-6 / 43 |
| H3 | 4.4e-10 / 1.2e-8 / 21 | 1.8e-9 / 9.9e-9 / 21 | 1.8e-9 / 9.8e-9 / 21 |
| I1 | 1.3e-10 / 4.4e-8 / 22 | 1.7e-9 / 4.6e-8 / 22 | 1.4e-9 / 4.5e-8 / 22 |

- 수치는 명세의 시제품 측정과 같다 (기존 블록으로 흉내 낸 모델과 같은 계산 순서).
- 수렴 차수: 이 작업에는 격자 수렴 검증이 없다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Hard Stop의 시작 모드가 시작 간격에 따라 달라야 한다 | 기존 `initial_mode(component)`는 포트 변위를 받지 못한다 | `initial_mode(component, port_displacements)`를 더하고 기본 정의는 기존 함수를 부른다 | 해결 |
| CLI `model` 분기가 모든 부품의 `model` 키를 Hard Stop 표로 바꾼다 | 기존 분기에 부품 조건이 없었다 | Hard Stop 네 부품으로 조건을 좁혔다 | 해결 |
| 보고서를 쓰기 전에 Codex가 멈췄다 | Codex 사용량 한도 (2026-12-19 오후 1시까지) | 검수 에이전트가 기록과 전체 실행으로 보고서를 썼다 | 우회 |

## 질문

없음.
