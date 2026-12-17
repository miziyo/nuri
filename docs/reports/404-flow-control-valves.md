# 404 보고서

## 구현한 것

- `src/lib_fluid_valves/valve_geometries.jl`: 게이트, 니들, 줄기 포핏, 공 포핏 2종, 회전 볼 기하.
- `src/lib_fluid_valves/flow_control_valves.jl`: `GeometryValve`와 블록 16개.
- `test/lib_fluid_valves/flow_control_valves_404.jl`: 기하, 유량 식, 야코비안, 분야별 동치, 매개변수 시험.
- `benchmarks/lib_fluid_valves/bench_flow_control_valves_404.jl`, `flow_control_valves_404_fixtures.jl`: F1, F2.

## 테스트 결과

- 단위 시험 84개 통과. 분야별 동치 상대 차이: G 0, TL 0, MA 0.
- 벤치마크 (기준해 대비 최대 상대 오차):

| 모델 | 방법 | rtol 1e-6 | rtol 1e-8 | rtol 1e-10 |
|---|---|---|---|---|
| F1 | DOPRI5 | 2.4e-6 | 2.3e-8 | 7.7e-11 |
| F1 | BDF | 1.0e-6 | 1.6e-8 | 3.5e-10 |
| F1 | NDF | 2.1e-6 | 2.1e-8 | 5.4e-10 |
| F2 | DOPRI5 | 2.8e-6 | 9.2e-9 | 3.0e-11 |
| F2 | BDF | 2.5e-6 | 5.1e-8 | 1.8e-9 |
| F2 | NDF | 4.0e-6 | 9.2e-8 | 1.4e-9 |

## 명세와 다른 점

- 압력 보상 밸브와 유량 분배 밸브는 405로 옮겼다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 회전 볼의 l(φ)가 문서에 없음 | 문서가 l을 정의만 한다 | l = (R_port + R_bore) cos φ로 가정 (φ = 0 닫힘, π/2에서 볼 구멍 면적) | 결정 대기 (.ssc) |
| H 블록 문서 식이 그림 | 웹 문서에서 식을 읽지 못한다 | IL 식을 썼다 | 결정 대기 (.ssc) |

## 질문

없음.
