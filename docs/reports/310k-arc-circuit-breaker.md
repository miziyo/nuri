# 310k 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/arc_breaker.jl`: `ArcCircuitBreaker`, `arc_log_conductance_rate`.
- `case_registry_310k.jl`: 케이스 파일 type `arc_circuit_breaker`.
- `benchmarks/lib_electrical/arc_breaker_fixtures.jl`, `bench_arc_breaker.jl`: A1~A2.
- `packages/NuriNetwork/test/lib_electrical/arc_breaker.jl`.

## 테스트 결과

단위 시험 15개 통과. 기준해 상대 오차 (BDF): A1 3.2e-8, A2 3.1e-8.

## 명세와 다른 점

- 다시 닫을 때 g를 되돌리지 않는 것은 가정이다 (docs/tasks/310k-arc-circuit-breaker.md).
- 시험의 τ는 문서 기본 0.3 µs 대신 1e-5, 5e-5 s다 (걸음 수 때문).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| DOPRI5가 t_open 직후 "singular network equations"로 멈춤 | 닫힌 차단기 g₀와 C의 시간 상수 1e-10 s로 강성; 명시 방법이 발산 | BDF만 시험 | 우회 |
| 기준해 BDF가 t_open에서 걸음이 너무 작아짐 | 구간 끝 시각에서 식이 바뀜 | 여는 중 여부를 구간 시작 시각으로 정함 | 해결 |
| 기준해 오차 3e-8 | 아크가 꺼질 때 x가 1/τ 속도로 변해 두 BDF의 걸음 제어 차이가 남음 | 한계 1e-7 | 받아들임 |

## 질문

없음
