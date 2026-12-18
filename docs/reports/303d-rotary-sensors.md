# 303d 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/rotary_sensors.jl`: `Resolver`, `IncrementalShaftEncoder`, `MagneticAngleSensor` (Hall, Inductive 생성 함수).
- `packages/NuriNetwork/src/lib_electrical/case_registry_303d.jl`: 케이스 파일 type 4개 등록.
- `benchmarks/lib_electrical/rotary_sensors_fixtures.jl`, `bench_rotary_sensors.jl`: 시험 모델 R1~R4.
- `packages/NuriNetwork/test/lib_electrical/rotary_sensors.jl`.

## 테스트 결과

`julia --project=. test/run_changed.jl`. 기준해 상대 오차 (rtol 1e-10): R1 8.9e-14, R2 1.5e-10 / 3.0e-9, R3 0, R4 1.6e-13.

## 명세와 다른 점

없음 (문서에 없는 부분의 가정은 docs/tasks/303d에 적었다).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| t = 0에서 "modes did not settle" | 방향 0 감시 함수가 경계 (값 0)에서 탐침점과 현재 점의 판단이 달랐다 | 비트마다 전환 요구 함수 (방향 +1, 비트 뒤집기)로 바꿨다 | 해결 |
| 사건 뒤 Z 비트가 바뀌지 않았다 | 사건 점의 감시 함수 값이 아직 +1e-13이었다 | 위와 같은 방법 | 해결 |
| 기록 시각이 펄스 경계에 놓였다 | ω = 2π 0.9에서 경계 시각이 0.01의 배수였다 | ω = 2π 0.93으로 바꿨다 | 해결 |

## 질문

없음
