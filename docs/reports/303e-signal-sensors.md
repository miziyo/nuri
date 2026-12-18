# 303e 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/signal_sensors.jl`: `PSSensor`, `RateVoltageSensor` (`Gyro`, `Accelerometer`), `ProximitySensor`.
- `packages/NuriNetwork/src/lib_electrical/case_registry_303e.jl`: 케이스 파일 type 4개 등록.
- `benchmarks/lib_electrical/signal_sensors_fixtures.jl`, `bench_signal_sensors.jl`: 시험 모델 S1~S4.
- `packages/NuriNetwork/test/lib_electrical/signal_sensors.jl`.

## 테스트 결과

`julia --project=. test/run_changed.jl`. 기준해 상대 오차 (rtol 1e-10): S1 7.1e-17, S2 8.9e-12 / 4.1e-10, S3 4.5e-11 / 1.5e-9, S4 1.7e-16.

## 명세와 다른 점

- Accelerometer는 대역폭 있는 전압 출력만 된다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Accelerometer "No dynamics"를 만들 수 없다 | 부품이 절점 속도의 시간 미분을 받을 수 없다 | 1차 지연은 속도 지연 상태로 정확히 만들었다. 동특성 없음과 PWM은 공통 코드가 필요하다 | 결정 대기 |
| S4 시험 회로에서 전류가 500 A로 나왔다 | 전류 센서를 부하와 병렬로 이어 절점을 단락했다 | 부하와 직렬로 옮겼다 | 해결 |

## 질문

없음
