# 304b 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/drivers_limiters.jl`: `GateDriver`, `HalfBridgeDriver`, `CurrentLimiter`, `Optocoupler`.
- `packages/NuriNetwork/src/lib_electrical/case_registry_304b.jl`: 케이스 파일 type 4개 등록.
- `benchmarks/lib_electrical/drivers_limiters_fixtures.jl`, `bench_drivers_limiters.jl`: 시험 모델 B1~B4.
- `packages/NuriNetwork/test/lib_electrical/drivers_limiters.jl`.

## 테스트 결과

`julia --project=. test/run_changed.jl`. 기준해 상대 오차 (rtol 1e-10): B1 1.6e-10 / 6.9e-10, B2 2.1e-10 / 6.8e-10,
B3 2.2e-9 / 1.6e-9, B4 4.0e-15. 모드 바뀜 B1 12, B2 24.

## 명세와 다른 점

- 고장 선택지가 없다. 지연 중 입력이 되돌아가는 경우의 처리는 가정이다 (docs/tasks/304b).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 지연 타이머를 사건에서 0으로 되돌릴 수 없다 | 회로망의 상태 되맞춤은 기계 속도·위치용이다 | 지연을 끝까지 가게 하고 누적 목표값을 모드의 지연 횟수로 정했다 | 우회 |
| B3 열 포트 온도 오차가 온도 상승에 비해 컸다 | 열 질량 100 J/K라 0.1 s 동안 상승이 5e-4 K뿐이었다 | 시험 모델의 열 질량을 0.01 J/K로 줄였다 | 해결 |

## 질문

없음
