# 204 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_driveline/generic_engine.jl`: `GenericEngine`.
- `packages/NuriNetwork/src/lib_driveline/propellers.jl`: `Propeller`, `AerodynamicPropeller`, `MarinePropeller`.
- `packages/NuriNetwork/src/lib_driveline/wind_turbine.jl`: `WindTurbine`.
- `packages/NuriNetwork/test/lib_driveline/engines.jl`: 토크 곡선 값, 디젤 계수, 편미분 차분 비교, 풍력 일률, 매개변수 검사.
- `benchmarks/lib_driveline/engines_fixtures.jl`, `bench_engines.jl`: 모델 E1~E4.

## 테스트 결과

`julia --project=. test/run_changed.jl`: 통과.

| 모델 | DOPRI5 | BDF |
|---|---|---|
| E1 엔진 | 2.0e-11 | 5.9e-10 |
| E2 공기 프로펠러 | 1.4e-12 | 1.5e-10 |
| E3 선박 프로펠러 | 1.1e-8 | 5.8e-10 |
| E4 풍력 터빈 | 9.7e-9 | 8.0e-10 |

Simscape 비교: CSV가 없어 건너뛰었다.

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 프로펠러 전진비와 풍력 날개 끝 속도비가 정지에서 0 나눗셈이 된다 | J = V/(n D), C_P/λ | 프로펠러는 |n| < n_th에서 J = V n/(n_th² D), 풍력은 C_Q = C_P/λ 표 (λ > 0)와 V ≤ 0에서 0 | 해결 |
| 엔진 운전 범위 경계에서 토크가 끊긴다 | 문서 식 그대로 | `.ssc`의 경계 처리 확인 뒤 고친다 | 결정 대기 |

## 질문

없음
