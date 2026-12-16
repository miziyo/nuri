# 059e2 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/moist_air_sensors.jl`: `MoistureTraceGasSensorMA` (습도 지정 5가지, 습구 온도는 내부 미지수), `ThermodynamicPropertiesSensorMA` (h의 기준 상태 셋, ρ, c_p, s, 혼합·건공기 기준), `TransportPropertiesSensorMA` (μ, ν, k, Pr).
- `packages/NuriSystem/src/signal_vectors.jl`: `MeasurementSelectorMA` (체적실 F에서 고르는 `Selector`).
- `packages/NuriNetwork/src/network_case.jl`, `packages/NuriSystem/src/case_solver.jl`: 사례 파일 타입 4개.
- `packages/NuriNetwork/test/moist_air_sensors.jl`: 7묶음 161개.
- `examples/system/moist_air_sensors.toml`: MA3 사례 파일.
- `benchmarks/moist_air_basic_fixtures.jl` (MA3 추가), `bench_moist_air_sensors.jl`.
- `benchmarks/matlab/moist_air_basic_models.m` (P2, MA3), `moist_air_basic_reference.m` (MA3 센서 값).
- `benchmarks/data/`: Simscape 기록 P2, MA3와 기준해 MA3.

## 테스트 결과

- `Pkg.test()`: 패키지 시험 108,695개, 명령행 12개, 벤치마크 실행 2개 통과. 마지막 명령행 검사 (thermal_rc) 1개는 하위 프로세스가 멈춰서 끝냈다 (2개 실패로 기록). 그 뒤의 testset은 돌지 않았으므로 꼬리 (명령행 실행 9묶음, 정리 규칙)를 따로 실행해 모두 통과를 확인했다 (문제 기록 8).
- `benchmarks/run.jl`: 4,140개 통과 (EXIT 0). 059e1 기록과 비교해 바뀐 줄 0, 새 줄 10.
- 단위 테스트 `moist_air_sensors.jl` 7묶음 161개. 정리 규칙 4,195개 통과.
- 정적 기록 P2: 저장조 5개 (얼음 가지 263.15 K, x_w = 0, 400 K 포함) × 센서 출력 25개가 Simscape와 1e-12 안.
- MA3 독립 기준해와의 상대 오차 (rtol 1e-6 / 1e-8 / 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| MA3 | 8.5e-4 / 8.5e-6 / 1.9e-7 | 6.1e-5 / 1.6e-6 / 3.3e-8 | 2.7e-4 / 2.1e-6 / 8.1e-8 |

- 가장 큰 오차는 MA2와 같은 응결 유량 W다. 센서 출력이 오차를 키우지 않는다.
- Simscape와의 차이 (rtol 1e-10): 1.9e-7. Simscape 기록은 기준해와 1.2e-8 다르다.
- MA3의 출구 절점은 응결 구간에서 과포화 (상대 습도 최대 1.07)이고 습구 온도가 건구 온도보다 0.71 K 높다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 구현 에이전트가 없음 | Codex 사용량 한도 | 검수 에이전트가 직접 구현 | 우회 |
| 계획한 059e2가 큼 | 습기 원천 포트 (새 영역), 비보존 2포트 | 059e2와 059e3으로 나눔 | 해결 |
| ∫dh/T 표 미검증 | 059e1 P0에 엔트로피 없음 | P2에 엔트로피 센서 | 해결 |
| Simscape 논리 매개변수 | 'true' 문자열 | 'true'로 씀 | 해결 |
| 포화 검사 실패 (400 K) | p_ws > p | 끓는점 아래 점 | 해결 |
| 야코비안 검사 한 점 | 표 절점의 꺾임 | 절점에서 뗌 | 해결 |
| x_w = 0 출력 −6e-34 | 반올림 | 절대 오차 | 해결 |
| 전체 시험의 명령행 하위 프로세스 멈춤 | 미확인 (따로 실행하면 정상) | 프로세스를 끝내고 따로 재실행 | 받아들임 |

자세한 내용은 `docs/problems/059e2-moist-air-sensors.md`에 있다.

## 질문

없음.
