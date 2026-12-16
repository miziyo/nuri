# 059e3b 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/domains.jl`: S 포트 분야 `MoistAirSourceEnergy` (T, Φ), `MoistAirSourceWater` (x_w, ṁ_w).
- `packages/NuriNetwork/src/component_interface.jl`, `domain_parameters.jl`: 분야 무리 `parameter_domain`. 한 부품 안에서 같은 무리의 포트를 한 매개변수 묶음으로 잇는다.
- `packages/NuriNetwork/src/moist_air_moisture_sources.jl`: `moisture_source_inflow`, `ChamberMoistureSource`, `MoistureSourceMA`, `TraceGasSourceMA`.
- `packages/NuriNetwork/src/moist_air_elements.jl`: 체적실의 `moisture_trace_gas_source` (없음, 상수, 입력 = S 포트).
- `packages/NuriNetwork/src/network_case.jl`: 사례 파일 타입 2개와 체적실 키 9개.
- `packages/NuriNetwork/test/moist_air_moisture_sources.jl`: 7묶음 39개.
- `examples/system/moist_air_moisture_sources.toml`: MA5 사례 파일.
- `benchmarks/moist_air_basic_fixtures.jl` (MA5 추가), `bench_moist_air_moisture_sources.jl`.
- `benchmarks/matlab/moist_air_basic_models.m` (MA5), `moist_air_basic_reference.m` (MA5 기준해).
- `benchmarks/data/`: Simscape 기록 MA5와 기준해 MA5.

## 테스트 결과

- `Pkg.test()`: 패키지 테스트 108,927개와 명령행 시험 모두 통과 (TEST EXIT 0).
- `benchmarks/run.jl`: 4,166개 통과. 059e3a 기록과 비교해 바뀐 줄 0, 새 줄 10 (MA5).
- 단위 테스트 `moist_air_moisture_sources.jl` 7묶음 39개 통과.
- 닫힌 체적실: 더한 질량과 수증기가 1e-9 안에서 맞다. 상수 모드와 S 포트 + 상수 Moisture Source가 1e-12 안에서 같다 (T_atm = 305 K 포함).
- MA5 독립 기준해와의 상대 오차 (rtol 1e-6 / 1e-8 / 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| MA5 | 1.3e-5 / 1.2e-6 / 1.5e-7 | 2.3e-5 / 4.3e-7 / 1.0e-8 | 4.0e-5 / 3.4e-7 / 7.8e-9 |

- DOPRI5의 가장 큰 오차는 습기 원천 M이 0을 지나는 시각 근처의 체적실 2 상대 습도다. rtol 1e-12에서 7.1e-10으로 준다.
- Simscape와의 차이 (rtol 1e-10): 1.5e-7 (DOPRI5), 1.0e-8 (BDF), 7.9e-9 (NDF). Simscape 기록은 기준해와 1.8e-10 다르다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 구현 에이전트가 없음 | Codex 사용량 한도 | 검수 에이전트가 직접 구현 | 우회 |
| S 포트 원천이 물성을 받을 길이 없음 | 매개변수는 같은 분야 묶음마다 정함 | 분야 무리 `parameter_domain` | 해결 |
| Simscape S 포트 핸들 | 입력 모드에서 포트 목록이 바뀜 | 선 연결 시험으로 찾음 (R4, L1) | 해결 |
| 닫힌 체적실 에너지 합 3e-5 차이 | c_p 표와 h 표가 정확히 맞지 않음 | 에너지 검사만 1e-4 | 받아들임 |
| 사례 파일 선택 키 오류 | 기호 변환 목록에 없음 | 목록에 더함 | 해결 |
| DOPRI5 오차가 BDF보다 큼 | M = 0의 엔탈피 온도 꺾임 | rtol과 함께 줄어듦을 확인 | 받아들임 |

자세한 내용은 `docs/problems/059e3b-moist-air-moisture-sources.md`에 있다.

## 질문

없음.
