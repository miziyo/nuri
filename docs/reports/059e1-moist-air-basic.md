# 059e1 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/domains.jl`: 영역 `MoistAir` (압력, 질량 유량), `MoistAirEnergy` (온도, 에너지 유량), `MoistAirWater` (비습도, 수증기 질량 유량). 동반 절점 `이름#T`, `이름#W`.
- `packages/NuriNetwork/src/physical_network.jl`: 사용자 절점 이름이 `#W`로 끝나면 거부한다.
- `packages/NuriNetwork/src/moist_air_tables.jl`: 공개 물성식으로 기본 원자료 표 9개를 만드는 생성기.
- `packages/NuriNetwork/src/moist_air_properties.jl`: `MoistAirProperties` (원자료 표와 파생 표, 조회), 기본값 `DEFAULT_MOIST_AIR`, 습도 지정 5가지, `MoistAirPropertiesMA` 블록.
- `packages/NuriNetwork/src/moist_air_convection.jl`: 습공기 포트 대류 (에너지, 수증기)와 2포트 부품 공통 도우미, Newton 걸음 제한.
- `packages/NuriNetwork/src/moist_air_elements.jl`: `ReservoirMA`, `CapMA`, `InfiniteFlowResistanceMA`, `FlowResistanceMA`, `LocalRestrictionMA` (막힘 흐름), `ConstantVolumeChamberMA` (1~4 포트, 응결).
- `packages/NuriNetwork/src/moist_air_sensors.jl`: `PressureTemperatureSensorMA`, `FlowRateSensorMA`.
- `packages/NuriNetwork/src/network_case.jl`: 사례 파일 타입 9개 (`reservoir_ma` 등).
- `packages/NuriNetwork/test/moist_air_basic.jl`: 8묶음 84개.
- `examples/system/moist_air_basic.toml`: MA2 사례 파일.
- `benchmarks/moist_air_basic_fixtures.jl`, `bench_moist_air_basic.jl`: 시험 모델 MA1, MA2.
- `benchmarks/matlab/moist_air_basic_models.m`, `simscape_moist_air_basic.m`, `moist_air_basic_reference.m`: Simscape 모델 (MA1, MA2, 습도 지정 확인 P1)과 ode89 독립 기준해.
- `benchmarks/data/`: 원자료 표 (`moist_air_tables.csv`), 기준해와 Simscape 기록.

## 테스트 결과

- 전체 실행: `julia --project=. -e "using Pkg; Pkg.test()"` TEST EXIT 0 (108,519개, 59분). `julia --project=. benchmarks/run.jl` BENCH EXIT 0 (4,127개, 27분). 059d 벤치마크 출력과 비교해 바뀐 줄 0, 새 줄 19 (MA1, MA2 18줄과 구조 검사 1줄).
- 단위 테스트 `moist_air_basic.jl` 8묶음 84개. 정리 규칙 4,167개 통과.
- 독립 기준해와의 상대 오차 (rtol 1e-6 / 1e-8 / 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| MA1 | 4.4e-3 / 7.6e-6 / 3.2e-8 | 5.9e-5 / 1.3e-6 / 2.9e-8 | 5.9e-5 / 2.0e-6 / 2.6e-8 |
| MA2 | 8.5e-4 / 8.5e-6 / 1.9e-7 | 6.1e-5 / 1.6e-6 / 3.3e-8 | 2.7e-4 / 2.1e-6 / 8.1e-8 |

- 오차는 허용 오차와 함께 줄어든다. rtol 1e-10의 오차는 적분 오차다.
- Simscape와의 차이 (rtol 1e-10): MA1 5.0e-8, MA2 1.9e-7. Simscape 기록은 기준해와 MA1 2.4e-8, MA2 1.6e-8 다르다.
- 물성: 파생 표 (h, ρ, c_p, μ, k, Pr)가 Simscape와 1e-14 안. 습도 지정 8가지 (P1)가 2e-15 안.
- 시험 모델이 지나는 구간: MA1은 조임 흐름이 네 번 뒤집히고 RH ≤ 0.2 (응결 없음). MA2는 체적실이 식어 응결이 시작하고 (W 최대 2.2e-5 kg/s, RH 최대 1.07) 다시 데워져 멈춘다.
- 닫힌 식: 닫힌 체적실 가열의 온도와 압력 1e-10, 냉각·응결에서 건공기 질량 1e-9, 수증기 감소 = ∫W (1e-4).

## 명세와 다른 점

- 단위 시험 4의 "응결 중" 야코비안 검사를 뺐다. 응결은 상태 미분에만 있다 (문제 12). 명세도 고쳤다.
- 습도 지정 확인 모델 P1과 MA1 압력 위상 0.2 rad, MA2 습도 지정 교체를 검수 중에 더했다 (문제 8, 9).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 구현 에이전트가 없음 | Codex 사용량 한도 | 검수 에이전트가 직접 구현 | 우회 |
| MathWorks 기본 표를 넣을 수 없음 | 공개 저장소 | 공개 물성식 표, Simscape에 같은 표 | 받아들임 |
| 수송 물성 3e-4 차이 | 몰분율로 섞어야 함 | 몰분율 혼합 | 해결 |
| 9원소 출력 저장 오류 | Array 저장 형식 | Reshape 블록 | 해결 |
| 출력 순서 차이 | 부품 순서 | Simscape 번호를 맞춤 | 해결 |
| 기준해 Newton 실패 | 기준, 거의 특이, 2차 꼴 | 평형, 닫힌 근, 화음 야코비안 | 해결 |
| 기준해 출력 단계 실패 | 시작값 | t = 0 해와 연속법 | 해결 |
| MA1 한계가 1 가까이 | 출력 시각이 흐름 뒤집힘에 걸림 | 압력 위상 0.2 rad | 해결 |
| 습구 온도 지정 미검증 | 받는 쪽 저장조 | 유입 쪽으로 옮김, P1 | 해결 |
| 포화를 넘는 지정 | Simscape는 거부, Nuri는 자름 | 옵션 ⑯ | 받아들임 |
| 시험 5 손 계산 칸 | 표 격자 | 칸 안 두 점 | 해결 |
| 명세의 응결 야코비안 | 응결은 상태 미분 | 명세 고침 | 해결 |

자세한 내용은 `docs/problems/059e1-moist-air-basic.md`에 있다.

## 질문

없음.
