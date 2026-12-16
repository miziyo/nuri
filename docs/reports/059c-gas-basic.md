# 059c 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/domains.jl`: 영역 `Gas` (압력, 질량 유량)와 `GasEnergy` (온도, 에너지 유량). 동반 절점 `이름#T`는 059a와 같다.
- `packages/NuriNetwork/src/local_dual.jl`: 전진 자동 미분 수 `LocalDual{N}`과 잔차·야코비안 기록 도우미 `stamp_dual_rows!`.
- `packages/NuriNetwork/src/gas_properties.jl`: `GasProperties` (완전 기체, 로그 보호 ln*), 기본 공기 `DEFAULT_GAS`, 물성 함수 (ρ, h, a, s, c_p, μ, k), `GasPropertiesG` 블록.
- `packages/NuriNetwork/src/gas_convection.jl`: 기체 포트 대류 (역류 문턱 ṁ_rev = Mach_rev ρ a S, 풍상 전엔탈피, 나가는 온도)와 2포트 부품 공통 도우미.
- `packages/NuriNetwork/src/gas_elements.jl`: `ReservoirG`, `CapG`, `InfiniteFlowResistanceG`, `FlowResistanceG`, `LocalRestrictionG` (막힘 흐름, Newton 걸음 비율), `ConstantVolumeChamberG`.
- `packages/NuriNetwork/src/gas_sources_sensors.jl`: `PressureSourceG`, `FlowRateSourceG` (등엔트로피 일률), 센서 5개.
- `packages/NuriNetwork/src/network_case.jl`: 사례 파일 타입 14개 (`gas_properties_g` 등).
- `packages/NuriNetwork/test/gas_basic.jl`: 7묶음 71개.
- `examples/system/gas_basic.toml`: G2 사례 파일.
- `benchmarks/gas_basic_fixtures.jl`, `bench_gas_basic.jl`: 시험 모델 G1, G2.
- `benchmarks/matlab/gas_basic_models.m`, `simscape_gas_basic.m`, `gas_basic_reference.m`: Simscape 모델과 ode89 독립 기준해.
- `benchmarks/data/`: 기준해와 Simscape 기록 (G1, G2).

## 테스트 결과

- 전체 실행: `julia --project=. -e "using Pkg; Pkg.test()"` TEST EXIT 0 (108,360개, 54분, 예제 허용 오차를 고친 뒤 다시 실행). `julia --project=. benchmarks/run.jl` BENCH EXIT 0 (4,077개, 24분). 059b 벤치마크 출력과 비교해 바뀐 줄 0, 새 줄 19 (G1, G2 18줄과 구조 검사 1줄).
- 단위 테스트 `gas_basic.jl` 7묶음 71개. 정리 규칙 3,994개 통과.
- 독립 기준해와의 상대 오차 (rtol 1e-6 / 1e-8 / 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| G1 | 8.6e-4 / 3.7e-5 / 5.0e-8 | 1.1e-4 / 1.9e-6 / 2.5e-8 | 1.4e-4 / 2.3e-6 / 2.4e-8 |
| G2 | 9.5e-4 / 4.2e-6 / 2.7e-7 | 4.5e-4 / 1.0e-5 / 2.1e-7 | 4.7e-4 / 1.0e-5 / 2.0e-7 |

- 수렴: rtol 1e-12에서 기준해와 G1 1.5e-10 (DOPRI5), G2 5.8e-10 (DOPRI5). rtol 1e-10의 오차는 적분 오차다.
- Simscape와의 차이 (rtol 1e-10): G1 5.0e-8, G2 2.7e-7. Simscape 기록은 기준해와 G1 1.5e-9, G2 7.3e-9 다르다.
- 시험 모델이 지나는 구간: G1은 조임이 양쪽 방향으로 막힌다 (압력비 최소 0.30과 0.49, 임계 0.53). 출구 유량이 뒤집히고 Mach 센서가 1에서 포화한다. G2는 등엔트로피 압력 원천의 흐름이 뒤집힌다.
- 닫힌 식: 유동 저항 rtol 1e-10, 막힌 조임의 r → 0 한계와 막히지 않은 조임의 1차원 풀이 1e-5, 유량 원천과 부피 센서 1e-12, 닫힌 체적실의 질량과 에너지 보존 1e-10.

## 명세와 다른 점

없음. 국부 조임의 Newton 걸음 비율 (`newton_step_scale`)을 검수 중에 더했다 (해는 그대로).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 구현 에이전트가 없음 | Codex 사용량 한도 | 검수 에이전트가 직접 구현 | 우회 |
| 반완전·실제 기체 | 범위 ("기본 형태 먼저") | 옵션 목록 ⑮ | 받아들임 |
| 조임 속도 식의 작은 기울기와 갈래 뒤집힘 | v_R 부호로 갈래를 고르는 앞쪽 꼴 | 압력 차 부호로 갈래, 역함수 꼴 | 해결 |
| 손으로 옮기는 편미분 | 긴 식, 많은 미지수 | `LocalDual` 자동 미분 | 해결 |
| G1 시작 시각의 거짓 특이 오류 | 조임 첫 Newton 걸음 발산 | 부품별 걸음 비율 (속도, 조임 압력) | 해결 |
| G2 Simscape 기록이 시작 직후 멈춤 | ode15s 오차 척도 | AbsTol 1e-9 | 받아들임 |
| 기준해와 5e-4 차이 | 대기 저장조 온도 기본값 (293.15 K ≠ T_atm) | 기준해를 고침 | 해결 |
| 조임 한계 검사 0.2 % 차이 | 역류 문턱보다 작은 유량에서 포트 대류가 출구 온도를 섞음 | 출구 저장조 온도를 맞춤 | 해결 |
| 예제의 희소·조밀 경로 비교 실패 (rtol 1e-8) | 반올림 차이가 걸음 조절로 자람 (적분 오차 아래) | 예제 허용 오차를 rtol 1e-10으로 | 해결 |
| rtol 1e-10 오차가 059a보다 큼 | 흐름이 뒤집힐 때 절점 온도의 빠른 변화 (적분 오차) | 측정값 × 4 한계, 개선 단계에서 다시 봄 | 받아들임 |

자세한 내용은 `docs/problems/059c-gas-basic.md`에 있다.

## 질문

없음.
