# 500c 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/gas_moist_air_fittings.jl`: `ElbowG`, `ElbowMA`, `LocalResistanceMA`.
- `fitting_tables.jl`: 엘보 손실 계수 `elbow_loss_coefficient`를 공통 함수로 옮김 (`ElbowIL`도 씀).
- `packages/NuriNetwork/test/lib_fluid_systems/gas_moist_air_fittings.jl`: 단위 시험 3묶음 (30개).
- `benchmarks/lib_fluid_systems/gas_moist_air_fittings_fixtures.jl`, `bench_gas_moist_air_fittings.jl`: 시험 모델 G1, M1과 독립 기준해.
- `benchmarks/matlab/simscape_lib_fluid_systems_gas_moist_air_fittings.m`: Simscape 비교 모델 (PC 큐에 등록).

## 테스트 결과

독립 기준해와의 최대 상대 오차 (DOPRI5, BDF, NDF, rtol 1e-6~1e-10 모두 같음):

| 모델 | 오차 |
|---|---|
| G1 | 4.7e-13 |
| M1 | 1.4e-14 |

두 모델은 상태가 없어 시각마다 대수식만 푼다. G1은 유량 0 근처에서 역류 문턱 항이 두 저장조의 작은 운동 에너지 차를 섞어 반올림보다 조금 크다.
Simscape 비교는 2026-12-18에 PC에서 돌렸다. G1 8.2e-12, M1 5.0e-12 안에서 같다. 자세한 내용은 [문제 기록](../problems/500-fluid-fittings.md)에 있다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 첫 기준해와 오차 2e-3 | 출구 저장조 온도 (290 K)가 입구와 달라 작은 유량에서 대류 문턱 (기체)·열전도 (습공기) 항이 찬 기체를 섞음. 기준해는 전엔탈피 보존만 씀 | 두 저장조 온도를 같게 함 (온도 변화는 운동 에너지만으로 생김) | 해결 |
| 기준해 이분법이 구간 끝에 붙음 | 압력 구간 (p − 5e4)이 큰 유량의 해를 담지 못함 | 구간을 (0.2p, p), 유량 구간을 ±0.1 kg/s로 바꿈 | 해결 |

## 질문

없음.
