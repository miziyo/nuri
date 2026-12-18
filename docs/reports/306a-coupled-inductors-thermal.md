# 306a 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/coupled_inductors.jl`: `EEMutualInductor`, `ThreeWindingMutualInductor`.
- `packages/NuriNetwork/src/lib_electrical/thermal_models.jl`: `EEThermalResistor`, `CauerThermalModel`, `FosterThermalModel`, `Heatsink`.
- `packages/NuriNetwork/src/lib_electrical/case_registry_306a.jl`: 케이스 파일 type 6개 등록.
- `benchmarks/lib_electrical/coupled_thermal_fixtures.jl`, `bench_coupled_thermal.jl`: 시험 모델 H1~H7.
- `packages/NuriNetwork/test/lib_electrical/coupled_thermal.jl`.

## 테스트 결과

단위 시험 34개 통과. 기준해 상대 오차 (DOPRI5 / BDF): H1 2.1e-11 / 8.7e-10, H2 1.8e-11 / 6.9e-10, H3 6.4e-10 / 1.6e-9,
H4 3.4e-13 / 7.0e-12, H5 2.7e-12 / 1.6e-10, H6 1.1e-9 / 1.3e-9, H7 4.5e-10 / 2.6e-10.

## 명세와 다른 점

- Foster 정상 상태 시작, Cauer의 Foster 계수 변환, 공차·한계·고장이 없다 (docs/tasks/306a).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 열 모델 오차가 rtol 1e-10에서 1e-7 | 절대 온도 300 K가 허용 오차를 정해서 온도 상승 (1 K 안팎)에 비해 오차가 크다 | 열 모델은 rtol 1e-12로 풀고 오차는 온도 상승으로 잰다 | 해결 |
| 사각 핀 자연 대류의 ∂h/∂ΔT가 ΔT = 0에서 무한대 | h에 |ΔT|^{1/6}이 있다 | ΔT ∂h/∂ΔT를 한 식으로 계산해 유한하게 했다 | 해결 |

## 질문

없음
