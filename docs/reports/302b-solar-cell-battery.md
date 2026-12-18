# 302b 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/energy_sources.jl`: `SolarCell`, `EEBattery`.
- `packages/NuriNetwork/src/lib_electrical/case_registry_302b.jl`: 케이스 파일 type `solar_cell`, `battery_electrical`.
- `benchmarks/lib_electrical/energy_sources_fixtures.jl`, `bench_energy_sources.jl`: 시험 모델 S1, S2, B1, B2.
- `packages/NuriNetwork/test/lib_electrical/energy_sources.jl`.

## 테스트 결과

단위 시험 22개 통과. 기준해 상대 오차 (DOPRI5 / BDF): S1 1.5e-16 / 1.5e-16, S2 9.2e-15 / 9.2e-15,
B1 4.3e-13 / 1.5e-11, B2 3.8e-13 / 2.2e-10.

## 명세와 다른 점

- 열 포트, 배터리 온도·노화 선택지가 없다 (docs/tasks/302b).

## 겪은 문제

없음

## 질문

없음
