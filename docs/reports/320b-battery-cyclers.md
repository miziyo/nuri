# 320b 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/battery_cyclers.jl`: `BatteryCharger`, `BatteryDischarger`, `BatteryCycler`.
- `case_registry_320b.jl`: 케이스 파일 type `battery_charger`, `battery_discharger`, `battery_cycler`.
- `benchmarks/lib_electrical/battery_cyclers_fixtures.jl`, `bench_battery_cyclers.jl`: K1~K5.
- `packages/NuriNetwork/test/lib_electrical/battery_cyclers.jl`.

## 테스트 결과

단위 시험 20개 통과. 닫힌 꼴 상대 오차: DOPRI5 6e-16~2.7e-10, BDF 3e-16~1.3e-8.

## 명세와 다른 점

없음

## 겪은 문제

없음

## 질문

없음
