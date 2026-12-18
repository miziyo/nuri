# 320c 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/battery_hil.jl`: `BatteryHILInterface`, `BatteryActiveInterface`,
  `BatteryPassiveInterface`, `BatteryPassiveBalancingInterface`.
- `case_registry_320c.jl`: 케이스 파일 type `battery_active_interface`, `battery_passive_interface`,
  `battery_passive_balancing_interface`.
- `benchmarks/lib_electrical/battery_hil_fixtures.jl`, `bench_battery_hil.jl`: H1~H3.
- `packages/NuriNetwork/test/lib_electrical/battery_hil.jl`.
- 320a 고침: 표 생성자 `BatteryTable(values, …, name)`이 기본 생성자 (위치 인자 5개)를 덮어써서 미리 컴파일이
  실패했다. 이름을 `battery_table`로 바꿨다.

## 테스트 결과

단위 시험 20개 통과. 닫힌 꼴 상대 오차: DOPRI5 3e-15~7.8e-11, BDF 4e-16~5.9e-9.

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| NuriNetwork 미리 컴파일 중 "Method overwriting" 오류 | 320a 표 생성자와 기본 생성자의 위치 인자 수가 같음 | 바깥 생성자 이름을 `battery_table`로 바꿈 | 해결 |

## 질문

없음
