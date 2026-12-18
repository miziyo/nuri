# 320a 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/battery_equivalent_circuit.jl`: `BatteryTable`, `battery_lookup`,
  `BatteryEquivalentCircuit`, `battery_capacity_C`, `battery_resistance`, `battery_open_circuit_voltage`,
  `battery_heat_generation_W`.
- `case_registry_320a.jl`: 케이스 파일 type `battery_equivalent_circuit`.
- `benchmarks/lib_electrical/battery_equivalent_circuit_fixtures.jl`, `bench_battery_equivalent_circuit.jl`: E1~E3.
- `packages/NuriNetwork/test/lib_electrical/battery_equivalent_circuit.jl`.

## 테스트 결과

단위 시험 27개 통과. 기준해 상대 오차: E1 6.3e-11~1.5e-10, E2 7.8e-13~1.2e-10, E3 9.8e-10~4.9e-9.

## 명세와 다른 점

- 높이 분포 열 모델, 노화, 고장, 보외 Error는 아직 없다 (docs/lanes/lib_electrical.md 남은 선택지).
- 사이클 수 N 상태는 노화에만 쓰이므로 두지 않았다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| ee_lib처럼 원본을 그대로 볼 수 없음 | 원본은 저작권 코드라 옮기지 않음 | PC에서 수학 명세로 옮겨 받아 구현 | 해결 |

## 질문

없음
