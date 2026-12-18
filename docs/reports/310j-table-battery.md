# 310j 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/table_battery.jl`: `TableBattery`, `table_battery_value`,
  `table_battery_series_resistance_Ohm`.
- `case_registry_310j.jl`: 케이스 파일 type `table_battery`.
- `benchmarks/lib_electrical/table_battery_fixtures.jl`, `bench_table_battery.jl`: T1~T3.
- `packages/NuriNetwork/test/lib_electrical/table_battery.jl`.

## 테스트 결과

단위 시험 26개 통과. 기준해 상대 오차: T1 6.6e-11~7.8e-11, T2 2.5e-11 (DOPRI5)~2.9e-10 (BDF), T3 1.2e-11~1.8e-11.

## 명세와 다른 점

- 자가 방전 위치, 처음 값, 온도 처리는 가정이다 (docs/tasks/310j-table-battery.md).
- 열 포트, 노화 선택지는 없다 (lane 문서 "남은 선택지").

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 온도 점을 주면 숫자 벡터 R₀ 기본값이 행렬 검사에서 막힘 | 모든 표를 (SOC × 온도) 행렬로 요구함 | 숫자 벡터 표는 온도와 상관없는 표로 받음 | 해결 |

## 질문

없음
