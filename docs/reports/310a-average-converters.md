# 310a 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/average_converters.jl`: `AverageValueDCDCConverter`, `dcdc_voltage_ratio`,
  `AverageValueRectifier`, `AverageValueInverter`.
- `case_registry_310a.jl`: 케이스 파일 type `average_value_dcdc_converter`, `average_value_rectifier`,
  `average_value_inverter`.
- `benchmarks/lib_electrical/average_converters_fixtures.jl`, `bench_average_converters.jl`: D1~D4, R1, I1~I2.
- `packages/NuriNetwork/test/lib_electrical/average_converters.jl`.

## 테스트 결과

단위 시험 25개 통과. 기준해 상대 오차는 모든 경우 DOPRI5·BDF 모두 7e-16 이하 (대수식).

## 명세와 다른 점

- 효율 (손실) 식과 꺼짐 상태는 가정이다 (docs/tasks/310a-average-converters.md). Simscape 비교로 확인한다.
- DC-DC Average value 구현 (LC 동특성)이 없다. Average-Value Chopper는 문서 표의 전류 부호 칸을 읽을 수 없어 미룬다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 전류·전압 기준 DC-DC가 t = 0에서 "singular" | Newton 시작점 v₁ = 0 V에서 v₂ i₂/v₁가 무한대 | 나누는 전압을 1e-6 V로 자름 | 해결 |

## 질문

없음
