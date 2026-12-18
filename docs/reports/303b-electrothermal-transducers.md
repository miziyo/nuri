# 303b 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/electrothermal_transducers.jl`: `ThermalResistiveSensor` (NTC, Switching PTC, RTD), `Thermocouple`, `PeltierDevice`, `StrainGauge`, 열 몸체 조립 도우미.
- `packages/NuriNetwork/src/lib_electrical/case_registry_303b.jl`: 케이스 파일 type 5개 등록.
- `benchmarks/lib_electrical/electrothermal_transducers_fixtures.jl`, `bench_electrothermal_transducers.jl`: 시험 모델 T1~T5.
- `packages/NuriNetwork/test/lib_electrical/electrothermal_transducers.jl`.

## 테스트 결과

`julia --project=. test/run_changed.jl`. 기준해 상대 오차 (rtol 1e-10): T1 8.3e-11 / 3.4e-9, T2 1.3e-8 / 2.2e-8,
T3 1.6e-14 / 7.6e-16, T4 1.5e-11 / 6.4e-10, T5 1.8e-16 (DOPRI5 / BDF).

## 명세와 다른 점

- Thermocouple 열 식의 i² R 항은 0이다 (문서에 R이 없다).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Thermocouple의 Joule 항과 초기 온도 외 열 매개변수를 문서로 확정하지 못했다 | 블록 원본이 암호화되어 있다 | 문서 식대로 두고 Simscape 결과로 확인한다 | 결정 대기 |

## 질문

없음
