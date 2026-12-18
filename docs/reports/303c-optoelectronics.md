# 303c 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/optoelectronics.jl`: `JunctionDiode` (접합 전압 내부 미지수, pnjlim 걸음 제한), `LightEmittingDiode`, `Photodiode`, `PressureTransducer`.
- `packages/NuriNetwork/src/lib_electrical/case_registry_303c.jl`: 케이스 파일 type 3개 등록.
- `benchmarks/lib_electrical/optoelectronics_fixtures.jl`, `bench_optoelectronics.jl`: 시험 모델 O1~O3.
- `packages/NuriNetwork/test/lib_electrical/optoelectronics.jl`.

## 테스트 결과

`julia --project=. test/run_changed.jl`. 기준해 상대 오차 (rtol 1e-10): O1 2.0e-15, O2 3.1e-13, O3 1.8e-11 / 1.1e-9 (DOPRI5 / BDF).

## 명세와 다른 점

- 접합 용량과 온도 의존성은 304 Diode 작업으로 미뤘다. Simscape 기본값 (고정 용량 20 pF·60 pF)과 비교할 때는 용량을 0으로 둔다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| O1 출력 순서가 기준해와 달랐다 | 회로망 출력은 부품 추가 순서라 LED 출력이 전압 센서보다 먼저다 | 기준해 행 순서를 바꿨다 | 해결 |
| Pressure Transducer 지연의 위치를 문서로 확정하지 못했다 | 문서에 식이 없다 | 측정 압력에 1차 지연을 걸었다. Simscape 결과로 확인한다 | 결정 대기 |

## 질문

없음
