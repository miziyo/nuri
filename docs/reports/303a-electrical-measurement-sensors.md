# 303a 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/measurement_sensors.jl`: 3상 센서 4개, 일률 센서 2개, 단락 조립 도우미.
- `packages/NuriNetwork/src/lib_electrical/case_registry_303a.jl`: 케이스 파일 type 6개 등록.
- `benchmarks/lib_electrical/measurement_sensors_fixtures.jl`, `bench_measurement_sensors.jl`: 시험 모델 M1.
- `packages/NuriNetwork/test/lib_electrical/measurement_sensors.jl`.

## 테스트 결과

`julia --project=. test/run_changed.jl`. M1 기준해 오차 (rtol 1e-10): DOPRI5, BDF 모두 4.0e-16.

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 3상 일률 센서의 출력 정의를 문서만으로 확정하지 못했다 | 블록 원본이 암호화되어 있다 | 순시 P, Q로 구현하고 Simscape 결과로 확인한다 | 결정 대기 |

## 질문

없음
