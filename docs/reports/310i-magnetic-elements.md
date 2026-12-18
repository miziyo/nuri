# 310i 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/magnetic_elements_ee.jl`: `NonlinearReluctance`, `nonlinear_reluctance_flux`,
  `EddyCurrent`.
- `case_registry_310i.jl`: 케이스 파일 type `nonlinear_reluctance`, `eddy_current`.
- `benchmarks/lib_electrical/magnetic_elements_fixtures.jl`, `bench_magnetic_elements.jl`: R1~R3, E1~E2.
- `packages/NuriNetwork/test/lib_electrical/magnetic_elements.jl`.

## 테스트 결과

단위 시험 19개 통과. 기준해 상대 오차: 릴럭턴스 DOPRI5 4.5e-11~6.0e-9, BDF 1.7e-9~4.8e-9,
맴돌이 BDF 3.0e-9~4.7e-9, DOPRI5 2.4e-7~7.3e-7.

## 명세와 다른 점

- 표 대칭·외삽 규칙은 가정이다. 히스테리시스 선택지가 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 맴돌이 DOPRI5 오차 7.3e-7 | 시간 상수 P G ≈ 1e-6 s로 강성 (BDF는 4.7e-9) | 맴돌이 DOPRI5 한계만 2e-6 | 받아들임 |

## 질문

없음
