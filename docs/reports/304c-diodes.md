# 304c 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/diodes.jl`: `EEDiode`, `SpiceDiode`, `ee_pnjlim_scale`.
- `packages/NuriNetwork/src/lib_electrical/case_registry_304c.jl`: 케이스 파일 type `diode_electrical`, `spice_diode`.
- `benchmarks/lib_electrical/diodes_fixtures.jl`, `bench_diodes.jl`: 시험 모델 E1~E4.
- `packages/NuriNetwork/test/lib_electrical/diodes.jl`.

## 테스트 결과

`julia --project=. test/run_changed.jl`: 시험 29개, 벤치 16개 통과. 기준해 상대 오차 (rtol 1e-10):
E1 3.5e-15 (모드 바뀜 8), E2 3.2e-15, E3 1.6e-10 / 7.8e-10, E4 4.4e-15.

## 명세와 다른 점

- 전하 동특성, 표 I-V, 열 포트, Electrical Diode 접합 용량, 고장이 없다 (docs/tasks/304c).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| IKF = Inf (SPICE 기본값)가 거부되었다 | 음 아닌 매개변수 검사가 Inf를 막는다 | IKF만 따로 검사해 Inf를 허용했다 | 해결 |

## 질문

없음
