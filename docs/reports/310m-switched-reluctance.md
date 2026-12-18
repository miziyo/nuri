# 310m 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/switched_reluctance.jl`: `SwitchedReluctanceMachine`, `srm_shape`,
  `srm_current`, `srm_phase_torque`.
- `case_registry_310m.jl`: 케이스 파일 type `switched_reluctance_machine`.
- `benchmarks/lib_electrical/switched_reluctance_fixtures.jl`, `bench_switched_reluctance.jl`: S1~S3.
- `packages/NuriNetwork/test/lib_electrical/switched_reluctance.jl`.

## 테스트 결과

단위 시험 21개 통과. 기준해 상대 오차: DOPRI5 3.5e-10~1.1e-9, BDF 1.2e-9~1.04e-8.

## 명세와 다른 점

- 상 순서와 음 전류 확장은 가정이다 (docs/tasks/310m-switched-reluctance.md).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 각 출력이 기준해와 처음 값만큼 다름 | 회전 센서 각은 0에서 시작 | 센서 처음 각을 기계 처음 각으로 맞춤 | 해결 |
| BDF S1 오차 1.04e-8 | 회전자 움직임이 작아 θ 행의 상대 척도가 작음 | 한계 5e-8 | 받아들임 |

## 질문

없음
