# 310e 보고서

## 구현한 것

- `synchronous_machines_pm.jl`: `EESynchronousMachine`에 사다리꼴 자속 표 필드, `BLDC`, `bldc_trapezoid_table`.
- `case_registry_310b.jl`: 케이스 파일 type `bldc`.
- `synchronous_machines_fixtures.jl`, `bench_synchronous_machines.jl`: B1~B3.
- `packages/NuriNetwork/test/lib_electrical/synchronous_machines.jl`: BLDC 시험 추가 (합계 33개).

## 테스트 결과

단위 시험 33개 통과. BLDC 기준해 상대 오차: DOPRI5 3.1e-9~5.8e-8, BDF 1.2e-9~2.2e-9. PMSM (M1~M4)은 그대로다.

## 명세와 다른 점

- θ_W 식, 표 이동, 델타 영상 역기전력은 가정이다 (docs/tasks/310e-bldc.md). Simscape 비교로 확인한다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| B2 (델타, 비대칭 표) 기준해와 7e-3 차이 | 델타 영상 전압을 0으로 둠. 역기전력을 뺀 뒤에는 영상 역기전력이 남음 | v_0를 늘 세 권선 전압 평균으로 계산 | 해결 |
| B1·B3 DOPRI5 오차 1.7e-8, 5.8e-8 | 사다리꼴 꺾인 점에서 오차 제어가 꺾임을 놓침 (BDF는 1e-9) | BLDC 한계 1.2e-7 | 받아들임 |

## 질문

없음
