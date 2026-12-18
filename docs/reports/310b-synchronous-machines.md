# 310b 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/synchronous_machines_pm.jl`: `EESynchronousMachine`, `PMSM`,
  `SynchronousReluctanceMachine`, `synchronous_machine_dq_inductances`.
- `case_registry_310b.jl`: 케이스 파일 type `pmsm`, `synchronous_reluctance_machine`.
- `benchmarks/lib_electrical/synchronous_machines_fixtures.jl`, `bench_synchronous_machines.jl`: M1~M4.
- `packages/NuriNetwork/test/lib_electrical/synchronous_machines.jl`.

## 테스트 결과

단위 시험 22개 통과. 기준해 (abc 좌표 식) 상대 오차: DOPRI5 2.5e-11~5.9e-11, BDF 1.2e-9~6.4e-9.
dq0 부품 식과 따로 쓴 abc 식이 맞으므로 Park 변환, 인덕턴스 관계, 토크 식이 서로 맞다.

## 명세와 다른 점

- 델타 권선 배치와 처음 조건 방식은 가정이다 (docs/tasks/310b-synchronous-machines.md). Simscape 비교로 확인한다.
- PMSM Lm 기본값을 −2e-5 H로 썼다 (문서 값 −2e-4 H는 L_d < 0).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 각속도 부호가 반대 | `ee_stamp_rotor!` 인자 순서는 (C, R)인데 (R, C)로 넘김 | 인자 순서 고침 | 해결 |

## 질문

없음
