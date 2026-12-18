# 308a 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/brushed_motors.jl`: `EEDCMotor`, `ShuntMotor`, `UniversalMotor`, `CompoundMotor`,
  `MachineInertia`와 매개변수 유도 함수.
- `packages/NuriNetwork/src/lib_electrical/case_registry_308a.jl`: 케이스 파일 type `dc_motor`, `shunt_motor`,
  `universal_motor`, `compound_motor`, `machine_inertia`.
- `benchmarks/lib_electrical/brushed_motors_fixtures.jl`, `bench_brushed_motors.jl`: 시험 모델 D1~D7.
- `packages/NuriNetwork/test/lib_electrical/brushed_motors.jl`.

## 테스트 결과

단위 시험 28개 통과. 기준해 상대 오차 (DOPRI5 / BDF): D1 4.0e-11 / 1.5e-9, D2 6.5e-11 / 1.7e-9, D3 2.1e-10 / 5.2e-10,
D4 2.3e-11 / 4.9e-9, D5 9.4e-12 / 5.5e-10, D6 2.6e-11 / 8.7e-10, D7 3.3e-11 / 3.3e-9. 벤치마크 실행 35 s.

## 명세와 다른 점

- 열 포트, 고장, 일부 매개변수화가 없다 (docs/tasks/308a "빠진 선택지").

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Shunt Motor 정격값 유도 결과가 문서 등가 회로 기본값과 1~4% 다르다 | 문서 기본값 두 묶음이 서로 정확히 맞지 않거나 유도 방식이 다름 | 문서 단계대로 유도하고 시험 허용을 5%로 둔다. Simscape 비교에서 확인 | 결정 대기 |
| Compound Motor differential의 상호 인덕턴스 부호가 문서에 없다 | 문서에 식 없음 | 음수로 가정. Simscape 비교에서 확인 | 결정 대기 |

## 질문

없음
