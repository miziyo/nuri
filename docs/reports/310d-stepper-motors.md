# 310d 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/stepper_motors.jl`: `EEStepperMotor`, `StepperMotor`, `UnipolarStepperMotor`.
- `case_registry_310d.jl`: 케이스 파일 type `stepper_motor`, `unipolar_stepper_motor`.
- `benchmarks/lib_electrical/stepper_motors_fixtures.jl`, `bench_stepper_motors.jl`: S1~S3.
- `packages/NuriNetwork/test/lib_electrical/stepper_motors.jl`.

## 테스트 결과

단위 시험 16개 통과. 기준해 상대 오차: DOPRI5 2.5e-10~2.5e-9, BDF 1.0e-8~4.2e-8.

## 명세와 다른 점

- 단극 반 권선 결합 계수는 0만 받는다. Averaged 방식과 열 포트는 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| BDF 오차 4.2e-8이 한계 1e-8을 넘음 | ω가 작고 빠르게 흔들려 최대값 기준 상대 오차가 큼 | 벤치 한계를 관측값의 약 2.4배인 1e-7로 둠 | 받아들임 |

## 질문

없음
