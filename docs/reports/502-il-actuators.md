# 502 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/il_actuators.jl`: `ActuatorIL`과 생성 함수 `SingleActingActuatorIL`,
  `DoubleActingActuatorIL`, `SingleActingRotaryActuatorIL`, `DoubleActingRotaryActuatorIL`.
  `add_component!`가 방 변환기 `name/A` (`name/B`)와 행정 끝 `name/stop`으로 펼친다.
- 단위 시험 `packages/NuriNetwork/test/lib_fluid_systems/il_actuators.jl` 33개.
- 벤치마크 `benchmarks/lib_fluid_systems/il_actuators_fixtures.jl`, `bench_il_actuators.jl` (L1, L2, R1, R2, 36개).
- MATLAB `benchmarks/matlab/simscape_lib_fluid_systems_il_actuators.m` (PC 큐).

## 테스트 결과

기준해와의 상대 오차, rtol 1e-10: L1 DOPRI5 1.5e-11, BDF 9.5e-8, NDF 8.9e-8. L2 1.1e-10, 1.4e-8, 6.7e-8.
R1 6.8e-11, 2.4e-8, 2.4e-8. R2 6.9e-11, 1.8e-9, 1.4e-9. Simscape 기록은 PC 대기다.

## 명세와 다른 점

없음. 문서에 없는 부분은 `docs/tasks/502-il-actuators.md`의 추정 3가지다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| `ActuatorIL{MechanicalTranslational, 1}(; …)` 생성자 정의가 미리 컴파일에서 실패 | 정수 매개변수 별칭에 생성자를 붙일 수 없음 | 이름 있는 생성 함수로 바꿈 | 해결 |
| 행정 끝 강성 1e10 (기본)은 명시 기준해가 너무 느림 | 접촉 진동 주기가 아주 짧음 | 시험 모델은 강성 1e7 (회전 1e5) | 해결 |

## 질문

없음.
