# 409 보고서

## 구현한 것

- `src/lib_fluid_valves/remote_control_valves.jl`: `HydraulicRemoteControlValveH`.
- `src/lib_fluid_valves/valve_forces.jl`: `ValveHydraulicForceH`, `SpoolOrificeHydraulicForceH`.
- `src/lib_fluid_valves/servo_valve_actuators.jl`: `ValveActuatorH`, `ProportionalServoValveActuatorH`.
- `src/lib_fluid_valves/position_valve_actuators.jl`: `PositionValveActuator` (NuriSystem 신호 블록),
  `TwoPositionValveActuator`, `ThreePositionValveActuator`, `MultipositionValveActuator`.
- `src/lib_fluid_valves/servo_cylinders.jl`: `ServoCylinder`, `DoubleActingServoCylinderH`,
  `DoubleActingServoValveActuatorIL`.
- 409a: H 오리피스·방향·유량·압력·카트리지·보상 밸브에 `laminar_spec`, `laminar_pressure_ratio`를 더하고
  기본값을 Simscape 매개변수표로 바꿈.
- 시험: `hydraulic_valve_extras_409.jl`, `simscape_reference_409.jl`, `actuators_409.jl`, `servo_cylinders_409.jl`.

## 테스트 결과

- 밸브 단위 시험 파일 18개 통과. Simscape R2026a 값과 오리피스 6자리, 원격 제어 밸브 1e-5, 유동력·밸브 힘 1e-6,
  작동기 2e-5, 서보 실린더 2e-6 (H)·2e-5 (IL) 안에서 맞음.

## 명세와 다른 점

- 위치 작동기는 사건에서 상태를 다시 맞춰야 해서 망 부품이 아니라 NuriSystem 블록으로 만들었다.
- Double-Acting Servo Valve Actuator (IL)는 동적 압축성 (Simscape 기본 끔)과 정지의 매끄러운 전이 구간 (0.1 mm)을
  넣지 않았다. 정지 안 값은 아직 Simscape와 대조하지 않았다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| H 밸브 유량이 Simscape와 작은 Δp에서 다름 | H 기본 층류 전이가 압력비 방식인데 레이놀즈 방식만 씀 | 두 방식을 넣고 압력비를 기본으로 | 해결 |
| 유동력 부호가 반대 | 문서 식에 부호가 흐림 | Simscape 값으로 F = −ε ρ q²/A cos θ 확인 | 해결 |
| 2위치 작동기가 계단 입력에 움직이지 않음 | 계단 사건에서 감시 함수가 0을 지나지 않음 | `after_events!`로 사건 뒤 입력과 켬 표시 비교 | 해결 |
| 3위치에서 A 끔과 B 켬이 같은 순간 | 처음에 가운데를 거치는 한 운동으로 봄 | Simscape 값으로 두 독립 운동의 차 x_A − x_B 확인 | 해결 |
| H 기본 유체가 Simscape와 다름 | 공통 `HydraulicFluid()` 기본은 850 kg/m³, Simscape는 Skydrol LD-4 60 °C (961.87 kg/m³, 7.128e-6 m²/s) | 대조 시험은 유체를 바꿔서 씀 | 결정 대기 (공통 파일) |

## 질문

- 공통 유압 유체 기본값을 Simscape 기본 (Skydrol LD-4 60 °C)으로 바꿀지 (작업 폴더 밖 공통 파일).
