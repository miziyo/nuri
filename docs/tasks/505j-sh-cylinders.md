# 작업 505j: Hydraulics (SH) 실린더 10종, 축압기 2종, 저장조

작업 폴더 lib_fluid_systems. 블록: sh_lib/Hydraulic Cylinders 10개, Accumulators 2개, Hydraulic Utilities의 Reservoir.
원본은 .sscp다. 식과 내부 구성은 PC Simscape 탐침에서 찾았다 ([505j 탐침 보고](../reports/505j-sh-cylinders-probe.md)).
결과는 [505j 보고](../reports/505j-sh-cylinders.md).

## 파일

- packages/NuriNetwork/src/lib_fluid_systems/sh_cylinders.jl: 블록 13종과 식 함수.
- packages/NuriNetwork/test/lib_fluid_systems/sh_cylinders.jl: 식 탐침, 속도 강제 회로, 동적 기록 9개 회로망, 케이스 파일.
- 케이스 파일 type: hydraulic_single_acting_cylinder, hydraulic_double_acting_cylinder,
  hydraulic_single_acting_rotary_actuator, hydraulic_double_acting_rotary_actuator, hydraulic_gas_actuator,
  hydraulic_single_acting_simple_cylinder, hydraulic_double_acting_simple_cylinder, hydraulic_cylinder_cushion,
  hydraulic_cylinder_friction, hydraulic_rotating_cylinder_force, hydraulic_gas_charged_accumulator,
  hydraulic_spring_loaded_accumulator, hydraulic_reservoir.

## 블록과 포트

유압 분야라 압력은 계기 압력, 흐름량은 부피 유량 [m³/s]다.

| Nuri 이름 | Simscape 블록 | 포트 | 구성, 상태, 출력 |
|---|---|---|---|
| HydraulicSingleActingCylinder | Single-Acting Hydraulic Cylinder | A, R, C | 변환기 + 정지 장치 + 센서 `name/sensor` (v, x) |
| HydraulicDoubleActingCylinder | Double-Acting Hydraulic Cylinder | A, B, R, C | 변환기 2 + 정지 장치 |
| HydraulicSingleActingRotaryActuator | Single-Acting Rotary Actuator | A, S | 회전 변환기 + 정지 장치 + 누설 (A → 대기) |
| HydraulicDoubleActingRotaryActuator | Double-Acting Rotary Actuator | A, B, S | 회전 변환기 2 + 정지 장치 + 누설 (A → B) |
| HydraulicGasActuator | Double-Acting Actuator (H-G) | A, B, R, C, H | 유압 변환기 + 기체 변환기 + 정지 장치 + 센서 (p_out) |
| HydraulicSingleActingSimpleCylinder | Single-Acting Hydraulic Cylinder (Simple) | A, R, C | 상태 x, 출력 x |
| HydraulicDoubleActingSimpleCylinder | Double-Acting Hydraulic Cylinder (Simple) | A, B, R, C | 상태 x |
| HydraulicCylinderCushion | Cylinder Cushion | A, B, R, C | 상태 x |
| HydraulicCylinderFriction | Cylinder Friction | A, B, R, C | |
| HydraulicRotatingCylinderForce | Centrifugal Force in Rotating Cylinder | R, C | 입력 W [rad/s] |
| HydraulicGasChargedAccumulator | Gas-Charged Accumulator | A | 상태 V, 내부 미지수 q |
| HydraulicSpringLoadedAccumulator | Spring-Loaded Accumulator | A | 상태 V, 내부 미지수 q |
| HydraulicReservoir | Reservoir | P, R | 상태 V, 내부 미지수 q_P, 출력 V |

앞의 다섯은 생성 함수다. `add_component!`가 `name/A`, `name/B`, `name/stop`, `name/leak`, `name/sensor`로 펼친다.
회전 작동기의 축 기준은 접지다. 방 변환기는 Foundation `TranslationalHydroMechanicalConverter`,
`RotationalHydroMechanicalConverter` (압축성 켬, ρ/ρ₀는 `hydraulic_density_ratio`)이고, 회전 작동기는 시작 압력 0이다.

## 식

식은 각 타입의 docstring과 탐침 보고서와 같다. IL 판과 다른 점:

- 완전한 실린더, 회전 작동기: 부피 유량과 밀도 비를 쓴다. 환경 압력 매개변수, 반발 계수 방식이 없다. 회전 작동기는 선형 누설이 있다.
- 단순 실린더: 압축성과 사체적이 없다. 정지 힘은 침투 × 침투 속도 × K_p다.
- 쿠션: 층류 경계는 압력비 0.999 (임계 Reynolds 수 매개변수는 결과에 영향이 없어 두지 않음). 플런저가 힘과 유량을 낸다.
  가변 오리피스 표는 방향과 관계없이 x로 읽는다 (방향 `:negative`이면 표의 위치를 음수로 준다).
- 마찰: 지수 식과 저속 직선 구간 (모서리가 있음).
- 원심력: ρ는 매개변수다. 액체 포트가 없다.
- 축압기: 액체 압축성이 없고, 정지 항에 감쇠 K_d가 있다.
- 저장조: 돌아오는 관 손실은 505h 국부 저항 식 (Re_cr = 15)이다.

## 추정과 수치 처리

- 정지 장치는 Foundation Hard Stop을 그대로 쓴다. 처음에는 행정 끝 (시작 위치 0)에서 시작한 피스톤이 접촉 모드에 남아
  반대쪽 끝의 진입을 놓쳤다 (동적 모델 3에서 x 0.115, Simscape 0.102). 작업 폴더 안 감싸개 (SHHardStop)로 우회했다가,
  공통 고침 (PR 271, `crosses_from_rest`) 뒤에 감싸개를 없앴다. Simscape 비교 결과는 같다.
  힘 차이는 k·1e-12 이하다. 같은 문제가 IL 작동기 (502)에도 있을 수 있다 (공통 사건 처리 확인 거리).
- 가스 축압기는 V ≥ V_T이면 `ConvergenceError`를 던진다 (Simscape는 시뮬레이션을 멈춘다).
- 위치 입력 방식 (`displacement_spec` = InputSignal)은 만들지 않았다.
