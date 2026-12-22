# 214 Driveline 케이스 파일 (CLI) 등록

작업 폴더 부품을 케이스 파일 `type`으로 쓸 수 있게 `register_network_component!`로 등록한다
(`packages/NuriNetwork/src/lib_driveline/case_registry.jl`, 공통 표 `NETWORK_COMPONENT_TYPES`는 고치지 않는다).

- 키는 Simscape 내부 매개변수 이름이다 (PC `local/ssc/driveline_cli_params.csv`, 2026-12-22). 값은 SI 단위로
  쓴다. Simscape 대화창 단위가 mm, kW, rpm, deg여도 케이스 값은 키워드 이름의 단위 (m, W, rad/s, rad)를 따른다.
  예외는 키워드 이름에 단위가 적힌 경우다 (`wrap_angle_deg`, `speed_band_rpm`, `pressure_values_bar` 등).
- 선택 문자열 (예: `belt_direction = "same"`)은 Nuri의 Symbol 값 이름을 쓴다 (Simscape 열거 이름이 아니다).
- 등록한 type 50개: 비선형·가변 스프링·감쇠기 8, Torsional Spring-Damper, Shock Absorber, Air Spring, 사인 원천 4,
  일률 센서 2, Transmission, Variable Ratio Transmission, Universal Joint, Torque Converter (두 모드), Flexible Shaft,
  Limited-Slip Differential, Chain Drive, Belt Drive, Belt Pulley, Cable, Rope Drum, Rod, Variable Inertia,
  Variable Mass, Unbalanced Load, Rolling Resistance, Road Profile, Longitudinal Vehicle, Vehicle Body, Three-Axle
  Vehicle Body, Generic Engine, Motor & Drive, Battery (System-Level) (`battery_system_level`), Crankshaft, Piston,
  Piston Engine, Air Intake, Exhaust Manifold Thermal, Ignition Trigger, Bearing, Wind Turbine, Aerodynamic
  Propeller, Marine Propeller.

## 등록하지 않은 것

- 변속기 7종 (생성 함수가 회로망을 만든다), SI Combustion Cylinder와 Spark Ignition Engine (NuriSystem 블록),
  잡음 원천 4 (분포 매개변수가 Simscape 표에 없다), 타이어 (곡선 객체), 표 곡선 스프링·감쇠기.
  필요하면 케이스 파일 블록 type으로 따로 만든다.

## 시험

- `test/lib_driveline/case_registry.jl`: 50개 기본값 생성, Simscape 키 대응, 케이스 회로망 경로, 모르는 키 오류.
