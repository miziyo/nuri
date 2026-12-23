# 작업 505i: Hydraulics (SH) Pumps and Motors 10종

작업 폴더 lib_fluid_systems. 블록: sh_lib/Pumps and Motors의 10개 (R2026a에는 10개다).
원본은 .sscp다. 식은 PC Simscape 탐침에서 찾았다 ([505i 탐침 보고](../reports/505i-sh-pumps-motors-probe.md)).
결과는 [505i 보고](../reports/505i-sh-pumps-motors.md).

## 파일

- packages/NuriNetwork/src/lib_fluid_systems/sh_pumps_motors.jl: 블록 10종과 식 함수.
- packages/NuriNetwork/test/lib_fluid_systems/sh_pumps_motors.jl: 정적 탐침 식, 동적 기록 9개 회로망, 케이스 파일.
- 케이스 파일 type: hydraulic_fixed_displacement_pump, hydraulic_fixed_displacement_motor,
  hydraulic_variable_displacement_pump, hydraulic_variable_displacement_motor, hydraulic_pressure_compensated_pump,
  hydraulic_centrifugal_pump, hydraulic_jet_pump, hydraulic_swash_plate, hydraulic_porting_plate_orifice,
  hydraulic_angle_sensor.

## 블록과 포트

유압 분야라 압력은 계기 압력, 흐름량은 부피 유량 [m³/s]다. 밀도와 점성은 연결 묶음의 `CustomHydraulicFluid` 상수다.
축 포트는 S 하나이고 기준은 접지다 (IL 판은 R, C 둘).

| Nuri 타입 | Simscape 블록 | 포트 | 입력·출력 |
|---|---|---|---|
| HydraulicFixedDisplacementPump | Fixed-Displacement Pump | P, T, S | |
| HydraulicFixedDisplacementMotor | Fixed-Displacement Motor | A, B, S | |
| HydraulicVariableDisplacementPump | Variable-Displacement Pump | P, T, S | 입력 C [m] |
| HydraulicVariableDisplacementMotor | Variable-Displacement Motor | A, B, S | 입력 C [m] |
| HydraulicPressureCompensatedPump | Variable-Displacement Pressure-Compensated Pump | P, T, S | |
| HydraulicCentrifugalPump | Centrifugal Pump | P, T, S | 내부 미지수 q |
| HydraulicJetPump | Jet Pump | A, S, P | 내부 미지수 p_N |
| HydraulicSwashPlate | Swash Plate | A, P, S | 상태 θ, x, 내부 미지수 F_P |
| HydraulicPortingPlateOrifice | Porting Plate Variable Orifice | A, B | 입력 G [rad] |
| HydraulicAngleSensor | Angle Sensor | W | 상태 θ, 출력 mod(θ, 2π) |

## 식

식은 각 타입의 docstring과 탐침 보고서와 같다. IL 판과 다른 점:

- 용량 기계: 해석 누설에 점성 배율 (ρ_nom ν_nom)/(ρν), 마찰은 압력 계수 k_p를 직접 준다. 손실 표 방식은 고정 용량도
  tanh를 곱하지 않는다. 가변 용량은 제어 위치 C를 받고 D는 0을 지날 때 −D_th에서 +D_th로 뛴다.
- 압력 보상 펌프: 용량이 직선으로 0까지 준다. 토크 = D Δp η_v/η_tot.
- 원심 펌프: 다항식 압력 곡선과 곡선 밖 누설 저항 직선, 1-D 표 (상사 법칙), 2-D 표 (쌍삼차 수정 Akima).
- 제트 펌프: 층류 매끈 함수와 압력 하한이 없다. 구동 유량은 바닥값 (10 Pa)에 머문다.
- 사판: F_A의 오프셋 항 부호가 IL과 반대다 (일률이 보존되지 않음, Simscape와 같게 둠).
- 포트판: 전이 슬롯 (닫히는 폭 0.01 rad 고정), W = d/R, 매끈 함수 없음.

## 추정과 수치 처리

- 제트 펌프 흡입 유량의 s(e)√|e|는 |e| < 1 Pa에서 e로 바꾼다 (Newton 수렴용, Simscape는 그대로).
- 원심 2-D 표 수정 Akima의 표 밖 직선 외삽: 표 끝 점의 값, 기울기, 모서리 밖은 혼합 기울기 항까지 더한 꼴
  (Simscape 표 밖 97점과 1e-15로 맞음).
- 경고·오류 선택지 (quadrant_check, octant_check, pressure_check)는 없다.
