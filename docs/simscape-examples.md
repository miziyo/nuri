# Simscape 공식 예제를 Nuri로 풀기 (2026-12-25)

- **목표 (사용자, 2026-12-24):** 다른 1D 툴의 기본 튜토리얼을 Nuri가 모두 풀 수 있어야 한다. 안 되는 것은 차례로 채운다.
- 예제는 MATLAB R2026a의 것이다. 이름은 MathWorks의 모델 이름이다.
- **"기본"의 기준:** Simscape 제품의 예제 가운데 추가 제품 (Simscape Electrical, Driveline, Fluids, Battery, HDL Coder 등) 없이 열리는
  모델 128개. 추가 제품의 예제는 그다음에 한다. 이 기준은 사용자가 정한 것이 아니다.
- 뺀 것: 모델을 열거나 풀 수 없어 정답 값이 없는 것 (등가 회로 설명 그림, `RankineCycleSteamTurbine`, `TranscriticalRefrigerationCycle` 등).
- **"맞음"은 모델 전체를 풀어 Simscape와 견준 열의 차이가 모두 1e-4보다 작다는 뜻이다.** 차이는 그 열의 변화 폭에 대한 비다.
- "견준 열"은 견준 열의 수 / Simscape 자료의 열 수다. 견주는 것은 포트의 전압, 속도, 위치, 압력, 온도와 그래프 (Scope)의 신호다.
  부품 안의 전류, 힘 같은 나머지 열은 아직 견주지 않는다.
  정답은 Simscape를 엄격한 허용 오차 (대개 1e-9)로 푼 값 401개 시각이다.
- 값이 뛰는 순간에는 두 툴이 뛰기 앞과 뒤의 값을 적을 수 있다. 그런 점은 빼고 수를 "뺀 사건 점"에 적는다 (열마다 가장 많은 수).
- MathWorks의 모델, 회로 자료, 정답 값은 저장소에 두지 않는다. 옮기는 도구는 `benchmarks/simscape_examples/`에 있다.
- 차이를 나누는 크기는 그 열의 변화 폭이다. 변화 폭이 값에 견주어 아주 작으면 값의 1e-5배로 나눈다. 정답을 푼 허용 오차가 1e-9라서
  그보다 작은 차이는 뜻이 없기 때문이다.
- 예제가 직접 만든 `.ssc` 부품은 파일을 읽어 Nuri의 식 부품 (`equation_component`)으로 옮긴다. 이런 예제에서는 신호 블록, 센서,
  조절 원천도 Simscape 라이브러리의 `.ssc` 식으로 옮긴다. 그래서 이 예제들은 Nuri의 식 부품과 풀이를 검증하고, Nuri의 센서와
  신호 블록은 검증하지 않는다. 라이브러리의 `.ssc` 폴더를 환경 변수 `SIMSCAPE_LIBRARY`로 주어야 한다. 저장소에는 없다.
- 보고서: `docs/reports/223-simscape-examples.md`, `docs/reports/228-simscape-custom-components.md`,
  `docs/reports/235-sampled-blocks-and-relay.md`, `docs/reports/236-input-steps-and-couplers.md`,
  `docs/reports/237-moist-air-systems-and-linear-differences.md`, `docs/reports/238-varying-constraints.md`,
  `docs/reports/243-equation-delays-and-modes.md`, `docs/reports/245-driveline-examples.md`.

Driveline의 표는 "Driveline 예제" 절에 따로 있다. 이어서 하는 법은 맨 아래 "인수인계" 절에 있다.

| 상태 | 추가 제품 없음 (128개) | Driveline (76개) |
|---|---|---|
| 맞음 | 117 | 47 |
| 풀리지만 다름 | 10 | 2 |
| 아직 풀지 못함 | 1 | 27 |

## 기본 예제를 다시 풀 때 (2026-12-27)

[재검증 기록](reports/236-example-replay.md)에 원래 입력으로 164개를 실행한 결과, 서로 다른 두 실행 방법과 재추출 절차를 적었다.

- 아래 표의 `NonlinearInductor`, `CircuitBreakerWithProbeBlock`, `OpAmpCircuitDifferentiator`, `SimpleMotorArmatureWindingFault`는 신호를 회로와 함께 풀 때의 열 수다. 기본 경로의 열을 모두 포함한다. 이 네 예제에서 두 경로를 모두 확인하려면 `julia --project=. benchmarks/simscape_examples/check_signal_columns.jl <기본 예제 폴더>`를 실행한다.
- `BuildingVentilation`의 방마다 바깥 벽 두 면, 바닥과 지붕의 넓이를 초기 크기에서 구한다. 이 예제의 최대 상대 차이는 급변점 처리 전 약 1.0, 처리 후 4.9671e-6 이내다.
- `LithiumPackThermalRunaway`의 빈 이름이 겹치는 옛 넷리스트는 새 추출기로 **다른 폴더에 다시 뽑아야 한다**. 기존 자료에서 신호의 순서를 추정하지 않는다. 물리 블록의 이름도 겹치면 `.netlist.txt`, `.ship.csv`, `.ref.csv`를 같은 실행에서 다시 만든다. 수정한 입력으로 26/115열을 비교했고 연결되지 않은 입력을 0으로 둔 경고 43건이 있다. 나머지 89열과 이 가정의 영향은 추가 확인이 필요하다.

## 맞음

| 예제 | 가장 큰 차이 | 견준 열 | 뺀 사건 점 |
|---|---|---|---|
| Actuation Circuit with Custom Pneumatic Components (`ActuationCircuitWithCustomPneumaticComponents`) | 1.2e-05 | 47/59 |  |
| Aircraft Environmental Control System (`AircraftEnvironmentalControlSystem`) | 5.2e-05 | 96/297 |  |
| Discrete-Time PWM Voltage Source (`AsynchronousPWMVoltageSource`) | 9.9e-13 | 9/78 |  |
| Ball on a Slope (`BallOnSlope`) | 1.7e-07 | 27/52 |  |
| Battery Cell with Custom Electrochemical Domain (`BatteryCellWithCustomElectrochemicalDomain`) | 9.3e-07 | 40/46 |  |
| Brayton Cycle (Gas Turbine) with Custom Components (`BraytonCycleGasTurbineWithCustomComponents`) | 1.9e-07 | 103/209 |  |
| Building Ventilation (`BuildingVentilation`) | 5.0e-06 | 61/116 | 2 |
| Calculating Pi Using Colliding Masses (`CalculatingPiUsingCollidingMasses`) | 1.9e-08 | 8/40 |  |
| Camshaft (`Camshaft`) | 6.6e-07 | 116/207 |  |
| Cascaded RC Circuit in Simulink and Simscape (`CascadedRCCircuitInSimulinkAndSimscape`) | 2.4e-07 | 10/34 |  |
| Cavitation Cycle (`CavitationCycle`) | 2.2e-05 | 10/46 |  |
| Cavitation in Two-Phase Fluid (`CavitationInTwoPhaseFluid`) | 2.0e-05 | 28/89 |  |
| Choked Flow in Gas Orifice (`ChokedFlowInGasOrifice`) | 3.3e-10 | 17/42 |  |
| Circuit Breaker (`CircuitBreaker`) | 1.5e-07 | 16/43 | 1 |
| Circuit Breaker with Probe Block (`CircuitBreakerWithProbeBlock`) | 1.5e-07 | 15/33 | 1 |
|  (`ClosedLoopCompressibility`) | 6.1e-06 | 22/63 |  |
| A Comparison of the Mutual Inductor and Ideal Transformer Library Blocks (`CompareCircuits`) | 2.4e-07 | 58/198 |  |
| Configuring Angle-Dependent Behavior in the Angle-Based Rotational Domain (`ConfiguringAngleDependentBrakeIrregularity`) | 5.2e-05 | 41/106 | 1 |
| Gravity and Friction in the Position-Based Translational Domain (`ConfiguringGravityFrictionHorizontalRail`) | 5.6e-07 | 4/21 |  |
| Gravity and Friction in the Position-Based Translational Domain (`ConfiguringGravityFrictionInclinedPlane`) | 6.1e-09 | 4/21 |  |
| Gravity and Friction in the Position-Based Translational Domain (`ConfiguringGravityFrictionVerticalRail`) | 9.8e-06 | 8/27 |  |
| Hard Stops in the Position-Based Translational Domain (`ConfiguringHardStopsBallBouncingBetweenWalls`) | 4.2e-05 | 36/67 |  |
| Hard Stops in the Position-Based Translational Domain (`ConfiguringHardStopsBallBouncingOnGround`) | 8.0e-05 | 16/37 | 7 |
| Hard Stops in the Position-Based Translational Domain (`ConfiguringHardStopsCableBetweenMasses`) | 1.3e-05 | 31/58 | 1 |
| Cooling Plate with Channels (`CoolingPlateWithChannels`) | 1.7e-06 | 12/44 |  |
| Discrete-Time PWM Voltage Source (`DiscreteTimePWMVoltageSource`) | 9.9e-13 | 9/56 |  |
| Double Mass-Spring-Damper in Simulink and Simscape (`DoubleMassSpringDamperInSimulinkAndSimscape`) | 8.6e-07 | 10/43 |  |
| Electrical Transformer (`ElectricalTransformer`) | 1.1e-06 | 26/78 |  |
| Entrained Air Effects (`EntrainedAirEffects`) | 3.3e-05 | 11/51 |  |
| Fanno Flow Gas Pipe Validation (`FannoFlowGasPipeValidation`) | 1.6e-06 | 30/67 |  |
| Fanno Flow Gas Pipe Validation (`FannoFlowGasPipeValidationSegmented`) | 1.2e-06 | 54/147 |  |
| Op-Amp Circuit - Noninverting Amplifier (`FiniteGainOpAmp`) | 1.5e-12 | 13/46 |  |
| Fluid Vaporization in Pipe (`FluidVaporizationInPipe`) | 3.6e-05 | 22/60 |  |
| Full-Wave Bridge Rectifier (`FullWaveBridgeRectifier`) | 4.9e-08 | 16/49 |  |
| Heat Conduction Through Iron Rod (`HeatConductionThroughInsulatedIronRod`) | 5.2e-13 | 6/16 |  |
| Heat Conduction Through Iron Rod (`HeatConductionThroughIronRodLumped`) | 1.0e-06 | 16/31 |  |
| Heat Conduction Through Iron Rod (`HeatConductionThroughIronRodSegmented`) | 9.4e-07 | 80/163 |  |
| Heat Conduction Through Iron Rod (`HeatConvectionFromIronRod`) | 2.3e-12 | 7/13 |  |
| Heat Sink Using PS State-Space Block (`HeatSinkUsingPSStateSpaceBlock`) | 3.5e-07 | 20/123 |  |
| House Heating System (`HouseHeatingSystem`) | 8.3e-05 | 34/79 |  |
| Hydraulic Actuator Configured for HIL Testing (`HydraulicActuatorConfiguredForHILTesting`) | 8.6e-05 | 22/110 | 7 |
| Hydraulic Actuator Configured for HIL Testing (`HydraulicActuatorConfiguredForHILTestingH`) | 8.5e-05 | 17/76 | 6 |
| Hydraulic Actuator with Analog Position Controller (`HydraulicActuatorWithAnalogControl`) | 8.8e-07 | 10/46 |  |
| Hydraulic Actuator with Analog Position Controller (`HydraulicActuatorWithAnalogControlH`) | 1.1e-06 | 10/46 |  |
| Hydraulic Actuator with Analog Position Controller and Dashboard Blocks (`HydraulicActuatorWithAnalogControlWithDashboard`) | 1.3e-06 | 12/54 |  |
| Hydraulic Actuator with Analog Position Controller and Dashboard Blocks (`HydraulicActuatorWithAnalogControlWithDashboardH`) | 3.7e-06 | 12/52 |  |
| Hydraulic Actuator Configured for HIL Testing (`HydraulicActuatorWithDigitalPositionController`) | 6.7e-05 | 23/113 |  |
| Hydraulic Actuator Configured for HIL Testing (`HydraulicActuatorWithDigitalPositionControllerH`) | 6.6e-05 | 18/85 |  |
| Hydraulic Fluid Warming Due to Losses (`HydraulicFluidWarmingDueToLosses`) | 4.6e-06 | 16/45 |  |
| Interfacing Angle-Based Rotational and Position-Based Translational Networks (`InterfacingRotationalAndTranslationalCarOnSlope`) | 6.4e-07 | 64/130 |  |
| Interpreting Angle in the Angle-Based Rotational Domain (`InterpretingAngleDiscsOnCompliantShaft`) | 2.7e-06 | 20/41 |  |
| Interpreting Angle in the Angle-Based Rotational Domain (`InterpretingAngleFreeDiscs`) | 1.1e-11 | 20/32 |  |
| Interpreting Angle in the Angle-Based Rotational Domain (`InterpretingAnglePendulum`) | 3.1e-07 | 14/31 |  |
| Force Flow in the Position-Based Translational Domain (`InterpretingForceFlowActuation`) | 1.0e-06 | 22/66 |  |
| Force Flow in the Position-Based Translational Domain (`InterpretingForceFlowBasicSystems`) | 2.0e-06 | 12/38 | 1 |
| Force Flow in the Position-Based Translational Domain (`InterpretingForceFlowRod`) | 2.2e-07 | 61/122 |  |
| Force Flow in the Position-Based Translational Domain (`InterpretingForceFlowSprings`) | 1.0e-06 | 16/64 |  |
| Interpreting Torque in the Angle-Based Rotational Domain (`InterpretingTorqueInertias`) | 1.3e-06 | 12/25 |  |
| Interpreting Torque in the Angle-Based Rotational Domain (`InterpretingTorqueSprings`) | 1.0e-06 | 16/64 |  |
| Lead-Acid Battery (`LeadAcidBattery`) | 1.3e-05 | 63/85 |  |
| Lead-Acid Battery with Dashboard Blocks (`LeadAcidBatteryWithDashboardBlocks`) | 1.3e-05 | 63/85 |  |
| Linkage Mechanism (`LinkageMechanism`) | 9.4e-07 | 21/84 |  |
| Lithium Battery Cell - One RC-Branch Equivalent Circuit (`LithiumBatteryCellOneRCBranchEquivalentCircuit`) | 1.4e-06 | 59/73 |  |
| Lithium Battery Cell - Two RC-Branch Equivalent Circuit (`LithiumBatteryCellTwoRCBranchEquivalentCircuit`) | 1.2e-05 | 75/93 |  |
| Lithium-Ion Battery Pack with Fault (`LithiumIonBatteryPackWithFault`) | 2.2e-06 | 52/58 |  |
| Lithium-Ion Battery Pack with Fault Using Arrays (`LithiumIonBatteryPackWithFaultUsingArrays`) | 8.6e-07 | 7/72 |  |
| Lithium Pack Thermal Runaway (`LithiumPackThermalRunaway`) | 3.25e-07 | 26/115 |  |
| Mask Workspace Variable in Variant Connector Block (`MaskWorkspaceVariableInVariantConnectorBlock`) | 0.0e+00 | 7/20 |  |
| Mass on Cart Using an Ideal Hard Stop (`MassOnCartUsingAnIdealHardStop`) | 3.1e-07 | 16/33 |  |
| Mass-Spring-Damper in Simulink and Simscape (`MassSpringDamperInSimulinkAndSimscape`) | 8.2e-07 | 6/22 |  |
| Mass-Spring-Damper with Controller (`MassSpringDamperWithController`) | 6.4e-08 | 5/25 |  |
| Mechanical Rotational System with Stick-Slip Motion (`MechanicalRotationalSystemWithStickSlipMotion`) | 7.7e-05 | 10/43 |  |
| Mechanical System with Translational Friction (`MechanicalSystemWithTranslationalFriction`) | 2.2e-07 | 9/42 |  |
| Mechanical System with Translational Hard Stop (`MechanicalSystemWithTranslationalHardStop`) | 9.1e-07 | 12/50 |  |
| Motor Thermal Circuit (`MotorThermalCircuit`) | 5.9e-06 | 35/89 |  |
|  (`MyResistorModel`) | 3.3e-13 | 7/25 |  |
|  (`NonlinearBipolarTransistor`) | 7.0e-07 | 25/119 |  |
| Nonlinear Electromechanical Circuit with Partitioning Solver (`NonlinearElectromechanicalCircuitWithPartitioningSolver`) | 1.0e-06 | 11/41 |  |
| Nonlinear Inductor (`NonlinearInductor`) | 2.0e-06 | 38/53 |  |
| Manage Block Data Sets with JSON Files (`OpAmpCircuitDifferentiator`) | 5.5e-07 | 16/34 |  |
| Manage Block Data Sets with JSON Files (`OpAmpCircuitInvertingAmplifier`) | 2.4e-13 | 12/33 |  |
| Manage Block Data Sets with JSON Files (`OpAmpCircuitNoninvertingAmplifier`) | 2.1e-12 | 12/33 |  |
| Operating Point RLC Transient Response (`OperatingPointRLCTransientResponse`) | 5.3e-07 | 10/37 |  |
| Optimal Pipeline Geometry for Heated Oil Transportation (`OptimalPipelineGeometryForHeatedOilTransportation`) | 3.4e-06 | 26/82 |  |
| Model Oscillation Sensor Using Permanent Magnet Block (`OscillationSensor`) | 1.1e-05 | 23/89 |  |
| Create and Install MOSFET Part Collection (`ParameterizedMOSFET`) | 3.2e-13 | 6/67 |  |
| Partition a Model By Using a Network Coupler Block (`PartitionAModelUsingANetworkCouplerBlock`) | 4.6e-08 | 10/37 |  |
| PEM Electrolysis System (`PEMElectrolysisSystem`) | 1.0e-04 | 41/137 | 7 |
| Pendulum in Cartesian and Polar Coordinates (`PendulumInCartesianAndPolarCoordinates`) | 3.3e-06 | 12/17 |  |
|  (`PermanentMagnetDCMotor`) | 1.8e-07 | 12/47 |  |
| Pipe Flow with Entrained Water Droplets (`PipeFlowWithEntrainedWaterDroplets`) | 1.1e-06 | 22/200 |  |
| Actuation Circuit with Custom Pneumatic Components (`PneumaticActuationCircuit`) | 1.9e-06 | 11/63 |  |
| Pneumatic Actuator with Humidity (`PneumaticActuatorWithHumidity`) | 2.8e-06 | 9/73 |  |
| Pneumatic Motor Circuit (`PneumaticMotorCircuit`) | 9.4e-06 | 12/50 |  |
| RC Circuit in Simulink and Simscape (`RCCircuitInSimulinkAndSimscape`) | 2.0e-07 | 7/23 |  |
| Reduce Zero Crossings (`ReduceZeroCrossings`) | 0.0e+00 | 13/46 |  |
|  (`RefrigerantChargeProperties`) | 6.9e-13 | 6/17 |  |
| Rope Pull In the Position-Based Translational Domain (`RopePull`) | 1.0e-06 | 83/169 |  |
| Shunt Motor (`ShuntMotor`) | 1.8e-07 | 16/78 |  |
| Model a Simple Dehumidifier (`SimpleDehumidifier`) | 2.5e-06 | 26/188 |  |
| Simple Mechanical System (`SimpleMechanicalSystem`) | 1.2e-06 | 23/73 |  |
| Simple Motor Armature Winding Fault (`SimpleMotorArmatureWindingFault`) | 1.3e-07 | 18/42 |  |
| Simscape Functions (`SimscapeFunctions`) | 8.2e-13 | 20/20 |  |
| Small-Signal Bipolar Transistor (`SmallSignalBipolarTransistor`) | 5.8e-06 | 10/51 |  |
| Solenoid (`Solenoid`) | 8.3e-06 | 14/108 |  |
| Solenoid with Magnetic Blocks (`SolenoidWithMagneticBlocks`) | 7.1e-05 | 19/71 |  |
| Spring-Loaded Clutch (`SpringLoadedClutch`) | 2.6e-05 | 75/126 |  |
| Heat Conduction Through Iron Rod (`ThermalMassIronRod`) | 1.6e-10 | 4/11 |  |
| Transmission Line (`TransmissionLine`) | 1.9e-06 | 4/205 |  |
| Two-Phase Fluid Refrigeration (`TwoPhaseFluidRefrigeration`) | 3.3e-05 | 39/101 |  |
| Ultracapacitor Energy Storage with Custom Component (`UltracapacitorEnergyStorageWithCustomComponent`) | 1.9e-07 | 13/28 |  |
|  (`VanDerPolOscillatorWithOperatingPoint`) | 6.0e-05 | 11/40 |  |
| Variable Transport Delay (`VariableTransportDelay`) | 2.0e-05 | 9/12 |  |
| Variant Bounded Region in Electrical Circuit (`VariantBoundedRegionInElectricalCircuit`) | 6.2e-14 | 10/31 |  |
| Variant Connector Block with Simscape Bus Block (`VariantConnectorBlockWithSimscapeBusBlock`) | 0.0e+00 | 6/26 |  |
| Variant Leaf Region in Mechanical System (`VariantLeafRegionInMechanicalSystem`) | 1.1e-07 | 10/43 |  |
| Vehicle HVAC System (`VehicleHVACSystem`) | 7.2e-05 | 39/116 |  |

## 풀리지만 다름

| 예제 | 가장 큰 차이 | 원인 |
|---|---|---|
| Manage Block Data Sets with JSON Files (`BandLimitedOpAmp`) | 3.6e-01 | Simscape는 교류의 주기 정상 상태에서 시작함. Nuri는 0에서 시작함 |
| Calculate Energy Required to Boil Water in the Two-Phase Fluid Domain (`BoilingWaterin2PDomain`) | 8.6e-01 | 압력과 속도만 다름. 처음 몇 초에 뚜껑이 약 2 kHz로 떠는데 401점은 이것을 담지 못함. 온도, 에너지, 위치는 1.7e-5 안에서 같음 |
| Compressor Map with Scattered Lookup (`CompressorMapWithScatteredLookup`) | 3.6e-02 | 401점 가운데 40점만 다름. 표의 점이 직사각형을 이루는데 Simscape는 칸마다 대각선을 다르게 고름 |
| Hard Stops in the Position-Based Translational Domain (`ConfiguringHardStopsPreloadedSpring`) | 2.8e-03 | 정답 쪽의 오차임. 감쇠 없는 진동의 위상이 정답에서 7초에 2.9e-3 rad 밀림. Nuri는 정확한 식 √(k/m)과 1.3e-3 rad (허용 오차 1e-10이면 5e-6 rad) 안에서 같음 |
| Engine Cooling System (`EngineCoolingSystem`) | 1.3e-04 | 원인을 아직 모름. Nuri의 허용 오차를 1e-7에서 1e-6으로 바꾸어도 차이가 같음 |
| Gamma Stirling Engine (`GammaStirlingEngine`) | 6.1e-04 | 정답 쪽의 허용 오차 (1e-7)로 보임. Nuri를 1e-9와 1e-10으로 풀어도 차이가 같음 |
| Medical Ventilator with Lung Model (`MedicalVentilatorWithLungModel`) | 6.4e-04 | 압축기가 켜지는 짧은 순간의 온도만 약 0.002 K 다름. 원인을 아직 모름 |
| PEM Fuel Cell System (`PEMFuelCellSystem`) | 2.2e-04 | 냉각수 온도. 정답을 허용 오차 1e-6으로 풀었음. 사건 뒤의 모드를 고치기 (보고서 245) 전에는 1.3e-4였음. 커진 까닭은 확인하지 않음. 26분 걸림 |
| Permanent Magnet Attached to Iron Wall (`PermanentMagnetOnWall`) | 9.2e-01 | 불안정한 평형에서 벗어나는 순간이 약 0.06초 다름. 자라는 비율은 같음 |
| Water Hammer Effect (`WaterHammerEffect`) | 2.1e-04 | 온도의 6e-7 K. 상대 허용 오차 1e-9, 절대 허용 오차 1e-11로 풂. 밸브가 닫힌 뒤의 유량이 1e-7 kg/s라서 기본값 1e-8로는 밸브 옆의 압력이 1.6 % 다름 |

## 아직 풀지 못함

| 필요한 것 | 예제 | 수 |
|---|---|---|
| 상태 기계 (Stateflow)를 옮기지 않음 | `OxygenConcentrator` | 1 |

- 푸는 데 1분이 넘는 예제 (첫 번역 시간이 들어 있음): `PEMFuelCellSystem` (26분), `FluidVaporizationInPipe` (279 s), `TwoPhaseFluidRefrigeration` (226 s),
  `GammaStirlingEngine` (168 s), `HydraulicFluidWarmingDueToLosses` (295 s),
  `AircraftEnvironmentalControlSystem` (292 s), `PEMElectrolysisSystem` (264 s), `BraytonCycleGasTurbineWithCustomComponents` (163 s), `VehicleHVACSystem` (107 s),
  `MedicalVentilatorWithLungModel` (264 s), `PneumaticActuatorWithHumidity` (약 140 s), `EngineCoolingSystem` (120 s),
  `PneumaticActuationCircuit` (88 s), `BuildingVentilation` (78 s).
- `PEMElectrolysisSystem`의 차이 9.99e-5는 기준 1e-4의 바로 안쪽이다.
- `Camshaft`, `InterfacingRotationalAndTranslationalCarOnSlope`는 일정한 신호를 부품의 값 (`input_values`)으로 바꾼다. 이 둘과
  `ConfiguringHardStopsPreloadedSpring`, `InterpretingAngleDiscsOnCompliantShaft`는 시작 속도와 길이에 정답의 첫 값을 쓴다. Nuri는 시작
  순간의 힘이나 토크 목표를 풀지 않는다.
- `OpAmpCircuitDifferentiator`는 이제 기본 허용 오차 1e-8로 맞는다 (보고서 251b). 전에는 1e-13으로 풀어야 했다.

## Driveline 예제 (2026-12-26)

Simscape Driveline의 예제 가운데 정답이 있는 모델 76개다. 다른 제품 (Fluids, Multibody)이나 Stateflow를 함께 쓰는 예제도 들어 있다.
기준과 견주는 방법은 위와 같다. 표의 값은 병합 직전의 소스로 모두 다시 푼 것이다.

### Driveline: 맞음

| 예제 | 가장 큰 차이 | 견준 열 | 뺀 사건 점 |
|---|---|---|---|
| Automotive Clutch (`AutomotiveClutch`) | 3.3e-06 | 23/103 |  |
| CR-CR Four-Speed Transmission (`CRCRFourSpeedTransmission`) | 1.6e-06 | 29/204 |  |
| Capstan with Slip (`CapstanWithSlip`) | 1.3e-05 | 10/52 |  |
| Clutches for Accelerating and Braking (`ClutchesForAcceleratingAndBraking`) | 1.8e-07 | 25/106 |  |
| Compound Pulley (`CompoundPulley`) | 6.7e-06 | 41/133 |  |
| Custom Planetary Gear (`CustomPlanetaryGear`) | 3.3e-12 | 13/57 |  |
| Dog Clutch with Dynamic Modal Model (`DogClutchWithDynamicModalModel`) | 1.1e-05 | 15/71 | 1 |
| Double Cardan Joint (`DoubleCardanJoint`) | 1.7e-06 | 23/97 |  |
| Dynamometer (`Dynamometer`) | 6.3e-06 | 12/52 |  |
| Engine Braking (`EngineBraking`) | 2.9e-06 | 6/48 | 2 |
| Epicyclic Gear Efficiency Measurement (`EpicyclicGearEfficiencyMeasurement`) | 2.2e-13 | 12/70 |  |
| Five-Speed Transmission (`FiveSpeedTransmission`) | 1.2e-07 | 3/83 |  |
| Gear with Backlash (`GearWithBacklash`) | 8.7e-05 | 9/43 | 10 |
| Gearbox Efficiency Measurement (`GearboxEfficiencyMeasurement`) | 1.0e-12 | 6/44 |  |
| Hydraulically-Actuated Driveline Clutch (`HydraulicallyActuatedDrivelineClutch`) | 1.8e-07 | 19/97 |  |
| Limited Slip Differential with Clutches (`LimitedSlipDifferentialWithClutches`) | 7.7e-07 | 22/83 |  |
| Parallel Hybrid Transmission (`ParallelHybridTransmission`) | 3.0e-07 | 28/160 |  |
| Power-Split Hybrid Transmission (`PowerSplitHybridTransmission`) | 3.2e-07 | 32/197 |  |
| Power Window System (`PowerWindowSystem`) | 2.1e-07 | 3/41 |  |
| Ratchet Leadscrew Mechanism (`RatchetLeadscrewMechanism`) | 8.9e-07 | 16/63 |  |
| Ravigneaux Four-Speed Transmission (`RavigneauxFourSpeedTransmission`) | 1.7e-05 | 33/198 |  |
| Series Hybrid Transmission (`SeriesHybridTransmission`) | 3.4e-07 | 29/169 |  |
| Sheet Metal Feeder (`SheetMetalFeeder`) | 2.2e-07 | 8/43 |  |
| Ship Propeller (`ShipPropeller`) | 2.1e-05 | 27/72 | 1 |
| Simple Gear (`SimpleGear`) | 5.4e-07 | 15/50 |  |
| (`SimpleRotationalMechanicalSystem`) | 1.0e-12 | 6/28 | 1 |
| (`SimpleRotationalMechanicalSystem_dynamic`) | 1.0e-12 | 7/31 | 1 |
| (`SimpleRotationalMechanicalSystem_electrical`) | 2.2e-05 | 12/52 | 1 |
| (`SimpleRotationalMechanicalSystem_thermal`) | 2.2e-05 | 17/67 | 1 |
| (`SimpleRotationalMechanicalSystem_translational`) | 2.2e-05 | 10/43 | 1 |
| Simpson Three-Speed Transmission (`SimpsonThreeSpeedTransmission`) | 7.6e-07 | 22/143 |  |
| Stepping Mechanism with Detents (`SteppingMechanismWithDetents`) | 7.4e-06 | 14/63 | 1 |
| Suspension System Comparison (`SuspensionSystemComparison`) | 6.4e-05 | 11/69 |  |
| Threshold Parameter Tuning (`ThresholdParameterTuning`) | 6.6e-08 | 7/42 |  |
| Tire Parameterization and Performance (`TireParameterAndPerformance`) | 1.4e-07 | 16/161 |  |
| Tire Parameterization and Performance (`TireParameterAndPerformanceHarness`) | 5.0e-08 | 8/40 |  |
| Torque Converter in Two-Mode Modeling (`TorqueConverterInTwoModeModeling`) | 2.4e-08 | 18/108 |  |
| Torsen Differential (`TorsenDifferential`) | 3.0e-05 | 21/77 | 1 |
| (`TranslationalPowerSensor`) | 5.2e-07 | 7/24 |  |
| Transmission Testbed (`TransmissionTestbed`) | 3.2e-05 | 4/51 | 1 |
| Two-Speed Transmission (`TwoSpeedTransmission`) | 1.6e-07 | 27/126 |  |
| Variable Ratio Gear (`VariableRatioGear`) | 6.7e-07 | 9/49 |  |
| Vehicle in Simscape Driveline and Simulink (`VehicleInSimscapeDrivelineAndSimulink`) | 2.2e-08 | 11/82 |  |
| Vehicle with Dual Clutch Transmission (`VehicleWithDualClutchTransmission`) | 3.2e-05 | 22/132 |  |
| Vehicle with Four-Wheel Drive (`VehicleWithFourWheelDrive`) | 8.5e-08 | 1/58 |  |
| Winch with Brake (`WinchWithBrake`) | 2.5e-06 | 22/104 |  |
| (`WindPoweredVehicleWithPropeller`) | 1.3e-07 | 16/123 |  |

### Driveline: 풀리지만 다름

| 예제 | 가장 큰 차이 | 원인 |
|---|---|---|
| Piston Engine Testbed (`PistonEngineTestbed`) | 1.9e-04 | 8기통의 속도만 다름. 정답 자체의 오차가 6e-5쯤임 |
| Four-Wheel Drive Testbed (`VehicleFourWheelDriveTestbed`) | 2.5e-01 | 노면을 정하는 마스크 초기화 코드가 자료에 없음. 노면이 처음부터 끝까지 마른 길로 옮겨짐 |

### Driveline: 아직 풀지 못함

| 필요한 것 | 예제 | 수 |
|---|---|---|
| 예제가 직접 만든 .ssc 부품의 파일이 자료에 없음 | `CustomGearLibraryBeveledSunPlanetGear`, `CustomGearLibraryDifferentialGear`, `CustomGearLibraryPlanetaryGear`, `CustomGearLibrarySimpleGearPair`, `CustomGearLibrarySunPlanetGear` | 5 |
| Simscape Fluids의 등온 액체 블록 | `sscv_electrohydro_lim_slip_diff`, `sscv_hydraulic_clutch_system`, `sscv_tractor_energy_charting`, `sscv_washing_machine_fault_analysis` | 4 |
| 작업 공간에 두는 입력 신호가 자료에 없음 | `AbstractCombustionEngineCar`, `CrankAngleResolvedEngine` | 2 |
| 마찰이 있는 정상 상태에서 시작함. `find_steady_start!`가 수렴하지 않음 | `FixedCaliperDiskBrake`, `TransmissionFaultDetection` | 2 |
| 변속 논리 (Stateflow)를 옮기지 않음 | `VehicleWithFourSpeedTransmission`, `VehicleWithTorqueLossFault` | 2 |
| 고장 조건만 담은 딸린 모델. 넷리스트의 표가 잘려 있음 | `VehicleWithTorqueLossFault_FaultModel`, `sscv_washing_machine_fault_analysis_FaultModel` | 2 |
| 길이가 바뀌는 케이블 | `Elevator` | 1 |
| 난수로 만드는 부하 | `ManipulatorWithUnbalancedLoad` | 1 |
| Simscape Multibody 블록 | `PlanetaryGearComparison` | 1 |
| 브레이크 패드가 멈춤 장치에 닿은 (t = 3.08 ms) 뒤에 매우 느림 | `RegenerativeFrictionBrakingControl` | 1 |
| Spark Ignition Engine의 안쪽 블록을 케이스로 옮기지 않음 | `SingleCylinderSparkIgnitionEngine` | 1 |
| 방아쇠로 도는 하위 시스템 (Triggered Subsystem)을 옮기지 않음 | `TwoModeHybridTransmission` | 1 |
| Delay, 표본 적분기, 켜고 끄는 하위 시스템을 옮기지 않음 | `VehicleWithManualTransmission` | 1 |
| 병진 포트가 물리 신호인 프로펠러 | `WindPoweredVehicleWithPropellerTestRig` | 1 |
| 날개 단면으로 계산하는 풍력 터빈 | `WindTurbineBladeOptimization` | 1 |
| Rate Limiter, 켜고 끄는 하위 시스템 | `WindTurbineDrivelineWithVibrations` | 1 |

- 푸는 데 100초가 넘는 예제 (4코어에서 시험과 함께 돌린 시간, 첫 번역 시간이 들어 있음): `VehicleWithDualClutchTransmission` (18분),
  `LimitedSlipDifferentialWithClutches` (117 s), `AutomotiveClutch` (103 s). Simscape가 푼 시간은 재지 않았다.
- `TorsenDifferential`은 허용 오차 1e-10으로 푼다. 두 바퀴의 속도 차이 1e-9 rad/s가 토크 0.04 N·m가 되기 때문이다.

## Battery 예제 (2026-12-27)

현재는 단일 입자 전지 두 예제를 풀 수 있다. 같은 시각 401개를 대조했다. 두 예제 모두 뺀 점이 없다.

| 모델 | 기본 4열 최대 상대오차 | 추가 112열 최대 상대오차 | 견준 열 |
|---|---:|---:|---:|
| `BatterySingleParticleDiffusion` | 1.89e-7 | 8.15e-6 | 116/212 |
| `BatterySingleParticleVolumeFraction` | 3.10e-7 | 2.60e-6 | 116/212 |

표의 차이는 끝자리를 올려 쓴 상한이다. 보통 명령은 전압, 두 온도, 시계 신호 4열을 견준다.
추가로 농도, 충전 상태와 파생값을 견주려면 `julia --project=. benchmarks/simscape_examples/check_particle_states.jl <Battery 예제 모음 폴더>`를 실행한다.
온도와 같은 양이 여러 곳에 기록되고 농도에서 농도 비도 구한다. 116열 모두가 독립적인 측정은 아니다.
두 예제 모두 그래프에 쓰는 탐침 8건은 아직 옮기지 못한다. [검증 방법과 남은 일](reports/311o-single-particle-examples.md)에 범위를 적었다.

## 인수인계 (2026-12-27)

이 절만 읽고 다음 예제를 이어서 풀 수 있게 썼다. MathWorks의 자료는 저장소에 없으므로 먼저 "자료를 다시 만드는 법"을 본다.

### 지금 상태

- 추가 제품이 없는 예제와 Driveline은 끝냈다. 예제마다의 상태는 위의 표에 있다.
- **추가 제품의 첫 변환 점검을 마쳤다.** 435개 중 Nuri 케이스를 쓴 것은 Battery 2/35, Fluids 7/139, Electrical 71/261이다. 이 수에는 풀이 실패나 연결한 신호가 없는 경우도 포함한다.
- Battery에서 남은 33개는 변환 단계에서 막힌다. 등가 회로, 표 기반 전지, 복합 부품의 식 해석을 구분해서 살핀다. 5개는 변환 중 스택이 넘친다.
- 사용자의 PC에서 Electrical 예제의 자료를 다 뽑았다 (2026-12-26). 정답까지 있는 것은 261개, 원래 설정의 결과만 있는 것은 81개다.
  PC의 `julia\local\` 아래 `simscape-examples-electrical.zip` (71.9 MB)이다. 클라우드로는 아직 옮기지 않았다.
- Electrical 정답의 허용 오차는 1e-9가 172개, 1e-8이 19개, 1e-7이 3개, 1e-6이 66개, 1e-4가 1개다 (`ClassEDCDCConverter`).
- 변수가 200개보다 많은 모델 97개 (Electrical 94, Fluids 2, Battery 1)와 기본 예제 4개는 상태 변수의 열이 없고 센서와 Scope의 열만 있다.
  추출 스크립트가 로컬 솔버를 쓰는 모델의 상태 이름을 찾지 못했기 때문이다. 센서 값의 비교에는 그대로 쓴다.
  내부 상태가 필요한 모델만 골라 다시 뽑는다. 모두 다시 뽑으면 6~7시간쯤 걸린다.
- 복소수 신호의 허수부는 이름이 `.imag`로 끝나는 열에 있다.

못 푸는 Driveline 예제에 대해 더 아는 것:

- `TransmissionFaultDetection`, `FixedCaliperDiskBrake`: 앞의 것은 속도가 0 근처의 두 값을 오간다 (마찰이 0에서 급히 바뀐다). 걸음을 줄이는
  규칙을 넣어도 200번 안에 끝나지 않았다. 다음에는 긴 시간을 보통의 적분으로 풀어 정상 상태를 얻는 방법을 해 본다.
- `RegenerativeFrictionBrakingControl`: 6분에 3 ms쯤만 나아간다. 회로와 신호가 고리를 이루어 (algebraic loop) 한 번 푸는 값도 비싸다.
  신호를 회로와 함께 푸는 방법 (`inline_signals=true`)은 타이어가 합성 부품이라 오류가 난다.

### 다음 순서

1. **Battery**의 남은 33개. 먼저 등가 회로(`Battery Equivalent Circuit`)와 표 기반 전지(`Battery (Table-Based)`)의 선택지와 포트부터 확인한다.
2. **Fluids** (139개). 큰 회로가 많아 푸는 시간이 길다.
3. **Electrical** (정답이 있는 예제 261개). 사용자 PC에서 로컬 자료로 계속할 수 있다.
4. Driveline에서 변환하지 못한 예제. 버스에 담은 입력, Stateflow의 변속 논리, 켜고 끄는 하위 시스템 (Enabled, Triggered)을 옮기면 여러 예제가 함께 풀린다.
5. 추가 제품이 없는 예제의 남은 11개.

### 이어서 하는 법

1. 자료 폴더를 준비한다 (아래 절). 폴더 하나가 모델 하나이고 `<모델>.netlist.txt`와 `<모델>.ref.csv`가 들어 있다.
2. 환경 변수 `SIMSCAPE_LIBRARY`에 Simscape 라이브러리의 `.ssc` 폴더를 준다.
3. 한 예제는 `julia --project=. benchmarks/simscape_examples/run_examples.jl <예제 모음 폴더> <모델>`로 푼다.
   신호까지 회로와 함께 풀려면 폴더 앞에 `--inline-signals`를 넣는다. Julia에서는 `run_example(folder; inline_signals=true)`다. 두 경로에서 비교하는 열이 다를 수 있다.
4. 모두 푼다: `WORKERS=3 LIMIT_S=300 python3 -I benchmarks/simscape_examples/run_parallel.py <예제 모음 폴더> <결과 파일>`.
   4코어에서 앞의 128개는 약 1시간, Driveline은 약 40분 걸린다. `VehicleWithDualClutchTransmission`은 따로 `LIMIT_S=5400`으로 푼다.
5. 변환하지 못한 블록은 메시지에 이름이 나온다. 옮기는 규칙을 더하는 자리는 아래 표다.
6. 풀리지만 다르면 `first_difference.jl <모델 폴더> [열 이름의 정규식]`으로 처음 갈라지는 시각을 찾는다. 그 앞이 1e-8로 같으면
   그 순간에 바뀌는 블록 하나가 틀린 것이다. 그 블록의 값을 넷리스트와 케이스에서 견준다.
7. 고친 뒤에는 맞던 예제도 모두 다시 푼다. 변환기나 풀이의 고침이 다른 예제를 바꾼 일이 있었다.

| 파일 (`benchmarks/simscape_examples/`) | 하는 일 |
|---|---|
| `netlist.jl` | 넷리스트를 읽는다 |
| `component_blocks.jl` | Simscape 블록과 Nuri 부품의 이름표 (`COMPONENT_NAMES`), 포트 차례 (`PORT_LAYOUTS`) |
| `driveline_blocks.jl`, `electrical_blocks.jl`, `battery_blocks.jl` | 이름이나 선택지가 1:1이 아닌 블록을 함수로 옮긴다 |
| `simulink_blocks.jl`, `bus_signals.jl` | 신호 블록과 버스 |
| `ssc_syntax.jl`, `ssc_component.jl`, `custom_blocks.jl` | 예제가 직접 만든 `.ssc`를 Nuri의 식 부품으로 옮긴다 |
| `convert.jl`, `initial_positions.jl` | 케이스 전체를 만든다. 시작값을 정한다 |
| `compare.jl` | 풀고 견준다. 따로 다루는 예제의 목록 (`JOINT_SIGNAL_EXAMPLES` 등)이 있다 |
| `slx_extra.py` | MATLAB 없이 `.slx`에서 버스 신호의 이름과 Stateflow 차트를 뽑는다 |

### 자료를 다시 만드는 법

MATLAB R2026a가 있는 PC가 필요하다. 만든 자료는 MathWorks의 것이므로 **커밋하지 않는다** (저장소는 공개다). `local/`에 둔다.

1. 예제 목록을 만든다: `python -I extract/make_catalog.py <색인 폴더> <자료 폴더>/catalog.csv` (`extract/`는 `benchmarks/simscape_examples/extract/`).
2. 예제를 푼다: `python -I extract/extract_examples.py <자료 폴더> "simscape battery"`. MATLAB이 예제마다 모델을 열어 넷리스트 (`netlist_example.m`)와
   원래 설정의 결과 (`.ship.csv`), 엄격한 설정의 결과 (`.ref.csv`, 정답)를 쓴다 (`run_example.m`). 제품 하나에 몇 시간 걸린다.
3. 버스 신호와 Stateflow 차트가 필요하면 `slx_extra.py`를 `.slx`에 돌린다.
4. Simscape 라이브러리의 `.ssc` (`matlabroot/toolbox/physmod/simscape/library/m`)를 폴더 하나에 복사하고 `SIMSCAPE_LIBRARY`로 준다.
   예제가 직접 만든 `.ssc` 부품은 모델 폴더의 `ssc/`에 둔다.

두 MATLAB 스크립트는 이번 자료를 만든 것과 같다. `extract_examples.py`는 그때 쓴 스크립트를 폴더를 정할 수 있게 다시 쓴 것이고,
가짜 MATLAB으로 흐름만 확인했다. 진짜 MATLAB으로는 아직 돌리지 않았다.
이 프로젝트 안의 AI는 다시 만들지 않아도 된다. Driveline, Battery, Fluids의 자료가 `/mnt/project-files/simscape-examples/`의 zip에 있다.
Fluids의 셋째와 넷째 zip은 LZMA로 압축되어 `unzip` 대신 Python `zipfile`로 푼다.

### 함정

- **케이스에 없는 키는 Nuri가 기본값을 조용히 쓴다.** 변환기의 "경고"를 모두 읽는다. 이중 클러치 자동차에서는 현가장치의 표가 빠져 있었다.
- `packages/`의 소스를 고치면 다음 실행 전에 컴파일이 1~9분 걸린다. 먼저 `julia --project=. -e 'using NuriDiagram'`을 끝까지 돌린다.
  예제가 도는 동안 소스를 고치지 않는다. `benchmarks/simscape_examples/`의 파일은 컴파일하지 않는다.
- 정답의 허용 오차가 모델마다 다르다 (`summary.csv`의 `ref_tol`). 1e-6으로 푼 정답과는 1e-4까지 맞지 않을 수 있다.
- 값이 절대 허용 오차 (기본 1e-8)보다 조금 큰 변수에서 다른 변수를 계산하면 오류 없이 틀린다. 거의 닫힌 밸브의 유량에서 압력을 구하는
  경우가 그렇다. 그런 예제는 `SMALL_QUANTITY_TOLERANCES`에 넣는다.
- 값이 뛰는 순간에는 두 툴이 다른 쪽의 값을 적는다. `compare.jl`이 그런 점을 빼고 수를 적는다.
- 신호가 회로로 되돌아오는 예제를 따로 풀면 다른 답에서 출발해 오류 없이 틀릴 수 있다. 반대로 고리가 없는데 신호를 회로에 이으면
  시작 Newton이 실패할 수 있다 (`JOINT_SIGNAL_EXAMPLES`).
- Simulink PID 블록의 Ideal 형식은 P를 합 뒤에 곱한다.
- `ee_lib` 블록은 포트의 차례가 다르다. `PORT_LAYOUTS`를 확인한다.
- 원본 `.ssc`가 암호화된 블록 (`.sscp`)은 식을 볼 수 없다. 정답 CSV의 다른 열에서 식을 거꾸로 찾는다. 웜 기어의 역구동 토크가 0인 것도
  이렇게 찾았다.
- 선형 풀이 (`linearized_solve.jl`)를 고치면 유체 예제 (`VehicleHVACSystem`, `PEMElectrolysisSystem`, `AircraftEnvironmentalControlSystem`)의
  시간도 잰다. 몇 배 느려진 일이 있었다.
- PR 전에 정리 규칙 시험 (`test/cleanup.jl`)과 `packages/NuriDiagram/test/runtests.jl`을 돌린다. 블록이나 케이스 키를 더하면
  뒤의 시험이 깨지는데 `run_changed.jl`은 이 시험을 고르지 않는다.
