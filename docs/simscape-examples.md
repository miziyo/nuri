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
  `docs/reports/243-equation-delays-and-modes.md`.

아래 표는 추가 제품이 없는 128개의 것이다. **Driveline은 진행 중이다.** 상태와 이어서 하는 법은 맨 아래 "인수인계" 절에 있다.

| 상태 | 수 |
|---|---|
| 맞음 | 117 |
| 풀리지만 다름 | 10 |
| 아직 풀지 못함 | 1 |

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
| Lithium Pack Thermal Runaway (`LithiumPackThermalRunaway`) | 2.5e-07 | 26/115 |  |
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
| Manage Block Data Sets with JSON Files (`OpAmpCircuitDifferentiator`) | 7.2e-05 | 16/34 |  |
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
| PEM Fuel Cell System (`PEMFuelCellSystem`) | 1.3e-04 | 정답을 허용 오차 1e-6으로 풀었음. 24분 걸림 |
| Permanent Magnet Attached to Iron Wall (`PermanentMagnetOnWall`) | 9.2e-01 | 불안정한 평형에서 벗어나는 순간이 약 0.06초 다름. 자라는 비율은 같음 |
| Water Hammer Effect (`WaterHammerEffect`) | 2.1e-04 | 온도의 6e-7 K. 허용 오차 1e-9로 풂 |

## 아직 풀지 못함

| 필요한 것 | 예제 | 수 |
|---|---|---|
| 상태 기계 (Stateflow)를 옮기지 않음 | `OxygenConcentrator` | 1 |

- 푸는 데 1분이 넘는 예제 (첫 번역 시간이 들어 있음): `PEMFuelCellSystem` (24분), `FluidVaporizationInPipe` (279 s), `TwoPhaseFluidRefrigeration` (226 s),
  `GammaStirlingEngine` (168 s), `HydraulicFluidWarmingDueToLosses` (295 s),
  `AircraftEnvironmentalControlSystem` (292 s), `PEMElectrolysisSystem` (264 s), `BraytonCycleGasTurbineWithCustomComponents` (163 s), `VehicleHVACSystem` (107 s),
  `MedicalVentilatorWithLungModel` (264 s), `PneumaticActuatorWithHumidity` (약 140 s), `EngineCoolingSystem` (120 s),
  `PneumaticActuationCircuit` (88 s), `BuildingVentilation` (78 s).
- `PEMElectrolysisSystem`의 차이 9.99e-5는 기준 1e-4의 바로 안쪽이다.
- `Camshaft`, `InterfacingRotationalAndTranslationalCarOnSlope`는 일정한 신호를 부품의 값 (`input_values`)으로 바꾼다. 이 둘과
  `ConfiguringHardStopsPreloadedSpring`, `InterpretingAngleDiscsOnCompliantShaft`는 시작 속도와 길이에 정답의 첫 값을 쓴다. Nuri는 시작
  순간의 힘이나 토크 목표를 풀지 않는다.
- `OpAmpCircuitDifferentiator`는 허용 오차 1e-13으로 푼다. 커패시터의 직렬 저항 1e-6 Ω이 상태의 작은 오차를 출력에서 키운다. 기본값 1e-8에서는
  출력이 7배 다르다.

## 인수인계 (2026-12-26)

이 절만 읽고 다음 예제를 이어서 풀 수 있게 썼다. MathWorks의 자료는 저장소에 없으므로 먼저 "자료를 다시 만드는 법"을 본다.

### 지금 하고 있는 것 (2026-12-26 05:30 UTC, 14:30 KST)

**Driveline 예제를 푸는 일이 진행 중이다. 이 절의 코드는 아직 `main`에 병합하지 않았다.**
가지는 `claude/project-thread-15e2gi`이고, 초안 PR이 열려 있다.

정답이 있는 Driveline 모델 76개의 상태:

| 상태 | 수 | 예제 |
|---|---|---|
| 맞음 (1e-4) | 41 | 마지막 소스로 다시 푼 것은 일부다. 병합 전에 모두 다시 풀어야 한다 |
| 다시 확인할 것 | 2 | `TwoSpeedTransmission`, `VariableRatioGear`. 고친 뒤 맞은 것으로 적어 두었지만 결과 파일이 없다 |
| 풀리지만 다름 | 4 | 아래 표 |
| 변환되지만 못 풂 | 5 | 아래 표 |
| 변환하지 못함 | 24 | 아래 표 |

| 풀리지만 다르거나 못 푸는 예제 | 지금 아는 것 |
|---|---|
| `TorsenDifferential` | 1.1e-2. 허용 오차를 1e-10으로 줄이면 한 점 (t = 13.0 s)만 2.4e-4다. `compare.jl`에 1e-10을 넣었다. 다시 푸는 중 |
| `VehicleWithDualClutchTransmission` | 7.4e-3. 현가장치의 표를 옮기게 고쳤다. 400 s 안에 끝나지 않아 한도를 1,200 s로 늘려 다시 푸는 중 |
| `PistonEngineTestbed` | 1.95e-4. 8기통의 속도만 다르다. 정답 자체의 오차가 6e-5쯤이다 |
| `VehicleFourWheelDriveTestbed` | 0.25. 노면을 정하는 마스크의 초기화 코드가 자료에 없다 |
| `RavigneauxFourSpeedTransmission` | 정상 상태를 못 찾았다. 계속 도는 각도를 뺀 뒤 (`steady_start.jl`) 다시 푸는 중 |
| `TransmissionFaultDetection`, `FixedCaliperDiskBrake` | 시작에서 "inconsistent dependent states"로 멈춘다. 둘 다 정상 상태에서 시작한다. `find_steady_start!`의 걸음은 차분한 야코비안을 쓰므로, 가짜 시간 간격이 커지면 상태가 구속에서 벗어난다고 본다 (확인 전). 구속의 한계를 1e-7로 넓혀도 해결되지 않았다. 걸음 뒤에 상태를 구속으로 되돌리는 방법을 해 볼 차례다 |
| `RegenerativeFrictionBrakingControl` | 12분 안에 끝나지 않는다. 원인을 모른다. 유압 브레이크의 작은 질량과 멈춤 장치를 먼저 본다 |
| `SimpleRotationalMechanicalSystem_thermal` | 열 포트가 있는 Simple Gear의 케이스를 만들지 못했다. 초기의 결과이므로 다시 풀어 본다 |

| 변환하지 못한 까닭 | 예제 |
|---|---|
| 버스에 담은 작업 공간의 입력 | `AbstractCombustionEngineCar`, `CrankAngleResolvedEngine` |
| Stateflow의 변속 논리 | `VehicleWithFourSpeedTransmission`, `VehicleWithTorqueLossFault` |
| 켜고 끄는 하위 시스템 (Enabled, Triggered), 표본 블록 | `VehicleWithManualTransmission`, `TwoModeHybridTransmission`, `WindTurbineDrivelineWithVibrations` |
| 예제가 만든 `.ssc` 기어의 포트 | `CustomGearLibrary*` 5개 |
| Simscape Fluids의 블록 | `sscv_electrohydro_lim_slip_diff`, `sscv_hydraulic_clutch_system`, `sscv_tractor_energy_charting`, `sscv_washing_machine_fault_analysis` |
| 넷리스트의 표가 잘림 (딸린 고장 모델) | `VehicleWithTorqueLossFault_FaultModel`, `sscv_washing_machine_fault_analysis_FaultModel` |
| 그 밖 | `SingleCylinderSparkIgnitionEngine` (엔진 안쪽 블록), `Elevator` (길이가 바뀌는 케이블), `ManipulatorWithUnbalancedLoad` (난수), `WindPoweredVehicleWithPropellerTestRig` (물리 신호 병진 포트), `WindTurbineBladeOptimization` (날개 단면), `PlanetaryGearComparison` (Multibody) |

남은 단계:

1. 위의 못 푸는 예제를 고친다. 오래 걸리면 표에 남기고 넘어간다.
2. 변환된 예제를 모두 다시 푼다. 추가 제품이 없는 128개도 다시 푼다. 사건 뒤의 모드와 정상 상태 찾기를 고쳤으므로 꼭 해야 한다.
3. 시험을 모두 돌린다. 지금까지 정리 규칙 시험이 통과했고, 새 시험 묶음 (`example_options.jl`, `probe_fixes.jl`)은 앞의 소스에서 통과했다.
   전체 시험 18갈래를 돌리기 시작했고 결과는 아직 없다. `packages/NuriDiagram/test/runtests.jl`도 아직이다.
4. 이 문서의 표와 보고서 `docs/reports/245-driveline-examples.md`를 마지막 값으로 고치고 병합한다.

Battery, Fluids, Electrical은 시작하지 않았다. 사용자의 PC에서 Electrical 예제의 자료 (모델 357개)를 뽑는 MATLAB이 돌고 있었다
(2026-12-26). 끝났는지 확인하지 않았다. 끝났으면 PC의 `julia\local\` 아래에 `simscape-examples-electrical` zip이 있을 것이다.

### 다음 순서

1. **Battery** (정답이 있는 예제 35개). 수가 적고, 필요한 블록이 이미 있다.
2. **Fluids** (139개). 큰 회로가 많아 푸는 시간이 길다.
3. **Electrical** (357개에서 정답이 있는 것). 자료를 받은 뒤에 한다.
4. Driveline에서 변환하지 못한 예제. 버스에 담은 입력, Stateflow의 변속 논리, 켜고 끄는 하위 시스템 (Enabled, Triggered)을 옮기면 여러 예제가 함께 풀린다.
5. 추가 제품이 없는 예제의 남은 11개.

### 이어서 하는 법

1. 자료 폴더를 준비한다 (아래 절). 폴더 하나가 모델 하나이고 `<모델>.netlist.txt`와 `<모델>.ref.csv`가 들어 있다.
2. 환경 변수 `SIMSCAPE_LIBRARY`에 Simscape 라이브러리의 `.ssc` 폴더를 준다.
3. 한 예제를 푼다: `julia --project=. benchmarks/simscape_examples/run_examples.jl <예제 모음 폴더> <모델>`.
4. 모두 푼다: `WORKERS=3 LIMIT_S=300 python3 -I benchmarks/simscape_examples/run_parallel.py <예제 모음 폴더> <결과 파일>`.
   4코어에서 앞의 128개는 약 1시간, Driveline은 20분쯤 걸린다 (느린 예제를 빼고).
5. 변환하지 못한 블록은 메시지에 이름이 나온다. 옮기는 규칙을 더하는 자리는 아래 표다.
6. 풀리지만 다르면 `first_difference.jl <모델 폴더> [열 이름의 정규식]`으로 처음 갈라지는 시각을 찾는다. 그 앞이 1e-8로 같으면
   그 순간에 바뀌는 블록 하나가 틀린 것이다. 그 블록의 값을 넷리스트와 케이스에서 견준다.
7. 고친 뒤에는 맞던 예제도 모두 다시 푼다. 변환기나 풀이의 고침이 다른 예제를 바꾼 일이 있었다.

| 파일 (`benchmarks/simscape_examples/`) | 하는 일 |
|---|---|
| `netlist.jl` | 넷리스트를 읽는다 |
| `component_blocks.jl` | Simscape 블록과 Nuri 부품의 이름표 (`COMPONENT_NAMES`), 포트 차례 (`PORT_LAYOUTS`) |
| `driveline_blocks.jl`, `electrical_blocks.jl` | 이름이나 선택지가 1:1이 아닌 블록을 함수로 옮긴다 |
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
