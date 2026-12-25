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
| PEM Fuel Cell System (`PEMFuelCellSystem`) | 2.2e-04 | 정답을 허용 오차 1e-6으로 풀었음. 29분 걸림 |
| Permanent Magnet Attached to Iron Wall (`PermanentMagnetOnWall`) | 9.2e-01 | 불안정한 평형에서 벗어나는 순간이 약 0.06초 다름. 자라는 비율은 같음 |
| Water Hammer Effect (`WaterHammerEffect`) | 2.1e-04 | 온도의 6e-7 K. 허용 오차 1e-9로 풂 |

## 아직 풀지 못함

| 필요한 것 | 예제 | 수 |
|---|---|---|
| 상태 기계 (Stateflow)를 옮기지 않음 | `OxygenConcentrator` | 1 |

- 푸는 데 1분이 넘는 예제 (첫 번역 시간이 들어 있음): `PEMFuelCellSystem` (29분), `FluidVaporizationInPipe` (279 s), `TwoPhaseFluidRefrigeration` (226 s),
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
