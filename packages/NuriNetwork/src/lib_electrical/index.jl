# 작업 폴더 lib_electrical (Simscape Electrical, Simscape Battery)의 블록 파일을 연결한다.
# 이 작업 폴더의 스레드만 이 파일을 고친다. include와 export만 쓴다.

include("parameter_checks.jl")

# 작업 300: 수동 소자 기본.
include("variable_passives.jl")
include("nonlinear_loads.jl")
include("incandescent_lamp.jl")
include("case_registry_300.jl")

export VariableCapacitor, VariableInductor, Potentiometer, potentiometer_resistances
export ConstantCurrentLoad, ConstantPowerLoad, Varistor, load_current
export IncandescentLamp, lamp_resistance_Ohm

# 작업 301: 파형 원천과 공급 레일.
include("waveforms.jl")
include("waveform_sources.jl")
include("case_registry_301.jl")

export Waveform, ConstantWaveform, SineWaveform, PulseWaveform, PiecewiseLinearWaveform, ExponentialWaveform,
       SFFMWaveform, SumWaveform, waveform_value, waveform_rate
export WaveformVoltageSource, WaveformCurrentSource, SupplyRail, PositiveSupplyRail, NegativeSupplyRail
export ElectricalVoltageSource, ElectricalCurrentSource, PulseVoltageSource, PulseCurrentSource,
       PiecewiseLinearVoltageSource, PiecewiseLinearCurrentSource, SineVoltageSource, SineCurrentSource,
       ExponentialVoltageSource, ExponentialCurrentSource, SFFMVoltageSource, SFFMCurrentSource,
       SpiceDCVoltageSource, SpiceDCCurrentSource

# 작업 301b: SPICE 다항식 제어 원천.
include("polynomial_sources.jl")
include("case_registry_301b.jl")

export PolynomialControlledSource, spice_polynomial_exponents, polynomial_output
export PVCVS, PVCVS2, PVCCS, PVCCS2, PCCVS, PCCVS2, PCCCS, PCCCS2

# 작업 302: 스위치, 차단기, 퓨즈, 계전기, SPICE 제어 스위치.
include("switches.jl")
include("relays.jl")
include("case_registry_302.jl")

export GangedSwitch, SPDTSwitch, DPSTSwitch, DPDTSwitch, ThreePhaseSPSTSwitch, ThreePhaseSPDTSwitch, CircuitBreaker,
       SPMTSwitch, Fuse
export Relay, SPSTRelay, SPDTRelay, SpiceControlledSwitch, VoltageControlledSwitch, CurrentControlledSwitch,
       SpiceResistor

# 작업 303a: 측정 센서.
include("measurement_sensors.jl")
include("case_registry_303a.jl")

export ThreePhaseCurrentSensor, ThreePhaseCurrentVoltageSensor, LineVoltageSensor, PhaseVoltageSensor,
       ElectricalPowerSensor, ThreePhasePowerSensor

# 작업 304a: 이상 스위칭 반도체.
include("switching_devices.jl")
include("case_registry_304a.jl")

export SwitchingDevice, DeviceWithDiode, HalfBridge, IdealSemiconductorSwitch, IdealMOSFET, IdealIGBT, GTO,
       PiecewiseLinearThyristor

# 작업 303b: 전기-열 변환기와 Strain Gauge.
include("electrothermal_transducers.jl")
include("case_registry_303b.jl")

export ThermalResistiveSensor, Thermistor, PTCThermistor, Thermocouple, PeltierDevice, StrainGauge,
       sensor_resistance_Ohm, thermocouple_voltage_V

# 작업 303c: 광전 소자와 Pressure Transducer.
include("optoelectronics.jl")
include("case_registry_303c.jl")

export JunctionDiode, LightEmittingDiode, Photodiode, PressureTransducer, junction_current_A, transducer_voltage_V

# 작업 303d: 회전 위치 센서.
include("rotary_sensors.jl")
include("case_registry_303d.jl")

export Resolver, IncrementalShaftEncoder, MagneticAngleSensor, HallEffectRotaryEncoder, InductiveRotorPositionSensor,
       encoder_signals, magnetic_sensor_voltages

# 작업 303e: 신호형 센서.
include("signal_sensors.jl")
include("case_registry_303e.jl")

export PSSensor, RateVoltageSensor, Gyro, Accelerometer, ProximitySensor, ps_sensor_output, rate_sensor_voltage_V,
       sensing_distance_m

# 작업 304b: 게이트 구동기, Current Limiter, Optocoupler.
include("drivers_limiters.jl")
include("case_registry_304b.jl")

export GateDriver, HalfBridgeDriver, CurrentLimiter, Optocoupler, driver_demand, limiter_current_A

# 작업 304c: Electrical Diode, SPICE Diode.
include("diodes.jl")
include("recovery_diode.jl")
include("case_registry_304c.jl")

export EEDiode, RecoveryDiode, SpiceDiode, ee_diode_current_A, spice_diode_current_A, spice_diode_capacitance_F

# 작업 304d: NPN·PNP Bipolar Transistor, N·P-Channel JFET, N·P-Channel MOSFET.
include("transistors.jl")
include("case_registry_304d.jl")

export BipolarJunction, BipolarTransistor, NPNBipolarTransistor, PNPBipolarTransistor
export CapacitorTriangle, JFETChannel, JFET, NChannelJFET, PChannelJFET, FieldEffectTransistor
export MOSFETChannel, MOSFET, NChannelMOSFET, PChannelMOSFET
export bipolar_currents_A, jfet_channel_current_A, mosfet_channel_current_A

# 작업 306a: Mutual Inductor, Three-Winding Mutual Inductor, Thermal Resistor, Cauer·Foster Thermal Model, Heatsink.
include("coupled_inductors.jl")
include("thermal_models.jl")
include("case_registry_306a.jl")

export EEMutualInductor, ThreeWindingMutualInductor
export EEThermalResistor, CauerThermalModel, FosterThermalModel, Heatsink, heatsink_heat_flow_W

# 작업 302b: Solar Cell, Battery (Sources).
include("energy_sources.jl")
include("case_registry_302b.jl")

export SolarCell, EEBattery, solar_cell_current_A, battery_open_circuit_voltage_V

# 작업 304e: NMOS Capacitor, PMOS Capacitor.
include("mos_capacitors.jl")
include("case_registry_304e.jl")

export MOSCapacitor, NMOSCapacitor, PMOSCapacitor, mos_gate_charge_C

# 작업 308a: DC Motor, Shunt Motor, Universal Motor, Compound Motor, Machine Inertia.
include("brushed_motors.jl")
include("case_registry_308a.jl")

export EEDCMotor, ShuntMotor, UniversalMotor, CompoundMotor, MachineInertia
export dc_motor_stall_parameters, dc_motor_rated_parameters, shunt_motor_rated_parameters, universal_motor_parameters

# 작업 306b: 3상 원천, RLC (Three-Phase), Wye·Delta-Connected Load, 3상 연결 블록.
include("three_phase.jl")
include("case_registry_306b.jl")

export ElectricalReference, OpenCircuitThreePhase, GroundedNeutral, FloatingNeutral, NeutralPort, DeltaReference,
       PhaseSplitter, PhasePermute
export ThreePhaseVoltageSource, ThreePhaseCurrentSource, ControlledThreePhaseSource, three_phase_source_impedance
export RLCBranch, RLCThreePhase, ThreePhaseLoad, three_phase_load_branch

# 작업 305a: Finite-Gain Op-Amp, Band-Limited Op-Amp, Multiplier, Comparator.
include("integrated_circuits.jl")
include("case_registry_305a.jl")

export FiniteGainOpAmp, BandLimitedOpAmp, EEMultiplier, EEComparator, multiplier_demand_V

# 작업 305b: CMOS NOT, Buffer, AND, NAND, OR, NOR, XOR, Schmitt Trigger.
include("logic_gates.jl")
include("case_registry_305b.jl")

export CMOSLogicGate, SchmittTrigger, LogicOutputStage, logic_output

# 작업 305c: D Flip-Flop, D Latch, S-R Latch.
include("sequential_logic.jl")
include("case_registry_305c.jl")

export DFlipFlop, DLatch, SRLatch, sequential_next_q

# 작업 305d: OTA, Voltage-Controlled Oscillator, Controlled PWM Voltage.
include("signal_ics.jl")
include("case_registry_305d.jl")

export OTA, VoltageControlledOscillator, ControlledPWMVoltage, vco_frequency_deviation_Hz, pwm_duty_cycle

# 작업 307a: Crystal, Supercapacitor, Diffusion Resistor.
include("special_passives.jl")
include("case_registry_307a.jl")

export Crystal, crystal_motional_inductance_H, Supercapacitor, DiffusionResistor, diffusion_resistance_Ohm

# 작업 309a: Center-Tapped Transformer, Transmission Line (집중 정수).
include("transformers_lines.jl")
include("case_registry_309a.jl")

export ElectricalShort, IdealMultiWindingTransformer, CenterTappedTransformer, TransmissionLine

# 작업 309b: Coupled Lines (Pair), Coupled Lines (Three-Phase).
include("coupled_lines.jl")
include("case_registry_309b.jl")

export CoupledLines, CoupledLinesPair, CoupledLinesThreePhase

# 작업 310a: Average-Value DC-DC Converter, Average-Value Rectifier·Inverter (Three-Phase).
include("average_converters.jl")
include("case_registry_310a.jl")

export AverageValueDCDCConverter, dcdc_voltage_ratio, AverageValueRectifier, AverageValueInverter

# 작업 310b: PMSM, Synchronous Reluctance Machine.
include("synchronous_machines_pm.jl")
include("case_registry_310b.jl")

export PMSM, SynchronousReluctanceMachine, synchronous_machine_dq_inductances, BLDC, bldc_trapezoid_table

# 작업 310c: Induction Machine Squirrel Cage, Induction Machine Wound Rotor.
include("induction_machines.jl")
include("case_registry_310c.jl")

export InductionMachineSquirrelCage, InductionMachineWoundRotor, induction_machine_axis_inductance

# 작업 310d: Stepper Motor, Unipolar Stepper Motor.
include("stepper_motors.jl")
include("case_registry_310d.jl")

export StepperMotor, UnipolarStepperMotor

# 작업 310f: Wye·Delta-Connected Variable Load, Wye-Connected Variable Load (lagging).
include("variable_loads.jl")
include("case_registry_310f.jl")

export VariableLoadThreePhase, variable_load_conductance, VariableLoadLaggingThreePhase, variable_load_lagging_rl

# 작업 310g: Nonlinear Inductor.
include("nonlinear_inductor.jl")
include("case_registry_310g.jl")

export NonlinearInductor, nonlinear_inductor_current

# 작업 310h: Winding.
include("magnetic_winding.jl")
include("case_registry_310h.jl")

export Winding

# 작업 310i: Nonlinear Reluctance, Eddy Current.
include("magnetic_elements_ee.jl")
include("case_registry_310i.jl")

export NonlinearReluctance, nonlinear_reluctance_flux, EddyCurrent

# 작업 310j: Battery (Table-Based).
include("table_battery.jl")
include("case_registry_310j.jl")

export TableBattery, table_battery_value, table_battery_series_resistance_Ohm

# 작업 310k: Circuit Breaker (with arc).
include("arc_breaker.jl")
include("case_registry_310k.jl")

export ArcCircuitBreaker, arc_log_conductance_rate

# 작업 310l: Fault, Fault (Three-Phase).
include("faults.jl")
include("case_registry_310l.jl")

export Fault, FaultThreePhase, FaultTrigger, fault_trigger_mode, fault_three_phase_conductances

# 작업 310m: Switched Reluctance Machine, Switched Reluctance Machine (Multi-Phase).
include("switched_reluctance.jl")
include("case_registry_310m.jl")

export SwitchedReluctanceMachine, srm_shape, srm_current, srm_phase_torque

# 작업 310n: Constant Current Load (Three-Phase).
include("constant_current_load.jl")
include("case_registry_310n.jl")

export ConstantCurrentLoadThreePhase, constant_current_load_conductance

# 작업 320a: Battery Equivalent Circuit (Simscape Battery).
include("battery_equivalent_circuit.jl")
include("case_registry_320a.jl")

export BatteryEquivalentCircuit, BatteryTable, battery_table, battery_lookup, battery_capacity_C, battery_resistance,
    battery_open_circuit_voltage, battery_heat_generation_W

# 작업 320b: Battery Cyclers (Charger, Discharger, Cycler).
include("battery_cyclers.jl")
include("case_registry_320b.jl")

export BatteryCharger, BatteryDischarger, BatteryCycler

# 작업 320c: Battery HIL (Active Interface, Passive Interface, Passive Balancing Interface).
include("battery_hil.jl")
include("case_registry_320c.jl")

export BatteryHILInterface, BatteryActiveInterface, BatteryPassiveInterface, BatteryPassiveBalancingInterface

# 작업 320d: Fuel Cell Equivalent Circuit (Simscape Battery).
include("fuel_cell.jl")
include("case_registry_320d.jl")

export FuelCellEquivalentCircuit, fuel_cell_lambda_from_humidity, fuel_cell_conductivity_S_m,
    fuel_cell_overpotential_V, fuel_cell_membrane_resistance_Ohm, fuel_cell_diffusion_m2_s, fuel_cell_drag_coefficient

# 작업 320e: 냉각판 (Edge Cooling, Parallel Channels, U-shaped Channels).
include("cooling_plates.jl")
include("case_registry_320e.jl")

export BatteryCoolingPlate, EEMeanTemperatureSensor, cooling_plate_weights, cooling_channel_rows, cooling_pipe_layout

# 작업 310o: 다상·선형·dq0·단상 PMSM (Four-Phase, Five-Phase, Six-Phase, PMLSM, PMSM (DQ0), Single-Phase).
include("pmsm_multiphase.jl")
include("case_registry_310o.jl")

export EEMultiphasePMSM, PMSMFourPhase, PMSMFivePhase, PMSMSixPhase, PMLSM, PMSMDQ0, PMSMSinglePhase,
    multiphase_dq_inductances, multiphase_phase_currents

# 작업 310p: SPICE NPN, SPICE PNP (Gummel-Poon).
include("spice_bjt.jl")
include("case_registry_310p.jl")

export SpiceBipolarCore, SpiceBipolarTransistor, SpiceNPN, SpicePNP, spice_bjt_static, spice_bjt_base_resistance_Ohm,
    spice_depletion_charge_C, spice_bjt_substrate_capacitance_F, spice_junction_potential_V

# 작업 310q: SPICE NJFET, SPICE PJFET.
include("spice_jfet.jl")
include("case_registry_310q.jl")

export SpiceJFETCore, SpiceJFET, SpiceNJFET, SpicePJFET, spice_jfet_channel_A

# 작업 310r: SPICE NMOS, SPICE PMOS (Level 1, Level 3).
include("spice_mos.jl")
include("case_registry_310r.jl")

export SpiceMOSCapacitor, SpiceMOSCore, SpiceMOS, SpiceNMOS, SpicePMOS, spice_mos_channel_A

# 작업 310s: Machine Mechanical Power.
include("machine_mechanical_power.jl")
include("case_registry_310s.jl")

export MachineMechanicalPower, machine_mechanical_torque_N_m

# 작업 310t: Variable Gap Capacitor.
include("variable_gap_capacitor.jl")
include("case_registry_310t.jl")

export VariableGapCapacitor, variable_gap_capacitance_F, variable_gap_force_N

# 작업 310u: Programmable Voltage Source, Programmable Voltage Source (Three-Phase).
include("programmable_sources.jl")
include("case_registry_310u.jl")

export ProgrammableVariation, ProgrammableWaveform, ProgrammableVoltageSource, ProgrammableVoltageSourceThreePhase,
    programmable_value_rate, programmable_integral

# 작업 310v: Load Flow Source (Swing, 직렬 임피던스 원천).
include("load_flow_source.jl")
include("case_registry_310v.jl")

export LoadFlowSource

# 작업 310w: Transmission Line (Three-Phase).
include("transmission_line_three_phase.jl")
include("case_registry_310w.jl")

export TransmissionLineThreePhase, transmission_line_sequence_to_physical

# 작업 310x: Passive Harmonic Filter (Three-Phase).
include("passive_harmonic_filter.jl")
include("case_registry_310x.jl")

export PassiveHarmonicFilterThreePhase, passive_harmonic_filter_values

# 작업 310y: Wind Turbine (Mechanical).
include("wind_turbine.jl")
include("case_registry_310y.jl")

export WindTurbineMechanical, wind_turbine_power_coefficient, wind_turbine_torque_N_m

# 작업 310z: Piezo Stack.
include("piezo_stack.jl")
include("case_registry_310z.jl")

export PiezoStack, PiezoStackCore, piezo_stack_coefficients

# 작업 311a: Piezo Bender.
include("piezo_bender.jl")
include("case_registry_311a.jl")

export PiezoBender, piezo_bender_material

# 작업 311b: Solenoid.
include("solenoid.jl")
include("case_registry_311b.jl")

export Solenoid, solenoid_inductance_constants, solenoid_plunger_force_N

# 작업 311c: Busbar, Busbar (DC), Cable and Connectors.
include("connectors.jl")
include("case_registry_311c.jl")

export BusbarThreePhase, BusbarDC, CableAndConnectors, awg_diameter_m, cable_conductor_values

# 작업 311d: Buck Converter, Boost Converter, Buck-Boost Converter.
include("dc_dc_converters.jl")
include("case_registry_311d.jl")

export DCDCConverter, BuckConverter, BoostConverter, BuckBoostConverter

# 작업 311e: One-Quadrant, Two-Quadrant, Four-Quadrant Chopper.
include("choppers.jl")
include("case_registry_311e.jl")

export OneQuadrantChopper, TwoQuadrantChopper, FourQuadrantChopper

# 작업 311f: Converter (Three-Phase), Rectifier (Three-Phase).
include("three_phase_converters.jl")
include("case_registry_311f.jl")

export ConverterThreePhase, RectifierThreePhase

# 작업 311g: Three-Level Converter (Three-Phase).
include("three_level_converter.jl")
include("case_registry_311g.jl")

export ThreeLevelConverterThreePhase

# 작업 311h: Bidirectional DC-DC Converter.
include("bidirectional_dc_dc.jl")
include("case_registry_311h.jl")

export BidirectionalDCDCConverter

# 작업 311i: AC-DC Converter (Three-Phase).
include("ac_dc_converter.jl")
include("case_registry_311i.jl")

export ACDCConverterThreePhase

# 작업 311j: Constant Power Load (Three-Phase), Dynamic Load (Three-Phase).
include("power_loads_three_phase.jl")
include("case_registry_311j.jl")

export ConstantPowerLoadThreePhase, DynamicLoadThreePhase

# 작업 311k: Push-Pull Output.
include("push_pull_output.jl")
include("case_registry_311k.jl")

export PushPullOutput, PushPullDrive

# 작업 311l: Semiconductor Switch Selector (Switch).
include("switch_selector.jl")
include("case_registry_311l.jl")

export SemiconductorSwitchSelector

# 작업 311m: Average-Value Chopper.
include("average_value_chopper.jl")
include("case_registry_311m.jl")

export AverageValueChopper

# 작업 311n: Timer.
include("timer.jl")
include("case_registry_311n.jl")

export ElectricalTimer

# 작업 311o: Battery Single Particle.
include("battery_single_particle.jl")
include("case_registry_311o.jl")

export BatterySingleParticle

# 작업 311p: Two-Winding Transformer (Three-Phase).
include("transformers_three_phase.jl")
include("case_registry_311p.jl")

export TwoWindingTransformerThreePhase

# 작업 311q: Three-Winding Transformer (Three-Phase) (같은 파일 transformers_three_phase.jl).
include("case_registry_311q.jl")

export ThreeWindingTransformerThreePhase

# 작업 311r: Earthing Transformer.
include("earthing_transformer.jl")
include("case_registry_311r.jl")

export EarthingTransformer

# 작업 311s: Zigzag-Delta-Wye Transformer.
include("zigzag_transformer.jl")
include("case_registry_311s.jl")

export ZigzagDeltaWyeTransformer

# 작업 311t: Tap-Changing Transformer.
include("tap_changing_transformer.jl")
include("case_registry_311t.jl")

export TapChangingTransformer

# 작업 311u: Phase-Shifting Transformer.
include("phase_shifting_transformer.jl")
include("case_registry_311u.jl")

export PhaseShiftingTransformer

# 작업 311v: Nonlinear Transformer, Three-Winding Nonlinear Transformer.
include("nonlinear_transformers.jl")
include("case_registry_311v.jl")

export NonlinearTransformer, ThreeWindingNonlinearTransformer

# 작업 311x: H-Bridge, Average-Value Voltage Source Converter (Three-Phase) (3상 변압기 포화는 transformers_three_phase.jl).
include("h_bridge.jl")
include("average_value_vsc.jl")
include("case_registry_311x.jl")

export HBridge, AverageValueVoltageSourceConverterThreePhase

# 작업 311y: Synchronous Machine Round Rotor, Salient Pole, Model 1.0.
include("synchronous_machines_wound.jl")
include("case_registry_311y.jl")

export SynchronousMachineRoundRotor, SynchronousMachineSalientPole, SynchronousMachineModel1,
    SimplifiedSynchronousMachine, FullyDifferentialOpAmp

# 작업 312a: Synchronous Machine Model 2.1, GENTPJ.
include("synchronous_machines_subtransient.jl")
include("case_registry_312a.jl")

export SynchronousMachineModel21, SynchronousMachineGENTPJ

# 작업 312b: Induction Machine (Single-Phase).
include("induction_machine_single_phase.jl")
include("case_registry_312b.jl")
include("fully_differential_op_amp.jl")
include("case_registry_312d.jl")

export InductionMachineSinglePhase

include("synchronous_machine_six_phase.jl")
include("case_registry_312i.jl")

export SynchronousMachineSixPhase

include("simplified_induction_motor.jl")
include("synchronous_machine_field_circuit.jl")
include("machine_measurement.jl")
include("dc_cable.jl")
include("ac_cable_three_phase.jl")
include("overhead_line_frequency_dependent.jl")
include("gate_multiplexer.jl")
include("fuel_cell_electrolyzer.jl")
include("regulated_dc_dc.jl")
include("thyristor.jl")
include("dynamic_load.jl")
include("stepper_drivers.jl")
include("magnetic_core.jl")
include("magnetic_core_fit.jl")
include("modular_multilevel.jl")
include("rc_servo.jl")
include("igbt.jl")
include("igbt_series_capacitors.jl")
include("event_igbt.jl")
include("ldmos.jl")
include("spice_nigbt.jl")
include("case_registry_312k.jl")
include("case_registry_312l.jl")
include("case_registry_312m.jl")
include("case_registry_312n.jl")
include("case_registry_312o.jl")
include("case_registry_312p.jl")
include("case_registry_312q.jl")
include("case_registry_312r.jl")
include("case_registry_312u.jl")
include("case_registry_312v.jl")
include("case_registry_312x.jl")
include("case_registry_312y.jl")
include("average_value_vsc_single_phase.jl")
include("simplified_generator.jl")
include("hybrid_excitation_pmsm.jl")
include("case_registry_312z.jl")
include("generic_actuators.jl")
include("piezo_actuators.jl")
include("case_registry_313a.jl")
include("rotating_air_gap.jl")
include("case_registry_313b.jl")
include("fem_actuators.jl")
include("motor_drive_system_level.jl")
include("case_registry_313d.jl")
include("environment_parameters.jl")
include("case_registry_313e.jl")

export SimplifiedInductionMotor, SynchronousMachineFieldCircuit, MachineMeasurement, DCCable, ACCableThreePhase,
    OverheadLineFrequencyDependent, GateMultiplexer, NodeArrayConnector, FuelCell, Electrolyzer,
    RegulatedDCDCConverter, Thyristor, ThyristorEquivalent, TabulatedThyristor,
    DynamicLoad, DynamicLoadDC, DynamicLoadAC, StepperMotorDriver, UnipolarStepperMotorDriver, MagneticCore,
    ModularMultilevelConverterArm, ModularMultilevelConverterLeg, ModularMultilevelConverterThreePhase,
    ModularMultilevelConverter, EEMMCArmEquivalent, RCServo,
    NChannelIGBT, EEIGBTCore, EventIGBT, LDMOSFET, NChannelLDMOS, PChannelLDMOS, EELDMOSCore,
    SpiceNIGBT, EENIGBTCore
export AverageValueVoltageSourceConverter, SimplifiedGenerator, HybridExcitationPMSM
export EEGenericActuator, GenericRotaryActuator, GenericLinearActuator, EEPiezoActuator, PiezoRotaryActuator,
    PiezoLinearActuator
export RotatingAirGap, MagneticRotor
include("fem_tables.jl")
include("fem_pmsm.jl")
include("fem_synchronous_machine.jl")
include("fem_induction_machine.jl")
include("case_registry_313c.jl")
export FEMTable, FEMParameterizedPMSM, FEMParameterizedSynchronousMachine, FEMParameterizedInductionMachine
export EEFEMActuator, FEMLinearActuator, FEMRotaryActuator, FEMActuatorSurface
export MotorDriveSystemLevel
export EnvironmentParameters, SpiceDCCurrentSourceGMIN
