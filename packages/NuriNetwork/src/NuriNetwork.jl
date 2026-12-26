# 분야 공통 회로망과 전기·기계·열·자기 부품을 연결한다.
module NuriNetwork

include("domains.jl")
include("component_interface.jl")
include("local_view.jl")
include("physical_network.jl")
include("initial_displacements.jl")
include("domain_parameters.jl")
include("composite_component.jl")
include("dependent_states.jl")
include("varying_constraints.jl")
include("network_linearization.jl")
include("algebraic_solve.jl")
include("jacobian_sinks.jl")
include("sparse_algebraic_solve.jl")
include("network_dependencies.jl")
include("mode_settling.jl")
include("network_block.jl")
include("linearized_solve.jl")
include("filtered_inputs.jl")
include("fixed_inputs.jl")
include("impulse_reset.jl")
include("electrical_passive.jl")
include("electrical_sources.jl")
include("electrical_sensors.jl")
include("electrical_reference_elements.jl")
include("electrical_twoports.jl")
include("electrical_controlled_sources.jl")
include("electrical_switching.jl")
include("electrical_nonlinear_elements.jl")
include("electrical_mutual_inductor.jl")
include("diodes.jl")
include("mechanical_translational.jl")
include("mechanical_rotational.jl")
include("mechanical_sources_sensors.jl")
include("multibody_interfaces.jl")
include("mechanical_rotational_ab.jl")
include("mechanical_rotational_ab_sources_sensors.jl")
include("rotational_interface_ab.jl")
include("mechanical_translational_pb.jl")
include("mechanical_translational_pb_sources_sensors.jl")
include("translational_interface_pb.jl")
include("friction.jl")
include("hard_stops.jl")
include("friction_ab_pb.jl")
include("hard_stops_ab_pb.jl")
include("angle_length_actuators.jl")
include("wheel_axle_ab_pb.jl")
include("cam_follower_ab_pb.jl")
include("isothermal_liquid_properties.jl")
include("isothermal_liquid_elements.jl")
include("isothermal_liquid_sources_sensors.jl")
include("isothermal_liquid_pipe.jl")
include("isothermal_liquid_converters.jl")
include("thermal_liquid_properties.jl")
include("thermal_liquid_water.jl")
include("thermal_liquid_convection.jl")
include("thermal_liquid_elements.jl")
include("thermal_liquid_sources_sensors.jl")
include("thermal_liquid_pipe.jl")
include("thermal_liquid_converters.jl")
include("incompressible_thermal_liquid.jl")
include("thermal_liquid_external_part.jl")
include("local_dual.jl")
include("gas_properties.jl")
include("gas_convection.jl")
include("gas_elements.jl")
include("gas_sources_sensors.jl")
include("gas_pipe.jl")
include("gas_converters.jl")
include("moist_air_tables.jl")
include("moist_air_properties.jl")
include("moist_air_convection.jl")
include("moist_air_moisture_sources.jl")
include("moist_air_pipe.jl")
include("moist_air_converters.jl")
include("moist_air_elements.jl")
include("moist_air_sensors.jl")
include("moist_air_sources.jl")
include("moist_air_mixture/mixture_properties.jl")
include("moist_air_mixture/mixture_ports.jl")
include("moist_air_mixture/mixture_elements.jl")
include("moist_air_mixture/mixture_volumes.jl")
include("moist_air_mixture/mixture_sources.jl")
include("moist_air_mixture/mixture_sensors.jl")
include("two_phase_water.jl")
include("two_phase_density_derivatives.jl")
include("two_phase_properties.jl")
include("two_phase_elements.jl")
include("two_phase_control_volume_restriction.jl")
include("two_phase_sensors.jl")
include("two_phase_property_sensors.jl")
include("two_phase_sources.jl")
include("two_phase_pipe.jl")
include("two_phase_converters.jl")
include("hydraulic_properties.jl")
include("hydraulic_elements.jl")
include("hydraulic_chambers.jl")
include("hydraulic_sources_sensors.jl")
include("hydraulic_converters.jl")
include("friction_clutches.jl")
include("cone_clutch.jl")
include("drum_brakes.jl")
include("disc_brake.jl")
include("detents.jl")
include("dog_clutch.jl")
include("backlash_dog_clutch.jl")
include("modal_dog_clutch.jl")
include("friction_dog_clutch.jl")
include("synchronizer.jl")
include("mechanisms.jl")
include("gear_loss.jl")
include("gears.jl")
include("gear_load_loss.jl")
include("variable_efficiency_gear.jl")
include("gear_backlash.jl")
include("gear_blocks.jl")
include("slider_crank.jl")
include("free_ends.jl")
include("thermal_elements.jl")
include("thermal_friction_clutch.jl")
include("planetary_mesh.jl")
include("planetary_gears.jl")
include("gear_assemblies.jl")
include("thermal_sources_sensors.jl")
include("magnetic_elements.jl")
include("magnetic_sources_sensors.jl")
include("reluctance_force_actuator.jl")
include("equation_delays.jl")
include("equation_tape.jl")
include("equation_constraints.jl")
include("equation_modes.jl")
include("equation_component.jl")
include("signal_ports.jl")
include("moist_air_mixture/mixture_case.jl")
include("network_case.jl")

export Domain, Electrical, Component, LocalView, NetworkPoint, PhysicalNetwork, NetworkBlock, add_component!, FilteredInputs, SignalPorts
export NetworkLinearSolver, DenseNetworkSolver, SparseNetworkSolver
export MechanicalTranslational, MechanicalRotational, Thermal, Magnetic
export MechanicalRotationalAB, has_displacement, initial_displacement_links, derived_displacement_links
export MechanicalTranslationalPB, has_domain_parameters, default_domain_parameters, domain_parameter_source,
       with_domain_parameters
export port_domains, component_states, component_internals, component_inputs, component_outputs, component_guards,
       is_linear, has_state_dependent_coefficients, initial_states, evaluate!, state_derivatives!,
       component_outputs!, guards!, guard_directions, crosses_from_rest,
       initial_mode, next_mode, settled_mode, newton_step_scale, limit_newton_step!, time_derivative!
export velocity_reset, reset_free_mode, reset_probe_mode, reset_channel_velocity, reset_channel_state,
       momentum_states, mode_after_reset, resolves_after_reset, resets_while_settling,
       rechecks_after_event
export across, internal, state, input, add_flow!, add_equation!, add_jacobian!,
       stamp_conductance!, stamp_internal_flow!, stamp_across_difference!
export Resistor, Capacitor, Inductor, DCVoltageSource, ACVoltageSource, ControlledVoltageSource,
       DCCurrentSource, ACCurrentSource, ControlledCurrentSource, VoltageSensor, CurrentSensor,
       PiecewiseLinearDiode, ideal_diode, ExponentialDiode
export FloatingReference, InfiniteResistance, OpenCircuit, Gyrator, IdealTransformer, OpAmp,
       RotationalElectromechanicalConverter, TranslationalElectromechanicalConverter,
       VoltageControlledVoltageSource, VoltageControlledCurrentSource,
       CurrentControlledVoltageSource, CurrentControlledCurrentSource
export ElectricalSwitch, VariableResistor, Memristor, MutualInductor, ElectricalThermalResistor
export Mass, Inertia, TranslationalSpring, RotationalSpring, TranslationalDamper, RotationalDamper,
       TranslationalInerter, RotationalInerter, ControlledForceSource, ControlledTorqueSource,
       ControlledVelocitySource, ControlledAngularVelocitySource, TranslationalMotionSensor,
       RotationalMotionSensor, ForceSensor, TorqueSensor
export InertiaAB, RotationalSpringAB, RotationalDamperAB, RotationalInerterAB, RotationalSpacerAB,
       InitialRelativeAngleAB, TorqueActuatorAB, ExternalTorqueSourceAB, AngularVelocityActuatorAB,
       ExternalAngularVelocitySourceAB, RotationalMotionSensorAB, TorqueSensorAB, RotationalInterfaceAB
export MassPB, MassWithLengthPB, TranslationalSpringPB, TranslationalDamperPB, TranslationalSpacerPB,
       InitialLengthPB, ForceActuatorPB, ExternalForceSourcePB, TranslationalVelocityActuatorPB,
       ExternalTranslationalVelocitySourcePB, TranslationalMotionSensorPB, ForceSensorPB,
       TranslationalInterfacePB, MechanicalTranslationalPropertiesPB
export TranslationalFriction, RotationalFriction, TranslationalHardStop, RotationalHardStop
export RotationalFrictionAB, InertiaWithFrictionAB, RotationalHardStopAB,
       TranslationalFrictionPB, MassWithFrictionPB, MassWithLengthFrictionPB, TranslationalHardStopPB
export RelativeAngleActuatorAB, LengthActuatorPB
export WheelAndAxleABPB
export RotationalMultibodyInterface, TranslationalMultibodyInterface
export CamAndFollowerABPB
export IsothermalLiquid, IsothermalLiquidFluid, IsothermalLiquidPropertiesIL, ReservoirIL, CapIL,
    InfiniteFlowResistanceIL, LaminarLeakageIL, FlowResistanceIL, LocalRestrictionIL, ConstantVolumeChamberIL,
    PressureSourceIL, FlowRateSourceIL, PressureSensorIL, FlowRateSensorIL, LiquidPropertiesSensorIL, PipeIL,
    TranslationalMechanicalConverterIL, RotationalMechanicalConverterIL, TranslationalMechanicalConverterILPB
export ThermalLiquid, ThermalLiquidEnergy, THERMAL_LIQUID_ENERGY_SUFFIX, ThermalLiquidFluid, ThermalLiquidSettingsTL,
    ReservoirTL, CapTL, InfiniteFlowResistanceTL, FlowResistanceTL, LocalRestrictionTL, ConstantVolumeChamberTL,
    PressureSourceTL, FlowRateSourceTL, FlowRateSensorTL, PressureTemperatureSensorTL,
    ThermodynamicPropertiesSensorTL, TransportPropertiesSensorTL, port_node_suffixes, initial_internals,
    PipeTL, TranslationalMechanicalConverterTL, RotationalMechanicalConverterTL,
    ExternalPartTL, set_external_part!, ramp_external_part!, external_parts
export Gas, GasEnergy, GasModel, PerfectGas, SemiperfectGas, RealGas, GasProperties, GasPropertiesG, ReservoirG, CapG,
    InfiniteFlowResistanceG, FlowResistanceG, LocalRestrictionG, ConstantVolumeChamberG, PressureSourceG,
    FlowRateSourceG, FlowRateSensorG, MachNumberSensorG, PressureTemperatureSensorG, ThermodynamicPropertiesSensorG,
    TransportPropertiesSensorG, PipeG, TranslationalMechanicalConverterG, RotationalMechanicalConverterG
export MoistAirSourceEnergy, MoistAirSourceWater, parameter_domain, port_parameter_group
export TwoPhase, TwoPhaseEnergy, TWO_PHASE_ENERGY_SUFFIX, TwoPhaseFluid, DEFAULT_TWO_PHASE_FLUID,
    water_two_phase_raw_tables, two_phase_density_derivatives, TwoPhaseFluidProperties2P, Reservoir2P, Cap2P,
    InfiniteFlowResistance2P, FlowResistance2P, LocalRestriction2P, ConstantVolumeChamber2P, FlowRateSensor2P,
    PressureInternalEnergySensor2P, SaturationPropertiesSensor2P, ThermodynamicPropertiesSensor2P,
    TransportPropertiesSensor2P, VaporQualitySensor2P, PressureSource2P, FlowRateSource2P, Pipe2P,
    TranslationalMechanicalConverter2P, RotationalMechanicalConverter2P
export MoistAir, MoistAirEnergy, MoistAirWater, MOIST_AIR_WATER_SUFFIX, MoistAirProperties, MoistAirPropertiesMA,
    DEFAULT_MOIST_AIR, moist_air_raw_tables, moist_air_default_temperatures, ReservoirMA, CapMA,
    InfiniteFlowResistanceMA, FlowResistanceMA, LocalRestrictionMA, ConstantVolumeChamberMA,
    PressureTemperatureSensorMA, FlowRateSensorMA, MoistureTraceGasSensorMA, ThermodynamicPropertiesSensorMA,
    PressureSourceMA, FlowRateSourceMA, MoistureSeparatorMA, MoistureSourceMA, TraceGasSourceMA, ChamberMoistureSource,
    PipeMA, TranslationalMechanicalConverterMA, RotationalMechanicalConverterMA, MechanicalConverterMA,
    TransportPropertiesSensorMA
export EquationComponent, PhysicalSignal, CustomDomain
export Hydraulic, HydraulicFluid, CustomHydraulicFluid, ConstantAreaHydraulicOrifice, VariableAreaHydraulicOrifice,
    LinearHydraulicResistance, FluidInertia, HydraulicCap, InfiniteHydraulicResistance, HydraulicResistiveTube,
    ConstantVolumeHydraulicChamber, VariableHydraulicChamber, HydraulicPistonChamber, HydraulicPressureSource,
    HydraulicFlowRateSource, HydraulicMassFlowRateSource, HydraulicPressureSensor, HydraulicFlowRateSensor,
    TranslationalHydroMechanicalConverter, RotationalHydroMechanicalConverter,
    InterfaceHIL
export FrictionClutch, FundamentalFrictionClutch, ThermalFrictionClutch, LogicControlledClutch, UnidirectionalClutch,
       LoadedContactRotationalFriction, LoadedContactTranslationalFriction, DiscFrictionClutch, ConeClutch
export BandBrake, DoubleShoeBrake, DiscBrake
export RotationalDetent, TranslationalDetent
export DogClutch, BacklashDogClutch, ModalDogClutch, FrictionDogClutch
export CompositeComponent, composite_port_domains, composite_parts, Synchronizer, DoubleSidedSynchronizer
export GearBox, Lever, WheelAndAxle, SimpleGear, RackAndPinion
export SimpleGearVariableEfficiency
export SimpleGearBacklash
export WormGear, Leadscrew, CycloidalDrive, SunPlanetBevel, SunPlanetWormGear
export ThermalGear, HarmonicDrive, Differential
export PlanetaryMesh, SunPlanet, RingPlanet, PlanetPlanet, PlanetaryGear, CompoundPlanetaryGear,
       DoublePinionPlanetaryGear, RavigneauxGear
export SliderCrank, RotationalFreeEnd, TranslationalFreeEnd
export ThermalMass, ThermalResistance, ConductiveHeatTransfer, ConvectiveHeatTransfer, RadiativeHeatTransfer,
       VariableThermalResistance, PerfectInsulator, InfiniteThermalResistance, HeatFlowRateSensor, TemperatureSensor,
       HeatFlowRateSource, ControlledHeatFlowRateSource, TemperatureSource, ControlledTemperatureSource
export FundamentalReluctance, Reluctance, PermanentMagnet, VariableReluctance, ElectromagneticConverter,
       MMFSource, ControlledMMFSource, FluxSource, ControlledFluxSource, FluxSensor, MMFSensor
export ReluctanceForceActuator
export register_network_component!

# 라이브러리 작업 폴더 (docs/lanes/README.md). 각 폴더는 자기 index.jl만 고친다.
include("lib_driveline/index.jl")
include("lib_electrical/index.jl")
include("lib_fluid_valves/index.jl")
include("lib_fluid_systems/index.jl")
include("lib_fluid_valves/case_registry.jl")

end
