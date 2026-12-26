# 작업 폴더 lib_driveline (Simscape Driveline)의 블록 파일을 연결한다.
# 이 작업 폴더의 스레드만 이 파일을 고친다. include와 export만 쓴다.

include("parameter_checks.jl")
include("tabulated_curve.jl")
include("springs_dampers.jl")
include("torsional_spring_damper.jl")

export TabulatedCurve, SmoothCurve, PolynomialCurve, curve_value, curve_value_slope, nonlinear_characteristic
export TabulatedSpring, TabulatedDamper, VariableSpring, VariableDamper
export NonlinearRotationalSpring, NonlinearTranslationalSpring, NonlinearRotationalDamper,
       NonlinearTranslationalDamper, VariableRotationalSpring, VariableTranslationalSpring,
       VariableRotationalDamper, VariableTranslationalDamper, TorsionalSpringDamper, ShockAbsorber,
       ConstantFriction, SpringFrictionStop

include("sinusoidal_sources.jl")
include("noise_sources.jl")
include("power_sensors.jl")

export SinusoidalWave, SinusoidalFlowSource, SinusoidalAcrossSource
export SinusoidalTorqueSource, SinusoidalForceSource, SinusoidalRotationalVelocitySource,
       SinusoidalTranslationalVelocitySource
export NoiseSequence, noise_value, noise_at_time, NoiseFlowSource, NoiseAcrossSource
export TorqueNoiseSource, ForceNoiseSource, RotationalVelocityNoiseSource, TranslationalVelocityNoiseSource
export PowerSensor, RotationalPowerSensor, TranslationalPowerSensor

include("ratio_couplings.jl")
include("torque_converter.jl")
include("flexible_shaft.jl")

export VariableRatioTransmission, UniversalJoint, universal_joint_ratio
export TorqueConverter, torque_converter_speed_ratio, torque_converter_torques, TwoModeTorqueConverter,
       two_mode_converter_torques
export FlexibleShaft

include("cable_rope.jl")
include("air_spring.jl")

export Cable, RopeDrum, RopeDrumConstraint, cable_tension, AirSpring, air_spring_force

include("vehicle_body.jl")
include("tires.jl")

export checked_positive_parameter, checked_nonnegative_parameter
export VehicleBody, vehicle_drag_force
export MagicFormulaCoefficients, MagicFormulaPeak, MagicFormulaPacejka, magic_formula, magic_curve,
       magic_formula_force, smooth_saturation, tire_slip, MagicFormulaTread, WheelAxle,
       TireRoadInteractionMagicFormula, TireMagicFormula,
       TireSimple

include("generic_engine.jl")
include("propellers.jl")
include("wind_turbine.jl")

export GenericEngine, engine_maximum_torque
export Propeller, AerodynamicPropeller, MarinePropeller, propeller_loads
export WindTurbine, wind_turbine_torque

include("transmissions.jl")

export transmission_schedule_row, ScheduledClutch, DrivelineTransmission, transmission_clutch_count
export CaseReference, TenSpeedTransmission, FourSpeedCRCRTransmission, FourSpeedRavigneauxTransmission,
       SixSpeedLepelletierTransmission, SevenSpeedLepelletierTransmission, EightSpeedTransmission,
       NineSpeedTransmission

include("limited_slip_differential.jl")

export SlipSpeedFriction, LimitedSlipDifferential

include("variable_loads.jl")

export VariableStorage, VariableInertia, VariableMass, UnbalancedLoad, unbalanced_inertia
export RollingResistance, rolling_resistance_force, RoadProfile, road_incline
export LongitudinalVehicle, longitudinal_resistance

include("tire_friction.jl")

export TireSlipOutput, TireFrictionParameterized

include("three_axle_vehicle.jl")

export ThreeAxleVehicleBody, three_axle_forces

include("chain_belt.jl")

export GroundViscous, IdealWrapLink, FlexibleChain, chain_spring_force, ChainDrive, BeltDrive, Rod

include("battery.jl")

export SystemLevelBattery, battery_voltage

include("motor_drive.jl")

export MotorDrive, motor_torque_limit, motor_electric_torque

include("crankshaft.jl")

export Crankshaft, crank_torque

include("engine_parts.jl")

export ExhaustManifoldThermal, IgnitionTrigger, Bearing, bearing_friction, bearing_torque
export PistonEngine, Piston, piston_torque, AirIntake, throttle_area_coefficients, throttle_mass_flow

include("belt_pulley.jl")

export BeltPulley, BeltPulleyWithInertia, belt_pulley_from_case, belt_capstan_ratio, belt_modal_guard

include("gear_transmission.jl")

export GearTransmission, selected_gear, gear_transmission_ratio, gear_transmission_efficiency,
       gear_transmission_loss_factor

include("si_combustion_cylinder.jl")
include("spark_ignition_engine.jl")

export SICombustionCylinder, si_cylinder_volume, SparkIgnitionEngine, add_spark_ignition_engine!,
       connect_spark_ignition_engine!, network_signal_offsets

include("case_registry.jl")
