# 작업 폴더 lib_fluid_systems (Simscape Fluids, Fluids (Hydraulics)의 관·작동기·펌프·탱크·열교환기·인터페이스)의 블록 파일을 연결한다.
# 이 작업 폴더의 스레드만 이 파일을 고친다. include와 export만 쓴다.

include("fitting_tables.jl")
include("il_fittings.jl")
include("il_pipe_bend.jl")
include("tl_fittings.jl")
include("gas_moist_air_fittings.jl")
include("tl_pipe_bend.jl")
include("gas_pipe_bend.jl")
include("ma_pipe_bend.jl")
include("il_pipe.jl")
include("il_displacement_machines.jl")
include("il_variable_machines.jl")
include("il_rotating.jl")
include("cylinder_friction.jl")
include("cylinder_cushion.jl")
include("il_rotary_actuators.jl")
include("il_linear_actuators.jl")
include("il_position_actuators.jl")
include("il_rotating_single.jl")
include("fluid_assembly.jl")
include("gas_liquid_actuator.jl")
include("volume_driven_chamber.jl")
include("tl_linear_actuators.jl")
include("thermal_gas_actuator.jl")
include("pneumatic_actuators.jl")
include("air_muscle.jl")
include("thermal_liquid_interface.jl")
include("network_interfaces.jl")
include("accumulator_il.jl")
include("accumulator_tl.jl")
include("tanks.jl")
include("pressurized_tanks.jl")
include("tl_displacement_machines.jl")
include("centrifugal_pumps.jl")
include("jet_pumps.jl")
include("two_phase_pumps.jl")
include("two_phase_displacement_pumps.jl")
include("fans.jl")
include("swash_plate.jl")
include("valve_plate.jl")
include("hydraulic_fittings.jl")
include("hydraulic_tee.jl")
include("resistive_pipe_lp.jl")
include("rotating_h.jl")
include("cylinder_aux_h.jl")
include("simple_cylinders_h.jl")
include("hydraulic_cylinders_h.jl")
include("hydraulic_rotary_h.jl")
include("accumulator_h.jl")
include("hydraulic_gas_actuator.jl")
include("reservoir_h.jl")
include("displacement_h.jl")
include("pressure_compensated_h.jl")
include("jet_pump_h.jl")
include("hydraulic_fluid_h.jl")
include("centrifugal_h.jl")
include("pressure_compensated_il.jl")
include("tanks_lp.jl")
include("pipelines_h.jl")
include("partial_lp.jl")
include("partial_pipes.jl")
include("junctions.jl")
include("turbines.jl")
include("pd_compressors.jl")
include("compressors.jl")
include("ejectors.jl")
include("heat_transfer.jl")
include("heat_interfaces.jl")
include("heat_exchangers.jl")
include("plate_exchangers.jl")
include("system_exchangers.jl")
include("water_presets.jl")
include("humid_exchangers.jl")
include("wet_exchanger.jl")
include("cooling_tower.jl")
include("tl_pipe.jl")

export LocalResistanceIL, ElbowIL, AreaChangeIL, PipeBendIL
export LocalResistanceTL, ElbowTL, AreaChangeTL
export ElbowG, ElbowMA, LocalResistanceMA
export PipeBendTL
export PipeBendG, PipeBendMA
export FluidsPipeIL, FluidsPipeTL
export FixedDisplacementPumpIL, FixedDisplacementMotorIL
export VariableDisplacementPumpIL, VariableDisplacementMotorIL
export RotatingChannelIL, RotatingCylinderForceIL
export CylinderFrictionIL, CylinderFrictionILPB, CylinderFrictionTL
export CylinderCushionIL, CylinderCushionILPB, CylinderCushionTL
export SingleActingRotaryActuatorIL, DoubleActingRotaryActuatorIL
export SingleActingActuatorIL, DoubleActingActuatorIL
export SingleActingActuatorILPB, DoubleActingActuatorILPB
export RotatingSingleActingActuatorIL
export DoubleActingActuatorGIL
export SingleActingActuatorTL, DoubleActingActuatorTL
export DoubleActingActuatorTLG
export SingleActingActuatorG, DoubleActingActuatorG, SingleActingActuatorMA, DoubleActingActuatorMA
export AirMuscleActuatorG
export InterfaceTLIL
export Interface2PG, Interface2PTL, InterfaceGMA, Interface2PMA
export GasChargedAccumulatorIL, SpringLoadedAccumulatorIL
export GasChargedAccumulatorTL
export TankIL, TankTL
export TankGIL, TankGTL
export FixedDisplacementPumpTL, FixedDisplacementMotorTL, VariableDisplacementPumpTL, VariableDisplacementMotorTL
export CentrifugalPumpIL, CentrifugalPumpTL
export JetPumpIL, JetPumpTL
export CentrifugalPump2P
export FixedDisplacementPump2P, VariableDisplacementPump2P
export FanG, FanMA
export SwashPlate, SwashPlateH, AngleSensorH
export ValvePlateOrificeIL, PortingPlateVariableOrificeH
export LocalResistanceH, ElbowH, SuddenAreaChangeH, GradualAreaChangeH, PipeBendH
export TJunctionH
export ResistivePipeLP, VariableElevationResistivePipeLP
export RotatingPipeH, CentrifugalForceH
export CylinderFrictionH, CylinderCushionH
export SingleActingHydraulicCylinderSimple, DoubleActingHydraulicCylinderSimple
export SingleActingHydraulicCylinder, DoubleActingHydraulicCylinder
export SingleActingRotaryActuatorH, DoubleActingRotaryActuatorH
export GasChargedAccumulatorH, SpringLoadedAccumulatorH
export DoubleActingActuatorHG
export ReservoirH
export FixedDisplacementPumpH, FixedDisplacementMotorH, VariableDisplacementPumpH, VariableDisplacementMotorH
export PressureCompensatedPumpH
export JetPumpH
export PredefinedHydraulicFluidH
export CentrifugalPumpH
export PressureCompensatedPumpIL
export ConstantHeadTankLP, TankLP
export HydraulicPipeline, HydraulicPipeLP, VariableElevationHydraulicPipeLP, SegmentedPipeline, SegmentedPipeLP
export PartiallyFilledVerticalPipeLP
export PartiallyFilledPipeIL, PartiallyFilledPipeTL
export TJunctionIL, YJunctionIL, CrossJunctionIL, TJunctionTL, YJunctionTL, CrossJunctionTL, TJunctionMA, YJunctionMA, CrossJunctionMA
export TurbineG, TurbineMA, Turbine2P
export PositiveDisplacementCompressorG, PositiveDisplacementCompressorMA, PositiveDisplacementCompressor2P
export CompressorG, CompressorMA, Compressor2P
export EjectorG, EjectorMA
export EffectivenessNTUHeatTransfer, SpecificDissipationHeatTransfer
export HeatExchangerInterfaceG, HeatExchangerInterfaceTL, SpecificDissipationHeatExchangerInterfaceG, SpecificDissipationHeatExchangerInterfaceTL
export HeatExchangerG, HeatExchangerTL, HeatExchangerGG, HeatExchangerGTL, HeatExchangerTLTL
export SpecificDissipationHeatExchangerG, SpecificDissipationHeatExchangerTL, SpecificDissipationHeatExchangerGG, SpecificDissipationHeatExchangerGTL, SpecificDissipationHeatExchangerTLTL
export PlateHeatExchangerTLTL, plate_initial_wall
export SystemLevelHeatExchangerGG, SystemLevelHeatExchangerTLTL, SystemLevelHeatExchangerTLG
export IsothermalLiquidPredefinedPropertiesIL, ThermalLiquidPropertiesTL, TwoPhaseFluidPredefinedProperties2P
export SystemLevelHeatExchangerMAMA, SystemLevelHeatExchangerTLMA
export HeatExchangerTLMA, wet_initial_wall
export CoolingTowerTLMA

include("receiver_2p.jl")
include("three_zone_pipe.jl")
export ReceiverAccumulator2P
export ThreeZonePipe2P

include("phase_exchange.jl")
include("phase_plate.jl")
export SystemLevelHeatExchanger2P2P
export CondenserEvaporator2PG
export SystemLevelCondenserEvaporator2PG
export CondenserEvaporator2PMA
export SystemLevelCondenserEvaporator2PMA
export CondenserEvaporatorTL2P
export PlateCondenserEvaporatorTL2P
export SystemLevelCondenserEvaporator2PTL

include("refrigeration_cycle.jl")
export SystemLevelRefrigerationCycle2P
