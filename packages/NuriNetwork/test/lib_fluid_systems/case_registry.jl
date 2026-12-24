# 작업 501–504 케이스 파일 등록: 유체 이음·관·펌프·탱크·작동기 부품을 케이스 파일 (CLI)에서 만들고 푼다.

const FLUID_CASE_KINDS = Dict(
    "local_resistance_il" => LocalResistanceIL, "local_resistance_tl" => LocalResistanceTL,
    "local_resistance_ma" => LocalResistanceMA, "elbow_il" => ElbowIL, "elbow_tl" => ElbowTL, "elbow_g" => ElbowG,
    "elbow_ma" => ElbowMA, "area_change_il" => AreaChangeIL, "area_change_tl" => AreaChangeTL,
    "pipe_bend_il" => PipeBendIL, "pipe_bend_tl" => PipeBendTL, "pipe_bend_g" => PipeBendG, "pipe_bend_ma" => PipeBendMA,
    "fluids_pipe_il" => FluidsPipeIL, "fluids_pipe_tl" => FluidsPipeTL, "partially_filled_pipe_il" => PartiallyFilledPipeIL,
    "partially_filled_pipe_tl" => PartiallyFilledPipeTL,
    "fixed_displacement_pump_il" => FixedDisplacementPumpIL, "fixed_displacement_motor_il" => FixedDisplacementMotorIL,
    "variable_displacement_pump_il" => VariableDisplacementPumpIL,
    "variable_displacement_motor_il" => VariableDisplacementMotorIL,
    "fixed_displacement_pump_tl" => FixedDisplacementPumpTL, "fixed_displacement_motor_tl" => FixedDisplacementMotorTL,
    "variable_displacement_pump_tl" => VariableDisplacementPumpTL,
    "variable_displacement_motor_tl" => VariableDisplacementMotorTL, "centrifugal_pump_il" => CentrifugalPumpIL,
    "centrifugal_pump_tl" => CentrifugalPumpTL, "jet_pump_il" => JetPumpIL, "jet_pump_tl" => JetPumpTL,
    "pressure_compensated_pump_il" => PressureCompensatedPumpIL, "swash_plate" => SwashPlate,
    "valve_plate_orifice_il" => ValvePlateOrificeIL, "tank_il" => TankIL, "gas_charged_accumulator_tl" => GasChargedAccumulatorTL,
    "tank_tl" => TankTL, "tank_g_il" => TankGIL, "tank_g_tl" => TankGTL, "rotating_channel_il" => RotatingChannelIL,
    "rotating_cylinder_force_il" => RotatingCylinderForceIL, "cylinder_friction_il" => CylinderFrictionIL,
    "cylinder_friction_tl" => CylinderFrictionTL, "cylinder_friction_il_pb" => CylinderFrictionILPB,
    "cylinder_cushion_il" => CylinderCushionIL, "cylinder_cushion_il_pb" => CylinderCushionILPB,
    "cylinder_cushion_tl" => CylinderCushionTL, "air_muscle_actuator_g" => AirMuscleActuatorG,
    "t_junction_il" => TJunctionIL, "t_junction_tl" => TJunctionTL, "t_junction_ma" => TJunctionMA,
    "y_junction_il" => YJunctionIL, "y_junction_tl" => YJunctionTL, "y_junction_ma" => YJunctionMA,
    "cross_junction_il" => CrossJunctionIL, "cross_junction_tl" => CrossJunctionTL, "cross_junction_ma" => CrossJunctionMA,
    "hydraulic_elbow" => HydraulicElbow, "hydraulic_local_resistance" => HydraulicLocalResistance,
    "hydraulic_gradual_area_change" => HydraulicGradualAreaChange,
    "hydraulic_sudden_area_change" => HydraulicSuddenAreaChange, "hydraulic_t_junction" => HydraulicTJunction,
    "hydraulic_pipe_bend" => HydraulicPipeBend,
    "receiver_accumulator_2p" => ReceiverAccumulator2P,
    "fixed_displacement_pump_2p" => FixedDisplacementPump2P,
    "variable_displacement_pump_2p" => VariableDisplacementPump2P, "centrifugal_pump_2p" => CentrifugalPump2P,
    "three_zone_pipe_2p" => ThreeZonePipe2P,
    "turbine_2p" => Turbine2P, "positive_displacement_compressor_2p" => PositiveDisplacementCompressor2P,
    "compressor_2p" => Compressor2P,
    "hydraulic_fixed_displacement_pump" => HydraulicFixedDisplacementPump,
    "hydraulic_fixed_displacement_motor" => HydraulicFixedDisplacementMotor,
    "hydraulic_variable_displacement_pump" => HydraulicVariableDisplacementPump,
    "hydraulic_variable_displacement_motor" => HydraulicVariableDisplacementMotor,
    "hydraulic_pressure_compensated_pump" => HydraulicPressureCompensatedPump,
    "hydraulic_centrifugal_pump" => HydraulicCentrifugalPump, "hydraulic_jet_pump" => HydraulicJetPump,
    "hydraulic_swash_plate" => HydraulicSwashPlate, "hydraulic_porting_plate_orifice" => HydraulicPortingPlateOrifice,
    "hydraulic_angle_sensor" => HydraulicAngleSensor,
    "hydraulic_cylinder_cushion" => HydraulicCylinderCushion, "hydraulic_cylinder_friction" => HydraulicCylinderFriction,
    "hydraulic_rotating_cylinder_force" => HydraulicRotatingCylinderForce, "hydraulic_reservoir" => HydraulicReservoir,
    "hydraulic_rotating_pipe" => HydraulicRotatingPipe)

# 생성 함수로 회로망 묶음을 만드는 부품 (축압기, 작동기)은 같은 키워드의 API 결과와 비교한다.
const FLUID_CASE_BUILDERS = ("gas_charged_accumulator_il", "spring_loaded_accumulator_il", "single_acting_actuator_il",
    "double_acting_actuator_il", "single_acting_rotary_actuator_il", "double_acting_rotary_actuator_il",
    "single_acting_actuator_tl", "double_acting_actuator_tl", "single_acting_actuator_g", "double_acting_actuator_g",
    "single_acting_actuator_ma", "double_acting_actuator_ma", "double_acting_actuator_g_il",
    "double_acting_actuator_tl_g", "rotating_single_acting_actuator_il", "single_acting_actuator_il_pb",
    "double_acting_actuator_il_pb", "hydraulic_single_acting_cylinder", "hydraulic_double_acting_cylinder",
    "hydraulic_single_acting_rotary_actuator", "hydraulic_double_acting_rotary_actuator", "hydraulic_gas_actuator",
    "hydraulic_single_acting_simple_cylinder", "hydraulic_double_acting_simple_cylinder",
    "hydraulic_gas_charged_accumulator", "hydraulic_spring_loaded_accumulator", "hydraulic_resistive_pipe_lp",
    "hydraulic_resistive_pipe_lp_variable_elevation", "hydraulic_pipe_lp", "hydraulic_pipe_lp_variable_elevation",
    "hydraulic_pipeline", "hydraulic_segmented_pipe_lp", "hydraulic_segmented_pipeline", "hydraulic_constant_head_tank",
    "hydraulic_tank", "hydraulic_partially_filled_vertical_pipe_lp")

const FLUID_CASE_COMPONENTS = """
    [[block.component]]
    name = "inlet"
    type = "reservoir_il"
    nodes = ["n0"]
    pressure_spec = "specified"
    reservoir_pressure = 3e5

    [[block.component]]
    name = "sensor"
    type = "flow_rate_sensor_il"
    nodes = ["n0", "n1"]

    [[block.component]]
    name = "resistance"
    type = "local_resistance_il"
    nodes = ["n1", "n2"]
    loss_spec = "tabulated"
    reynolds_table = [100, 1000, 10000, 100000]
    loss_table = [2.0, 1.2, 0.9, 0.8]
    area_m2 = 1e-4

    [[block.component]]
    name = "elbow"
    type = "elbow_il"
    nodes = ["n2", "n3"]
    elbow_type = "miter"
    diameter_m = 0.012
    angle_deg = 60

    [[block.component]]
    name = "bend"
    type = "pipe_bend_il"
    nodes = ["n3", "n4"]
    diameter_m = 0.012
    bend_radius_m = 0.05
    angle_deg = 90

    [[block.component]]
    name = "outlet"
    type = "reservoir_il"
    nodes = ["n4"]
    pressure_spec = "specified"
    reservoir_pressure = 1e5
    """

function fluid_case_text(components)
    return """
    [case]
    name = "fluid_systems_case"
    solver = "system"

    [simulation]
    method = "bdf"
    relative_tolerance = 1e-8
    absolute_tolerance = 1e-11
    t_end = 0.05
    n_steps = 5

    [[block]]
    name = "net"
    type = "physical_network"

    $components
    """
end

function fluid_case_api_system()
    network = PhysicalNetwork()
    add_component!(network, "inlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=3e5), "n0")
    add_component!(network, "sensor", FlowRateSensorIL(), "n0", "n1")
    resistance = LocalResistanceIL(; loss_spec=:tabulated, reynolds_table=[100.0, 1000.0, 10000.0, 100000.0],
        loss_table=[2.0, 1.2, 0.9, 0.8], area_m2=1e-4)
    add_component!(network, "resistance", resistance, "n1", "n2")
    add_component!(network, "elbow", ElbowIL(; elbow_type=:miter, diameter_m=0.012, angle_deg=60), "n2", "n3")
    add_component!(network, "bend", PipeBendIL(; diameter_m=0.012, bend_radius_m=0.05, angle_deg=90), "n3", "n4")
    add_component!(network, "outlet", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=1e5), "n4")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

# 두 부품의 필드를 재귀로 비교한다 (배열 필드는 값으로 비교한다).
function fluid_case_same(a, b)
    if typeof(a) != typeof(b)
        return false
    end
    if isa(a, AbstractArray)
        return isequal(a, b)
    end
    if isstructtype(typeof(a))
        if fieldcount(typeof(a)) > 0
            return all(name -> fluid_case_same(getfield(a, name), getfield(b, name)), fieldnames(typeof(a)))
        end
    end
    return isequal(a, b)
end

@testset "유체 시스템 케이스 파일 등록" begin
    from_case(params) = NuriNetwork.network_component_from_params(params)

    @testset "1. 기본값 부품" begin
        for (kind, constructor) in FLUID_CASE_KINDS
            component = from_case(Dict("type" => kind))
            @test component isa constructor
        end
        for kind in FLUID_CASE_BUILDERS
            constructor = NuriNetwork.LANE_COMPONENT_TYPES[kind][1]
            @test typeof(from_case(Dict("type" => kind))) == typeof(constructor())
        end
    end

    @testset "2. 값 변환" begin
        pump = from_case(Dict("type" => "fixed_displacement_pump_il", "loss_model" => "tabulated_efficiency",
            "pressure_table_Pa" => [1e5, 1e6, 1e7], "speed_table_rad_s" => [100, 200],
            "volumetric_efficiency_table" => [[0.95, 0.96], [0.93, 0.94], [0.9, 0.91]],
            "mechanical_efficiency_table" => [[0.9, 0.9], [0.9, 0.9], [0.9, 0.9]]))
        expected = FixedDisplacementPumpIL(; loss_model=:tabulated_efficiency, pressure_table_Pa=[1e5, 1e6, 1e7],
            speed_table_rad_s=[100.0, 200.0], volumetric_efficiency_table=[0.95 0.96; 0.93 0.94; 0.9 0.91],
            mechanical_efficiency_table=fill(0.9, 3, 2))
        @test fluid_case_same(pump, expected)
        tank = from_case(Dict("type" => "tank_g_tl", "inlet_heights_m" => [0.1, 0.2], "inlet_areas_m2" => [0.01, 0.02],
            "initial_liquid_temperature_K" => 300))
        @test fluid_case_same(tank, TankGTL(; inlet_heights_m=[0.1, 0.2], inlet_areas_m2=[0.01, 0.02], initial_liquid_temperature_K=300))
        segmented = from_case(Dict("type" => "hydraulic_segmented_pipeline", "segments" => 3, "wall_type" => "compliant",
            "initial_pressure_Pa" => [1e5, 2e5, 1e5]))
        @test fluid_case_same(segmented, HydraulicSegmentedPipeline(; segments=3, wall_type=:compliant,
            initial_pressure_Pa=[1e5, 2e5, 1e5]))
        level = from_case(Dict("type" => "hydraulic_tank", "level_spec" => "table", "volume_table_m3" => [0, 1, 2],
            "level_table_m" => [0, 0.5, 0.8], "interpolation" => "smooth"))
        @test fluid_case_same(level, HydraulicTank(; level_spec=:table, volume_table_m3=[0, 1, 2],
            level_table_m=[0, 0.5, 0.8], interpolation=:smooth))
        sh_fluid = from_case(Dict("type" => "hydraulic_fluid_sh", "density_kg_m3" => 900,
            "kinematic_viscosity_m2_s" => 1e-5, "bulk_modulus_Pa" => 1e9))
        @test fluid_case_same(sh_fluid, HydraulicFluidSH(; density_kg_m3=900, kinematic_viscosity_m2_s=1e-5,
            bulk_modulus_Pa=1e9))
        table_fluid = from_case(Dict("type" => "hydraulic_fluid_sh", "fluid" => 15, "temperature_C" => 40))
        @test fluid_case_same(table_fluid, HydraulicFluidSH(; fluid=15, temperature_C=40))
        jet = from_case(Dict("type" => "jet_pump_tl", "nozzle_area_m2" => 2e-4))
        @test fluid_case_same(jet, JetPumpTL(; nozzle_area_m2=2e-4))
        pipe = from_case(Dict("type" => "partially_filled_pipe_il", "length_m" => 2, "initial_level_m" => 0.5))
        @test fluid_case_same(pipe, PartiallyFilledPipeIL(; length_m=2, initial_level_m=0.5))
        junction = from_case(Dict("type" => "y_junction_tl", "angle_deg" => 60, "initial_configuration" => "diverging_from_b"))
        @test fluid_case_same(junction, YJunctionTL(; angle_deg=60, initial_configuration=:diverging_from_b))
        junction = from_case(Dict("type" => "cross_junction_ma", "enable_colliding" => true,
            "converging_turning_loss" => [0.4, 0.5], "initial_configuration" => "converging_to_d"))
        @test fluid_case_same(junction, CrossJunctionMA(; enable_colliding=true, converging_turning_loss=[0.4, 0.5],
            initial_configuration=:converging_to_d))
        @test_throws ArgumentError from_case(Dict("type" => "jet_pump_il", "unknown_key" => 1))
        @test_throws ArgumentError from_case(Dict("type" => "elbow_il", "elbow_type" => 1))
        @test_throws ArgumentError from_case(Dict("type" => "fixed_displacement_pump_il",
            "volumetric_efficiency_table" => [[0.9, 0.9], [0.9]]))
    end

    @testset "3. 사례 파일과 API의 일치" begin
        mktempdir() do directory
            case_path = joinpath(directory, "fluid.toml")
            write(case_path, fluid_case_text(FLUID_CASE_COMPONENTS))
            method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
            expected = simulate(fluid_case_api_system(), method; t_end=0.05, n_steps=5)
            result = run_case(load_case(case_path))
            @test result == expected
            @test result.outputs["net"][1, end] > 0
        end
    end
end
