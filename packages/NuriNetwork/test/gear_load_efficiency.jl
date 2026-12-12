# 작업 051a의 정적 식, 미분, 사건과 CLI를 수치로 검증한다.
using NuriODE: NDF
using NuriNetwork: initial_mode, next_mode, settled_mode, guards!, guard_directions

include(joinpath(REPO, "benchmarks", "gear_load_fixtures.jl"))
import .GearLoadFixtures as LoadFixtures

function gear_load_static_outputs(gear, base_speed_rad_s, follower_input_N_m, method;
        temperature_K=nothing, efficiency_input=nothing)
    network = PhysicalNetwork()
    add_component!(network, "speed", ControlledAngularVelocitySource(), "drive", "ground")
    add_component!(network, "torque_sensor", TorqueSensor(), "drive", "B")
    add_component!(network, "torque", ControlledTorqueSource(), "F", "ground")
    add_component!(network, "motion_sensor", RotationalMotionSensor(), "F", "ground")
    nodes = ("B", "F")
    if temperature_K !== nothing
        add_component!(network, "temperature", TemperatureSource(; temperature_K), "H")
        nodes = ("B", "F", "H")
    end
    add_component!(network, "gear", gear, nodes...)
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    inputs = (base_speed_rad_s, follower_input_N_m)
    if efficiency_input !== nothing
        inputs = (inputs..., efficiency_input)
    end
    for (i, value) in enumerate(inputs)
        source_name = "input_$i"
        add_block!(system, source_name, Constant(value))
        connect!(system, (source_name, 1), ("net", i))
    end
    result = simulate(system, method; t_end=0.1, n_steps=2)
    return result.outputs["net"][1:2, end]
end

function gear_load_test_view(gear)
    port_count = length(port_domains(gear))
    return LocalView(collect(1:port_count), (port_count + 1):(port_count + 2),
        1:0, 1:component_inputs(gear), 1:0, 1:component_guards(gear))
end

function gear_load_test_point(gear, base_speed_rad_s, follower_speed_rad_s, base_torque_N_m,
        multiplier_N_m; temperature_K=310.0, efficiency_input=0.6)
    positions = [base_speed_rad_s, follower_speed_rad_s]
    if length(port_domains(gear)) == 3
        push!(positions, temperature_K)
    end
    append!(positions, (base_torque_N_m, multiplier_N_m))
    inputs = component_inputs(gear) == 1 ? [efficiency_input] : Float64[]
    return NetworkPoint(positions, Float64[], inputs, 0.0)
end

function test_gear_load_jacobian(gear, view, point, mode)
    count = length(point.z)
    jacobian = zeros(count, count)
    evaluate!(zeros(count), jacobian, gear, view, point, mode)
    difference = gear_difference_jacobian(gear, view, point, mode)
    @test all(abs.(jacobian .- difference) .<= 1e-6 .* max.(1, abs.(jacobian)))
end

function gear_load_guard_bytes(gear, view, point, mode)
    values = zeros(component_guards(gear))
    guards!(values, gear, view, point, mode)
    return @allocated guards!(values, gear, view, point, mode)
end

function gear_load_case_text(name, kind, fields)
    return sprint() do io
        print(io, """
            [case]
            name = "load_gear_case"
            solver = "system"
            [simulation]
            t_end = 4.0
            n_steps = 200
            method = "dopri5"
            relative_tolerance = 1e-8
            absolute_tolerance = 1e-11
            """)
        loads = LoadFixtures.gear_load_ports(name)
        println(io, "[[block]]\nname = \"net\"\ntype = \"physical_network\"")
        for load in loads
            write_planetary_case_component(io, "w_$(load.node)", "rotational_motion_sensor", (load.node, "ground"))
        end
        thermal = LoadFixtures.load_gear_is_thermal(name)
        nodes = thermal ? ("B", "F", "H") : ("B", "F")
        write_planetary_case_component(io, "gear", kind, nodes; fields...)
        for load in loads
            node = load.node
            write_planetary_case_component(io, "j_$node", "inertia", (node,); inertia=load.inertia_or_mass)
            if load.damping > 0
                write_planetary_case_component(io, "b_$node", "rotational_damper", (node, "ground"); D=load.damping)
            end
            if load.bias != 0 || load.amplitude != 0
                write_planetary_case_component(io, "tau_$node", "controlled_torque_source", (node, "ground"))
            end
        end
        if thermal
            write_planetary_case_component(io, "rth", "thermal_resistance", ("H", "amb"); resistance=2)
            write_planetary_case_component(io, "tamb", "temperature_source", ("amb",); temperature=295)
            write_planetary_case_component(io, "t_H", "temperature_sensor", ("H", "ground"))
        end
        source_names = String[]
        efficiency_signal = LoadFixtures.gear_efficiency_signal(name)
        if efficiency_signal !== nothing
            print(io, """
                [[block]]
                name = "eff"
                type = "sine_wave"
                amplitude = $(efficiency_signal.amplitude)
                bias = $(efficiency_signal.bias)
                frequency_angular = $(efficiency_signal.angular_frequency_rad_s)
                """)
            push!(source_names, "eff")
        end
        for load in loads
            if load.bias == 0 && load.amplitude == 0
                continue
            end
            source_name = "sig_$(load.node)"
            print(io, """
                [[block]]
                name = "$source_name"
                type = "sine_wave"
                amplitude = $(load.amplitude)
                bias = $(load.bias)
                frequency_angular = $(load.frequency_rad_s)
                """)
            push!(source_names, source_name)
        end
        for (i, source_name) in enumerate(source_names)
            print(io, """
                [[connection]]
                from = "$source_name:1"
                to = "net:$i"
                """)
        end
    end
end

@testset "051a. 부하 의존 및 가변 효율 기어" begin
    accurate_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    cli_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
    load_gear = LoadFixtures.fixture_load_gear("SL1")
    table_gear = SimpleGear(; friction_model=:temperature_load, speed_threshold_rad_s=0.1,
        base_viscous_N_m_s_rad=0.01, follower_viscous_N_m_s_rad=0.02)
    variable_gear = LoadFixtures.fixture_load_gear("VE1")
    thermal_variable_gear = LoadFixtures.fixture_load_gear("VE2").gear

    @testset "1. 정적 흐름" begin
        # 051a static.jl의 BigFloat 직접 풀이에서 얻은 토크 [N·m]와 각속도 [rad/s].
        cases = (
            (load_gear, 2, 1, (;), 0.45725228758169933, -0.6666666666666666),
            (load_gear, 2, -1, (;), -0.2194222222222222, -0.6666666666666666),
            (load_gear, -0.06, 1, (;), 0.2493148894085512, 0.02),
            (load_gear, -0.06, -1, (;), -0.42465657173476706, 0.02),
            (LoadFixtures.fixture_load_gear("HL1"), 3, 1, (;), 0.028142528034205767, -0.06),
            (table_gear, 3, 6, (; temperature_K=310), 3.498953997791714, -1.5),
            (table_gear, 3, -6, (; temperature_K=350), -2.50725, -1.5),
            (table_gear, -3, 20, (; temperature_K=290), 8.140659635404829, 1.5),
            (variable_gear, 2, 1, (; efficiency_input=0.6), 0.8699999999976747, -1),
            (variable_gear, -0.1, 1, (; efficiency_input=0.6), 0.3852828597722639, 0.05),
            (variable_gear, -0.1, 1, (; efficiency_input=0.05), 0.13206238149524832, 0.05),
            (variable_gear, -0.1, -1, (; efficiency_input=0.05), -0.1694055065576496, 0.05),
            (variable_gear, 2, 1, (; efficiency_input=1.2), 0.53, -1),
        )
        for (gear, speed_rad_s, torque_N_m, options, expected_torque_N_m, expected_speed_rad_s) in cases
            sensed_torque_N_m, follower_speed_rad_s =
                gear_load_static_outputs(gear, speed_rad_s, torque_N_m, accurate_method; options...)
            @test abs(sensed_torque_N_m - expected_torque_N_m) <= 1e-12 * max(1, abs(expected_torque_N_m))
            @test abs(follower_speed_rad_s - expected_speed_rad_s) <= 1e-12
        end
    end

    @testset "2. 합성 부품 펼침" begin
        thermal_domains = (MechanicalRotational, MechanicalRotational, Thermal)
        for (name, gear, suffixes) in (
                ("sg", ThermalGear(table_gear), ["gear", "thermal_mass"]),
                ("sg", ThermalGear(thermal_variable_gear), ["gear", "thermal_mass"]),
                ("hd", HarmonicDrive(; friction_model=:temperature_load), ["simple_gear", "thermal_mass"]))
            network = PhysicalNetwork()
            add_component!(network, name, gear, "B", "F", "H")
            @test composite_port_domains(gear) == thermal_domains
            @test network.names == "$name/" .* suffixes
        end
        harmonic = LoadFixtures.fixture_load_gear("HL1")
        network = PhysicalNetwork()
        add_component!(network, "hd", harmonic, "B", "F")
        @test composite_port_domains(harmonic) == (MechanicalRotational, MechanicalRotational)
        @test network.names == ["hd/simple_gear"]
    end

    @testset "3. 입력 검사" begin
        for options in (
                (; no_load_torque_N_m=-0.1), (; no_load_torque_N_m=5), (; no_load_torque_N_m=NaN),
                (; nominal_output_torque_N_m=0), (; nominal_output_torque_N_m=Inf),
                (; nominal_efficiency=0), (; nominal_efficiency=1), (; nominal_efficiency=Inf),
                (; speed_threshold_rad_s=0), (; speed_threshold_rad_s=Inf),
                (; load_table_N_m=[1, 1]), (; load_table_N_m=[1, 0]), (; load_table_N_m=[1, Inf]),
                (; load_table_N_m=[1], efficiency_matrix=fill(0.9, 3, 1)), (; efficiency_matrix=fill(0.9, 3, 1)),
                (; efficiency_matrix=fill(0.9, 1, 3)), (; efficiency_matrix=fill(0.0, 3, 3)),
                (; efficiency_matrix=fill(1.1, 3, 3)), (; efficiency_matrix=fill(NaN, 3, 3)),
                (; friction_model=:temperature_load, efficiency_matrix=fill(0.9, 2, 3)),
                (; friction_model=:temperature_load, efficiency_matrix=fill(0.9, 3, 2)),
                (; friction_model=:load_dependent, efficiency_table=[0.0]),
                (; friction_model=:temperature, temperature_table_K=[280, 300, 320, 340]))
            @test_throws ArgumentError SimpleGear(; options...)
        end
        @test_throws ArgumentError("nominal_efficiency must be less than 1 - ratio * no_load_torque_N_m / nominal_output_torque_N_m") SimpleGear(;
            friction_model=:load_dependent, ratio=3, no_load_torque_N_m=0.5, nominal_efficiency=0.75)
        for model in (:load_dependent, :temperature_load)
            @test_throws ArgumentError("load-dependent efficiency requires a fixed circular spline") HarmonicDrive(;
                ring_rotation=true, friction_model=model)
        end
        for options in ((; wave_flex_efficiency_table=[0.0]), (; ring_flex_efficiency_table=[1.1]),
                (; ring_rotation_efficiency=[0.0, 0.9]), (; ring_rotation_power_threshold_W=[0.0, 0.001]),
                (; speed_threshold_rad_s=0))
            @test_throws ArgumentError HarmonicDrive(; friction_model=:temperature_load, options...)
        end
        for options in ((; minimum_efficiency=0), (; minimum_efficiency=1), (; minimum_efficiency=NaN),
                (; power_threshold_W=0), (; power_threshold_W=Inf), (; ratio=0), (; ratio=Inf),
                (; output_direction=:unknown), (; thermal_port=1),
                (; base_viscous_N_m_s_rad=-1), (; follower_viscous_N_m_s_rad=-1))
            @test_throws ArgumentError SimpleGearVariableEfficiency(; options...)
        end
        @test_throws ArgumentError("ThermalGear requires a temperature-dependent gear") ThermalGear(SimpleGearVariableEfficiency())
        @test_throws ArgumentError ThermalGear(table_gear; thermal_mass_J_K=0)
        @test_throws ArgumentError ThermalGear(thermal_variable_gear; initial_temperature_K=Inf)
        @test HarmonicDrive() isa HarmonicDrive
        @test SimpleGear(; friction_model=:constant, no_load_torque_N_m=0.5, nominal_efficiency=0.95) isa SimpleGear
        @test SimpleGear(; friction_model=:load_dependent, no_load_torque_N_m=0) isa SimpleGear
        @test SimpleGear(; friction_model=:temperature_load, load_table_N_m=[-2, 0, 3]) isa SimpleGear
        @test SimpleGear(; friction_model=:temperature, temperature_table_K=[280, 300, 320, 340],
            efficiency_table=[0.95, 0.9, 0.85, 0.8]) isa SimpleGear
        @test LoadFixtures.fixture_load_gear("ST1").gear isa SimpleGear
        @test LoadFixtures.fixture_load_gear("HT1") isa HarmonicDrive
        @test SimpleGear(; friction_model=:temperature_load) == SimpleGear(; friction_model=:temperature_load)
        @test SimpleGear(; friction_model=:temperature_load) != SimpleGear(;
            friction_model=:temperature_load, efficiency_matrix=fill(0.9, 3, 3))
    end

    @testset "4. Jacobian" begin
        for mode in 0:3, transition_argument in (0.5, 3.0)
            speed_sign = isodd(mode) ? 1 : -1
            torque_sign = mode >= 2 ? 1 : -1
            follower_speed_rad_s = speed_sign * transition_argument * 0.05 / 4
            point = gear_load_test_point(load_gear, -3 * follower_speed_rad_s, follower_speed_rad_s, 0.75, 1.1 * torque_sign)
            test_gear_load_jacobian(load_gear, gear_load_test_view(load_gear), point, mode)
        end
        for (interval, temperature_K, torque_N_m) in ((1, 290.0, 3.0), (2, 310.0, 7.0),
                (0, 270.0, -2.0), (3, 350.0, 12.0)), quadrant in (1, 3)
            multiplier_N_m = quadrant == 1 ? -1.1 : 1.1
            point = gear_load_test_point(table_gear, -0.12, 0.06, torque_N_m, multiplier_N_m; temperature_K)
            mode = quadrant + 4 * (interval + 4 * interval)
            test_gear_load_jacobian(table_gear, gear_load_test_view(table_gear), point, mode)
        end
        for gear in (variable_gear, thermal_variable_gear), mode in 0:2, base_speed_rad_s in (-0.2, 0.2)
            point = gear_load_test_point(gear, base_speed_rad_s, 0.05, 0.75, -1.1)
            test_gear_load_jacobian(gear, gear_load_test_view(gear), point, mode)
        end
    end

    @testset "5. 모드와 감시 함수" begin
        load_view = gear_load_test_view(load_gear)
        @test initial_mode(load_gear) == 3
        @test component_guards(load_gear) == 2
        @test guard_directions(load_gear) == (0, 0)
        @test next_mode(load_gear, 3, 1) == 2
        @test next_mode(load_gear, 3, 2) == 1
        zero_point = gear_load_test_point(load_gear, 0.0, 0.0, 0.0, 0.0)
        @test settled_mode(load_gear, load_view, zero_point, 2) == 2

        table_view = gear_load_test_view(table_gear)
        @test initial_mode(table_gear) == 3
        @test guard_directions(table_gear) == ntuple(_ -> 0, 8)
        table_point = gear_load_test_point(table_gear, -1.0, 0.5, 7.0, -0.5)
        mode = 1 + 4 * (2 + 4 * 2)
        @test settled_mode(table_gear, table_view, table_point, 3) == mode
        table_guards = zeros(8)
        guards!(table_guards, table_gear, table_view, table_point, mode)
        @test table_guards == [0.5, -1.0, 30.0, 10.0, -10.0, 6.0, 2.0, -3.0]
        for (guard, change) in ((1, -1), (2, 2), (4, -4), (5, 4), (7, -16), (8, 16))
            updated_mode = next_mode(table_gear, mode, guard)
            @test updated_mode == mode + change
            @test next_mode(table_gear, updated_mode, guard) == mode
        end
        @test next_mode(table_gear, mode, 3) == mode
        @test next_mode(table_gear, mode, 6) == mode
        boundary_point = gear_load_test_point(table_gear, -1.0, 0.5, 5.0 - 1e-9, -0.5;
            temperature_K=300.0 - 1e-8)
        @test settled_mode(table_gear, table_view, boundary_point, mode) == mode

        variable_view = gear_load_test_view(variable_gear)
        @test initial_mode(variable_gear) == 1
        @test guard_directions(variable_gear) == (0, 0)
        for (efficiency_input, expected_mode) in ((0.05, 0), (0.5, 1), (1.5, 2))
            point = gear_load_test_point(variable_gear, 0.2, -0.1, 0.75, 1.0; efficiency_input)
            @test settled_mode(variable_gear, variable_view, point, 1) == expected_mode
            guard_values = zeros(2)
            guards!(guard_values, variable_gear, variable_view, point, expected_mode)
            @test guard_values == [efficiency_input - 0.15, efficiency_input - 1]
        end
        for (guard, low, high) in ((1, 0, 1), (2, 1, 2))
            @test next_mode(variable_gear, low, guard) == high
            @test next_mode(variable_gear, high, guard) == low
        end
        @test next_mode(variable_gear, 2, 1) == 2
        @test next_mode(variable_gear, 0, 2) == 0
        for efficiency_input in (0.15, 1.0), mode in 0:2
            point = gear_load_test_point(variable_gear, 0.2, -0.1, 0.75, 1.0; efficiency_input)
            @test settled_mode(variable_gear, variable_view, point, mode) == mode
        end
    end

    @testset "6. 합성 부품과 손 조립 동등성" begin
        ndf = NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        for name in ("HL1", "HT1", "ST1", "VE2"), method in (cli_method, ndf)
            automatic = LoadFixtures.build_gear_load_system(name)
            manual = LoadFixtures.build_gear_load_system(name; add_gear! = hand_add_gear!)
            result = simulate(automatic, method; t_end=4.0, n_steps=200)
            expected = simulate(manual, method; t_end=4.0, n_steps=200)
            @test result.t == expected.t
            @test result.outputs == expected.outputs
            @test result.events == expected.events
        end
    end

    @testset "7. 기준해와 사건 수" begin
        for name in LoadFixtures.GEAR_LOAD_MODELS
            records, result = LoadFixtures.gear_load_records(name, accurate_method)
            reference = LoadFixtures.gear_load_reference(name)
            limit = LoadFixtures.GEAR_LOAD_REFERENCE_LIMITS[Symbol(name)][1][3]
            @test LoadFixtures.gear_relative_error(reference, records) <= limit
            @test length(result.events) == LoadFixtures.GEAR_LOAD_EVENT_COUNTS[Symbol(name)]
        end
    end

    @testset "8. 희소·조밀 동등성" begin
        for name in LoadFixtures.GEAR_LOAD_MODELS
            dense, dense_result = LoadFixtures.gear_load_records(name, accurate_method; linear_solver=:dense)
            sparse, sparse_result = LoadFixtures.gear_load_records(name, accurate_method; linear_solver=:sparse)
            @test LoadFixtures.gear_relative_error(dense, sparse) <= 1e-10
            @test length(dense_result.events) == length(sparse_result.events)
        end
    end

    @testset "9. 평가와 감시 함수 할당량" begin
        for gear in (load_gear, table_gear, variable_gear, thermal_variable_gear)
            view = gear_load_test_view(gear)
            point = gear_load_test_point(gear, -0.12, 0.06, 7.0, 1.1)
            mode = settled_mode(gear, view, point, initial_mode(gear))
            @test gear_evaluation_bytes(gear, view, point, mode) == 0
            @test gear_load_guard_bytes(gear, view, point, mode) == 0
        end
    end

    @testset "10. CLI" begin
        case_path = joinpath(REPO, "examples", "system", "variable_efficiency_gear.toml")
        _, expected = LoadFixtures.gear_load_records("VE1", cli_method)
        @test run_case(load_case(case_path)) == expected
        temperatures_K = collect(LoadFixtures.LOAD_TEMPERATURES_K)
        efficiencies = [collect(row) for row in eachrow(LoadFixtures.LOAD_EFFICIENCIES)]
        cases = (
            ("SL1", "simple_gear", (; ratio=3, friction_model="loadDependent", T_noload=0.05, T_nom=5,
                efficiency_nom=0.85, w_thr=0.05, mu_visc=[0.01, 0.02])),
            ("ST1", "simple_gear", (; ratio=2, friction_model="temperatureLoad", w_thr=0.1,
                temperature_TLU=temperatures_K, load_TLU=[0.5, 2.0, 5.0], efficiency_TLU2=efficiencies,
                mu_visc=[0.01, 0.02], thermal_mass=2, temperature=299)),
            ("HT1", "harmonic_drive", (; friction_model="temperatureLoad", w_thr=0.05,
                temperature_TLU=temperatures_K, load_TLU=[0.02, 0.1, 0.2], efficiency_TLU2=efficiencies,
                mu_visc=[0.001, 0.01], thermal_mass=1, T_init=299)),
            ("VE2", "simple_gear_variable_efficiency", (; ratio=3, rotation_direction="same",
                min_efficiency=0.3, pwr_thr=0.5, mu_visc=[0.01, 0.02], thermal_port="model",
                thermal_mass=2, temperature=299)),
        )
        for (name, kind, fields) in cases
            _, api = LoadFixtures.gear_load_records(name, cli_method)
            @test run_planetary_case_text(gear_load_case_text(name, kind, fields)) == api
        end
        invalid = (
            ("SL1", "simple_gear", (; friction_model="viscous"),
                "unknown gear efficiency model viscous; available: off, constant, loadDependent, temperature, temperatureLoad"),
            ("ST1", "simple_gear", (; friction_model="temperatureLoad", efficiency_TLU2=[[0.9, 0.8], [0.9]]),
                "efficiency_TLU2 must be an array of rows with equal lengths"),
            ("VE2", "simple_gear_variable_efficiency", (; thermal_port="yes"),
                "unknown thermal port option yes; available: omit, model"),
        )
        for (name, kind, fields, message) in invalid
            @test_throws ArgumentError("block net component gear: $message") run_planetary_case_text(
                gear_load_case_text(name, kind, fields))
        end
    end
end
