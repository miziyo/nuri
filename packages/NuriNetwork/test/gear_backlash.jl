# 051b의 백래시 모드, 충격량, 열, 수치 결과와 CLI를 검증한다.
using NuriNetwork: momentum_states, state_derivatives!, encode_backlash_mode

include(joinpath(REPO, "benchmarks", "gear_backlash_fixtures.jl"))
import .GearBacklashFixtures as BacklashFixtures

function backlash_test_gear(loss_model, stop_model)
    return SimpleGearBacklash(; friction_model=loss_model, hard_stop_model=stop_model, ratio=2,
        base_viscous_N_m_s_rad=0.01, follower_viscous_N_m_s_rad=0.02, efficiency=0.85, power_threshold_W=0.5,
        temperature_table_K=BacklashFixtures.TEMPERATURES_K, efficiency_table=BacklashFixtures.TEMPERATURE_EFFICIENCIES,
        no_load_torque_N_m=0.05, nominal_output_torque_N_m=5, nominal_efficiency=0.85, speed_threshold_rad_s=0.05,
        load_table_N_m=(0.5, 2, 5), efficiency_matrix=BacklashFixtures.LOAD_EFFICIENCIES,
        backlash_m=0.5e-3, base_radius_m=0.05, stiffness_N_m=1e5, damping_N_s_m=100,
        transition_m=0.05e-3, restitution=0.6, thermal_time_constant_s=0.2)
end

function backlash_test_view(gear)
    port_count = length(port_domains(gear))
    return LocalView(collect(1:port_count), (port_count + 1):(port_count + component_internals(gear)),
        1:component_states(gear), 1:0, 1:0, 1:component_guards(gear))
end

function backlash_test_point(gear, x, omega_follower_rad_s, T, force_N)
    positions = [-0.7, omega_follower_rad_s]
    if length(port_domains(gear)) == 3
        push!(positions, T)
    end
    if component_internals(gear) == 1
        push!(positions, force_N)
    end
    states = component_states(gear) == 2 ? [x, 0.3] : [x]
    return NetworkPoint(positions, states, Float64[], 0.0)
end

function backlash_contact_points(gear)
    bound_m = gear.backlash_m / 2
    transition_midpoint_m = bound_m + gear.transition_m / 2
    outside_transition_m = bound_m + 2 * gear.transition_m
    if gear.hard_stop_model === :smooth
        return ((0, 0.0), (1, transition_midpoint_m), (-1, -transition_midpoint_m),
            (2, transition_midpoint_m), (-2, -transition_midpoint_m), (3, outside_transition_m),
            (-3, -outside_transition_m), (4, outside_transition_m), (-4, -outside_transition_m))
    elseif gear.hard_stop_model === :impact
        return ((0, 0.0), (1, bound_m), (-1, -bound_m))
    end
    penetration_m = bound_m + 1e-5
    if gear.hard_stop_model === :full_undamped
        return ((0, 0.0), (1, penetration_m), (-1, -penetration_m), (2, penetration_m), (-2, -penetration_m))
    end
    return ((0, 0.0), (1, penetration_m), (-1, -penetration_m))
end

function test_backlash_jacobian(gear, view, point, mode; probe=false)
    count = length(point.z)
    jacobian = zeros(count, count)
    evaluate!(zeros(count), jacobian, gear, view, point, mode)
    if probe
        # 시험 모드의 접선 κ는 고정하므로 힘 열만 차분한다.
        shifted = NetworkPoint(copy(point.z), point.x, point.u, point.t)
        step = 1e-6
        forward = zeros(count)
        backward = zeros(count)
        shifted.z[end] += step
        evaluate!(forward, zeros(count, count), gear, view, shifted, mode)
        shifted.z[end] = point.z[end] - step
        evaluate!(backward, zeros(count, count), gear, view, shifted, mode)
        analytic = jacobian[:, end]
        difference = (forward .- backward) ./ (2 * step)
    else
        analytic = jacobian
        difference = gear_difference_jacobian(gear, view, point, mode)
    end
    @test all(abs.(analytic .- difference) .<= 1e-6 .* max.(1, abs.(analytic)))
end

function backlash_impact_test(loss_model, restitution, follower_initial_rad_s, method)
    component = SimpleGearBacklash(; friction_model=loss_model, efficiency=0.8, power_threshold_W=0.5,
        temperature_table_K=BacklashFixtures.TEMPERATURES_K, efficiency_table=BacklashFixtures.TEMPERATURE_EFFICIENCIES,
        hard_stop_model=:impact, restitution, base_radius_m=0.05, backlash_m=0.5e-3, initial_position_m=0.2e-3)
    network = PhysicalNetwork()
    add_component!(network, "w_B", RotationalMotionSensor(), "B", "ground")
    add_component!(network, "w_F", RotationalMotionSensor(), "F", "ground")
    if loss_model === :temperature
        assembly = ThermalGear(component; thermal_mass_J_K=2, initial_temperature_K=299)
        add_component!(network, "gear", assembly, "B", "F", "H")
    else
        add_component!(network, "gear", component, "B", "F")
    end
    add_component!(network, "j_B", Inertia(; inertia_kg_m2=0.01, initial_velocity_rad_s=2), "B")
    add_component!(network, "j_F", Inertia(; inertia_kg_m2=0.05, initial_velocity_rad_s=follower_initial_rad_s), "F")
    if loss_model === :temperature
        add_component!(network, "t_H", TemperatureSensor(), "H", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return simulate(system, method; t_end=2e-3, n_steps=10)
end

function backlash_derivative_bytes(gear, view, point, mode)
    rates = zeros(length(point.x))
    state_derivatives!(rates, gear, view, point, mode)
    return @allocated state_derivatives!(rates, gear, view, point, mode)
end

function backlash_case_text(name, fields)
    return sprint() do io
        print(io, """
            [case]
            name = "backlash_case"
            solver = "system"
            [simulation]
            t_end = 4.0
            n_steps = 200
            method = "dopri5"
            relative_tolerance = 1e-8
            absolute_tolerance = 1e-11
            """)
        loads = BacklashFixtures.gear_backlash_ports(name)
        for load in loads
            node = load.node
            println(io, "[[block]]\nname = \"sig_$node\"\ntype = \"sine_wave\"")
            println(io, "amplitude = ", load.amplitude, "\nbias = ", load.bias,
                "\nfrequency_angular = ", load.frequency_rad_s)
        end
        println(io, "[[block]]\nname = \"net\"\ntype = \"physical_network\"")
        for load in loads
            node = load.node
            write_planetary_case_component(io, "w_$node", "rotational_motion_sensor", (node, "ground"))
        end
        thermal = name in ("BL5", "BL9")
        nodes = thermal ? ("B", "F", "H") : ("B", "F")
        write_planetary_case_component(io, "gear", "simple_gear", nodes; fields...)
        for load in loads
            node = load.node
            write_planetary_case_component(io, "j_$node", "inertia", (node,); inertia=load.inertia_or_mass)
            if load.damping > 0
                write_planetary_case_component(io, "b_$node", "rotational_damper", (node, "ground"); D=load.damping)
            end
            write_planetary_case_component(io, "tau_$node", "controlled_torque_source", (node, "ground"))
        end
        if thermal
            write_planetary_case_component(io, "rth", "thermal_resistance", ("H", "amb"); resistance=2)
            write_planetary_case_component(io, "tamb", "temperature_source", ("amb",); temperature=295)
            write_planetary_case_component(io, "t_H", "temperature_sensor", ("H", "ground"))
        end
        for (i, load) in enumerate(loads)
            println(io, "[[connection]]\nfrom = \"sig_$(load.node):1\"\nto = \"net:$i\"")
        end
    end
end

@testset "Simple Gear 백래시" begin
    accurate_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    cli_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
    @testset "1. 매개변수 검사와 동등성" begin
        invalid = (
            ((; backlash_m=0), "backlash_m must be positive"),
            ((; base_radius_m=-0.05), "base_radius_m must be positive"),
            ((; hard_stop_model=:modechart), "hard_stop_model must be :smooth, :full_undamped, :full_damped, or :impact"),
            ((; stiffness_N_m=0), "stiffness_N_m must be positive"),
            ((; damping_N_s_m=0), "damping_N_s_m must be positive"),
            ((; transition_m=0), "transition_m must be positive"),
            ((; hard_stop_model=:full_damped, stiffness_N_m=-1), "stiffness_N_m must be positive"),
            ((; hard_stop_model=:impact, restitution=1.1), "restitution must be between 0 and 1"),
            ((; hard_stop_model=:impact, velocity_tolerance_m_s=-1), "velocity_tolerance_m_s must be nonnegative"),
            ((; hard_stop_model=:impact, force_tolerance_N=-1), "force_tolerance_N must be nonnegative"),
            ((; hard_stop_model=:impact, thermal_time_constant_s=0), "thermal_time_constant_s must be positive"),
            ((; hard_stop_model=:impact, initial_position_m=0.5e-6),
                "initial_position_m must be strictly inside the backlash for :impact"),
            ((; hard_stop_model=:impact, initial_position_m=1e-6),
                "initial_position_m must be strictly inside the backlash for :impact"),
        )
        for (keywords, message) in invalid
            @test_throws ArgumentError(message) SimpleGearBacklash(; keywords...)
        end
        for field in (:backlash_m, :base_radius_m, :transition_m, :stiffness_N_m, :damping_N_s_m,
                :restitution, :velocity_tolerance_m_s, :force_tolerance_N, :thermal_time_constant_s, :initial_position_m)
            @test_throws ArgumentError("$field must be finite") SimpleGearBacklash(; field => Inf)
        end
        @test_throws ArgumentError NuriNetwork.SimpleGearBacklash(; efficiency=1.2)
        @test_throws ArgumentError("ThermalGear requires a temperature-dependent gear") ThermalGear(
            SimpleGearBacklash(; friction_model=:constant))
        @test SimpleGearBacklash() == SimpleGearBacklash()
        @test SimpleGearBacklash(; backlash_m=2e-6) != SimpleGearBacklash()
        @test SimpleGearBacklash(; hard_stop_model=:impact, stiffness_N_m=-1, transition_m=0,
            restitution=0, force_tolerance_N=0) isa SimpleGearBacklash
        @test SimpleGearBacklash(; hard_stop_model=:impact, restitution=1) isa SimpleGearBacklash
        outside = SimpleGearBacklash(; initial_position_m=1e-6)
        @test NuriNetwork.decode_backlash_mode(initial_mode(outside)).contact == 3
    end

    @testset "2. 합성 부품과 충격량 상태" begin
        gear = SimpleGearBacklash(; friction_model=:temperature)
        assembly = ThermalGear(gear)
        network = PhysicalNetwork()
        add_component!(network, "sg", assembly, "B", "F", "H")
        @test network.names == ["sg/gear", "sg/thermal_mass"]
        @test length(NuriNetwork.composite_port_domains(assembly)) == 3
        @test momentum_states(ThermalMass()) == (1,)
        @test momentum_states(gear) == ()
        @test momentum_states(SimpleGearBacklash(; hard_stop_model=:impact)) == ()
        @test momentum_states(SimpleGearBacklash(; hard_stop_model=:impact, friction_model=:temperature)) == (2,)
    end

    @testset "3. 해석적 Jacobian" begin
        losses = (:none, :constant, :temperature, :load_dependent, :temperature_load)
        stops = (:smooth, :full_undamped, :full_damped, :impact)
        temperatures_K = (275.0, 290.0, 310.0, 330.0, 345.0)
        loads_N_m = (0.2, 1.0, 3.0, 7.0)
        for loss_model in losses, stop_model in stops
            gear = backlash_test_gear(loss_model, stop_model)
            view = backlash_test_view(gear)
            quadrants = loss_model in (:load_dependent, :temperature_load) ? (0, 1, 2, 3) : (0,)
            if loss_model === :temperature_load
                intervals = ((1, 1), (2, 2), (0, 0), (4, 3))
            elseif loss_model === :temperature
                intervals = ((1, 0), (2, 0), (0, 0), (4, 0))
            else
                intervals = ((0, 0),)
            end
            for (contact, x) in backlash_contact_points(gear), quadrant in quadrants,
                    (temperature_interval, load_interval) in intervals, speed_scale in (0.5, 3.0)
                T = temperatures_K[temperature_interval + 1]
                speed_sign = isodd(quadrant) ? 1 : -1
                if loss_model in (:load_dependent, :temperature_load)
                    omega_follower_rad_s = speed_sign * speed_scale * gear.gear.load_efficiency.speed_threshold_rad_s / 4
                else
                    omega_follower_rad_s = speed_scale * gear.gear.load_efficiency.speed_threshold_rad_s / 4 * 20
                end
                force_N = loss_model === :temperature_load ? loads_N_m[load_interval + 1] / gear.base_radius_m : 3.0
                point = backlash_test_point(gear, x, omega_follower_rad_s, T, force_N)
                loss_mode = loss_model === :temperature ? temperature_interval :
                    quadrant + 4 * (temperature_interval + 5 * load_interval)
                test_backlash_jacobian(gear, view, point, encode_backlash_mode(contact, loss_mode))
                if stop_model === :impact && contact == 1
                    for channel in instances(NuriNetwork.BacklashResetChannel)
                        test_backlash_jacobian(gear, view, point, encode_backlash_mode(Int(channel), loss_mode); probe=true)
                    end
                end
            end
        end
    end

    @testset "4. 단일 충돌 해석해" begin
        cases = (
            (:constant, 0.5, 0.0, 5e-4, 0.3516483516483517, -0.6758241758241758, nothing),
            (:constant, 1.0, 0.0, 5e-4, -0.1978021978021975, -0.9010989010989009, nothing),
            (:temperature, 0.5, 3.0, 1.25e-4, -4.651098306365065, 0.3255491531825325, 299.0022863265989),
            (:temperature, 0.0, 3.0, 1.25e-4, -2.434065537576709, 1.217032768788355, 299.0023478592517),
        )
        for (loss_model, restitution, follower_initial_rad_s, time_s, base_final_rad_s, follower_final_rad_s, temperature_K) in cases
            result = backlash_impact_test(loss_model, restitution, follower_initial_rad_s, accurate_method)
            @test only(result.events).time_s ≈ time_s atol=1e-12
            outputs = result.outputs["net"]
            @test outputs[1, end] ≈ base_final_rad_s rtol=1e-12
            @test outputs[3, end] ≈ follower_final_rad_s rtol=1e-12
            if temperature_K !== nothing
                @test abs(outputs[5, end] - temperature_K) <= 1e-11
            end
        end
    end

    @testset "5. 완전 탄성 충돌" begin
        result = backlash_impact_test(:none, 1.0, 0.0, accurate_method)
        outputs = result.outputs["net"]
        energy_before_J = 0.01 * 2.0^2 / 2
        energy_after_J = (0.01 * outputs[1, end]^2 + 0.05 * outputs[3, end]^2) / 2
        @test energy_after_J ≈ energy_before_J rtol=1e-13
    end

    @testset "6. 손 조립과의 일치" begin
        ndf = NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        for name in ("BL3", "BL5", "BL9"), method in (cli_method, ndf)
            automatic = BacklashFixtures.build_gear_backlash_system(name)
            manual = BacklashFixtures.build_gear_backlash_system(name; add_gear! = hand_add_gear!)
            result = simulate(automatic, method; t_end=4.0, n_steps=200)
            expected = simulate(manual, method; t_end=4.0, n_steps=200)
            @test result.t == expected.t
            @test result.outputs == expected.outputs
            @test result.events == expected.events
        end
    end

    @testset "7. 기준해와 사건 수" begin
        for name in BacklashFixtures.GEAR_BACKLASH_MODELS
            records, result = BacklashFixtures.gear_backlash_records(name, accurate_method)
            reference = BacklashFixtures.gear_backlash_reference(name)
            limit = BacklashFixtures.GEAR_BACKLASH_REFERENCE_LIMITS[Symbol(name)][1][3]
            @test BacklashFixtures.gear_relative_error(reference, records) <= limit
            @test length(result.events) == BacklashFixtures.GEAR_BACKLASH_EVENT_COUNTS[Symbol(name)]
        end
    end

    @testset "8. 희소·조밀 동등성" begin
        for name in BacklashFixtures.GEAR_BACKLASH_MODELS
            _, dense_result = BacklashFixtures.gear_backlash_records(name, accurate_method; linear_solver=:dense)
            _, sparse_result = BacklashFixtures.gear_backlash_records(name, accurate_method; linear_solver=:sparse)
            dense = dense_result.outputs["net"]
            sparse = sparse_result.outputs["net"]
            @test maximum(abs, dense - sparse) <= 1e-10 * max(1, maximum(abs, dense))
            @test length(dense_result.events) == length(sparse_result.events)
        end
    end

    @testset "9. 할당량" begin
        for (stop_model, loss_model) in ((:smooth, :temperature_load), (:impact, :temperature), (:impact, :load_dependent))
            gear = backlash_test_gear(loss_model, stop_model)
            view = backlash_test_view(gear)
            point = backlash_test_point(gear, 0.26e-3, 0.06, 310.0, 3.0)
            mode = settled_mode(gear, view, point, encode_backlash_mode(1, initial_mode(gear.gear)))
            @test gear_evaluation_bytes(gear, view, point, mode) == 0
            @test gear_load_guard_bytes(gear, view, point, mode) == 0
            @test backlash_derivative_bytes(gear, view, point, mode) == 0
        end
    end

    @testset "10. CLI" begin
        case_path = joinpath(REPO, "examples", "system", "gear_backlash.toml")
        _, expected = BacklashFixtures.gear_backlash_records("BL4", cli_method)
        @test run_case(load_case(case_path)) == expected
        temperatures_K = collect(BacklashFixtures.TEMPERATURES_K)
        efficiencies = collect(BacklashFixtures.TEMPERATURE_EFFICIENCIES)
        efficiency_rows = [collect(row) for row in eachrow(BacklashFixtures.LOAD_EFFICIENCIES)]
        cases = (
            ("BL1", (; enable_backlash="true", hardstop_model="smooth", backlash_distance=0.0005, r_base=0.05,
                transition=0.00005, backlash_stiffness=1e5, backlash_damping=100, friction_model="constant",
                efficiency=0.85, pwr_thr=0.5, mu_visc=[0.01, 0.02])),
            ("BL5", (; enable_backlash=true, hardstop_model="modechart", backlash_distance=0.001, r_base=0.04,
                ratio=3, coeff_rest=0.5, v_tol=0.001, f_tol=0.001, tau=0.2, x_backlash=0,
                thermal_mass=2, temperature=299, temperature_TLU=temperatures_K, efficiency_TLU=efficiencies,
                friction_model="temperature", pwr_thr=0.5, mu_visc=[0.01, 0.02])),
            ("BL9", (; enable_backlash=true, hardstop_model="fulldamped", backlash_distance=0.0005, r_base=0.05,
                backlash_stiffness=1e5, backlash_damping=100, friction_model="temperatureLoad", w_thr=0.1,
                temperature_TLU=temperatures_K, load_TLU=[0.5, 2.0, 5.0], efficiency_TLU2=efficiency_rows,
                mu_visc=[0.01, 0.02], thermal_mass=2, temperature=299)),
        )
        for (name, fields) in cases
            _, api = BacklashFixtures.gear_backlash_records(name, cli_method)
            @test run_planetary_case_text(backlash_case_text(name, fields)) == api
        end
        @test_throws ArgumentError("block net component gear: enable_backlash must be true or false") run_planetary_case_text(
            backlash_case_text("BL4", (; enable_backlash="yes")))
        @test_throws ArgumentError("block net component gear: unknown hard stop model elastic; available: smooth, fullundamped, fulldamped, modechart") run_planetary_case_text(
            backlash_case_text("BL4", (; enable_backlash=true, hardstop_model="elastic")))
        without_keys = run_planetary_case_text(backlash_case_text("BL4", (;)))
        for flag in (false, "false")
            @test run_planetary_case_text(backlash_case_text("BL4", (; enable_backlash=flag,
                hardstop_model="elastic", backlash_distance="ignored", r_base=-1))) == without_keys
        end
    end

    # 11번은 기존 hard_stop_impact.jl의 비관성 상태 되맞춤 오류 검사에서 검증한다.
end
