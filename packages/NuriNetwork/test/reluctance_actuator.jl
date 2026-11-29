# 구동기의 인터페이스, 정적 힘, 접촉과 떨어짐, 케이스 실행을 검증한다.

include(joinpath(REPO, "benchmarks", "actuator_fixtures.jl"))
using .ActuatorFixtures

function static_actuator_outputs(initial_gap_m, x)
    network = PhysicalNetwork()
    add_component!(network, "Flux", FluxSensor(), "m1", "m2")
    add_component!(network, "Force", ForceSensor(), "a", "ground")
    add_component!(network, "Source", MMFSource(; mmf_A=100), "m1", "ground")
    actuator = ReluctanceForceActuator(; initial_gap_m, area_m2=1e-4)
    add_component!(network, "Act", actuator, "m2", "ground", "a", "ground")
    block = NetworkBlock(network)
    y = zeros(2)
    NuriSystem.outputs!(y, block, [x], Float64[], 0.0)
    return y
end

function actuator_rebound_system()
    network = PhysicalNetwork()
    add_component!(network, "Motion", TranslationalMotionSensor(), "a", "ground")
    actuator = ReluctanceForceActuator(; initial_gap_m=1e-3, area_m2=1e-4, contact_damping_N_s_m=20)
    add_component!(network, "Act", actuator, "m1", "ground", "a", "ground")
    add_component!(network, "Core", FundamentalReluctance(; reluctance_1_H=1e5), "m1", "ground")
    add_component!(network, "Mass", Mass(; mass_kg=0.01, initial_velocity_m_s=-1), "a")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

function actuator_rebound_motion(t, contact_s, release_s, damped_frequency_rad_s, decay_rate_1_s)
    approach_speed_m_s = 1.0
    contact_position_m = -approach_speed_m_s * contact_s
    if t <= contact_s
        return (-approach_speed_m_s, -approach_speed_m_s * t)
    end
    if t <= release_s
        contact_duration_s = t - contact_s
        phase_rad = damped_frequency_rad_s * contact_duration_s
        decay = exp(-decay_rate_1_s * contact_duration_s)
        penetration_m = approach_speed_m_s * decay * sin(phase_rad) / damped_frequency_rad_s
        penetration_rate_m_s = approach_speed_m_s * decay *
            (cos(phase_rad) - decay_rate_1_s * sin(phase_rad) / damped_frequency_rad_s)
        return (-penetration_rate_m_s, contact_position_m - penetration_m)
    end
    exit_velocity_m_s = approach_speed_m_s * exp(-decay_rate_1_s * pi / damped_frequency_rad_s)
    return (exit_velocity_m_s, contact_position_m + exit_velocity_m_s * (t - release_s))
end

@testset "025. 릴럭턴스 힘 구동기" begin
    case_path = joinpath(REPO, "examples", "system", "solenoid_actuator.toml")
    accurate_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)

    @testset "1. 인터페이스와 초기 모드" begin
        actuator = ReluctanceForceActuator()
        @test port_domains(actuator) == (Magnetic, Magnetic, MechanicalTranslational, MechanicalTranslational)
        @test component_internals(actuator) == 1
        @test component_states(actuator) == 1
        @test component_guards(actuator) == 1
        @test guard_directions(actuator) == (1,)
        @test !is_linear(actuator)
        @test component_outputs(actuator) == 0
        @test initial_mode(actuator) == 0
        @test initial_mode(ReluctanceForceActuator(; initial_gap_m=1e-7)) == 1
        @test initial_states(ReluctanceForceActuator(; initial_gap_m=3e-3)) == [3e-3]
    end

    @testset "2. 매개변수 검사" begin
        @test_throws ArgumentError ReluctanceForceActuator(; minimum_gap_m=0)
        @test_throws ArgumentError ReluctanceForceActuator(; initial_gap_m=5e-8)
        @test_throws ArgumentError ReluctanceForceActuator(; area_m2=0)
        @test_throws ArgumentError ReluctanceForceActuator(; relative_permeability=-1)
        @test_throws ArgumentError ReluctanceForceActuator(; contact_stiffness_N_m=0)
        @test_throws ArgumentError ReluctanceForceActuator(; contact_damping_N_s_m=0)
        @test_throws ArgumentError ReluctanceForceActuator(; initial_gap_m=NaN)

        case = load_case(case_path)
        components = only(case.params["block"])["component"]
        actuator_params = only(filter(params -> params["type"] == "reluctance_force_actuator", components))
        actuator_params["x0"] = 1e-8
        @test_throws ArgumentError("block net component Act: initial_gap_m (x0) [m] must be at least minimum_gap_m (xmin) [m]") run_case(case)
    end

    @testset "3. 정적 자속과 힘" begin
        open_flux_Wb, open_force_N = static_actuator_outputs(2e-3, 1e-3)
        @test isapprox(open_flux_Wb, 1.2566370614359175e-5; rtol=1e-12)
        @test isapprox(open_force_N, -0.6283185307179587; rtol=1e-12)
        contact_flux_Wb, contact_force_N = static_actuator_outputs(1e-7, 5e-8)
        @test isapprox(contact_flux_Wb, 0.12566370614359176; rtol=1e-12)
        @test isapprox(contact_force_N, -6.283185302179589e7; rtol=1e-12)
    end

    @testset "4. A2 기준해와 접촉 시각" begin
        system = build_actuator_system("A2")
        result = simulate(system, accurate_method; t_end=actuator_stop_s("A2"), n_steps=100)
        reference = actuator_reference("A2")
        @test actuator_relative_error(result.outputs["net"], reference.outputs) <= 3e-10
        @test length(result.events) == 1
        @test abs(only(result.events).time_s - 4.707478321732e-3) <= 1e-12
    end

    @testset "5. R1 접촉과 떨어짐의 닫힌 해" begin
        # 자속이 0이므로 침투량은 m y'' + D y' + K y = 0을 따른다.
        natural_frequency_rad_s = 1e4
        damping_ratio = 0.1
        damped_frequency_rad_s = natural_frequency_rad_s * sqrt(1 - damping_ratio^2)
        decay_rate_1_s = damping_ratio * natural_frequency_rad_s
        contact_s = 9.999e-4
        release_s = contact_s + pi / damped_frequency_rad_s

        result = simulate(actuator_rebound_system(), accurate_method; t_end=2e-3, n_steps=100)
        @test length(result.events) == 2
        event_times_s = [event.time_s for event in result.events]
        @test maximum(abs, event_times_s .- [contact_s, release_s]) <= 1e-12

        velocity_error_m_s = 0.0
        position_error_m = 0.0
        outputs = result.outputs["net"]
        for (i, t) in enumerate(result.t)
            velocity_m_s, position_m = actuator_rebound_motion(t, contact_s, release_s,
                damped_frequency_rad_s, decay_rate_1_s)
            velocity_error_m_s = max(velocity_error_m_s, abs(outputs[1, i] - velocity_m_s))
            position_error_m = max(position_error_m, abs(outputs[2, i] - position_m))
        end
        @test position_error_m <= 1e-12
        @test velocity_error_m_s <= 1e-9
    end

    @testset "6. 케이스 파일과 API의 결과 일치" begin
        system = build_actuator_system("A1")
        method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        api_result = simulate(system, method; t_end=actuator_stop_s("A1"), n_steps=100)
        case = load_case(case_path)
        case_result = run_case(case)
        @test case_result.t == api_result.t
        @test case_result.names == api_result.names
        @test case_result.outputs == api_result.outputs
        @test case_result.events == api_result.events

        cli = joinpath(REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$REPO $cli run $case_path`
        expected = "Case: solenoid_actuator (system)\n" * result_summary(case, api_result) * "\n"
        @test read(command, String) == expected
    end
end
