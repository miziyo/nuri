# 기구의 인터페이스, 매개변수, 정적 판정값, 종속 상태와 CLI 예제를 검증한다.
using NuriODE: BDF

include(joinpath(REPO, "benchmarks", "mechanical_fixtures.jl"))
using .MechanicalFixtures: build_mechanism, mechanical_system, mechanism_analytic_outputs

function static_mechanism_outputs(component)
    domains = port_domains(component)
    input_rotational = first(domains) === MechanicalRotational
    output_rotational = last(domains) === MechanicalRotational
    source = input_rotational ? ControlledAngularVelocitySource() : ControlledVelocitySource()
    flow_sensor = input_rotational ? TorqueSensor() : ForceSensor()
    damper = output_rotational ? RotationalDamper(; damping_N_m_s_rad=2) : TranslationalDamper(; damping_N_s_m=2)
    motion_sensor = output_rotational ? RotationalMotionSensor() : TranslationalMotionSensor()

    network = PhysicalNetwork()
    add_component!(network, "source", source, "source", "ground")
    add_component!(network, "flow", flow_sensor, "source", "input")
    if component isa Lever
        add_component!(network, "mechanism", component, "input", "ground", "output")
    else
        add_component!(network, "mechanism", component, "input", "output")
    end
    add_component!(network, "load", damper, "output", "ground")
    add_component!(network, "motion", motion_sensor, "output", "ground")

    system = mechanical_system(NetworkBlock(network), 1.0)
    method = DormandPrince(; relative_tolerance=1e-8)
    result = simulate(system, method; t_end=1.0, n_steps=1)
    return result.outputs["net"][:, end]
end

@testset "021 기구" begin
    @testset "1. 포트, 내부 미지수, 상태와 입출력" begin
        rotational = MechanicalRotational
        translational = MechanicalTranslational
        components = (
            (GearBox(), (rotational, rotational)),
            (Lever(), (translational, translational, translational)),
            (WheelAndAxle(), (rotational, translational)),
            (SimpleGear(), (rotational, rotational)),
            (RackAndPinion(), (rotational, translational)),
        )
        for (component, domains) in components
            @test port_domains(component) == domains
            @test component_internals(component) == 1
            @test component_states(component) == 0
            @test component_inputs(component) == 0
            @test component_outputs(component) == 0
        end
        @test Lever().a == Lever().b == 0.5
        lever = Lever(; arm_AC_m=0.1, arm_BC_m=0.3)
        @test lever.a ≈ 0.75
        @test lever.b ≈ 0.25
        @test RackAndPinion(; parameterization=:tooth).radius_m == 20 * 0.005 / (2π)
    end

    @testset "2. 생성자와 CLI 매개변수 검사" begin
        @test_throws ArgumentError GearBox(; ratio=0)
        @test_throws ArgumentError SimpleGear(; ratio=-1)
        @test_throws ArgumentError Lever(; arm_AC_m=0)
        @test_throws ArgumentError WheelAndAxle(; radius_m=NaN)
        @test_throws ArgumentError WheelAndAxle(; orientation=:up)
        @test_throws ArgumentError SimpleGear(; output_direction=:left)
        @test_throws ArgumentError SimpleGear(; base_viscous_N_m_s_rad=-1)
        @test_throws ArgumentError RackAndPinion(; parameterization=:tooth, teeth_count=0)
        @test_throws ArgumentError RackAndPinion(; rack_viscous_N_s_m=Inf)
        @test GearBox(; ratio=-5).ratio == -5
        @test RackAndPinion(; parameterization=:tooth, teeth_count=2.5).radius_m == 2.5 * 0.005 / (2π)

        @test_throws ArgumentError NuriNetwork.network_component_from_params(
            Dict("type" => "simple_gear", "mu_visc" => [0.1]))
        @test NuriNetwork.network_component_from_params(Dict("type" => "gear_box", "ratio" => -3)) ==
            GearBox(; ratio=-3)
        @test NuriNetwork.network_component_from_params(Dict("type" => "lever", "arm_AC" => 0.2, "arm_BC" => 0.3)) ==
            Lever(; arm_AC_m=0.2, arm_BC_m=0.3)
        @test NuriNetwork.network_component_from_params(Dict("type" => "wheel_and_axle", "R" => 0.1, "or" => "negative")) ==
            WheelAndAxle(; radius_m=0.1, orientation=:negative)
        @test NuriNetwork.network_component_from_params(Dict(
            "type" => "simple_gear", "ratio" => 3, "rotation_direction" => "same", "mu_visc" => [0.1, 0.2])) ==
            SimpleGear(; ratio=3, output_direction=:same, base_viscous_N_m_s_rad=0.1, follower_viscous_N_m_s_rad=0.2)
        @test NuriNetwork.network_component_from_params(Dict("type" => "rack_and_pinion", "param" => "tooth",
            "n_teeth" => 12, "x_tooth" => 0.004, "rack_direction_sign" => "negative")) ==
            RackAndPinion(; parameterization=:tooth, teeth_count=12, tooth_spacing_m=0.004, rack_direction=:negative)
    end

    @testset "3. 정적 회로의 센서 흐름량, 출력 속도와 위치" begin
        radius_m = 0.1 / (2π)
        cases = (
            (GearBox(; ratio=5), [0.08, 0.2, 0.2]),
            (Lever(; arm_AC_m=0.1, arm_BC_m=0.3), [1.125, 0.75, 0.75]),
            (WheelAndAxle(), [0.005, 0.05, 0.05]),
            (WheelAndAxle(; orientation=:negative), [0.005, -0.05, -0.05]),
            (SimpleGear(; base_viscous_N_m_s_rad=0.1, follower_viscous_N_m_s_rad=0.2), [0.65, -0.5, -0.5]),
            (RackAndPinion(; radius_m=0.05, pinion_viscous_N_m_s_rad=0.1, rack_viscous_N_s_m=0.2),
                [0.1055, 0.05, 0.05]),
            (RackAndPinion(; parameterization=:tooth, rack_direction=:negative), [2 * radius_m^2, -radius_m, -radius_m]),
        )
        for (component, expected) in cases
            values = static_mechanism_outputs(component)
            for i in eachindex(expected)
                @test isapprox(values[i], expected[i]; rtol=1e-12)
            end
        end
    end

    @testset "4. G1의 종속 상태와 끝 속도" begin
        block, source_value = build_mechanism("G1")
        system = mechanical_system(block, source_value)
        method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        result = simulate(system, method; t_end=2.0, n_steps=100)
        expected = mechanism_analytic_outputs("G1", [2.0])
        @test MechanicalFixtures.dependent_count(block, source_value) == 1
        @test isapprox(result.outputs["net"][1, end], expected[1, 1]; rtol=1e-8)
    end

    @testset "5. P1 케이스 파일과 API의 결과 일치" begin
        block, source_value = build_mechanism("P1")
        system = mechanical_system(block, source_value)
        method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        api_result = simulate(system, method; t_end=1.0, n_steps=100)

        case_path = joinpath(REPO, "examples", "system", "rack_and_pinion.toml")
        case = load_case(case_path)
        case_result = run_case(case)
        @test case_result.t == api_result.t
        @test case_result.names == api_result.names
        @test case_result.outputs == api_result.outputs
        @test case_result.events == api_result.events

        cli = joinpath(REPO, "bin", "nuri.jl")
        command = `$(Base.julia_cmd()) --startup-file=no --project=$REPO $cli run $case_path`
        expected = "Case: rack_and_pinion (system)\n" * result_summary(case, api_result) * "\n"
        @test read(command, String) == expected
    end
end
