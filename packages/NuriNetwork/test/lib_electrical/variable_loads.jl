# 작업 310f: 3상 가변 부하의 식, 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "variable_loads_fixtures.jl"))

@testset "310f Electrical 3상 가변 부하" begin
    @testset "1. 식과 검사" begin
        wye = VariableLoadThreePhase(; rated_voltage_V=400, minimum_power_W=1e3)
        # G = max(P, P_min)/V², Δ는 1/3.
        @test variable_load_conductance(wye, 8e3) ≈ 0.05
        @test variable_load_conductance(wye, 10.0) ≈ 1e3 / 400^2
        delta = VariableLoadThreePhase(; connection=:delta, rated_voltage_V=400, minimum_power_W=1e3)
        @test variable_load_conductance(delta, 8e3) ≈ 0.05 / 3
        @test length(port_domains(wye)) == 4
        @test length(port_domains(delta)) == 3
        lagging = VariableLoadLaggingThreePhase(; rated_voltage_V=400, frequency_Hz=50)
        resistance, inductance = variable_load_lagging_rl(lagging, 3e3, 4e3)
        # R = P V²/(P² + Q²), L = Q V²/(2π f (P² + Q²)).
        @test resistance ≈ 3e3 * 400^2 / 25e6
        @test inductance ≈ 4e3 * 400^2 / (2pi * 50 * 25e6)
        @test all(variable_load_lagging_rl(lagging, 0, 0) .≈ variable_load_lagging_rl(lagging, 1e3, 1e3))
        @test_throws ArgumentError VariableLoadThreePhase(; connection=:zigzag)
        @test_throws ArgumentError VariableLoadThreePhase(; minimum_power_W=0)
        @test_throws ArgumentError VariableLoadLaggingThreePhase(; minimum_reactive_power_VA=-1)
    end

    @testset "2. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "l", "type" => "variable_load_three_phase", "nodes" => ["a", "b", "c"],
            "connection" => "delta", "VRated" => 400)
        component = NuriNetwork.network_component_from_params(params)
        @test component.delta
        @test component.rated_voltage_V == 400
        lagging = Dict{String, Any}("name" => "q", "type" => "variable_load_lagging_three_phase",
            "nodes" => ["a", "b", "c", "n"], "FRated" => 50)
        @test NuriNetwork.network_component_from_params(lagging).frequency_Hz == 50
    end

    @testset "3. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalVariableLoadsFixtures.VARIABLE_LOAD_CASE_NAMES
            case = ElectricalVariableLoadsFixtures.VARIABLE_LOAD_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalVariableLoadsFixtures.variable_load_reference_outputs(name, times_s)
            system = ElectricalVariableLoadsFixtures.variable_load_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalVariableLoadsFixtures.variable_load_relative_error(outputs, reference) <= 1e-8
        end
    end
end
