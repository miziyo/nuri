# 작업 310k: Circuit Breaker (with arc)의 식, 검사, 등록, 기준해를 검증한다.

using NuriODE: BDF

include(joinpath(REPO, "benchmarks", "lib_electrical", "arc_breaker_fixtures.jl"))

@testset "310k Electrical Circuit Breaker (with arc)" begin
    @testset "1. Mayr 식과 검사" begin
        breaker = ArcCircuitBreaker()
        @test initial_states(breaker) ≈ [log(1e4)]
        # 닫힘은 dx/dt = 0, 여는 중은 (g v²/P − 1)/τ.
        @test arc_log_conductance_rate(breaker, log(10.0), 100.0, 0) == 0
        @test arc_log_conductance_rate(breaker, log(10.0), 100.0, 1) ≈ (10 * 100^2 / 30900 - 1) / 0.3e-6
        # g v² = P이면 x가 멈춘다 (정상 아크).
        @test abs(arc_log_conductance_rate(breaker, log(30900 / 100^2), 100.0, 1)) < 1e-6
        @test component_states(breaker) == 1
        @test component_inputs(breaker) == 1
        @test_throws ArgumentError ArcCircuitBreaker(; time_constant_s=0)
        @test_throws ArgumentError ArcCircuitBreaker(; cooling_power_W=-1)
        @test_throws ArgumentError ArcCircuitBreaker(; initial_conductance_S=0)
    end

    @testset "2. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "cb", "type" => "arc_circuit_breaker", "nodes" => ["a", "b"],
            "tau" => 1e-5, "P" => 2e4, "g0" => 100, "threshold" => 0.2)
        component = NuriNetwork.network_component_from_params(params)
        @test component.time_constant_s == 1e-5
        @test component.cooling_power_W == 2e4
        @test component.initial_log_conductance ≈ log(100)
        @test component.threshold == 0.2
    end

    @testset "3. 기준해 비교 (BDF)" begin
        for name in ElectricalArcBreakerFixtures.ARC_BREAKER_CASE_NAMES
            case = ElectricalArcBreakerFixtures.ARC_BREAKER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalArcBreakerFixtures.arc_breaker_reference_outputs(name, times_s)
            system = ElectricalArcBreakerFixtures.arc_breaker_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalArcBreakerFixtures.arc_breaker_relative_error(outputs, reference) <= 1e-7
        end
    end
end
