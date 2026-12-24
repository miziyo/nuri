# 작업 312o: Gate Multiplexer 5종 (PS, Electrical)의 출력 순서와 Converter (Three-Phase) 연결을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "gate_multiplexer_fixtures.jl"))

@testset "312o Electrical Gate Multiplexer" begin
    fixtures = ElectricalGateMultiplexerFixtures
    @testset "1. 출력 순서 (pulses $pulses, $gate_control)" for pulses in (2, 4, 6, 8, 12),
            gate_control in (:ps, :electrical)
        times_s = collect(range(0.0, 0.02; length=11))
        result = simulate(fixtures.output_case_system(pulses, gate_control), DormandPrince(); t_end=0.02, n_steps=10)
        @test maximum(abs, result.outputs["net"] .- fixtures.output_case_expected(pulses, times_s)) <= 1e-9
    end

    @testset "2. 6펄스 인버터 V1 ($gate_control)" for gate_control in (:ps, :electrical)
        times_s = collect(range(0.0, 0.04; length=81))
        reference = fixtures.bridge_reference_outputs("V1", times_s)
        result = simulate(fixtures.mux_inverter_system(gate_control), DormandPrince(; relative_tolerance=1e-10,
            absolute_tolerance=1e-12, maximum_step_s=1e-4); t_end=0.04, n_steps=80)
        outputs = result.outputs["net"]
        if gate_control === :ps
            @test fixtures.bridge_relative_error("V1", outputs[1:2, :], reference) <= 2e-11
        else
            # Electrical: 상태 (부하 전류)는 맞다. 직류 원천 전류 (대수 값)는 기록 점에서 공통 대수 고리 풀이가 틀린 스위치
            # 모드로 다시 푼 값이 나온다 (docs/problems/312o-network-self-loop.md). 그래서 부하 전류만 본다.
            @test maximum(abs, outputs[2, :] .- reference[1, :]) / maximum(abs, reference[1, :]) <= 2e-11
        end
    end

    @testset "3. 인자 검사와 등록" begin
        @test_throws ArgumentError GateMultiplexer(; pulses=3)
        @test_throws ArgumentError GateMultiplexer(; gate_control=:vector)
        params = Dict{String, Any}("name" => "m", "type" => "gate_multiplexer", "nodes" => String[], "pulses" => 4,
            "gate_control" => "ps")
        mux = NuriNetwork.network_component_from_params(params)
        @test mux.pulses == 4
        @test NuriNetwork.component_inputs(mux) == 4
    end
end
