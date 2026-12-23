# 작업 311i: AC-DC Converter (Three-Phase)의 크기, 시작값, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "ac_dc_converter_fixtures.jl"))

@testset "311i Electrical AC-DC Converter (Three-Phase)" begin
    @testset "1. 포트와 상태" begin
        converter = ACDCConverterThreePhase()
        @test length(NuriNetwork.port_domains(converter)) == 5
        @test NuriNetwork.component_inputs(converter) == 1
        # 기본값: 직류 동특성 없음, 전력 동특성 있음 → [v_dx, v_qx, P_AC].
        @test NuriNetwork.component_states(converter) == 3
        @test NuriNetwork.initial_states(converter) ≈ [100 * sqrt(2 / 3), 0.0, 1e3]
        dynamic = ACDCConverterThreePhase(; dc_dynamics=:time_constant, initial_dc_voltage_V=50,
            initial_ac_angle_deg=90, power_dynamics=:none)
        @test NuriNetwork.component_states(dynamic) == 3
        states = NuriNetwork.initial_states(dynamic)
        @test states[1] ≈ 0.0 atol = 1e-12
        @test states[2] ≈ 100 * sqrt(2 / 3)
        @test states[3] == 50
    end

    @testset "2. 입력 검사" begin
        @test_throws ArgumentError ACDCConverterThreePhase(; dc_dynamics=:lag)
        @test_throws ArgumentError ACDCConverterThreePhase(; power_dynamics=:lag)
        @test_throws ArgumentError ACDCConverterThreePhase(; initial_ac_voltage_V=70)
        @test_throws ArgumentError ACDCConverterThreePhase(; ac_time_constant_s=0)
        @test_throws ArgumentError ACDCConverterThreePhase(; droop_V_per_A=-1)
    end

    @testset "3. 케이스 파일 등록" begin
        converter = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "r",
            "type" => "ac_dc_converter_three_phase", "nodes" => ["a", "b", "c", "p", "n"],
            "dc_dynamics" => "time_constant", "droop_V_per_A" => 2))
        @test converter.dc_dynamic
        @test converter.droop_V_per_A == 2
    end

    @testset "4. 기준해 비교 (BDF)" begin
        for name in ElectricalACDCConverterFixtures.ACDC_CASE_NAMES
            case = ElectricalACDCConverterFixtures.ACDC_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalACDCConverterFixtures.acdc_reference_outputs(name, times_s)
            system = ElectricalACDCConverterFixtures.acdc_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            error = ElectricalACDCConverterFixtures.acdc_relative_error(result.outputs["net"], reference)
            @test error <= 5e-10
        end
    end
end
