# 작업 310v: Load Flow Source의 매개변수, 파형, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "load_flow_source_fixtures.jl"))

@testset "310v Electrical Load Flow Source" begin
    @testset "1. 매개변수와 파형" begin
        swing = LoadFlowSource(; line_voltage_rms_V=400, frequency_Hz=50, terminal_voltage_pu=1.05)
        # a상 첨두값 √2 u V/√3, 위상 0.
        @test NuriNetwork.waveform_value(swing.phase_waveforms[1], 0.005) ≈ sqrt(2 / 3) * 1.05 * 400
        @test swing.resistance_Ohm == 0
        series = LoadFlowSource(; source_type=:series_impedance, line_voltage_rms_V=400, frequency_Hz=50,
            source_phase_deg=90, impedance=:series_rl, resistance_Ohm=0.2, inductance_H=1e-3)
        @test NuriNetwork.waveform_value(series.phase_waveforms[1], 0.0) ≈ sqrt(2 / 3) * 400
        @test series.resistance_Ohm == 0.2
        @test series.inductance_H == 1e-3
        @test_throws ArgumentError LoadFlowSource(; impedance=:series_r)
        @test_throws ArgumentError LoadFlowSource(; source_type=:pv)
        @test_throws ArgumentError LoadFlowSource(; source_type=:pq)
        @test_throws ArgumentError LoadFlowSource(; source_type=:slack)
    end

    @testset "2. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "s", "type" => "load_flow_source", "nodes" => ["a", "b", "c", "n"],
            "source_type" => "series_impedance", "impedance" => "series_r", "R" => 0.3)
        @test NuriNetwork.network_component_from_params(params).resistance_Ohm == 0.3
    end

    @testset "3. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalLoadFlowSourceFixtures.LOAD_FLOW_CASE_NAMES
            case = ElectricalLoadFlowSourceFixtures.LOAD_FLOW_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalLoadFlowSourceFixtures.load_flow_reference_outputs(name, times_s)
            system = ElectricalLoadFlowSourceFixtures.load_flow_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalLoadFlowSourceFixtures.load_flow_relative_error(result.outputs["net"], reference) <= 1e-9
        end
    end
end
