# 작업 310u: Programmable Voltage Source (단상, 3상)의 변화 식, 파형, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "programmable_source_fixtures.jl"))

@testset "310u Electrical Programmable Voltage Source" begin
    @testset "1. 변화 식" begin
        ramp = ProgrammableVariation(; mode=:ramp, base=10, rate=4, start_s=1, stop_s=2)
        @test programmable_value_rate(ramp, 0.5) == (10.0, 0.0)
        @test programmable_value_rate(ramp, 1.5) == (12.0, 4.0)
        # 정지 뒤에는 마지막 값을 지킨다 (기본, Simscape).
        @test programmable_value_rate(ramp, 2.5) == (14.0, 0.0)
        # ∫₀ᵗ: 10 t + 4 τ²/2, 정지 뒤 4 (t − 2).
        @test programmable_integral(ramp, 1.5) ≈ 15 + 0.5
        @test programmable_integral(ramp, 3.0) ≈ 30 + 2 + 4
        # 예전 방식: 정지 뒤에는 처음 값.
        dropping = ProgrammableVariation(; mode=:ramp, base=10, rate=4, start_s=1, stop_s=2, ramp_hold=false)
        @test programmable_value_rate(dropping, 2.5) == (10.0, 0.0)
        @test programmable_integral(dropping, 3.0) ≈ 30 + 2
        step = ProgrammableVariation(; mode=:step, base=1, step=2, start_s=0, stop_s=1)
        @test programmable_integral(step, 2.0) ≈ 2 + 2
        modulation = ProgrammableVariation(; mode=:modulation, base=0, modulation_magnitude=3,
            modulation_frequency_Hz=0.25, start_s=0, stop_s=10)
        @test programmable_value_rate(modulation, 1.0)[1] ≈ 3
        @test programmable_integral(modulation, 2.0) ≈ 3 * 2 / (pi / 2)
        @test_throws ArgumentError ProgrammableVariation(; mode=:table)
        @test_throws ArgumentError ProgrammableVariation(; start_s=2, stop_s=1)
    end

    @testset "2. 파형" begin
        source = ProgrammableVoltageSource(; magnitude_V=50, frequency_Hz=10, phase_deg=90, dc_V=5)
        @test NuriNetwork.waveform_value(source.waveform, 0.0) ≈ 55
        # 미분: 중심 차분과 같다 (변조·고조파 포함).
        varied = ProgrammableVoltageSource(; magnitude_mode=:modulation, magnitude_start_s=0, frequency_mode=:ramp,
            frequency_start_s=0, phase_mode=:ramp, phase_start_s=0, harmonics=true).waveform
        h = 1e-8
        for t in (0.13, 0.77, 1.41)
            difference = (NuriNetwork.waveform_value(varied, t + h) - NuriNetwork.waveform_value(varied, t - h)) / (2h)
            @test NuriNetwork.waveform_rate(varied, t) ≈ difference rtol = 1e-6
        end
        # 3상: 상 첨두값 √2 V/√3, b상은 −120°.
        three = ProgrammableVoltageSourceThreePhase(; line_voltage_rms_V=400, frequency_Hz=50)
        @test NuriNetwork.waveform_value(three.phase_waveforms[2], 0.0) ≈ 400 * sqrt(2 / 3) * sin(-2pi / 3)
        @test three.resistance_Ohm == 0
        @test_throws ArgumentError ProgrammableVoltageSourceThreePhase(; harmonics=true, harmonic_sequences=[1, 3, 1, 1])
        @test_throws ArgumentError ProgrammableVoltageSource(; harmonics=true, harmonic_ratios=[0.1])
    end

    @testset "3. 케이스 파일 등록" begin
        single = Dict{String, Any}("name" => "v", "type" => "programmable_voltage_source", "nodes" => ["p", "n"],
            "magnitude_mode" => "step", "magnitude_V" => 20)
        @test NuriNetwork.network_component_from_params(single).waveform.magnitude.mode === :step
        three = Dict{String, Any}("name" => "v", "type" => "programmable_voltage_source_three_phase",
            "nodes" => ["a", "b", "c", "n"], "impedance" => "series_r", "resistance_Ohm" => 0.5)
        @test NuriNetwork.network_component_from_params(three).resistance_Ohm == 0.5
    end

    @testset "4. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalProgrammableSourceFixtures.PROGRAMMABLE_CASE_NAMES
            case = ElectricalProgrammableSourceFixtures.PROGRAMMABLE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalProgrammableSourceFixtures.programmable_reference_outputs(name, times_s)
            system = ElectricalProgrammableSourceFixtures.programmable_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            error = ElectricalProgrammableSourceFixtures.programmable_relative_error(result.outputs["net"], reference)
            @test error <= 8e-9
        end
    end
end
