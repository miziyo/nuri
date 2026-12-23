# 작업 310x: Passive Harmonic Filter (Three-Phase)의 소자 값, 부품 배치, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "passive_harmonic_filter_fixtures.jl"))

@testset "310x Electrical Passive Harmonic Filter (Three-Phase)" begin
    @testset "1. 소자 값" begin
        omega = 2pi * 60
        single = passive_harmonic_filter_values(:single_tuned, 4160 / sqrt(3), 1e6 / 3, 60, 10, 5, 7, 11)
        # 동조 주파수 1/(2π√(LC)) = 5 f₀, 기본파 무효 전력 V²/(X_C − X_L) = Q_r.
        @test 1 / (2pi * sqrt(single.inductance_H * single.capacitance_F)) ≈ 300
        reactance = 1 / (omega * single.capacitance_F) - omega * single.inductance_H
        @test (4160 / sqrt(3))^2 / reactance ≈ 1e6 / 3
        # 312h: R = X_C(nω₀)/Q_f = 1/(n ω₀ C Q_f) (Simscape). 예전 식 1/(ω₀ C Q_f)은 tuned_reactance=false.
        @test single.resistance_Ohm ≈ 1 / (5 * omega * single.capacitance_F * 10)
        old = passive_harmonic_filter_values(:single_tuned, 4160 / sqrt(3), 1e6 / 3, 60, 10, 5, 7, 11;
            tuned_reactance=false)
        @test old.resistance_Ohm ≈ 1 / (omega * old.capacitance_F * 10)
        high = passive_harmonic_filter_values(:high_pass, 4160 / sqrt(3), 1e6 / 3, 60, 10, 5, 7, 11)
        @test high.capacitance_F ≈ single.capacitance_F
        @test high.resistance_Ohm ≈ 5 * omega * high.inductance_H * 10
        double = passive_harmonic_filter_values(:double_tuned, 4160, 1e6 / 3, 60, 10, 5, 7, 11)
        # R을 뺀 이중 동조 가지 리액턴스 X = ωL − 1/(ωC) + (1/(ωL₂) − ωC₂)⁻¹는 7차, 11차에서 0 (직렬 공진).
        for order in (7, 11)
            w = order * omega
            reactance = w * double.inductance_H - 1 / (w * double.capacitance_F) +
                1 / (1 / (w * double.inductance_2_H) - w * double.capacitance_2_F)
            @test abs(reactance) < 1e-9 * w * double.inductance_H
        end
        @test_throws ArgumentError passive_harmonic_filter_values(:c_type, 4160, 1e6, 60, 10, 5, 7, 11)
    end

    @testset "2. 결선과 부품 배치" begin
        wye = PassiveHarmonicFilterThreePhase(; rated_reactive_power_var=3e6, filter_type=:single_tuned)
        parts = NuriNetwork.composite_parts(wye)
        @test length(parts) == 9
        @test parts[3][3] == ("a_2", "neutral")
        @test length(NuriNetwork.composite_port_domains(wye)) == 3
        neutral = PassiveHarmonicFilterThreePhase(; connection=:wye_neutral, filter_type=:high_pass)
        @test length(NuriNetwork.composite_port_domains(neutral)) == 4
        @test NuriNetwork.composite_parts(neutral)[2][3] == ("a_1", 4)
        grounded = PassiveHarmonicFilterThreePhase(; connection=:wye_grounded)
        @test NuriNetwork.composite_parts(grounded)[end][2] isa ElectricalReference
        delta = PassiveHarmonicFilterThreePhase(; connection=:delta, filter_type=:double_tuned)
        delta_parts = NuriNetwork.composite_parts(delta)
        @test length(delta_parts) == 15
        @test delta_parts[11][3] == (3, "ca_1")
        # 델타 가지 전압은 V_LL이라 C는 Y의 1/3이다.
        wye_double = PassiveHarmonicFilterThreePhase(; filter_type=:double_tuned)
        @test delta.capacitance_F ≈ wye_double.capacitance_F / 3
        @test_throws ArgumentError PassiveHarmonicFilterThreePhase(; connection=:zigzag)
        @test_throws ArgumentError PassiveHarmonicFilterThreePhase(; filter_type=:c_type)
        @test_throws ArgumentError PassiveHarmonicFilterThreePhase(; tuned_order=1)
        @test_throws ArgumentError PassiveHarmonicFilterThreePhase(; filter_type=:double_tuned, tuned_order_2=5)
    end

    @testset "3. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "f", "type" => "passive_harmonic_filter_three_phase",
            "nodes" => ["a", "b", "c"], "filter_type" => "high_pass", "connection" => "delta", "tuned_order" => 7)
        filter = NuriNetwork.network_component_from_params(params)
        @test filter.filter_type === :high_pass
        @test filter.connection === :delta
    end

    @testset "4. 기준해 비교 (BDF)" begin
        for name in ElectricalPassiveHarmonicFilterFixtures.FILTER_CASE_NAMES
            case = ElectricalPassiveHarmonicFilterFixtures.FILTER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalPassiveHarmonicFilterFixtures.filter_reference_outputs(name, times_s)
            system = ElectricalPassiveHarmonicFilterFixtures.filter_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalPassiveHarmonicFilterFixtures.filter_relative_error(result.outputs["net"], reference) <=
                2e-7
        end
    end
end
