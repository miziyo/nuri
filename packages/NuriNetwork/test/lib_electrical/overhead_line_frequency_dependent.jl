# 작업 312n: Frequency-Dependent Overhead Line (Three-Phase)의 임피던스 식, 맞춤, 기준해, 등록을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "overhead_line_frequency_dependent_fixtures.jl"))

@testset "312n Electrical Frequency-Dependent Overhead Line" begin
    fixtures = ElectricalOverheadLineFixtures
    @testset "1. 내부 임피던스와 Carson 항" begin
        # 낮은 s: 직류 저항 (1 + x²/8). 높은 s: 표피 근사 ρ m/(2π r) (1 + 1/(2x)), x = m r.
        dc = 2.7e-8 / (pi * 0.017^2)
        x = sqrt(1e-3 * 4pi * 1e-7 / 2.7e-8) * 0.017
        @test NuriNetwork.ee_overhead_internal_impedance(1e-3, 0.017, 2.7e-8) ≈ dc * (1 + x^2 / 8) rtol = 1e-9
        m = sqrt(1e7 * 4pi * 1e-7 / 2.7e-8)
        @test NuriNetwork.ee_overhead_internal_impedance(1e7, 0.017, 2.7e-8) ≈ 2.7e-8 * m / (2pi * 0.017) *
              (1 + 1 / (2m * 0.017)) rtol = 1e-5
        for s in (1.0, 1e3, 1e6)
            @test NuriNetwork.ee_carson_correction(s, 32.0, 0.0, 100.0) ≈ fixtures.carson(s, 32.0, 0.0) rtol = 1e-6
            @test NuriNetwork.ee_carson_correction(s, 42.0, 6.0, 100.0) ≈ fixtures.carson(s, 42.0, 6.0) rtol = 1e-6
        end
        @test_throws ArgumentError OverheadLineFrequencyDependent(; heights_m=(16, 26))
        @test_throws ArgumentError OverheadLineFrequencyDependent(; x_m=(0, 0.01, 6), heights_m=(16, 16, 16))
        @test_throws ArgumentError OverheadLineFrequencyDependent(; lowest_pole_1_s=10, highest_pole_1_s=1)
    end

    @testset "2. 사다리 전파 모드 대 가공선 이론" begin
        line = OverheadLineFrequencyDependent()
        for (s, limit) in ((1e3, 1e-4), (3e3, 2e-4), (1e4, 5e-3))
            theory = fixtures.theory_line_modes(s, 150e3)
            ladder = fixtures.ladder_line_modes(line, s)
            @test maximum(abs.(ladder .- theory) ./ abs.(theory)) <= limit
        end
    end

    @testset "3. 기준해 비교 step_b_half, 10구간 (BDF)" begin
        times_s = collect(range(0.0, 2e-3; length=401))
        reference = fixtures.line_reference_outputs("step_b_half", times_s; segments=10)
        result = simulate(fixtures.line_case_system("step_b_half"; segments=10),
            BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-11); t_end=times_s[end], n_steps=400)
        @test fixtures.line_relative_error(result.outputs["net"], reference) <= 1e-5
    end

    @testset "4. 등록" begin
        params = Dict{String, Any}("name" => "l", "type" => "overhead_line_frequency_dependent", "nodes" => String[],
            "length_km" => 75, "segments" => 20, "x_m" => Any[-5, 0, 5])
        line = NuriNetwork.network_component_from_params(params)
        @test line.segments == 20
        @test line.capacitance_F ≈ OverheadLineFrequencyDependent(; length_km=75, segments=20, x_m=(-5, 0, 5)).capacitance_F
    end
end
