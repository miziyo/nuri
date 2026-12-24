# 작업 312m: AC Cable (Three-Phase)의 행렬 값 (PC Simscape 측정 표), 기준해, 등록을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "ac_cable_three_phase_fixtures.jl"))

@testset "312m Electrical AC Cable (Three-Phase)" begin
    @testset "1. 기본값 행렬 (PC 측정 표)" begin
        cable = ACCableThreePhase()
        inductance = inv(reshape(cable.loops.inverse_inductance_1_H, 6, 6))
        resistance = reshape(cable.loops.resistance_Ohm, 6, 6)
        @test inductance[1, 1] ≈ 0.2890398 rtol = 1e-6
        @test inductance[4, 4] ≈ 0.2784042 rtol = 1e-6
        @test inductance[1, 4] ≈ 0.2784042 rtol = 1e-6
        @test inductance[1, 2] ≈ 0.2504132 rtol = 1e-6
        @test resistance[1, 1] ≈ 127.1061 rtol = 1e-6
        @test resistance[4, 4] ≈ 1207.1061 rtol = 1e-6
        @test resistance[2, 5] ≈ 7.106115 rtol = 1e-6
        @test cable.phase_sheath_F ≈ 36.15539e-6 rtol = 1e-6
        @test cable.sheath_return_F ≈ 9.631288e-6 rtol = 1e-6
        @test_throws ArgumentError ACCableThreePhase(; formation=:square)
        @test_throws ArgumentError ACCableThreePhase(; outer_radius_m=5e-3)
    end

    @testset "2. 기준해 비교 step_sa (BDF)" begin
        fixtures = ElectricalACCableFixtures
        times_s = collect(range(0.0, 0.01; length=1001))
        reference = fixtures.ac_cable_reference_outputs("step_sa", times_s)
        result = simulate(fixtures.ac_cable_case_system("step_sa"), BDF(; relative_tolerance=1e-10,
            absolute_tolerance=1e-12); t_end=0.01, n_steps=1000)
        @test fixtures.ac_cable_error("step_sa", times_s, result.outputs["net"], reference) <= 1e-6
    end

    @testset "3. 등록" begin
        params = Dict{String, Any}("name" => "k", "type" => "ac_cable_three_phase", "nodes" => String[],
            "formation" => "flat", "length_km" => 10)
        cable = NuriNetwork.network_component_from_params(params)
        @test cable.phase_sheath_F ≈ ACCableThreePhase(; length_km=10).phase_sheath_F
    end
end
