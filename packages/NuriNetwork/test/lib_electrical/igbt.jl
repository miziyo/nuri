# 작업 312v: N-Channel IGBT (식 방식)를 PC Simscape 기록 (docs/problems/312s-pc-probe.md 1절)에 비교한다.
# 전체 11사례는 benchmarks/lib_electrical/bench_igbt.jl.

include(joinpath(REPO, "benchmarks", "lib_electrical", "igbt_fixtures.jl"))

@testset "312v N-Channel IGBT" begin
    solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)

    @testset "1. 상수 맞춤" begin
        igbt = NChannelIGBT()
        # I_S는 Simscape 기록 (역방향 PNP 전류)과 같다.
        @test isapprox(igbt.core.saturation_current_A, 9.75732364311e-6; rtol=1e-7)
        # K는 Simscape 1.972641과 9e-5 안 (맞춤 조건 차이, 보고서).
        @test isapprox(igbt.core.gain_A_V2, 1.972641; rtol=2e-4)
        hot = NChannelIGBT(; temperature_K=398.15, temperature_dependence=:ices_vcesat).core
        @test isapprox(hot.saturation_current_A, 4.8788e-4; rtol=1e-4)
        @test isapprox(hot.threshold_V, 5.22379; atol=2e-3)
        @test isapprox(hot.gain_A_V2, igbt.core.gain_A_V2 * (398.15 / 298.15)^-1.5; rtol=1e-12)
        eg = NChannelIGBT(; temperature_K=398.15, temperature_dependence=:vcesat_eg).core
        @test isapprox(eg.saturation_current_A, 1.199; rtol=1e-3)
        @test length(igbt.parts) == 6
        @test length(NChannelIGBT(; Coes_F=10e-9).parts) == 7
        @test_throws ArgumentError NChannelIGBT(; temperature_dependence=:linear)
        @test_throws ArgumentError NChannelIGBT(; capacitance_spec=:table)
        @test_throws ArgumentError NChannelIGBT(; Cies_F=1e-9, Cres_F=2e-9)
    end

    @testset "2. Simscape 기록: $name" for name in ("ig_out_10", "ig_switch_r")
        errors = ElectricalIGBTFixtures.igbt_errors(name, solver)[1]
        limit = ElectricalIGBTFixtures.IGBT_CASES[name].kind === :static ? 1e-4 : 5e-4
        for column in sort(collect(keys(errors)))
            @test errors[column] <= limit
        end
    end
end

@testset "312v N-Channel IGBT case file keys" begin
    igbt = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "q", "type" => "n_channel_igbt",
        "nodes" => ["g", "c", "e"], "temperature_dependence" => "ices_vcesat", "temperature_K" => 398.15,
        "transit_time_s" => 1e-6), "n_channel_igbt")
    @test igbt isa NChannelIGBT
    @test igbt.core.transit_time_s == 1e-6
    @test isapprox(igbt.core.threshold_V, 5.22379; atol=2e-3)
end
