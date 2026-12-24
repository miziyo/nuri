# 작업 312v, 312w: N-Channel IGBT (식 방식, 표 방식, 전압에 따라 변하는 용량)를 PC Simscape 기록
# (docs/problems/312s-pc-probe.md 1·2절)에 비교한다. 전체 15사례는 benchmarks/lib_electrical/bench_igbt.jl.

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
        # C_CE가 있으면 세 용량이 고리라서 상태 둘인 한 부품이다.
        @test length(NChannelIGBT(; Coes_F=10e-9).parts) == 5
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

@testset "312w N-Channel IGBT 표 방식과 용량" begin
    table = NChannelIGBT(; parameterization=:table)
    # 리드 저항은 R_G 하나다 (R_C, R_E 없음).
    @test length(table.parts) == 4
    core = table.core
    # V_GE 7 V는 행 5 V와 10 V 사이 0.4, V_CE 3 V는 열 2 V와 4 V 사이 절반이다.
    value, d_gate, d_collector = NuriNetwork.ee_igbt_table_current(core, 7.0, 3.0)
    @test value ≈ 0.6 * 15 + 0.4 * 135
    @test d_gate ≈ (135 - 15) / 5
    @test d_collector ≈ (0.6 * 6 + 0.4 * 50) / 2
    # V_GE가 표 아래이면 0 A, V_CE는 끝 구간 직선 연장 (음수 포함).
    @test NuriNetwork.ee_igbt_table_current(core, -1.0, 3.0) == (0.0, 0.0, 0.0)
    @test NuriNetwork.ee_igbt_table_current(core, 10.0, -1.0)[1] ≈ -40
    @test NuriNetwork.ee_igbt_table_current(core, 10.0, 12.0)[1] ≈ 180 + 4 * 5
    hot = NChannelIGBT(; parameterization=:table, table_temperatures_K=[300, 400], temperature_K=325,
        table_current_A=cat(ones(4, 5), 5 .* ones(4, 5); dims=3)).core
    @test hot.current_A ≈ 2 .* ones(4, 5)
    @test_throws ArgumentError NChannelIGBT(; parameterization=:table, table_current_A=ones(3, 5))
    @test_throws ArgumentError NChannelIGBT(; parameterization=:lookup)

    capacitors = NChannelIGBT(; capacitance_spec=:terminal_table, cap_collector_V=[0, 10], cap_gate_V=[0, 10],
        Cge_table_F=[1 2; 3 4], Cgc_table_F=[5 6; 7 8], Cce_table_F=[9, 10]).parts[end][2]
    @test capacitors isa NuriNetwork.EEIGBTCapacitors
    @test collect(NuriNetwork.ee_igbt_capacitances(capacitors, 5.0, 5.0)) ≈ [2.5, 6.5, 9.5]
    # 표 밖은 끝 값이다.
    @test collect(NuriNetwork.ee_igbt_capacitances(capacitors, 20.0, -5.0)) ≈ [3, 7, 9]
    oxide = NChannelIGBT(; capacitance_spec=:terminal, gate_collector_charge=:nonlinear).parts[end][2]
    # V_CG = v_CE − v_GE < −5 V이면 C_GC = C_OX (20 nF), 아니면 C_gc (2.7 nF).
    @test NuriNetwork.ee_igbt_capacitances(oxide, 6.0, 0.0)[2] == 20e-9
    @test NuriNetwork.ee_igbt_capacitances(oxide, 4.0, 0.0)[2] == 2.7e-9
    @test_throws ArgumentError NChannelIGBT(; gate_collector_charge=:quadratic)

    errors = ElectricalIGBTFixtures.igbt_errors("ig_table_hot", BDF(; relative_tolerance=1e-8,
        absolute_tolerance=1e-10))[1]
    for column in sort(collect(keys(errors)))
        @test errors[column] <= 1e-5
    end
end

@testset "312v N-Channel IGBT case file keys" begin
    igbt = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "q", "type" => "n_channel_igbt",
        "nodes" => ["g", "c", "e"], "temperature_dependence" => "ices_vcesat", "temperature_K" => 398.15,
        "transit_time_s" => 1e-6), "n_channel_igbt")
    @test igbt isa NChannelIGBT
    @test igbt.core.transit_time_s == 1e-6
    @test isapprox(igbt.core.threshold_V, 5.22379; atol=2e-3)
    # 표는 행마다 V_GE인 중첩 목록이다.
    table = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "q", "type" => "n_channel_igbt",
        "nodes" => ["g", "c", "e"], "parameterization" => "table", "table_gate_V" => [0, 10],
        "table_collector_V" => [0, 5], "table_current_A" => [[0, 0], [0, 50]]), "n_channel_igbt")
    @test table.core.current_A == [0 0; 0 50]
end
