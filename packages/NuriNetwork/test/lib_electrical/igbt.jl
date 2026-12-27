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

@testset "IGBT의 큰 보정과 용량의 내부 단위" begin
    # 수조 V까지 벗어난 Newton 시험점에서도 V_EB 또는 −V_BC가 한 번에 1.2 V를 넘지 않는다.
    location = NuriNetwork.LocalView([1, 2, 0, 3], 4:4, 1:1, 1:0, 1:0, 1:0)
    point = NuriNetwork.NetworkPoint([301.0, 300.0, 7.0, 0.0], [1.0], Float64[], 0.0)
    for transit_s in (0.0, 150e-9)
        core = NuriNetwork.EEIGBTCore(2e-4, 1.2, 5.0, 1.0, 160.0, 0.077, transit_s)
        step = [2.3e12, 2.3e12, 0.0, 0.0]
        fraction = NuriNetwork.newton_step_scale(core, location, point, step)
        @test 0 < fraction < 1e-3
        @test isapprox(-300 + step[2] * fraction, 1.2; atol=1e-12)
        @test NuriNetwork.newton_step_scale(core, location, point, zeros(4)) == 1.0
    end

    # 상태는 V, 대수 미지수는 V/μs다. 2 V/μs, −3 V/μs에서 세 용량의 전류를 따로 더한다.
    capacitors = NuriNetwork.EEIGBTCapacitors([0.0], [0.0], fill(20e-9, 1, 1),
        fill(3e-9, 1, 1), [1e-9], true, 40e-9, -4.0)
    location = NuriNetwork.LocalView([1, 2, 0], 3:4, 1:2, 1:0, 1:0, 1:0)
    for (collector_V, capacitance_F) in ((20.0, 3e-9), (1.0, 40e-9))
        point = NuriNetwork.NetworkPoint([6.0, collector_V, 2.0, -3.0], [6.0, collector_V], Float64[], 0.0)
        residual = zeros(4)
        jacobian = zeros(4, 4)
        rates = zeros(2)
        NuriNetwork.evaluate!(residual, jacobian, capacitors, location, point, 0)
        NuriNetwork.state_derivatives!(rates, capacitors, location, point, 0)
        @test rates == [2e6, -3e6]
        gate_A = 20e-9 * 2e6 + capacitance_F * 5e6
        collector_A = -1e-9 * 3e6 - capacitance_F * 5e6
        @test residual ≈ [gate_A, collector_A, 0.0, 0.0]
        @test jacobian[1:2, 3:4] * [2.0, -3.0] ≈ [gate_A, collector_A]
    end
end

@testset "IGBT 정격점의 두 맞춤 방법" begin
    native = NChannelIGBT().core
    @test native == NChannelIGBT(; rating_fit=:precise).core
    @test_throws ArgumentError NChannelIGBT(; rating_fit=:unknown)
    @test_throws ArgumentError NChannelIGBT(; rating_fit=:simscape, temperature_dependence=:ices_vcesat)
    @test_throws ArgumentError NChannelIGBT(; rating_fit=:simscape, parameterization=:table)
    @test_throws ArgumentError NChannelIGBT(; rating_fit=:simscape, Vge_sat_V=6)
    @test_throws ArgumentError NChannelIGBT(; rating_fit=:simscape, Vce_sat_V=0.4)

    # 정격점과 별개의 저항 부하에서 역산한 K와 비교한다. 개별 시각의 전류 표본을 넣지 않는다.
    # Simscape Electrical R2026a, 전원 12 V, 게이트 15 V, 직렬 저항 0.5 Ω, 25 °C.
    for (emission, beta, current_A, gate_V, reference) in ((1, 50, 400, 10, 1.9726414),
            (3, 1, 400, 10, 83.19224682), (3, 1, 300, 15, 18.86121204))
        model = NChannelIGBT(; rating_fit=:simscape, emission, forward_beta=beta, Ice_sat_A=current_A,
            Vge_sat_V=gate_V)
        @test isapprox(model.core.gain_A_V2, reference; rtol=1e-5)
        # 정격 조건에서 실제 정적 방정식을 다시 풀어 관측 이득의 물리 오차도 확인한다.
        predicted = NuriNetwork.ee_igbt_static_collector_A(model.core, gate_V, 2.6, (0.001, 0.001))
        @test abs(predicted - current_A) / current_A < 2e-4
    end
    params = Dict{String, Any}("name" => "Q", "nodes" => ["g", "c", "e"], "rating_fit" => "simscape")
    imported = NuriNetwork.lane_component_from_params(params, "n_channel_igbt")
    @test imported.core == NChannelIGBT(; rating_fit=:simscape).core
end

@testset "역전달 용량표의 가로축은 컬렉터와 게이트 사이의 전압이다" begin
    # C_GE = C_ies - C_res, C_CE = C_oes - C_res는 V_CE에서 읽는다.
    device = NChannelIGBT(; capacitance_spec=:input_table, cap_collector_V=[0, 4, 12],
        Cies_table_F=[32e-9, 25e-9, 19e-9], Cres_table_F=[5e-9, 3e-9, 1e-9],
        Coes_table_F=[14e-9, 7e-9, 3e-9])
    component = device.parts[end][2]
    for (gate_V, collector_V, expected_nF) in (
            (0.0, 4.0, [22, 3, 4]), (3.0, 4.0, [22, 4.5, 4]),
            (5.0, 4.0, [22, 5, 4]), (-4.0, 4.0, [22, 2, 4]),
            (4.0, 8.0, [20, 3, 3]), (1.0, 15.0, [18, 1, 2]))
        values = NuriNetwork.ee_igbt_capacitances(component, gate_V, collector_V)
        @test collect(values) .* 1e9 ≈ expected_nF
    end
end

@testset "용량 분기마다 직렬 저항을 두면 용량 전압 세 개는 독립이다" begin
    options = (; capacitance_spec=:input_table, cap_collector_V=[0, 4, 12],
        Cies_table_F=[32e-9, 25e-9, 19e-9], Cres_table_F=[5e-9, 3e-9, 1e-9],
        Coes_table_F=[14e-9, 7e-9, 3e-9])
    device = NChannelIGBT(; options..., capacitance_series_Ohm=1e-6)
    component = device.parts[end][2]
    @test NuriNetwork.component_states(component) == 3
    @test NuriNetwork.component_internals(component) == 3
    @test NuriNetwork.initial_states(component) == zeros(3)
    @test NuriNetwork.port_domains(component) == (NuriNetwork.Electrical, NuriNetwork.Electrical, NuriNetwork.Electrical)
    position = NuriNetwork.LocalView([1, 2, 0], 3:5, 1:3, 1:0, 1:0, 1:0)
    raw = [3e-6, 1e-6, 3.0, 1.0, -2.0]
    point = NuriNetwork.NetworkPoint(raw, zeros(3), Float64[], 0.0)
    residual = zeros(5)
    jacobian = zeros(5, 5)
    rates = zeros(3)
    NuriNetwork.evaluate!(residual, jacobian, component, position, point, 0)
    @test residual[1:2] == [5.0, -1.0]
    @test maximum(abs, residual[3:5]) < 1e-18
    @test jacobian * raw ≈ residual
    NuriNetwork.state_derivatives!(rates, component, position, point, 0)
    @test rates ≈ [3 / 27e-9, 1 / 9e-9, -2 / 5e-9]
    other = NuriNetwork.NetworkPoint(raw, [3.0, 4.0, 2.0], Float64[], 0.0)
    NuriNetwork.state_derivatives!(rates, component, position, other, 0)
    @test rates ≈ [3 / 22e-9, 1 / 4e-9, -2 / 4e-9]
    two = NChannelIGBT(; options..., Coes_table_F=zeros(3), capacitance_series_Ohm=2e-6).parts[end][2]
    @test NuriNetwork.component_states(two) == 2
    pair = NuriNetwork.LocalView([1, 2, 0], 3:4, 1:2, 1:0, 1:0, 1:0)
    two_point = NuriNetwork.NetworkPoint([3.0, 4.0, 3.0, -2.0], [3.0, 2.0], Float64[], 0.0)
    pair_rates = zeros(2)
    NuriNetwork.state_derivatives!(pair_rates, two, pair, two_point, 0)
    @test pair_rates ≈ [3 / 22e-9, -2 / 4e-9]
    @test_throws ArgumentError NChannelIGBT(; options..., Coes_table_F=[5e-9, 7e-9, 3e-9], capacitance_series_Ohm=1e-6)
    @test_throws ArgumentError NChannelIGBT(; options..., capacitance_series_Ohm=-1.0)
    @test_throws ArgumentError NChannelIGBT(; capacitance_series_Ohm=1e-6)
end
