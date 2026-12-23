# 작업 304d: 트랜지스터 6종의 식, 매개변수 유도, 합성 구조, 등록을 검증한다.

@testset "304d Electrical 트랜지스터" begin
    thermal_V = 1.3806503e-23 * 298.15 / 1.602176e-19

    @testset "1. Ebers-Moll 전류와 미분" begin
        junction = BipolarJunction(; saturation_current_A=1e-14, forward_beta=100, reverse_beta=2,
            forward_early_voltage_V=50)
        vbe = 0.65
        vbc = -4.0
        ef = exp(vbe / thermal_V)
        er = exp(vbc / thermal_V)
        collector_A, base_A, c_be, c_bc, b_be, b_bc = bipolar_currents_A(junction, vbe, vbc)
        @test collector_A ≈ 1e-14 * ((ef - er) * (1 - vbc / 50) - (er - 1) / 2)
        @test base_A ≈ 1e-14 * ((ef - 1) / 100 + (er - 1) / 2)
        step = 1e-8
        @test c_be ≈ (bipolar_currents_A(junction, vbe + step, vbc)[1] - collector_A) / step rtol = 1e-5
        @test c_bc ≈ (bipolar_currents_A(junction, vbe, vbc + step)[1] - collector_A) / step rtol = 1e-5
        @test b_be ≈ (bipolar_currents_A(junction, vbe + step, vbc)[2] - base_A) / step rtol = 1e-5
        # 넘침 방지: x > 40이면 직선.
        @test NuriNetwork.ee_transistor_exponential(45.0)[1] ≈ 6 * exp(40.0)
    end

    @testset "2. 데이터시트 매개변수" begin
        npn = NPNBipolarTransistor()
        # Simscape 방식 (docs/problems/171 1번): RB 전압 강하, h 측정점 V_ce = 5 V.
        ratio_A = 0.5e-3 / expm1((0.55 - 0.5e-3) / thermal_V)
        vbe_h = thermal_V * log(1e-3 / 100 / ratio_A + 1)
        early_V = 1e-3 / 50e-6 - 5 + vbe_h
        beta = 100 / (1 + (5 - vbe_h - thermal_V) / early_V)
        @test npn.junction.forward_early_voltage_V ≈ early_V
        @test npn.junction.forward_beta ≈ beta
        @test npn.junction.saturation_current_A ≈ beta * ratio_A
        simple = NPNBipolarTransistor(; datasheet_method=:simple)
        @test simple.junction.forward_beta == 100
        @test simple.junction.forward_early_voltage_V ≈ 1e-3 / 50e-6
        @test simple.junction.saturation_current_A ≈ 100 * 0.5e-3 / expm1(0.55 / thermal_V)
        @test_throws ArgumentError NPNBipolarTransistor(; datasheet_method=:other)
        pnp = PNPBipolarTransistor()
        @test pnp.junction.polarity == -1
        @test pnp.junction.saturation_current_A ≈ npn.junction.saturation_current_A
        jfet = NChannelJFET()
        x = 2 * 3e-3 / 3000e-6
        ratio = 10e-6 / 3e-3
        lambda = ratio / (1 - 15 * ratio)
        @test jfet.channel.threshold_voltage_V ≈ -x
        @test jfet.channel.channel_modulation_1_V ≈ lambda
        @test jfet.channel.beta_A_V2 ≈ 3e-3 / (x^2 * (1 + 15 * lambda))
        @test jfet.channel.saturation_current_A ≈ 0.5e-9
        @test jfet.gate_source_capacitance_F ≈ 3e-12
        # 데이터시트 측정점에서 포화 전류가 I_dss다.
        @test jfet_channel_current_A(jfet.channel, 0.0, -15.0)[1] ≈ 3e-3
        pjfet = PChannelJFET()
        @test pjfet.channel.threshold_voltage_V ≈ jfet.channel.threshold_voltage_V
        mosfet = NChannelMOSFET()
        # R_DS(on)은 RS + RD를 포함하고 채널 V_GS는 I_D RS만큼 낮다 (docs/problems/171 4번).
        vds = 6 * (0.025 - 1e-4 - 0.01)
        vgs = 10 - 6 * 1e-4
        @test mosfet.channel.gain_A_V2 ≈ 6 / ((vgs - 1.7) * vds - vds^2 / 2)
        @test mosfet_channel_current_A(mosfet.channel, vgs, vgs - vds)[1] ≈ 6
        old = NChannelMOSFET(; rds_on_includes_terminals=false)
        @test old.channel.gain_A_V2 ≈ 6 / ((10 - 1.7) * 0.15 - 0.15^2 / 2)
        @test NChannelJFET(; gate_drain_leakage=:physical).channel.drain_leakage_factor == 1
        @test jfet.channel.drain_leakage_factor == 2
        @test_throws ArgumentError NChannelJFET(; gate_drain_leakage=:other)
        @test mosfet.drain_source_capacitance_F == 0
        @test PChannelMOSFET().channel.gain_A_V2 ≈ mosfet.channel.gain_A_V2
    end

    @testset "3. 채널 전류의 연속성과 대칭" begin
        jfet = JFETChannel(; beta_A_V2=1e-3, threshold_voltage_V=-2, channel_modulation_1_V=0.01)
        # 선형·포화 경계 (V_DS = V_GS − V_t0 = 2)에서 이어진다.
        @test jfet_channel_current_A(jfet, 0.0, -2.0 + 1e-9)[1] ≈ jfet_channel_current_A(jfet, 0.0, -2.0 - 1e-9)[1]
        # 역방향 포화는 음수이고 선형 구간과 이어진다 (V_GD = 0, V_DS = −2).
        reverse_A = jfet_channel_current_A(jfet, -2.0, 0.0)[1]
        @test reverse_A < 0
        @test reverse_A ≈ jfet_channel_current_A(jfet, -2.0 + 1e-9, 1e-9)[1] rtol = 1e-6
        mosfet = MOSFETChannel(; gain_A_V2=2, threshold_voltage_V=1, channel_modulation_1_V=0.05)
        # 대칭: D, S를 바꾸면 전류 부호만 바뀐다.
        forward_A = mosfet_channel_current_A(mosfet, 5.0, 3.0)[1]
        @test mosfet_channel_current_A(mosfet, 3.0, 5.0)[1] ≈ -forward_A
        @test mosfet_channel_current_A(mosfet, 0.5, 0.0)[1] == 0
    end

    @testset "4. 합성 구조" begin
        parts = NuriNetwork.composite_parts(NPNBipolarTransistor())
        @test [part[1] for part in parts] == ["rb", "rc", "re", "junction", "cbe", "cbc"]
        no_parasitics = NPNBipolarTransistor(; RB=0, RC=0, RE=0, CBE=0, CBC=0)
        @test NuriNetwork.composite_parts(no_parasitics)[1][3] == (1, 2, 3)
        triangle_parts = NuriNetwork.composite_parts(NChannelMOSFET(; Coss=200e-12))
        @test triangle_parts[end][2] isa CapacitorTriangle
        @test [part[1] for part in NuriNetwork.composite_parts(NChannelMOSFET())] == ["rd", "rs", "channel", "cgs", "cgd"]
    end

    @testset "5. 매개변수 검사" begin
        @test_throws ArgumentError NPNBipolarTransistor(; TF=1e-9)
        @test_throws ArgumentError NPNBipolarTransistor(; parameterization=:table)
        @test_throws ArgumentError NPNBipolarTransistor(; parameterization=:equation, VAF=-1)
        @test_throws ArgumentError NChannelJFET(; small_signal_point_V=(0, 10))
        @test_throws ArgumentError NChannelJFET(; Ciss=1e-12)
        @test_throws ArgumentError NChannelMOSFET(; Rds_on_Ohm=10)
        @test_throws ArgumentError BipolarJunction(; polarity=:x)
        @test_throws ArgumentError CapacitorTriangle(; gate_source_F=1e-12, gate_drain_F=0, drain_source_F=1e-12)
    end

    @testset "6. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "q", "type" => "npn_bipolar_transistor", "nodes" => ["b", "c", "ground"],
            "parameterization" => "equation", "IS" => 2e-14)
        @test NuriNetwork.network_component_from_params(params).junction.saturation_current_A ≈ 2e-14
        jfet = Dict{String, Any}("name" => "j", "type" => "p_channel_jfet", "nodes" => ["g", "d", "s"],
            "parameterization" => "equation", "Vt0" => 2.0)
        @test NuriNetwork.network_component_from_params(jfet).channel.threshold_voltage_V ≈ -2.0
        mosfet = Dict{String, Any}("name" => "m", "type" => "n_channel_mosfet", "nodes" => ["g", "d", "s"],
            "parameterization" => "equation", "K" => 3.0)
        @test NuriNetwork.network_component_from_params(mosfet).channel.gain_A_V2 == 3
    end
end
