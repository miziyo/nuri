# 작업 304a: 이상 스위칭 반도체의 포트, 전환 요구 함수, 매개변수 검사, 등록을 검증한다.

@testset "304a Electrical 이상 스위칭 반도체" begin
    @testset "1. 포트와 감시 함수" begin
        for device in (IdealSemiconductorSwitch(), IdealMOSFET(), IdealIGBT(), GTO(), PiecewiseLinearThyristor())
            @test length(port_domains(device)) == 2
            @test component_inputs(device) == 1
            @test component_guards(device) == 1
            @test guard_directions(device) == (1,)
        end
        @test IdealMOSFET().kind === :switch
        @test IdealIGBT().forward_voltage_V == 0.8
        @test length(NuriNetwork.composite_port_domains(HalfBridge())) == 3
    end

    @testset "2. 전환 요구 함수" begin
        demand = NuriNetwork.switching_demand
        thyristor = PiecewiseLinearThyristor(; on_resistance_Ohm=0.1, threshold_V=1, forward_voltage_V=0.8,
            holding_current_A=1)
        # 꺼짐: 게이트와 순방향 전압이 모두 있어야 켠다.
        @test demand(thyristor, 2.0, 5.0, 0) == 1.0
        @test demand(thyristor, 0.0, 5.0, 0) == -1.0
        @test demand(thyristor, 2.0, 0.5, 0) ≈ -0.3
        # 켜짐: i = (v − V_f)/R_on = 0.5 A. 게이트가 있으면 유지, 없으면 I_hold = 1 A 아래라 끈다.
        @test demand(thyristor, 2.0, 0.85, 1) ≈ -0.5
        @test demand(thyristor, 0.0, 0.85, 1) ≈ 0.5
        gto = GTO(; on_resistance_Ohm=0.1, threshold_V=1, turn_off_threshold_V=-1, holding_current_A=1)
        @test demand(gto, -2.0, 10.0, 1) == 1.0
        igbt = IdealIGBT(; threshold_V=6)
        @test demand(igbt, 10.0, 0.7, 1) > 0
        @test demand(igbt, 5.0, 10.0, 1) == 1.0
        switch = IdealSemiconductorSwitch(; threshold_V=0.5)
        @test demand(switch, 1.0, -5.0, 0) == 0.5
        @test demand(switch, 1.0, -5.0, 1) == -0.5
    end

    @testset "3. 매개변수 검사" begin
        @test_throws ArgumentError SwitchingDevice(; kind=:bjt)
        @test_throws ArgumentError SwitchingDevice(; kind=:switch, forward_voltage_V=0.7)
        @test_throws ArgumentError IdealMOSFET(; on_resistance_Ohm=0)
        @test_throws ArgumentError GTO(; holding_current_A=-1)
    end

    @testset "4. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "t", "type" => "thyristor_piecewise_linear", "nodes" => ["a", "k"],
            "I_hold" => 0.2)
        @test NuriNetwork.network_component_from_params(params).holding_current_A == 0.2
        bridge = Dict{String, Any}("name" => "hb", "type" => "half_bridge_ideal_switching", "nodes" => ["p", "n", "m"],
            "Vth" => 1.0)
        @test NuriNetwork.network_component_from_params(bridge) isa HalfBridge
    end
end
