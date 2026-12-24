# 작업 311x: H-Bridge의 출력 가지 식, 모드, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "h_bridge_fixtures.jl"))

@testset "311x Electrical H-Bridge" begin
    @testset "1. 출력 가지" begin
        bridge = HBridge()
        # 켜짐: 전류 = (v − V)/R_on.
        @test all(NuriNetwork.h_bridge_branch(bridge, 1, 0.0, 5.0) .≈ (10.0, -120.0))
        # 역방향 켜짐: E = −V.
        @test NuriNetwork.h_bridge_branch(bridge, 3, 0.0, 5.0)[2] ≈ 120.0
        # 환류 (스위치 1 + 다이오드 1): v < 0이면 R_on/2 + R_d, 아니면 막힘.
        @test NuriNetwork.h_bridge_branch(bridge, 0, 0.0, -1.0)[1] ≈ 1 / 0.1
        @test NuriNetwork.h_bridge_branch(bridge, 0, 0.0, 1.0)[1] == 1e-6
        @test NuriNetwork.h_bridge_brake_resistance_Ohm(bridge) ≈ 0.05 + 0.025
        @test NuriNetwork.h_bridge_branch(bridge, 5, 0.0, 1.0)[1] ≈ 1 / 0.075
        diodes = HBridge(; freewheeling=:two_diodes)
        @test NuriNetwork.h_bridge_branch(diodes, 0, 0.0, 13.0)[1] ≈ 10.0
        @test NuriNetwork.h_bridge_branch(diodes, 0, 0.0, 3.0)[1] == 1e-6
        averaged = HBridge(; simulation=:averaged)
        # D = 3/5: E = 7.2 V. 부하 전류 (E − v)/R_on > 0이면 R_on, 회생이면 막힘.
        @test all(NuriNetwork.h_bridge_branch(averaged, 0, 3.0, 7.0) .≈ (10.0, -72.0))
        @test NuriNetwork.h_bridge_branch(averaged, 0, 3.0, 7.5)[1] == 1e-6
        @test NuriNetwork.h_bridge_branch(HBridge(; simulation=:averaged, regenerative_braking=:always), 0, 3.0, 7.5)[1] ≈ 10
        # D는 위로만 자른다.
        @test NuriNetwork.h_bridge_branch(averaged, 0, 8.0, 0.0)[2] ≈ -120.0
    end

    @testset "2. 모드" begin
        bridge = HBridge()
        @test NuriNetwork.next_mode(bridge, 0, 1) == 1
        @test NuriNetwork.next_mode(bridge, 3, 2) == 1
        @test NuriNetwork.next_mode(bridge, 1, 3) == 5
        @test NuriNetwork.guard_directions(bridge) == (1, 1, 1)
    end

    @testset "3. 입력 검사" begin
        @test_throws ArgumentError HBridge(; simulation=:unsmoothed)
        @test_throws ArgumentError HBridge(; freewheeling=:none)
        @test_throws ArgumentError HBridge(; regenerative_braking=:never)
        @test_throws ArgumentError HBridge(; on_resistance_Ohm=0)
    end

    @testset "4. 케이스 파일 등록" begin
        bridge = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "h", "type" => "h_bridge",
            "nodes" => ["a", "b", "c", "d", "e", "f"], "simulation" => "averaged", "output_voltage_V" => 24))
        @test bridge.averaged
        @test bridge.output_voltage_V == 24
    end

    @testset "5. 기준해 비교" begin
        for name in ElectricalHBridgeFixtures.H_BRIDGE_CASE_NAMES
            case = ElectricalHBridgeFixtures.H_BRIDGE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalHBridgeFixtures.h_bridge_reference(name, times_s)[:, 2:2:end]
            result = simulate(ElectricalHBridgeFixtures.h_bridge_case_system(name),
                BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12); t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalHBridgeFixtures.h_bridge_relative_error(result.outputs["net"][:, 2:2:end], reference) <= 5e-6
        end
    end
end
