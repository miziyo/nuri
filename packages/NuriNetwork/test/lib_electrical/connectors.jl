# 작업 311c: Busbar, Busbar (DC), Cable and Connectors의 배치, 도체 값, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "connectors_fixtures.jl"))

@testset "311c Electrical Busbar, Busbar (DC), Cable and Connectors" begin
    @testset "1. Busbar 배치" begin
        busbar = BusbarThreePhase(; connections=4)
        parts = NuriNetwork.composite_parts(busbar)
        @test length(parts) == 9
        @test parts[end][3] == (3, 12)
        @test length(NuriNetwork.composite_port_domains(busbar)) == 12
        @test NuriNetwork.composite_parts(BusbarThreePhase(; connections=1))[1][2] isa OpenCircuitThreePhase
        dc = BusbarDC(; connections=3)
        @test NuriNetwork.composite_parts(dc)[4][3] == (2, 6)
        @test_throws ArgumentError BusbarThreePhase(; connections=5)
        @test_throws ArgumentError BusbarDC(; connections=0)
    end

    @testset "2. 도체 값" begin
        # AWG 10 지름 2.588 mm, AWG 36 지름 0.127 mm.
        @test awg_diameter_m(10) ≈ 2.588e-3 rtol = 1e-3
        @test awg_diameter_m(36) ≈ 0.127e-3
        dc = cable_conductor_values(; length_m=2, diameter_m=1e-3)
        @test dc.resistance_Ohm ≈ 2 / (5.96e7 * pi * 0.25e-6)
        @test dc.inductance_H ≈ 2e-7 * 2 * (log(4 / 0.5e-3) - 1)
        # 표피 깊이 δ = 1/√(π μ σ f)가 반지름보다 작으면 저항이 커지고 Y < 1이다.
        skin = cable_conductor_values(; length_m=2, diameter_m=10e-3, skin_effect=true, frequency_Hz=1e4)
        depth = 1 / sqrt(pi * 4pi * 1e-7 * 5.96e7 * 1e4)
        @test skin.resistance_Ohm ≈ 2 / (5.96e7 * pi * (25e-6 - (5e-3 - depth)^2))
        cable = CableAndConnectors(; conductors=3, input_connector=false)
        parts = NuriNetwork.composite_parts(cable)
        # 출력 연결자 접점 3 + 핀 누설 3 + 도체 3.
        @test length(parts) == 9
        @test parts[end][3] == (3, "output_pin_3")
        @test_throws ArgumentError CableAndConnectors(; gauge=50)
    end

    @testset "3. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "c", "type" => "cable_and_connectors", "nodes" => ["i", "o"],
            "gauge" => 20, "length_m" => 3)
        cable = NuriNetwork.network_component_from_params(params)
        @test cable.resistance_Ohm ≈ 3 / (5.96e7 * pi * (awg_diameter_m(20) / 2)^2)
        busbar = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "b", "type" => "busbar_dc",
            "nodes" => ["p", "n"], "connections" => 1))
        @test busbar.connections == 1
    end

    @testset "4. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalConnectorsFixtures.CONNECTOR_CASE_NAMES
            case = ElectricalConnectorsFixtures.CONNECTOR_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalConnectorsFixtures.connector_reference_outputs(name, times_s)
            system = ElectricalConnectorsFixtures.connector_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalConnectorsFixtures.connector_relative_error(name, result.outputs["net"], reference) <= 2e-10
        end
    end
end
