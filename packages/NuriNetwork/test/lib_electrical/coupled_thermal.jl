# 작업 306a: 결합 인덕터와 열 모델의 식, 구조, 매개변수 검사, 등록을 검증한다.

@testset "306a Electrical 결합 인덕터·열 모델" begin
    @testset "1. Mutual Inductor 합성" begin
        parts = NuriNetwork.composite_parts(EEMutualInductor())
        @test [part[1] for part in parts] == ["r1", "r2", "inductor", "g1", "g2"]
        @test parts[4][2].resistance_Ohm ≈ 1e9
        bare = NuriNetwork.composite_parts(EEMutualInductor(; series_resistance_Ohm=(0, 0), parallel_conductance_S=(0, 0)))
        @test length(bare) == 1
        @test bare[1][3] == (1, 2, 3, 4)
    end

    @testset "2. Three-Winding 역행렬" begin
        inductor = ThreeWindingMutualInductor(; inductances_H=(1.0, 2.0, 3.0), couplings=(0.5, 0.2, 0.3))
        M12 = 0.5 * sqrt(2.0)
        M13 = 0.2 * sqrt(3.0)
        M23 = 0.3 * sqrt(6.0)
        matrix = [1.0 M12 M13; M12 2.0 M23; M13 M23 3.0]
        @test reshape(collect(inductor.inverse_inductance_1_H), 3, 3) * matrix ≈ [1.0 0 0; 0 1 0; 0 0 1]
        @test_throws ArgumentError ThreeWindingMutualInductor(; couplings=(0.99, 0.99, -0.99))
        @test_throws ArgumentError ThreeWindingMutualInductor(; couplings=(1.5, 0, 0))
    end

    @testset "3. Cauer·Foster" begin
        cauer = CauerThermalModel()
        @test cauer.capacities_J_K ≈ [0.0086, 0.054, 0.3624, 1.651] ./ (1e-3 .* [2.6468, 3.8701, 1.2007, 0.8824])
        parts = NuriNetwork.composite_parts(cauer)
        @test length(parts) == 8
        @test parts[2][3] == (1, "node_2")
        @test parts[8][3] == ("node_4", 2)
        foster = FosterThermalModel()
        @test component_states(foster) == 4
        @test_throws ArgumentError FosterThermalModel(; start_from_steady_state=true)
        @test_throws ArgumentError FosterThermalModel(; time_constants_s=[1.0])
        @test EEThermalResistor() isa ThermalResistance
    end

    @testset "4. Heatsink 식" begin
        # 사각 핀 기본값은 문서 데이터시트 표 (50 K에서 44.5 W)와 가깝다.
        @test heatsink_heat_flow_W(Heatsink(), 50.0, 0.0)[1] ≈ 44.5 rtol = 1e-3
        datasheet = Heatsink(; parameterization=:datasheet)
        @test heatsink_heat_flow_W(datasheet, 40.0, 0.0)[1] ≈ (23.6 + 44.5) / 2
        @test heatsink_heat_flow_W(datasheet, -5.0, 0.0)[1] ≈ -6.1 / 2
        forced = Heatsink(; parameterization=:datasheet, convection=:forced)
        @test heatsink_heat_flow_W(forced, 30.0, 1.5)[1] ≈ (61.1 + 73) / 2
        @test component_inputs(forced) == 1
        # 기울기는 차분과 맞는다 (ΔT = 0 근처 포함).
        for heatsink in (Heatsink(), Heatsink(; parameterization=:tabulated), Heatsink(; convection=:forced))
            for rise_K in (0.5, 20.0, 55.0)
                heat_W, slope = heatsink_heat_flow_W(heatsink, rise_K, 1.0)
                step = 1e-6
                @test slope ≈ (heatsink_heat_flow_W(heatsink, rise_K + step, 1.0)[1] -
                    heatsink_heat_flow_W(heatsink, rise_K - step, 1.0)[1]) / (2step) rtol = 1e-5
            end
        end
        @test_throws ArgumentError Heatsink(; parameterization=:curve)
        @test_throws ArgumentError Heatsink(; temperature_rises_K=[10, 5, 20, 30, 40])
    end

    @testset "5. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "m", "type" => "mutual_inductor_electrical",
            "nodes" => ["a", "ground", "b", "ground"], "L1" => 2.0)
        @test NuriNetwork.network_component_from_params(params).inductor.L1_H == 2
        heatsink = Dict{String, Any}("name" => "h", "type" => "heatsink", "nodes" => ["a", "c"],
            "parameterization" => "datasheet", "convection" => "forced",
            "Q_forced" => [[1, 2, 3, 4], [2, 3, 4, 5], [3, 4, 5, 6], [4, 5, 6, 7], [5, 6, 7, 8]])
        @test NuriNetwork.network_component_from_params(heatsink).heat_table_W[2, :] == [1, 2, 3, 4]
        foster = Dict{String, Any}("name" => "f", "type" => "foster_thermal_model", "nodes" => ["a", "b"],
            "R" => [1.0, 2.0], "tau" => [0.1, 0.2])
        @test component_states(NuriNetwork.network_component_from_params(foster)) == 2
    end
end
