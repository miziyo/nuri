# 작업 507 E-NTU, 비소산 열전달의 시험: 효율 식의 극한, 표 보간, 회로망 열유량.
using NuriNetwork
using NuriSystem
using Test

# 고온 400 K → 열유량 센서 → 열교환 부품 → 저온 300 K. 출력은 센서 열유량 [W].
function heat_exchanger_static_flow(component, inputs)
    network = PhysicalNetwork()
    add_component!(network, "hot", TemperatureSource(; temperature_K=400), "a")
    add_component!(network, "flow", HeatFlowRateSensor(), "a", "b")
    add_component!(network, "exchanger", component, "b", "c")
    add_component!(network, "cold", TemperatureSource(; temperature_K=300), "c")
    block = NetworkBlock(network)
    outputs = zeros(NuriSystem.n_outputs(block))
    NuriSystem.outputs!(outputs, block, Float64[], inputs, 0.0)
    return outputs[1]
end

@testset "507. 열교환기 열전달 (E-NTU, 비소산)" begin
    @testset "1. 효율 식" begin
        # 대향류 C_r → 0이면 1 − e^(−N), 평행류 C_r = 1이면 (1 − e^(−2N)) / 2.
        @test NuriNetwork.entu_counter_flow(2.0, 1e-12) ≈ 1 - exp(-2) rtol = 1e-10
        @test NuriNetwork.entu_parallel_flow(2.0, 1.0) ≈ (1 - exp(-4)) / 2 rtol = 1e-14
        # 셸 1개 식은 N → ∞에서 2 / (1 + C + √(1 + C²)).
        @test NuriNetwork.entu_shell_tube(200.0, 0.5, 1) ≈ 2 / (1.5 + sqrt(1.25)) rtol = 1e-12
        # 셸 n개는 셸 1개보다 효율이 높다.
        @test NuriNetwork.entu_shell_tube(1.0, 0.5, 3) > NuriNetwork.entu_shell_tube(1.0, 0.5, 1)
        # 직교류 섞임·안 섞임: 섞인 유체가 C_min이면 1 − exp(−(1 − e^(−CN))/C).
        @test NuriNetwork.entu_cross_flow(1.0, 0.5, :mixed_unmixed, true) ≈ 1 - exp(-(1 - exp(-0.5)) / 0.5)
        @test NuriNetwork.entu_cross_flow(1.0, 0.5, :mixed_unmixed, false) ≈ 2 * (1 - exp(-0.5 * (1 - exp(-1))))
    end

    @testset "2. E-NTU 전도도" begin
        # 큰 HC와 오염 0, 면적 1이면 UA = 1 / (1/400 + 1/400) = 200 W/K (PC 탐침 1행: ε 0.73420716648324).
        component = ENTUHeatTransfer(; area_1_m2=1, area_2_m2=1, fouling_1_m2K_W=0, fouling_2_m2K_W=0)
        result = entu_conductance(component, 100.0, 400.0, 400.0, 400.0)
        @test result.effectiveness ≈ 0.73420716648324 rtol = 1e-12
        @test result.ntu ≈ 1.99900049975012 rtol = 1e-12
        # C가 0이면 열이 흐르지 않는다.
        @test entu_conductance(component, 0.0, 400.0, 400.0, 400.0).conductance_W_K == 0
        # 표 방식: 표 마디에서는 표 값, 범위 밖은 가장자리 값.
        table = ENTUHeatTransfer(; flow_arrangement=:generic)
        @test NuriNetwork.heat_exchanger_bilinear(table.ntu_table, table.ratio_table, table.effectiveness_table, 2.0,
            0.5) == 0.68
        @test NuriNetwork.heat_exchanger_bilinear(table.ntu_table, table.ratio_table, table.effectiveness_table, 9.0,
            2.0) == 0.58
        @test_throws ArgumentError ENTUHeatTransfer(; flow_arrangement=:spiral)
        @test_throws ArgumentError ENTUHeatTransfer(; shell_passes=0)
    end

    @testset "3. 비소산 전도도" begin
        component = SpecificDissipationHeatTransfer()
        # 표 마디 (ṁ₁ 1, ṁ₂ 1) = 0.8227 kW/K, C_min = 2 √(1 + 1e-6) kW/K보다 작다.
        result = specific_dissipation_conductance(component, 2.0, 1.0, 3.0, 1.0)
        @test result.conductance_W_K ≈ 822.7 rtol = 1e-14
        # 유량 부호는 무관하다.
        @test specific_dissipation_conductance(component, 2.0, -1.0, 3.0, -1.0).conductance_W_K ≈ 822.7 rtol = 1e-14
        # 작은 유량에서는 C_min = c_p √(ṁ² + ṁ_th²)로 막힌다.
        @test specific_dissipation_conductance(component, 2.0, 0.0, 3.0, 1.0).conductance_W_K ≈ 2.0 rtol = 1e-14
    end

    @testset "4. 케이스 파일 부품" begin
        from_case(params) = NuriNetwork.network_component_from_params(params)
        component = from_case(Dict("type" => "entu_heat_transfer", "flow_arrangement" => "cross",
            "cross_flow_arrangement" => "unmixed_unmixed", "area_1_m2" => 0.5,
            "effectiveness_table" => [[0.3, 0.3, 0.3, 0.3, 0.3], [0.6, 0.55, 0.5, 0.47, 0.43],
                [0.85, 0.76, 0.68, 0.61, 0.55], [0.94, 0.83, 0.72, 0.65, 0.58], [0.98, 0.86, 0.75, 0.66, 0.58],
                [0.99, 0.86, 0.75, 0.66, 0.58]]))
        @test component.flow_arrangement === :cross
        @test component.area_m2 == (0.5, 0.01)
        @test component.effectiveness_table == ENTUHeatTransfer().effectiveness_table
        dissipation = from_case(Dict("type" => "specific_dissipation_heat_transfer", "threshold_mass_flow_kg_s" => 0.05))
        @test dissipation.threshold_mass_flow_kg_s == 0.05
        machine = from_case(Dict("type" => "positive_displacement_compressor_ma", "thermodynamic_model" => "isentropic",
            "nominal_inlet_relative_humidity" => 0.0))
        @test machine.machine.isentropic
        @test from_case(Dict("type" => "compressor_g", "efficiency_spec" => "constant")) isa CompressorG
        @test from_case(Dict("type" => "ejector_ma")) isa EjectorMA
        @test_throws ArgumentError from_case(Dict("type" => "turbine_ma", "unknown_key" => 1))
    end

    @testset "5. 회로망 열유량" begin
        component = ENTUHeatTransfer(; flow_arrangement=:cross, cross_flow_arrangement=:unmixed_unmixed)
        inputs = [150.0, 300.0, 80.0, 50.0]
        expected = entu_conductance(component, inputs...).conductance_W_K * 100
        @test heat_exchanger_static_flow(component, inputs) ≈ expected rtol = 1e-12
        dissipation = SpecificDissipationHeatTransfer()
        expected = specific_dissipation_conductance(dissipation, 2.0, 0.65, 3.0, 3.3).conductance_W_K * 100
        @test heat_exchanger_static_flow(dissipation, [2.0, 0.65, 3.0, 3.3]) ≈ expected rtol = 1e-12
    end
end
