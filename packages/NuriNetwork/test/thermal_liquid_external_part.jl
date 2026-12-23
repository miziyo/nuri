# 다른 풀이기가 푸는 부품의 자리 (`ExternalPartTL`): 매개변수 검사, 야코비안, 정상 상태의 식, 값 바꾸기.

@testset "다른 풀이기가 푸는 부품의 자리 (TL)" begin
    @testset "매개변수 검사" begin
        for keywords in ((mass_flow_kg_s=0,), (resistance_Pa_s_kg=-1,), (volume_m3=0,), (area_m2=-1,), (heat_W=NaN,), (inlet_temperature_K=0,))
            @test_throws ArgumentError ExternalPartTL(; keywords...)
        end
        network = PhysicalNetwork()
        add_component!(network, "part", ExternalPartTL(; initial_pressure_Pa=100), "a", "b")
        @test_throws ArgumentError NetworkBlock(network)
    end

    # 저장조 → 압력 원천 → 부품 → 저장조
    area_m2 = 1e-5
    pump_Pa = 200.0
    function part_block(; keywords...)
        network = PhysicalNetwork()
        add_component!(network, "tank", ReservoirTL(; area_m2, reservoir_temperature_K=300.0), "n1")
        add_component!(network, "pump", PressureSourceTL(; source_type=:constant, pressure_differential_Pa=pump_Pa, power_spec=:none, area_m2), "n1", "n2")
        add_component!(network, "part", ExternalPartTL(; area_m2, keywords...), "n2", "n3")
        add_component!(network, "drain", ReservoirTL(; area_m2, reservoir_temperature_K=300.0), "n3")
        return network
    end
    law = (pressure_drop_Pa=150, mass_flow_kg_s=2e-3, resistance_Pa_s_kg=1e5, heat_W=20, heat_slope_W_K=-0.5, inlet_temperature_K=290)
    @test pipe_jacobian_mismatch_count(part_block(; law...), Float64[], 1e-4) == 0

    @testset "정상 상태" begin
        block = NetworkBlock(part_block(; law...))
        system = BlockSystem()
        add_block!(system, "net", block)
        name, part = only(external_parts(block))
        @test name == "part"
        method = BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-12)
        # 압력 강하의 식을 펌프 압력으로 푼 유량, 300 K에서 받는 열, 에너지 균형으로 구한 출구 엔탈피
        function check(; pressure_drop_Pa, mass_flow_kg_s, resistance_Pa_s_kg, heat_W, heat_slope_W_K, inlet_temperature_K)
            flow, inlet, outlet, inlet_pressure, outlet_pressure, heat = simulate(system, method; t_end=2000.0, n_steps=2).outputs["net"][:, end]
            @test flow ≈ mass_flow_kg_s + (pump_Pa - pressure_drop_Pa) / resistance_Pa_s_kg rtol = 1e-6
            @test inlet_pressure - outlet_pressure ≈ pump_Pa rtol = 1e-6
            @test inlet ≈ 300 atol = 1e-3
            @test heat ≈ heat_W + heat_slope_W_K * (300 - inlet_temperature_K) rtol = 1e-5
            enthalpy(temperature, pressure) = tl_internal_energy(part.fluid, temperature, pressure).value + pressure / tl_density(part.fluid, temperature, pressure).value
            @test flow * (enthalpy(outlet, outlet_pressure) - enthalpy(inlet, inlet_pressure)) ≈ heat rtol = 1e-4
        end
        check(; law...)
        # 이미 만든 회로의 식을 바꾼다. 잘못된 값이면 아무것도 바꾸지 않는다.
        changed = (pressure_drop_Pa=80, mass_flow_kg_s=1e-3, resistance_Pa_s_kg=8e4, heat_W=5, heat_slope_W_K=0, inlet_temperature_K=300)
        set_external_part!(part; changed...)
        @test_throws ArgumentError set_external_part!(part; changed..., pressure_drop_Pa=70, inlet_temperature_K=-1)
        check(; changed...)
    end
end
