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

    @testset "시간에 따라 정한 나가는 온도" begin
        network = part_block(; law...)
        block = NetworkBlock(network)
        system = BlockSystem()
        add_block!(system, "net", block)
        _, part = only(external_parts(block))
        ramp = (pressure_drop_Pa=80, mass_flow_kg_s=1e-3, resistance_Pa_s_kg=8e4, start_s=0.0, end_s=20.0, inlet_temperatures_K=(299.0, 298.0),
            outlet_temperatures_K=(300.0, 320.0), outlet_slope=0.25, specific_heat_J_kgK=4180.0, volume_m3=1e-9)
        ramp_external_part!(part; ramp...)
        outputs = simulate(system, BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10); t_end=20.0, n_steps=4).outputs["net"]
        # 들어오는 온도 300 K는 짐작보다 1 + t/20 K 높으므로, 나가는 온도는 정한 값보다 그 1/4만큼 높다.
        for (column, time_s) in enumerate((0.0, 5.0, 10.0, 15.0, 20.0))
            flow, inlet, outlet, _, _, heat = outputs[:, column]
            wanted = 300 + time_s + 0.25 * (1 + time_s / 20)
            @test flow ≈ 1e-3 + (pump_Pa - 80) / 8e4 rtol = 1e-5
            @test heat ≈ flow * 4180 * (wanted - inlet) rtol = 1e-4
            if column > 1
                @test outlet ≈ wanted atol = 0.05
            end
        end
        @test_throws ArgumentError ramp_external_part!(part; ramp..., end_s=0.0)
        @test_throws ArgumentError ramp_external_part!(part; ramp..., volume_m3=0.0)
        # 정상 상태의 식을 다시 주면 정한 온도는 지워진다.
        set_external_part!(part; law...)
        @test part.law.ramp === nothing
    end
end
