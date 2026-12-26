# 작업 408: 압력 보상 유량 제어 밸브 (2방향, 3방향) IL과 H.

@testset "408. 압력 보상 유량 제어 밸브 (IL, H): 잔차와 야코비안" begin
    # 2방향: A → 보상 밸브 → p_M → 오리피스 → B. 부품 안에서 푼 p_M에서 두 유량이 같다.
    valve = PressureCompensatedFlowControlValveIL(; smoothing_factor=0)
    position = 2e-3
    pressure_a = 3e6
    orifice_area = 1e-10 + 0.4 * (8e-5 - 1e-10)
    function expected_compensator(pressure_m, pressure_b)
        fraction = min(max((pressure_m - pressure_b - 6e5) / 1e5, 0.0), 1.0)
        area = 1.2e-4 - fraction * (1.2e-4 - 1e-10)
        return expected_il_orifice_flow(area, pressure_a, pressure_m)
    end
    for pressure_b in (1e6, 2.3e6, 2.45e6, 3.5e6)
        residual, _ = valve_residual(valve, [pressure_a, pressure_b]; inputs=[position])
        pressure_m = NuriNetwork.compensated_middle_pressure(valve, orifice_area, pressure_a, pressure_b)
        @test min(pressure_a, pressure_b) <= pressure_m <= max(pressure_a, pressure_b)
        orifice = expected_il_orifice_flow(orifice_area, pressure_m, pressure_b)
        @test residual[1] ≈ orifice rtol = 1e-10
        @test residual[2] ≈ -orifice rtol = 1e-10
        @test orifice ≈ expected_compensator(pressure_m, pressure_b) rtol = 1e-8
        check_valve_jacobian(PressureCompensatedFlowControlValveIL(), [pressure_a, pressure_b]; inputs=[position],
            rtol=1e-5)
    end
    # 보상 구간에서는 오리피스 차압이 설정값 0.6 MPa와 범위 0.1 MPa 안에 머문다.
    pressure_m = NuriNetwork.compensated_middle_pressure(valve, orifice_area, pressure_a, 1e6)
    @test 6e5 <= pressure_m - 1e6 <= 7e5
    # 3방향: 오리피스 A → B, 릴리프 A → R (p_c = p_A − p_B).
    three = PressureCompensatedThreeWayFlowControlValveIL(; smoothing_factor=0)
    pressure_b = 2.35e6
    pressure_r = 101325.0
    residual, _ = valve_residual(three, [pressure_a, pressure_b, pressure_r]; inputs=[position])
    relief_area = 1e-10 + min(max((pressure_a - pressure_b - 6e5) / 1e5, 0.0), 1.0) * (1.2e-4 - 1e-10)
    @test residual[2] ≈ -expected_il_orifice_flow(orifice_area, pressure_a, pressure_b) rtol = 1e-10
    @test residual[3] ≈ -expected_il_orifice_flow(relief_area, pressure_a, pressure_r) rtol = 1e-10
    check_valve_jacobian(PressureCompensatedThreeWayFlowControlValveIL(), [pressure_a, pressure_b, pressure_r];
        inputs=[position], rtol=1e-5)
    # 예전 기본값 (보상기 최대 면적 1.2e-4, 매끈하게 하기 0.01)의 점에서 본다. 새 기본값에서는 이 점이 닫혀 있다.
    check_valve_jacobian(PressureCompensatedFlowControlValveH(; compensator_maximum_area_m2=1.2e-4,
        smoothing_factor=0.01), [5e6, 4e6]; inputs=[position], rtol=1e-5)
    check_valve_jacobian(PressureCompensatedThreeWayFlowControlValveH(), [5e6, 4.37e6, 0.0]; inputs=[position],
        rtol=1e-5)
    @test_throws ArgumentError PressureCompensatedFlowControlValveIL(; pressure_range_Pa=0)
    @test_throws ArgumentError PressureCompensatedFlowControlValveIL(; maximum_area_m2=1e-12)
end

@testset "408. 압력 보상 유량 제어 밸브: 부하 압력이 바뀌어도 유량이 거의 일정하다" begin
    # 공급 압력이 크게 바뀌어도 오리피스 차압이 약 0.6 MPa로 유지되어 유량이 거의 같다.
    flows = Float64[]
    for supply in (3e6, 6e6)
        network = PhysicalNetwork()
        add_component!(network, "reservoir", ReservoirIL(), "n0")
        add_component!(network, "source", PressureSourceIL(; source_type=:constant, pressure_differential_Pa=supply), "n0", "n1")
        add_component!(network, "sensor", FlowRateSensorIL(), "n1", "n2")
        valve = PressureCompensatedFlowControlValveIL(; maximum_area_m2=1e-5, compensator_maximum_area_m2=1e-4)
        add_component!(network, "valve", valve, "n2", "n0")
        system = BlockSystem()
        add_block!(system, "position", SineWave(; amplitude=0.0, bias=2.5e-3, frequency_Hz=1.0, phase_rad=0.0))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("position", 1), ("net", 1))
        result = simulate(system, BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-12); t_end=0.01, n_steps=2)
        push!(flows, result.outputs["net"][1, end])
    end
    println("COMPENSATED_408 유량 (3 MPa, 6 MPa) = $flows")
    @test abs(flows[2] - flows[1]) / flows[1] < 0.01
end
