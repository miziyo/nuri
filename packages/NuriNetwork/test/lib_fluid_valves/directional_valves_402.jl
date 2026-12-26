# 작업 402: 방향 제어 밸브 (IL 6개, Hydraulics 14개)의 경로 열림, 경로 유량, 질량 보존, 야코비안, 매개변수 검사.

# 시험용 경로 면적 (IL, 매끈하게 하기 끔): S = S_leak + clamp(h/h_max, 0, 1) (S_max − S_leak).
expected_il_path_area(opening, travel, largest, leakage) = leakage + min(max(opening / travel, 0.0), 1.0) * (largest - leakage)

@testset "402. 방향 밸브 (IL)" begin
    pressures = [5e6, 2e6, 1.5e6, 101325.0]
    travel = 4e-3
    largest = 1e-5
    leakage = 1e-10
    valve = FourWayThreePositionValveIL(; offset_PA_m=-5e-4, offset_PB_m=-5e-4, offset_AT_m=1e-3, offset_BT_m=0,
        maximum_opening_m=travel, maximum_area_m2=largest, leakage_area_m2=leakage, smoothing_factor=0)
    position = 2e-3
    residual, _ = valve_residual(valve, pressures; inputs=[position])
    area_pa = expected_il_path_area(-5e-4 + position, travel, largest, leakage)
    area_pb = expected_il_path_area(-5e-4 - position, travel, largest, leakage)
    area_at = expected_il_path_area(1e-3 - position, travel, largest, leakage)
    area_bt = expected_il_path_area(position, travel, largest, leakage)
    flow_pa = expected_il_orifice_flow(area_pa, pressures[1], pressures[2])
    flow_pb = expected_il_orifice_flow(area_pb, pressures[1], pressures[3])
    flow_at = expected_il_orifice_flow(area_at, pressures[2], pressures[4])
    flow_bt = expected_il_orifice_flow(area_bt, pressures[3], pressures[4])
    @test residual[1] ≈ flow_pa + flow_pb rtol = 1e-12
    @test residual[2] ≈ -flow_pa + flow_at rtol = 1e-12
    @test residual[3] ≈ -flow_pb + flow_bt rtol = 1e-12
    @test residual[4] ≈ -flow_at - flow_bt rtol = 1e-12
    @test abs(sum(residual)) <= 1e-14 * maximum(abs, residual)
    check_valve_jacobian(valve, pressures; inputs=[position])

    # 2위치: u = 0에서 P→B, A→T가 완전히 열리고 P→A, B→T는 누설 면적이다.
    two_position = FourWayTwoPositionValveIL(; maximum_opening_m=travel, maximum_area_m2=largest, smoothing_factor=0)
    residual, _ = valve_residual(two_position, pressures; inputs=[0.0])
    flow_pb = expected_il_orifice_flow(largest, pressures[1], pressures[3])
    flow_pa = expected_il_orifice_flow(leakage, pressures[1], pressures[2])
    @test residual[1] ≈ flow_pa + flow_pb rtol = 1e-12

    two_way = TwoWayDirectionalValveIL(; spool_offset_m=1e-3, maximum_opening_m=travel, maximum_area_m2=largest,
        smoothing_factor=0)
    residual, _ = valve_residual(two_way, pressures[1:2]; inputs=[1e-3])
    @test residual[1] ≈ expected_il_orifice_flow(expected_il_path_area(2e-3, travel, largest, leakage), pressures[1],
        pressures[2]) rtol = 1e-12

    three_way = ThreeWayDirectionalValveIL(; maximum_opening_m=travel, maximum_area_m2=largest, smoothing_factor=0)
    residual, _ = valve_residual(three_way, pressures[[1, 2, 4]]; inputs=[-1e-3])
    flow_pa = expected_il_orifice_flow(leakage, pressures[1], pressures[2])
    flow_at = expected_il_orifice_flow(expected_il_path_area(1e-3, travel, largest, leakage), pressures[2], pressures[4])
    @test residual[2] ≈ -flow_pa + flow_at rtol = 1e-12
    check_valve_jacobian(three_way, pressures[[1, 2, 4]]; inputs=[-1e-3])

    general = MWayNPositionValveIL(; paths=[(1, 3, 0.0, 1.0), (2, 3, 1e-3, -1.0)], port_count=3, smoothing_factor=0,
        maximum_opening_m=travel, maximum_area_m2=largest)
    residual, _ = valve_residual(general, pressures[1:3]; inputs=[1e-3])
    flow_13 = expected_il_orifice_flow(expected_il_path_area(1e-3, travel, largest, leakage), pressures[1], pressures[3])
    flow_23 = expected_il_orifice_flow(leakage, pressures[2], pressures[3])
    @test residual[3] ≈ -flow_13 - flow_23 rtol = 1e-12

    solenoid = SolenoidValveIL(; opening_switching_time_s=0.05, closing_switching_time_s=0.2, maximum_area_m2=largest)
    @test initial_states(solenoid) == [0.0]
    residual, _ = valve_residual(solenoid, pressures[1:2]; states=[0.25], inputs=[1.0])
    @test residual[1] ≈ expected_il_orifice_flow(leakage + 0.25 * (largest - leakage), pressures[1], pressures[2]) rtol = 1e-12
    view = valve_local_view(solenoid)
    dx = zeros(1)
    state_derivatives!(dx, solenoid, view, NetworkPoint(pressures[1:2], [0.25], [1.0], 0.0), 0)
    # 문서의 면적 식 λ(s) = 1 + (e^(−2s) − 8 e^(−s))/7, s = t/τ_o의 기울기와 같다. λ = 0.25인 s에서 비교한다.
    opening_constant = -0.05 / log(4 - sqrt(15.3))
    decay = 4 - sqrt(16 - 7 * (1 - 0.25))
    @test 1 + (decay^2 - 8 * decay) / 7 ≈ 0.25
    opening_rate = (-2 * decay^2 + 8 * decay) / 7 / opening_constant
    @test dx[1] ≈ opening_rate
    state_derivatives!(dx, solenoid, view, NetworkPoint(pressures[1:2], [0.25], [0.0], 0.0), 0)
    @test dx[1] ≈ -0.25 * log(10) / 0.2
    normally_open = SolenoidValveIL(; normally_open=true, opening_switching_time_s=0.05)
    state_derivatives!(dx, normally_open, view, NetworkPoint(pressures[1:2], [0.25], [0.0], 0.0), 0)
    @test dx[1] ≈ opening_rate
    # 다 열린 자리에서는 멈춘다.
    state_derivatives!(dx, solenoid, view, NetworkPoint(pressures[1:2], [1.0], [1.0], 0.0), 0)
    @test abs(dx[1]) <= 1e-12

    @test_throws ArgumentError MWayNPositionValveIL(; paths=[(1, 1, 0.0, 1.0)], port_count=2)
    @test_throws ArgumentError MWayNPositionValveIL(; paths=[(1, 3, 0.0, 1.0)], port_count=2)
    @test_throws ArgumentError MWayNPositionValveIL(; paths=[(1, 2, 0.0, 2.0)], port_count=2)
    @test_throws ArgumentError FourWayThreePositionValveIL(; parameterization=:other)
    @test_throws ArgumentError FourWayThreePositionValveIL(; maximum_area_m2=1e-3, port_area_m2=1e-4)
    @test_throws ArgumentError SolenoidValveIL(; initial_opening=2)
    @test_throws ArgumentError SolenoidValveIL(; closing_switching_time_s=0)
end

@testset "402. 방향 밸브 (H)" begin
    pressures = [1e7, 4e6, 3e6, 0.0]
    stroke = 5e-4
    largest = 5e-5
    leakage = 1e-12
    expected_area(opening) = leakage + largest * min(max(opening, 0.0), stroke) / stroke
    valve = FourWayDirectionalValveH(; initial_opening_PA_m=1e-4, initial_opening_BT_m=-1e-4)
    position = 2e-4
    residual, _ = valve_residual(valve, pressures; inputs=[position])
    flow_pa = expected_h_orifice_flow(expected_area(3e-4), pressures[1] - pressures[2]; low_Pa=pressures[2])
    flow_pb = expected_h_orifice_flow(expected_area(-2e-4), pressures[1] - pressures[3]; low_Pa=pressures[3])
    flow_at = expected_h_orifice_flow(expected_area(-2e-4), pressures[2] - pressures[4]; low_Pa=pressures[4])
    flow_bt = expected_h_orifice_flow(expected_area(1e-4), pressures[3] - pressures[4]; low_Pa=pressures[4])
    @test residual[1] ≈ flow_pa + flow_pb rtol = 1e-12
    @test residual[3] ≈ -flow_pb + flow_bt rtol = 1e-12
    @test abs(sum(residual)) <= 1e-14 * maximum(abs, residual)
    check_valve_jacobian(valve, pressures; inputs=[position])

    # 4방향 D (PC Simscape 비교, 작업 175): P→A 둘 (−h/2, ±), P→B (−h/2, +), B→T (−h/2, −).
    variant = FourWayDirectionalValveVariantH(; variant=:D)
    u = 0.75 * stroke
    residual, _ = valve_residual(variant, pressures; inputs=[u])
    @test residual[1] ≈ expected_h_orifice_flow(expected_area(0.25 * stroke), pressures[1] - pressures[2];
        low_Pa=pressures[2]) + expected_h_orifice_flow(leakage, pressures[1] - pressures[2]; low_Pa=pressures[2]) +
        expected_h_orifice_flow(expected_area(0.25 * stroke), pressures[1] - pressures[3]; low_Pa=pressures[3]) rtol = 1e-12
    @test residual[4] ≈ -expected_h_orifice_flow(leakage, pressures[3] - pressures[4]; low_Pa=pressures[4]) rtol = 1e-12
    # 직렬 우회 유로가 있는 형: 유량 보존과 야코비안 (T1 압력은 부품 안에서 푼다).
    for name in (:A, :B, :C, :F, :G, :H, :K)
        valve = FourWayDirectionalValveVariantH(; variant=name)
        @test length(valve.series_paths) == 1
        residual, _ = valve_residual(valve, pressures; inputs=[0.1 * stroke])
        @test abs(sum(residual)) <= 1e-12 * maximum(abs, residual)
        check_valve_jacobian(valve, pressures; inputs=[0.1 * stroke])
    end
    # 직렬 오리피스 둘의 난류 유량은 1/S² = 1/S₁² + 1/S₂²의 한 오리피스와 같다. 층류 전이 몫
    # (오리피스마다 평균 압력이 다름)이 (Δp_cr/Δp)²/4 ≈ 1e-6 크기로 남아 rtol 1e-5로 본다.
    series = FourWayDirectionalValveVariantH(; variant=:A)
    residual, _ = valve_residual(series, [1e7, 1e7, 1e7, 0.0]; inputs=[0.0])
    half_area = expected_area(stroke / 2)
    bypass = expected_h_orifice_flow(half_area / sqrt(2), 1e7; low_Pa=0.0)
    @test residual[4] ≈ -bypass - 2 * expected_h_orifice_flow(leakage, 1e7; low_Pa=0.0) rtol = 1e-5

    # 이상 4방향: q = s C_d S √(|p_s − s p_L|/ρ), S = S_leak + S_max clamp(|x|/h_max, 0, 1).
    ideal = FourWayIdealValveH()
    density = NuriNetwork.DEFAULT_HYDRAULIC_FLUID.density_kg_m3
    for position in (stroke, -0.5 * stroke)
        side = sign(position)
        area = leakage + largest * min(abs(position) / stroke, 1.0)
        difference = pressures[1] - pressures[4] - side * (pressures[2] - pressures[3])
        flow = side * 0.7 * area * sqrt(abs(difference) / density) * sign(difference)
        residual, _ = valve_residual(ideal, pressures; inputs=[position])
        @test residual[2] ≈ -flow rtol = 1e-12
        @test residual[3] ≈ flow rtol = 1e-12
        @test abs(sum(residual)) <= 1e-12 * maximum(abs, residual)
        check_valve_jacobian(ideal, pressures; inputs=[position])
    end

    two_way = TwoWayDirectionalValveH(; opening_orientation=:negative)
    residual, _ = valve_residual(two_way, pressures[1:2]; inputs=[-1e-4])
    expected = expected_h_orifice_flow(expected_area(1e-4), pressures[1] - pressures[2]; low_Pa=pressures[2])
    @test residual[1] ≈ expected rtol = 1e-12
    three_way = ThreeWayDirectionalValveH()
    residual, _ = valve_residual(three_way, pressures[[1, 2, 4]]; inputs=[1e-4])
    expected = expected_h_orifice_flow(expected_area(1e-4), pressures[1] - pressures[2]; low_Pa=pressures[2])
    @test residual[1] ≈ expected rtol = 1e-12

    # 6방향 우회 유로: 직렬 오리피스 둘 (x₀ − u, x₀ + u).
    six_way = SixWayDirectionalValveAH(; initial_opening_bypass_m=3e-4)
    six_pressures = [1e7, 4e6, 3e6, 0.0, 2e6, 1e6]
    residual, _ = valve_residual(six_way, six_pressures; inputs=[0.0])
    @test residual[5] ≈ expected_h_orifice_flow(expected_area(3e-4) / sqrt(2), 1e6; low_Pa=1e6) rtol = 1e-5
    @test abs(sum(residual)) <= 1e-14 * maximum(abs, residual)
    check_valve_jacobian(six_way, six_pressures; inputs=[-1e-4])

    @test_throws ArgumentError FourWayDirectionalValveVariantH(; variant=:Z)
    @test_throws ArgumentError TwoWayDirectionalValveH(; parameterization=:linear)
    @test_throws ArgumentError SpoolValveH(ValvePath[], 2)
end
