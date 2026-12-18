# 작업 409: Simscape R2026a에서 잰 값과 대조 (PC MATLAB, ode15s, 유체 Skydrol LD-4 60 °C).
# 값은 docs/reports/409-hydraulic-valve-extras.md에 정리했다.

const SKYDROL_60C = HydraulicFluid(; density_kg_m3=961.8732, kinematic_viscosity_m2_s=7.128305e-6)

@testset "409. Simscape 대조: 유압 오리피스 식 두 방식" begin
    drops = [-1e6, -1e4, -100, -1, 1, 100, 1e4, 1e6]
    pressure_ratio_flows = [-3.19194e-3, -3.19186e-4, -2.67555e-5, -3.17093e-7, 3.17091e-7, 2.67488e-5,
        3.19185e-4, 3.19194e-3]
    reynolds_flows = [-3.19194e-3, -3.19194e-4, -3.19194e-5, -3.18940e-6, 3.18940e-6, 3.19194e-5, 3.19194e-4,
        3.19194e-3]
    pressure_ratio = with_domain_parameters(FixedOrificeH(), (SKYDROL_60C, SKYDROL_60C))
    reynolds = with_domain_parameters(FixedOrificeH(; laminar_spec=:reynolds), (SKYDROL_60C, SKYDROL_60C))
    for (k, drop) in enumerate(drops)
        # p_B = 0 (게이지), p_A = Δp.
        residual, _ = valve_residual(pressure_ratio, [drop, 0.0])
        @test residual[1] ≈ pressure_ratio_flows[k] rtol = 2e-5
        residual, _ = valve_residual(reynolds, [drop, 0.0])
        @test residual[1] ≈ reynolds_flows[k] rtol = 2e-5
    end
end

@testset "409. Simscape 대조: 원격 제어 밸브, 유동력, 밸브 힘 표" begin
    # p_A = 10 bar, p_B = 0, 파일럿 p_X [bar]에 따른 q_AB [m³/s].
    pilots_bar = [0, 0.2, 0.3, 0.6, 1.2, 2]
    closed_flows = [3.191935e-8, 3.191935e-8, 3.191935e-8, 1.064000e-3, 3.191935e-3, 3.191935e-3]
    open_flows = [3.191935e-3, 3.191935e-3, 3.191935e-3, 2.127968e-3, 3.191935e-8, 3.191935e-8]
    for (valve_type, flows) in ((:normally_closed, closed_flows), (:normally_open, open_flows))
        valve = with_domain_parameters(HydraulicRemoteControlValveH(; valve_type),
            (SKYDROL_60C, SKYDROL_60C, SKYDROL_60C))
        for (k, pilot_bar) in enumerate(pilots_bar)
            residual, _ = valve_residual(valve, [10e5, 0.0, pilot_bar * 1e5])
            @test residual[1] ≈ flows[k] rtol = 1e-5
        end
    end

    # 유동력 [N]: q = 1e-3 m³/s, 위치 S [m].
    positions = [-1e-3, 0, 1e-4, 1e-3, 3e-3, 6e-3]
    slot_forces = [-8980.615, -8980.615, -346.9368, -34.52953, -11.51035, -5.755201]
    hole_forces = [-4490.308, -4490.308, -606.5331, -30.33746, -6.989731, -4.385488]
    for (geometry, forces) in ((:rectangular_slot, slot_forces), (:round_holes, hole_forces))
        force = with_domain_parameters(SpoolOrificeHydraulicForceH(; geometry), (SKYDROL_60C, SKYDROL_60C))
        for (k, position) in enumerate(positions)
            @test single_output(force, [1e6, 1e6, 1e-3], [position]) ≈ forces[k] rtol = 1e-6
            @test single_output(force, [1e6, 1e6, -1e-3], [position]) ≈ forces[k] rtol = 1e-6
        end
    end

    # 밸브 힘 표 (쌍선형 보간, 표 밖은 선형 외삽).
    table = ValveHydraulicForceH()
    for (drop, position, expected) in ((3e6, 0.0015, 130.9929), (-6e6, 0.0035, 240.7685), (1.2e7, 0.005, 911.3826),
            (0.0, 0.0, 0.0))
        @test single_output(table, [drop, 0.0], [position]) ≈ expected rtol = 1e-6 atol = 1e-12
    end
end
