# 작업 409: 원격 제어 밸브 (H), Valve Hydraulic Force (H), Spool Orifice Hydraulic Force (H).

@testset "409. 원격 제어 밸브 (H): 파일럿 압력 비례 면적" begin
    pressure_a = 10e5
    pressure_b = 0.0
    for (valve_type, pilot_Pa, expected_area) in (
            (:normally_closed, 0.0, 1e-9),
            (:normally_closed, 0.6e5, 1e-9 + (0.6e5 - 0.3e5) / 0.9e5 * (1e-4 - 1e-9)),
            (:normally_closed, 2e5, 1e-4),
            (:normally_open, 0.2e5, 1e-4),
            (:normally_open, 0.6e5, 1e-4 - (0.6e5 - 0.3e5) / 0.9e5 * (1e-4 - 1e-9)),
            (:normally_open, 1.2e5, 1e-9))
        valve = HydraulicRemoteControlValveH(; valve_type)
        residual, _ = valve_residual(valve, [pressure_a, pressure_b, pilot_Pa])
        flow = NuriNetwork.liquid_valve_flow_at(valve.flow, expected_area, pressure_a, pressure_b)[1]
        @test residual[1] ≈ flow rtol = 1e-10
        @test residual[2] ≈ -flow rtol = 1e-10
        @test residual[3] == 0
    end
    check_valve_jacobian(HydraulicRemoteControlValveH(; smoothing_factor=0.01), [10e5, 0.0, 0.7e5]; rtol=1e-5)
    @test_throws ArgumentError HydraulicRemoteControlValveH(; maximum_pressure_Pa=0.2e5)
    @test_throws ArgumentError HydraulicRemoteControlValveH(; valve_type=:latching)
end

# 출력이 하나인 부품의 국소 출력 (포트, 내부 미지수, 입력 순서의 z).
function single_output(component, values, inputs)
    port_count = length(port_domains(component))
    internal_count = component_internals(component)
    view = LocalView(collect(1:port_count), port_count + 1:port_count + internal_count, 1:0, 1:length(inputs), 1:1,
        1:0)
    y = zeros(1)
    NuriNetwork.component_outputs!(y, component, view, NetworkPoint(Float64.(values), Float64[], Float64.(inputs), 0.0),
        0)
    return y[1]
end

@testset "409. Valve Hydraulic Force (H): 2차원 표" begin
    force = ValveHydraulicForceH()
    # 격자점: Δp = 5e6, h = 0.002 → 195.1418 N.
    @test single_output(force, [5e6, 0.0], [0.002]) ≈ 195.1418 rtol = 1e-12
    # 쌍선형 보간: Δp = 3e6, h = 0.0015.
    value = single_output(force, [3e6, 0.0], [0.0015])
    row_low = 120.7506 + 0.5 * (97.5709 - 120.7506)
    row_high = 241.5013 + 0.5 * (195.1418 - 241.5013)
    @test value ≈ row_low + 0.2 * (row_high - row_low) rtol = 1e-12
    # 선형 외삽: Δp = 1.2e7 (끝 구간 연장), h = 0.
    @test single_output(force, [1.2e7, 0.0], [0.0]) ≈ 785.3982 + 0.8 * (785.3982 - 589.0486) rtol = 1e-12
    residual, _ = valve_residual(force, [5e6, 0.0]; inputs=[0.001])
    @test all(residual .== 0)
    @test_throws ArgumentError ValveHydraulicForceH(; force_table_N=zeros(2, 2))
    @test_throws ArgumentError ValveHydraulicForceH(; opening_table_m=[0, 0, 1, 2, 3])
end

@testset "409. Spool Orifice Hydraulic Force (H): 유동력" begin
    force = SpoolOrificeHydraulicForceH()
    density = NuriNetwork.DEFAULT_HYDRAULIC_FLUID.density_kg_m3
    for (opening, flow) in ((1e-3, 1e-3), (-1e-3, 1e-3), (3e-3, -1e-3))
        value = single_output(force, [1e6, 1e6, flow], [opening])
        area = opening > 0 ? 0.01 * sqrt(opening^2 + 1e-10) : 0.01 * 1e-5
        angle = 0.3663 + 0.8373 * (1 - exp(-max(opening, 0.0) / (1.848 * 1e-5)))
        @test value ≈ -density * flow^2 / area * cos(angle) rtol = 1e-12
    end
    holes = SpoolOrificeHydraulicForceH(; geometry=:round_holes)
    @test NuriNetwork.spool_hydraulic_force_area(holes, -1.0) ≈ 4 * 0.005 * 1e-5
    @test NuriNetwork.spool_hydraulic_force_area(holes, 0.0025) ≈ 4 * 0.005 * 1e-5 + 4 * 0.005^2 / 8 * π
    @test NuriNetwork.spool_hydraulic_force_area(holes, 1.0) ≈ 4 * 0.005 * 1e-5 + 4 * π * 0.005^2 / 4
    # 직렬 센서: p_A = p_B.
    residual, _ = valve_residual(force, [2e6, 1.5e6]; internals=[1e-3], inputs=[1e-3])
    @test residual[3] ≈ 2e6 - 1.5e6
end
