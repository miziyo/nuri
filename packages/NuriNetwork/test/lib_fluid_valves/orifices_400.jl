# 작업 400: 등온 액체 (IL) 오리피스 4개와 유압 (H) 오리피스 9개의 면적 식, 유량 식, 야코비안, 매개변수 검사.

include(joinpath(@__DIR__, "valve_test_helpers.jl"))

# 시험용 IL 유량 식 (블록 코드와 따로 쓴다): ṁ = C_d S √(2ρ̄/(λ(1−r²))) Δp/(Δp² + Δp_c²)^(1/4).
function expected_il_orifice_flow(area_m2, pressure_a_Pa, pressure_b_Pa; discharge=0.64, reynolds=150,
        port_area_m2=Inf, recovery=false)
    fluid = NuriNetwork.DEFAULT_ISOTHERMAL_LIQUID
    density = (NuriNetwork.liquid_density(fluid, pressure_a_Pa) + NuriNetwork.liquid_density(fluid, pressure_b_Pa)) / 2
    hydraulic_diameter_m = sqrt(4 * area_m2 / π)
    critical_Pa = density / 2 * (reynolds * fluid.kinematic_viscosity_m2_s / (discharge * hydraulic_diameter_m))^2
    ratio = isinf(port_area_m2) ? 0.0 : area_m2 / port_area_m2
    loss = 1.0
    if recovery
        root = sqrt(1 - ratio^2 * (1 - discharge^2))
        loss = (root - discharge * ratio) / (root + discharge * ratio)
    end
    drop_Pa = pressure_a_Pa - pressure_b_Pa
    return discharge * area_m2 * sqrt(2 * density / (loss * (1 - ratio^2))) * drop_Pa / (drop_Pa^2 + critical_Pa^2)^(1 / 4)
end

# 시험용 H 유량 식: q = C_d S √(2/ρ) Δp/(Δp² + p_cr²)^(1/4).
# 압력비 방식 (기본): p_cr = (p_A + p_B + 2 p_atm)/2 (1 − B_lam), p_B = low_Pa (게이지).
# 레이놀즈 방식: p_cr = ρ/2 (Re_cr ν/(C_d D_H))².
function expected_h_orifice_flow(area_m2, drop_Pa; discharge=0.7, reynolds=12, low_Pa=0.0,
        laminar=:pressure_ratio, ratio=0.999)
    fluid = NuriNetwork.DEFAULT_HYDRAULIC_FLUID
    if laminar === :pressure_ratio
        critical_Pa = (low_Pa + drop_Pa / 2 + NuriNetwork.HYDRAULIC_ATMOSPHERIC_PRESSURE_PA) * (1 - ratio)
    else
        hydraulic_diameter_m = sqrt(4 * area_m2 / π)
        critical_Pa = fluid.density_kg_m3 / 2 * (reynolds * fluid.kinematic_viscosity_m2_s /
            (discharge * hydraulic_diameter_m))^2
    end
    return discharge * area_m2 * sqrt(2 / fluid.density_kg_m3) * drop_Pa / (drop_Pa^2 + critical_Pa^2)^(1 / 4)
end

const IL_HIGH_PA = 3e6
const IL_LOW_PA = 101325.0

@testset "400. 오리피스: 면적 기하 식" begin
    diameter = 4e-3
    @test NuriNetwork.round_hole_area(diameter, 0.0) == 0.0
    @test NuriNetwork.round_hole_area(diameter, diameter / 2) ≈ π * diameter^2 / 8 rtol = 1e-14
    @test NuriNetwork.round_hole_area(diameter, 2 * diameter) ≈ π * diameter^2 / 4 rtol = 1e-14
    # 두 원이 같은 중심이면 작은 원, 맞닿으면 0, 반지름 r 두 원이 c = r이면 (2π/3 − √3/2) r².
    @test NuriNetwork.circle_overlap_area(1.0, 0.5, 0.0) ≈ π * 0.25 rtol = 1e-14
    @test NuriNetwork.circle_overlap_area(1.0, 1.0, 2.0) == 0.0
    @test NuriNetwork.circle_overlap_area(1.0, 1.0, 1.0) ≈ 2π / 3 - sqrt(3) / 2 rtol = 1e-13
    @test NuriNetwork.smoothed_opening_fraction(-0.3, 0.0) == 0.0
    @test NuriNetwork.smoothed_opening_fraction(1.4, 0.0) == 1.0
    @test NuriNetwork.smoothed_opening_fraction(0.5, 0.01) ≈ 0.5 rtol = 1e-14
    # Simscape smoothLimit (w = f/2): 닫힘에서 정확히 0, 양 끝 2차식, 이음점에서 값과 기울기가 이어진다.
    @test NuriNetwork.smoothed_opening_fraction(0.0, 0.1) == 0.0
    @test NuriNetwork.smoothed_opening_fraction(-1e-3, 0.1) == 0.0
    @test NuriNetwork.smoothed_opening_fraction(0.002, 0.01) ≈ 0.002^2 / (2 * 0.005 * 0.995) rtol = 1e-14
    @test NuriNetwork.smoothed_opening_fraction(0.999, 0.01) ≈ 1 - 0.001^2 / (2 * 0.005 * 0.995) rtol = 1e-14
    for joint in (0.05, 0.95)
        below = NuriNetwork.smoothed_opening_fraction(joint - 1e-9, 0.1)
        above = NuriNetwork.smoothed_opening_fraction(joint + 1e-9, 0.1)
        @test abs(above - below) < 1e-8
        slope_below = NuriNetwork.smoothed_opening_slope(joint - 1e-12, 0.1)
        @test NuriNetwork.smoothed_opening_slope(joint + 1e-12, 0.1) ≈ slope_below rtol = 1e-9
    end
    value, slope = NuriNetwork.table_value([0.0, 1.0, 2.0], [0.0, 2.0, 3.0], 3.0, :linear)
    @test value ≈ 4.0
    @test slope ≈ 1.0
    value, slope = NuriNetwork.table_value([0.0, 1.0, 2.0], [0.0, 2.0, 3.0], 3.0, :nearest)
    @test value == 3.0
    @test slope == 0.0
    value, slope = NuriNetwork.table_value_2d([0.0, 1.0], [0.0, 2.0], [0.0 2.0; 1.0 5.0], 0.5, 1.0, :linear)
    @test value ≈ 2.0
    @test slope ≈ 1.5
end

@testset "400. Orifice (IL)" begin
    constant = OrificeIL(; orifice_type=:constant, area_m2=2e-6)
    residual, _ = valve_residual(constant, [IL_HIGH_PA, IL_LOW_PA])
    @test residual[1] ≈ expected_il_orifice_flow(2e-6, IL_HIGH_PA, IL_LOW_PA) rtol = 1e-12
    @test residual[2] ≈ -residual[1] rtol = 1e-14
    check_valve_jacobian(constant, [IL_HIGH_PA, IL_LOW_PA])
    check_valve_jacobian(constant, [IL_LOW_PA + 2.0, IL_LOW_PA]; relative_step=1e-9)

    linear = OrificeIL(; maximum_area_m2=1e-5, leakage_area_m2=1e-10, travel_m=4e-3, closed_position_m=1e-3,
        smoothing_factor=0)
    area = 1e-10 + 0.25 * (1e-5 - 1e-10)
    residual, _ = valve_residual(linear, [IL_HIGH_PA, IL_LOW_PA]; inputs=[2e-3])
    @test residual[1] ≈ expected_il_orifice_flow(area, IL_HIGH_PA, IL_LOW_PA) rtol = 1e-12
    residual, _ = valve_residual(linear, [IL_HIGH_PA, IL_LOW_PA]; inputs=[-1.0])
    @test residual[1] ≈ expected_il_orifice_flow(1e-10, IL_HIGH_PA, IL_LOW_PA) rtol = 1e-12
    negative = OrificeIL(; maximum_area_m2=1e-5, travel_m=4e-3, opening_orientation=:negative, smoothing_factor=0)
    residual, _ = valve_residual(negative, [IL_HIGH_PA, IL_LOW_PA]; inputs=[-4e-3])
    @test residual[1] ≈ expected_il_orifice_flow(1e-5, IL_HIGH_PA, IL_LOW_PA) rtol = 1e-12
    check_valve_jacobian(linear, [IL_HIGH_PA, IL_LOW_PA]; inputs=[2e-3])

    recovery = OrificeIL(; orifice_type=:constant, area_m2=2e-6, port_area_m2=1e-5, pressure_recovery=true)
    residual, _ = valve_residual(recovery, [IL_HIGH_PA, IL_LOW_PA])
    @test residual[1] ≈ expected_il_orifice_flow(2e-6, IL_HIGH_PA, IL_LOW_PA; port_area_m2=1e-5, recovery=true) rtol = 1e-12

    table = OrificeIL(; parameterization=:area_table, opening_table_m=[0, 1e-3, 3e-3], area_table_m2=[1e-9, 2e-6, 4e-6])
    residual, _ = valve_residual(table, [IL_HIGH_PA, IL_LOW_PA]; inputs=[2e-3])
    @test residual[1] ≈ expected_il_orifice_flow(3e-6, IL_HIGH_PA, IL_LOW_PA) rtol = 1e-12

    flows = [0.0 0.0 0.0; -2e-4 0.0 2e-4]
    flow_table = OrificeIL(; parameterization=:flow_table, opening_table_m=[0, 1e-3], pressure_drop_table_Pa=[-1e6, 0, 1e6],
        flow_table_m3_s=flows)
    drop = 5e5
    residual, _ = valve_residual(flow_table, [IL_LOW_PA + drop, IL_LOW_PA]; inputs=[5e-4])
    fluid = NuriNetwork.DEFAULT_ISOTHERMAL_LIQUID
    density = (NuriNetwork.liquid_density(fluid, IL_LOW_PA + drop) + NuriNetwork.liquid_density(fluid, IL_LOW_PA)) / 2
    @test residual[1] ≈ density * 0.5 * 1e-4 rtol = 1e-12
    check_valve_jacobian(flow_table, [IL_LOW_PA + drop, IL_LOW_PA]; inputs=[5e-4])

    @test_throws ArgumentError OrificeIL(; discharge_coefficient=0)
    @test_throws ArgumentError OrificeIL(; leakage_area_m2=1e-4, maximum_area_m2=1e-5)
    @test_throws ArgumentError OrificeIL(; smoothing_factor=2)
    @test_throws ArgumentError OrificeIL(; opening_orientation=:up)
    @test_throws ArgumentError OrificeIL(; orifice_type=:constant, area_m2=1e-3, port_area_m2=1e-4)
    # 열림 면적이 포트 면적 이상이면 √(1 − r²)가 정의되지 않아 만들 때 거부한다.
    @test_throws ArgumentError OrificeIL(; parameterization=:area_table, area_table_m2=[1e-10, 2e-4], port_area_m2=1e-4)
    @test_throws ArgumentError OrificeIL(; parameterization=:area_table, extrapolation=:linear, port_area_m2=1e-2)
    @test_throws ArgumentError SpoolOrificeIL(; hole_diameter_m=1e-2, hole_count=4, port_area_m2=1e-4)
    @test_throws ArgumentError SpoolOrificeIL(; geometry=:rectangular_slot, port_area_m2=5e-5)
    @test_throws ArgumentError VariableOverlappingOrificeIL(; port_area_m2=1e-5)
    @test SpoolOrificeIL(; port_area_m2=1e-3) isa SpoolOrificeIL
    @test_throws ArgumentError OrificeIL(; parameterization=:area_table, opening_table_m=[0, 0], area_table_m2=[1e-9, 1e-6])
    @test_throws ArgumentError OrificeIL(; parameterization=:flow_table, flow_table_m3_s=zeros(3, 3))
end

@testset "400. Spool Orifice (IL), Variable Overlapping Orifice (IL), Annular Leakage (IL)" begin
    holes = SpoolOrificeIL(; hole_diameter_m=4e-3, hole_count=3, smoothing_factor=0, leakage_area_m2=1e-10)
    residual, _ = valve_residual(holes, [IL_HIGH_PA, IL_LOW_PA]; inputs=[2e-3])
    area = 3 * π * 4e-3^2 / 8 + 1e-10
    @test residual[1] ≈ expected_il_orifice_flow(area, IL_HIGH_PA, IL_LOW_PA) rtol = 1e-12
    check_valve_jacobian(holes, [IL_HIGH_PA, IL_LOW_PA]; inputs=[1e-3])

    slot = SpoolOrificeIL(; geometry=:rectangular_slot, slot_width_m=1e-2, maximum_opening_m=2e-3, smoothing_factor=0)
    residual, _ = valve_residual(slot, [IL_HIGH_PA, IL_LOW_PA]; inputs=[5e-4])
    @test residual[1] ≈ expected_il_orifice_flow(1e-10 + 1e-2 * 5e-4, IL_HIGH_PA, IL_LOW_PA) rtol = 1e-12

    overlap = VariableOverlappingOrificeIL(; sleeve_hole_diameter_m=4e-3, spool_hole_diameter_m=4e-3, hole_count=2,
        smoothing_factor=0)
    # 겹침 h = r에서 중심 거리 c = r: 겹친 면적 (2π/3 − √3/2) r².
    residual, _ = valve_residual(overlap, [IL_HIGH_PA, IL_LOW_PA]; inputs=[2e-3])
    area = 2 * (2π / 3 - sqrt(3) / 2) * 2e-3^2 + 1e-10
    @test residual[1] ≈ expected_il_orifice_flow(area, IL_HIGH_PA, IL_LOW_PA) rtol = 1e-12
    check_valve_jacobian(overlap, [IL_HIGH_PA, IL_LOW_PA]; inputs=[1e-3])

    annular = AnnularLeakageIL(; inner_diameter_m=9.9e-3, outer_diameter_m=1e-2, length_m=2e-2, eccentricity_ratio=0.5)
    residual, _ = valve_residual(annular, [IL_HIGH_PA, IL_LOW_PA])
    outer = 1e-2
    inner = 9.9e-3
    geometry = π * (outer^4 - inner^4 - (outer^2 - inner^2)^2 / log(outer / inner)) / 128
    nu = NuriNetwork.DEFAULT_ISOTHERMAL_LIQUID.kinematic_viscosity_m2_s
    @test residual[1] ≈ geometry * 1.375 * (IL_HIGH_PA - IL_LOW_PA) / (nu * 2e-2) rtol = 1e-12
    # 좁은 틈 근사 π D_m h³/(12 μ L)와 0.1 % 안에서 맞는다 (h ≪ D).
    gap = (outer - inner) / 2
    narrow = π * (outer + inner) / 2 * gap^3 / (12 * nu * 2e-2) * 1.375 * (IL_HIGH_PA - IL_LOW_PA)
    @test residual[1] ≈ narrow rtol = 1e-3
    check_valve_jacobian(annular, [IL_HIGH_PA, IL_LOW_PA])

    @test_throws ArgumentError SpoolOrificeIL(; hole_count=0)
    @test_throws ArgumentError SpoolOrificeIL(; geometry=:triangle)
    @test_throws ArgumentError VariableOverlappingOrificeIL(; spool_hole_diameter_m=-1)
    @test_throws ArgumentError AnnularLeakageIL(; outer_diameter_m=9e-3)
    @test_throws ArgumentError AnnularLeakageIL(; eccentricity_ratio=1.5)
end

@testset "400. 유압 오리피스 (H)" begin
    fluid = NuriNetwork.DEFAULT_HYDRAULIC_FLUID
    drop = 4e6
    fixed = FixedOrificeH(; area_m2=3e-6)
    residual, _ = valve_residual(fixed, [drop, 0.0])
    @test residual[1] ≈ expected_h_orifice_flow(3e-6, drop) rtol = 1e-12
    check_valve_jacobian(fixed, [drop, 1e5])
    check_valve_jacobian(fixed, [3.0, 0.0]; relative_step=1e-4)
    # 층류 전이를 임계 레이놀즈 수로 정하는 방식.
    reynolds_fixed = FixedOrificeH(; area_m2=3e-6, laminar_spec=:reynolds)
    residual, _ = valve_residual(reynolds_fixed, [drop, 0.0])
    @test residual[1] ≈ expected_h_orifice_flow(3e-6, drop; laminar=:reynolds) rtol = 1e-12
    residual, _ = valve_residual(reynolds_fixed, [30.0, 0.0])
    @test residual[1] ≈ expected_h_orifice_flow(3e-6, 30.0; laminar=:reynolds) rtol = 1e-12
    check_valve_jacobian(reynolds_fixed, [3.0, 0.0]; relative_step=1e-4)
    residual, _ = valve_residual(fixed, [2e5 + 40.0, 2e5])
    @test residual[1] ≈ expected_h_orifice_flow(3e-6, 40.0; low_Pa=2e5) rtol = 1e-12
    @test_throws ArgumentError FixedOrificeH(; laminar_pressure_ratio=1.0)
    @test_throws ArgumentError FixedOrificeH(; laminar_spec=:other)

    variable = VariableOrificeH(; maximum_area_m2=5e-5, maximum_opening_m=5e-4, initial_opening_m=1e-4)
    residual, _ = valve_residual(variable, [drop, 0.0]; inputs=[1e-4])
    @test residual[1] ≈ expected_h_orifice_flow(1e-12 + 5e-5 * 0.4, drop) rtol = 1e-12
    residual, _ = valve_residual(variable, [drop, 0.0]; inputs=[1e-2])
    @test residual[1] ≈ expected_h_orifice_flow(1e-12 + 5e-5, drop) rtol = 1e-12
    residual, _ = valve_residual(variable, [drop, 0.0]; inputs=[-1e-2])
    @test residual[1] ≈ expected_h_orifice_flow(1e-12, drop) rtol = 1e-12
    area_table = VariableOrificeH(; parameterization=:area_table, opening_table_m=[0, 1e-3], area_table_m2=[1e-10, 1e-5])
    residual, _ = valve_residual(area_table, [drop, 0.0]; inputs=[2e-3])
    @test residual[1] ≈ expected_h_orifice_flow(2e-5 - 1e-10, drop) rtol = 1e-12
    flow_table = VariableOrificeH(; parameterization=:flow_table, opening_table_m=[0, 1e-3],
        pressure_drop_table_Pa=[-1e7, 1e7], flow_table_m3_s=[0 0; -1e-3 1e-3])
    residual, _ = valve_residual(flow_table, [drop, 0.0]; inputs=[5e-4])
    @test residual[1] ≈ 0.5 * 1e-3 * drop / 1e7 rtol = 1e-12
    check_valve_jacobian(flow_table, [drop, 0.0]; inputs=[5e-4])

    empirical = FixedOrificeEmpiricalH(; pressure_drop_table_Pa=[-1e6, 0, 1e6, 4e6], flow_table_m3_s=[-1e-4, 0, 1e-4, 2e-4])
    residual, _ = valve_residual(empirical, [2.5e6, 0.0])
    @test residual[1] ≈ 1.5e-4 rtol = 1e-12
    check_valve_jacobian(empirical, [2.5e6, 0.0])

    inertia = FixedOrificeWithFluidInertiaH(; area_m2=3e-6, length_m=0.02, initial_flow_rate_m3_s=1e-5)
    @test initial_states(inertia) == [1e-5]
    # 역함수 p_o(q)를 오리피스 식에 넣으면 q로 돌아온다.
    orifice_drop = 2e6
    flow = expected_h_orifice_flow(3e-6, orifice_drop)
    inverse = NuriNetwork.inverse_orifice_drop(inertia, orifice_drop, 0.0, flow)
    @test inverse ≈ orifice_drop rtol = 1e-12
    @test NuriNetwork.inverse_orifice_drop(inertia, orifice_drop, 0.0, -flow) ≈ -orifice_drop rtol = 1e-12
    small_flow = expected_h_orifice_flow(3e-6, 0.5)
    @test NuriNetwork.inverse_orifice_drop(inertia, 0.5, 0.0, small_flow) ≈ 0.5 rtol = 1e-10
    reynolds_inertia = FixedOrificeWithFluidInertiaH(; area_m2=3e-6, length_m=0.02, laminar_spec=:reynolds)
    small_flow = expected_h_orifice_flow(3e-6, 0.5; laminar=:reynolds)
    @test NuriNetwork.inverse_orifice_drop(reynolds_inertia, 0.5, 0.0, small_flow) ≈ 0.5 rtol = 1e-10
    residual, _ = valve_residual(inertia, [drop, 0.0]; states=[flow])
    @test residual[1] ≈ flow rtol = 1e-14
    view = valve_local_view(inertia)
    point = NetworkPoint([drop, 0.0], [flow], Float64[], 0.0)
    dx = zeros(1)
    state_derivatives!(dx, inertia, view, point, initial_mode(inertia))
    # 상태 시험 점의 포트 압력은 (drop, 0)이므로 p_cr도 그 압력으로 정한다.
    flow_at_drop = NuriNetwork.inverse_orifice_drop(inertia, drop, 0.0, flow)
    @test dx[1] ≈ (drop - flow_at_drop) * 3e-6 / (fluid.density_kg_m3 * 0.02) rtol = 1e-10
    @test flow_at_drop ≈ orifice_drop rtol = 1e-5

    annular = AnnularOrificeH(; radius_m=1e-2, clearance_m=2e-5, length_m=0.015, eccentricity_ratio=0.4)
    residual, _ = valve_residual(annular, [drop, 0.0])
    viscosity = fluid.density_kg_m3 * fluid.kinematic_viscosity_m2_s
    @test residual[1] ≈ π * 1e-2 * 2e-5^3 * (1 + 1.5 * 0.16) / (6 * viscosity * 0.015) * drop rtol = 1e-12

    bearing = JournalBearingPressureFedH(; diameter_m=0.05, clearance_m=5e-5, length_m=0.04, groove_width_m=0.01)
    residual, _ = valve_residual(bearing, [drop, 0.0])
    @test residual[1] ≈ π * 0.05 * 5e-5^3 / (3 * viscosity * 0.03) * drop rtol = 1e-12

    holes = OrificeVariableAreaRoundHolesH(; hole_diameter_m=4e-3, hole_count=2, initial_opening_m=1e-3)
    residual, _ = valve_residual(holes, [drop, 0.0]; inputs=[1e-3])
    @test residual[1] ≈ expected_h_orifice_flow(2 * π * 4e-3^2 / 8 + 1e-12, drop; discharge=0.6) rtol = 1e-12
    check_valve_jacobian(holes, [drop, 0.0]; inputs=[1e-3])

    slot = OrificeVariableAreaSlotH(; slot_width_m=1e-2, opening_orientation=:negative)
    residual, _ = valve_residual(slot, [drop, 0.0]; inputs=[-2e-4])
    @test residual[1] ≈ expected_h_orifice_flow(2e-6 + 1e-12, drop) rtol = 1e-12
    residual, _ = valve_residual(slot, [drop, 0.0]; inputs=[2e-4])
    @test residual[1] ≈ expected_h_orifice_flow(1e-12, drop) rtol = 1e-12

    between = VariableOrificeBetweenRoundHolesH(; hole_diameter_m=4e-3)
    residual, _ = valve_residual(between, [drop, 0.0]; inputs=[2e-3])
    area = (2π / 3 - sqrt(3) / 2) * 2e-3^2 + 1e-12
    @test residual[1] ≈ expected_h_orifice_flow(area, drop; discharge=0.6) rtol = 1e-12
    residual, _ = valve_residual(between, [drop, 0.0]; inputs=[4e-3])
    @test residual[1] ≈ expected_h_orifice_flow(π * 4e-3^2 / 4 + 1e-12, drop; discharge=0.6) rtol = 1e-12
    # h = d에 대칭이고 (PC Simscape 비교, 작업 175), 세 점 (0, d/2, d) 사이는 직선이다.
    residual, _ = valve_residual(between, [drop, 0.0]; inputs=[6e-3])
    @test residual[1] ≈ expected_h_orifice_flow(area, drop; discharge=0.6) rtol = 1e-12
    residual, _ = valve_residual(between, [drop, 0.0]; inputs=[3e-3])
    middle = ((area - 1e-12) + π * 4e-3^2 / 4) / 2 + 1e-12
    @test residual[1] ≈ expected_h_orifice_flow(middle, drop; discharge=0.6) rtol = 1e-12

    @test_throws ArgumentError FixedOrificeH(; area_m2=0)
    @test_throws ArgumentError VariableOrificeH(; parameterization=:other)
    @test_throws ArgumentError FixedOrificeEmpiricalH(; pressure_drop_table_Pa=[0, 1], flow_table_m3_s=[0, 1, 2])
    @test_throws ArgumentError FixedOrificeWithFluidInertiaH(; length_m=0)
    @test_throws ArgumentError AnnularOrificeH(; eccentricity_ratio=-0.1)
    @test_throws ArgumentError JournalBearingPressureFedH(; groove_width_m=0.05)
    @test_throws ArgumentError OrificeVariableAreaRoundHolesH(; hole_count=1.5)
    @test_throws ArgumentError OrificeVariableAreaSlotH(; slot_width_m=0)
    @test_throws ArgumentError VariableOrificeBetweenRoundHolesH(; leakage_area_m2=0)
end
