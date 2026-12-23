# 카트리지 밸브 삽입체: Cartridge Valve Insert (IL), Cartridge Valve Insert와 Cartridge Valve Insert with Conical Seat (H).
# 포핏에 걸리는 힘의 평형으로 열림을 정하고, 열림에서 면적을 정한다. 포트 X (파일럿)에는 흐름이 없다.
#
#     F̂ = (p_A A_A + p_B A_B − p_X A_X − F_pre)/(k x_stroke),  A_X = A_A/비, A_B = A_X − A_A
#
# 대기압 몫은 A_A + A_B − A_X = 0이라 사라진다. 그래서 절대 압력을 그대로 쓴다.
# 압력 제어 밸브 틀 (`PressureControlledValve`)에 제어 압력 p_c = p_A + (A_B/A_A) p_B − (A_X/A_A) p_X,
# 설정 압력 F_pre/A_A, 범위 k x_stroke/A_A를 넘긴다. 그러면 F̂ = (p_c − p_set)/Δp_range다.

# 원뿔 자리 면적 표의 점 수다.
const CONICAL_SEAT_TABLE_POINTS = 51

"""
    cartridge_opening_rule(seat, stroke_m, range_Pa, maximum_area_m2, leakage_area_m2, poppet_diameter_m,
        cone_angle_deg, smoothing_factor)

열림 규칙이다.

- `:linear` (임의 자리): S = S_leak + F̂_s (S_max − S_leak).
- `:conical` (원뿔 자리): 열림 h = F̂ x_stroke에서 S = S_leak + S_stem(min(h, h_max))이다 (`StemPoppetGeometry`).
  이 식을 표 (p_c − p_set = h Δp_range/x_stroke)로 바꿔 선형 보간한다. 열림 동역학은 h에 건다 (`lag_opening`).
"""
function cartridge_opening_rule(seat, stroke_m, range_Pa, maximum_area_m2, leakage_area_m2, poppet_diameter_m,
        cone_angle_deg, smoothing_factor)
    if seat === :linear
        return pressure_opening_rule(; normally_open=false, maximum_area_m2, leakage_area_m2, range_Pa,
            smoothing_factor, pressure_table_Pa=[0, 1], area_table_m2=[1, 2])
    end
    geometry = StemPoppetGeometry(positive_valve_parameter(poppet_diameter_m, :poppet_diameter_m),
        cone_angle_parameter(cone_angle_deg))
    travel_m = geometry_travel(geometry)
    # 표는 0에서 min(h_max, x_stroke)까지 고른 점이고, h_max < x_stroke이면 행정 끝 점 하나를 더한다.
    # 그래서 자리 면적이 최대가 되는 열림 h_max가 표의 점이다.
    last_m = min(travel_m, stroke_m)
    openings_m = [last_m * i / (CONICAL_SEAT_TABLE_POINTS - 1) for i in 0:(CONICAL_SEAT_TABLE_POINTS - 1)]
    if travel_m < stroke_m
        push!(openings_m, stroke_m)
    end
    pressures_Pa = Float64[]
    areas_m2 = Float64[]
    for opening_m in openings_m
        push!(pressures_Pa, opening_m * range_Pa / stroke_m)
        push!(areas_m2, leakage_area_m2 + geometry_area(geometry, min(opening_m, travel_m)))
    end
    return pressure_opening_rule(; normally_open=false, parameterization=:area_table,
        maximum_area_m2=maximum(areas_m2), leakage_area_m2, range_Pa, smoothing_factor,
        pressure_table_Pa=pressures_Pa, area_table_m2=areas_m2)
end

"""
    cartridge_valve_insert(flow; seat=:conical, poppet_diameter_m=0.01, cone_angle_deg=120, stroke_m=5e-3,
        maximum_area_m2=1e-4, poppet_area_A_m2=1e-4, pilot_area_ratio=0.5, preload_N=25, stiffness_N_m=15e3,
        leakage_area_m2=1e-10, smoothing_factor=0.01, opening_dynamics=false, time_constant_s=0.1,
        clip_lagged_opening=true)

포트 (A, B, X)의 카트리지 밸브 삽입체를 만든다. 유량은 A → B다.
검사: 면적, 비, 강성, 행정 > 0, 비 < 1 (A_B > 0), F_pre ≥ 0.
"""
function cartridge_valve_insert(flow; seat=:conical, poppet_diameter_m=0.01, cone_angle_deg=120, stroke_m=5e-3,
        maximum_area_m2=1e-4, poppet_area_A_m2=1e-4, pilot_area_ratio=0.5, preload_N=25, stiffness_N_m=15e3,
        leakage_area_m2=1e-10, smoothing_factor=0.01, opening_dynamics=false, time_constant_s=0.1,
        clip_lagged_opening=true)
    seat = liquid_choice(seat, :seat, (:linear, :conical))
    stroke_m = positive_valve_parameter(stroke_m, :stroke_m)
    area_a_m2 = positive_valve_parameter(poppet_area_A_m2, :poppet_area_A_m2)
    ratio = positive_valve_parameter(pilot_area_ratio, :pilot_area_ratio)
    if ratio >= 1
        throw(ArgumentError("pilot_area_ratio must be less than 1"))
    end
    preload_N = nonnegative_valve_parameter(preload_N, :preload_N)
    stiffness_N_m = positive_valve_parameter(stiffness_N_m, :stiffness_N_m)
    # 면적: A_X = A_A/비, A_B = A_X − A_A.
    area_x_m2 = area_a_m2 / ratio
    area_b_m2 = area_x_m2 - area_a_m2
    # 압력 단위로 바꾼 설정값과 범위 (A_A로 나눔).
    set_Pa = preload_N / area_a_m2
    range_Pa = stiffness_N_m * stroke_m / area_a_m2
    rule = cartridge_opening_rule(seat, stroke_m, range_Pa, maximum_area_m2, leakage_area_m2, poppet_diameter_m,
        cone_angle_deg, smoothing_factor)
    opening_dynamics = liquid_flag(opening_dynamics, :opening_dynamics)
    time_constant_s = positive_valve_parameter(time_constant_s, :time_constant_s)
    signs = [1.0, area_b_m2 / area_a_m2, -area_x_m2 / area_a_m2]
    # 원뿔 자리는 면적이 아니라 열림 h에 지연을 건다 (PC Simscape 비교, 작업 175).
    # IL은 h를 자리 면적이 최대가 되는 열림에서 자르고, H는 행정 끝에서 자른다.
    lag_limit_Pa = 0.0
    if opening_dynamics && seat === :conical
        lag_limit_Pa = clip_lagged_opening ? lagged_opening_limit(rule) : range_Pa
    end
    return PressureControlledValve(rule, [1, 2, 3], signs, 0.0, set_Pa, false, opening_dynamics, time_constant_s, 3,
        flow, lag_limit_Pa)
end

"""
    CartridgeValveInsertIL(; seat=:conical, poppet_diameter_m=0.01, cone_angle_deg=120, stroke_m=5e-3,
        maximum_area_m2=1e-4, poppet_area_A_m2=1e-4, pilot_area_ratio=0.5, preload_N=25, stiffness_N_m=15e3,
        leakage_area_m2=1e-10, discharge_coefficient=0.64, critical_reynolds=150, smoothing_factor=0.01,
        opening_dynamics=false, time_constant_s=0.1)

카트리지 밸브 삽입체 (IL). 포트 A, B, X. 유량은 `liquid_orifice_mass_flow`다.
"""
function CartridgeValveInsertIL(; discharge_coefficient=0.64, critical_reynolds=150, kwargs...)
    flow = liquid_valve_flow(; discharge_coefficient, critical_reynolds, largest_area_m2=1e-4)
    return cartridge_valve_insert(flow; kwargs...)
end

"""
    CartridgeValveInsertH(; seat=:linear, stroke_m=5e-3, maximum_area_m2=0.5e-4, poppet_area_A_m2=2e-4,
        pilot_area_ratio=0.66, preload_N=26, stiffness_N_m=14e3, leakage_area_m2=1e-12, discharge_coefficient=0.7,
        laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=12, smoothing_factor=0,
        opening_dynamics=true, time_constant_s=0.01)

카트리지 밸브 삽입체 (H). 임의 자리 (선형 면적)다. 기본값은 Simscape 블록 매개변수표를 따른다.
힘 평형 식은 IL 식을 가정했다. 열림 지연 (τ)은 면적에 건다.
"""
function CartridgeValveInsertH(; seat=:linear, maximum_area_m2=0.5e-4, poppet_area_A_m2=2e-4, pilot_area_ratio=0.66,
        preload_N=26, stiffness_N_m=14e3, leakage_area_m2=1e-12, discharge_coefficient=0.7,
        laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=12, opening_dynamics=true,
        time_constant_s=0.01, kwargs...)
    flow = hydraulic_valve_flow(; discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    return cartridge_valve_insert(flow; seat, maximum_area_m2, poppet_area_A_m2, pilot_area_ratio, preload_N,
        stiffness_N_m, leakage_area_m2, opening_dynamics, time_constant_s, smoothing_factor=0, kwargs...)
end

"""
    CartridgeValveInsertConicalH(; poppet_diameter_m=0.01, cone_angle_deg=120, stroke_m=5e-3, poppet_area_A_m2=2e-4,
        pilot_area_ratio=0.66, preload_N=26, stiffness_N_m=14e3, leakage_area_m2=1e-12, discharge_coefficient=0.7,
        laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=12, smoothing_factor=0.01,
        opening_dynamics=true, time_constant_s=0.01)

원뿔 자리 카트리지 밸브 삽입체 (Cartridge Valve Insert with Conical Seat (H)). IL 원뿔 자리 식을 가정했다.
"""
function CartridgeValveInsertConicalH(; poppet_area_A_m2=2e-4, pilot_area_ratio=0.66, preload_N=26,
        stiffness_N_m=14e3, leakage_area_m2=1e-12, discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12, opening_dynamics=true, time_constant_s=0.01, kwargs...)
    flow = hydraulic_valve_flow(; discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    return cartridge_valve_insert(flow; seat=:conical, poppet_area_A_m2, pilot_area_ratio, preload_N, stiffness_N_m,
        leakage_area_m2, opening_dynamics, time_constant_s, clip_lagged_opening=false, kwargs...)
end
