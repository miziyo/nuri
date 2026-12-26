# 카트리지 밸브 삽입체: Cartridge Valve Insert (IL), Cartridge Valve Insert와 Cartridge Valve Insert with Conical Seat (H).
# 포핏에 걸리는 힘의 평형으로 열림을 정하고, 열림에서 면적을 정한다. 포트 X (파일럿)에는 흐름이 없다.
#
#     F̂ = (p_A A_A + p_B A_B − p_X A_X − F_pre)/(k x_stroke),  A_X = A_A/비, A_B = A_X − A_A
#
# 대기압 몫은 A_A + A_B − A_X = 0이라 사라진다. 그래서 절대 압력을 그대로 쓴다.
# 압력 제어 밸브 틀 (`PressureControlledValve`)에 제어 압력 p_c = p_A + (A_B/A_A) p_B − (A_X/A_A) p_X,
# 설정 압력 F_pre/A_A, 범위 k x_stroke/A_A를 넘긴다. 그러면 F̂ = (p_c − p_set)/Δp_range다.

"""
    ConicalSeatOpening(geometry, last_opening_m, last_opening_Pa, travel_Pa, leakage_area_m2, smoothing_factor)

원뿔 자리의 열림 규칙이다. 열림을 압력 단위 q = h Δp_range/x_stroke로 적는다.

    q = q_t λ_s((p_c − p_set)/q_t),  S = S_leak + S_stem(h_e λ_s(q/q_e))

h_e = min(h_max, x_stroke)는 자리 면적이 최대가 되는 열림 (`last_opening_m`)이고 q_e는 그 압력 (`last_opening_Pa`)이다.
q_t (`travel_Pa`)는 포핏이 멈추는 곳이다. λ_s는 `smoothed_opening_fraction`이다. f = 0이면 0과 1에서 자르기만 한다.
열림 동역학은 q에 건다. IL은 q_t = q_e, H는 q_t = Δp_range다. Simscape 기록에서 거꾸로 찾은 식이다 (작업 175b).
"""
struct ConicalSeatOpening
    geometry::StemPoppetGeometry
    last_opening_m::Float64
    last_opening_Pa::Float64
    travel_Pa::Float64
    leakage_area_m2::Float64
    smoothing_factor::Float64
end

closed_opening_state(::ConicalSeatOpening) = 0.0

function opening_state_target(rule::ConicalSeatOpening, control_Pa, set_Pa)
    return rule.travel_Pa * smoothed_opening_fraction((control_Pa - set_Pa) / rule.travel_Pa, rule.smoothing_factor)
end

function opening_state_area(rule::ConicalSeatOpening, opening_Pa)
    fraction = smoothed_opening_fraction(opening_Pa / rule.last_opening_Pa, rule.smoothing_factor)
    return rule.leakage_area_m2 + geometry_area(rule.geometry, rule.last_opening_m * fraction)
end

function pressure_opening_area(rule::ConicalSeatOpening, control_Pa, set_Pa)
    opening_Pa = opening_state_target(rule, control_Pa, set_Pa)
    opening_slope = smoothed_opening_slope((control_Pa - set_Pa) / rule.travel_Pa, rule.smoothing_factor)
    fraction = opening_Pa / rule.last_opening_Pa
    opening_m = rule.last_opening_m * smoothed_opening_fraction(fraction, rule.smoothing_factor)
    # dS/dh = π sin(θ/2) (d + h sin θ), dh/dp_c = h_e/q_e λ_s'(q/q_e) dq/dp_c.
    cone_angle = rule.geometry.cone_angle_rad
    area_slope = π * sin(cone_angle / 2) * (rule.geometry.stem_diameter_m + opening_m * sin(cone_angle))
    slope = area_slope * rule.last_opening_m / rule.last_opening_Pa *
        smoothed_opening_slope(fraction, rule.smoothing_factor) * opening_slope
    return rule.leakage_area_m2 + geometry_area(rule.geometry, opening_m), slope
end

"""
    conical_seat_opening(; poppet_diameter_m, cone_angle_deg, stroke_m, range_Pa, leakage_area_m2, smoothing_factor,
        stops_at_largest_area)

원뿔 자리 규칙을 검사해 만든다. `stops_at_largest_area`이면 포핏이 자리 면적이 최대가 되는 열림에서 멈추고 (IL),
아니면 행정 끝에서 멈춘다 (H).
"""
function conical_seat_opening(; poppet_diameter_m, cone_angle_deg, stroke_m, range_Pa, leakage_area_m2,
        smoothing_factor, stops_at_largest_area)
    geometry = StemPoppetGeometry(positive_valve_parameter(poppet_diameter_m, :poppet_diameter_m),
        cone_angle_parameter(cone_angle_deg))
    last_opening_m = min(geometry_travel(geometry), stroke_m)
    last_opening_Pa = last_opening_m * range_Pa / stroke_m
    leakage_area_m2, _ = leakage_and_maximum_area(leakage_area_m2, geometry_area(geometry, last_opening_m))
    return ConicalSeatOpening(geometry, last_opening_m, last_opening_Pa,
        stops_at_largest_area ? last_opening_Pa : range_Pa, leakage_area_m2, smoothing_parameter(smoothing_factor))
end

"""
    cartridge_valve_insert(flow; seat=:conical, poppet_diameter_m=0.01, cone_angle_deg=120, stroke_m=5e-3,
        maximum_area_m2=1e-4, poppet_area_A_m2=1e-4, pilot_area_ratio=0.5, preload_N=25, stiffness_N_m=15e3,
        leakage_area_m2=1e-10, smoothing_factor=0.01, opening_dynamics=false, time_constant_s=0.1,
        stops_at_largest_area=true)

포트 (A, B, X)의 카트리지 밸브 삽입체를 만든다. 유량은 A → B다.
검사: 면적, 비, 강성, 행정 > 0, 비 < 1 (A_B > 0), F_pre ≥ 0.
"""
function cartridge_valve_insert(flow; seat=:conical, poppet_diameter_m=0.01, cone_angle_deg=120, stroke_m=5e-3,
        maximum_area_m2=1e-4, poppet_area_A_m2=1e-4, pilot_area_ratio=0.5, preload_N=25, stiffness_N_m=15e3,
        leakage_area_m2=1e-10, smoothing_factor=0.01, opening_dynamics=false, time_constant_s=0.1,
        stops_at_largest_area=true)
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
    if seat === :conical
        rule = conical_seat_opening(; poppet_diameter_m, cone_angle_deg, stroke_m, range_Pa, leakage_area_m2,
            smoothing_factor, stops_at_largest_area)
    else
        # 임의 자리: S = S_leak + F̂_s (S_max − S_leak).
        rule = linear_pressure_rule(false, maximum_area_m2, leakage_area_m2, range_Pa, smoothing_factor)
    end
    opening_dynamics = liquid_flag(opening_dynamics, :opening_dynamics)
    time_constant_s = positive_valve_parameter(time_constant_s, :time_constant_s)
    signs = [1.0, area_b_m2 / area_a_m2, -area_x_m2 / area_a_m2]
    return PressureControlledValve(rule, [1, 2, 3], signs, 0.0, set_Pa, false, opening_dynamics, time_constant_s, 3,
        flow)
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
        laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=12, smoothing_factor=0,
        opening_dynamics=true, time_constant_s=0.01)

원뿔 자리 카트리지 밸브 삽입체 (Cartridge Valve Insert with Conical Seat (H)). IL 원뿔 자리 식을 가정했다.
"""
function CartridgeValveInsertConicalH(; poppet_area_A_m2=2e-4, pilot_area_ratio=0.66, preload_N=26,
        stiffness_N_m=14e3, leakage_area_m2=1e-12, discharge_coefficient=0.7, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=12, opening_dynamics=true, time_constant_s=0.01, kwargs...)
    flow = hydraulic_valve_flow(; discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    return cartridge_valve_insert(flow; seat=:conical, poppet_area_A_m2, pilot_area_ratio, preload_N, stiffness_N_m,
        leakage_area_m2, opening_dynamics, time_constant_s, stops_at_largest_area=false, smoothing_factor=0, kwargs...)
end
