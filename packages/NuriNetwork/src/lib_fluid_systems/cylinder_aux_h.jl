# 구형 유압 실린더의 마찰·쿠션. 압력은 모두 게이지 압력 [Pa]이다.
"""
    CylinderFrictionH(; preload_N=10, coefficient_N_Pa=1e-6, breakaway_ratio=1, ...)

유압 A, B의 압력을 읽고 병진 R, C의 상대 운동을 방해한다. 두 유압 유량은 0이다.
쿨롱 힘은 F₀ + k(max(p_A, 0) + max(p_B, 0))이다. 작은 속도에서는 문턱값까지 선형으로 잇는다.
"""
struct CylinderFrictionH <: Component
    preload_N::Float64
    coefficient_N_Pa::Float64
    breakaway_ratio::Float64
    viscous_N_s_m::Float64
    transition_s_m::Float64
    threshold_m_s::Float64
end

function CylinderFrictionH(; preload_N=10, coefficient_N_Pa=1e-6, breakaway_ratio=1,
        viscous_N_s_m=100, transition_s_m=10, threshold_m_s=1e-4)
    preload = nonnegative_valve_parameter(preload_N, :preload_N)
    coefficient = nonnegative_valve_parameter(coefficient_N_Pa, :coefficient_N_Pa)
    ratio = positive_liquid_parameter(breakaway_ratio, :breakaway_ratio)
    if ratio < 1
        throw(ArgumentError("breakaway_ratio must be at least 1"))
    end
    viscous = nonnegative_valve_parameter(viscous_N_s_m, :viscous_N_s_m)
    transition = positive_liquid_parameter(transition_s_m, :transition_s_m)
    threshold = positive_liquid_parameter(threshold_m_s, :threshold_m_s)
    return CylinderFrictionH(preload, coefficient, ratio, viscous, transition, threshold)
end

@inline function evaluate!(residual, jacobian, component::CylinderFrictionH, view, point, mode)
    pa = across(point, view, 1)
    pb = across(point, view, 2)
    velocity = across(point, view, 3) - across(point, view, 4)
    threshold = component.threshold_m_s
    coulomb = component.preload_N + component.coefficient_N_Pa * (max(pa, 0.0) + max(pb, 0.0))
    excess = (component.breakaway_ratio - 1) * exp(-component.transition_s_m * max(abs(velocity), threshold))
    factor = (1 + excess) * clamp(velocity / threshold, -1.0, 1.0)
    derivative = abs(velocity) < threshold ? (1 + excess) / threshold : -component.transition_s_m * excess
    force = coulomb * factor + component.viscous_N_s_m * velocity
    slope = coulomb * derivative + component.viscous_N_s_m
    add_flow!(residual, view, 3, force)
    add_flow!(residual, view, 4, -force)
    stamp_conductance!(jacobian, view, 3, 4, slope)
    sensitivity = component.coefficient_N_Pa * factor
    for (k, pressure) in ((1, pa), (2, pb))
        if pressure > 0
            add_jacobian!(jacobian, port_node(view, 3), port_node(view, k), sensitivity)
            add_jacobian!(jacobian, port_node(view, 4), port_node(view, k), -sensitivity)
        end
    end
    return nothing
end

"""
    CylinderCushionH(; piston_area_m2=1e-4, initial_position_m=0, orientation=:positive, ...)

유압 A, B와 병진 R, C를 잇는 실린더 쿠션이다. ẋ = v_R − v_C이며 간극 표의 단위는 m, m²이다.
고정 구멍, 가변 구멍과 체크 밸브를 병렬로 놓고 A에서 피스톤의 체적 변화율까지 더한다.
설치 방향 ε = ±1이면 q_A + q_B = ε A ẋ [m³/s], 로드에 가하는 힘은 ε A p_A [N]이다.
"""
struct CylinderCushionH{N} <: Component
    signed_area_m2::Float64
    start_m::Float64
    fixed_gain_m2::Float64
    opening_m::NTuple{N,Float64}
    area_m2::NTuple{N,Float64}
    variable_coefficient::Float64
    variable_leak_m2::Float64
    crack_Pa::Float64
    span_Pa::Float64
    check_closed_m2::Float64
    check_range_m2::Float64
    reynolds::NTuple{3,Float64}
    fluid::HydraulicFluid
end

function CylinderCushionH(; piston_area_m2=1e-4, initial_position_m=0, orientation=:positive,
        orifice_area_m2=1e-6, orifice_coefficient=0.7, orifice_reynolds=10,
        opening_m=(-0.002, 0.01, 0.011, 0.089, 0.09, 0.102),
        area_m2=(4e-7, 6e-7, 9e-4, 9e-4, 9e-4, 9e-4), variable_coefficient=0.7,
        variable_reynolds=10, variable_leak_m2=1e-12, check_area_m2=1e-4,
        cracking_pressure_Pa=5e4, opening_pressure_Pa=1.5e5, check_coefficient=0.7,
        check_reynolds=10, check_leak_m2=1e-12)
    direction = cushion_direction(orientation)
    piston = positive_liquid_parameter(piston_area_m2, :piston_area_m2)
    start = liquid_parameter(initial_position_m, :initial_position_m)
    if direction * start < 0
        throw(ArgumentError("initial_position_m has the opposite sign to orientation"))
    end
    fixed = positive_liquid_parameter(orifice_area_m2, :orifice_area_m2)
    fixed_cd = positive_liquid_parameter(orifice_coefficient, :orifice_coefficient)
    opening, areas = check_fitting_table(opening_m, area_m2, :opening_m, :area_m2)
    if minimum(areas) < 0
        throw(ArgumentError("area_m2 values must be nonnegative"))
    end
    variable = positive_liquid_parameter(variable_coefficient, :variable_coefficient)
    leak = positive_liquid_parameter(variable_leak_m2, :variable_leak_m2)
    check = positive_liquid_parameter(check_area_m2, :check_area_m2)
    check_cd = positive_liquid_parameter(check_coefficient, :check_coefficient)
    closed = positive_liquid_parameter(check_leak_m2, :check_leak_m2)
    crack = positive_liquid_parameter(cracking_pressure_Pa, :cracking_pressure_Pa)
    full = positive_liquid_parameter(opening_pressure_Pa, :opening_pressure_Pa)
    if check <= closed || full <= crack
        throw(ArgumentError("check valve must gain area over a positive pressure range"))
    end
    reynolds = (positive_liquid_parameter(orifice_reynolds, :orifice_reynolds),
        positive_liquid_parameter(variable_reynolds, :variable_reynolds),
        positive_liquid_parameter(check_reynolds, :check_reynolds))
    return CylinderCushionH(direction * piston, start, fixed * fixed_cd, opening, areas,
        variable, leak, crack, full - crack, closed * check_cd, (check - closed) * check_cd,
        reynolds, DEFAULT_HYDRAULIC_FLUID)
end

port_domains(::Union{CylinderFrictionH,CylinderCushionH}) =
    (Hydraulic, Hydraulic, MechanicalTranslational, MechanicalTranslational)
is_linear(::Union{CylinderFrictionH,CylinderCushionH}) = false
component_states(::CylinderCushionH) = 1
initial_states(component::CylinderCushionH) = [component.start_m]
with_domain_parameters(component::CylinderCushionH, ports) = replace_valve_fluid(component, ports[1])

@inline function state_derivatives!(dx, component::CylinderCushionH, view, point, mode)
    dx[view.states[1]] = across(point, view, 3) - across(point, view, 4)
    return nothing
end

@inline function hydraulic_cushion_opening(component, x)
    grid = component.opening_m
    areas = component.area_m2
    # 양쪽 끝 구간의 기울기로 외삽한 뒤 물리적 누설 면적을 하한으로 적용한다.
    k = 1
    while k < length(grid) - 1 && x > grid[k + 1]
        k += 1
    end
    fraction = (x - grid[k]) / (grid[k + 1] - grid[k])
    return max(component.variable_leak_m2, areas[k] + fraction * (areas[k + 1] - areas[k]))
end

@inline function evaluate!(residual, jacobian, component::CylinderCushionH, view, point, mode)
    pa = across(point, view, 1)
    pb = across(point, view, 2)
    velocity = across(point, view, 3) - across(point, view, 4)
    area = hydraulic_cushion_opening(component, state(point, view, 1))
    lift = clamp((pa - pb - component.crack_Pa) / component.span_Pa, 0.0, 1.0)
    gain = component.fixed_gain_m2 + component.variable_coefficient * area +
        component.check_closed_m2 + component.check_range_m2 * lift
    # 구형 R2026a 세 경로의 압력비가 0.999로 같아 Cd A를 먼저 합칠 수 있다.
    flow, slope_a, slope_b = hydraulic_orifice_flow(component.fluid, gain, 1.0,
        :pressure_ratio, 0.999, component.reynolds[1], pa, pb)
    change = 0 < lift < 1 ? flow / gain * component.check_range_m2 / component.span_Pa : 0.0
    evaluate_liquid_flow!(residual, jacobian, view, flow, slope_a + change, slope_b - change)
    piston = component.signed_area_m2
    add_flow!(residual, view, 1, piston * velocity)
    add_flow!(residual, view, 3, -piston * pa)
    add_flow!(residual, view, 4, piston * pa)
    inlet = port_node(view, 1)
    for (k, derivative) in ((3, piston), (4, -piston))
        rod = port_node(view, k)
        add_jacobian!(jacobian, inlet, rod, derivative)
        add_jacobian!(jacobian, rod, inlet, -derivative)
    end
    return nothing
end

register_network_component!("cylinder_friction_h", CylinderFrictionH,
    (frc_preload=:preload_N, fr_coef=:coefficient_N_Pa, frc_brkwy_coef=:breakaway_ratio,
        visc_coef=:viscous_N_s_m, trans_coef=:transition_s_m, vel_thr=:threshold_m_s))
register_network_component!("cylinder_cushion_h", CylinderCushionH,
    (piston_area=:piston_area_m2, piston_init_pos=:initial_position_m, orient=:orientation,
        orifice_area=:orifice_area_m2, orifice_C_d=:orifice_coefficient, orifice_Re=:orifice_reynolds,
        opening=:opening_m, area=:area_m2, var_orif_C_d=:variable_coefficient,
        var_orif_Re=:variable_reynolds, var_orif_leak=:variable_leak_m2, check_area=:check_area_m2,
        check_cr_pr=:cracking_pressure_Pa, check_op_pr=:opening_pressure_Pa,
        check_C_d=:check_coefficient, check_Re=:check_reynolds, check_leak_area=:check_leak_m2);
    symbol_keywords=(:orientation,))
