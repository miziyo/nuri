# 작업 310y: Wind Turbine (Mechanical).
#
# 식 출처는 MathWorks 문서 (windturbinemechanical)다. 출력 계수 C_p(β, λ) 표, 매끄럽게 만든 주속비와 출력에서 축 토크를
# 구한다.

"""
    WindTurbineMechanical(; radius_m=80, pitch_angles_deg=[0, 3, 5, 10, 20, 90],
                          tip_speed_ratios=[0, 2, 4, 6, 8, 10, 12, 14, 15], power_coefficients=…,
                          wind_speed_threshold_m_s=0.01, speed_threshold_rad_s=0.01, air_density_kg_m3=1.225,
                          include_inertia=false, inertia_kg_m2=0.1, damping_N_m_s_rad=0, initial_speed_rad_s=0,
                          torque_smoothing=:root)

Wind Turbine (Mechanical)다. 포트 R (축, 기준 대비 회전 속도 ω), 입력 (V 바람 속도 [m/s], β 날개 각 [deg]).

    λ_s = r ω V/(V² + V_thr²),   C_p = 표(β, λ_s) (이중 선형, 범위 밖은 끝 값),
    P_s = ½ C_p ρ π r² (V² + V_thr²)^{3/2},   T_a = P_s/√(ω² + ω_thr²)

T_a는 바람이 축을 돌리는 토크다. 관성이 없으면 축에 T_a − B ω를 준다. 관성이 있으면 상태 ω와 축이 주는 토크 τ로
J dω/dt = T_a − B ω + τ다. `torque_smoothing=:root` (기본)는 Simscape 기록과 맞는 꼴이다 (docs/problems/173 23번).
`:ratio`는 예전 가정 T_a = P_s ω/(ω² + ω_thr²)다.
기본 C_p 표는 문서가 β = 0 행과 마지막 행만 보여 주므로 그 두 행에서 β로 선형 보간한 표다 (보고서).
"""
struct WindTurbineMechanical <: Component
    radius_m::Float64
    pitch_angles_deg::Vector{Float64}
    tip_speed_ratios::Vector{Float64}
    power_coefficients::Matrix{Float64}
    wind_speed_threshold_m_s::Float64
    speed_threshold_rad_s::Float64
    air_density_kg_m3::Float64
    include_inertia::Bool
    inertia_kg_m2::Float64
    damping_N_m_s_rad::Float64
    initial_speed_rad_s::Float64
    root_smoothing::Bool
end

const WIND_TURBINE_FIRST_ROW = [0.0010, 0.0161, 0.1446, 0.3865, 0.5009, 0.4404, 0.2545, 0.0002, -0.1384]

# 기본 C_p 표: β = 0 행 (문서)과 β = 90 행 (−0.01, 문서) 사이를 β로 선형 보간한다.
function wind_turbine_default_table()
    pitches = [0.0, 3.0, 5.0, 10.0, 20.0, 90.0]
    table = zeros(length(pitches), length(WIND_TURBINE_FIRST_ROW))
    for row in eachindex(pitches)
        weight = pitches[row] / 90
        table[row, :] = (1 - weight) .* WIND_TURBINE_FIRST_ROW .+ weight * -0.01
    end
    return table
end

function WindTurbineMechanical(; radius_m=80, pitch_angles_deg=[0, 3, 5, 10, 20, 90],
                               tip_speed_ratios=[0, 2, 4, 6, 8, 10, 12, 14, 15],
                               power_coefficients=wind_turbine_default_table(), wind_speed_threshold_m_s=0.01,
                               speed_threshold_rad_s=0.01, air_density_kg_m3=1.225, include_inertia=false,
                               inertia_kg_m2=0.1, damping_N_m_s_rad=0, initial_speed_rad_s=0, torque_smoothing=:root)
    if torque_smoothing ∉ (:root, :ratio)
        throw(ArgumentError("torque_smoothing must be :root or :ratio"))
    end
    pitches = ee_increasing_points(pitch_angles_deg, :pitch_angles_deg)
    ratios = ee_increasing_points(tip_speed_ratios, :tip_speed_ratios)
    table = ee_table_matrix(power_coefficients)
    if size(table) != (length(pitches), length(ratios))
        throw(ArgumentError("power_coefficients must be length(pitch_angles_deg) by length(tip_speed_ratios)"))
    end
    for value in table
        finite_electrical_parameter(value, :power_coefficients)
    end
    return WindTurbineMechanical(ee_positive_parameter(radius_m, :radius_m), pitches, ratios, table,
        ee_positive_parameter(wind_speed_threshold_m_s, :wind_speed_threshold_m_s),
        ee_positive_parameter(speed_threshold_rad_s, :speed_threshold_rad_s),
        ee_positive_parameter(air_density_kg_m3, :air_density_kg_m3), Bool(include_inertia),
        ee_positive_parameter(inertia_kg_m2, :inertia_kg_m2),
        ee_nonnegative_parameter(damping_N_m_s_rad, :damping_N_m_s_rad),
        finite_electrical_parameter(initial_speed_rad_s, :initial_speed_rad_s), torque_smoothing === :root)
end

port_domains(::WindTurbineMechanical) = (MechanicalRotational,)
component_inputs(::WindTurbineMechanical) = 2
component_states(turbine::WindTurbineMechanical) = turbine.include_inertia ? 1 : 0
component_internals(turbine::WindTurbineMechanical) = turbine.include_inertia ? 1 : 0
initial_states(turbine::WindTurbineMechanical) = turbine.include_inertia ? [turbine.initial_speed_rad_s] : Float64[]
is_linear(turbine::WindTurbineMechanical) = turbine.include_inertia

# 구간 번호와 무게: 범위 밖은 끝 값 (무게 0 또는 1, 기울기 0).
function wind_turbine_segment(points, x)
    last_index = length(points)
    if x <= points[1]
        return 1, 0.0, 0.0
    elseif x >= points[last_index]
        return last_index - 1, 1.0, 0.0
    end
    segment = 1
    while segment < last_index - 1 && x > points[segment + 1]
        segment += 1
    end
    width = points[segment + 1] - points[segment]
    return segment, (x - points[segment]) / width, 1 / width
end

"""
    wind_turbine_power_coefficient(turbine, pitch_deg, ratio)

C_p 표의 이중 선형 값 (범위 밖은 끝 값)과 ∂C_p/∂λ를 돌려준다.
"""
function wind_turbine_power_coefficient(turbine::WindTurbineMechanical, pitch_deg, ratio)
    row, row_weight, _ = wind_turbine_segment(turbine.pitch_angles_deg, pitch_deg)
    column, column_weight, column_rate = wind_turbine_segment(turbine.tip_speed_ratios, ratio)
    table = turbine.power_coefficients
    low = (1 - row_weight) * table[row, column] + row_weight * table[row + 1, column]
    high = (1 - row_weight) * table[row, column + 1] + row_weight * table[row + 1, column + 1]
    return (1 - column_weight) * low + column_weight * high, (high - low) * column_rate
end

"""
    wind_turbine_torque_N_m(turbine, wind_m_s, pitch_deg, speed_rad_s)

바람 토크 T_a [N·m]와 ∂T_a/∂ω를 돌려준다 (식은 `WindTurbineMechanical`).
"""
function wind_turbine_torque_N_m(turbine::WindTurbineMechanical, wind_m_s, pitch_deg, speed_rad_s)
    wind_square = wind_m_s^2 + turbine.wind_speed_threshold_m_s^2
    ratio = turbine.radius_m * speed_rad_s * wind_m_s / wind_square
    ratio_rate = turbine.radius_m * wind_m_s / wind_square
    coefficient, coefficient_rate = wind_turbine_power_coefficient(turbine, pitch_deg, ratio)
    power_scale = 0.5 * turbine.air_density_kg_m3 * pi * turbine.radius_m^2 * wind_square^1.5
    speed_square = speed_rad_s^2 + turbine.speed_threshold_rad_s^2
    if turbine.root_smoothing
        factor = 1 / sqrt(speed_square)
        factor_rate = -speed_rad_s / speed_square^1.5
    else
        factor = speed_rad_s / speed_square
        factor_rate = (turbine.speed_threshold_rad_s^2 - speed_rad_s^2) / speed_square^2
    end
    torque = power_scale * coefficient * factor
    rate = power_scale * (coefficient_rate * ratio_rate * factor + coefficient * factor_rate)
    return torque, rate
end

@inline function evaluate!(residual, jacobian, turbine::WindTurbineMechanical, view, point, mode)
    if turbine.include_inertia
        torque_N_m = internal(point, view, 1)
        add_flow!(residual, view, 1, torque_N_m)
        add_jacobian!(jacobian, port_node(view, 1), view.internals[1], 1.0)
        add_equation!(residual, view, 1, across(point, view, 1) - state(point, view, 1))
        add_jacobian!(jacobian, view.internals[1], port_node(view, 1), 1.0)
        return nothing
    end
    speed_rad_s = across(point, view, 1)
    torque, rate = wind_turbine_torque_N_m(turbine, input(point, view, 1), input(point, view, 2), speed_rad_s)
    # 축에서 부품으로 들어가는 토크 = −(T_a − B ω).
    add_flow!(residual, view, 1, turbine.damping_N_m_s_rad * speed_rad_s - torque)
    add_jacobian!(jacobian, port_node(view, 1), port_node(view, 1), turbine.damping_N_m_s_rad - rate)
    return nothing
end

@inline function state_derivatives!(dx, turbine::WindTurbineMechanical, view, point, mode)
    if turbine.include_inertia
        speed_rad_s = state(point, view, 1)
        torque, _ = wind_turbine_torque_N_m(turbine, input(point, view, 1), input(point, view, 2), speed_rad_s)
        dx[view.states[1]] = ee_rotor_acceleration(torque, speed_rad_s, internal(point, view, 1),
            turbine.inertia_kg_m2, turbine.damping_N_m_s_rad)
    end
    return nothing
end
