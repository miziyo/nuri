# 503k 구형 유압 펌프와 모터. P에서 들어오는 유량과 축에서 받는 토크를 양으로 둔다.
struct HydraulicStrokeH
    limit_m::Float64
    threshold_m3_rad::Float64
    positions_m::Vector{Float64}
    displacements_m3_rad::Vector{Float64}
end

struct DisplacementMachineH{Pump,Control} <: Component
    displacement_m3_rad::Float64
    nominal_speed_rad_s::Float64
    leakage_geometry_m3::Float64
    no_load_torque_N_m::Float64
    torque_pressure_m3::Float64
    control::Control
    fluid::HydraulicFluid
end

"""
    FixedDisplacementPumpH(; displacement_m3_rad=30e-6/(2π), ...)

구형 정용량 유압 펌프. (P, T, S) 포트에서 Δp = p_P − p_T 이다.
P에서 들어오는 q_P = −D ω + K Δp [m³/s], 축에서 받는 τ_S = D Δp + τ_f [N·m]이다.
"""
const FixedDisplacementPumpH = DisplacementMachineH{true,Nothing}

"""
    FixedDisplacementMotorH(; displacement_m3_rad=30e-6/(2π), ...)

구형 정용량 유압 모터. (P, T, S) 포트에서 q_P = D ω + K Δp, τ_S = −D Δp + τ_f 이다.
같은 공칭값을 지정한 펌프의 누설 계수를 모터의 체적 효율로 나눠 K를 구한다.
"""
const FixedDisplacementMotorH = DisplacementMachineH{false,Nothing}

"""
    VariableDisplacementPumpH(; displacement_m3_rad=30e-6/(2π), stroke_limit_m=0.005, ...)

구형 가변 용량 유압 펌프. (P, T, S)와 조절 변위 [m] 입력을 받는다.
최대 변위로 누설을 정하고, 순간 변위의 절댓값에 비례해 압력 마찰을 계산한다.
"""
const VariableDisplacementPumpH = DisplacementMachineH{true,HydraulicStrokeH}

"""
    VariableDisplacementMotorH(; displacement_m3_rad=30e-6/(2π), stroke_limit_m=0.005, ...)

구형 가변 용량 유압 모터. (P, T, S)와 조절 변위 [m] 입력을 받는다.
변위 제어는 :linear 또는 :table 이며 제어표의 단위는 [m]와 [m³/rad]이다.
"""
const VariableDisplacementMotorH = DisplacementMachineH{false,HydraulicStrokeH}

function DisplacementMachineH{P,Nothing}(; displacement_m3_rad=30e-6/(2π), settings...) where {P}
    return hydraulic_machine(Val(P), displacement_m3_rad, nothing; settings...)
end

function DisplacementMachineH{P,HydraulicStrokeH}(; displacement_m3_rad=30e-6/(2π), stroke_limit_m=0.005,
        displacement_threshold_m3_rad=0.5e-6/(2π), control_model=:linear,
        stroke_table_m=(-0.0075, -0.0025, 0, 0.0025, 0.0075),
        displacement_table_m3_rad=(-30, -19, 0, 19, 30) .* (1e-6 / (2π)), settings...) where {P}
    model = liquid_choice(control_model, :control_model, (:linear, :table))
    limit = positive_liquid_parameter(stroke_limit_m, :stroke_limit_m)
    minimum = positive_liquid_parameter(displacement_threshold_m3_rad, :displacement_threshold_m3_rad)
    maximum = positive_liquid_parameter(displacement_m3_rad, :displacement_m3_rad)
    if minimum >= maximum
        throw(ArgumentError("displacement threshold must be less than maximum displacement"))
    end
    if model === :table
        grid, values = check_fitting_table(stroke_table_m, displacement_table_m3_rad,
            :stroke_table_m, :displacement_table_m3_rad)
        control = HydraulicStrokeH(limit, minimum, collect(grid), collect(values))
    else
        control = HydraulicStrokeH(limit, minimum, Float64[], Float64[])
    end
    return hydraulic_machine(Val(P), maximum, control; settings...)
end

function hydraulic_machine(::Val{P}, displacement, control; nominal_speed_rad_s=188, nominal_pressure_Pa=1e7,
        nominal_viscosity_m2_s=18e-6, nominal_density_kg_m3=900, volumetric_efficiency=0.92,
        no_load_torque_N_m=0.05, torque_pressure_m3=0.6e-6) where {P}
    capacity = positive_liquid_parameter(displacement, :displacement_m3_rad)
    speed = positive_liquid_parameter(nominal_speed_rad_s, :nominal_speed_rad_s)
    pressure = positive_liquid_parameter(nominal_pressure_Pa, :nominal_pressure_Pa)
    viscosity = positive_liquid_parameter(nominal_viscosity_m2_s, :nominal_viscosity_m2_s)
    density = positive_liquid_parameter(nominal_density_kg_m3, :nominal_density_kg_m3)
    efficiency = positive_liquid_parameter(volumetric_efficiency, :volumetric_efficiency)
    if efficiency > 1
        throw(ArgumentError("volumetric_efficiency must not exceed one"))
    end
    torque = nonnegative_valve_parameter(no_load_torque_N_m, :no_load_torque_N_m)
    coefficient = nonnegative_valve_parameter(torque_pressure_m3, :torque_pressure_m3)
    leakage = capacity * speed * (1 - efficiency) * viscosity * density / pressure
    if !P
        leakage /= efficiency
    end
    return DisplacementMachineH{P,typeof(control)}(capacity, speed, leakage, torque, coefficient,
        control, DEFAULT_HYDRAULIC_FLUID)
end

port_domains(::DisplacementMachineH) = (Hydraulic, Hydraulic, MechanicalRotational)
component_inputs(::DisplacementMachineH{P,HydraulicStrokeH}) where {P} = 1
is_linear(::DisplacementMachineH) = false

function with_domain_parameters(c::DisplacementMachineH, properties)
    return typeof(c)(c.displacement_m3_rad, c.nominal_speed_rad_s, c.leakage_geometry_m3,
        c.no_load_torque_N_m, c.torque_pressure_m3, c.control, properties[1])
end

@inline machine_displacement_h(c::DisplacementMachineH{P,Nothing}, view, point) where {P} = c.displacement_m3_rad

@inline function machine_displacement_h(c::DisplacementMachineH{P,HydraulicStrokeH}, view, point) where {P}
    stroke = input(point, view, 1)
    control = c.control
    low = control.threshold_m3_rad
    high = c.displacement_m3_rad
    grid = control.positions_m
    # R2026a에서는 제어 신호가 정확히 0이면 양의 최소 변위를 쓴다.
    if isempty(grid)
        ratio = clamp(stroke / control.limit_m, -1.0, 1.0)
        magnitude = sqrt(low^2 + (high^2 - low^2) * ratio^2)
        return stroke < 0 ? -magnitude : magnitude
    end
    # 제어표 바깥에서는 양 끝 구간의 기울기로 외삽하고 최대 용량에서 자른다.
    values = control.displacements_m3_rad
    k = clamp(searchsortedlast(grid, stroke), 1, length(grid) - 1)
    weight = (stroke - grid[k]) / (grid[k + 1] - grid[k])
    value = values[k] + weight * (values[k + 1] - values[k])
    magnitude = min(hypot(value, low), high)
    return value < 0 ? -magnitude : magnitude
end

@inline function stamp_hydraulic_drive!(residual, jacobian, view, flow, torque, dq_dp, dq_dw, dt_dp, dt_dw)
    evaluate_liquid_flow!(residual, jacobian, view, flow, dq_dp, -dq_dp)
    add_flow!(residual, view, 3, torque)
    port_p = port_node(view, 1)
    port_t = port_node(view, 2)
    shaft = port_node(view, 3)
    add_jacobian!(jacobian, port_p, shaft, dq_dw)
    add_jacobian!(jacobian, port_t, shaft, -dq_dw)
    add_jacobian!(jacobian, shaft, port_p, dt_dp)
    add_jacobian!(jacobian, shaft, port_t, -dt_dp)
    add_jacobian!(jacobian, shaft, shaft, dt_dw)
    return nothing
end

@inline function evaluate!(residual, jacobian, c::DisplacementMachineH{P}, view, point, mode) where {P}
    displacement = machine_displacement_h(c, view, point)
    gain = P ? displacement : -displacement
    pressure = across_difference(point, view)
    speed = across(point, view, 3)
    viscosity = c.fluid.density_kg_m3 * c.fluid.kinematic_viscosity_m2_s
    leakage = c.leakage_geometry_m3 / viscosity
    friction = c.torque_pressure_m3 * abs(displacement) / c.displacement_m3_rad
    load = c.no_load_torque_N_m + friction * abs(pressure)
    scale = 80000 / c.nominal_speed_rad_s
    direction = tanh(scale * speed)
    flow = leakage * pressure - gain * speed
    torque = gain * pressure + load * direction
    dt_dp = gain + friction * sign(pressure) * direction
    dt_dw = load * scale * (1 - direction^2)
    return stamp_hydraulic_drive!(residual, jacobian, view, flow, torque, leakage, -gain, dt_dp, dt_dw)
end

const MACHINE_H_KEYS = (w_nominal=:nominal_speed_rad_s, pr_nominal=:nominal_pressure_Pa,
    visc_nominal=:nominal_viscosity_m2_s, dens_nominal=:nominal_density_kg_m3,
    efficiency_vol=:volumetric_efficiency, no_load_torque=:no_load_torque_N_m,
    torque_pressure_coeff=:torque_pressure_m3)
const FIXED_MACHINE_H_KEYS = merge(MACHINE_H_KEYS, (D=:displacement_m3_rad,))
const VARIABLE_MACHINE_H_KEYS = merge(MACHINE_H_KEYS, (D_max=:displacement_m3_rad, stroke_max=:stroke_limit_m,
    displacement_threshold=:displacement_threshold_m3_rad, mdl_type=:control_model,
    cntrl_mem_tab=:stroke_table_m, displ_tab=:displacement_table_m3_rad))
register_network_component!("fixed_displacement_pump_h", FixedDisplacementPumpH, FIXED_MACHINE_H_KEYS)
register_network_component!("fixed_displacement_motor_h", FixedDisplacementMotorH, FIXED_MACHINE_H_KEYS)
register_network_component!("variable_displacement_pump_h", VariableDisplacementPumpH, VARIABLE_MACHINE_H_KEYS;
    symbol_keywords=(:control_model,))
register_network_component!("variable_displacement_motor_h", VariableDisplacementMotorH, VARIABLE_MACHINE_H_KEYS;
    symbol_keywords=(:control_model,))
