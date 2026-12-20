# 열액체 고정·가변 용량 펌프와 모터의 해석 손실, 유압 동력, 회전축을 연결한다.
struct DisplacementMachineTL{Pump,Variable} <: Component
    displacement_m3_rad::Float64
    nominal_viscosity_Pa_s::Float64
    losses::DisplacementMachineLosses
    area_m2::Float64
    fluid::ThermalLiquidFluid
end

function tl_displacement_machine(pump, variable, displacement_m3_rad;
        nominal_speed_rad_s=1800 * RPM_TO_RAD_S, nominal_pressure_Pa=10e6, nominal_viscosity_Pa_s=9e-4,
        volumetric_efficiency=0.92, mechanical_efficiency=0.88, no_load_torque_N_m=0, area_m2=0.01)
    viscosity = positive_liquid_parameter(nominal_viscosity_Pa_s, :nominal_viscosity_Pa_s)
    area = positive_area_parameter(area_m2, :area_m2)
    # 공칭 누설량과 압력 마찰 계수는 등온 액체와 같다. 실제 점도와 열 수지는 아래에서 계산한다.
    nominal = FixedDisplacementMachineIL{pump}(; displacement_m3_rad, nominal_speed_rad_s,
        nominal_pressure_Pa, volumetric_efficiency, mechanical_efficiency, no_load_torque_N_m)
    return DisplacementMachineTL{pump,variable}(nominal.displacement_m3_rad, viscosity,
        nominal.losses, area, DEFAULT_THERMAL_LIQUID)
end

function DisplacementMachineTL{P,false}(; displacement_m3_rad=DEFAULT_MACHINE_DISPLACEMENT_M3_RAD,
        kwargs...) where {P}
    return tl_displacement_machine(P, false, displacement_m3_rad; kwargs...)
end

function DisplacementMachineTL{P,true}(; nominal_displacement_m3_rad=DEFAULT_MACHINE_DISPLACEMENT_M3_RAD,
        kwargs...) where {P}
    return tl_displacement_machine(P, true, nominal_displacement_m3_rad; kwargs...)
end

"""
    FixedDisplacementPumpTL(; displacement_m3_rad=30e-6/(2π), nominal_viscosity_Pa_s=9e-4, ...)

열액체 고정 용량 펌프. 포트 (A, B, R, C), 질량·에너지 쌍을 풀어 쓰면 (A, A열, B, B열, R, C).
양의 회전으로 A에서 B로 보낸다. 압력차와 실제 유량으로 유압 동력을 정한다.
"""
const FixedDisplacementPumpTL = DisplacementMachineTL{true,false}

"""
    FixedDisplacementMotorTL(; displacement_m3_rad=30e-6/(2π), ...)

열액체 고정 용량 모터. A의 압력이 높을 때 축에 토크를 가한다. 속도는 ω_R − ω_C다.
"""
const FixedDisplacementMotorTL = DisplacementMachineTL{false,false}

"""
    VariableDisplacementPumpTL(; nominal_displacement_m3_rad=30e-6/(2π), ...)

열액체 가변 용량 펌프. 부호 있는 입력 D [m³/rad]를 쓰며, D가 0이어도 압력 누설은 남는다.
"""
const VariableDisplacementPumpTL = DisplacementMachineTL{true,true}

"""
    VariableDisplacementMotorTL(; nominal_displacement_m3_rad=30e-6/(2π), ...)

열액체 가변 용량 모터. 입력은 D [m³/rad]. 압력 마찰의 크기는 |D|에 비례한다.
"""
const VariableDisplacementMotorTL = DisplacementMachineTL{false,true}

port_domains(::DisplacementMachineTL) = (TL_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::DisplacementMachineTL) = (TL_TWO_PORT_SUFFIXES..., "", "")
component_inputs(::DisplacementMachineTL{P,V}) where {P,V} = V ? 1 : 0
component_internals(::DisplacementMachineTL) = 6
initial_internals(c::DisplacementMachineTL) = two_port_steady_start(c.fluid)
is_linear(::DisplacementMachineTL) = false

function with_domain_parameters(c::DisplacementMachineTL{P,V}, parameters) where {P,V}
    return DisplacementMachineTL{P,V}(c.displacement_m3_rad, c.nominal_viscosity_Pa_s, c.losses, c.area_m2,
        parameters[1])
end

@inline function tl_machine_law(c::DisplacementMachineTL, displacement, pressure_rise, speed, density, viscosity)
    loss = c.losses
    ratio = displacement / c.displacement_m3_rad
    leakage = loss.leakage_coefficient_m3_Pa_s * c.nominal_viscosity_Pa_s * pressure_rise / viscosity
    friction = (loss.no_load_torque_N_m + loss.friction_pressure_coefficient_m3 * abs(pressure_rise * ratio)) *
        tanh(speed / loss.friction_speed_scale_rad_s)
    return density * (displacement * speed - leakage), displacement * pressure_rise + friction
end

# 유량 부호가 바뀌면 열을 공급하는 절점도 바뀐다. 한 번에 두 풍상 상태를
# 뛰어넘지 않도록 먼저 ṁ = 0에 도달한 뒤 전도 구간에서 다시 선형화한다.
@inline function newton_step_scale(c::DisplacementMachineTL, view, point, step)
    flow = internal(point, view, 1)
    correction = step[view.internals[1]]
    width = 10 * port_conductance(c.fluid, c.area_m2)
    if abs(flow) > width && flow * (flow - correction) < 0
        return flow / correction
    end
    return 1.0
end

@inline function tl_machine_trial(point, view, step, port)
    node = port_node(view, port)
    return node == 0 ? 0.0 : point.z[node] - step[node]
end

function limit_newton_step!(c::DisplacementMachineTL{P,V}, view, point, step) where {P,V}
    fluid = c.fluid
    limit_two_port_steady_step!(step, fluid, view)
    columns = view.internals
    flow = internal(point, view, 1)
    width = 10 * port_conductance(fluid, c.area_m2)
    if abs(flow) > 10 * width
        return nothing
    end
    # 전도 구간에서 온도 보정이 크면 누설의 온도 기울기만으로는 유량을 예측하기 어렵다.
    # 현 풍상 온도와 새 축 속도·압력으로 유량 시작값만 예측한다. 수렴 판정과
    # 실제 잔차는 항상 온도·압력 의존성을 모두 포함한 원래 식을 사용한다.
    if max(abs(step[columns[5]]), abs(step[columns[6]])) < TL_NEWTON_TEMPERATURE_STEP_K / 5 &&
            abs(step[columns[4]]) < thermal_liquid_energy_step_limit(fluid) / 5
        return nothing
    end
    pa = clamp(tl_machine_trial(point, view, step, 1), fluid.minimum_pressure_Pa, fluid.maximum_pressure_Pa)
    pb = clamp(tl_machine_trial(point, view, step, 3), fluid.minimum_pressure_Pa, fluid.maximum_pressure_Pa)
    ta = clamp(internal(point, view, 5), fluid.minimum_temperature_K, fluid.maximum_temperature_K)
    tb = clamp(internal(point, view, 6), fluid.minimum_temperature_K, fluid.maximum_temperature_K)
    rho = (tl_density(fluid, ta, pa).value + tl_density(fluid, tb, pb).value) / 2
    mu = rho * (tl_kinematic_viscosity(fluid, ta, pa).value + tl_kinematic_viscosity(fluid, tb, pb).value) / 2
    speed = tl_machine_trial(point, view, step, 5) - tl_machine_trial(point, view, step, 6)
    displacement = V ? input(point, view, 1) : c.displacement_m3_rad
    predicted, _ = tl_machine_law(c, displacement, pb - pa, speed, rho, mu)
    if isfinite(predicted) && abs(predicted) > max(width, 2 * abs(step[columns[1]]))
        step[columns[1]] = flow - predicted
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, c::DisplacementMachineTL{P,V}, view, point, mode) where {P,V}
    fluid = c.fluid
    evaluate_two_port_steady!(residual, jacobian, fluid, port_conductance(fluid, c.area_m2), view, point)
    variables = view.internals
    rotor = port_node(view, 5)
    casing = port_node(view, 6)
    columns = (port_node(view, 1), port_node(view, 3), variables[1], variables[5], variables[6], rotor, casing)
    pa, pb, flow, ta, tb, wr, wc = seed_duals((across(point, view, 1), across(point, view, 3),
        internal(point, view, 1), internal(point, view, 5), internal(point, view, 6),
        across(point, view, 5), across(point, view, 6)))
    rho = (tl_valid_property_dual(tl_density, fluid, pa, ta) +
        tl_valid_property_dual(tl_density, fluid, pb, tb)) / 2
    # 두 포트의 밀도와 동점성 계수를 각각 평균한 뒤 곱한다.
    mu = rho * (tl_valid_property_dual(tl_kinematic_viscosity, fluid, pa, ta) +
        tl_valid_property_dual(tl_kinematic_viscosity, fluid, pb, tb)) / 2
    displacement = V ? input(point, view, 1) : c.displacement_m3_rad
    mass_flow, torque = tl_machine_law(c, displacement, pb - pa, wr - wc, rho, mu)
    # 두 기계 모두 A로 들어오는 흐름이 양이다. Φ_A + Φ_B + (p_B − p_A) ṁ/ρ̄ = 0.
    power = (pb - pa) * flow / rho
    add_energy_balance!(residual, jacobian, view, point, 0.0)
    stamp_dual_rows!(residual, jacobian, (variables[1], variables[2]), columns, (flow - mass_flow, power))
    add_flow!(residual, view, 5, torque.value)
    add_flow!(residual, view, 6, -torque.value)
    for i in eachindex(columns)
        add_jacobian!(jacobian, rotor, columns[i], torque.partials[i])
        add_jacobian!(jacobian, casing, columns[i], -torque.partials[i])
    end
    return nothing
end

const TL_MACHINE_KEYS = (omega_nominal=:nominal_speed_rad_s, p_nominal=:nominal_pressure_Pa,
    mu_nominal=:nominal_viscosity_Pa_s, vol_eff_nominal=:volumetric_efficiency,
    mech_eff_nominal=:mechanical_efficiency, no_load_torque=:no_load_torque_N_m, area=:area_m2)
const FIXED_TL_MACHINE_KEYS = merge(TL_MACHINE_KEYS, (displacement=:displacement_m3_rad,))
const VARIABLE_TL_MACHINE_KEYS = merge(TL_MACHINE_KEYS, (displacement_nominal=:nominal_displacement_m3_rad,))
register_network_component!("fixed_displacement_pump_tl", FixedDisplacementPumpTL, FIXED_TL_MACHINE_KEYS)
register_network_component!("fixed_displacement_motor_tl", FixedDisplacementMotorTL, FIXED_TL_MACHINE_KEYS)
register_network_component!("variable_displacement_pump_tl", VariableDisplacementPumpTL, VARIABLE_TL_MACHINE_KEYS)
register_network_component!("variable_displacement_motor_tl", VariableDisplacementMotorTL, VARIABLE_TL_MACHINE_KEYS)
