# 2상 유체 고정·가변 용량 펌프. 체적 유량에 누설과 축 마찰을 적용한다.
struct DisplacementPump2P{Variable} <: TwoPhaseLiquidPump
    displacement_m3_rad::Float64
    nominal_viscosity_Pa_s::Float64
    losses::DisplacementMachineLosses
    area_m2::Float64
    fluid::TwoPhaseFluid
    viscosity_Pa_s::Matrix{Float64}
end

function displacement_pump_2p(variable, displacement_m3_rad;
        nominal_speed_rad_s=1800 * RPM_TO_RAD_S, nominal_pressure_Pa=10e6, nominal_viscosity_Pa_s=9e-4,
        volumetric_efficiency=0.92, mechanical_efficiency=0.88, no_load_torque_N_m=0, area_m2=0.01)
    viscosity = positive_liquid_parameter(nominal_viscosity_Pa_s, :nominal_viscosity_Pa_s)
    area = positive_area_parameter(area_m2, :area_m2)
    nominal = FixedDisplacementPumpIL(; displacement_m3_rad, nominal_speed_rad_s, nominal_pressure_Pa,
        volumetric_efficiency, mechanical_efficiency, no_load_torque_N_m)
    fluid = DEFAULT_TWO_PHASE_FLUID
    table = fluid.kinematic_viscosity_m2_s ./ fluid.specific_volume_m3_kg
    return DisplacementPump2P{variable}(nominal.displacement_m3_rad, viscosity, nominal.losses, area, fluid, table)
end

function DisplacementPump2P{false}(; displacement_m3_rad=DEFAULT_MACHINE_DISPLACEMENT_M3_RAD, kwargs...)
    return displacement_pump_2p(false, displacement_m3_rad; kwargs...)
end

function DisplacementPump2P{true}(; nominal_displacement_m3_rad=DEFAULT_MACHINE_DISPLACEMENT_M3_RAD, kwargs...)
    return displacement_pump_2p(true, nominal_displacement_m3_rad; kwargs...)
end

"""
    FixedDisplacementPump2P(; displacement_m3_rad=30e-6/(2π), nominal_viscosity_Pa_s=9e-4, ...)

2상 유체 고정 용량 펌프. 과냉 액체에서 q = D ω − K Δp/μ, ṁ = q/v̄이다.
유체 포트 A·B에 각각 질량과 에너지를 연결하고 회전축 R과 하우징 C를 연결한다.
"""
const FixedDisplacementPump2P = DisplacementPump2P{false}

"""
    VariableDisplacementPump2P(; nominal_displacement_m3_rad=30e-6/(2π), ...)

2상 유체 가변 용량 펌프. 실제 용량 D [m³/rad]를 신호로 받고 Δp D에 마찰 토크를 더한다.
누설 계수에는 공칭 용량을, 마찰의 압력 의존 항에는 실제 용량의 절댓값을 쓴다.
"""
const VariableDisplacementPump2P = DisplacementPump2P{true}

component_inputs(::DisplacementPump2P{V}) where {V} = V ? 1 : 0

function with_domain_parameters(c::DisplacementPump2P{V}, ports) where {V}
    fluid = ports[1]
    if c.fluid === fluid
        return c
    end
    table = fluid.kinematic_viscosity_m2_s ./ fluid.specific_volume_m3_kg
    return DisplacementPump2P{V}(c.displacement_m3_rad, c.nominal_viscosity_Pa_s, c.losses,
        c.area_m2, fluid, table)
end

@inline function pump_2p_viscosity(c, pressure, energy)
    fluid = c.fluid
    normalized, _, _ = two_phase_normalized_energy(fluid, energy, pressure)
    return two_phase_bilinear_nearest(fluid.unorm, fluid.pressures_Pa, c.viscosity_Pa_s, normalized, pressure)
end

@inline function pump_2p_characteristic(c::DisplacementPump2P{V}, view, point, variables, state) where {V}
    # 각 흐름 방향에서 유입·유출 상태의 점도를 평균하고 역류 전환 폭에서 두 결과를 섞는다.
    mu_a_in = pump_2p_viscosity(c, variables[1], variables[13])
    mu_a_out = pump_2p_viscosity(c, variables[1], variables[11])
    mu_b_in = pump_2p_viscosity(c, variables[3], variables[14])
    mu_b_out = pump_2p_viscosity(c, variables[3], variables[12])
    forward = state.forward
    viscosity = (forward * (mu_a_in + mu_b_out) + (1 - forward) * (mu_b_in + mu_a_out)) / 2
    volume = forward * state.compression_ab + (1 - forward) * state.compression_ba
    displacement = V ? input(point, view, 1) : c.displacement_m3_rad
    loss = c.losses
    leak = loss.leakage_coefficient_m3_Pa_s * c.nominal_viscosity_Pa_s * state.rise / viscosity
    capacity = displacement * state.speed - leak
    load = abs(state.rise * (displacement / c.displacement_m3_rad))
    friction = (loss.no_load_torque_N_m + load * loss.friction_pressure_coefficient_m3) *
        tanh(state.speed / loss.friction_speed_scale_rad_s)
    torque = displacement * state.rise + friction
    return state.flow - capacity / volume, state.rise * capacity, torque
end

# 대기압 액체 표의 중간 상태에서 시작해 포화선과의 교차를 피한다.
function initial_internals(c::DisplacementPump2P)
    pressure = c.fluid.atmospheric_pressure_Pa
    energy = two_phase_energy_from_unorm(c.fluid, -0.5, pressure)
    volume = two_phase_node_volume(c.fluid, pressure, energy)
    return [0.0, 0.0, 0.0, energy + pressure * volume, energy, energy, energy, energy]
end

# 한 보정에서 유입·유출이 바뀌면 우선 유량 0에서 대류를 다시 선형화한다.
@inline function newton_step_scale(c::DisplacementPump2P, view, point, step)
    flow = internal(point, view, 1)
    pressure = (across(point, view, 1) + across(point, view, 3)) / 2
    width = two_phase_reversal_flow(c.fluid, c.area_m2, pressure)
    correction = step[view.internals[1]]
    if abs(flow) > width && flow * (flow - correction) < 0
        return flow / correction
    end
    return 1.0
end

function limit_newton_step!(c::DisplacementPump2P, view, point, step)
    limit_two_phase_source_step!(step, view, 8)
    columns = view.internals
    # 점도는 과냉수의 온도에 민감하다. 내부 상태 변화는 물 기준 약 25 K에 해당하는
    # 100 kJ/kg 이내로 자르고, 잔차와 최종 수렴 기준은 바꾸지 않는다.
    for k in 4:8
        clip_newton_step!(step, columns[k], TWO_PHASE_NEWTON_ENERGY_STEP_J_KG / 2)
    end
    flow = internal(point, view, 1)
    pressure = (across(point, view, 1) + across(point, view, 3)) / 2
    width = two_phase_reversal_flow(c.fluid, c.area_m2, pressure)
    if abs(flow) > 10 * width || abs(step[columns[4]]) < TWO_PHASE_NEWTON_ENERGY_STEP_J_KG / 10
        return nothing
    end
    # 초기화 중 포트에 2상 혼합물 추정값이 남아 있으면 과냉 액체 예측을 쓰지 않는다.
    for port in (1, 3)
        liquid, _ = two_phase_saturation_energies(c.fluid, across(point, view, port))
        if across(point, view, port + 1) >= liquid
            return nothing
        end
    end
    trial(port) = tl_machine_trial(point, view, step, port)
    speed = trial(5) - trial(6)
    rise = trial(3) - trial(1)
    values = gas_local_values(point, view, Val(6), Val(8))
    _, state = pump_2p_states(c.fluid, c.area_m2, values)
    predicted = merge(state, (; speed, rise))
    correction, _, _ = pump_2p_characteristic(c, view, point, values, predicted)
    # 큰 엔탈피 변화 때문에 누설 기울기가 과장될 때는 물성을 한 번만 고정하고 유량을 예측한다.
    # 충분히 큰 유량 보정에서만 적용한다. 다음 반복은 새 유입 방향으로 전체 잔차를 다시 푼다.
    if isfinite(correction) && abs(correction) > width &&
            abs(flow - correction) > max(width, 2 * abs(step[columns[1]]))
        step[columns[1]] = correction
        for port in (2, 4)
            clip_newton_step!(step, port_node(view, port), 0.0)
        end
        for i in 4:8
            step[columns[i]] = 0.0
        end
    end
    return nothing
end

register_network_component!("fixed_displacement_pump_2p", FixedDisplacementPump2P, FIXED_TL_MACHINE_KEYS)
register_network_component!("variable_displacement_pump_2p", VariableDisplacementPump2P, VARIABLE_TL_MACHINE_KEYS)
