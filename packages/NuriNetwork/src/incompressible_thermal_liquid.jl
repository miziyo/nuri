# 압축성을 끈 열액체 관과 기계 변환기. 액체의 질량은 명목 밀도로 정해지고 압력은 쌓이지 않는다.
#
# 액체 온도 T_I는 상태다. 압력 p_I는 포트 압력에서 바로 정해진다.
# 에너지 식의 물성은 p_I가 아니라 기준 압력 p̂에서 읽는다. p̂는 밀도가 일정한 경로를 따라 T_I와 함께 바뀐다:
# dp̂/dt = α β dT_I/dt. 그래서 열용량은 명목 밀도 × 정적 비열이다.
# p̂의 시작값은 명목 압력이다. Simscape는 시작 시각의 p_I를 쓴다. 이 차이는 열용량에만 들어가고,
# 물에서 압력 차 1 MPa마다 열용량의 약 0.1%다.

"""
    fixed_density_rates(fluid, volume_m3, nominal_density_kg_m3, reference_pressure_Pa, temperature_K, energy_inflow_W)

밀도가 일정할 때 기준 압력과 온도의 변화율 (dp̂/dt, dT/dt)이다. 질량 ρ_nom V가 에너지 유량 E를 받는다:
(dp̂/dt ∂U/∂p + dT/dt ∂U/∂T) ρ_nom/ρ̂ = E, dp̂/dt/β = α dT/dt.
"""
function fixed_density_rates(fluid::ThermalLiquidFluid, volume_m3, nominal_density_kg_m3, reference_pressure_Pa,
        temperature_K, energy_inflow_W)
    reference_density = tl_density(fluid, temperature_K, reference_pressure_Pa).value
    scaled_inflow_W = energy_inflow_W * reference_density / nominal_density_kg_m3
    return chamber_rates(fluid, volume_m3, reference_pressure_Pa, temperature_K, 0.0, scaled_inflow_W)
end

"""
    IncompressiblePipeTL

`PipeTL(; dynamic_compressibility=false)`가 만드는 관이다. 포트 순서는 `PipeTL`과 같다.
상태는 (p̂, T_I)이고 내부 미지수는 [ṁ, Φ_A, T_cA, Φ_B, T_cB, u_I, Q_H]다. ṁ은 A에서 B로 흐르는 질량 유량이다.
- 질량: ṁ_A = ṁ, ṁ_B = −ṁ,
- 압력: p_A − p_B = Δp(ṁ, ρ, μ, L + L_add), p_I = (p_A + p_B)/2,
- 에너지: `fixed_density_rates`에 E = Φ_A + Φ_B + Q_H를 넣는다.
벽 마찰과 벽 열전달은 `PipeTL`과 같은 식이다.
"""
struct IncompressiblePipeTL <: Component
    pipe::PipeTL
    nominal_pressure_Pa::Float64
    nominal_temperature_K::Float64
    nominal_density_kg_m3::Float64
end

function with_domain_parameters(component::IncompressiblePipeTL, port_parameters)
    # 관의 시작 압력 칸에 명목 압력이 있으므로 관의 검사가 명목 압력을 검사한다.
    pipe = with_domain_parameters(component.pipe, port_parameters)
    nominal_density_kg_m3 = tl_density(pipe.fluid, component.nominal_temperature_K, component.nominal_pressure_Pa).value
    return IncompressiblePipeTL(pipe, component.nominal_pressure_Pa, component.nominal_temperature_K,
        nominal_density_kg_m3)
end

port_domains(component::IncompressiblePipeTL) = port_domains(component.pipe)
port_node_suffixes(component::IncompressiblePipeTL) = port_node_suffixes(component.pipe)
component_states(::IncompressiblePipeTL) = 2
component_internals(::IncompressiblePipeTL) = 7
has_state_dependent_coefficients(::IncompressiblePipeTL) = true
is_linear(::IncompressiblePipeTL) = false
initial_states(component::IncompressiblePipeTL) = [component.nominal_pressure_Pa, component.pipe.initial_temperature_K]

function initial_internals(component::IncompressiblePipeTL)
    temperature_K = component.pipe.initial_temperature_K
    inner_energy_J_kg = tl_internal_energy(component.pipe.fluid, temperature_K, component.nominal_pressure_Pa).value
    return [0.0, 0.0, temperature_K, 0.0, temperature_K, inner_energy_J_kg, 0.0]
end

function limit_newton_step!(::IncompressiblePipeTL, view, p, step)
    clip_port_temperature_steps!(step, view, 2)
    clip_newton_step!(step, view.internals[3], TL_NEWTON_TEMPERATURE_STEP_K)
    clip_newton_step!(step, view.internals[5], TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::IncompressiblePipeTL, view, point, mode)
    pipe = component.pipe
    fluid = pipe.fluid
    flow_column, _, _, _, _, energy_column, heat_column = view.internals
    temperature_K = state(point, view, 2)
    pressure_Pa = (across(point, view, 1) + across(point, view, 3)) / 2
    mass_flow_kg_s = point.z[flow_column]
    inner_energy_J_kg = point.z[energy_column]

    # 압력 식 p_A − p_B − Δp(ṁ, ρ, μ) = 0. 물성은 p_I에 따라 바뀐다.
    density = tl_density(fluid, temperature_K, pressure_Pa)
    viscosity = tl_dynamic_viscosity(fluid, temperature_K, pressure_Pa)
    loss_Pa, loss_slope = tl_pipe_friction(pipe, mass_flow_kg_s, density.value, viscosity.value,
        pipe.length_m + pipe.added_length_m)
    # Δp = ṁ²/ρ · G(Re), Re ∝ ṁ/μ이므로 ∂Δp/∂ρ = −Δp/ρ, ∂Δp/∂μ = (2Δp − ṁ ∂Δp/∂ṁ)/μ다.
    loss_pressure_slope = -loss_Pa / density.value * density.slope_p +
        (2 * loss_Pa - mass_flow_kg_s * loss_slope) / viscosity.value * viscosity.slope_p
    residual[flow_column] += across(point, view, 1) - across(point, view, 3) - loss_Pa
    add_jacobian!(jacobian, flow_column, port_node(view, 1), 1 - loss_pressure_slope / 2)
    add_jacobian!(jacobian, flow_column, port_node(view, 3), -1 - loss_pressure_slope / 2)
    add_jacobian!(jacobian, flow_column, flow_column, -loss_slope)

    # 관 안의 내부 에너지 u_I = u(T_I, p_I).
    inner_energy = tl_internal_energy(fluid, temperature_K, pressure_Pa)
    residual[energy_column] += inner_energy_J_kg - inner_energy.value
    add_jacobian!(jacobian, energy_column, energy_column, 1.0)
    add_jacobian!(jacobian, energy_column, port_node(view, 1), -inner_energy.slope_p / 2)
    add_jacobian!(jacobian, energy_column, port_node(view, 3), -inner_energy.slope_p / 2)

    conductance = port_conductance(fluid, pipe.area_m2, pipe.length_m / 2)
    for k in 1:2
        mass_port = 2k - 1
        energy_port = 2k
        flow_sign = k == 1 ? 1.0 : -1.0
        port_energy_column = view.internals[2k]
        port_temperature_column = view.internals[2k + 1]
        port_flow_kg_s = flow_sign * mass_flow_kg_s
        energy_flow_W = point.z[port_energy_column]
        add_flow!(residual, view, mass_port, port_flow_kg_s)
        add_flow!(residual, view, energy_port, energy_flow_W)
        add_jacobian!(jacobian, port_node(view, mass_port), flow_column, flow_sign)
        add_jacobian!(jacobian, port_node(view, energy_port), port_energy_column, 1.0)
        convection = ConvectionColumns(flow_column, port_energy_column, port_temperature_column, energy_column)
        evaluate_port_convection!(residual, jacobian, fluid, conductance, view, point, convection, flow_sign,
            port_flow_kg_s, energy_flow_W, point.z[port_temperature_column], inner_energy_J_kg, port_energy_column,
            port_temperature_column, mass_port, energy_port)
    end

    # 열 포트: Q_H − (Q_conv + Q_cond) = 0. 벽 열전달 물성의 압력 편미분은 매우 작아 야코비안에서 뺀다 (해는 같다).
    heat_port = 5
    heat_W = point.z[heat_column]
    add_flow!(residual, view, heat_port, heat_W)
    add_jacobian!(jacobian, port_node(view, heat_port), heat_column, 1.0)
    wall_heat_W, flow_a_slope, flow_b_slope, temperature_a_slope, temperature_b_slope, wall_slope = pipe_heat_flow(
        pipe, mass_flow_kg_s, -mass_flow_kg_s, across(point, view, 2), across(point, view, 4),
        across(point, view, heat_port), pressure_Pa, temperature_K)
    residual[heat_column] += heat_W - wall_heat_W
    add_jacobian!(jacobian, heat_column, heat_column, 1.0)
    add_jacobian!(jacobian, heat_column, flow_column, flow_b_slope - flow_a_slope)
    add_jacobian!(jacobian, heat_column, port_node(view, 2), -temperature_a_slope)
    add_jacobian!(jacobian, heat_column, port_node(view, 4), -temperature_b_slope)
    add_jacobian!(jacobian, heat_column, port_node(view, heat_port), -wall_slope)
    return nothing
end

@inline function state_derivatives!(dx, component::IncompressiblePipeTL, view, point, mode)
    pipe = component.pipe
    energy_inflow_W = point.z[view.internals[2]] + point.z[view.internals[4]] + point.z[view.internals[7]]
    pressure_rate, temperature_rate = fixed_density_rates(pipe.fluid, pipe.area_m2 * pipe.length_m,
        component.nominal_density_kg_m3, state(point, view, 1), state(point, view, 2), energy_inflow_W)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    return nothing
end

"""
    IncompressibleMechanicalConverterTL

압축성을 끈 `MechanicalConverterTL`이다. 포트 순서와 힘 식은 `MechanicalConverterTL`과 같다.
상태는 (p̂, T_I)이고 변위가 계산이면 변위 d가 뒤에 온다. 내부 미지수는 [ṁ_A, Φ_A, T_c, Q_H, u_I]다.
- 질량: ṁ_A = ρ_nom dV/dt,
- 압력: p_I = p_A,
- 에너지: `fixed_density_rates`에 E = Φ_A + Q_H − (p_I + ρ_nom u(T_I, p̂)) dV/dt를 넣는다.
"""
struct IncompressibleMechanicalConverterTL{D} <: Component
    converter::MechanicalConverterTL{D}
    nominal_pressure_Pa::Float64
    nominal_temperature_K::Float64
    nominal_density_kg_m3::Float64
end

function with_domain_parameters(component::IncompressibleMechanicalConverterTL{D}, port_parameters) where {D}
    # 변환기의 시작 압력 칸에 명목 압력이 있으므로 변환기의 검사가 명목 압력을 검사한다.
    converter = with_domain_parameters(component.converter, port_parameters)
    nominal_density_kg_m3 = tl_density(converter.fluid, component.nominal_temperature_K,
        component.nominal_pressure_Pa).value
    return IncompressibleMechanicalConverterTL{D}(converter, component.nominal_pressure_Pa,
        component.nominal_temperature_K, nominal_density_kg_m3)
end

port_domains(component::IncompressibleMechanicalConverterTL) = port_domains(component.converter)
port_node_suffixes(component::IncompressibleMechanicalConverterTL) = port_node_suffixes(component.converter)
component_internals(::IncompressibleMechanicalConverterTL) = 5
component_inputs(component::IncompressibleMechanicalConverterTL) = component_inputs(component.converter)
component_states(component::IncompressibleMechanicalConverterTL) = component_states(component.converter)
has_state_dependent_coefficients(::IncompressibleMechanicalConverterTL) = true
is_linear(::IncompressibleMechanicalConverterTL) = false
initial_states(component::IncompressibleMechanicalConverterTL) = initial_states(component.converter)

function initial_internals(component::IncompressibleMechanicalConverterTL)
    converter = component.converter
    temperature_K = converter.initial_temperature_K
    inner_energy_J_kg = tl_internal_energy(converter.fluid, temperature_K, component.nominal_pressure_Pa).value
    return [0.0, 0.0, temperature_K, 0.0, inner_energy_J_kg]
end

function limit_newton_step!(component::IncompressibleMechanicalConverterTL, view, p, step)
    return limit_newton_step!(component.converter, view, p, step)
end

@inline function evaluate!(residual, jacobian, component::IncompressibleMechanicalConverterTL, view, point, mode)
    converter = component.converter
    fluid = converter.fluid
    flow_column, energy_column, temperature_column, heat_column, inner_column = view.internals
    temperature_K = state(point, view, 2)
    pressure_Pa = across(point, view, 1)
    mass_flow_kg_s = point.z[flow_column]
    energy_flow_W = point.z[energy_column]
    inner_energy_J_kg = point.z[inner_column]

    add_flow!(residual, view, 1, mass_flow_kg_s)
    add_flow!(residual, view, 2, energy_flow_W)
    add_jacobian!(jacobian, port_node(view, 1), flow_column, 1.0)
    add_jacobian!(jacobian, port_node(view, 2), energy_column, 1.0)

    # 질량 식 ṁ_A − ρ_nom G (e_R − e_C) = 0.
    mass_gain = component.nominal_density_kg_m3 * converter.gain
    residual[flow_column] += mass_flow_kg_s - mass_gain * (across(point, view, 3) - across(point, view, 4))
    add_jacobian!(jacobian, flow_column, flow_column, 1.0)
    add_jacobian!(jacobian, flow_column, port_node(view, 3), -mass_gain)
    add_jacobian!(jacobian, flow_column, port_node(view, 4), mass_gain)

    # 액체의 내부 에너지 u_I = u(T_I, p_I).
    inner_energy = tl_internal_energy(fluid, temperature_K, pressure_Pa)
    residual[inner_column] += inner_energy_J_kg - inner_energy.value
    add_jacobian!(jacobian, inner_column, inner_column, 1.0)
    add_jacobian!(jacobian, inner_column, port_node(view, 1), -inner_energy.slope_p)

    convection = ConvectionColumns(flow_column, energy_column, temperature_column, inner_column)
    evaluate_port_convection!(residual, jacobian, fluid, port_conductance(fluid, converter.port_area_m2), view,
        point, convection, 1.0, mass_flow_kg_s, energy_flow_W, point.z[temperature_column], inner_energy_J_kg,
        energy_column, temperature_column, 1, 2)

    # R에서 C로 흐르는 힘 (토크) G (p_env − p_I).
    force = converter.gain * (converter.used_environment_pressure_Pa - pressure_Pa)
    add_flow!(residual, view, 3, force)
    add_flow!(residual, view, 4, -force)
    add_jacobian!(jacobian, port_node(view, 3), port_node(view, 1), -converter.gain)
    add_jacobian!(jacobian, port_node(view, 4), port_node(view, 1), converter.gain)

    # 열 포트: T_H = T_I, H에서 들어오는 열유량 Q_H.
    add_flow!(residual, view, 5, point.z[heat_column])
    add_jacobian!(jacobian, port_node(view, 5), heat_column, 1.0)
    residual[heat_column] += across(point, view, 5) - temperature_K
    add_jacobian!(jacobian, heat_column, port_node(view, 5), 1.0)
    return nothing
end

@inline function state_derivatives!(dx, component::IncompressibleMechanicalConverterTL, view, point, mode)
    converter = component.converter
    reference_pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    velocity = across(point, view, 3) - across(point, view, 4)
    if converter.displacement_input
        displacement = input(point, view, 1)
    else
        displacement = state(point, view, 3)
        dx[view.states[3]] = velocity
    end
    volume_m3 = converter.dead_volume_m3 + converter.gain * displacement
    volume_rate_m3_s = converter.gain * velocity
    reference_energy_J_kg = tl_internal_energy(converter.fluid, temperature_K, reference_pressure_Pa).value
    # 체적이 늘 때 액체가 하는 일 p_I dV/dt와 새 질량이 갖는 에너지 ρ_nom u dV/dt를 뺀다.
    energy_inflow_W = point.z[view.internals[2]] + point.z[view.internals[4]] -
        (across(point, view, 1) + component.nominal_density_kg_m3 * reference_energy_J_kg) * volume_rate_m3_s
    pressure_rate, temperature_rate = fixed_density_rates(converter.fluid, volume_m3, component.nominal_density_kg_m3,
        reference_pressure_Pa, temperature_K, energy_inflow_W)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    return nothing
end
