# 검사 체적 압력 손실 모델의 2상 국부 조임 (Simscape Local Restriction (2P), Pressure loss model = Control volume).

"""
    ControlVolumeRestriction2P

`LocalRestriction2P(; pressure_loss_model=:control_volume)`가 만드는 부품이다. 포트와 매개변수는 `LocalRestriction2P`와 같다.
조임 자리의 상태 (u_R, ρ_R = 1/v_R, 속도 w)를 미지수로 푼다. r = S_R/S, Δp = |p_A − p_B|,
Δp_lam = |p_A + p_B|/2 (1 − B_lam), in과 out은 압력이 높은 쪽과 낮은 쪽이다.
- 면적비: a_in = clamp(r v_in/v_R, 0, 1), a_out = clamp(r v_out/v_R, 0, 1),
- 손실: K = max((1 + r)(1 − a_in) − 2r(1 − a_out), (1 − r)²) Δp (난류), (1 − r)² Δp_lam (층류),
- 유량: ṁ v_R/S_R = C_d w, w = (p_A − p_B) √(2 v_R/K),
- 조임 압력: p_R = p_in − w²/(2 v_R) (1 + r)(1 − a_in) (난류), |p_A + p_B|/2 (층류),
- 물성: v_R = v(u_R, p_R), ht_I = u_R + p_R v_R + w²/2,
- 포트 쪽 상태 (i = A, B): u_i + p_i v_i − u_R − p_R v_R = (1 − (r v_i/v_R)²) w²/2.
K와 p_R은 Δp = 0 ~ Δp_lam에서 층류 값과 난류 값을 3차 다항식으로 잇는다.
내부 미지수: (1) ṁ, (2) Φ_A, (3) Φ_B, (4) ht_I, (5) u_A, (6) u_B, (7) u_R, (8) ρ_R, (9) w.
"""
struct ControlVolumeRestriction2P <: Component
    restriction::LocalRestriction2P
end

with_domain_parameters(component::ControlVolumeRestriction2P, port_parameters) =
    ControlVolumeRestriction2P(with_domain_parameters(component.restriction, port_parameters))
port_domains(component::ControlVolumeRestriction2P) = port_domains(component.restriction)
port_node_suffixes(component::ControlVolumeRestriction2P) = port_node_suffixes(component.restriction)
component_internals(::ControlVolumeRestriction2P) = 9
component_inputs(component::ControlVolumeRestriction2P) = component_inputs(component.restriction)
is_linear(::ControlVolumeRestriction2P) = false

function initial_internals(component::ControlVolumeRestriction2P)
    fluid = component.restriction.fluid
    pressure_Pa = fluid.atmospheric_pressure_Pa
    energy_J_kg = two_phase_saturation_energies(fluid, pressure_Pa)[1]
    density_kg_m3 = 1 / two_phase_specific_volume(fluid, 0.0, pressure_Pa)
    return [initial_internals(component.restriction); energy_J_kg; energy_J_kg; energy_J_kg; density_kg_m3; 0.0]
end

function limit_newton_step!(::ControlVolumeRestriction2P, view, p, step)
    limit_two_phase_two_port_step!(step, view)
    for k in 5:7
        clip_newton_step!(step, view.internals[k], TWO_PHASE_NEWTON_ENERGY_STEP_J_KG)
    end
    # 밀도가 음수로 넘어가지 않게 한 걸음의 변화를 지금 값의 절반으로 자른다.
    density_index = view.internals[8]
    clip_newton_step!(step, density_index, abs(p.z[density_index]) / 2)
    return nothing
end

@inline function two_phase_volume_at(fluid, energy, pressure)
    unorm, _, _ = two_phase_normalized_energy(fluid, energy, pressure)
    return two_phase_specific_volume(fluid, unorm, pressure)
end

@inline function evaluate!(residual, jacobian, component::ControlVolumeRestriction2P, view, point, mode)
    restriction = component.restriction
    fluid = restriction.fluid
    add_two_phase_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(4), Val(9))
    variables = seed_duals(gas_local_values(point, view, Val(4), Val(9)))
    pressure_a, _, pressure_b, _, mass_flow, energy_flow_a, energy_flow_b, total_enthalpy, energy_a, energy_b,
        energy_r, density_r, velocity = variables
    if restriction.variable_area
        restriction_area = clamp(input(point, view, 1), restriction.minimum_area_m2, restriction.maximum_area_m2)
    else
        restriction_area = restriction.restriction_area_m2
    end
    area_ratio = restriction_area / restriction.area_m2
    average_pressure = abs(pressure_a + pressure_b) / 2
    laminar_drop = average_pressure * (1 - restriction.laminar_pressure_ratio)
    volume_a = two_phase_volume_at(fluid, energy_a, pressure_a)
    volume_b = two_phase_volume_at(fluid, energy_b, pressure_b)
    volume_r = 1 / density_r
    if pressure_a >= pressure_b
        inlet_pressure, inlet_volume, outlet_volume = pressure_a, volume_a, volume_b
        pressure_drop = pressure_a - pressure_b
    else
        inlet_pressure, inlet_volume, outlet_volume = pressure_b, volume_b, volume_a
        pressure_drop = pressure_b - pressure_a
    end
    inlet_ratio = two_phase_clamp(area_ratio * inlet_volume / volume_r, 0.0, 1.0)
    outlet_ratio = two_phase_clamp(area_ratio * outlet_volume / volume_r, 0.0, 1.0)

    laminar_factor = (1 - area_ratio)^2
    turbulent_factor = (1 + area_ratio) * (1 - inlet_ratio) - 2 * area_ratio * (1 - outlet_ratio)
    if turbulent_factor < laminar_factor
        turbulent_factor = laminar_factor + zero(turbulent_factor)
    end
    loss = smooth_blend(laminar_drop * laminar_factor, pressure_drop * turbulent_factor, zero(laminar_drop),
        laminar_drop, pressure_drop)
    turbulent_pressure = inlet_pressure - velocity^2 / 2 / volume_r * (1 + area_ratio) * (1 - inlet_ratio)
    pressure_r = smooth_blend(average_pressure, turbulent_pressure, zero(laminar_drop), laminar_drop, pressure_drop)

    flow_equation = mass_flow * volume_r / restriction_area - restriction.discharge_coefficient * velocity
    velocity_equation = velocity - (pressure_a - pressure_b) * sqrt(2 * volume_r / loss)
    # 비체적 식을 v_R로 나눠 크기를 1로 맞춘다.
    volume_equation = density_r * two_phase_volume_at(fluid, energy_r, pressure_r) - 1
    enthalpy_r = energy_r + pressure_r * volume_r
    kinetic_energy = velocity^2 / 2
    total_equation = total_enthalpy - enthalpy_r - kinetic_energy
    side_equation_a = energy_a + pressure_a * volume_a - enthalpy_r -
        (1 - (area_ratio * volume_a / volume_r)^2) * kinetic_energy
    side_equation_b = energy_b + pressure_b * volume_b - enthalpy_r -
        (1 - (area_ratio * volume_b / volume_r)^2) * kinetic_energy
    balance_equation = energy_flow_a + energy_flow_b
    convection_a, convection_b = two_phase_two_port_convection(fluid, restriction.area_m2, variables)
    # 식의 차례는 미지수의 차례와 맞춘다.
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (flow_equation, convection_a, convection_b, balance_equation, side_equation_a, side_equation_b, total_equation,
            volume_equation, velocity_equation))
    return nothing
end
