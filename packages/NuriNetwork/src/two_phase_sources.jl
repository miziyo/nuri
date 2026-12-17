# 2상 유체의 압력 원천과 유량 원천을 정의한다.

# 등엔트로피 식 행의 크기를 에너지 행 [J/kg]에 맞추는 기준 온도 [K]다. 해는 바뀌지 않는다.
const TWO_PHASE_ENTROPY_ROW_SCALE_K = 300.0

"""
    two_phase_state_entropy(fluid, u, p), two_phase_state_volume(fluid, u, p)

상태 (u [J/kg], p [Pa])의 비엔트로피 s(ũ(u, p), p) [J/(kg·K)]와 비체적 v(ũ(u, p), p) [m³/kg]다 (선형 외삽).
"""
@inline function two_phase_state_entropy(fluid::TwoPhaseFluid, u, p)
    unorm, _, _ = two_phase_normalized_energy(fluid, u, p)
    return two_phase_bilinear(fluid.unorm, fluid.pressures_Pa, fluid.entropy_J_kgK, unorm, p)
end

@inline function two_phase_state_volume(fluid::TwoPhaseFluid, u, p)
    unorm, _, _ = two_phase_normalized_energy(fluid, u, p)
    return two_phase_specific_volume(fluid, unorm, p)
end

"""
    two_phase_total_enthalpy(fluid, u, p, mass_flow, area_m2)

전엔탈피 ht = u + p v + v |v| (ṁ/S)²/2 [J/kg]다 (v = v(ũ(u, p), p)).
"""
@inline function two_phase_total_enthalpy(fluid::TwoPhaseFluid, u, p, mass_flow, area_m2)
    volume = two_phase_state_volume(fluid, u, p)
    return u + p * volume + volume * abs(volume) * (mass_flow / area_m2)^2 / 2
end

"""
    two_phase_source_equations(fluid, area_a_m2, area_b_m2, isentropic, with_outlet, variables)

원천의 공통 식 (식 1을 뺀 나머지)과 나가는 쪽 비체적 (v_outA, v_outB)을 반환한다.
variables는 (p_A, u_A, p_B, u_B, ṁ, Φ_A, Φ_B, ht_I, u_outA, u_outB, u_inA, u_inB)다 (내부 미지수는 있는 것까지).
- 대류: 포트 A (면적 S_A, 유량 ṁ), 포트 B (면적 S_B, 유량 −ṁ)는 같은 ht_I를 쓴다.
- 나가는 상태: ht(u_outA, p_A, ṁ, S_A) = ht_I, ht(u_outB, p_B, ṁ, S_B) = ht_I.
- 등엔트로피 (`isentropic`): s(u_outB, p_B) = s(u_inA, p_A), s(u_outA, p_A) = s(u_inB, p_B),
  P = ṁ (ht_I − ht(u_inA, p_A, ṁ, S_A)) (ṁ ≥ 0), P = −ṁ (ht_I − ht(u_inB, p_B, ṁ, S_B)) (ṁ < 0).
  아니면 P = 0이다.
- 에너지 균형: Φ_A + Φ_B + P = 0.
식의 순서: 균형, 대류 A, 대류 B, (나가는 상태 A, B), (등엔트로피 둘). 나가는 상태는 `with_outlet`일 때만 있다.
"""
@inline function two_phase_source_equations(fluid, area_a_m2, area_b_m2, isentropic, with_outlet, variables)
    pressure_a = variables[1]
    pressure_b = variables[3]
    mass_flow = variables[5]
    inner_total_enthalpy = variables[8]
    energy_a = two_phase_port_convection(fluid, area_a_m2, pressure_a, variables[2], mass_flow, variables[6],
        inner_total_enthalpy)
    energy_b = two_phase_port_convection(fluid, area_b_m2, pressure_b, variables[4], -mass_flow, variables[7],
        inner_total_enthalpy)
    if !with_outlet
        balance = variables[6] + variables[7]
        return (balance, energy_a, energy_b), zero(mass_flow), zero(mass_flow)
    end
    outlet_energy_a = variables[9]
    outlet_energy_b = variables[10]
    outlet_a = two_phase_total_enthalpy(fluid, outlet_energy_a, pressure_a, mass_flow, area_a_m2) - inner_total_enthalpy
    outlet_b = two_phase_total_enthalpy(fluid, outlet_energy_b, pressure_b, mass_flow, area_b_m2) - inner_total_enthalpy
    outlet_volume_a = two_phase_state_volume(fluid, outlet_energy_a, pressure_a)
    outlet_volume_b = two_phase_state_volume(fluid, outlet_energy_b, pressure_b)
    if !isentropic
        balance = variables[6] + variables[7]
        return (balance, energy_a, energy_b, outlet_a, outlet_b), outlet_volume_a, outlet_volume_b
    end
    inlet_energy_a = variables[11]
    inlet_energy_b = variables[12]
    # s(u_outB, p_B) − s(u_inA, p_A) = 0, s(u_outA, p_A) − s(u_inB, p_B) = 0 (행에 기준 온도를 곱한다).
    entropy_a = (two_phase_state_entropy(fluid, outlet_energy_b, pressure_b) -
        two_phase_state_entropy(fluid, inlet_energy_a, pressure_a)) * TWO_PHASE_ENTROPY_ROW_SCALE_K
    entropy_b = (two_phase_state_entropy(fluid, outlet_energy_a, pressure_a) -
        two_phase_state_entropy(fluid, inlet_energy_b, pressure_b)) * TWO_PHASE_ENTROPY_ROW_SCALE_K
    if mass_flow >= 0
        inlet_total_enthalpy = two_phase_total_enthalpy(fluid, inlet_energy_a, pressure_a, mass_flow, area_a_m2)
        power = mass_flow * (inner_total_enthalpy - inlet_total_enthalpy)
    else
        inlet_total_enthalpy = two_phase_total_enthalpy(fluid, inlet_energy_b, pressure_b, mass_flow, area_b_m2)
        power = -mass_flow * (inner_total_enthalpy - inlet_total_enthalpy)
    end
    balance = variables[6] + variables[7] + power
    return (balance, energy_a, energy_b, outlet_a, outlet_b, entropy_a, entropy_b), outlet_volume_a, outlet_volume_b
end

# 원천의 내부 미지수 수: [ṁ, Φ_A, Φ_B, ht_I], 나가는 상태가 있으면 [u_outA, u_outB], 등엔트로피이면 [u_inA, u_inB].
function two_phase_source_internals(isentropic, with_outlet)
    count = 4
    if with_outlet
        count += 2
    end
    if isentropic
        count += 2
    end
    return count
end

# 내부 미지수의 시작값: ṁ = 0, Φ = 0, 에너지는 대기압의 포화 액체 내부 에너지.
function two_phase_source_start(fluid::TwoPhaseFluid, count)
    liquid_energy = two_phase_saturation_energies(fluid, fluid.atmospheric_pressure_Pa)[1]
    values = [0.0, 0.0, 0.0, liquid_energy]
    for k in 5:count
        push!(values, liquid_energy)
    end
    return values
end

# Newton 보정량 한도: 절점 u, ht_I, 내부 에너지 미지수.
@inline function limit_two_phase_source_step!(step, view, count)
    clip_two_phase_energy_steps!(step, view, 2)
    for k in 4:count
        clip_newton_step!(step, view.internals[k], TWO_PHASE_NEWTON_ENERGY_STEP_J_KG)
    end
    return nothing
end

"""
    evaluate_two_phase_source!(residual, jacobian, component, view, point, count, source_equation)

원천의 식을 조립한다. source_equation(variables, v_outA, v_outB)는 식 1 (압력 차 또는 유량)의 이중수를 반환한다.
"""
@inline function evaluate_two_phase_source!(residual, jacobian, component, view, point, ::Val{count},
        source_equation) where {count}
    fluid = component.fluid
    add_two_phase_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(4), Val(count))
    variables = seed_duals(gas_local_values(point, view, Val(4), Val(count)))
    with_outlet = count > 4
    equations, outlet_volume_a, outlet_volume_b = two_phase_source_equations(fluid, component.area_a_m2,
        component.area_b_m2, component.isentropic, with_outlet, variables)
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (source_equation(variables, outlet_volume_a, outlet_volume_b), equations...))
    return nothing
end

"""
    PressureSource2P(; source_type=:controlled, pressure_differential_Pa=0, power_spec=:isentropic,
        area_A_m2=0.01, area_B_m2=0.01)

포트 사이 압력 차 p_B − p_A = Δp를 정한다. `:constant`는 pressure_differential_Pa, `:controlled`는 입력 u [Pa]다.
A로 들어가는 질량 유량 ṁ은 B에서 나간다. 에너지 균형은 Φ_A + Φ_B + P = 0이다.
`:isentropic`이면 P는 `two_phase_source_equations`의 등엔트로피 일률 (s(u_outB, p_B) = s(u_inA, p_A) 등),
`:none`이면 P = 0이다.
내부 미지수: (1) ṁ, (2) Φ_A, (3) Φ_B, (4) ht_I, 등엔트로피이면 (5) u_outA, (6) u_outB, (7) u_inA, (8) u_inB.
검사: 면적 > 0, 선택값은 정해진 기호.
"""
struct PressureSource2P <: Component
    controlled::Bool
    pressure_differential_Pa::Float64
    isentropic::Bool
    area_a_m2::Float64
    area_b_m2::Float64
    fluid::TwoPhaseFluid
end

function PressureSource2P(; source_type=:controlled, pressure_differential_Pa=0, power_spec=:isentropic,
        area_A_m2=0.01, area_B_m2=0.01)
    source_type = liquid_choice(source_type, :source_type, (:constant, :controlled))
    pressure_differential_Pa = liquid_parameter(pressure_differential_Pa, :pressure_differential_Pa)
    power_spec = liquid_choice(power_spec, :power_spec, (:isentropic, :none))
    area_A_m2 = positive_liquid_parameter(area_A_m2, :area_A_m2)
    area_B_m2 = positive_liquid_parameter(area_B_m2, :area_B_m2)
    return PressureSource2P(source_type === :controlled, pressure_differential_Pa, power_spec === :isentropic,
        area_A_m2, area_B_m2, DEFAULT_TWO_PHASE_FLUID)
end

function with_domain_parameters(component::PressureSource2P, port_parameters)
    return PressureSource2P(component.controlled, component.pressure_differential_Pa, component.isentropic,
        component.area_a_m2, component.area_b_m2, port_parameters[1])
end

two_phase_source_internals(component::PressureSource2P) =
    two_phase_source_internals(component.isentropic, component.isentropic)

port_domains(::PressureSource2P) = TWO_PHASE_TWO_PORTS
port_node_suffixes(::PressureSource2P) = TWO_PHASE_TWO_PORT_SUFFIXES
component_internals(component::PressureSource2P) = two_phase_source_internals(component)
component_inputs(component::PressureSource2P) = component.controlled ? 1 : 0
is_linear(::PressureSource2P) = false
initial_internals(component::PressureSource2P) =
    two_phase_source_start(component.fluid, two_phase_source_internals(component))
limit_newton_step!(component::PressureSource2P, view, p, step) =
    limit_two_phase_source_step!(step, view, two_phase_source_internals(component))

@inline function evaluate!(residual, jacobian, component::PressureSource2P, view, point, mode)
    if component.controlled
        differential_Pa = input(point, view, 1)
    else
        differential_Pa = component.pressure_differential_Pa
    end
    # 식 1: p_B − p_A − Δp = 0.
    source_equation(variables, outlet_volume_a, outlet_volume_b) = variables[3] - variables[1] - differential_Pa
    if component.isentropic
        evaluate_two_phase_source!(residual, jacobian, component, view, point, Val(8), source_equation)
    else
        evaluate_two_phase_source!(residual, jacobian, component, view, point, Val(4), source_equation)
    end
    return nothing
end

"""
    FlowRateSource2P(; source_type=:controlled, flow_type=:mass, mass_flow_kg_s=0, volumetric_flow_m3_s=0,
        power_spec=:isentropic, area_A_m2=0.01, area_B_m2=0.01)

포트 A에서 부품으로 들어가 B로 나가는 질량 유량 ṁ을 정한다. `:mass`는 ṁ = 지정값 [kg/s]다.
`:volumetric`은 부피 유량 V [m³/s]로 V ≥ 0이면 ṁ = V/v_outB, V < 0이면 ṁ = V/v_outA다
(나가는 쪽 상태의 비체적, v_out = v(ũ(u_out, p), p)). `:constant`는 매개변수, `:controlled`는 입력 u를 쓴다.
에너지 균형과 일률은 `PressureSource2P`와 같다.
내부 미지수: (1) ṁ, (2) Φ_A, (3) Φ_B, (4) ht_I, 부피 유량이거나 등엔트로피이면 (5) u_outA, (6) u_outB,
등엔트로피이면 (7) u_inA, (8) u_inB. 검사: 면적 > 0, 선택값은 정해진 기호.
"""
struct FlowRateSource2P <: Component
    controlled::Bool
    volumetric::Bool
    flow_value::Float64
    isentropic::Bool
    area_a_m2::Float64
    area_b_m2::Float64
    fluid::TwoPhaseFluid
end

function FlowRateSource2P(; source_type=:controlled, flow_type=:mass, mass_flow_kg_s=0, volumetric_flow_m3_s=0,
        power_spec=:isentropic, area_A_m2=0.01, area_B_m2=0.01)
    source_type = liquid_choice(source_type, :source_type, (:constant, :controlled))
    flow_type = liquid_choice(flow_type, :flow_type, (:mass, :volumetric))
    mass_flow_kg_s = liquid_parameter(mass_flow_kg_s, :mass_flow_kg_s)
    volumetric_flow_m3_s = liquid_parameter(volumetric_flow_m3_s, :volumetric_flow_m3_s)
    power_spec = liquid_choice(power_spec, :power_spec, (:isentropic, :none))
    area_A_m2 = positive_liquid_parameter(area_A_m2, :area_A_m2)
    area_B_m2 = positive_liquid_parameter(area_B_m2, :area_B_m2)
    volumetric = flow_type === :volumetric
    if volumetric
        flow_value = volumetric_flow_m3_s
    else
        flow_value = mass_flow_kg_s
    end
    return FlowRateSource2P(source_type === :controlled, volumetric, flow_value, power_spec === :isentropic,
        area_A_m2, area_B_m2, DEFAULT_TWO_PHASE_FLUID)
end

function with_domain_parameters(component::FlowRateSource2P, port_parameters)
    return FlowRateSource2P(component.controlled, component.volumetric, component.flow_value, component.isentropic,
        component.area_a_m2, component.area_b_m2, port_parameters[1])
end

two_phase_source_internals(component::FlowRateSource2P) =
    two_phase_source_internals(component.isentropic, component.isentropic || component.volumetric)

port_domains(::FlowRateSource2P) = TWO_PHASE_TWO_PORTS
port_node_suffixes(::FlowRateSource2P) = TWO_PHASE_TWO_PORT_SUFFIXES
component_internals(component::FlowRateSource2P) = two_phase_source_internals(component)
component_inputs(component::FlowRateSource2P) = component.controlled ? 1 : 0
is_linear(::FlowRateSource2P) = false
initial_internals(component::FlowRateSource2P) =
    two_phase_source_start(component.fluid, two_phase_source_internals(component))
limit_newton_step!(component::FlowRateSource2P, view, p, step) =
    limit_two_phase_source_step!(step, view, two_phase_source_internals(component))

@inline function evaluate!(residual, jacobian, component::FlowRateSource2P, view, point, mode)
    if component.controlled
        flow_value = input(point, view, 1)
    else
        flow_value = component.flow_value
    end
    # 식 1: ṁ − 지정 유량 = 0. 부피 유량은 ṁ − V/v_out = 0 (나가는 쪽 비체적).
    function source_equation(variables, outlet_volume_a, outlet_volume_b)
        mass_flow = variables[5]
        if !component.volumetric
            return mass_flow - flow_value
        end
        if flow_value >= 0
            return mass_flow * outlet_volume_b - flow_value
        end
        return mass_flow * outlet_volume_a - flow_value
    end
    count = two_phase_source_internals(component)
    if count == 8
        evaluate_two_phase_source!(residual, jacobian, component, view, point, Val(8), source_equation)
    elseif count == 6
        evaluate_two_phase_source!(residual, jacobian, component, view, point, Val(6), source_equation)
    else
        evaluate_two_phase_source!(residual, jacobian, component, view, point, Val(4), source_equation)
    end
    return nothing
end
