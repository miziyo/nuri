# Simscape Fluids Receiver Accumulator (2P): 액체와 증기 두 영역의 질량·에너지와 공통 압력을 푼다.
# 원본은 .sscp라 식은 공개 문서의 뼈대와 PC Simscape 탐침에서 찾았다 (docs/reports/504d-receiver-accumulator-2p-probe.md).

# 압력 식의 부피 되돌림 계수 [1/s] (탐침에서 V, τ와 무관했다).
const RECEIVER_ACCUMULATOR_RELAXATION_1_S = 10.0
# 영역 에너지 식의 여유 질량 비 (여유 질량 = 1e-4 V/v_sat).
const RECEIVER_ACCUMULATOR_MASS_MARGIN = 1.0e-4
const RECEIVER_ACCUMULATOR_PORTS = (TwoPhase, TwoPhaseEnergy, TwoPhase, TwoPhaseEnergy, TwoPhase, TwoPhaseEnergy,
    TwoPhase, TwoPhaseEnergy, Thermal)
const RECEIVER_ACCUMULATOR_SUFFIXES = ("", TWO_PHASE_ENERGY_SUFFIX, "", TWO_PHASE_ENERGY_SUFFIX, "",
    TWO_PHASE_ENERGY_SUFFIX, "", TWO_PHASE_ENERGY_SUFFIX, "")
# 포트 (AV, AL, BV, BL) 가운데 액체 포트.
const RECEIVER_ACCUMULATOR_LIQUID_PORTS = (false, true, false, true)

"""
    ReceiverAccumulator2P(; volume_m3=1, tank_area_m2=0.5, port_areas_m2=[0.01, 0.01, 0.01, 0.01],
        smoothing_fraction=0.05, vapor_heat_coefficient=20, liquid_heat_coefficient=100, phase_change_time_s=0.1,
        initial_pressure_Pa=101325, fraction_spec=:volume, initial_liquid_fraction=0.5, saturated_init=true,
        energy_spec=:subcooling_superheating, initial_subcooling_K=5, initial_superheating_K=5,
        initial_liquid_temperature_K=368.15, initial_vapor_temperature_K=378.15, initial_liquid_enthalpy_J_kg=4e5,
        initial_vapor_enthalpy_J_kg=2.7e6, initial_liquid_energy_J_kg=4e5, initial_vapor_energy_J_kg=2.7e6)

Receiver Accumulator (2P)다. 포트 순서는 (AV, AV 에너지, AL, AL 에너지, BV, BV 에너지, BL, BL 에너지, H)이고
port_areas_m2도 (AV, AL, BV, BL) 순서다. 출력은 액체 부피 분율 L = z 하나다.
상태 (1) p, (2) M_L, (3) M_V, (4) u_L, (5) u_V. 내부 미지수 ṁ_j, Φ_j (j = AV, AL, BV, BL)와 벽 열유량 Q_H.
네 포트의 압력은 p다. ṁ, Φ, Q_H는 탱크로 들어오면 양이다. h_sL, h_sV, v_sL, v_sV는 p의 포화값, Δh = h_sV − h_sL.
- 영역 물성: v_L = v(min(ũ_L, 0), p), v_V = v(max(ũ_V, 1), p), T_L = T(ũ_L, p), T_V = T(ũ_V, p) (자르지 않음),
  h = u + p v, z = M_L v_L/(M_L v_L + M_V v_V).
- 매끈 함수 s(ξ) = 3ξ² − 2ξ³ (ξ ∈ [0, 1]), λ_L = s(z/z_s), λ_V = s((1 − z)/z_s).
- 열: S_s = 2 √(π S_c) V/S_c, A_L = (λ_L + 1 − λ_V) S_c + z S_s, A_V = (λ_V + 1 − λ_L) S_c + (1 − z) S_s,
  Q_LV = λ_L λ_V S_c (T_V − T_L)/(1/α_L + 1/α_V), Q_L = A_L α_L (T_H − T_L) + Q_LV, Q_V = A_V α_V (T_H − T_V) − Q_LV.
- 상변화: ṁ_vap = M_L max(h_L − h_sL, 0)/(Δh τ), ṁ_con = M_V max(h_sV − h_V, 0)/(Δh τ).
- 포트 유입 (ṁ > 0): x = clamp(ũ(u_절점, p), 0, 1). 액체 (1 − x) ṁ, (1 − x)(Φ − ṁ x Δh), 증기 x ṁ, x (Φ + ṁ (1 − x) Δh).
- 포트 유출: 액체 몫 w (L 포트 λ_L, V 포트 1 − λ_V). h_out,L = min(h_L, h_sL) + (ṁ v_L/A_j)²/2,
  h_out,V = max(h_V, h_sV) + (ṁ v_V/A_j)²/2, ht_I = w h_out,L + (1 − w) h_out,V (포트 대류의 안쪽 전엔탈피).
  액체 w ṁ, w (ṁ h_out,L + e), 증기 (1 − w) ṁ, (1 − w)(ṁ h_out,V + e), e = Φ − ṁ ht_I (추정: 작은 유출에서 탐침과 수 W 다름).
- 질량: dM_L/dt = Σ액체 + ṁ_con − ṁ_vap, dM_V/dt = Σ증기 − ṁ_con + ṁ_vap.
- 에너지: (M_L + 1e-4 V/v_sL) du_L/dt + u_L dM_L/dt = ΣΦ_L + ṁ_con h_sL − ṁ_vap h_sV + Q_L (증기도 같은 꼴).
- 압력: K_p dp/dt + K_u (E − u_m S)/M = g S/M + 10 (g − 1), g = (M_L v_L + M_V v_V)/V, S = Σṁ, E = Q_H + ΣΦ,
  u_m = (M_L u_L + M_V u_V)/M, K_p = (M_L v_L ρ_p,L + M_V v_V ρ_p,V)/M, K_u도 같은 꼴 (ρ_u). 액체 기울기는 액체 표
  (ũ ≤ 0으로 자름), 증기는 증기 표 (ũ ≥ 1).
시작값: fraction_spec `:volume`이면 z = f, `:mass`이면 M_L/M = f (M = V/(f v_L + (1 − f) v_V)). saturated_init이면
u는 포화값, 아니면 energy_spec (`:subcooling_superheating`, `:temperature`, `:enthalpy`, `:internal_energy`)로 정한다.
검사: 부피, 면적, 열전달 계수, τ > 0, 0 < z_s ≤ 1, 0 ≤ f ≤ 1. 액체 분율·임계 압력 검사 옵션은 없다.
"""
struct ReceiverAccumulator2P <: Component
    volume_m3::Float64
    tank_area_m2::Float64
    port_areas_m2::NTuple{4, Float64}
    smoothing_fraction::Float64
    vapor_heat_coefficient::Float64
    liquid_heat_coefficient::Float64
    phase_change_time_s::Float64
    initial_pressure_Pa::Float64
    mass_fraction_init::Bool
    initial_liquid_fraction::Float64
    liquid_energy_spec::Symbol
    liquid_energy_value::Float64
    vapor_energy_spec::Symbol
    vapor_energy_value::Float64
    fluid::TwoPhaseFluid
end

function ReceiverAccumulator2P(; volume_m3=1, tank_area_m2=0.5, port_areas_m2=[0.01, 0.01, 0.01, 0.01],
        smoothing_fraction=0.05, vapor_heat_coefficient=20, liquid_heat_coefficient=100, phase_change_time_s=0.1,
        initial_pressure_Pa=101325, fraction_spec=:volume, initial_liquid_fraction=0.5, saturated_init=true,
        energy_spec=:subcooling_superheating, initial_subcooling_K=5, initial_superheating_K=5,
        initial_liquid_temperature_K=368.15, initial_vapor_temperature_K=378.15, initial_liquid_enthalpy_J_kg=4e5,
        initial_vapor_enthalpy_J_kg=2.7e6, initial_liquid_energy_J_kg=4e5, initial_vapor_energy_J_kg=2.7e6)
    volume_m3 = positive_liquid_parameter(volume_m3, :volume_m3)
    tank_area_m2 = positive_liquid_parameter(tank_area_m2, :tank_area_m2)
    if length(port_areas_m2) != 4
        throw(ArgumentError("port_areas_m2 must have four entries (AV, AL, BV, BL)"))
    end
    areas = ntuple(k -> positive_liquid_parameter(port_areas_m2[k], :port_areas_m2), 4)
    smoothing_fraction = positive_liquid_parameter(smoothing_fraction, :smoothing_fraction)
    if smoothing_fraction > 1
        throw(ArgumentError("smoothing_fraction must not exceed 1"))
    end
    vapor_heat_coefficient = positive_liquid_parameter(vapor_heat_coefficient, :vapor_heat_coefficient)
    liquid_heat_coefficient = positive_liquid_parameter(liquid_heat_coefficient, :liquid_heat_coefficient)
    phase_change_time_s = positive_liquid_parameter(phase_change_time_s, :phase_change_time_s)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    fraction_spec = liquid_choice(fraction_spec, :fraction_spec, (:volume, :mass))
    initial_liquid_fraction = two_phase_fraction_parameter(initial_liquid_fraction, :initial_liquid_fraction)
    energy_spec = liquid_choice(energy_spec, :energy_spec, (:subcooling_superheating, :temperature, :enthalpy,
        :internal_energy))
    if liquid_flag(saturated_init, :saturated_init)
        liquid_spec = :quality
        liquid_value = 0.0
        vapor_spec = :quality
        vapor_value = 1.0
    elseif energy_spec === :subcooling_superheating
        liquid_spec = :subcooling
        liquid_value = liquid_parameter(initial_subcooling_K, :initial_subcooling_K)
        vapor_spec = :superheating
        vapor_value = liquid_parameter(initial_superheating_K, :initial_superheating_K)
    elseif energy_spec === :temperature
        liquid_spec = :temperature
        liquid_value = positive_liquid_parameter(initial_liquid_temperature_K, :initial_liquid_temperature_K)
        vapor_spec = :temperature
        vapor_value = positive_liquid_parameter(initial_vapor_temperature_K, :initial_vapor_temperature_K)
    elseif energy_spec === :enthalpy
        liquid_spec = :enthalpy
        liquid_value = liquid_parameter(initial_liquid_enthalpy_J_kg, :initial_liquid_enthalpy_J_kg)
        vapor_spec = :enthalpy
        vapor_value = liquid_parameter(initial_vapor_enthalpy_J_kg, :initial_vapor_enthalpy_J_kg)
    else
        liquid_spec = :internal_energy
        liquid_value = liquid_parameter(initial_liquid_energy_J_kg, :initial_liquid_energy_J_kg)
        vapor_spec = :internal_energy
        vapor_value = liquid_parameter(initial_vapor_energy_J_kg, :initial_vapor_energy_J_kg)
    end
    return ReceiverAccumulator2P(volume_m3, tank_area_m2, areas, smoothing_fraction, vapor_heat_coefficient,
        liquid_heat_coefficient, phase_change_time_s, initial_pressure_Pa, fraction_spec === :mass,
        initial_liquid_fraction, liquid_spec, liquid_value, vapor_spec, vapor_value, DEFAULT_TWO_PHASE_FLUID)
end

function with_domain_parameters(component::ReceiverAccumulator2P, port_parameters)
    return ReceiverAccumulator2P(component.volume_m3, component.tank_area_m2, component.port_areas_m2,
        component.smoothing_fraction, component.vapor_heat_coefficient, component.liquid_heat_coefficient,
        component.phase_change_time_s, component.initial_pressure_Pa, component.mass_fraction_init,
        component.initial_liquid_fraction, component.liquid_energy_spec, component.liquid_energy_value,
        component.vapor_energy_spec, component.vapor_energy_value, port_parameters[1])
end

port_domains(::ReceiverAccumulator2P) = RECEIVER_ACCUMULATOR_PORTS
port_node_suffixes(::ReceiverAccumulator2P) = RECEIVER_ACCUMULATOR_SUFFIXES
component_states(::ReceiverAccumulator2P) = 5
component_internals(::ReceiverAccumulator2P) = 9
component_outputs(::ReceiverAccumulator2P) = 1
has_state_dependent_coefficients(::ReceiverAccumulator2P) = true
is_linear(::ReceiverAccumulator2P) = false
limit_newton_step!(::ReceiverAccumulator2P, view, p, step) = clip_two_phase_energy_steps!(step, view, 4)

function initial_states(component::ReceiverAccumulator2P)
    fluid = component.fluid
    pressure_Pa = component.initial_pressure_Pa
    liquid_energy = two_phase_reservoir_energy(fluid, pressure_Pa, component.liquid_energy_spec,
        component.liquid_energy_value)
    vapor_energy = two_phase_reservoir_energy(fluid, pressure_Pa, component.vapor_energy_spec,
        component.vapor_energy_value)
    zone = receiver_accumulator_zone(component, pressure_Pa, 1.0, 1.0, liquid_energy, vapor_energy)
    fraction = component.initial_liquid_fraction
    volume_m3 = component.volume_m3
    if component.mass_fraction_init
        total_mass = volume_m3 / (fraction * zone.liquid_volume + (1 - fraction) * zone.vapor_volume)
        liquid_mass = fraction * total_mass
        vapor_mass = (1 - fraction) * total_mass
    else
        liquid_mass = fraction * volume_m3 / zone.liquid_volume
        vapor_mass = (1 - fraction) * volume_m3 / zone.vapor_volume
    end
    return [pressure_Pa, liquid_mass, vapor_mass, liquid_energy, vapor_energy]
end

# 매끈 계단 s(ξ) = 3ξ² − 2ξ³ (ξ는 [0, 1]로 자름).
@inline function receiver_accumulator_step(x)
    clamped = clamp(x, 0.0, 1.0)
    return clamped^2 * (3 - 2 * clamped)
end

"""
    receiver_accumulator_zone(component, p, liquid_mass, vapor_mass, liquid_energy, vapor_energy)

두 영역의 물성 (NamedTuple)이다: 비체적, 엔탈피, 온도, 포화값, 부피 분율 z, λ_L, λ_V, ũ_L, ũ_V.
"""
function receiver_accumulator_zone(component::ReceiverAccumulator2P, p, liquid_mass, vapor_mass, liquid_energy,
        vapor_energy)
    fluid = component.fluid
    liquid_unorm, saturated_liquid_energy, saturated_vapor_energy = two_phase_normalized_energy(fluid, liquid_energy, p)
    vapor_unorm, _, _ = two_phase_normalized_energy(fluid, vapor_energy, p)
    saturated_liquid_volume = two_phase_specific_volume(fluid, 0.0, p)
    saturated_vapor_volume = two_phase_specific_volume(fluid, 1.0, p)
    liquid_volume = two_phase_specific_volume(fluid, min(liquid_unorm, 0.0), p)
    vapor_volume = two_phase_specific_volume(fluid, max(vapor_unorm, 1.0), p)
    liquid_fraction = liquid_mass * liquid_volume / (liquid_mass * liquid_volume + vapor_mass * vapor_volume)
    smoothing = component.smoothing_fraction
    return (liquid_unorm=liquid_unorm, vapor_unorm=vapor_unorm, liquid_volume=liquid_volume, vapor_volume=vapor_volume,
        liquid_enthalpy=liquid_energy + p * liquid_volume, vapor_enthalpy=vapor_energy + p * vapor_volume,
        liquid_temperature=two_phase_temperature(fluid, liquid_unorm, p),
        vapor_temperature=two_phase_temperature(fluid, vapor_unorm, p),
        saturated_liquid_volume=saturated_liquid_volume, saturated_vapor_volume=saturated_vapor_volume,
        saturated_liquid_enthalpy=saturated_liquid_energy + p * saturated_liquid_volume,
        saturated_vapor_enthalpy=saturated_vapor_energy + p * saturated_vapor_volume,
        liquid_fraction=liquid_fraction, liquid_weight=receiver_accumulator_step(liquid_fraction / smoothing),
        vapor_weight=receiver_accumulator_step((1 - liquid_fraction) / smoothing))
end

# 포트 k (1 AV, 2 AL, 3 BV, 4 BL)의 유출 액체 몫 w와 영역별 나가는 전엔탈피 (h_out,L, h_out,V)다.
@inline function receiver_accumulator_outflow(component::ReceiverAccumulator2P, zone, k, mass_flow)
    area_m2 = component.port_areas_m2[k]
    if RECEIVER_ACCUMULATOR_LIQUID_PORTS[k]
        weight = zone.liquid_weight
    else
        weight = 1 - zone.vapor_weight
    end
    liquid_enthalpy = min(zone.liquid_enthalpy, zone.saturated_liquid_enthalpy) +
        (mass_flow * zone.liquid_volume / area_m2)^2 / 2
    vapor_enthalpy = max(zone.vapor_enthalpy, zone.saturated_vapor_enthalpy) +
        (mass_flow * zone.vapor_volume / area_m2)^2 / 2
    return weight, liquid_enthalpy, vapor_enthalpy
end

# 벽 열 (Q_L, Q_V)이다.
@inline function receiver_accumulator_heat(component::ReceiverAccumulator2P, zone, wall_temperature)
    tank_area = component.tank_area_m2
    side_area = 2 * sqrt(π * tank_area) * component.volume_m3 / tank_area
    liquid_weight = zone.liquid_weight
    vapor_weight = zone.vapor_weight
    liquid_area = (liquid_weight + 1 - vapor_weight) * tank_area + zone.liquid_fraction * side_area
    vapor_area = (vapor_weight + 1 - liquid_weight) * tank_area + (1 - zone.liquid_fraction) * side_area
    liquid_coefficient = component.liquid_heat_coefficient
    vapor_coefficient = component.vapor_heat_coefficient
    interface_coefficient = 1 / (1 / liquid_coefficient + 1 / vapor_coefficient)
    interface_heat = liquid_weight * vapor_weight * tank_area * interface_coefficient *
        (zone.vapor_temperature - zone.liquid_temperature)
    liquid_heat = liquid_area * liquid_coefficient * (wall_temperature - zone.liquid_temperature) + interface_heat
    vapor_heat = vapor_area * vapor_coefficient * (wall_temperature - zone.vapor_temperature) - interface_heat
    wall_conductance = liquid_area * liquid_coefficient + vapor_area * vapor_coefficient
    return liquid_heat, vapor_heat, wall_conductance
end

"""
    receiver_accumulator_rates(component, states, mass_flows, energy_flows, port_energies, wall_temperature)

상태 미분 (dp/dt, dM_L/dt, dM_V/dt, du_L/dt, du_V/dt)와 Q_H [W], 증발 − 응축 [kg/s], z다.
states = (p, M_L, M_V, u_L, u_V), 나머지 셋은 포트 (AV, AL, BV, BL)의 ṁ, Φ, 절점 u다.
"""
function receiver_accumulator_rates(component::ReceiverAccumulator2P, states, mass_flows, energy_flows, port_energies,
        wall_temperature)
    fluid = component.fluid
    p, liquid_mass, vapor_mass, liquid_energy, vapor_energy = states
    zone = receiver_accumulator_zone(component, p, liquid_mass, vapor_mass, liquid_energy, vapor_energy)
    latent = zone.saturated_vapor_enthalpy - zone.saturated_liquid_enthalpy
    liquid_heat, vapor_heat, _ = receiver_accumulator_heat(component, zone, wall_temperature)
    time_constant = component.phase_change_time_s
    evaporation = liquid_mass * max(zone.liquid_enthalpy - zone.saturated_liquid_enthalpy, 0.0) /
        (latent * time_constant)
    condensation = vapor_mass * max(zone.saturated_vapor_enthalpy - zone.vapor_enthalpy, 0.0) /
        (latent * time_constant)

    liquid_inflow = 0.0
    vapor_inflow = 0.0
    liquid_energy_inflow = 0.0
    vapor_energy_inflow = 0.0
    for k in 1:4
        mass_flow = mass_flows[k]
        energy_flow = energy_flows[k]
        if mass_flow > 0
            unorm, _, _ = two_phase_normalized_energy(fluid, port_energies[k], p)
            quality = clamp(unorm, 0.0, 1.0)
            liquid_inflow += (1 - quality) * mass_flow
            vapor_inflow += quality * mass_flow
            liquid_energy_inflow += (1 - quality) * (energy_flow - mass_flow * quality * latent)
            vapor_energy_inflow += quality * (energy_flow + mass_flow * (1 - quality) * latent)
        else
            weight, liquid_enthalpy, vapor_enthalpy = receiver_accumulator_outflow(component, zone, k, mass_flow)
            excess = energy_flow - mass_flow * (weight * liquid_enthalpy + (1 - weight) * vapor_enthalpy)
            liquid_inflow += weight * mass_flow
            vapor_inflow += (1 - weight) * mass_flow
            liquid_energy_inflow += weight * (mass_flow * liquid_enthalpy + excess)
            vapor_energy_inflow += (1 - weight) * (mass_flow * vapor_enthalpy + excess)
        end
    end
    liquid_rate = liquid_inflow + condensation - evaporation
    vapor_rate = vapor_inflow - condensation + evaporation
    margin = RECEIVER_ACCUMULATOR_MASS_MARGIN * component.volume_m3
    liquid_energy_rate = (liquid_energy_inflow + condensation * zone.saturated_liquid_enthalpy -
        evaporation * zone.saturated_vapor_enthalpy + liquid_heat - liquid_energy * liquid_rate) /
        (liquid_mass + margin / zone.saturated_liquid_volume)
    vapor_energy_rate = (vapor_energy_inflow - condensation * zone.saturated_liquid_enthalpy +
        evaporation * zone.saturated_vapor_enthalpy + vapor_heat - vapor_energy * vapor_rate) /
        (vapor_mass + margin / zone.saturated_vapor_volume)

    # 압력: 혼합물 하나로 본 밀도 식과 부피 되돌림 항.
    total_mass = liquid_mass + vapor_mass
    mean_energy = (liquid_mass * liquid_energy + vapor_mass * vapor_energy) / total_mass
    liquid_space = liquid_mass * zone.liquid_volume
    vapor_space = vapor_mass * zone.vapor_volume
    filled = (liquid_space + vapor_space) / component.volume_m3
    mass_inflow = sum(mass_flows)
    wall_heat = liquid_heat + vapor_heat
    energy_inflow = wall_heat + sum(energy_flows)
    pressures = fluid.pressures_Pa
    liquid_unorm = min(zone.liquid_unorm, 0.0)
    vapor_unorm = max(zone.vapor_unorm, 1.0)
    liquid_pressure_slope = two_phase_bilinear(fluid.unorm_liquid, pressures, fluid.density_pressure_liquid,
        liquid_unorm, p)
    liquid_energy_slope = two_phase_bilinear(fluid.unorm_liquid, pressures, fluid.density_energy_liquid, liquid_unorm,
        p)
    vapor_pressure_slope = two_phase_bilinear(fluid.unorm_vapor, pressures, fluid.density_pressure_vapor, vapor_unorm, p)
    vapor_energy_slope = two_phase_bilinear(fluid.unorm_vapor, pressures, fluid.density_energy_vapor, vapor_unorm, p)
    pressure_coefficient = (liquid_space * liquid_pressure_slope + vapor_space * vapor_pressure_slope) / total_mass
    energy_coefficient = (liquid_space * liquid_energy_slope + vapor_space * vapor_energy_slope) / total_mass
    pressure_rate = (filled * mass_inflow / total_mass + RECEIVER_ACCUMULATOR_RELAXATION_1_S * (filled - 1) -
        energy_coefficient * (energy_inflow - mean_energy * mass_inflow) / total_mass) / pressure_coefficient
    rates = (pressure_rate, liquid_rate, vapor_rate, liquid_energy_rate, vapor_energy_rate)
    return rates, wall_heat, evaporation - condensation, zone.liquid_fraction
end

# 상태 벡터에서 (p, M_L, M_V, u_L, u_V)를 읽는다.
@inline receiver_accumulator_states(point, view) = ntuple(k -> state(point, view, k), 5)

@inline function evaluate!(residual, jacobian, component::ReceiverAccumulator2P, view, point, mode)
    fluid = component.fluid
    states = receiver_accumulator_states(point, view)
    tank_pressure = states[1]
    zone = receiver_accumulator_zone(component, states...)
    internals = view.internals
    for k in 1:4
        mass_port = 2 * k - 1
        energy_port = 2 * k
        flow_column = internals[2 * k - 1]
        energy_column = internals[2 * k]
        columns = (port_node(view, mass_port), port_node(view, energy_port), flow_column, energy_column)
        values = (across(point, view, mass_port), across(point, view, energy_port), point.z[flow_column],
            point.z[energy_column])
        pressure, energy, mass_flow, energy_flow = seed_duals(values)

        add_flow!(residual, view, mass_port, mass_flow.value)
        add_flow!(residual, view, energy_port, energy_flow.value)
        add_jacobian!(jacobian, port_node(view, mass_port), flow_column, 1.0)
        add_jacobian!(jacobian, port_node(view, energy_port), energy_column, 1.0)

        weight, liquid_enthalpy, vapor_enthalpy = receiver_accumulator_outflow(component, zone, k, mass_flow)
        inner_total_enthalpy = weight * liquid_enthalpy + (1 - weight) * vapor_enthalpy
        pressure_equation = pressure - tank_pressure
        energy_equation = two_phase_port_convection(fluid, component.port_areas_m2[k], pressure, energy, mass_flow,
            energy_flow, inner_total_enthalpy)
        stamp_dual_rows!(residual, jacobian, (flow_column, energy_column), columns,
            (pressure_equation, energy_equation))
    end
    # 벽 H: Q_H = Q_L + Q_V (Q_LV는 지워진다).
    heat_port = 9
    heat_column = internals[9]
    wall_temperature = across(point, view, heat_port)
    liquid_heat, vapor_heat, wall_conductance = receiver_accumulator_heat(component, zone, wall_temperature)
    add_flow!(residual, view, heat_port, point.z[heat_column])
    add_jacobian!(jacobian, port_node(view, heat_port), heat_column, 1.0)
    residual[heat_column] += point.z[heat_column] - liquid_heat - vapor_heat
    add_jacobian!(jacobian, heat_column, heat_column, 1.0)
    add_jacobian!(jacobian, heat_column, port_node(view, heat_port), -wall_conductance)
    return nothing
end

@inline function state_derivatives!(dx, component::ReceiverAccumulator2P, view, point, mode)
    internals = view.internals
    mass_flows = ntuple(k -> point.z[internals[2 * k - 1]], 4)
    energy_flows = ntuple(k -> point.z[internals[2 * k]], 4)
    port_energies = ntuple(k -> across(point, view, 2 * k), 4)
    rates, _, _, _ = receiver_accumulator_rates(component, receiver_accumulator_states(point, view), mass_flows,
        energy_flows, port_energies, across(point, view, 9))
    for k in 1:5
        dx[view.states[k]] = rates[k]
    end
    return nothing
end

@inline function component_outputs!(y, component::ReceiverAccumulator2P, view, point, mode)
    zone = receiver_accumulator_zone(component, receiver_accumulator_states(point, view)...)
    y[view.outputs[1]] = zone.liquid_fraction
    return nothing
end
