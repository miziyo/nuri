# 2상 유체의 포트 대류, 저장조, 막음, 유동 저항, 국부 조임과 체적실 방정식을 조립한다.
# 2상 유체 포트 하나는 질량 쪽 포트 (압력 p, 질량 유량 ṁ)와 에너지 쪽 포트 (내부 에너지 u, 에너지 유량 Φ) 두 개다.
# 포트로 들어가는 ṁ [kg/s]와 Φ [W]는 절점에서 부품 안으로 들어가는 방향이 양이다.
# 두 포트 부품의 포트 순서는 (A 질량, A 에너지, B 질량, B 에너지)다. 식의 편미분은 이중수 (`LocalDual`)로 계산한다.

const TWO_PHASE_PORT = (TwoPhase, TwoPhaseEnergy)
const TWO_PHASE_PORT_SUFFIXES = ("", TWO_PHASE_ENERGY_SUFFIX)
const TWO_PHASE_TWO_PORTS = (TwoPhase, TwoPhaseEnergy, TwoPhase, TwoPhaseEnergy)
const TWO_PHASE_TWO_PORT_SUFFIXES = ("", TWO_PHASE_ENERGY_SUFFIX, "", TWO_PHASE_ENERGY_SUFFIX)

# Newton 한 걸음의 내부 에너지 보정량 한도 [J/kg]. 해는 바뀌지 않는다.
const TWO_PHASE_NEWTON_ENERGY_STEP_J_KG = 2.0e5

"""
    two_phase_port_convection(fluid, area_m2, p, u_node, mass_flow, energy_flow, inner_total_enthalpy)

포트 하나의 대류 식 잔차 [W]다 (Simscape `port_convection`).
들어오는 흐름의 상태는 절점 (p, u)다: ũ_in = ũ(u, p), v_in = v(ũ_in, p),
ht_in = u + p v_in + v_in |v_in| (ṁ/S)²/2. M = √(ṁ² + 4G²) (2G는 `two_phase_reversal_flow`)일 때
Φ − (M + ṁ)/2 ht_in + (M − ṁ)/2 ht_I = 0이다. 나가는 흐름은 부품 안의 전엔탈피 ht_I [J/kg]를 나른다.
"""
@inline function two_phase_port_convection(fluid, area_m2, p, u_node, mass_flow, energy_flow, inner_total_enthalpy)
    unorm_in, _, _ = two_phase_normalized_energy(fluid, u_node, p)
    volume_in = two_phase_specific_volume(fluid, unorm_in, p)
    inflow_total_enthalpy = u_node + p * volume_in + volume_in * abs(volume_in) * (mass_flow / area_m2)^2 / 2
    reversal_flow = two_phase_reversal_flow(fluid, area_m2, p)
    magnitude = sqrt(mass_flow^2 + reversal_flow^2)
    inflow = (magnitude + mass_flow) / 2
    outflow = (magnitude - mass_flow) / 2
    return energy_flow - inflow * inflow_total_enthalpy + outflow * inner_total_enthalpy
end

# 짝수 번째 포트 (에너지 절점)의 내부 에너지 보정량을 자른다.
@inline function clip_two_phase_energy_steps!(step, view, port_count)
    for k in 1:port_count
        clip_newton_step!(step, port_node(view, 2k), TWO_PHASE_NEWTON_ENERGY_STEP_J_KG)
    end
    return nothing
end

"""
    add_two_phase_two_port_flows!(residual, jacobian, view, point)

두 포트 부품의 절점 보존식에 ṁ_A = ṁ, ṁ_B = −ṁ, Φ_A, Φ_B를 더한다.
내부 미지수 (1) ṁ, (2) Φ_A, (3) Φ_B를 쓴다.
"""
@inline add_two_phase_two_port_flows!(residual, jacobian, view, point) =
    add_gas_two_port_flows!(residual, jacobian, view, point)

# 두 포트 부품 내부 미지수 [ṁ, Φ_A, Φ_B, ht_I]의 시작값. ht_I는 대기압의 포화 액체 엔탈피 정도다.
two_phase_two_port_start(fluid::TwoPhaseFluid) = [0.0, 0.0, 0.0, two_phase_saturation_energies(fluid,
    fluid.atmospheric_pressure_Pa)[1]]

# 두 포트 부품의 Newton 보정량 한도: 절점 u와 ht_I.
@inline function limit_two_phase_two_port_step!(step, view)
    clip_two_phase_energy_steps!(step, view, 2)
    clip_newton_step!(step, view.internals[4], TWO_PHASE_NEWTON_ENERGY_STEP_J_KG)
    return nothing
end

"""
    two_phase_two_port_convection(fluid, area_m2, variables)

두 포트 부품의 대류 식 두 개 (A, B)다. variables는 (p_A, u_A, p_B, u_B, ṁ, Φ_A, Φ_B, ht_I)다.
B로 들어가는 유량은 −ṁ이다. 두 포트는 같은 ht_I를 쓴다 (부품 안에서 전엔탈피가 보존된다).
"""
@inline function two_phase_two_port_convection(fluid, area_m2, variables)
    energy_a = two_phase_port_convection(fluid, area_m2, variables[1], variables[2], variables[5], variables[6],
        variables[8])
    energy_b = two_phase_port_convection(fluid, area_m2, variables[3], variables[4], -variables[5], variables[7],
        variables[8])
    return energy_a, energy_b
end

"""
    Reservoir2P(; pressure_spec=:atmospheric, reservoir_pressure_Pa=101325, energy_spec=:temperature,
        reservoir_temperature_K=293.15, reservoir_quality=0.5, reservoir_void_fraction=0.5,
        reservoir_enthalpy_J_kg=1.5e6, reservoir_internal_energy_J_kg=1.5e6, reservoir_subcooling_K=5,
        reservoir_superheating_K=5, area_m2=0.01)

포트 A의 압력을 저장조 압력으로 정한다: p_A = p_I. p_I는 `:atmospheric`이면 p_atm, `:specified`이면
reservoir_pressure_Pa이고 [p_min, p_max]로 자른다 (건도, 기공률, 과냉, 과열 지정은 [p_min, min(p_crit, p_max)]).
저장조 내부 에너지 u_I는 상수다 (Simscape 식을 압력 p_I에서 미리 푼다):
- `:temperature`: `two_phase_initial_energy(:temperature)`,
- `:quality`: u_I = x u_sat,v + (1 − x) u_sat,l (x는 [0, 1]로 자름),
- `:void_fraction`: x = α v_l/(α v_l + (1 − α) v_v) (v_l = v(0, p), v_v = v(1, p)),
- `:enthalpy`: u_I = clamp(h − p_I v(ũ(u_I), p_I), u_min, u_max) (이분법),
- `:internal_energy`: u_I = clamp(u, u_min, u_max),
- `:subcooling`: T_sat,l(p) − T_l(ũ, p) = clamp(ΔT, 0, T_sat,l − T_min) (액체 표에서 ũ를 찾는다),
- `:superheating`: T_v(ũ, p) − T_sat,v(p) = clamp(ΔT, 0, T_max − T_sat,v).
나가는 흐름의 전엔탈피는 ht_I = u_I + p_I v_I + (v_I ṁ/S)²/2다 (v_I = v(ũ(u_I), p_I)).
압력·에너지 입력과 응축·증발 온도 지정은 옵션 목록에 있다.
내부 미지수: (1) ṁ_A, (2) Φ_A. 검사: 지정 압력, 면적 > 0.
"""
struct Reservoir2P <: Component
    pressure_spec::Symbol
    reservoir_pressure_Pa::Float64
    energy_spec::Symbol
    energy_value::Float64
    area_m2::Float64
    fluid::TwoPhaseFluid
    pressure_Pa::Float64
    internal_energy_J_kg::Float64
end

const TWO_PHASE_RESERVOIR_ENERGY_SPECS = (:temperature, :quality, :void_fraction, :enthalpy, :internal_energy,
    :subcooling, :superheating)

function Reservoir2P(; pressure_spec=:atmospheric, reservoir_pressure_Pa=101325, energy_spec=:temperature,
        reservoir_temperature_K=293.15, reservoir_quality=0.5, reservoir_void_fraction=0.5,
        reservoir_enthalpy_J_kg=1.5e6, reservoir_internal_energy_J_kg=1.5e6, reservoir_subcooling_K=5,
        reservoir_superheating_K=5, area_m2=0.01)
    pressure_spec = liquid_choice(pressure_spec, :pressure_spec, (:atmospheric, :specified))
    reservoir_pressure_Pa = positive_liquid_parameter(reservoir_pressure_Pa, :reservoir_pressure_Pa)
    energy_spec = liquid_choice(energy_spec, :energy_spec, TWO_PHASE_RESERVOIR_ENERGY_SPECS)
    if energy_spec === :temperature
        energy_value = positive_liquid_parameter(reservoir_temperature_K, :reservoir_temperature_K)
    elseif energy_spec === :quality
        energy_value = liquid_parameter(reservoir_quality, :reservoir_quality)
    elseif energy_spec === :void_fraction
        energy_value = liquid_parameter(reservoir_void_fraction, :reservoir_void_fraction)
    elseif energy_spec === :enthalpy
        energy_value = liquid_parameter(reservoir_enthalpy_J_kg, :reservoir_enthalpy_J_kg)
    elseif energy_spec === :internal_energy
        energy_value = liquid_parameter(reservoir_internal_energy_J_kg, :reservoir_internal_energy_J_kg)
    elseif energy_spec === :subcooling
        energy_value = liquid_parameter(reservoir_subcooling_K, :reservoir_subcooling_K)
    else
        energy_value = liquid_parameter(reservoir_superheating_K, :reservoir_superheating_K)
    end
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    return two_phase_reservoir(pressure_spec, reservoir_pressure_Pa, energy_spec, energy_value, area_m2,
        DEFAULT_TWO_PHASE_FLUID)
end

# 물성이 정해지면 저장조의 압력과 내부 에너지를 미리 계산한다.
function two_phase_reservoir(pressure_spec, reservoir_pressure_Pa, energy_spec, energy_value, area_m2, fluid)
    if pressure_spec === :atmospheric
        pressure_Pa = fluid.atmospheric_pressure_Pa
    else
        pressure_Pa = reservoir_pressure_Pa
    end
    upper_pressure_Pa = fluid.maximum_pressure_Pa
    if energy_spec in (:quality, :void_fraction, :subcooling, :superheating)
        upper_pressure_Pa = min(fluid.critical_pressure_Pa, fluid.maximum_pressure_Pa)
    end
    pressure_Pa = clamp(pressure_Pa, fluid.minimum_pressure_Pa, upper_pressure_Pa)
    internal_energy_J_kg = two_phase_reservoir_energy(fluid, pressure_Pa, energy_spec, energy_value)
    return Reservoir2P(pressure_spec, reservoir_pressure_Pa, energy_spec, energy_value, area_m2, fluid, pressure_Pa,
        internal_energy_J_kg)
end

function with_domain_parameters(component::Reservoir2P, port_parameters)
    return two_phase_reservoir(component.pressure_spec, component.reservoir_pressure_Pa, component.energy_spec,
        component.energy_value, component.area_m2, port_parameters[1])
end

"""
    two_phase_reservoir_energy(fluid, p, energy_spec, value)

`Reservoir2P`의 상수 내부 에너지 u_I [J/kg]를 압력 p에서 계산한다 (`Reservoir2P` 설명의 식).
"""
function two_phase_reservoir_energy(fluid::TwoPhaseFluid, p, energy_spec, value)
    u_min = fluid.minimum_internal_energy_J_kg
    u_max = fluid.maximum_internal_energy_J_kg
    liquid_energy, vapor_energy = two_phase_saturation_energies(fluid, p)
    if energy_spec === :temperature
        return two_phase_initial_energy(fluid, p, :temperature, value)
    elseif energy_spec === :quality
        quality = clamp(value, 0.0, 1.0)
        return quality * vapor_energy + (1 - quality) * liquid_energy
    elseif energy_spec === :void_fraction
        void_fraction = clamp(value, 0.0, 1.0)
        liquid_volume = two_phase_specific_volume(fluid, 0.0, p)
        vapor_volume = two_phase_specific_volume(fluid, 1.0, p)
        quality = void_fraction * liquid_volume / (void_fraction * liquid_volume + (1 - void_fraction) * vapor_volume)
        return quality * vapor_energy + (1 - quality) * liquid_energy
    elseif energy_spec === :internal_energy
        return clamp(value, u_min, u_max)
    elseif energy_spec === :enthalpy
        return two_phase_energy_from_enthalpy(fluid, p, value)
    end
    # 과냉, 과열: 압력 p의 액체 (증기) 표 열에서 온도의 ũ를 찾는다. 표 보간은 압력 방향 선형 외삽이다.
    temperatures_at(rows) = [two_phase_bilinear(fluid.unorm, fluid.pressures_Pa, fluid.temperature_K, unorm, p)
        for unorm in rows]
    if energy_spec === :subcooling
        liquid_temperatures = temperatures_at(fluid.unorm_liquid)
        saturation_temperature = liquid_temperatures[end]
        subcooling = clamp(value, 0.0, saturation_temperature - liquid_temperatures[1])
        unorm = moist_air_linear_lookup(liquid_temperatures, fluid.unorm_liquid, saturation_temperature - subcooling)
    else
        vapor_temperatures = temperatures_at(fluid.unorm_vapor)
        saturation_temperature = vapor_temperatures[1]
        superheating = clamp(value, 0.0, vapor_temperatures[end] - saturation_temperature)
        unorm = moist_air_linear_lookup(vapor_temperatures, fluid.unorm_vapor, saturation_temperature + superheating)
    end
    return two_phase_energy_from_unorm(fluid, unorm, p)
end

"""
    two_phase_energy_from_enthalpy(fluid, p, enthalpy_J_kg)

u = clamp(h − p v(ũ(u), p), u_min, u_max)의 해 u [J/kg]다. f(u) = u + p v(ũ(u), p) − h는 u에 대해 증가하므로
[u_min, u_max]에서 이분법으로 푼다. 해가 구간 밖이면 끝값이다.
"""
function two_phase_energy_from_enthalpy(fluid::TwoPhaseFluid, p, enthalpy_J_kg)
    function enthalpy_gap(u)
        unorm, _, _ = two_phase_normalized_energy(fluid, u, p)
        return u + p * two_phase_specific_volume(fluid, unorm, p) - enthalpy_J_kg
    end
    low = fluid.minimum_internal_energy_J_kg
    high = fluid.maximum_internal_energy_J_kg
    if enthalpy_gap(low) >= 0
        return low
    end
    if enthalpy_gap(high) <= 0
        return high
    end
    for iteration in 1:200
        middle = (low + high) / 2
        if enthalpy_gap(middle) > 0
            high = middle
        else
            low = middle
        end
        if high - low <= 1e-12 * abs(high)
            break
        end
    end
    return (low + high) / 2
end

port_domains(::Reservoir2P) = TWO_PHASE_PORT
port_node_suffixes(::Reservoir2P) = TWO_PHASE_PORT_SUFFIXES
component_internals(::Reservoir2P) = 2
is_linear(::Reservoir2P) = false
limit_newton_step!(::Reservoir2P, view, p, step) = clip_two_phase_energy_steps!(step, view, 1)

@inline function evaluate!(residual, jacobian, component::Reservoir2P, view, point, mode)
    fluid = component.fluid
    columns = gas_local_columns(view, Val(2), Val(2))
    pressure, energy, mass_flow, energy_flow = seed_duals(gas_local_values(point, view, Val(2), Val(2)))

    # 절점 보존식: ṁ_A, Φ_A.
    add_flow!(residual, view, 1, mass_flow.value)
    add_flow!(residual, view, 2, energy_flow.value)
    add_jacobian!(jacobian, port_node(view, 1), view.internals[1], 1.0)
    add_jacobian!(jacobian, port_node(view, 2), view.internals[2], 1.0)

    # 식 1: p_A − p_I = 0.
    pressure_equation = pressure - component.pressure_Pa
    # 식 2: 포트 대류. 저장조의 전엔탈피는 나가는 유량의 운동 에너지를 더한다.
    reservoir_unorm, _, _ = two_phase_normalized_energy(fluid, component.internal_energy_J_kg, component.pressure_Pa)
    reservoir_volume = two_phase_specific_volume(fluid, reservoir_unorm, component.pressure_Pa)
    inner_total_enthalpy = component.internal_energy_J_kg + component.pressure_Pa * reservoir_volume +
        (reservoir_volume * mass_flow / component.area_m2)^2 / 2
    energy_equation = two_phase_port_convection(fluid, component.area_m2, pressure, energy, mass_flow, energy_flow,
        inner_total_enthalpy)
    stamp_dual_rows!(residual, jacobian, view.internals, columns, (pressure_equation, energy_equation))
    return nothing
end

"""
    Cap2P()

포트 A를 막는다. 질량 유량과 에너지 유량은 0이다.
"""
struct Cap2P <: Component end

port_domains(::Cap2P) = TWO_PHASE_PORT
port_node_suffixes(::Cap2P) = TWO_PHASE_PORT_SUFFIXES
evaluate!(residual, jacobian, ::Cap2P, view, point, mode) = nothing

"""
    InfiniteFlowResistance2P()

포트 A와 B 사이에 질량 유량과 에너지 유량이 0이다.
"""
struct InfiniteFlowResistance2P <: Component end

port_domains(::InfiniteFlowResistance2P) = TWO_PHASE_TWO_PORTS
port_node_suffixes(::InfiniteFlowResistance2P) = TWO_PHASE_TWO_PORT_SUFFIXES
evaluate!(residual, jacobian, ::InfiniteFlowResistance2P, view, point, mode) = nothing

"""
    FlowResistance2P(; nominal_pressure_drop_Pa=1000, nominal_mass_flow_kg_s=0.1, nominal_specific_volume_m3_kg=0,
        area_m2=0.01, laminar_fraction=1e-3)

A에서 B로 흐르는 질량 유량 ṁ에 대해, ṁ_lam = (층류 비) ṁ_nom일 때
- v_nom > 0: p_A − p_B = K₁ ṁ √((ṁ v_up)² + (ṁ_lam v̄)²), K₁ = Δp_nom/(v_nom ṁ_nom²),
- v_nom = 0: p_A − p_B = K₂ ṁ √(ṁ² + ṁ_lam²), K₂ = Δp_nom/ṁ_nom²다.
v_A = v(ũ(u_A, p_A), p_A)는 절점 상태의 비체적 (끝값 외삽), v̄ = (v_A + v_B)/2, 풍상 v_up은 ṁ > 0이면 v_A,
ṁ < 0이면 v_B다. 해에서 ṁ의 부호는 Δp의 부호이므로 풍상은 Δp의 부호로 고르고 유량 법칙은 역함수 꼴로 푼다.
에너지는 보존된다: Φ_A + Φ_B = 0이고 두 포트는 같은 ht_I를 쓴다.
내부 미지수: (1) ṁ, (2) Φ_A, (3) Φ_B, (4) ht_I. 검사: Δp_nom, ṁ_nom, 면적, 층류 비 > 0, v_nom ≥ 0.
"""
struct FlowResistance2P <: Component
    nominal_pressure_drop_Pa::Float64
    nominal_mass_flow_kg_s::Float64
    nominal_specific_volume_m3_kg::Float64
    laminar_mass_flow_kg_s::Float64
    area_m2::Float64
    fluid::TwoPhaseFluid
end

function FlowResistance2P(; nominal_pressure_drop_Pa=1000, nominal_mass_flow_kg_s=0.1,
        nominal_specific_volume_m3_kg=0, area_m2=0.01, laminar_fraction=1e-3)
    nominal_pressure_drop_Pa = positive_liquid_parameter(nominal_pressure_drop_Pa, :nominal_pressure_drop_Pa)
    nominal_mass_flow_kg_s = positive_liquid_parameter(nominal_mass_flow_kg_s, :nominal_mass_flow_kg_s)
    nominal_specific_volume_m3_kg = liquid_parameter(nominal_specific_volume_m3_kg, :nominal_specific_volume_m3_kg)
    if nominal_specific_volume_m3_kg < 0
        throw(ArgumentError("nominal_specific_volume_m3_kg must be zero or positive"))
    end
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    laminar_fraction = positive_liquid_parameter(laminar_fraction, :laminar_fraction)
    return FlowResistance2P(nominal_pressure_drop_Pa, nominal_mass_flow_kg_s, nominal_specific_volume_m3_kg,
        laminar_fraction * nominal_mass_flow_kg_s, area_m2, DEFAULT_TWO_PHASE_FLUID)
end

function with_domain_parameters(component::FlowResistance2P, port_parameters)
    return FlowResistance2P(component.nominal_pressure_drop_Pa, component.nominal_mass_flow_kg_s,
        component.nominal_specific_volume_m3_kg, component.laminar_mass_flow_kg_s, component.area_m2,
        port_parameters[1])
end

port_domains(::FlowResistance2P) = TWO_PHASE_TWO_PORTS
port_node_suffixes(::FlowResistance2P) = TWO_PHASE_TWO_PORT_SUFFIXES
component_internals(::FlowResistance2P) = 4
limit_newton_step!(::FlowResistance2P, view, p, step) = limit_two_phase_two_port_step!(step, view)
is_linear(::FlowResistance2P) = false
initial_internals(component::FlowResistance2P) = two_phase_two_port_start(component.fluid)

# 포트 절점 상태 (p, u)의 비체적 [m³/kg] (끝값 외삽).
@inline function two_phase_node_volume(fluid, p, u)
    unorm, _, _ = two_phase_normalized_energy(fluid, u, p)
    return two_phase_specific_volume_nearest(fluid, unorm, p)
end

@inline function evaluate!(residual, jacobian, component::FlowResistance2P, view, point, mode)
    fluid = component.fluid
    add_two_phase_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(4), Val(4))
    variables = seed_duals(gas_local_values(point, view, Val(4), Val(4)))
    pressure_a = variables[1]
    pressure_b = variables[3]
    mass_flow = variables[5]
    pressure_drop = pressure_a - pressure_b
    nominal_drop = component.nominal_pressure_drop_Pa
    nominal_flow = component.nominal_mass_flow_kg_s
    laminar_flow = component.laminar_mass_flow_kg_s

    # 식 1: 유량 법칙을 ṁ에 대해 푼 꼴 ṁ − g(Δp) = 0.
    if component.nominal_specific_volume_m3_kg > 0
        volume_a = two_phase_node_volume(fluid, pressure_a, variables[2])
        volume_b = two_phase_node_volume(fluid, pressure_b, variables[4])
        average_volume = (volume_a + volume_b) / 2
        upstream_volume = pressure_drop >= 0 ? volume_a : volume_b
        # Δp = K₁ v_up ṁ √(ṁ² + (ṁ_lam v̄/v_up)²).
        coefficient = nominal_drop / component.nominal_specific_volume_m3_kg / nominal_flow^2 * upstream_volume
        scale = laminar_flow * average_volume / upstream_volume
        flow_equation = mass_flow - inverse_quadratic_value(pressure_drop, coefficient, scale)
    else
        coefficient = nominal_drop / nominal_flow^2
        flow_equation = mass_flow - inverse_quadratic_value(pressure_drop, coefficient, laminar_flow)
    end
    # 식 2: Φ_A + Φ_B = 0. 식 3, 4: 두 포트의 대류.
    balance_equation = variables[6] + variables[7]
    energy_a, energy_b = two_phase_two_port_convection(fluid, component.area_m2, variables)
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (flow_equation, balance_equation, energy_a, energy_b))
    return nothing
end

"""
    LocalRestriction2P(; restriction_type=:variable, restriction_area_m2=1e-3, minimum_area_m2=1e-10,
        maximum_area_m2=0.005, area_m2=0.01, discharge_coefficient=0.64, laminar_pressure_ratio=0.999,
        pressure_loss_model=:bernoulli)

베르누이 압력 손실 모델의 국부 조임이다 (Simscape Local Restriction (2P), Pressure loss model = Bernoulli).
조임 면적 S_R, r = S_R/S, 압력 손실 비 PLR = (√(1 − r²(1 − C_d²)) − C_d r)/(√(1 − r²(1 − C_d²)) + C_d r),
Δp_lam = |p_A + p_B|/2 (1 − B_lam), w_lam² = 2 Δp_lam |v_A + v_B|/2일 때
p_A − p_B = ½ (ṁ/(C_d S_R)) √((ṁ v_up/(C_d S_R))² + w_lam²) (1 − r²) PLR다.
v_A, v_B는 절점 상태의 비체적 (끝값 외삽), 풍상 v_up은 Δp의 부호로 고른다. 유량 법칙은 역함수 꼴로 푼다.
에너지는 보존된다: Φ_A + Φ_B = 0이고 두 포트는 같은 ht_I를 쓴다.
`:variable`은 입력 S [m²]로 S_R = min(max(S, S_min), S_max)다.
`pressure_loss_model=:control_volume`이면 `ControlVolumeRestriction2P`를 만든다.
내부 미지수: (1) ṁ, (2) Φ_A, (3) Φ_B, (4) ht_I.
검사: S, C_d > 0, 0 < B_lam < 1; 고정 0 < S_R < S; 가변 0 < S_min ≤ S_max < S.
밸브 블록은 `valve_flow = true`인 부품을 쓴다 (`two_phase_valve`). 유량 식은 `two_phase_valve_flow`다.
"""
struct LocalRestriction2P <: Component
    variable_area::Bool
    restriction_area_m2::Float64
    minimum_area_m2::Float64
    maximum_area_m2::Float64
    area_m2::Float64
    discharge_coefficient::Float64
    laminar_pressure_ratio::Float64
    fluid::TwoPhaseFluid
    # 참이면 밸브 블록의 유량 식 (`two_phase_valve_flow`)을 쓴다.
    valve_flow::Bool
    # 밸브 블록의 압력 회복 (Simscape Pressure recovery). 국부 조임은 늘 압력이 회복된다.
    pressure_recovery::Bool
end

LocalRestriction2P(variable_area, restriction_area_m2, minimum_area_m2, maximum_area_m2, area_m2,
    discharge_coefficient, laminar_pressure_ratio, fluid) = LocalRestriction2P(variable_area, restriction_area_m2,
    minimum_area_m2, maximum_area_m2, area_m2, discharge_coefficient, laminar_pressure_ratio, fluid, false, true)

function LocalRestriction2P(; restriction_type=:variable, restriction_area_m2=1e-3, minimum_area_m2=1e-10,
        maximum_area_m2=0.005, area_m2=0.01, discharge_coefficient=0.64, laminar_pressure_ratio=0.999,
        pressure_loss_model=:bernoulli)
    checked = LocalRestrictionG(; restriction_type, restriction_area_m2, minimum_area_m2, maximum_area_m2, area_m2,
        discharge_coefficient, laminar_pressure_ratio)
    pressure_loss_model = liquid_choice(pressure_loss_model, :pressure_loss_model, (:bernoulli, :control_volume))
    restriction = LocalRestriction2P(checked.variable_area, checked.restriction_area_m2, checked.minimum_area_m2,
        checked.maximum_area_m2, checked.area_m2, checked.discharge_coefficient, checked.laminar_pressure_ratio,
        DEFAULT_TWO_PHASE_FLUID)
    return pressure_loss_model === :control_volume ? ControlVolumeRestriction2P(restriction) : restriction
end

function with_domain_parameters(component::LocalRestriction2P, port_parameters)
    return LocalRestriction2P(component.variable_area, component.restriction_area_m2, component.minimum_area_m2,
        component.maximum_area_m2, component.area_m2, component.discharge_coefficient,
        component.laminar_pressure_ratio, port_parameters[1], component.valve_flow, component.pressure_recovery)
end

"""
    two_phase_valve(restriction, pressure_recovery)

2상 국부 조임을 밸브 블록의 유량 식을 쓰는 부품으로 바꾼다 (작업 175b).
"""
function two_phase_valve(restriction::LocalRestriction2P, pressure_recovery)
    return LocalRestriction2P(restriction.variable_area, restriction.restriction_area_m2, restriction.minimum_area_m2,
        restriction.maximum_area_m2, restriction.area_m2, restriction.discharge_coefficient,
        restriction.laminar_pressure_ratio, restriction.fluid, true, pressure_recovery)
end

"""
    two_phase_valve_flow(component, restriction_area, loss_ratio, pressure_a, pressure_b, upstream_volume)

2상 밸브와 오리피스의 질량 유량 [kg/s]이다 (Simscape Orifice (2P)의 액체 운전 식).
r = S_R/S, Δp_c = |p_A + p_B|/2 (1 − B_lam)일 때
ṁ = C_d S_R √(2/v_up) Δp/(√(PLR (1 − r²)) (Δp² + Δp_c²)^¼)다. 압력 회복을 끄면 PLR = 1이다.
v_up은 상류 절점의 비체적이다. Simscape는 2상 유입에서 건도를 시간 상수 (기본 0.1 s)로 늦추지만 여기서는 늦추지 않는다.
"""
function two_phase_valve_flow(component, restriction_area, loss_ratio, pressure_a, pressure_b, upstream_volume)
    area_ratio = restriction_area / component.area_m2
    if !component.pressure_recovery
        loss_ratio = one(loss_ratio)
    end
    pressure_drop = pressure_a - pressure_b
    critical_drop = abs(pressure_a + pressure_b) / 2 * (1 - component.laminar_pressure_ratio)
    conductance = component.discharge_coefficient * restriction_area *
        sqrt(2 / (upstream_volume * loss_ratio * (1 - area_ratio^2)))
    return conductance * pressure_drop / sqrt(sqrt(pressure_drop^2 + critical_drop^2))
end

port_domains(::LocalRestriction2P) = TWO_PHASE_TWO_PORTS
port_node_suffixes(::LocalRestriction2P) = TWO_PHASE_TWO_PORT_SUFFIXES
component_internals(::LocalRestriction2P) = 4
component_inputs(component::LocalRestriction2P) = component.variable_area ? 1 : 0
limit_newton_step!(::LocalRestriction2P, view, p, step) = limit_two_phase_two_port_step!(step, view)
is_linear(::LocalRestriction2P) = false
initial_internals(component::LocalRestriction2P) = two_phase_two_port_start(component.fluid)

@inline function evaluate!(residual, jacobian, component::LocalRestriction2P, view, point, mode)
    fluid = component.fluid
    add_two_phase_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(4), Val(4))
    variables = seed_duals(gas_local_values(point, view, Val(4), Val(4)))
    pressure_a = variables[1]
    pressure_b = variables[3]
    mass_flow = variables[5]
    if component.variable_area
        restriction_area = clamp(input(point, view, 1), component.minimum_area_m2, component.maximum_area_m2)
    else
        restriction_area = component.restriction_area_m2
    end
    discharge = component.discharge_coefficient
    area_ratio = restriction_area / component.area_m2
    # 압력 손실 비 PLR (회복된 압력의 비율).
    root = sqrt(1 - area_ratio^2 * (1 - discharge^2))
    loss_ratio = (root - discharge * area_ratio) / (root + discharge * area_ratio)
    # 층류 문턱 속도의 제곱 w_lam² = 2 Δp_lam |v_A + v_B|/2.
    volume_a = two_phase_node_volume(fluid, pressure_a, variables[2])
    volume_b = two_phase_node_volume(fluid, pressure_b, variables[4])
    laminar_drop = abs(pressure_a + pressure_b) / 2 * (1 - component.laminar_pressure_ratio)
    laminar_velocity = sqrt(2 * laminar_drop * abs(volume_a + volume_b) / 2)
    pressure_drop = pressure_a - pressure_b
    upstream_volume = pressure_drop >= 0 ? volume_a : volume_b
    if component.valve_flow
        flow_equation = mass_flow - two_phase_valve_flow(component, restriction_area, loss_ratio, pressure_a,
            pressure_b, upstream_volume)
    else
        # Δp = c v_up/(C_d S_R) ṁ √(ṁ² + (w_lam C_d S_R/v_up)²), c = (1 − r²) PLR/(2 C_d S_R).
        flux_area = discharge * restriction_area
        coefficient = (1 - area_ratio^2) * loss_ratio / (2 * flux_area) * upstream_volume / flux_area
        scale = laminar_velocity * flux_area / upstream_volume
        flow_equation = mass_flow - inverse_quadratic_value(pressure_drop, coefficient, scale)
    end
    balance_equation = variables[6] + variables[7]
    energy_a, energy_b = two_phase_two_port_convection(fluid, component.area_m2, variables)
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (flow_equation, balance_equation, energy_a, energy_b))
    return nothing
end

"""
    ConstantVolumeChamber2P(; volume_m3=1e-3, port_count=1, area_A_m2=0.01, area_B_m2=0.01, area_C_m2=0.01,
        area_D_m2=0.01, energy_spec=:temperature, initial_pressure_Pa=101325, initial_temperature_K=293.15,
        initial_quality=0.5, initial_void_fraction=0.5, initial_enthalpy_J_kg=1.5e6,
        initial_internal_energy_J_kg=1.5e6, time_constant_s=0.1)

부피 V [m³]의 2상 유체다. 상태: 압력 p_I, 내부 에너지 u_I, 연속식 밀도 ρ_c (질량 m = ρ_c V).
절점 이름 순서는 (A, B, C, D 중 쓰는 포트, 열 포트 H)다. 모든 포트의 압력은 p_I, 열 포트 온도는
T_I = T(ũ_I, p_I)다. 들어오는 유량의 합 Σṁ, 에너지 유량의 합 ΣΦ, 열유량 Q에 대해
- 질량: dm/dt = Σṁ,
- 에너지: m du_I/dt = ΣΦ + Q − Σṁ u_I,
- 압력: ((∂ρ/∂p) dp_I/dt + (∂ρ/∂u) du_I/dt) V = Σṁ + (m − V/v_I)/τ다
  (∂ρ/∂p, ∂ρ/∂u는 `two_phase_density_slopes`, v_I = v(ũ_I, p_I), τ는 상변화 시간 상수).
포트 대류는 ht_I = u_I + p_I V/m + (ṁ V/(m S))²/2를 쓴다. 시작 내부 에너지는 `two_phase_initial_energy`,
시작 ρ_c = 1/v(ũ(u_init), p_init)다.
내부 미지수: 포트마다 (ṁ, Φ), 마지막에 Q. 검사: V, 면적, τ, 시작 압력 > 0, 포트 수 1~4,
건도와 기공률은 [0, 1].
"""
struct ConstantVolumeChamber2P <: Component
    volume_m3::Float64
    areas_m2::Vector{Float64}
    energy_spec::Symbol
    initial_pressure_Pa::Float64
    initial_energy_value::Float64
    time_constant_s::Float64
    fluid::TwoPhaseFluid
end

const TWO_PHASE_INITIAL_ENERGY_SPECS = (:temperature, :quality, :void_fraction, :enthalpy, :internal_energy)

function ConstantVolumeChamber2P(; volume_m3=1e-3, port_count=1, area_A_m2=0.01, area_B_m2=0.01,
        area_C_m2=0.01, area_D_m2=0.01, energy_spec=:temperature, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, initial_quality=0.5, initial_void_fraction=0.5, initial_enthalpy_J_kg=1.5e6,
        initial_internal_energy_J_kg=1.5e6, time_constant_s=0.1)
    volume_m3 = positive_liquid_parameter(volume_m3, :volume_m3)
    if !isa(port_count, Integer) || port_count < 1 || port_count > 4
        throw(ArgumentError("port_count must be 1, 2, 3 or 4"))
    end
    all_areas = (
        positive_liquid_parameter(area_A_m2, :area_A_m2),
        positive_liquid_parameter(area_B_m2, :area_B_m2),
        positive_liquid_parameter(area_C_m2, :area_C_m2),
        positive_liquid_parameter(area_D_m2, :area_D_m2),
    )
    energy_spec = liquid_choice(energy_spec, :energy_spec, TWO_PHASE_INITIAL_ENERGY_SPECS)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    if energy_spec === :temperature
        energy_value = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    elseif energy_spec === :quality
        energy_value = two_phase_fraction_parameter(initial_quality, :initial_quality)
    elseif energy_spec === :void_fraction
        energy_value = two_phase_fraction_parameter(initial_void_fraction, :initial_void_fraction)
    elseif energy_spec === :enthalpy
        energy_value = liquid_parameter(initial_enthalpy_J_kg, :initial_enthalpy_J_kg)
    else
        energy_value = liquid_parameter(initial_internal_energy_J_kg, :initial_internal_energy_J_kg)
    end
    time_constant_s = positive_liquid_parameter(time_constant_s, :time_constant_s)
    return ConstantVolumeChamber2P(volume_m3, collect(all_areas[1:port_count]), energy_spec, initial_pressure_Pa,
        energy_value, time_constant_s, DEFAULT_TWO_PHASE_FLUID)
end

# 0~1 사이 매개변수 (건도, 기공률)를 검사한다.
function two_phase_fraction_parameter(value, name)
    value = liquid_parameter(value, name)
    if value < 0 || value > 1
        throw(ArgumentError("$(name) must be between 0 and 1"))
    end
    return value
end

function with_domain_parameters(component::ConstantVolumeChamber2P, port_parameters)
    return ConstantVolumeChamber2P(component.volume_m3, component.areas_m2, component.energy_spec,
        component.initial_pressure_Pa, component.initial_energy_value, component.time_constant_s, port_parameters[1])
end

chamber_port_count(component::ConstantVolumeChamber2P) = length(component.areas_m2)

function port_domains(component::ConstantVolumeChamber2P)
    fluid_ports = ntuple(i -> isodd(i) ? TwoPhase : TwoPhaseEnergy, 2 * chamber_port_count(component))
    return (fluid_ports..., Thermal)
end

function port_node_suffixes(component::ConstantVolumeChamber2P)
    fluid_ports = ntuple(i -> isodd(i) ? "" : TWO_PHASE_ENERGY_SUFFIX, 2 * chamber_port_count(component))
    return (fluid_ports..., "")
end

component_states(::ConstantVolumeChamber2P) = 3
component_internals(component::ConstantVolumeChamber2P) = 2 * chamber_port_count(component) + 1
has_state_dependent_coefficients(::ConstantVolumeChamber2P) = true
is_linear(::ConstantVolumeChamber2P) = false
limit_newton_step!(component::ConstantVolumeChamber2P, view, p, step) =
    clip_two_phase_energy_steps!(step, view, chamber_port_count(component))

function initial_states(component::ConstantVolumeChamber2P)
    fluid = component.fluid
    pressure_Pa = component.initial_pressure_Pa
    energy_J_kg = two_phase_initial_energy(fluid, pressure_Pa, component.energy_spec, component.initial_energy_value)
    unorm, _, _ = two_phase_normalized_energy(fluid, energy_J_kg, pressure_Pa)
    density = 1 / two_phase_specific_volume(fluid, unorm, pressure_Pa)
    return [pressure_Pa, energy_J_kg, density]
end

@inline function evaluate!(residual, jacobian, component::ConstantVolumeChamber2P, view, point, mode)
    fluid = component.fluid
    chamber_pressure_Pa = state(point, view, 1)
    chamber_energy_J_kg = state(point, view, 2)
    volume_per_mass = 1 / state(point, view, 3)
    internals = view.internals
    for k in 1:chamber_port_count(component)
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

        # 포트 압력 = 체적실 압력.
        pressure_equation = pressure - chamber_pressure_Pa
        # 포트 대류: 체적실 전엔탈피 ht_I = u_I + p_I V/m + (ṁ V/(m S))²/2.
        area_m2 = component.areas_m2[k]
        inner_total_enthalpy = chamber_energy_J_kg + chamber_pressure_Pa * volume_per_mass +
            (mass_flow * volume_per_mass / area_m2)^2 / 2
        energy_equation = two_phase_port_convection(fluid, area_m2, pressure, energy, mass_flow, energy_flow,
            inner_total_enthalpy)
        stamp_dual_rows!(residual, jacobian, (flow_column, energy_column), columns,
            (pressure_equation, energy_equation))
    end
    # 열 포트: T_H = T_I, 들어오는 열유량 Q.
    heat_port = 2 * chamber_port_count(component) + 1
    heat_column = internals[end]
    unorm, _, _ = two_phase_normalized_energy(fluid, chamber_energy_J_kg, chamber_pressure_Pa)
    chamber_temperature_K = two_phase_temperature(fluid, unorm, chamber_pressure_Pa)
    add_flow!(residual, view, heat_port, point.z[heat_column])
    add_jacobian!(jacobian, port_node(view, heat_port), heat_column, 1.0)
    residual[heat_column] += across(point, view, heat_port) - chamber_temperature_K
    add_jacobian!(jacobian, heat_column, port_node(view, heat_port), 1.0)
    return nothing
end

"""
    two_phase_chamber_rates(fluid, volume_m3, time_constant_s, p, u, density_continuity, mass_inflow, energy_inflow)

2상 체적실의 (dp/dt [Pa/s], du/dt [J/(kg·s)], dρ_c/dt [kg/(m³·s)])다 (`ConstantVolumeChamber2P` 설명의 식).
"""
function two_phase_chamber_rates(fluid::TwoPhaseFluid, volume_m3, time_constant_s, p, u, density_continuity,
        mass_inflow_kg_s, energy_inflow_W)
    mass_kg = density_continuity * volume_m3
    energy_rate = (energy_inflow_W - mass_inflow_kg_s * u) / mass_kg
    unorm, _, _ = two_phase_normalized_energy(fluid, u, p)
    specific_volume = two_phase_specific_volume(fluid, unorm, p)
    correction_kg_s = (mass_kg - volume_m3 / specific_volume) / time_constant_s
    pressure_slope, energy_slope = two_phase_density_slopes(fluid, unorm, p)
    pressure_rate = ((mass_inflow_kg_s + correction_kg_s) / volume_m3 - energy_slope * energy_rate) / pressure_slope
    density_rate = mass_inflow_kg_s / volume_m3
    return pressure_rate, energy_rate, density_rate
end

@inline function state_derivatives!(dx, component::ConstantVolumeChamber2P, view, point, mode)
    mass_inflow_kg_s = 0.0
    energy_inflow_W = point.z[view.internals[end]]
    for k in 1:chamber_port_count(component)
        mass_inflow_kg_s += point.z[view.internals[2 * k - 1]]
        energy_inflow_W += point.z[view.internals[2 * k]]
    end
    pressure_rate, energy_rate, density_rate = two_phase_chamber_rates(component.fluid, component.volume_m3,
        component.time_constant_s, state(point, view, 1), state(point, view, 2), state(point, view, 3),
        mass_inflow_kg_s, energy_inflow_W)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = energy_rate
    dx[view.states[3]] = density_rate
    return nothing
end
