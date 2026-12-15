# 열액체의 저장조, 막음, 유동 저항, 국부 조임과 체적실 방정식을 조립한다.
# 열액체 포트 하나는 질량 쪽 포트 (압력 p, 질량 유량 ṁ)와 에너지 쪽 포트 (온도 T, 에너지 유량 Φ) 두 개다.
# 두 포트 부품의 포트 순서는 (A 질량, A 에너지, B 질량, B 에너지)다.

const TL_PORT = (ThermalLiquid, ThermalLiquidEnergy)
const TL_PORT_SUFFIXES = ("", THERMAL_LIQUID_ENERGY_SUFFIX)
const TL_TWO_PORTS = (ThermalLiquid, ThermalLiquidEnergy, ThermalLiquid, ThermalLiquidEnergy)
const TL_TWO_PORT_SUFFIXES = ("", THERMAL_LIQUID_ENERGY_SUFFIX, "", THERMAL_LIQUID_ENERGY_SUFFIX)

# 기본 열액체 물성의 대기 상태 내부 에너지 [J/kg]. 내부 미지수의 시작값에 쓴다.
tl_atmospheric_energy(fluid::ThermalLiquidFluid) =
    tl_internal_energy(fluid, fluid.atmospheric_temperature_K, fluid.atmospheric_pressure_Pa).value

function positive_area_parameter(value, name)
    return positive_liquid_parameter(value, name)
end

"""
    evaluate_two_port_steady!(residual, jacobian, fluid, conductance, view, point)

정상 두 포트 부품의 공통 식을 더한다. 내부 미지수는 (1) A로 들어가는 ṁ, (2) Φ_A, (3) Φ_B,
(4) 부품 안 내부 에너지 u_I, (5) A의 풍상 온도 T_cA, (6) B의 풍상 온도 T_cB다.
식 1 (유량 법칙)과 식 2 (에너지 균형 Φ_A + Φ_B + P = 0)는 부품이 더한다. 이 함수는 절점 보존식에
ṁ_A = ṁ, ṁ_B = −ṁ, Φ_A, Φ_B를 더하고 식 3~6 (A, B의 대류 식)을 더한다.
반환값은 (ρ_cA, ρ_cB) 물성 값이다.
"""
@inline function evaluate_two_port_steady!(residual, jacobian, fluid, conductance, view, point)
    mass_flow_kg_s = internal(point, view, 1)
    energy_a_W = internal(point, view, 2)
    energy_b_W = internal(point, view, 3)
    inner_energy_J_kg = internal(point, view, 4)
    temperature_a_K = internal(point, view, 5)
    temperature_b_K = internal(point, view, 6)
    columns = view.internals

    # 질량 보존: ṁ_A = ṁ, ṁ_B = −ṁ. 에너지 보존: Φ_A, Φ_B.
    add_flow!(residual, view, 1, mass_flow_kg_s)
    add_flow!(residual, view, 3, -mass_flow_kg_s)
    add_flow!(residual, view, 2, energy_a_W)
    add_flow!(residual, view, 4, energy_b_W)
    add_jacobian!(jacobian, port_node(view, 1), columns[1], 1.0)
    add_jacobian!(jacobian, port_node(view, 3), columns[1], -1.0)
    add_jacobian!(jacobian, port_node(view, 2), columns[2], 1.0)
    add_jacobian!(jacobian, port_node(view, 4), columns[3], 1.0)

    columns_a = ConvectionColumns(columns[1], columns[2], columns[5], columns[4])
    density_a = evaluate_port_convection!(residual, jacobian, fluid, conductance, view, point, columns_a, 1.0,
        mass_flow_kg_s, energy_a_W, temperature_a_K, inner_energy_J_kg, columns[3], columns[5], 1, 2)
    columns_b = ConvectionColumns(columns[1], columns[3], columns[6], columns[4])
    density_b = evaluate_port_convection!(residual, jacobian, fluid, conductance, view, point, columns_b, -1.0,
        -mass_flow_kg_s, energy_b_W, temperature_b_K, inner_energy_J_kg, columns[4], columns[6], 3, 4)
    return density_a, density_b
end

# 정상 두 포트 부품의 내부 미지수 시작값: 유량 0, 에너지 유량 0, u_I = u(T_atm, p_atm), T_c = T_atm.
function two_port_steady_start(fluid::ThermalLiquidFluid)
    temperature_K = fluid.atmospheric_temperature_K
    return [0.0, 0.0, 0.0, tl_atmospheric_energy(fluid), temperature_K, temperature_K]
end

# 에너지 균형 Φ_A + Φ_B + P = 0의 Φ 열을 더한다 (P는 부품이 따로 더한다).
@inline function add_energy_balance!(residual, jacobian, view, point, power_W)
    row = view.internals[2]
    residual[row] += internal(point, view, 2) + internal(point, view, 3) + power_W
    add_jacobian!(jacobian, row, view.internals[2], 1.0)
    add_jacobian!(jacobian, row, view.internals[3], 1.0)
    return nothing
end

"""
    ReservoirTL(; pressure_spec=:atmospheric, reservoir_pressure_Pa=101325, pressure_input=false,
        reservoir_temperature_K=293.15, temperature_input=false, area_m2=0.01)

포트 A의 압력을 저장조 압력으로 정한다: p_A = p_res. 저장조의 내부 에너지 u_res = u(T_res, p_res)는
포트 대류로 나가는 흐름에 실린다. `pressure_spec`이 `:atmospheric`이면 p_res = p_atm, `:specified`이면
reservoir_pressure_Pa다. 입력이 있으면 입력 순서는 (압력 [Pa], 온도 [K])다.
p_res는 [p_min, p_max]로, T_res는 [T_min, T_max]로 자른다.
내부 미지수: (1) ṁ_A, (2) Φ_A, (3) 풍상 온도 T_c. 검사: 지정 압력, 온도, 면적 > 0.
"""
struct ReservoirTL <: Component
    pressure_spec::Symbol
    reservoir_pressure_Pa::Float64
    pressure_input::Bool
    reservoir_temperature_K::Float64
    temperature_input::Bool
    area_m2::Float64
    fluid::ThermalLiquidFluid
end

function ReservoirTL(; pressure_spec=:atmospheric, reservoir_pressure_Pa=101325, pressure_input=false,
        reservoir_temperature_K=293.15, temperature_input=false, area_m2=0.01)
    pressure_spec = liquid_choice(pressure_spec, :pressure_spec, (:atmospheric, :specified))
    reservoir_pressure_Pa = positive_liquid_parameter(reservoir_pressure_Pa, :reservoir_pressure_Pa)
    pressure_input = liquid_flag(pressure_input, :pressure_input)
    reservoir_temperature_K = positive_liquid_parameter(reservoir_temperature_K, :reservoir_temperature_K)
    temperature_input = liquid_flag(temperature_input, :temperature_input)
    area_m2 = positive_area_parameter(area_m2, :area_m2)
    return ReservoirTL(pressure_spec, reservoir_pressure_Pa, pressure_input, reservoir_temperature_K,
        temperature_input, area_m2, DEFAULT_THERMAL_LIQUID)
end

function with_domain_parameters(component::ReservoirTL, port_parameters)
    return ReservoirTL(component.pressure_spec, component.reservoir_pressure_Pa, component.pressure_input,
        component.reservoir_temperature_K, component.temperature_input, component.area_m2, port_parameters[1])
end

port_domains(::ReservoirTL) = TL_PORT
port_node_suffixes(::ReservoirTL) = TL_PORT_SUFFIXES
component_internals(::ReservoirTL) = 3
component_inputs(component::ReservoirTL) = Int(component.pressure_input) + Int(component.temperature_input)
is_linear(::ReservoirTL) = false
initial_internals(component::ReservoirTL) = [0.0, 0.0, component.fluid.atmospheric_temperature_K]

function reservoir_state(component::ReservoirTL, view, point)
    fluid = component.fluid
    next_input = 1
    if component.pressure_input
        pressure_Pa = input(point, view, next_input)
        next_input += 1
    elseif component.pressure_spec === :atmospheric
        pressure_Pa = fluid.atmospheric_pressure_Pa
    else
        pressure_Pa = component.reservoir_pressure_Pa
    end
    if component.temperature_input
        temperature_K = input(point, view, next_input)
    else
        temperature_K = component.reservoir_temperature_K
    end
    pressure_Pa = clamp(pressure_Pa, fluid.minimum_pressure_Pa, fluid.maximum_pressure_Pa)
    temperature_K = clamp(temperature_K, fluid.minimum_temperature_K, fluid.maximum_temperature_K)
    return pressure_Pa, temperature_K
end

@inline function evaluate!(residual, jacobian, component::ReservoirTL, view, point, mode)
    fluid = component.fluid
    pressure_Pa, temperature_K = reservoir_state(component, view, point)
    mass_flow_kg_s = internal(point, view, 1)
    energy_flow_W = internal(point, view, 2)
    columns = view.internals

    add_flow!(residual, view, 1, mass_flow_kg_s)
    add_flow!(residual, view, 2, energy_flow_W)
    add_jacobian!(jacobian, port_node(view, 1), columns[1], 1.0)
    add_jacobian!(jacobian, port_node(view, 2), columns[2], 1.0)

    # 식 1: p_A − p_res = 0.
    residual[columns[1]] += across(point, view, 1) - pressure_Pa
    add_jacobian!(jacobian, columns[1], port_node(view, 1), 1.0)

    # 식 2, 3: 포트 대류. 저장조 안의 내부 에너지는 상수다.
    inner_energy_J_kg = tl_internal_energy(fluid, temperature_K, pressure_Pa).value
    convection = ConvectionColumns(columns[1], columns[2], columns[3], 0)
    evaluate_port_convection!(residual, jacobian, fluid, port_conductance(fluid, component.area_m2), view, point,
        convection, 1.0, mass_flow_kg_s, energy_flow_W, internal(point, view, 3), inner_energy_J_kg,
        columns[2], columns[3], 1, 2)
    return nothing
end

"""
    CapTL()

포트 A를 막는다. 질량 유량과 에너지 유량은 0이다.
"""
struct CapTL <: Component end

port_domains(::CapTL) = TL_PORT
port_node_suffixes(::CapTL) = TL_PORT_SUFFIXES
evaluate!(residual, jacobian, ::CapTL, view, point, mode) = nothing

# 2포트 정상 부품 (내부 미지수 [ṁ, Φ_A, Φ_B, u_I, T_cA, T_cB])의 Newton 보정량 한도.
@inline function limit_two_port_steady_step!(step, fluid, view)
    clip_port_temperature_steps!(step, view, 2)
    clip_newton_step!(step, view.internals[4], thermal_liquid_energy_step_limit(fluid))
    clip_newton_step!(step, view.internals[5], TL_NEWTON_TEMPERATURE_STEP_K)
    clip_newton_step!(step, view.internals[6], TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end

# 저장조: 내부 미지수 [ṁ, Φ, T_c].
function limit_newton_step!(::ReservoirTL, view, p, step)
    clip_port_temperature_steps!(step, view, 1)
    clip_newton_step!(step, view.internals[3], TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end

"""
    inverse_quadratic_flow(drop, coefficient, scale)

2차 유동 법칙 Δp = K q √(q² + c²)의 역함수 q = g(Δp; K, c)와 편미분을 NamedTuple
(value, slope_drop, slope_coefficient, slope_scale)로 반환한다. K, c > 0이다.
q² = 2 (Δp/K)²/(c² + √(c⁴ + 4 (Δp/K)²))이고 q의 부호는 Δp의 부호다 (뺄셈 상쇄가 없는 꼴).
h(q) = K q W − Δp, W = √(q² + c²), h_q = K (W + q²/W)일 때
∂g/∂Δp = 1/h_q, ∂g/∂K = −q W/h_q, ∂g/∂c = −K q c/(W h_q)다.
"""
@inline function inverse_quadratic_flow(drop, coefficient, scale)
    ratio = drop / coefficient
    root = sqrt(scale^4 + 4 * ratio^2)
    square = 2 * ratio^2 / (scale^2 + root)
    flow = sign(drop) * sqrt(square)
    speed_root = sqrt(flow^2 + scale^2)
    slope = coefficient * (speed_root + flow^2 / speed_root)
    return (value=flow, slope_drop=1 / slope, slope_coefficient=-flow * speed_root / slope,
        slope_scale=-coefficient * flow * scale / (speed_root * slope))
end

"""
    InfiniteFlowResistanceTL()

포트 A와 B 사이에 질량 유량과 에너지 유량이 0이다.
"""
struct InfiniteFlowResistanceTL <: Component end

port_domains(::InfiniteFlowResistanceTL) = TL_TWO_PORTS
port_node_suffixes(::InfiniteFlowResistanceTL) = TL_TWO_PORT_SUFFIXES
evaluate!(residual, jacobian, ::InfiniteFlowResistanceTL, view, point, mode) = nothing

"""
    FlowResistanceTL(; nominal_pressure_drop_Pa=1000, nominal_mass_flow_kg_s=0.1, area_m2=0.01,
        laminar_fraction=1e-3)

A에서 B로 흐르는 질량 유량 ṁ에 대해 p_A − p_B = K ṁ √(ṁ² + ṁ_lam²)다.
K = Δp_nom/ṁ_nom², ṁ_lam = (층류 비) ṁ_nom이다. 에너지는 보존된다: Φ_A + Φ_B = 0.
포트 대류는 단면적 S = area_m2를 쓴다. 검사: 네 매개변수 > 0.
"""
struct FlowResistanceTL <: Component
    coefficient_Pa_s2_kg2::Float64
    laminar_mass_flow_kg_s::Float64
    area_m2::Float64
    fluid::ThermalLiquidFluid
end

function FlowResistanceTL(; nominal_pressure_drop_Pa=1000, nominal_mass_flow_kg_s=0.1, area_m2=0.01,
        laminar_fraction=1e-3)
    nominal_pressure_drop_Pa = positive_liquid_parameter(nominal_pressure_drop_Pa, :nominal_pressure_drop_Pa)
    nominal_mass_flow_kg_s = positive_liquid_parameter(nominal_mass_flow_kg_s, :nominal_mass_flow_kg_s)
    area_m2 = positive_area_parameter(area_m2, :area_m2)
    laminar_fraction = positive_liquid_parameter(laminar_fraction, :laminar_fraction)
    coefficient = nominal_pressure_drop_Pa / nominal_mass_flow_kg_s^2
    return FlowResistanceTL(coefficient, laminar_fraction * nominal_mass_flow_kg_s, area_m2, DEFAULT_THERMAL_LIQUID)
end

function with_domain_parameters(component::FlowResistanceTL, port_parameters)
    return FlowResistanceTL(component.coefficient_Pa_s2_kg2, component.laminar_mass_flow_kg_s, component.area_m2,
        port_parameters[1])
end

port_domains(::FlowResistanceTL) = TL_TWO_PORTS
port_node_suffixes(::FlowResistanceTL) = TL_TWO_PORT_SUFFIXES
component_internals(::FlowResistanceTL) = 6
limit_newton_step!(component::FlowResistanceTL, view, p, step) = limit_two_port_steady_step!(step, component.fluid, view)
is_linear(::FlowResistanceTL) = false
initial_internals(component::FlowResistanceTL) = two_port_steady_start(component.fluid)

@inline function evaluate!(residual, jacobian, component::FlowResistanceTL, view, point, mode)
    fluid = component.fluid
    evaluate_two_port_steady!(residual, jacobian, fluid, port_conductance(fluid, component.area_m2), view, point)
    add_energy_balance!(residual, jacobian, view, point, 0.0)

    # 식 1: p_A − p_B = K ṁ √(ṁ² + ṁ_lam²)를 ṁ에 대해 푼 꼴 ṁ − g(p_A − p_B) = 0.
    # 역함수 꼴은 ṁ = 0 근처에서 시작해도 Newton 걸음이 커지지 않는다.
    mass_flow_kg_s = internal(point, view, 1)
    row = view.internals[1]
    drop_Pa = across(point, view, 1) - across(point, view, 3)
    flow = inverse_quadratic_flow(drop_Pa, component.coefficient_Pa_s2_kg2, component.laminar_mass_flow_kg_s)
    residual[row] += mass_flow_kg_s - flow.value
    add_jacobian!(jacobian, row, view.internals[1], 1.0)
    add_jacobian!(jacobian, row, port_node(view, 1), -flow.slope_drop)
    add_jacobian!(jacobian, row, port_node(view, 3), flow.slope_drop)
    return nothing
end

"""
    LocalRestrictionTL(; restriction_type=:variable, restriction_area_m2=1e-3, minimum_area_m2=1e-10,
        maximum_area_m2=0.005, area_m2=0.01, discharge_coefficient=0.64, critical_reynolds=150,
        pressure_recovery=true)

국부 조임. 조임 면적 S, 포트 면적 A_p, r = S/A_p, 조임 속도 v = ṁ/(C_d ρ̄ S)일 때
p_A − p_B = ½ ρ̄ v √(v² + v_c²) (1 − r²) λ다. ρ̄ = (ρ_cA + ρ_cB)/2는 두 포트 풍상 온도의 밀도 평균,
v_c = Re_c ν̄ √(π/(4S))/C_d, ν̄는 두 포트의 동점성 계수 평균 (가장 가까운 값 연장)이다.
압력 회복이 없으면 λ = 1, 있으면 λ = (√(1 − r²(1 − C_d²)) − C_d r)/(√(1 − r²(1 − C_d²)) + C_d r)다.
에너지는 보존된다: Φ_A + Φ_B = 0. `:fixed`는 S = restriction_area_m2, `:variable`은 입력 u [m²]로
S = min(max(u, S_min), S_max)다. 검사: A_p, C_d, Re_c > 0; 고정 0 < S < A_p; 가변 0 < S_min ≤ S_max < A_p.
"""
struct LocalRestrictionTL <: Component
    variable_area::Bool
    restriction_area_m2::Float64
    minimum_area_m2::Float64
    maximum_area_m2::Float64
    area_m2::Float64
    discharge_coefficient::Float64
    critical_reynolds::Float64
    pressure_recovery::Bool
    fluid::ThermalLiquidFluid
end

function LocalRestrictionTL(; restriction_type=:variable, restriction_area_m2=1e-3, minimum_area_m2=1e-10,
        maximum_area_m2=0.005, area_m2=0.01, discharge_coefficient=0.64, critical_reynolds=150,
        pressure_recovery=true)
    restriction_type = liquid_choice(restriction_type, :restriction_type, (:fixed, :variable))
    area_m2 = positive_area_parameter(area_m2, :area_m2)
    discharge_coefficient = positive_liquid_parameter(discharge_coefficient, :discharge_coefficient)
    critical_reynolds = positive_liquid_parameter(critical_reynolds, :critical_reynolds)
    pressure_recovery = liquid_flag(pressure_recovery, :pressure_recovery)
    restriction_area_m2 = liquid_parameter(restriction_area_m2, :restriction_area_m2)
    minimum_area_m2 = liquid_parameter(minimum_area_m2, :minimum_area_m2)
    maximum_area_m2 = liquid_parameter(maximum_area_m2, :maximum_area_m2)
    variable_area = restriction_type === :variable
    if variable_area
        if minimum_area_m2 <= 0
            throw(ArgumentError("minimum_area_m2 must be positive"))
        end
        if maximum_area_m2 < minimum_area_m2
            throw(ArgumentError("maximum_area_m2 must be at least minimum_area_m2"))
        end
        if maximum_area_m2 >= area_m2
            throw(ArgumentError("maximum_area_m2 must be less than area_m2"))
        end
    else
        if restriction_area_m2 <= 0
            throw(ArgumentError("restriction_area_m2 must be positive"))
        end
        if restriction_area_m2 >= area_m2
            throw(ArgumentError("restriction_area_m2 must be less than area_m2"))
        end
    end
    return LocalRestrictionTL(variable_area, restriction_area_m2, minimum_area_m2, maximum_area_m2, area_m2,
        discharge_coefficient, critical_reynolds, pressure_recovery, DEFAULT_THERMAL_LIQUID)
end

function with_domain_parameters(component::LocalRestrictionTL, port_parameters)
    return LocalRestrictionTL(component.variable_area, component.restriction_area_m2, component.minimum_area_m2,
        component.maximum_area_m2, component.area_m2, component.discharge_coefficient,
        component.critical_reynolds, component.pressure_recovery, port_parameters[1])
end

port_domains(::LocalRestrictionTL) = TL_TWO_PORTS
port_node_suffixes(::LocalRestrictionTL) = TL_TWO_PORT_SUFFIXES
component_internals(::LocalRestrictionTL) = 6
limit_newton_step!(component::LocalRestrictionTL, view, p, step) = limit_two_port_steady_step!(step, component.fluid, view)
component_inputs(component::LocalRestrictionTL) = component.variable_area ? 1 : 0
is_linear(::LocalRestrictionTL) = false
initial_internals(component::LocalRestrictionTL) = two_port_steady_start(component.fluid)

@inline function evaluate!(residual, jacobian, component::LocalRestrictionTL, view, point, mode)
    fluid = component.fluid
    density_a, density_b = evaluate_two_port_steady!(residual, jacobian, fluid,
        port_conductance(fluid, component.area_m2), view, point)
    add_energy_balance!(residual, jacobian, view, point, 0.0)

    if component.variable_area
        restriction_m2 = min(max(input(point, view, 1), component.minimum_area_m2), component.maximum_area_m2)
    else
        restriction_m2 = component.restriction_area_m2
    end
    area_ratio = restriction_m2 / component.area_m2
    discharge = component.discharge_coefficient
    loss_ratio = 1.0
    if component.pressure_recovery
        root = sqrt(1 - area_ratio^2 * (1 - discharge^2))
        loss_ratio = (root - discharge * area_ratio) / (root + discharge * area_ratio)
    end
    # f = ½ (1 − r²) λ.
    loss_factor = (1 - area_ratio^2) * loss_ratio / 2

    pressure_a_Pa = across(point, view, 1)
    pressure_b_Pa = across(point, view, 3)
    temperature_a_K = internal(point, view, 5)
    temperature_b_K = internal(point, view, 6)
    viscosity_a = tl_kinematic_viscosity(fluid, temperature_a_K, pressure_a_Pa)
    viscosity_b = tl_kinematic_viscosity(fluid, temperature_b_K, pressure_b_Pa)
    average_density = (density_a.value + density_b.value) / 2
    average_viscosity = (viscosity_a.value + viscosity_b.value) / 2
    # v_c = c_v ν̄, c_v = Re_c √(π/(4S))/C_d.
    critical_factor = component.critical_reynolds * sqrt(π / (4 * restriction_m2)) / discharge
    critical_velocity = critical_factor * average_viscosity

    # 식 1: p_A − p_B = f ρ̄ v √(v² + v_c²)를 v에 대해 푼 v = g(Δp; f ρ̄, v_c)로
    # ṁ − C_d S ρ̄ v = 0을 쓴다 (역함수 꼴, 유동 저항과 같은 까닭).
    mass_flow_kg_s = internal(point, view, 1)
    flow_area_m2 = discharge * restriction_m2
    velocity = inverse_quadratic_flow(pressure_a_Pa - pressure_b_Pa, loss_factor * average_density,
        critical_velocity)
    row = view.internals[1]
    residual[row] += mass_flow_kg_s - flow_area_m2 * average_density * velocity.value
    # ∂/∂ρ̄ = −C_d S (v + ρ̄ f ∂g/∂K), ∂/∂ν̄ = −C_d S ρ̄ ∂g/∂c · c_v, ∂/∂Δp = −C_d S ρ̄ ∂g/∂Δp.
    density_slope = -flow_area_m2 * (velocity.value + average_density * loss_factor * velocity.slope_coefficient)
    viscosity_slope = -flow_area_m2 * average_density * velocity.slope_scale * critical_factor
    drop_slope = -flow_area_m2 * average_density * velocity.slope_drop

    node_a = port_node(view, 1)
    node_b = port_node(view, 3)
    columns = view.internals
    add_jacobian!(jacobian, row, columns[1], 1.0)
    add_jacobian!(jacobian, row, node_a,
        drop_slope + density_slope * density_a.slope_p / 2 + viscosity_slope * viscosity_a.slope_p / 2)
    add_jacobian!(jacobian, row, node_b,
        -drop_slope + density_slope * density_b.slope_p / 2 + viscosity_slope * viscosity_b.slope_p / 2)
    add_jacobian!(jacobian, row, columns[5],
        density_slope * density_a.slope_T / 2 + viscosity_slope * viscosity_a.slope_T / 2)
    add_jacobian!(jacobian, row, columns[6],
        density_slope * density_b.slope_T / 2 + viscosity_slope * viscosity_b.slope_T / 2)
    return nothing
end

"""
    ConstantVolumeChamberTL(; volume_m3=1e-3, port_count=1, area_A_m2=0.01, area_B_m2=0.01, area_C_m2=0.01,
        area_D_m2=0.01, initial_pressure_Pa=101325, initial_temperature_K=293.15)

부피 V [m³]의 액체 압력 p와 온도 T (상태)를 둔다. 절점 이름 순서는 (A, B, C, D 중 쓰는 포트, 열 포트 H)다.
모든 액체 포트의 압력은 p다. 열 포트 H의 온도는 T이고 H에서 들어오는 열유량은 Q다.
들어오는 유량의 합 Σṁ, 에너지 유량의 합 ΣΦ에 대해 (ρ, u, β, α, c_p는 (T, p)의 표 값, h = u + p/ρ)
- 질량: (ṗ/β − Ṫ α) ρ V = Σṁ,
- 에너지: ṗ (ρ h/β − T α) V + Ṫ (c_p − h α) ρ V = ΣΦ + Q다.
각 포트의 대류는 체적실 내부 에너지 u(T, p)를 쓴다.
내부 미지수: 포트마다 (ṁ, Φ, 풍상 온도 T_c), 마지막에 Q. 검사: V, 면적, 시작 압력과 온도 > 0, 포트 수 1~4.
"""
struct ConstantVolumeChamberTL <: Component
    volume_m3::Float64
    areas_m2::Vector{Float64}
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    fluid::ThermalLiquidFluid
end

function ConstantVolumeChamberTL(; volume_m3=1e-3, port_count=1, area_A_m2=0.01, area_B_m2=0.01,
        area_C_m2=0.01, area_D_m2=0.01, initial_pressure_Pa=101325, initial_temperature_K=293.15)
    volume_m3 = positive_liquid_parameter(volume_m3, :volume_m3)
    if !isa(port_count, Integer) || port_count < 1 || port_count > 4
        throw(ArgumentError("port_count must be 1, 2, 3 or 4"))
    end
    all_areas = (
        positive_area_parameter(area_A_m2, :area_A_m2),
        positive_area_parameter(area_B_m2, :area_B_m2),
        positive_area_parameter(area_C_m2, :area_C_m2),
        positive_area_parameter(area_D_m2, :area_D_m2),
    )
    areas = collect(all_areas[1:port_count])
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    initial_temperature_K = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    return ConstantVolumeChamberTL(volume_m3, areas, initial_pressure_Pa, initial_temperature_K,
        DEFAULT_THERMAL_LIQUID)
end

function with_domain_parameters(component::ConstantVolumeChamberTL, port_parameters)
    return ConstantVolumeChamberTL(component.volume_m3, component.areas_m2, component.initial_pressure_Pa,
        component.initial_temperature_K, port_parameters[1])
end

chamber_port_count(component::ConstantVolumeChamberTL) = length(component.areas_m2)

function port_domains(component::ConstantVolumeChamberTL)
    liquid_ports = ntuple(i -> isodd(i) ? ThermalLiquid : ThermalLiquidEnergy, 2 * chamber_port_count(component))
    return (liquid_ports..., Thermal)
end

function port_node_suffixes(component::ConstantVolumeChamberTL)
    liquid_ports = ntuple(i -> isodd(i) ? "" : THERMAL_LIQUID_ENERGY_SUFFIX, 2 * chamber_port_count(component))
    return (liquid_ports..., "")
end

component_states(::ConstantVolumeChamberTL) = 2
component_internals(component::ConstantVolumeChamberTL) = 3 * chamber_port_count(component) + 1

# 체적실: 포트마다 [ṁ, Φ, T_c], 마지막에 Q.
function limit_newton_step!(component::ConstantVolumeChamberTL, view, p, step)
    port_count = chamber_port_count(component)
    clip_port_temperature_steps!(step, view, port_count)
    for k in 1:port_count
        clip_newton_step!(step, view.internals[3k], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end
has_state_dependent_coefficients(::ConstantVolumeChamberTL) = true
is_linear(::ConstantVolumeChamberTL) = false
initial_states(component::ConstantVolumeChamberTL) = [component.initial_pressure_Pa, component.initial_temperature_K]

function initial_internals(component::ConstantVolumeChamberTL)
    values = Float64[]
    for _ in 1:chamber_port_count(component)
        append!(values, (0.0, 0.0, component.initial_temperature_K))
    end
    push!(values, 0.0)
    return values
end

@inline function evaluate!(residual, jacobian, component::ConstantVolumeChamberTL, view, point, mode)
    fluid = component.fluid
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    inner_energy_J_kg = tl_internal_energy(fluid, temperature_K, pressure_Pa).value
    columns = view.internals
    for k in 1:chamber_port_count(component)
        mass_port = 2 * k - 1
        energy_port = 2 * k
        flow_column = columns[3 * k - 2]
        energy_column = columns[3 * k - 1]
        temperature_column = columns[3 * k]
        mass_flow_kg_s = point.z[flow_column]
        energy_flow_W = point.z[energy_column]

        add_flow!(residual, view, mass_port, mass_flow_kg_s)
        add_flow!(residual, view, energy_port, energy_flow_W)
        add_jacobian!(jacobian, port_node(view, mass_port), flow_column, 1.0)
        add_jacobian!(jacobian, port_node(view, energy_port), energy_column, 1.0)

        # 포트 압력 = 체적실 압력.
        residual[flow_column] += across(point, view, mass_port) - pressure_Pa
        add_jacobian!(jacobian, flow_column, port_node(view, mass_port), 1.0)

        convection = ConvectionColumns(flow_column, energy_column, temperature_column, 0)
        evaluate_port_convection!(residual, jacobian, fluid, port_conductance(fluid, component.areas_m2[k]), view,
            point, convection, 1.0, mass_flow_kg_s, energy_flow_W, point.z[temperature_column], inner_energy_J_kg,
            energy_column, temperature_column, mass_port, energy_port)
    end
    # 열 포트: T_H = T, 들어오는 열유량 Q.
    heat_port = 2 * chamber_port_count(component) + 1
    heat_column = columns[end]
    add_flow!(residual, view, heat_port, point.z[heat_column])
    add_jacobian!(jacobian, port_node(view, heat_port), heat_column, 1.0)
    residual[heat_column] += across(point, view, heat_port) - temperature_K
    add_jacobian!(jacobian, heat_column, port_node(view, heat_port), 1.0)
    return nothing
end

"""
    chamber_rates(fluid, volume_m3, pressure_Pa, temperature_K, mass_inflow_kg_s, energy_inflow_W)

체적실의 (ṗ [Pa/s], Ṫ [K/s])를 2 × 2 선형식으로 푼다.
[ρV/β, −ρVα; (ρh/β − Tα)V, (c_p − hα)ρV] [ṗ; Ṫ] = [Σṁ; ΣΦ + Q].
"""
function chamber_rates(fluid::ThermalLiquidFluid, volume_m3, pressure_Pa, temperature_K, mass_inflow_kg_s,
        energy_inflow_W)
    density = tl_density(fluid, temperature_K, pressure_Pa).value
    inner_energy = tl_internal_energy(fluid, temperature_K, pressure_Pa).value
    bulk_modulus = tl_bulk_modulus(fluid, temperature_K, pressure_Pa).value
    expansion = tl_expansion(fluid, temperature_K, pressure_Pa).value
    specific_heat = tl_specific_heat(fluid, temperature_K, pressure_Pa).value
    enthalpy = inner_energy + pressure_Pa / density
    mass_p = density * volume_m3 / bulk_modulus
    mass_T = -density * volume_m3 * expansion
    energy_p = (density * enthalpy / bulk_modulus - temperature_K * expansion) * volume_m3
    energy_T = (specific_heat - enthalpy * expansion) * density * volume_m3
    determinant = mass_p * energy_T - mass_T * energy_p
    pressure_rate = (energy_T * mass_inflow_kg_s - mass_T * energy_inflow_W) / determinant
    temperature_rate = (mass_p * energy_inflow_W - energy_p * mass_inflow_kg_s) / determinant
    return pressure_rate, temperature_rate
end

@inline function state_derivatives!(dx, component::ConstantVolumeChamberTL, view, point, mode)
    mass_inflow_kg_s = 0.0
    energy_inflow_W = point.z[view.internals[end]]
    for k in 1:chamber_port_count(component)
        mass_inflow_kg_s += point.z[view.internals[3 * k - 2]]
        energy_inflow_W += point.z[view.internals[3 * k - 1]]
    end
    pressure_rate, temperature_rate = chamber_rates(component.fluid, component.volume_m3,
        state(point, view, 1), state(point, view, 2), mass_inflow_kg_s, energy_inflow_W)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    return nothing
end
