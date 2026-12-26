# 기체의 저장조, 막음, 유동 저항, 국부 조임 (막힘 흐름)과 체적실 방정식을 조립한다.
# 기체 포트 하나는 질량 쪽 포트 (압력 p, 질량 유량 ṁ)와 에너지 쪽 포트 (온도 T, 에너지 유량 Φ) 두 개다.
# 식의 편미분은 이중수 (`LocalDual`)로 계산한다.

"""
    ReservoirG(; pressure_spec=:atmospheric, reservoir_pressure_Pa=101325, pressure_input=false,
        reservoir_temperature_K=293.15, temperature_input=false, area_m2=0.01)

포트 A의 압력을 저장조 압력으로 정한다: p_A = p_res. 저장조의 전엔탈피
ht_I = h(T_res) + (ṁ/(S ρ_res))²/2는 포트 대류로 나가는 흐름에 실린다 (ρ_res = ρ(T_res, p_res)).
`pressure_spec`이 `:atmospheric`이면 p_res = p_atm, `:specified`이면 reservoir_pressure_Pa다.
입력이 있으면 입력 순서는 (압력 [Pa], 온도 [K])다. p_res는 [p_min, p_max]로, T_res는 [T_min, T_max]로 자른다.
내부 미지수: (1) ṁ_A, (2) Φ_A, (3) 나가는 온도 T_out. 검사: 지정 압력, 온도, 면적 > 0.
"""
struct ReservoirG <: Component
    pressure_spec::Symbol
    reservoir_pressure_Pa::Float64
    pressure_input::Bool
    reservoir_temperature_K::Float64
    temperature_input::Bool
    area_m2::Float64
    gas::GasProperties
end

function ReservoirG(; pressure_spec=:atmospheric, reservoir_pressure_Pa=101325, pressure_input=false,
        reservoir_temperature_K=293.15, temperature_input=false, area_m2=0.01)
    pressure_spec = liquid_choice(pressure_spec, :pressure_spec, (:atmospheric, :specified))
    reservoir_pressure_Pa = positive_liquid_parameter(reservoir_pressure_Pa, :reservoir_pressure_Pa)
    pressure_input = liquid_flag(pressure_input, :pressure_input)
    reservoir_temperature_K = positive_liquid_parameter(reservoir_temperature_K, :reservoir_temperature_K)
    temperature_input = liquid_flag(temperature_input, :temperature_input)
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    return ReservoirG(pressure_spec, reservoir_pressure_Pa, pressure_input, reservoir_temperature_K,
        temperature_input, area_m2, DEFAULT_GAS)
end

function with_domain_parameters(component::ReservoirG, port_parameters)
    return ReservoirG(component.pressure_spec, component.reservoir_pressure_Pa, component.pressure_input,
        component.reservoir_temperature_K, component.temperature_input, component.area_m2, port_parameters[1])
end

port_domains(::ReservoirG) = GAS_PORT
port_node_suffixes(::ReservoirG) = GAS_PORT_SUFFIXES
component_internals(::ReservoirG) = 3
component_inputs(component::ReservoirG) = Int(component.pressure_input) + Int(component.temperature_input)
is_linear(::ReservoirG) = false
initial_internals(component::ReservoirG) = [0.0, 0.0, component.gas.atmospheric_temperature_K]

function limit_newton_step!(::ReservoirG, view, p, step)
    clip_port_temperature_steps!(step, view, 1)
    clip_newton_step!(step, view.internals[3], TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end

function reservoir_state(component::ReservoirG, view, point)
    gas = component.gas
    next_input = 1
    if component.pressure_input
        pressure_Pa = input(point, view, next_input)
        next_input += 1
    elseif component.pressure_spec === :atmospheric
        pressure_Pa = gas.atmospheric_pressure_Pa
    else
        pressure_Pa = component.reservoir_pressure_Pa
    end
    if component.temperature_input
        temperature_K = input(point, view, next_input)
    else
        temperature_K = component.reservoir_temperature_K
    end
    pressure_Pa = clamp(pressure_Pa, gas.minimum_pressure_Pa, gas.maximum_pressure_Pa)
    temperature_K = clamp(temperature_K, gas.minimum_temperature_K, gas.maximum_temperature_K)
    return pressure_Pa, temperature_K
end

@inline function evaluate!(residual, jacobian, component::ReservoirG, view, point, mode)
    gas = component.gas
    reservoir_pressure_Pa, reservoir_temperature_K = reservoir_state(component, view, point)
    columns = gas_local_columns(view, Val(2), Val(3))
    pressure, temperature, mass_flow, energy_flow, outlet_temperature =
        seed_duals(gas_local_values(point, view, Val(2), Val(3)))

    # 절점 보존식: ṁ_A, Φ_A.
    add_flow!(residual, view, 1, mass_flow.value)
    add_flow!(residual, view, 2, energy_flow.value)
    add_jacobian!(jacobian, port_node(view, 1), view.internals[1], 1.0)
    add_jacobian!(jacobian, port_node(view, 2), view.internals[2], 1.0)

    # 식 1: p_A − p_res = 0.
    pressure_equation = pressure - reservoir_pressure_Pa
    # 식 2, 3: 포트 대류. 저장조 안의 전엔탈피는 나가는 유량의 운동 에너지를 더한다.
    reservoir_density = gas_density(gas, reservoir_temperature_K, reservoir_pressure_Pa)
    inner_total_enthalpy = gas_enthalpy(gas, reservoir_temperature_K, reservoir_pressure_Pa) +
        (mass_flow / (component.area_m2 * reservoir_density))^2 / 2
    energy_equation, outlet_equation = gas_port_convection(gas, component.area_m2, pressure, temperature,
        mass_flow, energy_flow, outlet_temperature, inner_total_enthalpy)
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (pressure_equation, energy_equation, outlet_equation))
    return nothing
end

"""
    CapG()

포트 A를 막는다. 질량 유량과 에너지 유량은 0이다.
"""
struct CapG <: Component end

port_domains(::CapG) = GAS_PORT
port_node_suffixes(::CapG) = GAS_PORT_SUFFIXES
evaluate!(residual, jacobian, ::CapG, view, point, mode) = nothing

"""
    InfiniteFlowResistanceG()

포트 A와 B 사이에 질량 유량과 에너지 유량이 0이다.
"""
struct InfiniteFlowResistanceG <: Component end

port_domains(::InfiniteFlowResistanceG) = GAS_TWO_PORTS
port_node_suffixes(::InfiniteFlowResistanceG) = GAS_TWO_PORT_SUFFIXES
evaluate!(residual, jacobian, ::InfiniteFlowResistanceG, view, point, mode) = nothing

"""
    inverse_quadratic_value(drop, coefficient, scale)

2차 유동 법칙 Δp = K q √(q² + c²)의 역함수 q = g(Δp; K, c)다 (K, c > 0).
q² = 2 (Δp/K)²/(c² + √(c⁴ + 4 (Δp/K)²))이므로 q = (Δp/K) √(2/(c² + √(c⁴ + 4 (Δp/K)²)))다.
이 꼴은 Δp = 0에서도 미분할 수 있다 (이중수로 편미분을 얻는다).
"""
@inline function inverse_quadratic_value(drop, coefficient, scale)
    ratio = drop / coefficient
    root = sqrt(scale^4 + 4 * ratio^2)
    return ratio * sqrt(2 / (scale^2 + root))
end

"""
    FlowResistanceG(; nominal_pressure_drop_Pa=1000, nominal_mass_flow_kg_s=0.1, nominal_density_kg_m3=0,
        area_m2=0.01, laminar_fraction=1e-3)

A에서 B로 흐르는 질량 유량 ṁ에 대해 p_A − p_B = K ṁ √(ṁ² + ṁ_lam²)다. K = Δp_nom/ṁ_nom²,
ṁ_lam = (층류 비) ṁ_nom이다. 공칭 밀도 ρ_nom > 0이면 K에 ρ_nom/ρ̄를 곱한다.
ρ̄ = (ρ(T_outA, p_A) + ρ(T_outB, p_B))/2는 두 포트의 나가는 온도의 밀도 평균이다.
에너지는 보존된다: Φ_A + Φ_B = 0. 유량 법칙은 역함수 꼴 ṁ = g(p_A − p_B)로 푼다.
내부 미지수: (1) ṁ, (2) Φ_A, (3) Φ_B, (4) ht_I, (5) T_outA, (6) T_outB.
검사: Δp_nom, ṁ_nom, 면적, 층류 비 > 0, ρ_nom ≥ 0.
"""
struct FlowResistanceG <: Component
    coefficient_Pa_s2_kg2::Float64
    nominal_density_kg_m3::Float64
    laminar_mass_flow_kg_s::Float64
    area_m2::Float64
    gas::GasProperties
end

function FlowResistanceG(; nominal_pressure_drop_Pa=1000, nominal_mass_flow_kg_s=0.1, nominal_density_kg_m3=0,
        area_m2=0.01, laminar_fraction=1e-3)
    nominal_pressure_drop_Pa = positive_liquid_parameter(nominal_pressure_drop_Pa, :nominal_pressure_drop_Pa)
    nominal_mass_flow_kg_s = positive_liquid_parameter(nominal_mass_flow_kg_s, :nominal_mass_flow_kg_s)
    nominal_density_kg_m3 = liquid_parameter(nominal_density_kg_m3, :nominal_density_kg_m3)
    if nominal_density_kg_m3 < 0
        throw(ArgumentError("nominal_density_kg_m3 must be zero or positive"))
    end
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    laminar_fraction = positive_liquid_parameter(laminar_fraction, :laminar_fraction)
    coefficient = nominal_pressure_drop_Pa / nominal_mass_flow_kg_s^2
    return FlowResistanceG(coefficient, nominal_density_kg_m3, laminar_fraction * nominal_mass_flow_kg_s, area_m2,
        DEFAULT_GAS)
end

function with_domain_parameters(component::FlowResistanceG, port_parameters)
    return FlowResistanceG(component.coefficient_Pa_s2_kg2, component.nominal_density_kg_m3,
        component.laminar_mass_flow_kg_s, component.area_m2, port_parameters[1])
end

port_domains(::FlowResistanceG) = GAS_TWO_PORTS
port_node_suffixes(::FlowResistanceG) = GAS_TWO_PORT_SUFFIXES
component_internals(::FlowResistanceG) = 6
limit_newton_step!(component::FlowResistanceG, view, p, step) = limit_gas_two_port_step!(step, component.gas, view)
is_linear(::FlowResistanceG) = false
initial_internals(component::FlowResistanceG) = gas_two_port_start(component.gas)

@inline function evaluate!(residual, jacobian, component::FlowResistanceG, view, point, mode)
    gas = component.gas
    add_gas_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(4), Val(6))
    variables = seed_duals(gas_local_values(point, view, Val(4), Val(6)))
    pressure_a = variables[1]
    pressure_b = variables[3]
    mass_flow = variables[5]

    # 식 1: p_A − p_B = K' ṁ √(ṁ² + ṁ_lam²)를 ṁ에 대해 푼 꼴 ṁ − g(p_A − p_B; K', ṁ_lam) = 0.
    coefficient = component.coefficient_Pa_s2_kg2
    if component.nominal_density_kg_m3 > 0
        average_density = (gas_density(gas, variables[9], pressure_a) + gas_density(gas, variables[10], pressure_b)) / 2
        coefficient = coefficient * component.nominal_density_kg_m3 / average_density
    end
    flow_equation = mass_flow - inverse_quadratic_value(pressure_a - pressure_b, coefficient,
        component.laminar_mass_flow_kg_s)
    # 식 2: Φ_A + Φ_B = 0.
    balance_equation = variables[6] + variables[7]
    # 식 3~6: 두 포트의 대류.
    energy_a, energy_b, outlet_a, outlet_b = gas_two_port_convection(gas, component.area_m2, component.area_m2,
        variables)
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (flow_equation, balance_equation, energy_a, energy_b, outlet_a, outlet_b))
    return nothing
end

"""
    smooth_blend(y1, y2, x1, x2, x)

Simscape `blend`와 같다: x ≤ x1이면 y1, x ≥ x2이면 y2, 그 사이는 u = (x − x1)/(x2 − x1),
t = 3u² − 2u³로 (1 − t) y1 + t y2다 (값과 기울기가 이어진다).
"""
@inline function smooth_blend(y1, y2, x1, x2, x)
    if x <= x1
        return y1 + zero(x)
    elseif x >= x2
        return y2 + zero(x)
    end
    u = (x - x1) / (x2 - x1)
    transition = 3 * u^2 - 2 * u^3
    return (1 - transition) * y1 + transition * y2
end

# 국부 조임의 막힘 압력 허용 비 (Simscape choked_tol).
const GAS_CHOKED_TOLERANCE = 0.02

"""
    nozzle_valve_flow(p_A, p_B, ρ_A, ρ_B, γ, S, S_port, C_d, B_lam)

밸브 블록 (G, MA)의 이상 노즐 질량 유량 [kg/s] (Simscape 밸브 문서의 면적 방식 식)이다. 들어오는 쪽 in, 나가는 쪽 out,
r = p_out/p_in, a = (S/S_port)², r_cr = (2/(γ+1))^(γ/(γ−1))일 때
- 막히지 않음 (r ≥ r_cr): ṁ_t = C_d S √(2γ/(γ−1) p_in ρ_in r^(2/γ) (1 − r^((γ−1)/γ)) / (1 − a r^(2/γ))),
- 막힘 (r < r_cr): ṁ_t = C_d S √(2γ/(γ+1) p_in ρ_in / (((γ+1)/2)^(2/(γ−1)) − a)),
- 막히지 않는 식이 막힘 값보다 크면 막힘 값을 쓴다 (a가 크면 r_cr보다 높은 r에서 이미 막힌다),
- 층류 쪽 전이: 위 식의 x = 1 − r을 x_s = x²/√(x² + x_c²)로 바꾼다. x_c = (1 − B_lam)(1 + r)/2다: 문턱 압력차가 평균 압력의
  (1 − B_lam)배다 (PC Simscape 비교로 찾은 꼴, 작업 175, 175b).
부호는 p_A − p_B의 부호다. ρ_A, ρ_B는 포트 A, B 쪽 밀도라 ρ_B는 쓰지 않을 수도 있다.
"""
@inline function nozzle_valve_flow(pressure_a, pressure_b, density_a, density_b, heat_ratio, area_m2, port_area_m2,
        discharge, laminar_ratio)
    if pressure_a <= 0 || pressure_b <= 0
        throw(NuriCore.ConvergenceError("nozzle valve flow: nonpositive pressure during Newton iteration"))
    end
    forward = pressure_a >= pressure_b
    inlet_pressure = forward ? pressure_a : pressure_b
    outlet_pressure = forward ? pressure_b : pressure_a
    inlet_density = forward ? density_a : density_b
    area_term = (area_m2 / port_area_m2)^2
    exponent = (heat_ratio - 1) / heat_ratio
    critical_ratio = (2 / (heat_ratio + 1))^(1 / exponent)
    drop_ratio = 1 - outlet_pressure / inlet_pressure
    transition_width = (1 - laminar_ratio) * (2 - drop_ratio) / 2
    # 층류 쪽 전이: 난류 식의 x를 x_s = x²/√(x² + x_c²)로 바꾼다. √x_s = x/(x² + x_c²)^¼이라 x = 0에서도 매끈하다.
    transition = sqrt(drop_ratio^2 + transition_width^2)
    smoothed_drop = drop_ratio^2 / transition
    root_drop = drop_ratio / sqrt(transition)
    ratio = 1 - smoothed_drop
    # 막힌 유량의 ṁ²/(C_d² S² p_in ρ_in)이다.
    choked_square = 2 * heat_ratio / (heat_ratio + 1) / (((heat_ratio + 1) / 2)^(2 / (heat_ratio - 1)) - area_term)
    choked = ratio < critical_ratio
    if !choked
        # ṁ_t² ∝ (1 − r^e)이고 x → 0에서 (1 − r^e)/x → e다.
        power = ratio^(2 / heat_ratio)
        if smoothed_drop < 1e-4
            # (1 − (1 − x)^e)/x의 급수 (잘린 항 O(x³) < 1e-12).
            drop_quotient = exponent - exponent * (exponent - 1) / 2 * smoothed_drop +
                exponent * (exponent - 1) * (exponent - 2) / 6 * smoothed_drop^2
        else
            drop_quotient = (1 - ratio^exponent) / smoothed_drop
        end
        turbulent_square = 2 * heat_ratio / (heat_ratio - 1) * power * drop_quotient / (1 - area_term * power)
        choked = turbulent_square * smoothed_drop > choked_square
    end
    if choked
        magnitude = discharge * area_m2 * sqrt(inlet_pressure * inlet_density * choked_square)
    else
        magnitude = discharge * area_m2 * sqrt(inlet_pressure * inlet_density * turbulent_square) * root_drop
    end
    return forward ? magnitude : -magnitude
end

"""
    LocalRestrictionG(; restriction_type=:variable, restriction_area_m2=1e-3, minimum_area_m2=1e-10,
        maximum_area_m2=0.005, area_m2=0.01, discharge_coefficient=0.64, laminar_pressure_ratio=0.999)

막힘 흐름이 있는 국부 조임 (Simscape Local Restriction (G)와 같은 해). 조임 면적 S_R, 포트 면적 S,
r = S_R/S, 조임의 압력 p_R, 온도 T_R, 속도 v_R, ρ_R = ρ(T_R, p_R), a_R = a(T_R)일 때
- 질량: ṁ = C_d ρ_R v_R S_R,
- 전엔탈피: ht_A = h(T_A) + (ṁ/(C_d ρ_A S))²/2, ht_B도 같은 꼴, ht_R = h(T_R) + v_R²/2가 모두 ht_I다
  (T_A, T_B는 막힘을 포함한 포트 쪽 온도, ρ_A = ρ(T_A, p_A)),
- 속도: ½ ρ_R v_R √((K_tur v_R)² + c²) = Δp_b, c² = (1 − r)² 2Δp_lam/ρ_R, Δp_lam = p̄ (1 − B_lam),
  K_tur,AB = (1 + r)(1 − r ρ_R/ρ_A) − 2r (1 − r ρ_R/ρ_B) (B → A는 A, B를 바꾼다),
- 막힘: Δp_ch = ½ ρ_R √((K_tur a_R)² + c²) a_R, Δp_b = blend(Δp, Δp_ch, 0.98 Δp_ch, Δp_ch, Δp) (Δp = p_A − p_B),
- 압력 회복: ½ ρ_R v_R² (1 + r)(1 − r ρ_R/ρ_A) = p_in − p_R, p_in = blend(p_B, p_A, −Δp_lam, Δp_lam, Δp)다.
해에서 v_R의 부호는 Δp의 부호이므로 AB/BA 갈래는 Δp의 부호로 고르고 속도 식은 역함수 꼴로 푼다.
에너지는 보존된다: Φ_A + Φ_B = 0. `:variable`은 입력 u [m²]로 S_R = min(max(u, S_min), S_max)다.
내부 미지수: (1) ṁ, (2) Φ_A, (3) Φ_B, (4) ht_I, (5) T_outA, (6) T_outB, (7) p_R, (8) T_R, (9) T_A, (10) T_B, (11) v_R.
검사: S, C_d > 0, 0 < B_lam < 1; 고정 0 < S_R < S; 가변 0 < S_min ≤ S_max < S.
"""
struct LocalRestrictionG <: Component
    variable_area::Bool
    restriction_area_m2::Float64
    minimum_area_m2::Float64
    maximum_area_m2::Float64
    area_m2::Float64
    discharge_coefficient::Float64
    laminar_pressure_ratio::Float64
    gas::GasProperties
    # 참이면 유량 식이 밸브 블록의 이상 노즐 식 (`nozzle_valve_flow`)이다. 밸브 작업 폴더만 켠다.
    nozzle_flow::Bool
end

function LocalRestrictionG(; restriction_type=:variable, restriction_area_m2=1e-3, minimum_area_m2=1e-10,
        maximum_area_m2=0.005, area_m2=0.01, discharge_coefficient=0.64, laminar_pressure_ratio=0.999)
    restriction_type = liquid_choice(restriction_type, :restriction_type, (:fixed, :variable))
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    discharge_coefficient = positive_liquid_parameter(discharge_coefficient, :discharge_coefficient)
    laminar_pressure_ratio = positive_liquid_parameter(laminar_pressure_ratio, :laminar_pressure_ratio)
    if laminar_pressure_ratio >= 1
        throw(ArgumentError("laminar_pressure_ratio must be less than 1"))
    end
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
    return LocalRestrictionG(variable_area, restriction_area_m2, minimum_area_m2, maximum_area_m2, area_m2,
        discharge_coefficient, laminar_pressure_ratio, DEFAULT_GAS, false)
end

function with_domain_parameters(component::LocalRestrictionG, port_parameters)
    return LocalRestrictionG(component.variable_area, component.restriction_area_m2, component.minimum_area_m2,
        component.maximum_area_m2, component.area_m2, component.discharge_coefficient,
        component.laminar_pressure_ratio, port_parameters[1], component.nozzle_flow)
end

port_domains(::LocalRestrictionG) = GAS_TWO_PORTS
port_node_suffixes(::LocalRestrictionG) = GAS_TWO_PORT_SUFFIXES
component_internals(::LocalRestrictionG) = 11
component_inputs(component::LocalRestrictionG) = component.variable_area ? 1 : 0
is_linear(::LocalRestrictionG) = false

function initial_internals(component::LocalRestrictionG)
    gas = component.gas
    temperature_K = gas.atmospheric_temperature_K
    return [gas_two_port_start(gas); gas.atmospheric_pressure_Pa; temperature_K; temperature_K; temperature_K; 0.0]
end

function limit_newton_step!(component::LocalRestrictionG, view, p, step)
    limit_gas_two_port_step!(step, component.gas, view)
    for k in 8:10
        clip_newton_step!(step, view.internals[k], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

"""
    newton_step_scale(component::LocalRestrictionG, view, p, step)

Newton 갱신 z ← z − s Δz의 걸음 비율 s다. 조임 속도는 |v_R − s Δv_R| ≤ max(2 a_R, 2|v_R|), 조임 압력은
p_R − s Δp_R ≥ p_R/5가 되도록 s를 줄인다 (a_R은 현재 T_R의 음속). 정지 상태에서 시작하면 층류 구간의
큰 기울기 (dv/dΔp ≈ 0.1 m/(s·Pa))로 선형화한 첫 걸음이 음속의 수십 배로 튀기 때문이다.
걸음 방향과 해는 바뀌지 않는다.
"""
@inline function newton_step_scale(component::LocalRestrictionG, view, p, step)
    scale = 1.0
    velocity = internal(p, view, 11)
    velocity_step = step[view.internals[11]]
    # 현재 속도가 이미 크면 한 걸음에 그 두 배까지만 허용한다.
    speed_limit = max(2 * gas_sound_speed(component.gas, internal(p, view, 8), internal(p, view, 7)), 2 * abs(velocity))
    next_velocity = velocity - velocity_step
    if abs(next_velocity) > speed_limit
        target = next_velocity > 0 ? speed_limit : -speed_limit
        scale = min(scale, (velocity - target) / velocity_step)
    end
    pressure = internal(p, view, 7)
    pressure_step = step[view.internals[7]]
    if pressure > 0 && pressure_step > 0.8 * pressure
        scale = min(scale, 0.8 * pressure / pressure_step)
    end
    return scale
end

@inline function evaluate!(residual, jacobian, component::LocalRestrictionG, view, point, mode)
    gas = component.gas
    add_gas_two_port_flows!(residual, jacobian, view, point)
    columns = gas_local_columns(view, Val(4), Val(11))
    variables = seed_duals(gas_local_values(point, view, Val(4), Val(11)))
    pressure_a = variables[1]
    pressure_b = variables[3]
    mass_flow = variables[5]
    inner_total_enthalpy = variables[8]
    restriction_pressure = variables[11]
    restriction_temperature = variables[12]
    port_temperature_a = variables[13]
    port_temperature_b = variables[14]
    velocity = variables[15]

    if component.variable_area
        restriction_m2 = min(max(input(point, view, 1), component.minimum_area_m2), component.maximum_area_m2)
    else
        restriction_m2 = component.restriction_area_m2
    end
    area_ratio = restriction_m2 / component.area_m2
    discharge = component.discharge_coefficient
    enthalpy_scale = gas_enthalpy_scale(gas)

    # 조임과 포트 쪽의 밀도, 조임의 음속.
    density_a = gas_density(gas, port_temperature_a, pressure_a)
    density_b = gas_density(gas, port_temperature_b, pressure_b)
    density_r = gas_density(gas, restriction_temperature, restriction_pressure)
    sound_speed_r = gas_sound_speed(gas, restriction_temperature, restriction_pressure)

    # 층류 압력차 Δp_lam = p̄ (1 − B_lam). 반복 중 p̄ ≤ p_min이면 p_min을 쓴다.
    average_pressure = (pressure_a + pressure_b) / 2
    if average_pressure < gas.minimum_pressure_Pa
        average_pressure = gas.minimum_pressure_Pa + zero(average_pressure)
    end
    laminar_drop = average_pressure * (1 - component.laminar_pressure_ratio)
    laminar_term = (1 - area_ratio)^2 * 2 * laminar_drop / density_r

    # 갈래: 해에서 v_R의 부호는 Δp = p_A − p_B의 부호다.
    drop = pressure_a - pressure_b
    forward = drop >= 0
    ratio_ra = density_r / density_a
    ratio_rb = density_r / density_b
    if forward
        upstream_ratio = ratio_ra
        downstream_ratio = ratio_rb
    else
        upstream_ratio = ratio_rb
        downstream_ratio = ratio_ra
    end
    # K_tur = (1 + r)(1 − r ρ_R/ρ_up) − 2r (1 − r ρ_R/ρ_down).
    turbulent_factor = (1 + area_ratio) * (1 - upstream_ratio * area_ratio) -
        2 * area_ratio * (1 - downstream_ratio * area_ratio)

    # 막힘 압력차와 blend로 이은 압력차 Δp_b (부호는 Δp의 부호).
    choked_factor = sqrt((turbulent_factor * sound_speed_r)^2 + laminar_term)
    choked_drop = density_r * choked_factor * sound_speed_r / 2
    drop_magnitude = forward ? drop : -drop
    blended_magnitude = smooth_blend(drop_magnitude, choked_drop, (1 - GAS_CHOKED_TOLERANCE) * choked_drop,
        choked_drop, drop_magnitude)
    blended_drop = forward ? blended_magnitude : -blended_magnitude

    # 식 11 (속도): ½ ρ_R v √((K_tur v)² + c²) = Δp_b를 v에 대해 푼 꼴.
    # ½ ρ_R K_tur v √(v² + (c/K_tur)²) = Δp_b이므로 v = g(Δp_b; ½ ρ_R K_tur, c/K_tur).
    velocity_equation = velocity - inverse_quadratic_value(blended_drop, density_r * turbulent_factor / 2,
        sqrt(laminar_term) / turbulent_factor)
    if component.nozzle_flow
        # 밸브 블록: 속도 식 대신 이상 노즐 유량 식을 둔다. 속도, 조임 압력과 온도는 나머지 식이 정한다.
        specific_heat = gas_specific_heat(gas)
        heat_ratio = specific_heat / (specific_heat - specific_gas_constant(gas.model))
        velocity_equation = (mass_flow - nozzle_valve_flow(pressure_a, pressure_b, density_a, density_b, heat_ratio,
            restriction_m2, component.area_m2, discharge, component.laminar_pressure_ratio)) /
            (discharge * density_r * restriction_m2)
    end
    # 식 1 (질량): ṁ − C_d ρ_R v_R S_R = 0.
    flow_equation = mass_flow - discharge * density_r * velocity * restriction_m2
    # 식 2: Φ_A + Φ_B = 0.
    balance_equation = variables[6] + variables[7]
    # 식 3~6: 두 포트의 대류.
    energy_a, energy_b, outlet_a, outlet_b = gas_two_port_convection(gas, component.area_m2, component.area_m2,
        variables)
    # 식 7 (압력 회복): ½ ρ_R v² (1 + r)(1 − r ρ_R/ρ_up) − (p_in − p_R) = 0.
    recovery_drop = density_r * velocity^2 * (1 + area_ratio) * (1 - upstream_ratio * area_ratio) / 2
    inlet_pressure = smooth_blend(pressure_b, pressure_a, -laminar_drop, laminar_drop, drop)
    recovery_equation = recovery_drop - (inlet_pressure - restriction_pressure)
    if component.nozzle_flow
        # 밸브 블록의 조임 압력은 유량에 쓰지 않는다. 압력 회복 식은 유량이 크면 해가 없을 수 있어 p_R = p_in으로 둔다.
        recovery_equation = restriction_pressure - inlet_pressure
    end
    # 식 8~10 (전엔탈피, c_p로 나눈 K 단위): ht_R, ht_A, ht_B = ht_I.
    # 밸브 블록의 포트 속도는 유량 계수로 나누지 않는다 (볼 밸브의 Simscape 기록과 맞는 꼴).
    port_discharge = component.nozzle_flow ? 1.0 : discharge
    port_velocity_a = mass_flow / (port_discharge * density_a * component.area_m2)
    port_velocity_b = mass_flow / (port_discharge * density_b * component.area_m2)
    restriction_equation = (gas_enthalpy(gas, restriction_temperature, restriction_pressure) + velocity^2 / 2 - inner_total_enthalpy) /
        enthalpy_scale
    port_equation_a = (gas_enthalpy(gas, port_temperature_a, pressure_a) + port_velocity_a^2 / 2 - inner_total_enthalpy) /
        enthalpy_scale
    port_equation_b = (gas_enthalpy(gas, port_temperature_b, pressure_b) + port_velocity_b^2 / 2 - inner_total_enthalpy) /
        enthalpy_scale
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (flow_equation, balance_equation, energy_a, energy_b, outlet_a, outlet_b, recovery_equation,
            restriction_equation, port_equation_a, port_equation_b, velocity_equation))
    return nothing
end

"""
    ConstantVolumeChamberG(; volume_m3=1e-3, port_count=1, area_A_m2=0.01, area_B_m2=0.01, area_C_m2=0.01,
        area_D_m2=0.01, initial_pressure_Pa=101325, initial_temperature_K=293.15)

부피 V [m³]의 기체 압력 p와 온도 T (상태)를 둔다. 절점 이름 순서는 (A, B, C, D 중 쓰는 포트, 열 포트 H)다.
모든 기체 포트의 압력은 p다. 열 포트 H의 온도는 T이고 H에서 들어오는 열유량은 Q다.
완전 기체에서 (표로 준 기체는 `gas_volume_slopes`) 들어오는 유량의 합 Σṁ, 에너지 유량의 합 ΣΦ에 대해
- 질량: ṗ V ρ/p − Ṫ V ρ/T = Σṁ,
- 에너지: ṗ V (h/(Z R T) − 1) + Ṫ V ρ (c_p − h/T) = ΣΦ + Q다.
각 포트의 대류는 체적실 전엔탈피 ht_I = h(T) + (ṁ/(S ρ))²/2를 쓴다.
내부 미지수: 포트마다 (ṁ, Φ, T_out), 마지막에 Q. 검사: V, 면적, 시작 압력과 온도 > 0, 포트 수 1~4.
"""
struct ConstantVolumeChamberG <: Component
    volume_m3::Float64
    areas_m2::Vector{Float64}
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    gas::GasProperties
end

function ConstantVolumeChamberG(; volume_m3=1e-3, port_count=1, area_A_m2=0.01, area_B_m2=0.01,
        area_C_m2=0.01, area_D_m2=0.01, initial_pressure_Pa=101325, initial_temperature_K=293.15)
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
    areas = collect(all_areas[1:port_count])
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    initial_temperature_K = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    return ConstantVolumeChamberG(volume_m3, areas, initial_pressure_Pa, initial_temperature_K, DEFAULT_GAS)
end

function with_domain_parameters(component::ConstantVolumeChamberG, port_parameters)
    return ConstantVolumeChamberG(component.volume_m3, component.areas_m2, component.initial_pressure_Pa,
        component.initial_temperature_K, port_parameters[1])
end

chamber_port_count(component::ConstantVolumeChamberG) = length(component.areas_m2)

function port_domains(component::ConstantVolumeChamberG)
    gas_ports = ntuple(i -> isodd(i) ? Gas : GasEnergy, 2 * chamber_port_count(component))
    return (gas_ports..., Thermal)
end

function port_node_suffixes(component::ConstantVolumeChamberG)
    gas_ports = ntuple(i -> isodd(i) ? "" : THERMAL_LIQUID_ENERGY_SUFFIX, 2 * chamber_port_count(component))
    return (gas_ports..., "")
end

component_states(::ConstantVolumeChamberG) = 2
component_internals(component::ConstantVolumeChamberG) = 3 * chamber_port_count(component) + 1
has_state_dependent_coefficients(::ConstantVolumeChamberG) = true
is_linear(::ConstantVolumeChamberG) = false
initial_states(component::ConstantVolumeChamberG) = [component.initial_pressure_Pa, component.initial_temperature_K]

function initial_internals(component::ConstantVolumeChamberG)
    values = Float64[]
    for _ in 1:chamber_port_count(component)
        append!(values, (0.0, 0.0, component.initial_temperature_K))
    end
    push!(values, 0.0)
    return values
end

# 체적실: 포트마다 [ṁ, Φ, T_out], 마지막에 Q.
function limit_newton_step!(component::ConstantVolumeChamberG, view, p, step)
    port_count = chamber_port_count(component)
    clip_port_temperature_steps!(step, view, port_count)
    for k in 1:port_count
        clip_newton_step!(step, view.internals[3k], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::ConstantVolumeChamberG, view, point, mode)
    gas = component.gas
    chamber_pressure_Pa = state(point, view, 1)
    chamber_temperature_K = state(point, view, 2)
    chamber_density = gas_density(gas, chamber_temperature_K, chamber_pressure_Pa)
    chamber_enthalpy = gas_enthalpy(gas, chamber_temperature_K, chamber_pressure_Pa)
    internals = view.internals
    for k in 1:chamber_port_count(component)
        mass_port = 2 * k - 1
        energy_port = 2 * k
        flow_column = internals[3 * k - 2]
        energy_column = internals[3 * k - 1]
        outlet_column = internals[3 * k]
        columns = (port_node(view, mass_port), port_node(view, energy_port), flow_column, energy_column,
            outlet_column)
        values = (across(point, view, mass_port), across(point, view, energy_port), point.z[flow_column],
            point.z[energy_column], point.z[outlet_column])
        pressure, temperature, mass_flow, energy_flow, outlet_temperature = seed_duals(values)

        add_flow!(residual, view, mass_port, mass_flow.value)
        add_flow!(residual, view, energy_port, energy_flow.value)
        add_jacobian!(jacobian, port_node(view, mass_port), flow_column, 1.0)
        add_jacobian!(jacobian, port_node(view, energy_port), energy_column, 1.0)

        # 포트 압력 = 체적실 압력.
        pressure_equation = pressure - chamber_pressure_Pa
        # 포트 대류: 체적실 전엔탈피는 포트 유량의 운동 에너지를 더한다.
        area_m2 = component.areas_m2[k]
        inner_total_enthalpy = chamber_enthalpy + (mass_flow / (area_m2 * chamber_density))^2 / 2
        energy_equation, outlet_equation = gas_port_convection(gas, area_m2, pressure, temperature, mass_flow,
            energy_flow, outlet_temperature, inner_total_enthalpy)
        stamp_dual_rows!(residual, jacobian, (flow_column, energy_column, outlet_column), columns,
            (pressure_equation, energy_equation, outlet_equation))
    end
    # 열 포트: T_H = T, 들어오는 열유량 Q.
    heat_port = 2 * chamber_port_count(component) + 1
    heat_column = internals[end]
    add_flow!(residual, view, heat_port, point.z[heat_column])
    add_jacobian!(jacobian, port_node(view, heat_port), heat_column, 1.0)
    residual[heat_column] += across(point, view, heat_port) - chamber_temperature_K
    add_jacobian!(jacobian, heat_column, port_node(view, heat_port), 1.0)
    return nothing
end

"""
    gas_chamber_rates(gas, volume_m3, pressure_Pa, temperature_K, mass_inflow_kg_s, energy_inflow_W)

기체 체적실의 (ṗ [Pa/s], Ṫ [K/s])를 2 × 2 선형식으로 푼다.
V [∂ρ/∂p, ∂ρ/∂T; ∂(ρu)/∂p, ∂(ρu)/∂T] [ṗ; Ṫ] = [Σṁ; ΣΦ + Q] (`gas_volume_slopes`).
첫 행은 m = ρV, 둘째 행은 U = (ρh − p)V의 시간 미분이다.
"""
function gas_chamber_rates(gas::GasProperties, volume_m3, pressure_Pa, temperature_K, mass_inflow_kg_s,
        energy_inflow_W)
    mass_p, mass_T, energy_p, energy_T = volume_m3 .* gas_volume_slopes(gas.model, temperature_K, pressure_Pa)
    determinant = mass_p * energy_T - mass_T * energy_p
    pressure_rate = (energy_T * mass_inflow_kg_s - mass_T * energy_inflow_W) / determinant
    temperature_rate = (mass_p * energy_inflow_W - energy_p * mass_inflow_kg_s) / determinant
    return pressure_rate, temperature_rate
end

@inline function state_derivatives!(dx, component::ConstantVolumeChamberG, view, point, mode)
    mass_inflow_kg_s = 0.0
    energy_inflow_W = point.z[view.internals[end]]
    for k in 1:chamber_port_count(component)
        mass_inflow_kg_s += point.z[view.internals[3 * k - 2]]
        energy_inflow_W += point.z[view.internals[3 * k - 1]]
    end
    pressure_rate, temperature_rate = gas_chamber_rates(component.gas, component.volume_m3,
        state(point, view, 1), state(point, view, 2), mass_inflow_kg_s, energy_inflow_W)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    return nothing
end
