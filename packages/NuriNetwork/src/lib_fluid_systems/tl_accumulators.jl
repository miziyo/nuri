# 열액체 축압기와 탱크 (Simscape Fluids Gas-Charged Accumulator (TL), Tank (TL)).
# 식은 MathWorks 문서를 따른다 (원본 .ssc는 암호화). 포트로 들어가는 질량·에너지 유량이 양이다.
# 액체 포트는 (질량 절점 "", 에너지 절점 접미사) 두 절점이고, 열 포트 H는 마지막 포트다.

"""
    GasChargedAccumulatorTL(; capacity_m3=8e-3, dead_volume_m3=4e-5, precharge_gauge_Pa=0,
        specific_heat_ratio=1.4, area_m2=0.01, stiffness_Pa_m3=1e10, damping_Pa_s_m6=1e10,
        initial_liquid_volume_m3=0, initial_pressure_Pa=nothing, initial_temperature_K=293.15)

Simscape Gas-Charged Accumulator (TL)이다. 상태는 액체 부피 V_L과 액체 온도 T다. V_G = V_T − V_L,
V_C = V_T − V_dead, 기체는 폴리트로프: p_G = p_pr (V_T/V_G)^k, p_pr = 게이지 충전 압력 + 대기압.
액체 압력 p_L = p_G + p_HS, 포트 압력 p_A = p_L. 멈춤 (ṁ⁺ = max(ṁ, 0), ṁ⁻ = min(ṁ, 0)):
p_HS = (V_L − V_C)(K_s + K_d ṁ⁺/ρ) (V_L ≥ V_C), V_L (K_s − K_d ṁ⁻/ρ) (V_L ≤ 0), 그 밖에는 0.
질량: ρ V_L (ṗ_L/β − α Ṫ) + ρ V̇_L = ṁ_A, ṗ_L = S V̇_L. S = k p_G/V_G에 멈춤 안에서는 K_s ± K_d ṁ/ρ를 더한다.
에너지: d(ρ u V_L)/dt = Φ_A + Q_H, 곧 V_L (ṗ_L (ρh/β − Tα) + Ṫ ρ (c_p − hα)) + ρ u V̇_L = Φ_A + Q_H.
물성 (ρ, u, β, α, c_p)은 (T, 정적 압력 p_G + K_s 멈춤 항)에서 계산한다 (감쇠 항은 물성에 넣지 않는다, 추정).
포트 대류는 액체 내부 에너지 u를 쓴다. 열 포트 H의 온도는 T다.
내부 미지수: (ṁ, Φ, 풍상 온도 T_c, Q). 검사: V_T > 0, 0 < V_dead < V_T, 게이지 압력 ≥ 0, k ≥ 1, 면적 > 0, K_s > 0, K_d ≥ 0.
"""
struct GasChargedAccumulatorTL <: Component
    capacity_m3::Float64
    dead_volume_m3::Float64
    precharge_gauge_Pa::Float64
    specific_heat_ratio::Float64
    area_m2::Float64
    stiffness_Pa_m3::Float64
    damping_Pa_s_m6::Float64
    initial_liquid_volume_m3::Float64
    initial_pressure_Pa::Union{Nothing, Float64}
    initial_temperature_K::Float64
    fluid::ThermalLiquidFluid
end

function GasChargedAccumulatorTL(; capacity_m3=8e-3, dead_volume_m3=4e-5, precharge_gauge_Pa=0,
        specific_heat_ratio=1.4, area_m2=0.01, stiffness_Pa_m3=1e10, damping_Pa_s_m6=1e10,
        initial_liquid_volume_m3=0, initial_pressure_Pa=nothing, initial_temperature_K=293.15)
    capacity_m3 = positive_liquid_parameter(capacity_m3, :capacity_m3)
    dead_volume_m3 = positive_liquid_parameter(dead_volume_m3, :dead_volume_m3)
    if dead_volume_m3 >= capacity_m3
        throw(ArgumentError("dead_volume_m3 must be smaller than capacity_m3"))
    end
    precharge_gauge_Pa = liquid_parameter(precharge_gauge_Pa, :precharge_gauge_Pa)
    if precharge_gauge_Pa < 0
        throw(ArgumentError("precharge_gauge_Pa must be non-negative"))
    end
    specific_heat_ratio = liquid_parameter(specific_heat_ratio, :specific_heat_ratio)
    if specific_heat_ratio < 1
        throw(ArgumentError("specific_heat_ratio must be at least 1"))
    end
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    stiffness_Pa_m3 = positive_liquid_parameter(stiffness_Pa_m3, :stiffness_Pa_m3)
    damping_Pa_s_m6 = liquid_parameter(damping_Pa_s_m6, :damping_Pa_s_m6)
    if damping_Pa_s_m6 < 0
        throw(ArgumentError("damping_Pa_s_m6 must be non-negative"))
    end
    initial_liquid_volume_m3 = liquid_parameter(initial_liquid_volume_m3, :initial_liquid_volume_m3)
    initial_pressure_Pa = accumulator_initial_pressure(initial_pressure_Pa)
    initial_temperature_K = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    return GasChargedAccumulatorTL(capacity_m3, dead_volume_m3, precharge_gauge_Pa, specific_heat_ratio, area_m2,
        stiffness_Pa_m3, damping_Pa_s_m6, initial_liquid_volume_m3, initial_pressure_Pa, initial_temperature_K,
        DEFAULT_THERMAL_LIQUID)
end

function with_domain_parameters(component::GasChargedAccumulatorTL, port_parameters)
    return GasChargedAccumulatorTL(component.capacity_m3, component.dead_volume_m3, component.precharge_gauge_Pa,
        component.specific_heat_ratio, component.area_m2, component.stiffness_Pa_m3, component.damping_Pa_s_m6,
        component.initial_liquid_volume_m3, component.initial_pressure_Pa, component.initial_temperature_K,
        port_parameters[1])
end

port_domains(::GasChargedAccumulatorTL) = (ThermalLiquid, ThermalLiquidEnergy, Thermal)
port_node_suffixes(::GasChargedAccumulatorTL) = ("", THERMAL_LIQUID_ENERGY_SUFFIX, "")
component_states(::GasChargedAccumulatorTL) = 2
component_internals(::GasChargedAccumulatorTL) = 4
has_state_dependent_coefficients(::GasChargedAccumulatorTL) = true
is_linear(::GasChargedAccumulatorTL) = false

function initial_internals(component::GasChargedAccumulatorTL)
    return [0.0, 0.0, component.initial_temperature_K, 0.0]
end

function limit_newton_step!(component::GasChargedAccumulatorTL, view, p, step)
    clip_port_temperature_steps!(step, view, 1)
    clip_newton_step!(step, view.internals[3], TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end

"""
    tl_accumulator_static_pressure(component, liquid_volume_m3)

감쇠를 뺀 액체 압력 p_s = p_G + K_s 멈춤 항과 기울기 dp_s/dV_L을 반환한다.
기체 부피는 수치 보호를 위해 V_G ≥ 1e-12 V_T로 자른다.
"""
function tl_accumulator_static_pressure(component::GasChargedAccumulatorTL, liquid_volume_m3)
    total_volume = component.capacity_m3
    precharge_Pa = component.precharge_gauge_Pa + component.fluid.atmospheric_pressure_Pa
    gas_volume = max(total_volume - liquid_volume_m3, 1e-12 * total_volume)
    gas_pressure = precharge_Pa * (total_volume / gas_volume)^component.specific_heat_ratio
    pressure = gas_pressure
    slope = component.specific_heat_ratio * gas_pressure / gas_volume
    liquid_capacity = component.capacity_m3 - component.dead_volume_m3
    if liquid_volume_m3 >= liquid_capacity
        pressure += component.stiffness_Pa_m3 * (liquid_volume_m3 - liquid_capacity)
        slope += component.stiffness_Pa_m3
    elseif liquid_volume_m3 <= 0
        pressure += component.stiffness_Pa_m3 * liquid_volume_m3
        slope += component.stiffness_Pa_m3
    end
    return pressure, slope
end

# 멈춤 감쇠 압력 p_d와 기울기 (∂p_d/∂ṁ, 유효 강성에 더할 ∂p_d/∂V_L).
function tl_accumulator_damping(component::GasChargedAccumulatorTL, liquid_volume_m3, mass_flow_kg_s, density)
    liquid_capacity = component.capacity_m3 - component.dead_volume_m3
    coefficient = component.damping_Pa_s_m6 / density
    if liquid_volume_m3 >= liquid_capacity && mass_flow_kg_s > 0
        displacement = liquid_volume_m3 - liquid_capacity
        return displacement * coefficient * mass_flow_kg_s, displacement * coefficient, coefficient * mass_flow_kg_s
    end
    if liquid_volume_m3 <= 0 && mass_flow_kg_s < 0
        return -liquid_volume_m3 * coefficient * mass_flow_kg_s, -liquid_volume_m3 * coefficient,
            -coefficient * mass_flow_kg_s
    end
    return 0.0, 0.0, 0.0
end

function initial_states(component::GasChargedAccumulatorTL)
    temperature_K = component.initial_temperature_K
    if isnothing(component.initial_pressure_Pa)
        return [component.initial_liquid_volume_m3, temperature_K]
    end
    target_Pa = component.initial_pressure_Pa
    lower = -component.capacity_m3
    upper = component.capacity_m3
    while first(tl_accumulator_static_pressure(component, lower)) > target_Pa
        lower *= 2
    end
    for _ in 1:200
        middle = (lower + upper) / 2
        if first(tl_accumulator_static_pressure(component, middle)) > target_Pa
            upper = middle
        else
            lower = middle
        end
        if upper - lower <= 1e-16 * component.capacity_m3
            break
        end
    end
    return [(lower + upper) / 2, temperature_K]
end

@inline function evaluate!(residual, jacobian, component::GasChargedAccumulatorTL, view, point, mode)
    fluid = component.fluid
    liquid_volume_m3 = state(point, view, 1)
    temperature_K = state(point, view, 2)
    static_Pa, _ = tl_accumulator_static_pressure(component, liquid_volume_m3)
    density = tl_density(fluid, temperature_K, static_Pa).value
    inner_energy_J_kg = tl_internal_energy(fluid, temperature_K, static_Pa).value
    columns = view.internals
    flow_column = columns[1]
    energy_column = columns[2]
    temperature_column = columns[3]
    heat_column = columns[4]
    mass_flow_kg_s = point.z[flow_column]
    energy_flow_W = point.z[energy_column]

    add_flow!(residual, view, 1, mass_flow_kg_s)
    add_flow!(residual, view, 2, energy_flow_W)
    add_jacobian!(jacobian, port_node(view, 1), flow_column, 1.0)
    add_jacobian!(jacobian, port_node(view, 2), energy_column, 1.0)

    # 포트 압력 p_A = p_s + p_d(ṁ).
    damping_Pa, damping_flow_slope, _ = tl_accumulator_damping(component, liquid_volume_m3, mass_flow_kg_s, density)
    residual[flow_column] += across(point, view, 1) - static_Pa - damping_Pa
    add_jacobian!(jacobian, flow_column, port_node(view, 1), 1.0)
    add_jacobian!(jacobian, flow_column, flow_column, -damping_flow_slope)

    convection = ConvectionColumns(flow_column, energy_column, temperature_column, 0)
    evaluate_port_convection!(residual, jacobian, fluid, port_conductance(fluid, component.area_m2), view, point,
        convection, 1.0, mass_flow_kg_s, energy_flow_W, point.z[temperature_column], inner_energy_J_kg,
        energy_column, temperature_column, 1, 2)

    # 열 포트: T_H = T, 들어오는 열유량 Q.
    add_flow!(residual, view, 3, point.z[heat_column])
    add_jacobian!(jacobian, port_node(view, 3), heat_column, 1.0)
    residual[heat_column] += across(point, view, 3) - temperature_K
    add_jacobian!(jacobian, heat_column, port_node(view, 3), 1.0)
    return nothing
end

@inline function state_derivatives!(dx, component::GasChargedAccumulatorTL, view, point, mode)
    fluid = component.fluid
    liquid_volume_m3 = state(point, view, 1)
    temperature_K = state(point, view, 2)
    mass_flow_kg_s = point.z[view.internals[1]]
    energy_inflow_W = point.z[view.internals[2]] + point.z[view.internals[4]]
    static_Pa, static_slope = tl_accumulator_static_pressure(component, liquid_volume_m3)
    density = tl_density(fluid, temperature_K, static_Pa).value
    inner_energy = tl_internal_energy(fluid, temperature_K, static_Pa).value
    bulk_modulus = tl_bulk_modulus(fluid, temperature_K, static_Pa).value
    expansion = tl_expansion(fluid, temperature_K, static_Pa).value
    specific_heat = tl_specific_heat(fluid, temperature_K, static_Pa).value
    enthalpy = inner_energy + static_Pa / density
    _, _, damping_stiffness = tl_accumulator_damping(component, liquid_volume_m3, mass_flow_kg_s, density)
    stiffness = static_slope + damping_stiffness
    # [ρV S/β + ρ, −ρVα; V S (ρh/β − Tα) + ρu, ρV (c_p − hα)] [V̇; Ṫ] = [ṁ; Φ + Q].
    mass_V = density * liquid_volume_m3 * stiffness / bulk_modulus + density
    mass_T = -density * liquid_volume_m3 * expansion
    energy_V = liquid_volume_m3 * stiffness * (density * enthalpy / bulk_modulus - temperature_K * expansion) +
        density * inner_energy
    energy_T = density * liquid_volume_m3 * (specific_heat - enthalpy * expansion)
    determinant = mass_V * energy_T - mass_T * energy_V
    dx[view.states[1]] = (energy_T * mass_flow_kg_s - mass_T * energy_inflow_W) / determinant
    dx[view.states[2]] = (mass_V * energy_inflow_W - energy_V * mass_flow_kg_s) / determinant
    return nothing
end

# ---------------------------------------------------------------------------
# 탱크 (TL)
# ---------------------------------------------------------------------------

"""
    TankTL(; inlet_heights_m=[0.1], inlet_areas_m2=[0.01], pressure_spec=:atmospheric, tank_pressure_Pa=101325,
        volume_spec=:constant_area, tank_area_m2=1, level_table_m=[0, 3, 5], volume_table_m3=[0, 4, 6],
        gravity_m_s2=9.81, initial_volume_m3=1, initial_temperature_K=293.15)

Simscape Tank (TL)이다. 포트는 입구 N개 (각 질량·에너지 절점)와 열 포트 H다. 상태는 액체 질량 M과 온도 T다.
탱크 압력 P는 `TankIL`과 같다 (대기압, 지정, 입력). 부피 V = M/ρ(T, P)에 대해
- 질량: dM/dt = Σ ṁ_i. 빈 탱크 모드에서는 0이다 (`TankIL`과 같다),
- 에너지: M c_p Ṫ = Σ Φ_i − h Σ ṁ_i + Q (문서 식 M(c_p − hα)Ṫ = ΣΦ − (Σṁ + MαṪ)h + Q를 정리), h = u + P/ρ다.
포트 i 압력: p_i + p_dyn,i = P + ρ g max(L − h_i, 0), 나가는 흐름에서 p_dyn,i = ṁ_i²/(2 ρ(T, P) A_i²).
시작 질량 M(0) = ρ(T₀, P₀) V(0), P₀는 `TankIL`과 같다.
포트 대류는 탱크 내부 에너지 u(T, P)를 쓴다. 열 포트 H의 온도는 T다. 출력: (V [m³], L [m], T [K]).
내부 미지수: 포트마다 (ṁ, Φ, T_c), 마지막에 Q. 검사는 `TankIL`과 같고 시작 온도 > 0이다.
"""
struct TankTL{N} <: Component
    tank::TankIL{N}
    initial_temperature_K::Float64
    fluid::ThermalLiquidFluid
end

function TankTL(; initial_temperature_K=293.15, keywords...)
    tank = TankIL(; keywords...)
    initial_temperature_K = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    return TankTL(tank, initial_temperature_K, DEFAULT_THERMAL_LIQUID)
end

function with_domain_parameters(component::TankTL{N}, port_parameters) where {N}
    return TankTL{N}(component.tank, component.initial_temperature_K, port_parameters[1])
end

function port_domains(::TankTL{N}) where {N}
    liquid_ports = ntuple(i -> isodd(i) ? ThermalLiquid : ThermalLiquidEnergy, 2N)
    return (liquid_ports..., Thermal)
end

function port_node_suffixes(::TankTL{N}) where {N}
    liquid_ports = ntuple(i -> isodd(i) ? "" : THERMAL_LIQUID_ENERGY_SUFFIX, 2N)
    return (liquid_ports..., "")
end

component_states(::TankTL) = 2
component_internals(::TankTL{N}) where {N} = 3N + 1
component_inputs(component::TankTL) = component_inputs(component.tank)
component_outputs(::TankTL) = 3
is_linear(::TankTL) = false
has_state_dependent_coefficients(::TankTL) = true
component_guards(::TankTL) = 1
guard_directions(::TankTL) = (1,)
next_mode(::TankTL, mode, guard) = 1 - mode

# 빈 탱크 모드는 `TankIL`과 같다: 모드 0은 −M, 모드 1은 Σ ṁ를 감시한다.
@inline function guards!(g, component::TankTL{N}, view, point, mode) where {N}
    if mode == 1
        total_flow = 0.0
        for i in 1:N
            total_flow += point.z[view.internals[3i - 2]]
        end
        g[view.guards[1]] = total_flow
        return nothing
    end
    g[view.guards[1]] = -state(point, view, 1)
    return nothing
end
function initial_states(component::TankTL)
    temperature_K = component.initial_temperature_K
    pressure = tank_initial_pressure(component.tank, component.fluid.atmospheric_pressure_Pa)
    density = tl_density(component.fluid, temperature_K, pressure).value
    return [density * component.tank.initial_volume_m3, temperature_K]
end

function initial_internals(component::TankTL{N}) where {N}
    values = Float64[]
    for _ in 1:N
        append!(values, (0.0, 0.0, component.initial_temperature_K))
    end
    push!(values, 0.0)
    return values
end

function limit_newton_step!(component::TankTL{N}, view, p, step) where {N}
    clip_port_temperature_steps!(step, view, N)
    for k in 1:N
        clip_newton_step!(step, view.internals[3k], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

function tank_pressure(component::TankTL, view, point)
    if component.tank.pressure_spec === :input
        return input(point, view, 1)
    end
    if component.tank.pressure_spec === :specified
        return component.tank.tank_pressure_Pa
    end
    return component.fluid.atmospheric_pressure_Pa
end

@inline function evaluate!(residual, jacobian, component::TankTL{N}, view, point, mode) where {N}
    fluid = component.fluid
    tank = component.tank
    temperature_K = state(point, view, 2)
    pressure = tank_pressure(component, view, point)
    density = tl_density(fluid, temperature_K, pressure).value
    inner_energy_J_kg = tl_internal_energy(fluid, temperature_K, pressure).value
    level = tank_level(tank, state(point, view, 1) / density)
    columns = view.internals
    for i in 1:N
        mass_port = 2i - 1
        energy_port = 2i
        flow_column = columns[3i - 2]
        energy_column = columns[3i - 1]
        temperature_column = columns[3i]
        mass_flow_kg_s = point.z[flow_column]
        energy_flow_W = point.z[energy_column]

        add_flow!(residual, view, mass_port, mass_flow_kg_s)
        add_flow!(residual, view, energy_port, energy_flow_W)
        add_jacobian!(jacobian, port_node(view, mass_port), flow_column, 1.0)
        add_jacobian!(jacobian, port_node(view, energy_port), energy_column, 1.0)

        # p_i − P − ρ g max(L − h_i, 0) + [ṁ < 0] ṁ²/(2 ρ(T, P) A²) = 0.
        port_pressure = across(point, view, mass_port)
        depth = max(level - tank.inlet_heights_m[i], 0.0)
        equation = port_pressure - pressure - density * tank.gravity_m_s2 * depth
        pressure_slope = 1.0
        flow_slope = 0.0
        if mass_flow_kg_s < 0
            area_squared = tank.inlet_areas_m2[i]^2
            equation += mass_flow_kg_s^2 / (2 * density * area_squared)
            flow_slope = mass_flow_kg_s / (density * area_squared)
        end
        residual[flow_column] += equation
        add_jacobian!(jacobian, flow_column, port_node(view, mass_port), pressure_slope)
        add_jacobian!(jacobian, flow_column, flow_column, flow_slope)

        convection = ConvectionColumns(flow_column, energy_column, temperature_column, 0)
        evaluate_port_convection!(residual, jacobian, fluid, port_conductance(fluid, tank.inlet_areas_m2[i]), view,
            point, convection, 1.0, mass_flow_kg_s, energy_flow_W, point.z[temperature_column], inner_energy_J_kg,
            energy_column, temperature_column, mass_port, energy_port)
    end
    heat_port = 2N + 1
    heat_column = columns[end]
    add_flow!(residual, view, heat_port, point.z[heat_column])
    add_jacobian!(jacobian, port_node(view, heat_port), heat_column, 1.0)
    residual[heat_column] += across(point, view, heat_port) - temperature_K
    add_jacobian!(jacobian, heat_column, port_node(view, heat_port), 1.0)
    return nothing
end

@inline function state_derivatives!(dx, component::TankTL{N}, view, point, mode) where {N}
    fluid = component.fluid
    mass_kg = state(point, view, 1)
    temperature_K = state(point, view, 2)
    pressure = tank_pressure(component, view, point)
    mass_inflow_kg_s = 0.0
    energy_inflow_W = point.z[view.internals[end]]
    for i in 1:N
        mass_inflow_kg_s += point.z[view.internals[3i - 2]]
        energy_inflow_W += point.z[view.internals[3i - 1]]
    end
    density = tl_density(fluid, temperature_K, pressure).value
    inner_energy = tl_internal_energy(fluid, temperature_K, pressure).value
    specific_heat = tl_specific_heat(fluid, temperature_K, pressure).value
    enthalpy = inner_energy + pressure / density
    dx[view.states[2]] = (energy_inflow_W - enthalpy * mass_inflow_kg_s) / (mass_kg * specific_heat)
    # 빈 탱크 (모드 1)는 더 비지 않는다.
    if mode == 1
        mass_inflow_kg_s = 0.0
    end
    dx[view.states[1]] = mass_inflow_kg_s
    return nothing
end

@inline function component_outputs!(y, component::TankTL, view, point, mode)
    temperature_K = state(point, view, 2)
    density = tl_density(component.fluid, temperature_K, tank_pressure(component, view, point)).value
    volume_m3 = state(point, view, 1) / density
    y[view.outputs[1]] = volume_m3
    y[view.outputs[2]] = tank_level(component.tank, volume_m3)
    y[view.outputs[3]] = temperature_K
    return nothing
end
