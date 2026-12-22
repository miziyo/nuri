# 등온 액체 축압기와 탱크 (Simscape Fluids Gas-Charged Accumulator (IL), Spring-Loaded Accumulator (IL), Tank (IL)).
# 식은 MathWorks 문서를 따른다 (원본 .ssc는 암호화). 포트로 들어가는 질량 유량이 양이다.
# 축압기와 탱크의 상태는 액체 부피 V_L [m³] 하나다. 포트 질량 유량 ṁ는 내부 미지수다.

# 축압기 종류: 기체 충전은 (V_T, V_dead, p_pr, k)를, 스프링은 (V_C, p_pr, p_max)를 쓴다.
const ACCUMULATOR_KINDS = (:gas, :spring)

"""
    AccumulatorIL

등온 액체 축압기다. K는 `:gas` (기체 충전) 또는 `:spring` (스프링)이다.
`GasChargedAccumulatorIL`과 `SpringLoadedAccumulatorIL`로 만든다.
"""
struct AccumulatorIL{K} <: Component
    capacity_m3::Float64
    dead_volume_m3::Float64
    preload_pressure_Pa::Float64
    specific_heat_ratio::Float64
    full_pressure_Pa::Float64
    stiffness_Pa_m3::Float64
    dynamic_compressibility::Bool
    initial_liquid_volume_m3::Float64
    initial_pressure_Pa::Union{Nothing, Float64}
    fluid::IsothermalLiquidFluid
end


function accumulator_initial_pressure(initial_pressure_Pa)
    if isnothing(initial_pressure_Pa)
        return nothing
    end
    return positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
end

"""
    GasChargedAccumulatorIL(; capacity_m3=8e-3, dead_volume_m3=4e-5, precharge_pressure_Pa=1e6,
        specific_heat_ratio=1.4, stiffness_Pa_m3=1e10, dynamic_compressibility=true, initial_liquid_volume_m3=0,
        initial_pressure_Pa=nothing)

기체 충전 축압기 (Simscape Gas-Charged Accumulator (IL))다. 액체 부피 V_L (상태), 기체 부피 V_G = V_T − V_L,
액체 최대 부피 V_C = V_T − V_dead다. 기체는 폴리트로프 과정이다: p_G V_G^k = p_pr V_T^k.
액체 압력 p_I = p_G + p_HS이고 포트 압력은 p_A = p_I다. 멈춤 압력은
p_HS = K_s (V_L − V_C) (V_L ≥ V_C), K_s V_L (V_L ≤ 0), 그 밖에는 0이다.
질량 보존: 압축성이 있으면 (dρ/dp V_L dp_I/dV_L + ρ(p_I)) dV_L/dt = ṁ_A,
없으면 ρ₀ dV_L/dt = ṁ_A, ρ₀ = ρ(p_pr)다. dp_I/dV_L = k p_G/V_G (+ K_s, 멈춤 안)이다.
압력은 절대압이다 (Simscape 기본값 p_pr 1 MPa, PC 확인 2026-12-22).
시작 상태: initial_pressure_Pa가 있으면 p_I(V_L) = 그 값을 이분법으로 풀고, 없으면 initial_liquid_volume_m3다.
검사: V_T > 0, 0 < V_dead < V_T, p_pr > 0, k ≥ 1, K_s > 0.
"""
function GasChargedAccumulatorIL(; capacity_m3=8e-3, dead_volume_m3=4e-5, precharge_pressure_Pa=1e6,
        specific_heat_ratio=1.4, stiffness_Pa_m3=1e10, dynamic_compressibility=true, initial_liquid_volume_m3=0,
        initial_pressure_Pa=nothing)
    capacity_m3 = positive_liquid_parameter(capacity_m3, :capacity_m3)
    dead_volume_m3 = positive_liquid_parameter(dead_volume_m3, :dead_volume_m3)
    if dead_volume_m3 >= capacity_m3
        throw(ArgumentError("dead_volume_m3 must be smaller than capacity_m3"))
    end
    precharge_pressure_Pa = positive_liquid_parameter(precharge_pressure_Pa, :precharge_pressure_Pa)
    specific_heat_ratio = liquid_parameter(specific_heat_ratio, :specific_heat_ratio)
    if specific_heat_ratio < 1
        throw(ArgumentError("specific_heat_ratio must be at least 1"))
    end
    stiffness_Pa_m3 = positive_liquid_parameter(stiffness_Pa_m3, :stiffness_Pa_m3)
    initial_liquid_volume_m3 = liquid_parameter(initial_liquid_volume_m3, :initial_liquid_volume_m3)
    initial_pressure_Pa = accumulator_initial_pressure(initial_pressure_Pa)
    return AccumulatorIL{:gas}(capacity_m3, dead_volume_m3, precharge_pressure_Pa, specific_heat_ratio, 0.0,
        stiffness_Pa_m3, Bool(dynamic_compressibility), initial_liquid_volume_m3, initial_pressure_Pa,
        DEFAULT_ISOTHERMAL_LIQUID)
end

"""
    SpringLoadedAccumulatorIL(; capacity_m3=8e-3, preload_pressure_Pa=1e6, full_pressure_Pa=3e6,
        stiffness_Pa_m3=1e10, dynamic_compressibility=true, initial_liquid_volume_m3=0, initial_pressure_Pa=nothing)

스프링 축압기 (Simscape Spring-Loaded Accumulator (IL))다. 액체 부피 V_L (상태), 최대 부피 V_C다.
스프링 압력 p_spring = p_pr + K_spring V_L, K_spring = (p_max − p_pr)/V_C다.
액체 압력 p_I = p_spring + p_HS, 포트 압력 p_A = p_I다. p_HS는 기체 충전 축압기와 같다.
질량 보존: 압축성이 있으면 (dρ/dp V_L dp_I/dV_L + ρ(p_I)) dV_L/dt = ṁ_A, 없으면 ρ₀ dV_L/dt = ṁ_A,
ρ₀ = ρ(p_pr)다. dp_I/dV_L = K_spring (+ K_s, 멈춤 안)이다.
검사: V_C > 0, 0 < p_pr < p_max, K_s > 0.
"""
function SpringLoadedAccumulatorIL(; capacity_m3=8e-3, preload_pressure_Pa=1e6, full_pressure_Pa=3e6,
        stiffness_Pa_m3=1e10, dynamic_compressibility=true, initial_liquid_volume_m3=0, initial_pressure_Pa=nothing)
    capacity_m3 = positive_liquid_parameter(capacity_m3, :capacity_m3)
    preload_pressure_Pa = positive_liquid_parameter(preload_pressure_Pa, :preload_pressure_Pa)
    full_pressure_Pa = positive_liquid_parameter(full_pressure_Pa, :full_pressure_Pa)
    if full_pressure_Pa <= preload_pressure_Pa
        throw(ArgumentError("full_pressure_Pa must be larger than preload_pressure_Pa"))
    end
    stiffness_Pa_m3 = positive_liquid_parameter(stiffness_Pa_m3, :stiffness_Pa_m3)
    initial_liquid_volume_m3 = liquid_parameter(initial_liquid_volume_m3, :initial_liquid_volume_m3)
    initial_pressure_Pa = accumulator_initial_pressure(initial_pressure_Pa)
    return AccumulatorIL{:spring}(capacity_m3, 0.0, preload_pressure_Pa, 1.0, full_pressure_Pa, stiffness_Pa_m3,
        Bool(dynamic_compressibility), initial_liquid_volume_m3, initial_pressure_Pa, DEFAULT_ISOTHERMAL_LIQUID)
end

function with_domain_parameters(component::AccumulatorIL{K}, port_parameters) where {K}
    return AccumulatorIL{K}(component.capacity_m3, component.dead_volume_m3, component.preload_pressure_Pa,
        component.specific_heat_ratio, component.full_pressure_Pa, component.stiffness_Pa_m3,
        component.dynamic_compressibility, component.initial_liquid_volume_m3, component.initial_pressure_Pa,
        port_parameters[1])
end

port_domains(::AccumulatorIL) = (IsothermalLiquid,)
component_states(::AccumulatorIL) = 1
component_internals(::AccumulatorIL) = 1
has_state_dependent_coefficients(::AccumulatorIL) = true

# 액체가 찰 수 있는 최대 부피 V_C다.
accumulator_liquid_capacity(component::AccumulatorIL{:gas}) = component.capacity_m3 - component.dead_volume_m3
accumulator_liquid_capacity(component::AccumulatorIL{:spring}) = component.capacity_m3

# 압축성이 없을 때의 밀도 ρ₀ = ρ(p_pr)다.
accumulator_reference_density(component::AccumulatorIL) = liquid_density(component.fluid, component.preload_pressure_Pa)

"""
    accumulator_pressure(component, liquid_volume_m3)

액체 압력 p_I(V_L)과 기울기 dp_I/dV_L을 반환한다. 기체: p_G = p_pr (V_T/V_G)^k, dp_G/dV_L = k p_G/V_G.
스프링: p = p_pr + K_spring V_L. 두 경우 모두 멈춤 압력 p_HS와 기울기 K_s를 더한다.
기체 부피는 수치 보호를 위해 V_G ≥ 1e-12 V_T로 자른다.
"""
function accumulator_pressure(component::AccumulatorIL{K}, liquid_volume_m3) where {K}
    if K === :gas
        total_volume = component.capacity_m3
        gas_volume = max(total_volume - liquid_volume_m3, 1e-12 * total_volume)
        gas_pressure = component.preload_pressure_Pa * (total_volume / gas_volume)^component.specific_heat_ratio
        pressure = gas_pressure
        slope = component.specific_heat_ratio * gas_pressure / gas_volume
    else
        spring_stiffness = (component.full_pressure_Pa - component.preload_pressure_Pa) / component.capacity_m3
        pressure = component.preload_pressure_Pa + spring_stiffness * liquid_volume_m3
        slope = spring_stiffness
    end
    liquid_capacity = accumulator_liquid_capacity(component)
    if liquid_volume_m3 >= liquid_capacity
        pressure += component.stiffness_Pa_m3 * (liquid_volume_m3 - liquid_capacity)
        slope += component.stiffness_Pa_m3
    elseif liquid_volume_m3 <= 0
        pressure += component.stiffness_Pa_m3 * liquid_volume_m3
        slope += component.stiffness_Pa_m3
    end
    return pressure, slope
end

# p_I(V_L) = 목표 압력을 이분법으로 푼다. p_I는 V_L에 대해 단조 증가한다.
function accumulator_volume_at_pressure(component::AccumulatorIL, pressure_Pa)
    lower = -component.capacity_m3
    upper = component.capacity_m3
    while first(accumulator_pressure(component, lower)) > pressure_Pa
        lower *= 2
    end
    # 스프링 축압기는 멈춤 너머까지 넓힌다. 기체 축압기는 V_L → V_T에서 p_G → ∞다.
    while first(accumulator_pressure(component, upper)) < pressure_Pa
        upper *= 2
    end
    for _ in 1:200
        middle = (lower + upper) / 2
        if first(accumulator_pressure(component, middle)) > pressure_Pa
            upper = middle
        else
            lower = middle
        end
        if upper - lower <= 1e-16 * component.capacity_m3
            break
        end
    end
    return (lower + upper) / 2
end

function initial_states(component::AccumulatorIL)
    if isnothing(component.initial_pressure_Pa)
        return [component.initial_liquid_volume_m3]
    end
    return [accumulator_volume_at_pressure(component, component.initial_pressure_Pa)]
end

# 식: p_A − p_I(V_L) = 0. 포트 A의 흐름 행에 ṁ를 더한다.
@inline function evaluate!(residual, jacobian, component::AccumulatorIL, view, point, mode)
    mass_flow_kg_s = internal(point, view, 1)
    node = port_node(view, 1)
    row = view.internals[1]
    if node != 0
        residual[node] += mass_flow_kg_s
    end
    add_jacobian!(jacobian, node, row, 1.0)
    pressure, _ = accumulator_pressure(component, state(point, view, 1))
    residual[row] += across(point, view, 1) - pressure
    add_jacobian!(jacobian, row, node, 1.0)
    return nothing
end

@inline function state_derivatives!(dx, component::AccumulatorIL, view, point, mode)
    mass_flow_kg_s = internal(point, view, 1)
    liquid_volume_m3 = state(point, view, 1)
    if component.dynamic_compressibility
        pressure, slope = accumulator_pressure(component, liquid_volume_m3)
        capacity = liquid_density_derivative(component.fluid, pressure) * liquid_volume_m3 * slope +
            liquid_density(component.fluid, pressure)
    else
        capacity = accumulator_reference_density(component)
    end
    dx[view.states[1]] = mass_flow_kg_s / capacity
    return nothing
end

# ---------------------------------------------------------------------------
# 탱크 (IL)
# ---------------------------------------------------------------------------

const TANK_PRESSURE_SPECS = (:atmospheric, :specified, :input)
const TANK_VOLUME_SPECS = (:constant_area, :tabulated)

"""
    TankIL(; inlet_heights_m=[0.1], inlet_areas_m2=[0.01], pressure_spec=:atmospheric, tank_pressure_Pa=101325,
        volume_spec=:constant_area, tank_area_m2=1, level_table_m=[0, 3, 5], volume_table_m3=[0, 4, 6],
        gravity_m_s2=9.81, initial_volume_m3=1, initial_pressure_Pa=nothing)

Simscape Tank (IL)이다. 포트는 입구 개수 N (1–6)만큼 A, B, …이고, 상태는 액체 질량 M [kg]이다.
탱크 압력 P: `:atmospheric`는 유체의 대기압, `:specified`는 tank_pressure_Pa, `:input`은 입력 u [Pa]다.
질량 보존: dM/dt = Σ ṁ_i, 부피 V = M/ρ(P). 빈 탱크 (M이 0으로 내려온 뒤 Σ ṁ_i < 0인 동안, 모드 1)에서는 dM/dt = 0이다 (포트 유량은 그대로).
액체 높이 L: 단면적 일정이면 V/A_tank, 표면 (V 표, L 표) 1차 보간 (끝 구간 직선 연장)이다.
포트 i 압력: p_i = P + ρ(P) g max(L − h_i, 0) − p_dyn,i. 나가는 흐름 (ṁ_i < 0)에서
p_dyn,i = ṁ_i²/(2 ρ(P) A_i²), 들어오는 흐름에서는 0이다 (입구 손실 없음, 급확대로 운동량 소실).
시작 질량 M(0) = ρ(P₀) V(0)다. P₀는 지정 압력 또는 대기압이고, `:input`이면 initial_pressure_Pa (없으면 대기압)다.
출력: (V [m³], L [m]). Simscape 대조 (PC, 2026-12-22): 질량 상태, 동압 밀도 ρ(P), 빈 탱크 멈춤.
검사: 1 ≤ N ≤ 6, 면적 > 0, A_tank > 0, 표는 같은 길이 ≥ 2이고 엄격히 증가, g > 0, V(0) ≥ 0.
"""
struct TankIL{N} <: Component
    inlet_heights_m::NTuple{N, Float64}
    inlet_areas_m2::NTuple{N, Float64}
    pressure_spec::Symbol
    tank_pressure_Pa::Float64
    volume_spec::Symbol
    tank_area_m2::Float64
    level_table_m::Vector{Float64}
    volume_table_m3::Vector{Float64}
    gravity_m_s2::Float64
    initial_volume_m3::Float64
    initial_pressure_Pa::Union{Nothing, Float64}
    fluid::IsothermalLiquidFluid
end

function tank_table(values, name)
    values = Float64.(collect(values))
    if length(values) < 2
        throw(ArgumentError("$name needs at least two values"))
    end
    if any(value -> !isfinite(value), values)
        throw(ArgumentError("$name must be finite"))
    end
    if any(diff(values) .<= 0)
        throw(ArgumentError("$name must be strictly increasing"))
    end
    return values
end

function TankIL(; inlet_heights_m=[0.1], inlet_areas_m2=[0.01], pressure_spec=:atmospheric, tank_pressure_Pa=101325,
        volume_spec=:constant_area, tank_area_m2=1, level_table_m=[0, 3, 5], volume_table_m3=[0, 4, 6],
        gravity_m_s2=9.81, initial_volume_m3=1, initial_pressure_Pa=nothing)
    count = length(inlet_heights_m)
    if count < 1 || count > 6
        throw(ArgumentError("TankIL needs 1 to 6 inlets"))
    end
    if length(inlet_areas_m2) != count
        throw(ArgumentError("inlet_areas_m2 must have one area per inlet"))
    end
    heights = ntuple(i -> liquid_parameter(inlet_heights_m[i], :inlet_heights_m), count)
    areas = ntuple(i -> positive_liquid_parameter(inlet_areas_m2[i], :inlet_areas_m2), count)
    pressure_spec = liquid_choice(pressure_spec, :pressure_spec, TANK_PRESSURE_SPECS)
    tank_pressure_Pa = positive_liquid_parameter(tank_pressure_Pa, :tank_pressure_Pa)
    volume_spec = liquid_choice(volume_spec, :volume_spec, TANK_VOLUME_SPECS)
    tank_area_m2 = positive_liquid_parameter(tank_area_m2, :tank_area_m2)
    level_table_m = tank_table(level_table_m, :level_table_m)
    volume_table_m3 = tank_table(volume_table_m3, :volume_table_m3)
    if length(level_table_m) != length(volume_table_m3)
        throw(ArgumentError("level_table_m and volume_table_m3 must have the same length"))
    end
    gravity_m_s2 = positive_liquid_parameter(gravity_m_s2, :gravity_m_s2)
    initial_volume_m3 = liquid_parameter(initial_volume_m3, :initial_volume_m3)
    if initial_volume_m3 < 0
        throw(ArgumentError("initial_volume_m3 must be non-negative"))
    end
    initial_pressure_Pa = accumulator_initial_pressure(initial_pressure_Pa)
    return TankIL{count}(heights, areas, pressure_spec, tank_pressure_Pa, volume_spec, tank_area_m2, level_table_m,
        volume_table_m3, gravity_m_s2, initial_volume_m3, initial_pressure_Pa, DEFAULT_ISOTHERMAL_LIQUID)
end

function with_domain_parameters(component::TankIL{N}, port_parameters) where {N}
    return TankIL{N}(component.inlet_heights_m, component.inlet_areas_m2, component.pressure_spec,
        component.tank_pressure_Pa, component.volume_spec, component.tank_area_m2, component.level_table_m,
        component.volume_table_m3, component.gravity_m_s2, component.initial_volume_m3, component.initial_pressure_Pa,
        port_parameters[1])
end

port_domains(::TankIL{N}) where {N} = ntuple(_ -> IsothermalLiquid, N)
component_states(::TankIL) = 1
component_internals(::TankIL{N}) where {N} = N
component_inputs(component::TankIL) = component.pressure_spec === :input ? 1 : 0
component_outputs(::TankIL) = 2
is_linear(::TankIL) = false
has_state_dependent_coefficients(::TankIL) = true

# 빈 탱크 모드. 모드 0 (액체 있음)의 감시 함수는 −M (비어 가며 0을 위로 지난다),
# 모드 1 (빈 탱크, dM/dt = 0)의 감시 함수는 Σ ṁ (다시 채우기 시작하면 0을 위로 지난다)이다.
component_guards(::TankIL) = 1
guard_directions(::TankIL) = (1,)
next_mode(::TankIL, mode, guard) = 1 - mode

@inline function guards!(g, component::TankIL{N}, view, point, mode) where {N}
    if mode == 1
        total_flow = 0.0
        for i in 1:N
            total_flow += internal(point, view, i)
        end
        g[view.guards[1]] = total_flow
        return nothing
    end
    g[view.guards[1]] = -state(point, view, 1)
    return nothing
end

# 시작 압력 P₀: 지정 압력, 입력이면 initial_pressure_Pa (없으면 대기압), 그 밖에는 대기압.
function tank_initial_pressure(tank::TankIL, atmospheric_pressure_Pa)
    if tank.pressure_spec === :specified
        return tank.tank_pressure_Pa
    end
    if tank.pressure_spec === :input && !isnothing(tank.initial_pressure_Pa)
        return tank.initial_pressure_Pa
    end
    return atmospheric_pressure_Pa
end

function initial_states(component::TankIL)
    pressure = tank_initial_pressure(component, component.fluid.atmospheric_pressure_Pa)
    return [liquid_density(component.fluid, pressure) * component.initial_volume_m3]
end

function tank_pressure(component::TankIL, view, point)
    if component.pressure_spec === :input
        return input(point, view, 1)
    end
    if component.pressure_spec === :specified
        return component.tank_pressure_Pa
    end
    return component.fluid.atmospheric_pressure_Pa
end

"""
    tank_level(component, volume_m3)

액체 높이 L [m]. 단면적 일정이면 V/A_tank, 표면 1차 보간이며 끝 구간 직선으로 연장한다.
"""
function tank_level(component::TankIL, volume_m3)
    if component.volume_spec === :constant_area
        return volume_m3 / component.tank_area_m2
    end
    volumes = component.volume_table_m3
    levels = component.level_table_m
    k = clamp(searchsortedlast(volumes, volume_m3), 1, length(volumes) - 1)
    return levels[k] + (levels[k + 1] - levels[k]) * (volume_m3 - volumes[k]) / (volumes[k + 1] - volumes[k])
end

# 포트 i 식: p_i − P − ρ(P) g max(L − h_i, 0) + [ṁ_i < 0] ṁ_i²/(2 ρ(P) A_i²) = 0.
@inline function evaluate!(residual, jacobian, component::TankIL{N}, view, point, mode) where {N}
    fluid = component.fluid
    pressure = tank_pressure(component, view, point)
    density = liquid_density(fluid, pressure)
    level = tank_level(component, state(point, view, 1) / density)
    for i in 1:N
        mass_flow_kg_s = internal(point, view, i)
        node = port_node(view, i)
        row = view.internals[i]
        if node != 0
            residual[node] += mass_flow_kg_s
        end
        add_jacobian!(jacobian, node, row, 1.0)
        port_pressure = across(point, view, i)
        depth = max(level - component.inlet_heights_m[i], 0.0)
        equation = port_pressure - pressure - density * component.gravity_m_s2 * depth
        pressure_slope = 1.0
        flow_slope = 0.0
        if mass_flow_kg_s < 0
            area_squared = component.inlet_areas_m2[i]^2
            equation += mass_flow_kg_s^2 / (2 * density * area_squared)
            flow_slope = mass_flow_kg_s / (density * area_squared)
        end
        residual[row] += equation
        add_jacobian!(jacobian, row, node, pressure_slope)
        add_jacobian!(jacobian, row, row, flow_slope)
    end
    return nothing
end

@inline function state_derivatives!(dx, component::TankIL{N}, view, point, mode) where {N}
    total_flow = 0.0
    for i in 1:N
        total_flow += internal(point, view, i)
    end
    # 빈 탱크 (모드 1)는 더 비지 않는다.
    if mode == 1
        total_flow = 0.0
    end
    dx[view.states[1]] = total_flow
    return nothing
end

@inline function component_outputs!(y, component::TankIL, view, point, mode)
    density = liquid_density(component.fluid, tank_pressure(component, view, point))
    volume_m3 = state(point, view, 1) / density
    y[view.outputs[1]] = volume_m3
    y[view.outputs[2]] = tank_level(component, volume_m3)
    return nothing
end
