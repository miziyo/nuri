# 기체와 액체가 한 탱크에 있는 블록 (작업 504c): Tank (G-IL), Tank (G-TL).
# 기체 부분은 완전 기체 체적실 (`ConstantVolumeChamberG`와 같은 식)이고 부피가 액체 부피에 따라 바뀐다.
# 액체 압력은 기체 압력과 같고, 두 부분은 열을 주고받지 않는다.

# ---------------------------------------------------------------------------
# 탱크 (G-IL)
# ---------------------------------------------------------------------------

"""
    TankGIL(; total_volume_m3=10, gas_inlet_areas_m2=[0.01, 0.01], inlet_heights_m=[0.1], inlet_areas_m2=[0.01],
        volume_spec=:constant_area, tank_area_m2=1, level_table_m=[0, 3, 5], volume_table_m3=[0, 4, 6],
        gravity_m_s2=9.81, initial_volume_m3=1, initial_pressure_Pa=101325, initial_temperature_K=293.15)

Simscape Tank (G-IL)이다. 포트 순서는 기체 A1, B1 (각 질량·에너지 절점), 액체 입구 N개 (A2, B2, …), 열 포트 H1이다.
상태는 기체 압력 p, 기체 온도 T, 액체 질량 M_L이다. 액체 압력은 p이고 액체 부피 V_L = M_L/ρ_L(p),
기체 부피 V_G = V_T − V_L이다. 완전 기체 (ρ_G = p/(Z R T), h_G = h_ref + c_p (T − T_ref))에서 c = V_L ρ_L'(p)/ρ_L일 때
- 액체 질량: Ṁ_L = Σ ṁ_L. 빈 탱크 모드에서는 0이다 (`TankIL`과 같다),
- 기체 질량: (V_G ρ_G/p + ρ_G c) ṗ − V_G ρ_G/T Ṫ = Σ ṁ_G + ρ_G Ṁ_L/ρ_L,
- 기체 에너지: (V_G (h_G/(Z R T) − 1) + ρ_G h_G c) ṗ + (V_G ρ_G (c_p − h_G/T) + C_0) Ṫ = Q + Σ Φ_G + ρ_G h_G Ṁ_L/ρ_L다.
  C_0 = c_v ρ_G(p₀, T₀) V(1 mm)는 Simscape 기록에 맞춘 항이다 (문서에 없음).
기체 포트 압력은 p이고 대류는 기체 전엔탈피 h_G + (ṁ/(S ρ_G))²/2를 쓴다. 열 포트 H1의 온도는 T다.
액체 포트 i: p_i + p_dyn,i = p + ρ_L g max(L − h_i, 0), 나가는 흐름에서 p_dyn,i = ṁ_i²/(2 ρ_L A_i²)다.
액체 높이 L과 매개변수 검사는 `TankIL`과 같다. 출력: (V_L [m³], L [m]).
시작 상태: p(0), T(0), M_L(0) = ρ_L(p(0)) V_L(0). 검사: V_T > V_L(0) ≥ 0, 기체 입구 면적 2개 > 0, p(0), T(0) > 0.
"""
struct TankGIL{N} <: Component
    liquid::TankIL{N}
    total_volume_m3::Float64
    gas_inlet_areas_m2::NTuple{2, Float64}
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    gas::GasProperties{PerfectGas}
end

function TankGIL(; total_volume_m3=10, gas_inlet_areas_m2=[0.01, 0.01], initial_pressure_Pa=101325,
        initial_temperature_K=293.15, keywords...)
    liquid = TankIL(; keywords...)
    total_volume_m3 = positive_liquid_parameter(total_volume_m3, :total_volume_m3)
    if liquid.initial_volume_m3 >= total_volume_m3
        throw(ArgumentError("initial_volume_m3 must be smaller than total_volume_m3"))
    end
    if length(gas_inlet_areas_m2) != 2
        throw(ArgumentError("gas_inlet_areas_m2 needs two areas (A1, B1)"))
    end
    gas_areas = ntuple(i -> positive_liquid_parameter(gas_inlet_areas_m2[i], :gas_inlet_areas_m2), 2)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    initial_temperature_K = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    return TankGIL(liquid, total_volume_m3, gas_areas, initial_pressure_Pa, initial_temperature_K, DEFAULT_GAS)
end

# 포트 매개변수: 1번은 기체, 5번 (첫 액체 입구)은 액체다.
function with_domain_parameters(component::TankGIL{N}, port_parameters) where {N}
    liquid = with_domain_parameters(component.liquid, (port_parameters[5],))
    return TankGIL{N}(liquid, component.total_volume_m3, component.gas_inlet_areas_m2,
        component.initial_pressure_Pa, component.initial_temperature_K, port_parameters[1])
end

port_domains(::TankGIL{N}) where {N} = (GAS_TWO_PORTS..., ntuple(_ -> IsothermalLiquid, N)..., Thermal)
port_node_suffixes(::TankGIL{N}) where {N} = (GAS_TWO_PORT_SUFFIXES..., ntuple(_ -> "", N)..., "")
component_states(::TankGIL) = 3
component_internals(::TankGIL{N}) where {N} = 7 + N
component_outputs(::TankGIL) = 2
is_linear(::TankGIL) = false
has_state_dependent_coefficients(::TankGIL) = true
component_guards(::TankGIL) = 1
guard_directions(::TankGIL) = (1,)
next_mode(::TankGIL, mode, guard) = 1 - mode

# 내부 미지수: 기체 포트마다 [ṁ, Φ, T_out] (1–6), 액체 입구마다 ṁ (7 … 6+N), 마지막에 Q.
gas_liquid_flow_column(view, i) = view.internals[6 + i]

# 빈 탱크 모드는 `TankIL`과 같다: 모드 0은 −M_L, 모드 1은 Σ ṁ_L을 감시한다.
@inline function guards!(g, component::TankGIL{N}, view, point, mode) where {N}
    if mode == 1
        total_flow = 0.0
        for i in 1:N
            total_flow += point.z[gas_liquid_flow_column(view, i)]
        end
        g[view.guards[1]] = total_flow
        return nothing
    end
    g[view.guards[1]] = -state(point, view, 3)
    return nothing
end

function initial_states(component::TankGIL)
    pressure = component.initial_pressure_Pa
    liquid_mass = liquid_density(component.liquid.fluid, pressure) * component.liquid.initial_volume_m3
    return [pressure, component.initial_temperature_K, liquid_mass]
end

function initial_internals(component::TankGIL{N}) where {N}
    temperature_K = component.initial_temperature_K
    return [0.0, 0.0, temperature_K, 0.0, 0.0, temperature_K, zeros(N)..., 0.0]
end

function limit_newton_step!(component::TankGIL, view, p, step)
    clip_port_temperature_steps!(step, view, 2)
    for k in 1:2
        clip_newton_step!(step, view.internals[3k], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

"""
    evaluate_gas_inlets!(residual, jacobian, gas, areas, view, point, pressure_Pa, temperature_K)

탱크 기체 포트 A1, B1 (포트 1–4, 내부 미지수 1–6)의 식을 넣는다: 포트 압력 = p, 포트 대류
(기체 전엔탈피 ht_I = h_G(T) + (ṁ/(S ρ_G))²/2).
"""
@inline function evaluate_gas_inlets!(residual, jacobian, gas, areas, view, point, pressure_Pa, temperature_K)
    density = gas_density(gas, temperature_K, pressure_Pa)
    enthalpy = gas_enthalpy(gas, temperature_K)
    internals = view.internals
    for k in 1:2
        mass_port = 2k - 1
        energy_port = 2k
        flow_column = internals[3k - 2]
        energy_column = internals[3k - 1]
        outlet_column = internals[3k]
        columns = (port_node(view, mass_port), port_node(view, energy_port), flow_column, energy_column,
            outlet_column)
        values = (across(point, view, mass_port), across(point, view, energy_port), point.z[flow_column],
            point.z[energy_column], point.z[outlet_column])
        port_pressure, port_temperature, mass_flow, energy_flow, outlet_temperature = seed_duals(values)

        add_flow!(residual, view, mass_port, mass_flow.value)
        add_flow!(residual, view, energy_port, energy_flow.value)
        add_jacobian!(jacobian, port_node(view, mass_port), flow_column, 1.0)
        add_jacobian!(jacobian, port_node(view, energy_port), energy_column, 1.0)

        pressure_equation = port_pressure - pressure_Pa
        inner_total_enthalpy = enthalpy + (mass_flow / (areas[k] * density))^2 / 2
        energy_equation, outlet_equation = gas_port_convection(gas, areas[k], port_pressure, port_temperature,
            mass_flow, energy_flow, outlet_temperature, inner_total_enthalpy)
        stamp_dual_rows!(residual, jacobian, (flow_column, energy_column, outlet_column), columns,
            (pressure_equation, energy_equation, outlet_equation))
    end
    return nothing
end

"""
    evaluate_heat_port!(residual, jacobian, view, point, port, column, temperature_K)

열 포트 하나: 포트 온도 = temperature_K, 들어오는 열유량은 내부 미지수 column이다.
"""
@inline function evaluate_heat_port!(residual, jacobian, view, point, port, column, temperature_K)
    add_flow!(residual, view, port, point.z[column])
    add_jacobian!(jacobian, port_node(view, port), column, 1.0)
    residual[column] += across(point, view, port) - temperature_K
    add_jacobian!(jacobian, column, port_node(view, port), 1.0)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::TankGIL{N}, view, point, mode) where {N}
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    evaluate_gas_inlets!(residual, jacobian, component.gas, component.gas_inlet_areas_m2, view, point,
        pressure_Pa, temperature_K)

    tank = component.liquid
    density = liquid_density(tank.fluid, pressure_Pa)
    level = tank_level(tank, state(point, view, 3) / density)
    for i in 1:N
        port = 4 + i
        row = gas_liquid_flow_column(view, i)
        mass_flow_kg_s = point.z[row]
        add_flow!(residual, view, port, mass_flow_kg_s)
        add_jacobian!(jacobian, port_node(view, port), row, 1.0)
        # p_i − p − ρ_L g max(L − h_i, 0) + [ṁ < 0] ṁ²/(2 ρ_L A²) = 0.
        depth = max(level - tank.inlet_heights_m[i], 0.0)
        equation = across(point, view, port) - pressure_Pa - density * tank.gravity_m_s2 * depth
        flow_slope = 0.0
        if mass_flow_kg_s < 0
            area_squared = tank.inlet_areas_m2[i]^2
            equation += mass_flow_kg_s^2 / (2 * density * area_squared)
            flow_slope = mass_flow_kg_s / (density * area_squared)
        end
        residual[row] += equation
        add_jacobian!(jacobian, row, port_node(view, port), 1.0)
        add_jacobian!(jacobian, row, row, flow_slope)
    end
    evaluate_heat_port!(residual, jacobian, view, point, 5 + N, view.internals[end], temperature_K)
    return nothing
end

"""
    gas_side_coefficients(gas, gas_volume_m3, pressure_Pa, temperature_K)

기체 부분 질량 M_G = ρ_G V_G와 내부 에너지 U_G = (ρ_G h_G − p) V_G의 부피 고정 편미분
(∂M/∂p, ∂M/∂T, ∂U/∂p, ∂U/∂T)과 ρ_G, h_G를 반환한다.
"""
function gas_side_coefficients(gas, gas_volume_m3, pressure_Pa, temperature_K)
    model = gas.model
    density = gas_density(gas, temperature_K, pressure_Pa)
    enthalpy = gas_enthalpy(gas, temperature_K)
    mass_p = gas_volume_m3 * density / pressure_Pa
    mass_T = -gas_volume_m3 * density / temperature_K
    energy_p = gas_volume_m3 * (enthalpy / (specific_gas_constant(model) * temperature_K) - 1)
    energy_T = gas_volume_m3 * density * (model.specific_heat_J_kgK - enthalpy / temperature_K)
    return mass_p, mass_T, energy_p, energy_T, density, enthalpy
end

"""
    gas_minimum_level_capacity(tank)

기체 에너지식 Ṫ_G 계수에 더하는 열용량 c_v ρ_G(p₀, T₀) V(1 mm) [J/K]다. Simscape 기록에 맞춘 항이다
(문서에 없음). 밀도는 시간에 따라 바뀌지 않는 시작 압력·온도 값이다. V(1 mm)는 높이 1 mm까지의 탱크 부피다.
"""
function gas_minimum_level_capacity(tank::TankGIL)
    gas = tank.gas
    model = gas.model
    density = gas_density(gas, tank.initial_temperature_K, tank.initial_pressure_Pa)
    constant_volume_heat = model.specific_heat_J_kgK - specific_gas_constant(model)
    return constant_volume_heat * density * tank_volume_at_level(tank.liquid, TANK_MINIMUM_LEVEL_M)
end

# 기체 포트 질량·에너지 유량의 합과 열 포트 열유량.
function gas_inlet_inflow(view, point, heat_column)
    mass_inflow_kg_s = point.z[view.internals[1]] + point.z[view.internals[4]]
    energy_inflow_W = point.z[view.internals[2]] + point.z[view.internals[5]] + point.z[heat_column]
    return mass_inflow_kg_s, energy_inflow_W
end

@inline function state_derivatives!(dx, component::TankGIL{N}, view, point, mode) where {N}
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    liquid_mass_kg = state(point, view, 3)
    fluid = component.liquid.fluid
    liquid_rho = liquid_density(fluid, pressure_Pa)
    liquid_volume_m3 = liquid_mass_kg / liquid_rho
    compliance = liquid_volume_m3 * liquid_density_derivative(fluid, pressure_Pa) / liquid_rho

    liquid_inflow_kg_s = 0.0
    for i in 1:N
        liquid_inflow_kg_s += point.z[gas_liquid_flow_column(view, i)]
    end
    # 빈 탱크 (모드 1)는 더 비지 않는다.
    if mode == 1
        liquid_inflow_kg_s = 0.0
    end
    mass_inflow_kg_s, energy_inflow_W = gas_inlet_inflow(view, point, view.internals[end])

    gas_volume_m3 = component.total_volume_m3 - liquid_volume_m3
    mass_p, mass_T, energy_p, energy_T, gas_rho, gas_h = gas_side_coefficients(component.gas, gas_volume_m3,
        pressure_Pa, temperature_K)
    mass_p += gas_rho * compliance
    energy_p += gas_rho * gas_h * compliance
    energy_T += gas_minimum_level_capacity(component)
    mass_rhs = mass_inflow_kg_s + gas_rho * liquid_inflow_kg_s / liquid_rho
    energy_rhs = energy_inflow_W + gas_rho * gas_h * liquid_inflow_kg_s / liquid_rho
    determinant = mass_p * energy_T - mass_T * energy_p
    dx[view.states[1]] = (energy_T * mass_rhs - mass_T * energy_rhs) / determinant
    dx[view.states[2]] = (mass_p * energy_rhs - energy_p * mass_rhs) / determinant
    dx[view.states[3]] = liquid_inflow_kg_s
    return nothing
end

@inline function component_outputs!(y, component::TankGIL, view, point, mode)
    density = liquid_density(component.liquid.fluid, state(point, view, 1))
    volume_m3 = state(point, view, 3) / density
    y[view.outputs[1]] = volume_m3
    y[view.outputs[2]] = tank_level(component.liquid, volume_m3)
    return nothing
end

# ---------------------------------------------------------------------------
# 탱크 (G-TL)
# ---------------------------------------------------------------------------

"""
    TankGTL(; total_volume_m3=10, gas_inlet_areas_m2=[0.01, 0.01], inlet_heights_m=[0.1], inlet_areas_m2=[0.01],
        volume_spec=:constant_area, tank_area_m2=1, level_table_m=[0, 3, 5], volume_table_m3=[0, 4, 6],
        gravity_m_s2=9.81, initial_volume_m3=1, initial_pressure_Pa=101325, initial_temperature_K=293.15,
        initial_liquid_temperature_K=293.15)

Simscape Tank (G-TL)이다. 포트 순서는 기체 A1, B1, 열액체 입구 N개 (각 질량·에너지 절점), 열 포트 H1 (기체), H2 (액체)다.
상태는 p, 기체 온도 T_G, 액체 질량 M_L, 액체 온도 T_L이다. ρ_L(T_L, p), β_L, α_L, c_p,L, h_L = u_L + p/ρ_L,
V_L = M_L/ρ_L, V_G = V_T − V_L에서
- 액체 질량: Ṁ_L = Σ ṁ_L (빈 탱크 모드에서는 0),
- 기체 질량: (∂M_G/∂p + ρ_G V_L/β_L) ṗ + ∂M_G/∂T Ṫ_G − ρ_G V_L α_L Ṫ_L = Σ ṁ_G + ρ_G Ṁ_L/ρ_L,
- 기체 에너지: (∂U_G/∂p + ρ_G h_G V_L/β_L) ṗ + (∂U_G/∂T + C_0) Ṫ_G − ρ_G h_G V_L α_L Ṫ_L = Q_1 + Σ Φ_G + ρ_G h_G Ṁ_L/ρ_L,
- 액체 에너지: −T_L α_L V_L ṗ + c_p,L (M_L + ρ_L V(1 mm)) Ṫ_L = Q_2 + Σ Φ_L + Σ ṁ_i g (h_i − L) − h_L Σ ṁ_L다.
  C_0 = c_v ρ_G(p₀, T₀) V(1 mm)와 액체 열용량의 ρ_L V(1 mm)는 Simscape 기록에 맞춘 항이다 (문서에 없음).
기체 쪽 편미분은 `TankGIL`과 같다. 액체 포트 압력 식은 `TankGIL`과 같고 밀도는 ρ_L(T_L, p)다.
액체 포트 대류는 u_L(T_L, p)를 쓴다. H1 온도는 T_G, H2 온도는 T_L이다. 출력: (V_L [m³], L [m]).
"""
struct TankGTL{N} <: Component
    tank::TankGIL{N}
    initial_liquid_temperature_K::Float64
    fluid::ThermalLiquidFluid
end

function TankGTL(; initial_liquid_temperature_K=293.15, keywords...)
    tank = TankGIL(; keywords...)
    initial_liquid_temperature_K = positive_liquid_parameter(initial_liquid_temperature_K,
        :initial_liquid_temperature_K)
    return TankGTL(tank, initial_liquid_temperature_K, DEFAULT_THERMAL_LIQUID)
end

function with_domain_parameters(component::TankGTL{N}, port_parameters) where {N}
    tank = component.tank
    gas_tank = TankGIL{N}(tank.liquid, tank.total_volume_m3, tank.gas_inlet_areas_m2, tank.initial_pressure_Pa,
        tank.initial_temperature_K, port_parameters[1])
    return TankGTL{N}(gas_tank, component.initial_liquid_temperature_K, port_parameters[5])
end

function port_domains(::TankGTL{N}) where {N}
    liquid_ports = ntuple(i -> isodd(i) ? ThermalLiquid : ThermalLiquidEnergy, 2N)
    return (GAS_TWO_PORTS..., liquid_ports..., Thermal, Thermal)
end

function port_node_suffixes(::TankGTL{N}) where {N}
    liquid_ports = ntuple(i -> isodd(i) ? "" : THERMAL_LIQUID_ENERGY_SUFFIX, 2N)
    return (GAS_TWO_PORT_SUFFIXES..., liquid_ports..., "", "")
end

component_states(::TankGTL) = 4
component_internals(::TankGTL{N}) where {N} = 8 + 3N
component_outputs(::TankGTL) = 2
is_linear(::TankGTL) = false
has_state_dependent_coefficients(::TankGTL) = true
component_guards(::TankGTL) = 1
guard_directions(::TankGTL) = (1,)
next_mode(::TankGTL, mode, guard) = 1 - mode

# 내부 미지수: 기체 포트 (1–6), 액체 입구 i마다 [ṁ, Φ, T_c] (6+3i−2 … 6+3i), 끝에 Q_1, Q_2.
thermal_liquid_inlet_column(view, i, k) = view.internals[6 + 3 * (i - 1) + k]

@inline function guards!(g, component::TankGTL{N}, view, point, mode) where {N}
    if mode == 1
        total_flow = 0.0
        for i in 1:N
            total_flow += point.z[thermal_liquid_inlet_column(view, i, 1)]
        end
        g[view.guards[1]] = total_flow
        return nothing
    end
    g[view.guards[1]] = -state(point, view, 3)
    return nothing
end

function initial_states(component::TankGTL)
    tank = component.tank
    pressure = tank.initial_pressure_Pa
    liquid_temperature_K = component.initial_liquid_temperature_K
    density = tl_density(component.fluid, liquid_temperature_K, pressure).value
    return [pressure, tank.initial_temperature_K, density * tank.liquid.initial_volume_m3, liquid_temperature_K]
end

function initial_internals(component::TankGTL{N}) where {N}
    gas_temperature_K = component.tank.initial_temperature_K
    values = [0.0, 0.0, gas_temperature_K, 0.0, 0.0, gas_temperature_K]
    for _ in 1:N
        append!(values, (0.0, 0.0, component.initial_liquid_temperature_K))
    end
    append!(values, (0.0, 0.0))
    return values
end

function limit_newton_step!(component::TankGTL{N}, view, p, step) where {N}
    clip_port_temperature_steps!(step, view, 2 + N)
    for k in 1:(2 + N)
        clip_newton_step!(step, view.internals[3k], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::TankGTL{N}, view, point, mode) where {N}
    tank = component.tank
    fluid = component.fluid
    pressure_Pa = state(point, view, 1)
    gas_temperature_K = state(point, view, 2)
    liquid_temperature_K = state(point, view, 4)
    evaluate_gas_inlets!(residual, jacobian, tank.gas, tank.gas_inlet_areas_m2, view, point, pressure_Pa,
        gas_temperature_K)

    geometry = tank.liquid
    density = tl_density(fluid, liquid_temperature_K, pressure_Pa).value
    inner_energy_J_kg = tl_internal_energy(fluid, liquid_temperature_K, pressure_Pa).value
    level = tank_level(geometry, state(point, view, 3) / density)
    for i in 1:N
        mass_port = 4 + 2i - 1
        energy_port = 4 + 2i
        flow_column = thermal_liquid_inlet_column(view, i, 1)
        energy_column = thermal_liquid_inlet_column(view, i, 2)
        temperature_column = thermal_liquid_inlet_column(view, i, 3)
        mass_flow_kg_s = point.z[flow_column]
        energy_flow_W = point.z[energy_column]

        add_flow!(residual, view, mass_port, mass_flow_kg_s)
        add_flow!(residual, view, energy_port, energy_flow_W)
        add_jacobian!(jacobian, port_node(view, mass_port), flow_column, 1.0)
        add_jacobian!(jacobian, port_node(view, energy_port), energy_column, 1.0)

        # p_i − p − ρ_L g max(L − h_i, 0) + [ṁ < 0] ṁ²/(2 ρ_L A²) = 0.
        depth = max(level - geometry.inlet_heights_m[i], 0.0)
        equation = across(point, view, mass_port) - pressure_Pa - density * geometry.gravity_m_s2 * depth
        flow_slope = 0.0
        if mass_flow_kg_s < 0
            area_squared = geometry.inlet_areas_m2[i]^2
            equation += mass_flow_kg_s^2 / (2 * density * area_squared)
            flow_slope = mass_flow_kg_s / (density * area_squared)
        end
        residual[flow_column] += equation
        add_jacobian!(jacobian, flow_column, port_node(view, mass_port), 1.0)
        add_jacobian!(jacobian, flow_column, flow_column, flow_slope)

        convection = ConvectionColumns(flow_column, energy_column, temperature_column, 0)
        evaluate_port_convection!(residual, jacobian, fluid, port_conductance(fluid, geometry.inlet_areas_m2[i]),
            view, point, convection, 1.0, mass_flow_kg_s, energy_flow_W, point.z[temperature_column],
            inner_energy_J_kg, energy_column, temperature_column, mass_port, energy_port)
    end
    heat_port = 4 + 2N + 1
    evaluate_heat_port!(residual, jacobian, view, point, heat_port, view.internals[end - 1], gas_temperature_K)
    evaluate_heat_port!(residual, jacobian, view, point, heat_port + 1, view.internals[end], liquid_temperature_K)
    return nothing
end

@inline function state_derivatives!(dx, component::TankGTL{N}, view, point, mode) where {N}
    tank = component.tank
    geometry = tank.liquid
    fluid = component.fluid
    pressure_Pa = state(point, view, 1)
    gas_temperature_K = state(point, view, 2)
    liquid_mass_kg = state(point, view, 3)
    liquid_temperature_K = state(point, view, 4)

    liquid_rho = tl_density(fluid, liquid_temperature_K, pressure_Pa).value
    bulk_modulus = tl_bulk_modulus(fluid, liquid_temperature_K, pressure_Pa).value
    expansion = tl_expansion(fluid, liquid_temperature_K, pressure_Pa).value
    specific_heat = tl_specific_heat(fluid, liquid_temperature_K, pressure_Pa).value
    liquid_h = tl_internal_energy(fluid, liquid_temperature_K, pressure_Pa).value + pressure_Pa / liquid_rho
    liquid_volume_m3 = liquid_mass_kg / liquid_rho
    level = tank_level(geometry, liquid_volume_m3)

    port_flow_kg_s = 0.0
    liquid_energy_rhs = point.z[view.internals[end]]
    for i in 1:N
        mass_flow_kg_s = point.z[thermal_liquid_inlet_column(view, i, 1)]
        port_flow_kg_s += mass_flow_kg_s
        liquid_energy_rhs += point.z[thermal_liquid_inlet_column(view, i, 2)]
        liquid_energy_rhs += mass_flow_kg_s * geometry.gravity_m_s2 * (geometry.inlet_heights_m[i] - level)
    end
    liquid_energy_rhs -= liquid_h * port_flow_kg_s
    liquid_inflow_kg_s = port_flow_kg_s
    # 빈 탱크 (모드 1)는 더 비지 않는다.
    if mode == 1
        liquid_inflow_kg_s = 0.0
    end

    mass_inflow_kg_s, energy_inflow_W = gas_inlet_inflow(view, point, view.internals[end - 1])
    gas_volume_m3 = tank.total_volume_m3 - liquid_volume_m3
    mass_p, mass_T, energy_p, energy_T, gas_rho, gas_h = gas_side_coefficients(tank.gas, gas_volume_m3,
        pressure_Pa, gas_temperature_K)
    mass_p += gas_rho * liquid_volume_m3 / bulk_modulus
    energy_p += gas_rho * gas_h * liquid_volume_m3 / bulk_modulus
    energy_T += gas_minimum_level_capacity(tank)
    mass_rhs = mass_inflow_kg_s + gas_rho * liquid_inflow_kg_s / liquid_rho
    energy_rhs = energy_inflow_W + gas_rho * gas_h * liquid_inflow_kg_s / liquid_rho

    # 액체 에너지 행에서 Ṫ_L = (R_L + T_L α V_L ṗ)/C_L = a + b ṗ를 기체 두 식에 넣는다.
    # C_L = c_p (M_L + ρ_L V(1 mm))는 Simscape 기록에 맞춘 열용량이다 (문서는 c_p ρ_L V_L).
    minimum_level_volume_m3 = tank_volume_at_level(geometry, TANK_MINIMUM_LEVEL_M)
    liquid_capacity = specific_heat * (liquid_mass_kg + liquid_rho * minimum_level_volume_m3)
    rate_offset = 0.0
    rate_slope = 0.0
    if liquid_capacity > 0
        rate_offset = liquid_energy_rhs / liquid_capacity
        rate_slope = liquid_temperature_K * expansion * liquid_volume_m3 / liquid_capacity
    end
    mass_TL = -gas_rho * liquid_volume_m3 * expansion
    energy_TL = -gas_rho * gas_h * liquid_volume_m3 * expansion
    mass_p += mass_TL * rate_slope
    energy_p += energy_TL * rate_slope
    mass_rhs -= mass_TL * rate_offset
    energy_rhs -= energy_TL * rate_offset
    determinant = mass_p * energy_T - mass_T * energy_p
    pressure_rate = (energy_T * mass_rhs - mass_T * energy_rhs) / determinant
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = (mass_p * energy_rhs - energy_p * mass_rhs) / determinant
    dx[view.states[3]] = liquid_inflow_kg_s
    dx[view.states[4]] = rate_offset + rate_slope * pressure_rate
    return nothing
end

@inline function component_outputs!(y, component::TankGTL, view, point, mode)
    density = tl_density(component.fluid, state(point, view, 4), state(point, view, 1)).value
    volume_m3 = state(point, view, 3) / density
    y[view.outputs[1]] = volume_m3
    y[view.outputs[2]] = tank_level(component.tank.liquid, volume_m3)
    return nothing
end
