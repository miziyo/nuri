# 작업 503h: 제트 펌프 (Jet Pump (IL), (TL)).
# 식은 Simscape 블록의 세 포트 압력을 강제한 탐침 기록 (benchmarks/data/simscape_lib_fluid_systems_jet_pump_probe_*.csv)으로 맞췄다.

"""
    JetPumpGeometry

제트 펌프의 기하와 손실 계수다. 노즐 면적 A_N, 목 면적 A_T = A_N/(노즐 비), 흡입 고리 면적 A_S = A_T − A_N,
확산부 비 a, 손실 계수 K_N, K_S, K_T + K_D, 노즐 최소 압력 p_min [Pa].
"""
struct JetPumpGeometry
    nozzle_area_m2::Float64
    throat_area_m2::Float64
    suction_area_m2::Float64
    diffuser_ratio::Float64
    nozzle_loss::Float64
    suction_loss::Float64
    mixing_loss::Float64
    minimum_nozzle_pressure_Pa::Float64
end

function jet_pump_geometry(; nozzle_area_m2=1e-4, nozzle_throat_ratio=0.25, diffuser_ratio=0.25, nozzle_loss=0.05,
        suction_loss=0.005, throat_loss=0.1, diffuser_loss=0.1, minimum_nozzle_pressure_Pa=1)
    nozzle_area_m2 = positive_liquid_parameter(nozzle_area_m2, :nozzle_area_m2)
    nozzle_throat_ratio = positive_liquid_parameter(nozzle_throat_ratio, :nozzle_throat_ratio)
    diffuser_ratio = positive_liquid_parameter(diffuser_ratio, :diffuser_ratio)
    nozzle_loss = liquid_parameter(nozzle_loss, :nozzle_loss)
    suction_loss = liquid_parameter(suction_loss, :suction_loss)
    throat_loss = liquid_parameter(throat_loss, :throat_loss)
    diffuser_loss = liquid_parameter(diffuser_loss, :diffuser_loss)
    minimum_nozzle_pressure_Pa = positive_liquid_parameter(minimum_nozzle_pressure_Pa, :minimum_nozzle_pressure_Pa)
    if nozzle_throat_ratio >= 1
        throw(ArgumentError("nozzle_throat_ratio must be less than 1"))
    end
    if diffuser_ratio >= 1
        throw(ArgumentError("diffuser_ratio must be less than 1"))
    end
    for (value, name) in ((nozzle_loss, :nozzle_loss), (suction_loss, :suction_loss), (throat_loss, :throat_loss),
            (diffuser_loss, :diffuser_loss))
        if value < 0
            throw(ArgumentError("$name must not be negative"))
        end
    end
    throat_area_m2 = nozzle_area_m2 / nozzle_throat_ratio
    return JetPumpGeometry(nozzle_area_m2, throat_area_m2, throat_area_m2 - nozzle_area_m2, diffuser_ratio,
        nozzle_loss, suction_loss, throat_loss + diffuser_loss, minimum_nozzle_pressure_Pa)
end

# 매끈한 제곱 s(ṁ, A) = ṁ √(ṁ² + ṁ_c²), ṁ_c = 100 ρ̄ ν A/D_h, D_h = √(4A/π).
function jet_pump_square(mass_flow, area_m2, density, kinematic_viscosity)
    critical = 100 * density * kinematic_viscosity * area_m2 / sqrt(4 * area_m2 / π)
    return mass_flow * sqrt(mass_flow^2 + critical^2)
end

"""
    jet_pump_pressure_drops(geometry, mass_flow_a, mass_flow_s, density, kinematic_viscosity)

노즐 p_A − p_N, 흡입 p_S − p_N, 혼합관·확산부 p_B − p_N [Pa]을 반환한다 (ρ̄ = (ρ_A + ρ_N)/2).
"""
function jet_pump_pressure_drops(geometry::JetPumpGeometry, mass_flow_a, mass_flow_s, density, kinematic_viscosity)
    nozzle_m2 = geometry.nozzle_area_m2
    throat_m2 = geometry.throat_area_m2
    suction_m2 = geometry.suction_area_m2
    outlet_flow = mass_flow_a + mass_flow_s
    nozzle = (mass_flow_a^2 / 2 + (1 / 2 + geometry.nozzle_loss) *
        jet_pump_square(mass_flow_a, nozzle_m2, density, kinematic_viscosity)) / (2 * density * nozzle_m2^2)
    suction = (mass_flow_s^2 / 2 + (1 / 2 + geometry.suction_loss) *
        jet_pump_square(mass_flow_s, suction_m2, density, kinematic_viscosity)) / (2 * density * suction_m2^2)
    momentum = 2 * (throat_m2 / nozzle_m2) * mass_flow_a^2 + 2 * (throat_m2 / suction_m2) * mass_flow_s^2 -
        (1 + geometry.diffuser_ratio^2) * outlet_flow^2 -
        geometry.mixing_loss * jet_pump_square(outlet_flow, throat_m2, density, kinematic_viscosity)
    mixing = momentum / (2 * density * throat_m2^2)
    return nozzle, suction, mixing
end

"""
    JetPumpIL(; nozzle_area_m2=1e-4, nozzle_throat_ratio=0.25, diffuser_ratio=0.25, nozzle_loss=0.05,
        suction_loss=0.005, throat_loss=0.1, diffuser_loss=0.1, minimum_nozzle_pressure_Pa=1)

Simscape Jet Pump (IL)이다. 포트는 (A 구동, S 흡입, B 출구)이고 유량은 블록으로 들어가면 양이다.
내부 미지수는 ṁ_A, ṁ_S와 노즐 출구 압력 p_N이다. 식은 `jet_pump_pressure_drops`이고 ρ̄ = (ρ(p_A) + ρ(p_N))/2를 모든 식에 쓴다.
노즐 압력 하한: min(p_N − p_min, Δp_mix − (p_B − p_N)) = 0. 하한에 닿으면 p_N = p_min이고 출구 식은 쓰지 않는다
(그때 p_B − p_N은 혼합 식보다 작다, 탐침 기록에서 확인). 검사: A_N > 0, 0 < 노즐 비, 확산부 비 < 1, 손실 ≥ 0, p_min > 0.
"""
struct JetPumpIL <: Component
    geometry::JetPumpGeometry
    fluid::IsothermalLiquidFluid
end

JetPumpIL(; keywords...) = JetPumpIL(jet_pump_geometry(; keywords...), DEFAULT_ISOTHERMAL_LIQUID)

with_domain_parameters(component::JetPumpIL, port_parameters) = JetPumpIL(component.geometry, port_parameters[1])

port_domains(::JetPumpIL) = (IsothermalLiquid, IsothermalLiquid, IsothermalLiquid)
component_internals(::JetPumpIL) = 3
is_linear(::JetPumpIL) = false
initial_internals(component::JetPumpIL) = [0.0, 0.0, component.fluid.atmospheric_pressure_Pa]

@inline function evaluate!(residual, jacobian, component::JetPumpIL, view, point, mode)
    fluid = component.fluid
    geometry = component.geometry
    nodes = (port_node(view, 1), port_node(view, 2), port_node(view, 3))
    rows = view.internals
    columns = (nodes..., rows[1], rows[2], rows[3])
    pressure_a, pressure_s, pressure_b, mass_flow_a, mass_flow_s, pressure_n = seed_duals((across(point, view, 1),
        across(point, view, 2), across(point, view, 3), point.z[rows[1]], point.z[rows[2]], point.z[rows[3]]))
    density = (liquid_density_dual(fluid, pressure_a) + liquid_density_dual(fluid, pressure_n)) / 2
    nozzle, suction, mixing = jet_pump_pressure_drops(geometry, mass_flow_a, mass_flow_s, density,
        fluid.kinematic_viscosity_m2_s)
    outlet_residual = pressure_b - pressure_n - mixing
    limit_residual = pressure_n - geometry.minimum_nozzle_pressure_Pa
    # min(p_N − p_min, −출구 잔차) = 0: 하한에 닿지 않으면 출구 식, 닿으면 p_N = p_min이고 출구 잔차는 음이다.
    third = dual_value(limit_residual) < -dual_value(outlet_residual) ? limit_residual : -outlet_residual
    equations = (pressure_a - pressure_n - nozzle, pressure_s - pressure_n - suction, third)
    for k in 1:3
        residual[rows[k]] += equations[k].value
        for n in 1:6
            add_jacobian!(jacobian, rows[k], columns[n], equations[k].partials[n])
        end
    end
    flows = (mass_flow_a, mass_flow_s, -(mass_flow_a + mass_flow_s))
    for k in 1:3
        row = nodes[k]
        if row == 0
            continue
        end
        residual[row] += flows[k].value
        for n in 1:6
            add_jacobian!(jacobian, row, columns[n], flows[k].partials[n])
        end
    end
    return nothing
end

# Newton 보정량 (z ← z − Δz)을 줄인다. 노즐 압력 p_N은 하한 아래로 가지 않는다. 유량 보정량은 |ṁ|/2 + ṁ_ref로 자른다
# (ṁ_ref = A_N √(2 ρ 1e5 Pa), 처음 반복에서 유량이 수백 배로 튀는 것을 막는다).
function limit_newton_step!(component::JetPumpIL, view, p, step)
    geometry = component.geometry
    reference_flow = geometry.nozzle_area_m2 * sqrt(2 * component.fluid.density_kg_m3 * 1e5)
    for k in 1:2
        column = view.internals[k]
        limit = abs(p.z[column]) / 2 + reference_flow
        step[column] = clamp(step[column], -limit, limit)
    end
    column = view.internals[3]
    room = p.z[column] - geometry.minimum_nozzle_pressure_Pa
    if step[column] > room
        step[column] = room
    end
    return nothing
end

# 열액체 물성의 이중수. 표 범위 밖은 끝의 기울기로 선형 외삽한다 (Simscape 제트 펌프 노즐 압력이 표 최소보다 낮을 때, PC 관찰).
@inline function tl_extrapolated_property_dual(lookup, fluid, pressure, temperature)
    used_pressure = clamp(dual_value(pressure), fluid.minimum_pressure_Pa, fluid.maximum_pressure_Pa)
    used_temperature = clamp(dual_value(temperature), fluid.minimum_temperature_K, fluid.maximum_temperature_K)
    property = lookup(fluid, used_temperature, used_pressure)
    return property.value + property.slope_p * (pressure - used_pressure) +
        property.slope_T * (temperature - used_temperature)
end

"""
    JetPumpTL(; nozzle_area_m2=1e-4, nozzle_throat_ratio=0.25, diffuser_ratio=0.25, nozzle_loss=0.05,
        suction_loss=0.005, throat_loss=0.1, diffuser_loss=0.1, minimum_nozzle_pressure_Pa=1)

Simscape Jet Pump (TL)이다. 포트는 (A 질량, A 에너지, S 질량, S 에너지, B 질량, B 에너지)다.
역학 식은 `JetPumpIL`과 같고 (`jet_pump_pressure_drops`) ρ̄ = (ρ_A + ρ_N)/2, ν̄ = (ν_A + ν_N)/2, ρ_N = ρ(T_N, p_N)다.
노즐 출구 온도 T_N은 h(T_N, p_N) = h_A로 정한다 (h = u + p/ρ, 포트 A 절점 온도와 압력의 h, 역류에도).
에너지는 Φ_A + Φ_S + Φ_B = 0이고 각 포트는 포트 대류 식 (들어오는 흐름은 절점의 u, 나가는 흐름은 공통 내부 에너지 u_I)을 쓴다.
포트 대류 면적은 A: A_N, S: A_S, B: A_T다. 물성은 표 밖에서 선형 외삽한다.
내부 미지수: (1) ṁ_A, (2) ṁ_S, (3) p_N, (4) T_N, (5) Φ_A, (6) Φ_S, (7) Φ_B, (8) u_I, (9) T_cA, (10) T_cS, (11) T_cB, (12) ṁ_B.
"""
struct JetPumpTL <: Component
    geometry::JetPumpGeometry
    fluid::ThermalLiquidFluid
end

JetPumpTL(; keywords...) = JetPumpTL(jet_pump_geometry(; keywords...), DEFAULT_THERMAL_LIQUID)

with_domain_parameters(component::JetPumpTL, port_parameters) = JetPumpTL(component.geometry, port_parameters[1])

port_domains(::JetPumpTL) = (TL_TWO_PORTS..., TL_PORT...)
port_node_suffixes(::JetPumpTL) = (TL_TWO_PORT_SUFFIXES..., TL_PORT_SUFFIXES...)
component_internals(::JetPumpTL) = 12
is_linear(::JetPumpTL) = false

function initial_internals(component::JetPumpTL)
    fluid = component.fluid
    temperature_K = fluid.atmospheric_temperature_K
    return [0.0, 0.0, fluid.atmospheric_pressure_Pa, temperature_K, 0.0, 0.0, 0.0, tl_atmospheric_energy(fluid),
        temperature_K, temperature_K, temperature_K, 0.0]
end

function limit_newton_step!(component::JetPumpTL, view, p, step)
    geometry = component.geometry
    fluid = component.fluid
    reference_flow = geometry.nozzle_area_m2 * sqrt(2 * 1000.0 * 1e5)
    for k in (1, 2, 12)
        column = view.internals[k]
        limit = abs(p.z[column]) / 2 + reference_flow
        step[column] = clamp(step[column], -limit, limit)
    end
    column = view.internals[3]
    room = p.z[column] - geometry.minimum_nozzle_pressure_Pa
    if step[column] > room
        step[column] = room
    end
    clip_port_temperature_steps!(step, view, 3)
    clip_newton_step!(step, view.internals[4], TL_NEWTON_TEMPERATURE_STEP_K)
    clip_newton_step!(step, view.internals[8], thermal_liquid_energy_step_limit(fluid))
    for k in 9:11
        clip_newton_step!(step, view.internals[k], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::JetPumpTL, view, point, mode)
    fluid = component.fluid
    geometry = component.geometry
    columns = view.internals
    flow_a = internal(point, view, 1)
    flow_s = internal(point, view, 2)
    flow_b = internal(point, view, 12)
    energy_a = internal(point, view, 5)
    energy_s = internal(point, view, 6)
    energy_b = internal(point, view, 7)
    inner_energy = internal(point, view, 8)

    # 질량·에너지 보존식의 포트 흐름.
    add_flow!(residual, view, 1, flow_a)
    add_flow!(residual, view, 3, flow_s)
    add_flow!(residual, view, 5, flow_b)
    add_flow!(residual, view, 2, energy_a)
    add_flow!(residual, view, 4, energy_s)
    add_flow!(residual, view, 6, energy_b)
    add_jacobian!(jacobian, port_node(view, 1), columns[1], 1.0)
    add_jacobian!(jacobian, port_node(view, 3), columns[2], 1.0)
    add_jacobian!(jacobian, port_node(view, 5), columns[12], 1.0)
    add_jacobian!(jacobian, port_node(view, 2), columns[5], 1.0)
    add_jacobian!(jacobian, port_node(view, 4), columns[6], 1.0)
    add_jacobian!(jacobian, port_node(view, 6), columns[7], 1.0)

    # 포트 대류: A, S, B. 에너지 행은 Φ 열, 온도 행은 T_c 열을 쓴다.
    ports = ((1, 2, columns[1], columns[5], columns[9], geometry.nozzle_area_m2, flow_a, energy_a, 9),
        (3, 4, columns[2], columns[6], columns[10], geometry.suction_area_m2, flow_s, energy_s, 10),
        (5, 6, columns[12], columns[7], columns[11], geometry.throat_area_m2, flow_b, energy_b, 11))
    for (pressure_port, temperature_port, flow_column, energy_column, temperature_column, area, flow, energy,
            temperature_index) in ports
        convection = ConvectionColumns(flow_column, energy_column, temperature_column, columns[8])
        evaluate_port_convection!(residual, jacobian, fluid, port_conductance(fluid, area), view, point, convection,
            1.0, flow, energy, internal(point, view, temperature_index), inner_energy, energy_column,
            temperature_column, pressure_port, temperature_port)
    end

    # 단열: Φ_A + Φ_S + Φ_B = 0 (u_I 열의 행). 질량: ṁ_A + ṁ_S + ṁ_B = 0 (ṁ_B 열의 행).
    residual[columns[8]] += energy_a + energy_s + energy_b
    add_jacobian!(jacobian, columns[8], columns[5], 1.0)
    add_jacobian!(jacobian, columns[8], columns[6], 1.0)
    add_jacobian!(jacobian, columns[8], columns[7], 1.0)
    residual[columns[12]] += flow_a + flow_s + flow_b
    add_jacobian!(jacobian, columns[12], columns[1], 1.0)
    add_jacobian!(jacobian, columns[12], columns[2], 1.0)
    add_jacobian!(jacobian, columns[12], columns[12], 1.0)

    # 역학 식 (행 ṁ_A, ṁ_S, p_N)과 노즐 온도 식 (행 T_N).
    nodes = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 5))
    dual_columns = (nodes..., columns[1], columns[2], columns[3], columns[4])
    pressure_a, temperature_a, pressure_s, pressure_b, mass_flow_a, mass_flow_s, pressure_n, temperature_n =
        seed_duals((across(point, view, 1), across(point, view, 2), across(point, view, 3), across(point, view, 5),
            flow_a, flow_s, internal(point, view, 3), internal(point, view, 4)))
    density_a = tl_extrapolated_property_dual(tl_density, fluid, pressure_a, temperature_a)
    density_n = tl_extrapolated_property_dual(tl_density, fluid, pressure_n, temperature_n)
    viscosity_a = tl_extrapolated_property_dual(tl_kinematic_viscosity, fluid, pressure_a, temperature_a)
    viscosity_n = tl_extrapolated_property_dual(tl_kinematic_viscosity, fluid, pressure_n, temperature_n)
    density = (density_a + density_n) / 2
    viscosity = (viscosity_a + viscosity_n) / 2
    nozzle, suction, mixing = jet_pump_pressure_drops(geometry, mass_flow_a, mass_flow_s, density, viscosity)
    outlet_residual = pressure_b - pressure_n - mixing
    limit_residual = pressure_n - geometry.minimum_nozzle_pressure_Pa
    third = dual_value(limit_residual) < -dual_value(outlet_residual) ? limit_residual : -outlet_residual
    enthalpy_a = tl_extrapolated_property_dual(tl_internal_energy, fluid, pressure_a, temperature_a) +
        pressure_a / density_a
    enthalpy_n = tl_extrapolated_property_dual(tl_internal_energy, fluid, pressure_n, temperature_n) +
        pressure_n / density_n
    # 엔탈피 식은 c_p로 나누어 온도 크기 [K]로 맞춘다.
    heat_capacity = maximum(fluid.specific_heat_J_kgK)
    equations = (pressure_a - pressure_n - nozzle, pressure_s - pressure_n - suction, third,
        (enthalpy_n - enthalpy_a) / heat_capacity)
    stamp_dual_rows!(residual, jacobian, (columns[1], columns[2], columns[3], columns[4]), dual_columns, equations)
    return nothing
end
