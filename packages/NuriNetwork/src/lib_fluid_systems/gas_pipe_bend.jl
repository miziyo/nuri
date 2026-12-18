# 기체 굽은 관 (Simscape Fluids Pipe Bend (G)): 굽힘 손실, 벽 마찰, 열 저장, 선택적 압축성. 완전 기체.
# 식은 Simscape 원본 (pipe_bend.ssc, Pipe Bend (G) 1.5)을 따른다. 마찰 함수는 보호 파일이라
# Pipe Bend (IL)과 같은 `pipe_bend_half_loss`를 쓴다.

"""
    PipeBendG(; diameter_m=0.1, bend_radius_m=0.04, angle_deg=90, roughness_m=15e-6, dynamic_compressibility=true,
        initial_pressure_Pa=101325, initial_temperature_K=293.15, nominal_pressure_Pa=101325, nominal_temperature_K=293.15)

기체 굽은 관이다. 기하와 굽힘 손실 계수 K는 `PipeBendIL`과 같다 (L = r θ, S = π d²/4, V = S L). 높이 차는 없다.
상태는 (p_I, T_I)다. ρ_I = ρ(T_I, p_I), h_I = h(T_I), ν_I = μ/ρ_I이고 Δp_X = `pipe_bend_half_loss`(ṁ_X, ρ_I, ν_I)다.
- 압축성 있음: p_A − p_I = Δp_A, p_B − p_I = Δp_B, 질량·에너지는 `gas_chamber_rates` (Σṁ, Φ_A + Φ_B).
- 압축성 없음: p_I = (p_A + p_B)/2 (ρ_I에 씀), ṁ_A + ṁ_B = 0, p_A − p_B = 2 Δp(ṁ_A).
  에너지 상태 p_c는 ṗ_c (Vρ_c/p_c) − Ṫ_I (Vρ_c/T_I) = 0을 따르고 에너지 식은 (Φ_A + Φ_B) ρ_c/ρ_nom이다.
  Simscape는 p_c(0) = (p_A + p_B)/2 (시작 식)이다. Nuri는 p_c(0) = p_nom이다.
각 포트의 대류는 ht_I,X = h_I + (ṁ_X/(S ρ_I))²/2와 면적 S를 쓴다 (`gas_port_convection`).
내부 미지수: [ṁ_A, Φ_A, T_outA, ṁ_B, Φ_B, T_outB]. 상태: 압축성 있음 [p_I, T_I], 없음 [p_c, T_I].
"""
struct PipeBendG <: Component
    geometry::PipeBendIL
    dynamic_compressibility::Bool
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    nominal_pressure_Pa::Float64
    nominal_temperature_K::Float64
    gas::GasProperties{PerfectGas}
end

function PipeBendG(; diameter_m=0.1, bend_radius_m=0.04, angle_deg=90, roughness_m=15e-6, dynamic_compressibility=true,
        initial_pressure_Pa=101325, initial_temperature_K=293.15, nominal_pressure_Pa=101325, nominal_temperature_K=293.15)
    geometry = PipeBendIL(; diameter_m, bend_radius_m, angle_deg, roughness_m)
    dynamic_compressibility = liquid_flag(dynamic_compressibility, :dynamic_compressibility)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    initial_temperature_K = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    nominal_pressure_Pa = positive_liquid_parameter(nominal_pressure_Pa, :nominal_pressure_Pa)
    nominal_temperature_K = positive_liquid_parameter(nominal_temperature_K, :nominal_temperature_K)
    return PipeBendG(geometry, dynamic_compressibility, initial_pressure_Pa, initial_temperature_K,
        nominal_pressure_Pa, nominal_temperature_K, DEFAULT_GAS)
end

function with_domain_parameters(component::PipeBendG, port_parameters)
    return PipeBendG(component.geometry, component.dynamic_compressibility, component.initial_pressure_Pa,
        component.initial_temperature_K, component.nominal_pressure_Pa, component.nominal_temperature_K,
        port_parameters[1])
end

port_domains(::PipeBendG) = GAS_TWO_PORTS
port_node_suffixes(::PipeBendG) = GAS_TWO_PORT_SUFFIXES
component_states(::PipeBendG) = 2
component_internals(::PipeBendG) = 6
has_state_dependent_coefficients(::PipeBendG) = true
is_linear(::PipeBendG) = false

function initial_states(component::PipeBendG)
    pressure_Pa = component.dynamic_compressibility ? component.initial_pressure_Pa : component.nominal_pressure_Pa
    return [pressure_Pa, component.initial_temperature_K]
end

function initial_internals(component::PipeBendG)
    temperature_K = component.initial_temperature_K
    return [0.0, 0.0, temperature_K, 0.0, 0.0, temperature_K]
end

function limit_newton_step!(component::PipeBendG, view, p, step)
    clip_port_temperature_steps!(step, view, 2)
    clip_newton_step!(step, view.internals[3], TL_NEWTON_TEMPERATURE_STEP_K)
    clip_newton_step!(step, view.internals[6], TL_NEWTON_TEMPERATURE_STEP_K)
    if !component.dynamic_compressibility
        # 압축성이 없으면 ṁ_A가 암시 꼴 미지수다. 새 |ṁ|을 max(2|ṁ|, S √(2ρ|Δp|), Re 2000 유량)로 자른다.
        gas = component.gas
        geometry = component.geometry
        pressure_a = across(p, view, 1)
        pressure_b = across(p, view, 3)
        new_drop = (pressure_a - node_value(step, view, 1)) - (pressure_b - node_value(step, view, 3))
        drop = max(abs(pressure_a - pressure_b), abs(new_drop))
        density = gas_density(gas, state(p, view, 2), max(pressure_a, pressure_b, gas.minimum_pressure_Pa))
        critical_flow = PIPE_BEND_LAMINAR_REYNOLDS * gas_dynamic_viscosity(gas) * geometry.area_m2 / geometry.diameter_m
        flow = internal(p, view, 1)
        flow_limit = max(2 * abs(flow), geometry.area_m2 * sqrt(2 * density * drop), critical_flow)
        limit_flow_magnitude!(step, view.internals[1], flow, flow_limit)
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::PipeBendG, view, point, mode)
    gas = component.gas
    geometry = component.geometry
    area_m2 = geometry.area_m2
    temperature_K = state(point, view, 2)
    columns = gas_local_columns(view, Val(4), Val(6))
    v = seed_duals(gas_local_values(point, view, Val(4), Val(6)))
    pressure_a, pressure_b = v[1], v[3]
    flow_a, flow_b = v[5], v[8]
    for k in 1:2
        add_flow!(residual, view, 2k - 1, internal(point, view, 3k - 2))
        add_flow!(residual, view, 2k, internal(point, view, 3k - 1))
        add_jacobian!(jacobian, port_node(view, 2k - 1), view.internals[3k - 2], 1.0)
        add_jacobian!(jacobian, port_node(view, 2k), view.internals[3k - 1], 1.0)
    end
    if component.dynamic_compressibility
        pressure_inside = zero(pressure_a) + state(point, view, 1)
    else
        pressure_inside = (pressure_a + pressure_b) / 2
    end
    density = gas_density(gas, temperature_K, pressure_inside)
    viscosity = gas_dynamic_viscosity(gas) / density
    inner_enthalpy = gas_enthalpy(gas, temperature_K)
    if component.dynamic_compressibility
        # p_X − p_I − Δp(ṁ_X) = 0.
        flow_equation_a = pressure_a - pressure_inside - pipe_bend_half_loss(geometry, flow_a, density, viscosity)
        flow_equation_b = pressure_b - pressure_inside - pipe_bend_half_loss(geometry, flow_b, density, viscosity)
    else
        # p_A − p_B − 2 Δp(ṁ_A) = 0, ṁ_A + ṁ_B = 0.
        flow_equation_a = pressure_a - pressure_b - 2 * pipe_bend_half_loss(geometry, flow_a, density, viscosity)
        flow_equation_b = flow_a + flow_b
    end
    total_enthalpy_a = inner_enthalpy + (flow_a / (area_m2 * density))^2 / 2
    total_enthalpy_b = inner_enthalpy + (flow_b / (area_m2 * density))^2 / 2
    energy_a, outlet_a = gas_port_convection(gas, area_m2, pressure_a, v[2], flow_a, v[6], v[7], total_enthalpy_a)
    energy_b, outlet_b = gas_port_convection(gas, area_m2, pressure_b, v[4], flow_b, v[9], v[10], total_enthalpy_b)
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (flow_equation_a, energy_a, outlet_a, flow_equation_b, energy_b, outlet_b))
    return nothing
end

@inline function state_derivatives!(dx, component::PipeBendG, view, point, mode)
    gas = component.gas
    geometry = component.geometry
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    volume_m3 = geometry.area_m2 * geometry.length_m
    energy_inflow_W = internal(point, view, 2) + internal(point, view, 5)
    if component.dynamic_compressibility
        mass_inflow_kg_s = internal(point, view, 1) + internal(point, view, 4)
    else
        # 압축성 없음: 질량 식의 우변은 0, 에너지 식은 ρ_c/ρ_nom을 곱한다.
        mass_inflow_kg_s = 0.0
        nominal_density = gas_density(gas, component.nominal_temperature_K, component.nominal_pressure_Pa)
        energy_inflow_W *= gas_density(gas, temperature_K, pressure_Pa) / nominal_density
    end
    pressure_rate, temperature_rate = gas_chamber_rates(gas, volume_m3, pressure_Pa, temperature_K,
        mass_inflow_kg_s, energy_inflow_W)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    return nothing
end
