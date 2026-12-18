# 열액체 굽은 관 (Simscape Fluids Pipe Bend (TL)): 굽힘 손실, 벽 마찰, 높이 차, 열 저장, 선택적 액체 압축성.
# 식은 Simscape 원본 (pipe_bend.ssc, Pipe Bend (TL) 1.5)을 따른다. 마찰 함수 pipe_pressure_loss는 보호 파일이라
# Pipe Bend (IL)과 같은 `pipe_bend_half_loss`를 쓴다 (작업 500에서 Simscape와 5.6e-8로 맞음).

"""
    PipeBendTL(; diameter_m=0.1, bend_radius_m=0.04, angle_deg=90, elevation_gain_m=0, gravity_m_s2=9.81,
        roughness_m=15e-6, dynamic_compressibility=false, initial_pressure_Pa=101325, initial_temperature_K=293.15,
        nominal_pressure_Pa=101325, nominal_temperature_K=293.15)

열액체 굽은 관이다. 기하와 굽힘 손실 계수 K는 `PipeBendIL`과 같다 (L = r θ, S = π d²/4, V = S L).
상태는 (p_I, T_I)다. ṁ_A, ṁ_B, Φ_A, Φ_B는 포트에서 관으로 들어가는 유량, ṁ_avg = (ṁ_A − ṁ_B)/2, Δz는 A에서 B로의 높이 증가다.
ρ_I, u_I, c_p, β, α는 (T_I, p_I)의 표 값, ν_I = μ_I/ρ_I이고 Δp_X = `pipe_bend_half_loss`(ṁ_X, ρ_I, ν_I)다.

- 압축성 있음: p_A − p_I = Δp_A + ρ_I g Δz/2, p_B − p_I = Δp_B − ρ_I g Δz/2,
  (ṗ_I/β − Ṫ_I α) ρ_I V = ṁ_A + ṁ_B, ṗ_I ∂U/∂p + Ṫ_I ∂U/∂T = Φ_A + Φ_B − ṁ_avg g Δz,
  ∂U/∂p = (ρ h/β − T α) V, ∂U/∂T = (c_p − h α) ρ V.
- 압축성 없음: 물성과 u_I는 (T_I, (p_A + p_B)/2)에서 읽는다. ṁ_A + ṁ_B = 0,
  p_A − p_B = 2 Δp(ṁ_A) + ρ_I g Δz. 에너지 식의 압력 상태 p_c는 ṗ_c = β α Ṫ_I (부피 일정)를 따르고
  (ṗ_c ∂U/∂p + Ṫ_I ∂U/∂T) ρ_nom/ρ_c = Φ_A + Φ_B − ṁ_avg g Δz다 (∂U, ρ_c는 (T_I, p_c), ρ_nom = ρ(T_nom, p_nom)).
  Simscape는 p_c(0) = (p_A + p_B)/2 (시작 식)이다. Nuri는 p_c(0) = p_nom이다.
각 포트의 대류는 u_I와 길이 척도 L/2를 쓴다.
내부 미지수: [ṁ_A, Φ_A, T_cA, ṁ_B, Φ_B, T_cB]. 상태: 압축성 있음 [p_I, T_I], 없음 [p_c, T_I].
검사: `PipeBendIL`과 같고 시작·공칭 압력과 온도 > 0.
"""
struct PipeBendTL <: Component
    geometry::PipeBendIL
    dynamic_compressibility::Bool
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    nominal_pressure_Pa::Float64
    nominal_temperature_K::Float64
    fluid::ThermalLiquidFluid
end

function PipeBendTL(; diameter_m=0.1, bend_radius_m=0.04, angle_deg=90, elevation_gain_m=0, gravity_m_s2=9.81,
        roughness_m=15e-6, dynamic_compressibility=false, initial_pressure_Pa=101325, initial_temperature_K=293.15,
        nominal_pressure_Pa=101325, nominal_temperature_K=293.15)
    geometry = PipeBendIL(; diameter_m, bend_radius_m, angle_deg, elevation_gain_m, gravity_m_s2, roughness_m)
    dynamic_compressibility = liquid_flag(dynamic_compressibility, :dynamic_compressibility)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    initial_temperature_K = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    nominal_pressure_Pa = positive_liquid_parameter(nominal_pressure_Pa, :nominal_pressure_Pa)
    nominal_temperature_K = positive_liquid_parameter(nominal_temperature_K, :nominal_temperature_K)
    return PipeBendTL(geometry, dynamic_compressibility, initial_pressure_Pa, initial_temperature_K,
        nominal_pressure_Pa, nominal_temperature_K, DEFAULT_THERMAL_LIQUID)
end

function with_domain_parameters(component::PipeBendTL, port_parameters)
    return PipeBendTL(component.geometry, component.dynamic_compressibility, component.initial_pressure_Pa,
        component.initial_temperature_K, component.nominal_pressure_Pa, component.nominal_temperature_K,
        port_parameters[1])
end

port_domains(::PipeBendTL) = TL_TWO_PORTS
port_node_suffixes(::PipeBendTL) = TL_TWO_PORT_SUFFIXES
component_states(::PipeBendTL) = 2
component_internals(::PipeBendTL) = 6
has_state_dependent_coefficients(::PipeBendTL) = true
is_linear(::PipeBendTL) = false

function initial_states(component::PipeBendTL)
    pressure_Pa = component.dynamic_compressibility ? component.initial_pressure_Pa : component.nominal_pressure_Pa
    return [pressure_Pa, component.initial_temperature_K]
end

function initial_internals(component::PipeBendTL)
    temperature_K = component.initial_temperature_K
    return [0.0, 0.0, temperature_K, 0.0, 0.0, temperature_K]
end

function limit_newton_step!(component::PipeBendTL, view, p, step)
    clip_port_temperature_steps!(step, view, 2)
    clip_newton_step!(step, view.internals[3], TL_NEWTON_TEMPERATURE_STEP_K)
    clip_newton_step!(step, view.internals[6], TL_NEWTON_TEMPERATURE_STEP_K)
    if !component.dynamic_compressibility
        # 압축성이 없으면 ṁ_A가 암시 꼴 미지수다. 새 |ṁ|을 max(2|ṁ|, S √(2ρ|Δp|), Re 2000 유량)로 자른다.
        fluid = component.fluid
        geometry = component.geometry
        pressure_a = across(p, view, 1)
        pressure_b = across(p, view, 3)
        new_drop = (pressure_a - node_value(step, view, 1)) - (pressure_b - node_value(step, view, 3))
        drop = max(abs(pressure_a - pressure_b), abs(new_drop))
        temperature_K = state(p, view, 2)
        density = tl_density(fluid, temperature_K, component.nominal_pressure_Pa).value
        viscosity = tl_dynamic_viscosity(fluid, temperature_K, component.nominal_pressure_Pa).value
        critical_flow = PIPE_BEND_LAMINAR_REYNOLDS * viscosity * geometry.area_m2 / geometry.diameter_m
        flow = internal(p, view, 1)
        flow_limit = max(2 * abs(flow), geometry.area_m2 * sqrt(2 * density * drop), critical_flow)
        limit_flow_magnitude!(step, view.internals[1], flow, flow_limit)
    end
    return nothing
end

# 물성 이중수 (밀도, 동점성 계수 ν = μ/ρ, 내부 에너지). 온도는 상태라서 상수다.
@inline function pipe_bend_properties(fluid, temperature_K, pressure)
    temperature = zero(pressure) + temperature_K
    density = tl_valid_property_dual(tl_density, fluid, pressure, temperature)
    viscosity = tl_valid_property_dual(tl_dynamic_viscosity, fluid, pressure, temperature)
    energy = tl_valid_property_dual(tl_internal_energy, fluid, pressure, temperature)
    return density, viscosity / density, energy
end

@inline function evaluate!(residual, jacobian, component::PipeBendTL, view, point, mode)
    fluid = component.fluid
    geometry = component.geometry
    temperature_K = state(point, view, 2)
    gravity_Pa_m3_kg = geometry.gravity_m_s2 * geometry.elevation_gain_m
    columns = view.internals

    if component.dynamic_compressibility
        pressure_inside_Pa = state(point, view, 1)
        density, viscosity, energy = pipe_bend_properties(fluid, temperature_K, LocalDual(pressure_inside_Pa, (0.0,)))
        density_kg_m3 = density.value
        viscosity_m2_s = viscosity.value
        inner_energy = energy.value
        inner_energy_slope = 0.0
        for k in 1:2
            column = columns[3k - 2]
            mass_flow = seed_duals((internal(point, view, 3k - 2),))[1]
            gravity_term = (k == 1 ? 1 : -1) * density_kg_m3 * gravity_Pa_m3_kg / 2
            # p_X − p_I − Δp(ṁ_X) ∓ ρ_I g Δz/2 = 0.
            equation = across(point, view, 2k - 1) - pressure_inside_Pa - gravity_term -
                pipe_bend_half_loss(geometry, mass_flow, density_kg_m3, viscosity_m2_s)
            residual[column] += equation.value
            add_jacobian!(jacobian, column, port_node(view, 2k - 1), 1.0)
            add_jacobian!(jacobian, column, column, equation.partials[1])
        end
    else
        pressure_a, pressure_b, mass_flow = seed_duals((across(point, view, 1), across(point, view, 3),
            internal(point, view, 1)))
        density, viscosity, energy = pipe_bend_properties(fluid, temperature_K, (pressure_a + pressure_b) / 2)
        # 식: p_A − p_B − 2 Δp(ṁ_A) − ρ_I g Δz = 0 (ṁ_A 행), ṁ_A + ṁ_B = 0 (ṁ_B 행).
        momentum = pressure_a - pressure_b - 2 * pipe_bend_half_loss(geometry, mass_flow, density, viscosity) -
            density * gravity_Pa_m3_kg
        stamp_dual_rows!(residual, jacobian, (columns[1],), (port_node(view, 1), port_node(view, 3), columns[1]),
            (momentum,))
        residual[columns[4]] += internal(point, view, 1) + internal(point, view, 4)
        add_jacobian!(jacobian, columns[4], columns[1], 1.0)
        add_jacobian!(jacobian, columns[4], columns[4], 1.0)
        inner_energy = energy.value
        # u_I(p̄)의 p_A, p_B 편미분 (같은 값).
        inner_energy_slope = energy.partials[1]
    end

    conductance = port_conductance(fluid, geometry.area_m2, geometry.length_m / 2)
    for k in 1:2
        mass_port = 2k - 1
        energy_port = 2k
        flow_column = columns[3k - 2]
        energy_column = columns[3k - 1]
        temperature_column = columns[3k]
        mass_flow_kg_s = point.z[flow_column]
        add_flow!(residual, view, mass_port, mass_flow_kg_s)
        add_flow!(residual, view, energy_port, point.z[energy_column])
        add_jacobian!(jacobian, port_node(view, mass_port), flow_column, 1.0)
        add_jacobian!(jacobian, port_node(view, energy_port), energy_column, 1.0)
        convection = ConvectionColumns(flow_column, energy_column, temperature_column, 0)
        evaluate_port_convection!(residual, jacobian, fluid, conductance, view, point, convection, 1.0,
            mass_flow_kg_s, point.z[energy_column], point.z[temperature_column], inner_energy, energy_column,
            temperature_column, mass_port, energy_port)
        if inner_energy_slope != 0
            # 포트 대류 식의 u_I 항: 에너지 행 + ṁ⁻ u_I, 온도 행 − 2G (ṁ⁻/M) u_I.
            magnitude = sqrt(mass_flow_kg_s^2 + 4 * conductance^2)
            outflow = (magnitude - mass_flow_kg_s) / 2
            for node in (port_node(view, 1), port_node(view, 3))
                add_jacobian!(jacobian, energy_column, node, outflow * inner_energy_slope)
                add_jacobian!(jacobian, temperature_column, node,
                    -2 * conductance * outflow / magnitude * inner_energy_slope)
            end
        end
    end
    return nothing
end

@inline function state_derivatives!(dx, component::PipeBendTL, view, point, mode)
    fluid = component.fluid
    geometry = component.geometry
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    flow_a_kg_s = internal(point, view, 1)
    flow_b_kg_s = internal(point, view, 4)
    average_flow_kg_s = (flow_a_kg_s - flow_b_kg_s) / 2
    energy_inflow_W = internal(point, view, 2) + internal(point, view, 5) -
        average_flow_kg_s * geometry.gravity_m_s2 * geometry.elevation_gain_m
    volume_m3 = geometry.area_m2 * geometry.length_m
    if component.dynamic_compressibility
        pressure_rate, temperature_rate = chamber_rates(fluid, volume_m3, pressure_Pa, temperature_K,
            flow_a_kg_s + flow_b_kg_s, energy_inflow_W)
        dx[view.states[1]] = pressure_rate
        dx[view.states[2]] = temperature_rate
        return nothing
    end
    # ṗ_c = β α Ṫ (부피 일정)이므로 Σṁ = 0, 에너지 E ρ_c/ρ_nom인 체적실과 같다.
    density = tl_density(fluid, temperature_K, pressure_Pa).value
    nominal_density = tl_density(fluid, component.nominal_temperature_K, component.nominal_pressure_Pa).value
    pressure_rate, temperature_rate = chamber_rates(fluid, volume_m3, pressure_Pa, temperature_K, 0.0,
        energy_inflow_W * density / nominal_density)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    return nothing
end
