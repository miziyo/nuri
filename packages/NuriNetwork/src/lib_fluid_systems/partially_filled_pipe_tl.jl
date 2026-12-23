# 열액체 부분 충전 관 (Simscape Fluids Partially Filled Pipe (TL)).
# 원본은 보호된 파일이라 식은 PC의 Simscape 탐침 12개에서 찾았다 (docs/reports/501m-partially-filled-pipe-tl-probe.md).
# 역학 (수위, 모드, 마찰)은 `PartiallyFilledPipeIL`과 같고, 관 온도 T와 숨은 압력 p̃가 상태로 더해진다.
# 포트: (A 질량, A 에너지, B 질량, B 에너지). 입력 AL [m], 출력 l [m].
# 상태: [l, T, p̃]. 내부 미지수: [ṁ_A, Φ_A, T_cA, ṁ_B, Φ_B, T_cB].

"""
    PartiallyFilledPipeTL(; length_m=5, area_m2=0.01, hydraulic_diameter_m=0.1128, elevation_drop_m=5,
        initial_level_m=5, gravity_m_s2=9.81, added_length_m=1, roughness_m=15e-6, laminar_reynolds=2000,
        turbulent_reynolds=4000, shape_factor=64, initial_temperature_K=293.15, initial_pressure_Pa=nothing)

열액체 부분 충전 관이다. 기하, 모드 (0 드러남, 1 잠김, 2 넘침, 3 빈 관), 마찰 계수는 `PartiallyFilledPipeIL`과 같다.
물성 기준 두 가지:
- 관 상태: p_I = (p_A + p_B)/2, ρ_I = ρ(T, p_I), ν_I = μ(T, p_I)/ρ_I, u_I = u(T, p_I). 마찰과 포트 대류가 쓴다.
- 숨은 압력 p̃: ρ_M = ρ(T, p̃), u = u(T, p̃), c_p, α, β도 (T, p̃)에서 읽는다. dp̃/dt = α β dT/dt (부피를 고정한 채
  데운 액체의 압력)이고 p̃(0) = initial_pressure_Pa다 (Simscape는 시작 시각의 p_I. nothing이면 대기압).
운동량: p_A − p_B + ρ_M g l = f L_eff/D_h ṁ|ṁ|/(2 ρ_I A²), ṁ = −ṁ_B, Re = |ṁ| D_h/(ρ_I ν_I A).
포트 대류: Foundation (TL) 포트 식, 면적 A, 길이 척도 L/2 (5 D_h 한계. 탐침은 한계 쪽만 확인했다), 나가는 흐름은 u_I.
에너지: V = A L l/H, c_v = c_p − α² T β/ρ_M, C = (V + 1e-4 A L) ρ_M c_v.
- 모드 1 (잠김), 2 (넘침): ṁ_A = −ṁ_B, dl/dt = 0, C dT/dt = Φ_A + Φ_B + ṁ_A g l.
  잠김인데 l < H (부분 충전인 채 다시 잠김)이면 Simscape는 Φ_A를 관에서 빼지 않는다: C dT/dt = Φ_B + ṁ_A g l.
- 모드 0 (드러남): ṁ_A = 0, dl/dt = ṁ_B H/(ρ_M A L), C dT/dt = Φ_B − ṁ_B u − p_A dV/dt − ṁ_B g l (p_A dV/dt는 자유 수면의 일).
  포트 A의 전도 Φ_A는 절점으로는 흐르지만 관의 에너지 식에는 들어가지 않는다.
- 모드 3 (빈 관): ṁ_A = 0, dl/dt = 0, dT/dt = 0.
검사: `PartiallyFilledPipeIL`과 같고 시작 온도 > 0, 시작 압력 > 0.
"""
struct PartiallyFilledPipeTL <: Component
    geometry::PartiallyFilledPipeIL
    initial_temperature_K::Float64
    initial_pressure_Pa::Union{Nothing, Float64}
    fluid::ThermalLiquidFluid
end

function PartiallyFilledPipeTL(; length_m=5, area_m2=0.01, hydraulic_diameter_m=0.1128, elevation_drop_m=5,
        initial_level_m=5, gravity_m_s2=9.81, added_length_m=1, roughness_m=15e-6, laminar_reynolds=2000,
        turbulent_reynolds=4000, shape_factor=64, initial_temperature_K=293.15, initial_pressure_Pa=nothing)
    geometry = PartiallyFilledPipeIL(; length_m, area_m2, hydraulic_diameter_m, elevation_drop_m, initial_level_m,
        gravity_m_s2, added_length_m, roughness_m, laminar_reynolds, turbulent_reynolds, shape_factor)
    initial_temperature_K = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    if !isnothing(initial_pressure_Pa)
        initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    end
    return PartiallyFilledPipeTL(geometry, initial_temperature_K, initial_pressure_Pa, DEFAULT_THERMAL_LIQUID)
end

function with_domain_parameters(component::PartiallyFilledPipeTL, port_parameters)
    return PartiallyFilledPipeTL(component.geometry, component.initial_temperature_K, component.initial_pressure_Pa,
        port_parameters[1])
end

port_domains(::PartiallyFilledPipeTL) = TL_TWO_PORTS
port_node_suffixes(::PartiallyFilledPipeTL) = TL_TWO_PORT_SUFFIXES
component_states(::PartiallyFilledPipeTL) = 3
component_internals(::PartiallyFilledPipeTL) = 6
component_inputs(::PartiallyFilledPipeTL) = 1
component_outputs(::PartiallyFilledPipeTL) = 1
is_linear(::PartiallyFilledPipeTL) = false
has_state_dependent_coefficients(::PartiallyFilledPipeTL) = true

# 숨은 압력 p̃의 시작값 [Pa].
function partially_filled_initial_pressure(component::PartiallyFilledPipeTL)
    pressure = component.initial_pressure_Pa
    if isnothing(pressure)
        return component.fluid.atmospheric_pressure_Pa
    end
    return pressure
end

function initial_states(component::PartiallyFilledPipeTL)
    return [component.geometry.initial_level_m, component.initial_temperature_K,
        partially_filled_initial_pressure(component)]
end

function initial_internals(component::PartiallyFilledPipeTL)
    temperature_K = component.initial_temperature_K
    return [0.0, 0.0, temperature_K, 0.0, 0.0, temperature_K]
end

function limit_newton_step!(component::PartiallyFilledPipeTL, view, p, step)
    clip_port_temperature_steps!(step, view, 2)
    clip_newton_step!(step, view.internals[3], TL_NEWTON_TEMPERATURE_STEP_K)
    clip_newton_step!(step, view.internals[6], TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::PartiallyFilledPipeTL, view, point, mode)
    fluid = component.fluid
    geometry = component.geometry
    level = state(point, view, 1)
    temperature_K = state(point, view, 2)
    hidden_pressure_Pa = state(point, view, 3)
    columns = view.internals
    # 정수압 밀도 ρ_M = ρ(T, p̃)는 상태만의 함수다.
    hidden_density = tl_density(fluid, temperature_K, hidden_pressure_Pa).value
    pressure_a, pressure_b, flow_b = seed_duals((across(point, view, 1), across(point, view, 3),
        internal(point, view, 4)))
    # 관 상태 (T, p_I)의 ρ_I, ν_I = μ_I/ρ_I, u_I.
    density, viscosity, energy = pipe_bend_properties(fluid, temperature_K, (pressure_a + pressure_b) / 2)
    # 운동량 (ṁ_B 행): p_A − p_B + ρ_M g l − Δp_f(−ṁ_B) = 0.
    friction = partially_filled_pipe_friction(geometry, -flow_b, density, level, viscosity)
    momentum = pressure_a - pressure_b + hidden_density * geometry.gravity_m_s2 * level - friction
    stamp_dual_rows!(residual, jacobian, (columns[4],), (port_node(view, 1), port_node(view, 3), columns[4]),
        (momentum,))
    # ṁ_A 행: 잠김·넘침이면 ṁ_A + ṁ_B = 0, 아니면 ṁ_A = 0.
    residual[columns[1]] += internal(point, view, 1)
    add_jacobian!(jacobian, columns[1], columns[1], 1.0)
    if partially_filled_flows_through_a(mode)
        residual[columns[1]] += internal(point, view, 4)
        add_jacobian!(jacobian, columns[1], columns[4], 1.0)
    end

    inner_energy = energy.value
    # u_I(p_I)의 p_A, p_B 편미분 (같은 값).
    inner_energy_slope = energy.partials[1]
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
        # 포트 대류 식의 u_I 항: 에너지 행 + ṁ⁻ u_I, 온도 행 − 2G (ṁ⁻/M) u_I.
        magnitude = sqrt(mass_flow_kg_s^2 + 4 * conductance^2)
        outflow = (magnitude - mass_flow_kg_s) / 2
        for node in (port_node(view, 1), port_node(view, 3))
            add_jacobian!(jacobian, energy_column, node, outflow * inner_energy_slope)
            add_jacobian!(jacobian, temperature_column, node, -2 * conductance * outflow / magnitude * inner_energy_slope)
        end
    end
    return nothing
end

@inline function state_derivatives!(dx, component::PartiallyFilledPipeTL, view, point, mode)
    fluid = component.fluid
    geometry = component.geometry
    level = state(point, view, 1)
    temperature_K = state(point, view, 2)
    hidden_pressure_Pa = state(point, view, 3)
    dx[view.states[1]] = 0.0
    dx[view.states[2]] = 0.0
    dx[view.states[3]] = 0.0
    if mode == 3
        return nothing
    end
    drop_m = geometry.elevation_drop_m
    area_m2 = geometry.area_m2
    length_m = geometry.length_m
    gravity = geometry.gravity_m_s2
    flow_a = internal(point, view, 1)
    energy_a = internal(point, view, 2)
    flow_b = internal(point, view, 4)
    energy_b = internal(point, view, 5)
    # (T, p̃)의 물성.
    density = tl_density(fluid, temperature_K, hidden_pressure_Pa).value
    inner_energy = tl_internal_energy(fluid, temperature_K, hidden_pressure_Pa).value
    specific_heat = tl_specific_heat(fluid, temperature_K, hidden_pressure_Pa).value
    expansion = tl_expansion(fluid, temperature_K, hidden_pressure_Pa).value
    bulk_modulus = tl_bulk_modulus(fluid, temperature_K, hidden_pressure_Pa).value
    # 정적 비열 c_v = c_p − α² T β/ρ_M, 열용량 C = (V + 1e-4 V_max) ρ_M c_v.
    volume_specific_heat = specific_heat - expansion^2 * temperature_K * bulk_modulus / density
    volume_m3 = area_m2 * length_m * level / drop_m
    capacity = (volume_m3 + 1e-4 * area_m2 * length_m) * density * volume_specific_heat
    if mode == 0
        # ρ_M A (L/H) dl/dt = ṁ_B, dV/dt = ṁ_B/ρ_M.
        volume_rate = flow_b / density
        dx[view.states[1]] = flow_b * drop_m / (density * area_m2 * length_m)
        pressure_a = across(point, view, 1)
        energy_inflow = energy_b - flow_b * inner_energy - pressure_a * volume_rate - flow_b * gravity * level
    else
        energy_inflow = energy_b + flow_a * gravity * level
        # 부분 충전인 채 잠김 (모드 1, l < H)이면 Φ_A가 빠진다 (Simscape 기록).
        if mode == 2
            energy_inflow += energy_a
        elseif level >= drop_m
            energy_inflow += energy_a
        end
    end
    temperature_rate = energy_inflow / capacity
    dx[view.states[2]] = temperature_rate
    dx[view.states[3]] = expansion * bulk_modulus * temperature_rate
    return nothing
end

@inline function component_outputs!(y, component::PartiallyFilledPipeTL, view, point, mode)
    y[view.outputs[1]] = state(point, view, 1)
    return nothing
end

# 감시 함수는 `PartiallyFilledPipeIL`과 같다 (ṁ_B는 내부 미지수 4).
component_guards(::PartiallyFilledPipeTL) = 3
guard_directions(::PartiallyFilledPipeTL) = (1, 1, 1)

@inline function guards!(g, component::PartiallyFilledPipeTL, view, point, mode)
    submerged_level = input(point, view, 1)
    level = state(point, view, 1)
    flow_b = internal(point, view, 4)
    if mode == 1
        g[view.guards[1]] = -submerged_level
    else
        g[view.guards[1]] = submerged_level
    end
    g[view.guards[2]] = -1.0
    g[view.guards[3]] = -1.0
    if mode == 0
        g[view.guards[2]] = min(level - component.geometry.elevation_drop_m, flow_b)
        g[view.guards[3]] = min(-level, -flow_b)
    elseif mode == 2
        g[view.guards[2]] = -flow_b
    elseif mode == 3
        g[view.guards[3]] = flow_b
    end
    return nothing
end

next_mode(component::PartiallyFilledPipeTL, mode, guard) = next_mode(component.geometry, mode, guard)
