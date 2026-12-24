# 작업 508e: 2상 열교환기 인터페이스. Condenser Evaporator (2P-G 등)의 2상 쪽 체적이다.
# 507 열교환기 인터페이스 (TL, G)와 같은 틀이다: 한 체적 (상태 p_I, u_I, ρ_c)과 포트 A, B, 열 포트 H.
# - 운동량: p_X − p_I = Δp(ṁ_X)/2, Δp는 쪽 기하 (`HeatExchangerGeometry`)의 압력 손실 식 (ρ_I, μ_I).
# - 포트 대류: 2상 포트 대류 식 (`two_phase_port_convection`, 포트 면적 S_port), ht_I = h_I + (ṁ_X v_I/S_port)²/2.
# - 열 포트: T_H = T_I (체적 온도), Q_H는 H에서 2상으로 들어간다. 열은 부모 부품이 정한다.
# - 체적: 2상 체적 식 (`two_phase_chamber_rates`, 질량 보정 시간 상수 τ).
# 2상 관 (`Pipe2P`)과 달리 포트 속도 변화 항 |δv| ṁ/S가 없다. 이 항은 |·|의 꺾임 때문에 작은 유량에서
# 시간 걸음을 아주 작게 만들었다 (0.01 kg/s, 2026-12-24).

"""
    TwoPhaseHeatExchangerInterface

2상 열교환기 인터페이스다 (`two_phase_heat_exchanger_interface(geometry; ...)`로 만든다).
포트는 (A, A 에너지, B, B 에너지, H), 상태는 (p_I, u_I, ρ_c), 내부 미지수는 (ṁ_A, Φ_A, ṁ_B, Φ_B, Q_H)다.
"""
struct TwoPhaseHeatExchangerInterface{F} <: Component
    flow::F
    volume_m3::Float64
    time_constant_s::Float64
    energy_spec::Symbol
    initial_pressure_Pa::Float64
    initial_energy_value::Float64
    fluid::TwoPhaseFluid
    viscosity_table::Matrix{Float64}
end

"""
    two_phase_heat_exchanger_interface(geometry; volume_m3=geometry.volume_m3, time_constant_s=0.1,
        energy_spec=:temperature, initial_pressure_Pa=101325, initial_temperature_K=293.15, initial_quality=0.5,
        initial_enthalpy_J_kg=1.5e6)

쪽 유동 모델 geometry (`HeatExchangerGeometry` 또는 판 `PlateFlowModel`)의 2상 인터페이스다. 체적 V는 volume_m3다. 처음 에너지는 `Pipe2P`와 같은 지정 방식이다
(`:temperature`, `:quality`, `:enthalpy`).
"""
function two_phase_heat_exchanger_interface(geometry; volume_m3=geometry.volume_m3, time_constant_s=0.1,
        energy_spec=:temperature, initial_pressure_Pa=101325, initial_temperature_K=293.15, initial_quality=0.5,
        initial_enthalpy_J_kg=1.5e6)
    energy_value = Dict(:temperature => initial_temperature_K, :quality => initial_quality,
        :enthalpy => initial_enthalpy_J_kg)
    if !haskey(energy_value, energy_spec)
        throw(ArgumentError("energy_spec must be :temperature, :quality or :enthalpy"))
    end
    fluid = DEFAULT_TWO_PHASE_FLUID
    return TwoPhaseHeatExchangerInterface(geometry, positive_liquid_parameter(volume_m3, :volume_m3),
        positive_liquid_parameter(time_constant_s, :time_constant_s), energy_spec,
        positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa), Float64(energy_value[energy_spec]),
        fluid, three_zone_viscosity_table(fluid))
end

function with_domain_parameters(component::TwoPhaseHeatExchangerInterface, port_parameters)
    fluid = port_parameters[1]
    return TwoPhaseHeatExchangerInterface(component.flow, component.volume_m3, component.time_constant_s,
        component.energy_spec, component.initial_pressure_Pa, component.initial_energy_value, fluid,
        three_zone_viscosity_table(fluid))
end

port_domains(::TwoPhaseHeatExchangerInterface) = (TWO_PHASE_TWO_PORTS..., Thermal)
port_node_suffixes(::TwoPhaseHeatExchangerInterface) = (TWO_PHASE_TWO_PORT_SUFFIXES..., "")
component_states(::TwoPhaseHeatExchangerInterface) = 3
component_internals(::TwoPhaseHeatExchangerInterface) = 5
has_state_dependent_coefficients(::TwoPhaseHeatExchangerInterface) = true
is_linear(::TwoPhaseHeatExchangerInterface) = false

initial_states(component::TwoPhaseHeatExchangerInterface) = two_phase_initial_volume_states(component.fluid,
    component.initial_pressure_Pa, component.energy_spec, component.initial_energy_value)

initial_internals(::TwoPhaseHeatExchangerInterface) = zeros(5)

function limit_newton_step!(component::TwoPhaseHeatExchangerInterface, view, p, step)
    clip_two_phase_energy_steps!(step, view, 2)
    return nothing
end

# 체적 상태 (p_I, u_I)의 (v_I, μ_I, T_I).
function two_phase_interface_properties(component::TwoPhaseHeatExchangerInterface, view, point)
    fluid = component.fluid
    pressure_Pa = state(point, view, 1)
    unorm = first(two_phase_normalized_energy(fluid, state(point, view, 2), pressure_Pa))
    specific_volume = two_phase_specific_volume(fluid, unorm, pressure_Pa)
    viscosity = three_zone_lookup(fluid, component.viscosity_table, unorm, pressure_Pa)
    temperature = two_phase_temperature(fluid, unorm, pressure_Pa)
    return specific_volume, viscosity, temperature
end

@inline function evaluate!(residual, jacobian, component::TwoPhaseHeatExchangerInterface, view, point, mode)
    fluid = component.fluid
    port_area = heat_exchanger_port_area(component.flow)
    pressure_I = state(point, view, 1)
    energy_I = state(point, view, 2)
    specific_volume_I, viscosity_I, temperature_I = two_phase_interface_properties(component, view, point)
    enthalpy_I = energy_I + pressure_I * specific_volume_I

    # 포트 A (k = 1)와 B (k = 2): 운동량, 대류 에너지.
    for k in 1:2
        rows = (view.internals[2k - 1], view.internals[2k])
        columns = (port_node(view, 2k - 1), port_node(view, 2k), rows...)
        values = (across(point, view, 2k - 1), across(point, view, 2k), point.z[rows[1]], point.z[rows[2]])
        node_pressure, node_energy, mass_flow, energy_flow = seed_duals(values)
        add_flow!(residual, view, 2k - 1, mass_flow.value)
        add_flow!(residual, view, 2k, energy_flow.value)
        add_jacobian!(jacobian, port_node(view, 2k - 1), rows[1], 1.0)
        add_jacobian!(jacobian, port_node(view, 2k), rows[2], 1.0)
        loss = heat_exchanger_pressure_loss(component.flow, mass_flow, 1 / specific_volume_I, viscosity_I) / 2
        momentum = node_pressure - pressure_I - loss
        inner_total_enthalpy = enthalpy_I + (mass_flow * specific_volume_I / port_area)^2 / 2
        energy = two_phase_port_convection(fluid, port_area, node_pressure, node_energy, mass_flow, energy_flow,
            inner_total_enthalpy)
        stamp_dual_rows!(residual, jacobian, rows, columns, (momentum, energy))
    end

    # 열 포트: T_H − T_I = 0, Q_H는 H에서 2상으로 들어간다.
    heat_column = view.internals[5]
    add_flow!(residual, view, 5, point.z[heat_column])
    add_jacobian!(jacobian, port_node(view, 5), heat_column, 1.0)
    residual[heat_column] += across(point, view, 5) - temperature_I
    add_jacobian!(jacobian, heat_column, port_node(view, 5), 1.0)
    return nothing
end

@inline function state_derivatives!(dx, component::TwoPhaseHeatExchangerInterface, view, point, mode)
    mass_inflow = internal(point, view, 1) + internal(point, view, 3)
    energy_inflow = internal(point, view, 2) + internal(point, view, 4) + internal(point, view, 5)
    pressure_rate, energy_rate, density_rate = two_phase_chamber_rates(component.fluid, component.volume_m3,
        component.time_constant_s, state(point, view, 1), state(point, view, 2), state(point, view, 3), mass_inflow,
        energy_inflow)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = energy_rate
    dx[view.states[3]] = density_rate
    return nothing
end
