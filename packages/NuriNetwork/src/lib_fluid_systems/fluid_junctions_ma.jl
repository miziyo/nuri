# 접합부 (Simscape Fluids Moist Air): T-Junction (MA), Y-Junction (MA), Cross-Junction (MA).
# 흐름 모드와 손실 계수는 등온 액체 접합부 (fluid_junctions*.jl)와 같다. 문턱은 레이놀즈 수 대신 압력비 B_lam이다.
# 단열이고 체적이 없다: Φ, ṁ_w의 합이 0. 포트 대류는 습공기 공통 식 (`moist_air_port_convection`)을 쓴다.
# 포트 n개 (T, Y 3, Cross 4). 포트 순서: (A 압력, A 온도, A 비습도, B 셋, …).
# 내부 미지수: (1–n) ṁ_X, (n + 1) p_I, (n + 1 + X) Φ_X, (2n + 1 + X) ṁ_wX, (3n + 2) T_I, (3n + 3) x_w,I.

# 습공기 접합부. law는 등온 액체 접합부 (`TJunctionIL`, `YJunctionIL`, `CrossJunctionIL`)이고 압력 식과 모드를 정한다.
struct JunctionMA{L <: Component} <: Component
    law::L
    laminar_pressure_ratio::Float64
    zero_flow_pressure_ratio::Float64
    air::MoistAirProperties
end

const TJunctionMA = JunctionMA{TJunctionIL}
const YJunctionMA = JunctionMA{YJunctionIL}
const CrossJunctionMA = JunctionMA{CrossJunctionIL}

"""
    TJunctionMA(; laminar_pressure_ratio=0.999, zero_flow_pressure_ratio=0.999995, keywords...)

습공기 T 접합부다. 나머지 매개변수와 모드 식은 `TJunctionIL`과 같다 (손실 꼴 `:crane`, `:custom`, `:constant`).
- 모드 꼴: p_X − p_I = K_X/(2ρ̄S_X²) ṁ_X √(ṁ_X² + ṁ_th²), ṁ_th = S_min √(2 ρ̄ p̄ (1 − B_lam)).
  p̄는 포트 압력의 평균, ρ̄ = p̄/(R(x_w,I) T_I)는 부품 안 (섞인 흐름) 상태의 밀도다.
  모드 문턱은 같은 꼴에 B_0 (`zero_flow_pressure_ratio`)을 넣은 값이다.
- `:constant`: 포트마다 습공기 국부 저항 ṁ_X = S_X √(2ρ̄_X/K_X) Δp/(Δp² + Δp_lam²)^(1/4),
  ρ̄_X = (ρ_X + ρ_I)/2, Δp_lam = (p_X + p_I)/2 · (1 − B_lam).
- 부품 안 전엔탈피 ht_I = h(T_I, x_w,I) (속도 0)와 비습도 x_w,I를 세 포트가 함께 쓴다.
검사: 0 < B_lam < 1, 0 < B_0 < 1.
"""
function TJunctionMA(; laminar_pressure_ratio=0.999, zero_flow_pressure_ratio=0.999995, keywords...)
    return JunctionMA(TJunctionIL(; keywords...), check_laminar_pressure_ratio(laminar_pressure_ratio),
        check_laminar_pressure_ratio(zero_flow_pressure_ratio), DEFAULT_MOIST_AIR)
end

"""
    YJunctionMA(; laminar_pressure_ratio=0.999, zero_flow_pressure_ratio=0.999995, keywords...)

습공기 Y 접합부다. 목표 계수는 `YJunctionIL`, 문턱·밀도·대류는 `TJunctionMA`와 같다.
"""
function YJunctionMA(; laminar_pressure_ratio=0.999, zero_flow_pressure_ratio=0.999995, keywords...)
    return JunctionMA(YJunctionIL(; keywords...), check_laminar_pressure_ratio(laminar_pressure_ratio),
        check_laminar_pressure_ratio(zero_flow_pressure_ratio), DEFAULT_MOIST_AIR)
end

"""
    CrossJunctionMA(; laminar_pressure_ratio=0.999, zero_flow_pressure_ratio=0.999995, keywords...)

습공기 십자 접합부다. 목표 계수는 `CrossJunctionIL`, 문턱·밀도·대류는 `TJunctionMA`와 같다.
"""
function CrossJunctionMA(; laminar_pressure_ratio=0.999, zero_flow_pressure_ratio=0.999995, keywords...)
    return JunctionMA(CrossJunctionIL(; keywords...), check_laminar_pressure_ratio(laminar_pressure_ratio),
        check_laminar_pressure_ratio(zero_flow_pressure_ratio), DEFAULT_MOIST_AIR)
end

function with_domain_parameters(component::JunctionMA, port_parameters)
    return JunctionMA(component.law, component.laminar_pressure_ratio, component.zero_flow_pressure_ratio,
        port_parameters[1])
end

port_domains(component::JunctionMA) = ntuple(k -> MOIST_AIR_PORT[mod1(k, 3)], 3 * junction_port_count(component.law))
port_node_suffixes(component::JunctionMA) =
    ntuple(k -> MOIST_AIR_PORT_SUFFIXES[mod1(k, 3)], 3 * junction_port_count(component.law))
component_internals(component::JunctionMA) = 3 * junction_port_count(component.law) + 3
is_linear(::JunctionMA) = false
junction_has_modes(component::JunctionMA) = junction_has_modes(component.law)
component_states(component::JunctionMA) = component_states(component.law)
component_guards(component::JunctionMA) = component_guards(component.law)
guard_directions(component::JunctionMA) = guard_directions(component.law)
initial_mode(component::JunctionMA) = initial_mode(component.law)
initial_states(component::JunctionMA) = initial_states(component.law)

function initial_internals(component::JunctionMA)
    air = component.air
    count = junction_port_count(component.law)
    return [zeros(count); air.atmospheric_pressure_Pa; zeros(2 * count); air.atmospheric_temperature_K;
        nominal_across(MoistAirWater)]
end

# 포트 압력의 평균 p̄와 부품 안 상태의 밀도 ρ̄ = p̄/(R(x_w,I) T_I). 인수는 실수 또는 이중수다.
@inline function junction_moist_air_state(air, pressures, inner_temperature, inner_humidity)
    mean_pressure = sum(pressures) / length(pressures)
    mean_density = mean_pressure / (moist_air_gas_constant(air, inner_humidity) * inner_temperature)
    return mean_pressure, mean_density
end

# 압력비 B의 문턱 유량 S_min √(2 ρ̄ p̄ (1 − B)) [kg/s].
@inline function junction_pressure_ratio_flow(law, mean_density, mean_pressure, ratio)
    return minimum(junction_port_areas(law)) * sqrt(2 * mean_density * abs(mean_pressure) * (1 - ratio))
end

# 현재 점의 (p̄, ρ̄) 값 (실수).
function junction_moist_air_point_state(component::JunctionMA, view, point)
    count = junction_port_count(component.law)
    pressures = ntuple(port -> across(point, view, 3 * port - 2), count)
    temperature_K = max(internal(point, view, 3 * count + 2), component.air.minimum_temperature_K)
    return junction_moist_air_state(component.air, pressures, temperature_K, internal(point, view, 3 * count + 3))
end

function junction_moist_air_threshold(component::JunctionMA, view, point, ratio)
    mean_pressure, mean_density = junction_moist_air_point_state(component, view, point)
    return junction_pressure_ratio_flow(component.law, mean_density, mean_pressure, ratio)
end

function junction_point_mode(component::JunctionMA, view, point, mode)
    threshold = junction_moist_air_threshold(component, view, point, component.zero_flow_pressure_ratio)
    flows = ntuple(port -> internal(point, view, port), junction_port_count(component.law))
    return junction_mode_from_flows(component.law, flows, threshold, mode)
end

settled_mode(component::JunctionMA, view, point, mode) = junction_point_mode(component, view, point, mode)
next_mode(component::JunctionMA, mode, guard, view, point) = junction_point_mode(component, view, point, mode)

@inline function guards!(values, component::JunctionMA, view, point, mode)
    if !junction_has_modes(component)
        return nothing
    end
    threshold = junction_moist_air_threshold(component, view, point, component.zero_flow_pressure_ratio)
    write_junction_guards!(values, view, point, threshold, junction_port_count(component.law))
    return nothing
end

@inline function state_derivatives!(dx, component::JunctionMA, view, point, mode)
    if junction_has_modes(component)
        threshold = junction_moist_air_threshold(component, view, point, component.zero_flow_pressure_ratio)
        write_junction_loss_derivatives!(dx, component.law, view, point, mode, threshold)
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::JunctionMA, view, point, mode)
    air = component.air
    law = component.law
    count = junction_port_count(law)
    areas = junction_port_areas(law)
    columns = view.internals
    center = count + 1

    # 절점 보존식: 포트마다 (ṁ_X, Φ_X, ṁ_wX).
    for port in 1:count
        for (offset, index) in ((1, port), (2, center + port), (3, 2 * count + 1 + port))
            node = 3 * (port - 1) + offset
            add_flow!(residual, view, node, internal(point, view, index))
            add_jacobian!(jacobian, port_node(view, node), columns[index], 1.0)
        end
    end

    duals = seed_duals((ntuple(k -> across(point, view, k), 3 * count)...,
        ntuple(k -> internal(point, view, k), 3 * count + 3)...))
    pressures = ntuple(port -> duals[3 * port - 2], count)
    temperatures = ntuple(port -> duals[3 * port - 1], count)
    humidities = ntuple(port -> duals[3 * port], count)
    offset = 3 * count
    flows = ntuple(port -> duals[offset + port], count)
    center_pressure = duals[offset + center]
    energy_flows = ntuple(port -> duals[offset + center + port], count)
    vapor_flows = ntuple(port -> duals[offset + 2 * count + 1 + port], count)
    inner_temperature = duals[offset + 3 * count + 2]
    inner_humidity = duals[offset + 3 * count + 3]

    # 압력 식 (행 1–n).
    if junction_has_modes(component)
        mean_pressure, mean_density = junction_moist_air_state(air, pressures, inner_temperature, inner_humidity)
        threshold = junction_pressure_ratio_flow(law, mean_density, mean_pressure, component.laminar_pressure_ratio)
        momentum = ntuple(count) do port
            loss = state(point, view, port)
            flow = flows[port]
            pressures[port] - center_pressure - loss / (2 * mean_density * areas[port]^2) * flow * sqrt(flow^2 + threshold^2)
        end
    else
        base = junction_base(law)
        center_density = moist_air_node_density(air, center_pressure, inner_temperature, inner_humidity)
        momentum = ntuple(count) do port
            port_density = moist_air_node_density(air, pressures[port], temperatures[port], humidities[port])
            flows[port] - fitting_mass_flow(pressures[port] - center_pressure, (port_density + center_density) / 2,
                areas[port], base.constant_losses[port],
                (pressures[port] + center_pressure) / 2 * (1 - component.laminar_pressure_ratio))
        end
    end
    # 질량 보존 (행 n + 1), 포트 대류 (에너지 행 n + 1 + X, 수증기 행 2n + 1 + X), 에너지·수증기 보존 (마지막 두 행).
    inner_enthalpy = moist_air_enthalpy(air, inner_temperature, inner_humidity)
    convection = ntuple(port -> moist_air_port_convection(air, areas[port], pressures[port], temperatures[port],
        humidities[port], flows[port], energy_flows[port], vapor_flows[port], inner_enthalpy, inner_humidity), count)
    equations = (momentum..., sum(flows), ntuple(port -> convection[port][1], count)...,
        ntuple(port -> convection[port][2], count)..., sum(energy_flows), sum(vapor_flows))
    dual_columns = (ntuple(k -> port_node(view, k), 3 * count)..., columns...)
    stamp_dual_rows!(residual, jacobian, columns, dual_columns, equations)
    return nothing
end

function limit_newton_step!(component::JunctionMA, view, point, step)
    law = component.law
    count = junction_port_count(law)
    clip_moist_air_port_steps!(step, view, count)
    clip_newton_step!(step, view.internals[3 * count + 2], TL_NEWTON_TEMPERATURE_STEP_K)
    clip_newton_step!(step, view.internals[3 * count + 3], MOIST_AIR_NEWTON_HUMIDITY_STEP)
    if !junction_has_modes(component)
        return nothing
    end
    mean_pressure, mean_density = junction_moist_air_point_state(component, view, point)
    threshold = junction_pressure_ratio_flow(law, mean_density, mean_pressure, component.laminar_pressure_ratio)
    pressures = ntuple(port -> across(point, view, 3 * port - 2), count)
    pressure_steps = ntuple(port -> node_value(step, view, 3 * port - 2), count)
    limit_junction_flow_steps!(step, view, point, junction_port_areas(law), mean_density, threshold, pressures,
        pressure_steps)
    return nothing
end
