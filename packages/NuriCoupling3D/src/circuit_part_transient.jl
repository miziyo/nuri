# 1D 열액체 회로와 3D 부품 하나를 시간에 따라 잇는다. 시간 단계 하나는 세 부분이다.
#   1. 유량과 부품에 들어가는 온도를 앞의 두 시각에서 직선으로 이어 짐작하고, 3D의 온도를 새 시각까지 푼다.
#   2. 부품이 내보내는 온도를 앞 시각의 값에서 새 값까지 직선으로 바꾸면서 1D 회로를 새 시각까지 푼다.
#      들어오는 온도가 짐작과 다르면 나가는 온도도 그만큼 바뀐다 (3D의 온도는 들어오는 온도에 대해 1차식이다).
#   3. 회로가 준 들어오는 온도로 3D의 온도를 고친다.
# 그래서 되풀이하지 않아도 두 풀이의 온도가 새 시각에 같다. 유량의 짐작과 실제의 차이는 시간 간격의 제곱에 비례한다.
# 3D의 흐름은 그 순간의 유량에 맞는 정상 흐름이다.

const FLOW_NODE_RATIO = 1.5
# 마디 가까이에서는 마디의 흐름을 그대로 쓴다. 유량이 아주 조금 변할 때 새 흐름을 풀지 않는다.
const FLOW_NODE_REST = 0.02
const LOWEST_REYNOLDS = 1.0

"""
    FlowMap(solve_flow, first_flow_kg_s, first_pattern; lowest_flow_kg_s)

유량마다의 정상 흐름. 마디는 `first_flow_kg_s`에 1.5의 거듭제곱을 곱한 유량이다. 필요한 마디만 `solve_flow(유량) -> FlowPattern`으로 푼다.
마디 사이에서는 흐름의 모양과 압력 강하 / 유량을 유량에 대해 직선으로 잇는다. 그러면 층류의 Δp = a ṁ + b ṁ²을 정확히 나타낸다.
`lowest_flow_kg_s`보다 작은 유량에서는 모양이 변하지 않는다고 본다.
"""
struct FlowMap{F}
    solve_flow::F
    first_flow_kg_s::Float64
    lowest_flow_kg_s::Float64
    nodes::Dict{Int, NuriFlow3D.FlowPattern}
end

FlowMap(solve_flow, first_flow_kg_s::Real, first_pattern::NuriFlow3D.FlowPattern; lowest_flow_kg_s::Real=0.0) =
    FlowMap(solve_flow, Float64(first_flow_kg_s), Float64(lowest_flow_kg_s), Dict(0 => first_pattern))

node_flow(map::FlowMap, number::Integer) = map.first_flow_kg_s * FLOW_NODE_RATIO^number
node_pattern!(map::FlowMap, number::Integer) = get!(() -> map.solve_flow(node_flow(map, number)), map.nodes, number)

"""
    flow_at!(map::FlowMap, mass_flow_kg_s) -> (pattern, slope)

유량에 맞는 흐름의 모양과, 압력 강하 / 유량이 유량에 따라 변하는 기울기 (Pa s/m³ / (kg/s)).
"""
function flow_at!(map::FlowMap, mass_flow_kg_s::Real)
    flow = max(Float64(mass_flow_kg_s), map.lowest_flow_kg_s)
    place = log(flow / map.first_flow_kg_s) / log(FLOW_NODE_RATIO)
    number = round(Int, place)
    if abs(flow / node_flow(map, number) - 1) <= FLOW_NODE_REST
        return node_pattern!(map, number), 0.0
    end
    number = floor(Int, place)
    # 마디 옆의 쉬는 구간을 뺀 나머지를 직선으로 잇는다.
    start, stop = node_flow(map, number) * (1 + FLOW_NODE_REST), node_flow(map, number + 1) * (1 - FLOW_NODE_REST)
    lower, upper = node_pattern!(map, number), node_pattern!(map, number + 1)
    slope = (upper.resistance_Pa_s_m3 - lower.resistance_Pa_s_m3) / (stop - start)
    return NuriFlow3D.blend_patterns(lower, upper, (flow - start) / (stop - start)), mass_flow_kg_s < flow ? 0.0 : slope
end

"""
    TransientPartStep

시각마다의 기록: 시각 (s), 유량 (kg/s), 부품에 들어가고 나오는 온도 (K), 부품 양쪽의 압력 차이 (Pa), 유체가 벽에서 받는 열과 고체로 들어오는 열 (W),
유체와 고체에 저장된 열 (J), 벽의 가장 높은 온도 (K), 고체 측정점의 온도 (K).
"""
struct TransientPartStep
    time_s::Float64
    mass_flow_kg_s::Float64
    inlet_temperature_K::Float64
    outlet_temperature_K::Float64
    pressure_drop_Pa::Float64
    heat_to_fluid_W::Float64
    heat_to_solid_W::Float64
    stored_J::Float64
    wall_temperature_max_K::Float64
    probe_temperatures_K::Vector{Float64}
end

# 부품 안 액체의 부피 가운데 1D 부품이 갖는 비율. 열은 3D가 저장하므로 1D에는 작은 부피만 남긴다.
const CIRCUIT_VOLUME_SHARE = 0.01

"""
    advance_circuit_part!(circuit, heat, flow_map, start; end_time_s, step_s, probes=[], monitor=nothing) -> (history, result)

회로와 3D 부품을 `end_time_s`까지 `step_s`씩 함께 전진시킨다.

- `circuit` (`SteadyCircuit`): 시각 0의 정상 상태를 풀어 둔 회로 (`frozen_time_s = 0`).
- `heat` (`TransientHeat`): `start_steady!`를 부른 3D 온도. `flow_map` (`FlowMap`): 유량마다의 흐름.
- `start` (`CircuitState`): 시각 0의 회로의 답.
- `probes`: 고체의 점 (m).

`history`는 시각마다의 `TransientPartStep`, `result`는 회로의 `NuriSystem.SimulationResult`다.
"""
function advance_circuit_part!(circuit::SteadyCircuit, heat::TransientHeat, flow_map::FlowMap, start::CircuitState; end_time_s::Real, step_s::Real,
                               probes=NTuple{3, Float64}[], monitor=nothing)
    count = round(Int, end_time_s / step_s)
    if count < 1 || abs(count * step_s - end_time_s) > 1e-6 * end_time_s
        throw(ArgumentError("the end time $(end_time_s) s must be a multiple of the step $(step_s) s"))
    end
    dt = end_time_s / count
    density = heat.simulation.density
    specific_heat = heat.heat_capacity / density
    volume = CIRCUIT_VOLUME_SHARE * sum(heat.capacities_J_K) / heat.heat_capacity
    stepper = NuriSystem.SystemStepper(circuit.system, circuit.method; t_end=end_time_s, first_stop_s=dt, initial_state=circuit.final_state)
    times, samples = [0.0], [NuriSystem.system_outputs(stepper)]
    state = start
    outlet = outlet_temperature(heat, heat.temperature_K)
    history = [part_step(heat, state, outlet, probes)]
    before = state
    for number in 1:count
        stop = number * dt
        flow = 2 * state.mass_flow_kg_s - before.mass_flow_kg_s
        inlet = 2 * state.inlet_temperature_K - before.inlet_temperature_K
        check_forward_flow(flow, stop)
        pattern, slope = flow_at!(flow_map, flow)
        next_outlet, outlet_slope = advance_heat!(heat, dt, pattern, flow / density, inlet)
        mean_resistance = pattern.resistance_Pa_s_m3 / density
        NuriNetwork.ramp_external_part!(circuit.part; pressure_drop_Pa=mean_resistance * flow, resistance_Pa_s_kg=mean_resistance + slope / density * flow,
            mass_flow_kg_s=flow, start_s=stop - dt, end_s=stop, inlet_temperatures_K=(state.inlet_temperature_K, inlet),
            outlet_temperatures_K=(outlet, next_outlet), outlet_slope=outlet_slope, specific_heat_J_kgK=specific_heat, volume_m3=volume)
        NuriSystem.advance_system!(stepper, stop)
        outputs = NuriSystem.system_outputs(stepper)
        before, state = state, circuit_state(circuit, outputs[findfirst(==(circuit.block_name), circuit.system.names)])
        check_forward_flow(state.mass_flow_kg_s, stop)
        change = state.inlet_temperature_K - inlet
        accept_inlet!(heat, change)
        outlet = next_outlet + outlet_slope * change
        push!(times, stop)
        push!(samples, outputs)
        push!(history, part_step(heat, state, outlet, probes))
        if monitor !== nothing
            monitor(last(history))
        end
    end
    return history, NuriSystem.collect_outputs(circuit.system, times, samples, stepper.events)
end

function check_forward_flow(flow::Float64, time_s::Float64)
    if flow <= 0
        throw(ErrorException("the flow through the 3D part stops or turns back at t = $(round(time_s; sigdigits=4)) s; the 3D part needs a flow from inlet to outlet"))
    end
    return nothing
end

function part_step(heat::TransientHeat, state::CircuitState, outlet::Float64, probes)
    values = heat_state(heat)
    return TransientPartStep(heat.time_s, state.mass_flow_kg_s, state.inlet_temperature_K, outlet, state.inlet_pressure_Pa - state.outlet_pressure_Pa,
                             values.heat_to_fluid_W, values.heat_to_solid_W, values.stored_J, values.wall_temperature_max_K, probe_temperatures(heat, probes))
end

function probe_temperatures(heat::TransientHeat, probes)
    if isempty(probes)
        return Float64[]
    end
    space = heat.solid.exchange.operator.space
    values = NuriHeat3D.expand_solution(space, heat.temperature_K[(fluid_count(heat) + 1):end])
    return map(probes) do point
        field = NuriHeat3D.evaluate_field(space, values, point)
        if field === nothing
            throw(ArgumentError("the probe at $(point) is outside the solid"))
        end
        field[1]
    end
end

"""
    stored_heat_error(history, specific_heat_J_kgK; heat_to_fluid=false) -> Float64

처음부터 끝까지 부품에 저장된 열의 변화와, 드나든 열을 시간으로 더한 값의 차이를 드나든 열의 크기로 나눈 값. 시간 간격을 줄이면 0에 가까워진다.
고체가 없으면 (`heat_to_fluid`) 벽에서 유체로 들어오는 열을 쓴다.
"""
function stored_heat_error(history::AbstractVector{TransientPartStep}, specific_heat_J_kgK::Real; heat_to_fluid::Bool=false)
    entering(step) = (heat_to_fluid ? step.heat_to_fluid_W : step.heat_to_solid_W)
    leaving(step) = step.mass_flow_kg_s * specific_heat_J_kgK * (step.outlet_temperature_K - step.inlet_temperature_K)
    integral(value) = sum((value(a) + value(b)) / 2 * (b.time_s - a.time_s) for (a, b) in zip(history, history[2:end]))
    size = integral(step -> abs(entering(step)) + abs(leaving(step)))
    return size == 0 ? 0.0 : (last(history).stored_J - first(history).stored_J - integral(step -> entering(step) - leaving(step))) / size
end

# 유량이 유체의 점성 시간보다 빠르게 변한 정도: |dṁ/dt|/ṁ × D²/(23 ν)의 최댓값. 23은 둥근 관에서 가장 느린 모양의 감쇠율 4 × 5.78이다.
function flow_change_rate(history::AbstractVector{TransientPartStep}, diameter::Real, nu::Real)
    rates = [abs(b.mass_flow_kg_s - a.mass_flow_kg_s) / (b.time_s - a.time_s) / min(a.mass_flow_kg_s, b.mass_flow_kg_s) for (a, b) in zip(history, history[2:end])]
    return maximum(rates) * diameter^2 / (23 * nu)
end
