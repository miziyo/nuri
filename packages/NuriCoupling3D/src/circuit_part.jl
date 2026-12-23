# 1D 열액체 회로와 3D 부품 하나를 이은 정상 상태.
#
# 회로는 부품에 질량 유량 ṁ과 들어오는 액체의 온도 T를 준다. 부품은 압력 강하 Δp와 액체가 받은 열 Q를 돌려준다.
# 둘을 번갈아 푼다. 회로에는 값만 주지 않고 유량과 온도에 대한 기울기도 준다. 그러면 몇 번 만에 끝난다.
#   Δp = Δp₀ + R (ṁ − ṁ₀). 처음의 R은 Δp₀/ṁ₀ (층류 관에서 정확하다), 그다음은 앞의 두 풀이를 잇는 직선의 기울기다.
#   Q = Q₀ + G (T − T₀). 유량이 같으면 3D의 온도는 T에 대해 1차식이므로 G는 정확하다.

"""
    PartState

부품을 한 번 푼 결과: 압력 강하 (Pa), 액체가 받은 열 (W), 들어오는 온도에 대한 열의 기울기 (W/K).
"""
struct PartState
    pressure_drop_Pa::Float64
    heat_W::Float64
    heat_slope_W_K::Float64
end

"""
    CircuitState

회로를 한 번 푼 결과: 부품을 지나는 질량 유량 (kg/s), 부품으로 들어가는 액체와 나오는 액체의 온도 (K), 부품 양쪽의 절대 압력 (Pa).
"""
struct CircuitState
    mass_flow_kg_s::Float64
    inlet_temperature_K::Float64
    outlet_temperature_K::Float64
    inlet_pressure_Pa::Float64
    outlet_pressure_Pa::Float64
end

"""
    CouplingStep

번갈아 풀기 한 번의 기록: 부품에 준 유량과 온도, 부품의 답, 회로의 답, 유량과 온도의 어긋남 (유량은 상대값, 온도는 부품에서 변하는 온도에 대한 비).
"""
struct CouplingStep
    mass_flow_kg_s::Float64
    inlet_temperature_K::Float64
    part::PartState
    circuit::CircuitState
    flow_mismatch::Float64
    temperature_mismatch::Float64
end

const SMALLEST_FLOW_CHANGE = 0.01

"""
    couple_circuit(solve_part, solve_circuit!, mass_flow, inlet_temperature; tolerance=1e-3, max_iterations=12) -> Vector{CouplingStep}

회로와 부품의 유량, 온도, 압력 강하, 열이 모두 맞을 때까지 번갈아 푼다. 마지막 기록이 답이다.

- `solve_part(mass_flow, inlet_temperature) -> PartState`
- `solve_circuit!(; pressure_drop_Pa, resistance_Pa_s_kg, mass_flow_kg_s, heat_W, heat_slope_W_K, inlet_temperature_K) -> CircuitState`:
  부품 자리에 이 식을 넣은 회로의 정상 상태.
- `mass_flow` (kg/s), `inlet_temperature` (K): 처음 짐작.
- `tolerance`: 유량은 상대값, 온도는 부품에서 변하는 온도 (1 K보다 작으면 1 K)에 대한 비가 모두 이 값보다 작으면 멈춘다.
"""
function couple_circuit(solve_part, solve_circuit!, mass_flow::Real, inlet_temperature::Real; tolerance::Real=1e-3, max_iterations::Integer=12)
    mass_flow > 0 && inlet_temperature > 0 ||
        throw(ArgumentError("the first guesses of the mass flow and the temperature must be positive, got $(mass_flow) and $(inlet_temperature)"))
    history = CouplingStep[]
    flow, temperature = Float64(mass_flow), Float64(inlet_temperature)
    resistance = NaN
    for _ in 1:max_iterations
        part = solve_part(flow, temperature)
        if part.pressure_drop_Pa <= 0
            throw(ErrorException("the pressure rises by $(-part.pressure_drop_Pa) Pa through the 3D part; the circuit needs a part with a pressure drop"))
        end
        resistance = next_resistance(history, flow, part, resistance)
        circuit = solve_circuit!(; pressure_drop_Pa=part.pressure_drop_Pa, resistance_Pa_s_kg=resistance, mass_flow_kg_s=flow,
                                 heat_W=part.heat_W, heat_slope_W_K=part.heat_slope_W_K, inlet_temperature_K=temperature)
        if circuit.mass_flow_kg_s <= 0
            throw(ErrorException("the circuit pushes the fluid backwards through the 3D part ($(circuit.mass_flow_kg_s) kg/s); swap its two nodes"))
        end
        flow_mismatch = abs(circuit.mass_flow_kg_s - flow) / circuit.mass_flow_kg_s
        rise = max(1.0, abs(circuit.outlet_temperature_K - circuit.inlet_temperature_K))
        temperature_mismatch = abs(circuit.inlet_temperature_K - temperature) / rise
        push!(history, CouplingStep(flow, temperature, part, circuit, flow_mismatch, temperature_mismatch))
        if max(flow_mismatch, temperature_mismatch) < tolerance
            return history
        end
        flow, temperature = circuit.mass_flow_kg_s, circuit.inlet_temperature_K
    end
    last_step = last(history)
    throw(ErrorException("the circuit and the 3D part did not agree in $(max_iterations) iterations " *
                         "(flow mismatch $(last_step.flow_mismatch), temperature mismatch $(last_step.temperature_mismatch))"))
end

# 압력 강하의 기울기. 두 유량이 거의 같으면 3D 풀이의 작은 오차가 기울기를 망치므로 앞의 값을 그대로 쓴다.
function next_resistance(history, flow::Float64, part::PartState, resistance::Float64)
    mean_resistance = part.pressure_drop_Pa / flow
    if isempty(history)
        return mean_resistance
    end
    previous = last(history)
    change = flow - previous.mass_flow_kg_s
    if abs(change) < SMALLEST_FLOW_CHANGE * flow
        return resistance
    end
    # 층류의 압력 강하는 유량에 비례하는 것과 제곱에 비례하는 것 사이에 있으므로 기울기는 평균의 1~2배다.
    return clamp((part.pressure_drop_Pa - previous.part.pressure_drop_Pa) / change, 0.5 * mean_resistance, 3 * mean_resistance)
end

"""
    SteadyCircuit(system, name; method, first_time_s=100.0, tolerance=1e-5, frozen_time_s=nothing)

1D 회로 `system` (`NuriSystem.BlockSystem`)의 정상 상태를 푼다. `name`은 회로 안 `ExternalPartTL`의 이름이다
(`nothing`이면 하나뿐인 부품을 고른다). 시간을 전진하고, 마지막 절반 동안 부품의 유량, 압력 강하, 온도가
`tolerance`보다 적게 변하면 정상으로 본다. 아니면 시간을 4배로 늘려 다시 푼다.
`frozen_time_s`를 주면 입력 신호를 그 시각의 값으로 고정한다. 그때 회로의 마지막 상태는 `final_state`에 남는다.
"""
mutable struct SteadyCircuit{M}
    system::NuriSystem.BlockSystem
    part::NuriNetwork.ExternalPartTL
    block_name::String
    first_output::Int
    method::M
    end_time_s::Float64
    tolerance::Float64
    frozen_time_s::Union{Nothing, Float64}
    final_state::Vector{Float64}
    result::Union{Nothing, NuriSystem.SimulationResult}
end

function SteadyCircuit(system::NuriSystem.BlockSystem, name=nothing; method, first_time_s::Real=100.0, tolerance::Real=1e-5,
                       frozen_time_s=nothing)
    found = [(block_name, block, part_name, part) for (block_name, block) in zip(system.names, system.blocks) if block isa NuriNetwork.NetworkBlock
             for (part_name, part) in NuriNetwork.external_parts(block) if name === nothing || part_name == name]
    if length(found) != 1
        wanted = name === nothing ? "" : " named $(repr(name))"
        throw(ArgumentError("the circuit needs exactly one component of type external_part_tl$(wanted), found $(length(found))"))
    end
    block_name, block, part_name, part = only(found)
    place = findfirst(==(part_name), block.names)
    return SteadyCircuit(system, part, block_name, first(block.views[place].outputs), method, Float64(first_time_s), Float64(tolerance),
                         frozen_time_s, Float64[], nothing)
end

const LONGEST_CIRCUIT_TIME_S = 1e8

"""
    solve_steady_circuit!(circuit::SteadyCircuit; law...) -> CircuitState

부품의 식을 `law` (`NuriNetwork.set_external_part!`의 인수)로 바꾸고 회로의 정상 상태를 푼다. 전체 결과는 `circuit.result`에 남는다.
"""
function solve_steady_circuit!(circuit::SteadyCircuit; law...)
    NuriNetwork.set_external_part!(circuit.part; law...)
    while true
        result = run_circuit!(circuit)
        middle, final = (circuit_state(circuit, view(result.outputs[circuit.block_name], :, index)) for index in 2:3)
        if is_settled(middle, final, circuit.tolerance)
            circuit.result = result
            return final
        end
        if circuit.end_time_s >= LONGEST_CIRCUIT_TIME_S
            throw(ErrorException("the 1D circuit reached no steady state in $(circuit.end_time_s) s; check that the heat can leave the circuit"))
        end
        circuit.end_time_s *= 4
    end
end

# 회로를 `end_time_s`까지 풀고 처음, 가운데, 끝의 출력을 남긴다.
function run_circuit!(circuit::SteadyCircuit)
    if circuit.frozen_time_s === nothing
        return NuriSystem.simulate(circuit.system, circuit.method; t_end=circuit.end_time_s, n_steps=2)
    end
    times = [0.0, circuit.end_time_s / 2, circuit.end_time_s]
    stepper = NuriSystem.SystemStepper(circuit.system, circuit.method; t_end=times[3], first_stop_s=times[2], frozen_time_s=circuit.frozen_time_s)
    samples = [NuriSystem.system_outputs(stepper)]
    for stop in times[2:3]
        push!(samples, NuriSystem.system_outputs(NuriSystem.advance_system!(stepper, stop)))
    end
    circuit.final_state = copy(stepper.state)
    return NuriSystem.collect_outputs(circuit.system, times, samples)
end

# 회로 블록의 출력에서 부품의 값을 읽는다.
circuit_state(circuit::SteadyCircuit, outputs::AbstractVector) = CircuitState(outputs[circuit.first_output .+ (0:4)]...)

function is_settled(middle::CircuitState, final::CircuitState, tolerance::Float64)
    drop(state) = state.inlet_pressure_Pa - state.outlet_pressure_Pa
    close(first_value, second_value, size) = abs(first_value - second_value) <= tolerance * size
    rise = max(1.0, abs(final.outlet_temperature_K - final.inlet_temperature_K))
    return close(middle.mass_flow_kg_s, final.mass_flow_kg_s, abs(final.mass_flow_kg_s)) && close(drop(middle), drop(final), abs(drop(final))) &&
           close(middle.inlet_temperature_K, final.inlet_temperature_K, rise) && close(middle.outlet_temperature_K, final.outlet_temperature_K, rise)
end
