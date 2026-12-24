# 포트의 값을 밖에서 읽고 정한다. 다른 계산 (예: 1D 회로)과 유량, 압력, 온도를 주고받을 때 쓴다.

"""
    PortState

포트에서 읽은 값: 이름, 들어오는 유량 (m³/s, 나가면 음수), 면 평균 압력 (Pa), 유량으로 평균한 온도 (K, 온도를 풀지 않았으면 `nothing`).
"""
struct PortState
    name::String
    flow_rate_m3_s::Float64
    pressure_Pa::Float64
    temperature_K::Union{Nothing, Float64}
end

"""
    port_states(simulation) -> Vector{PortState}
    port_states(solution::HeatSolution) -> Vector{PortState}

모든 포트의 값. 순서는 `simulation.region.ports`와 같다.
"""
port_states(simulation::AbstractInternalFlow) = port_states(simulation, fill(nothing, length(simulation.region.ports)))
port_states(solution::HeatSolution) = port_states(solution.simulation, solution.port_temperatures_K)
port_states(simulation::AbstractInternalFlow, temperatures) =
    [PortState(port.name, port_flow_rate(simulation, number), port_pressure(simulation, number), temperature)
     for (number, (port, temperature)) in enumerate(zip(simulation.region.ports, temperatures))]

"""
    adjustable_port(name, catalog, faces; velocity=nothing, pressure=nothing, profile=:uniform) -> FlowPort

`set_port!`으로 값을 바꿀 수 있는 포트. 인수의 뜻은 `FlowPort`와 같다 (`pressure`는 p/ρ). 처음 값이 0이어도 된다.
"""
function adjustable_port(name::AbstractString, catalog::FaceCatalog, faces; velocity=nothing, pressure=nothing, profile::Symbol=:uniform)
    # 포트의 값은 기준 값 1에 계수를 곱한 것이다.
    unit(value) = value === nothing ? nothing : 1.0
    first_value = velocity === nothing ? pressure : velocity
    return FlowPort(name, catalog, faces; velocity=unit(velocity), pressure=unit(pressure), profile=profile,
                    time_factor=AdjustableFactor(something(first_value, 0.0)))
end

"""
    set_port!(simulation, number; flow_rate=nothing, pressure=nothing) -> simulation

`adjustable_port`로 만든 포트의 값을 바꾼다. 유입 포트에는 `flow_rate` (m³/s), 압력 포트에는 `pressure` (Pa)를 준다.
그 뒤에 `run_until_steady!`를 부르면 지금 흐름에서 시작해 새 정상 흐름을 찾는다. `end_time`은 `simulation.time`보다 뒤여야 한다.
"""
function set_port!(simulation::AbstractInternalFlow, number::Integer; flow_rate=nothing, pressure=nothing)
    port = simulation.region.ports[number]
    if !isa(port.time_factor, AdjustableFactor)
        throw(ArgumentError("port $(repr(port.name)) is fixed; make it with adjustable_port"))
    end
    value = is_inflow(port) ? flow_rate : pressure
    if value === nothing || (flow_rate !== nothing && pressure !== nothing)
        throw(ArgumentError("port $(repr(port.name)) needs $(is_inflow(port) ? "flow_rate (m^3/s)" : "pressure (Pa)") only"))
    end
    port.time_factor.value = is_inflow(port) ? value / port.area_m2 : value / simulation.density
    if is_inflow(port) && solves_turbulence(simulation)
        refresh_inlet!(simulation, number)
    end
    return simulation
end
