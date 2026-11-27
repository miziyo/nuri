# 019의 병렬 커패시터, 직렬 인덕터, RLC, 교류 전압원 회로와 닫힌 해다.
module DependentStateFixtures

using NuriNetwork
using NuriSystem

# 기록 시각의 내부 상태와 실제 시뮬레이션 작업 공간을 관찰한다.
struct TracedNetwork{B <: NetworkBlock} <: Block
    block::B
    captured::Base.RefValue{NuriNetwork.NetworkWorkspace}
end

NuriSystem.n_inputs(trace::TracedNetwork) = n_inputs(trace.block)
NuriSystem.n_outputs(trace::TracedNetwork) = n_states(trace.block) + n_outputs(trace.block)
NuriSystem.n_states(trace::TracedNetwork) = n_states(trace.block)
NuriSystem.initial_state(trace::TracedNetwork) = initial_state(trace.block)
NuriSystem.has_direct_feedthrough(trace::TracedNetwork) = has_direct_feedthrough(trace.block)
NuriSystem.n_events(trace::TracedNetwork) = n_events(trace.block)
NuriSystem.event_directions(trace::TracedNetwork) = event_directions(trace.block)
NuriSystem.event_terminal(trace::TracedNetwork) = event_terminal(trace.block)

function NuriSystem.simulation_internal_state(trace::TracedNetwork)
    work = NuriSystem.simulation_internal_state(trace.block)
    trace.captured[] = work
    return work
end

function NuriSystem.simulation_output!(y, trace::TracedNetwork, x, u, t, work, workspace)
    state_count = length(x)
    copyto!(y, 1, x, 1, state_count)
    if n_outputs(trace.block) > 0
        NuriSystem.simulation_output!(view(y, (state_count + 1):length(y)), trace.block, x, u, t, work, workspace)
    end
    return nothing
end

NuriSystem.simulation_derivatives!(dx, trace::TracedNetwork, x, u, t, work, workspace) =
    simulation_derivatives!(dx, trace.block, x, u, t, work, workspace)
NuriSystem.event_values!(g, trace::TracedNetwork, x, u, t, work) =
    event_values!(g, trace.block, x, u, t, work)
NuriSystem.apply_event!(x, trace::TracedNetwork, u, t, index, work) =
    apply_event!(x, trace.block, u, t, index, work)
NuriSystem.refresh_mode!(work, trace::TracedNetwork, x, u, t) =
    refresh_mode!(work, trace.block, x, u, t)
NuriSystem.start_mode!(work, trace::TracedNetwork, x, u, t, x_probe, u_probe, t_probe) =
    start_mode!(work, trace.block, x, u, t, x_probe, u_probe, t_probe)

function traced_network(network)
    trace = TracedNetwork(NetworkBlock(network), Ref{NuriNetwork.NetworkWorkspace}())
    system = BlockSystem()
    add_block!(system, "circuit", trace)
    return system, trace
end

function dependent_count(trace)
    reduction = trace.captured[].reduction
    return reduction === nothing ? 0 : size(reduction.left_null, 2)
end

function add_capacitor!(network, name, node, capacitance_F, resistance_Ohm, initial_voltage_V)
    capacitor = Capacitor(; capacitance_F, series_resistance_Ohm=resistance_Ohm, initial_voltage_V)
    add_component!(network, name, capacitor, node, "ground")
    return nothing
end

function add_inductor!(network, name, start_node, end_node, inductance_H)
    inductor = Inductor(; inductance_H, parallel_conductance_S=0)
    add_component!(network, name, inductor, start_node, end_node)
    return nothing
end

function dependent_case(::Val{:rc}; single=false, resistance_Ohm=0.0, initial_voltage_V=0.0)
    network = PhysicalNetwork()
    add_component!(network, "V", DCVoltageSource(), "source", "ground")
    add_component!(network, "R", Resistor(), "source", "out")
    if single
        add_capacitor!(network, "C", "out", 3e-6, resistance_Ohm, initial_voltage_V)
    else
        add_capacitor!(network, "C1", "out", 1e-6, resistance_Ohm, initial_voltage_V)
        add_capacitor!(network, "C2", "out", 2e-6, resistance_Ohm, 0.0)
    end
    # 기준해는 1 V 계단에 대한 v_C = 1 − exp(−t / (R C))다.
    exact(t) = fill(1 - exp(-t / 3e-6), single ? 1 : 2)
    return network, 6e-6, exact
end

function dependent_case(::Val{:rl}; single=false)
    network = PhysicalNetwork()
    add_component!(network, "V", DCVoltageSource(), "source", "ground")
    add_component!(network, "R", Resistor(), "source", "out")
    if single
        add_inductor!(network, "L", "out", "ground", 3e-3)
    else
        add_inductor!(network, "L1", "out", "middle", 1e-3)
        add_inductor!(network, "L2", "middle", "ground", 2e-3)
    end
    # 기준해는 1 V 계단에 대한 i_L = (1 − exp(−t R / L)) / R다.
    exact(t) = fill(1 - exp(-t / 3e-3), single ? 1 : 2)
    return network, 6e-3, exact
end

function dependent_case(::Val{:rlc}; single=false)
    network = PhysicalNetwork()
    add_component!(network, "V", DCVoltageSource(), "source", "ground")
    add_component!(network, "R", Resistor(10.0), "source", "first")
    if single
        add_inductor!(network, "L", "first", "out", 3e-3)
        add_capacitor!(network, "C", "out", 3e-6, 0.0, 0.0)
    else
        add_inductor!(network, "L1", "first", "middle", 1e-3)
        add_inductor!(network, "L2", "middle", "out", 2e-3)
        add_capacitor!(network, "C1", "out", 1e-6, 0.0, 0.0)
        add_capacitor!(network, "C2", "out", 2e-6, 0.0, 0.0)
    end
    # 기준해는 L q″ + R q′ + q/C = 1 V의 해에서 i_L = q′, v_C = q/C다.
    function exact(t)
        inductance_H = 3e-3
        capacitance_F = 3e-6
        decay_per_s = 10.0 / (2 * inductance_H)
        frequency_rad_s = sqrt(1 / (inductance_H * capacitance_F) - decay_per_s^2)
        angle_rad = frequency_rad_s * t
        decay = exp(-decay_per_s * t)
        voltage_V = 1 - decay * (cos(angle_rad) + decay_per_s / frequency_rad_s * sin(angle_rad))
        current_A = decay * sin(angle_rad) / (inductance_H * frequency_rad_s)
        return single ? [current_A, voltage_V] : [current_A, current_A, voltage_V, voltage_V]
    end
    return network, 2e-3, exact
end

function dependent_case(::Val{:ac})
    network = PhysicalNetwork()
    add_component!(network, "V", ACVoltageSource(; amplitude_V=2.0, frequency_Hz=50.0), "out", "ground")
    add_component!(network, "R", Resistor(1e3), "out", "ground")
    add_capacitor!(network, "C", "out", 1e-6, 0.0, 0.0)
    # 이상 전압원의 사인파가 커패시터 전압이다.
    exact(t) = [2 * sin(2pi * 50 * t)]
    return network, 0.013, exact
end

end
