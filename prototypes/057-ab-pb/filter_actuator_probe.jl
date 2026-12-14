# 실행: 저장소 루트에서 julia --project=. prototypes/057-ab-pb/filter_actuator_probe.jl
# 057d 구조 시험: 2차 필터 상태를 가진 상대 각 구동기가 관성을 직접 구동할 수 있는가
using NuriNetwork, NuriSystem, NuriODE, Printf
import NuriNetwork: port_domains, component_states, component_internals, component_inputs, initial_states,
    initial_displacement_links, evaluate!, state_derivatives!, is_linear
using NuriNetwork: state, input, evaluate_across_source!, MechanicalRotationalAB

struct ProbeAngleActuator <: NuriNetwork.Component
    tau::Float64
    theta0::Float64
end
port_domains(::ProbeAngleActuator) = (MechanicalRotationalAB, MechanicalRotationalAB)
component_states(::ProbeAngleActuator) = 2
component_internals(::ProbeAngleActuator) = 1
component_inputs(::ProbeAngleActuator) = 1
is_linear(::ProbeAngleActuator) = true
initial_displacement_links(c::ProbeAngleActuator) = ((1, 2, c.theta0),)
initial_states(c::ProbeAngleActuator, port_displacements) = [port_displacements[2] - port_displacements[1], 0.0]
@inline function evaluate!(residual, jacobian, c::ProbeAngleActuator, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, -state(point, view, 2))
end
@inline function state_derivatives!(dx, c::ProbeAngleActuator, view, point, mode)
    filtered = state(point, view, 1)
    rate = state(point, view, 2)
    dx[view.states[1]] = rate
    dx[view.states[2]] = (input(point, view, 1) - filtered - 2 * c.tau * rate) / c.tau^2
    return nothing
end

network = PhysicalNetwork()
add_component!(network, "act", ProbeAngleActuator(1e-3, 0.0), "ground", "n1")
add_component!(network, "J", InertiaAB(; inertia_kg_m2=0.01), "n1", "n2")
add_component!(network, "sensor", RotationalMotionSensorAB(; reference=:absolute), "n1")
add_component!(network, "tq", TorqueSensorAB(), "ground", "n3")
system = BlockSystem()
add_block!(system, "src", SineWave(; amplitude=0.1, frequency_Hz=1.0))
add_block!(system, "net", NetworkBlock(network))
connect!(system, ("src", 1), ("net", 1))
for (name, method) in (("DOPRI5", DormandPrince), ("BDF", BDF), ("NDF", NDF))
    try
        result = simulate(system, method(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=1.0, n_steps=10)
        out = result.outputs["net"]
        @printf("%s ok: w(1)=%.10f theta(1)=%.10f\n", name, out[1, end], out[2, end])
    catch err
        println(name, " ERROR ", sprint(showerror, err)[1:min(300, end)])
    end
end
