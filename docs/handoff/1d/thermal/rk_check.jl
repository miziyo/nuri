# 513a의 적분 오차만 분리한다. 방정식, 설계값, 속도비, 정격 초기 상태는 고정한다.
using NuriNetwork
using NuriNetwork: ThermalRefrigerationCycle2P, LocalView, NetworkPoint, initial_states,
    state_derivatives!, component_outputs!
using Test

function integrate_cycle(model, count, duration, speed)
    layout = LocalView([1, 2], 1:0, 1:14, 1:1, 1:6, 1:0)
    point(state) = NetworkPoint([293.15, 420.0], state, [speed], 0.0)
    function rates(state)
        result = zeros(14)
        state_derivatives!(result, model, layout, point(state), nothing)
        return result
    end
    dt = duration / count
    state = initial_states(model)
    for i in 1:count
        slope1 = rates(state)
        slope2 = rates(state + dt * slope1 / 2)
        slope3 = rates(state + dt * slope2 / 2)
        slope4 = rates(state + dt * slope3)
        state += dt * (slope1 + 2 * slope2 + 2 * slope3 + slope4) / 6
    end
    outputs = zeros(6)
    component_outputs!(outputs, model, layout, point(state), nothing)
    return outputs
end
model = ThermalRefrigerationCycle2P(; cooling_W=100, cooling_cop=3, condenser_Pa=2e5, evaporator_Pa=1e5)
solutions = [integrate_cycle(model, count, 0.5, 0.5) for count in (8, 16, 32, 64, 128)]
for i in 1:3
    gap1 = abs.(solutions[i] - solutions[i+1])
    gap2 = abs.(solutions[i+1] - solutions[i+2])
    println("RK4 n=", 2^(i+2), " changes=", gap1[1:2], " orders=", log2.(gap1[1:2] ./ gap2[1:2]))
end
