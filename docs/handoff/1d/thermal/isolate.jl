# 513a 압축기 과도 오차의 원인을 분리한다. 저장소 루트에서 독립 프로세스로 실행한다.
# 고정 압력 모델을 먼저 적분한다. 측정값은 적분 완료 후의 가상 대조에만 쓴다.
using Test
using NuriNetwork
const Network = NuriNetwork
const DATA = abspath("benchmarks", "data")
const PREFIX = "simscape_lib_fluid_systems_refrigeration_"

function read_cycle_data(name)
    rows = readlines(joinpath(DATA, PREFIX * name * ".csv"))[2:end]
    return reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows))
end

function operating_case(tag)
    inputs = read_cycle_data("cycle_" * tag)[1:7, 1]
    return Network.ThermalRefrigerationCycle2P(cooling_W=inputs[1], cooling_cop=inputs[2],
        mechanical_efficiency=inputs[3], condenser_Pa=inputs[4], evaporator_Pa=inputs[5],
        subcooling_K=inputs[6], superheat_K=inputs[7])
end

# 14개 상태를 직접 적분해 각 출력 시각의 증발기 출구 비엔탈피 [J/kg]를 보존한다.
function predicted_history(model, speed, steps)
    layout = Network.LocalView([1, 2], 1:0, 1:14, 1:1, 1:6, 1:0)
    make_point(state) = Network.NetworkPoint([293.15, 420.0], state, [speed], 0.0)
    function rates(state)
        result = zeros(14)
        Network.state_derivatives!(result, model, layout, make_point(state), nothing)
        return result
    end
    state = Network.initial_states(model)
    dt = 1e-5 / steps
    outputs = zeros(6, 101)
    suction = zeros(101)
    for i in 1:101
        Network.component_outputs!(view(outputs, :, i), model, layout, make_point(state), nothing)
        suction[i] = state[11]
        if i == 101
            break
        end
        for n in 1:steps
            first = rates(state)
            second = rates(state + dt * first / 2)
            third = rates(state + dt * second / 2)
            fourth = rates(state + dt * third)
            state += dt * (first + 2 * second + 2 * third + fourth) / 6
        end
    end
    return outputs, suction
end

function isolate_inputs(io, tag, speed)
    model = operating_case(tag)
    baseline, suction = predicted_history(model, speed, 1)
    fine, refined = predicted_history(model, speed, 2)
    @test isapprox(baseline, fine; rtol=1e-10)
    @test isapprox(suction, refined; rtol=1e-10)
    label = lpad(round(Int, 100 * speed), 3, '0')
    filename = speed == 1.0 ? "trace_$(tag)_3" : "cycle_speed_$(tag)_$(label)"
    measured = read_cycle_data(filename)
    @test size(measured) == (11, 101)
    @test maximum(abs, measured[1, :] - (0:100) .* 1e-5) < 1e-12
    low = model.evaporator.pressure_Pa
    high = model.condenser.pressure_Pa
    for mode in (:fixed, :pressures, :enthalpy, :both)
        prediction = zeros(2, 101)
        for i in 1:101
            inlet = mode in (:pressures, :both) ? measured[9, i] : low
            outlet = mode in (:pressures, :both) ? measured[10, i] : high
            energy = mode in (:enthalpy, :both) ? measured[7, i] : refined[i]
            point = Network.cycle_compressor_point(model.rating, inlet, outlet, energy, speed)
            prediction[1, i] = point.shaft_W
            prediction[2, i] = point.mass_flow_kg_s
        end
        if mode == :fixed
            @test prediction ≈ fine[3:4, :]
        end
        for (i, name) in enumerate(("power_W", "flow_kg_s"))
            expected = measured[i == 1 ? 4 : 6, :]
            difference = abs.(prediction[i, :] - expected)
            maximum_value = maximum(abs, expected)
            if maximum_value == 0
                @test maximum(difference) < 1e-10
                continue
            end
            error = maximum(difference) / maximum_value
            if mode == :both
                @test error < 1e-7
            end
            println(io, join((tag, speed, name, mode, error, measured[1, argmax(difference)],
                maximum(abs, measured[9, :] .- low), maximum(abs, measured[10, :] .- high),
                maximum(abs, measured[7, :] - refined)), ','))
        end
    end
end

@testset "513a 압력과 흡입 비엔탈피의 영향 분리" begin
    output = isempty(ARGS) ? joinpath(@__DIR__, "isolate.csv") : only(ARGS)
    open(output, "w") do io
        println(io, "case,speed,signal,inputs,peak_relative,worst_s,low_gap_Pa,high_gap_Pa,suction_gap_J_kg")
        for i in 1:5
            isolate_inputs(io, lpad(i, 2, '0'), 1.0)
        end
        for tag in ("01", "05"), speed in (0.5, 1.25, 0.0)
            isolate_inputs(io, tag, speed)
        end
    end
end
