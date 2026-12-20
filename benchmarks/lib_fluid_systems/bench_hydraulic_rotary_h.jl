# 502q 두 유압 챔버의 압축성과 누설, 양쪽 끝단 토크를 Simscape 신호와 비교한다.
module HydraulicRotaryBenchmark

using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem
using Test

function actuator_case(kind, k, solver)
    name = lowercase(kind) * "_acting_rotary_actuator_h.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name))
    speed, net = case.params["block"]
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    actuator = parts["actuator"]
    single = kind == "Single"
    pa = (1e6, 1e6, 1e6, 2e6, 1e6, 1e6, 2e6, 2e6, 1e6, 1e6, 1e6, 1e6,
        1.2e6, 1.2e6, 1e6, 1e6, 2e6, 2e6, 3e6, 3e6)
    pb = (1e6, 5e5, 2e6, 7e5, 1e6, 1e6, 8e5, 8e5, 1e6, 1e6, 1e6, 1e6,
        3e6, 3e6, 1e6, 1e6, 1.5e6, 1.5e6, 1.9e6, 1.9e6)
    speed["bias"] = (0, 0.5, -0.5, 0, 0, 0, 0.8, -0.8, 1.6, -1.6, 0, 0,
        0.8, -0.8, 1.6, -1.6, 0.2, 0.2, 0, 0)[k]
    speed["amplitude"] = (0, 0, 0, 0, 2, -2, 0, 0, 0, 0, 4, -4, 0, 0, 0, 0, 0, 0, 0.7, 0.7)[k]
    parts["supply"]["commanded_pressure"] = pa[k]
    if !single
        parts["sink"]["commanded_pressure"] = pb[k]
    end
    actuator["init_ang"] = k in (1, 4) ? 0.0 : k <= 6 ? 1.0 : 0.9
    if k >= 7
        actuator["stroke"] = 1.8
        actuator["stiff"] = 5000
        actuator["damp"] = 12
        actuator["transition"] = 0.005
        actuator["displ"] = 5.5e-5
        actuator["leak_coeff"] = 3e-12
        if single
            actuator["dead_vol"] = 8e-5
        else
            actuator["dead_vol_A"] = 8e-5
            actuator["dead_vol_B"] = 6e-5
        end
    end
    if k >= 17
        actuator["k_sh"] = 1.25
        actuator["init_ang"] = k <= 18 ? 0.5 : 0.65
        parts["loss_a"]["resistance"] = 3e10
        if !single
            parts["loss_b"]["resistance"] = 3e10
        end
        if iseven(k)
            parts["fluid"]["alpha"] = 0.005
        end
    elseif k >= 13
        actuator["or"] = "negative"
    end
    return case
end

function compare(kind, k, solver)
    case = actuator_case(kind, k == 21 ? 1 : k, solver)
    if k == 21
        case.params["simulation"]["t_end"] = 0.01
    end
    result = run_case(case)
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_hydraulic_rotary_h_$(kind)_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    single = kind == "Single"
    labels = single ? ("q_A", "mdot_A", "torque") : ("q_A", "mdot_A", "q_B", "mdot_B", "torque")
    @test size(ref) == (length(labels) + 1, 101)
    @test size(y) == (length(labels), 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    @test maximum(abs, y[2, :] - 870 * y[1, :]) < 1e-12
    if !single
        @test maximum(abs, y[4, :] - 870 * y[3, :]) < 1e-12
    end
    for (i, signal) in enumerate(labels)
        target = ref[i + 1, :]
        if !single && k == 1 && signal == "torque"
            # 1회와 21회는 같은 회로다. 정착 후 영에 가까운 표본은 절대 오차로 따로 대조한다.
            # 최초 10 ms 안의 토크 정점은 21회에서 0.1 ms 간격으로 상대 오차까지 확인한다.
            error = maximum(abs, target - y[i, :])
            println("ROTARY_H $kind $solver $k $signal absolute=$error")
            @test maximum(abs, target) < 1e-8
            @test maximum(abs, y[i, :]) < 1e-8
            @test error < 1e-8
        elseif maximum(abs, target) < 1e-12
            @test maximum(abs, y[i, :]) < 1e-12
        else
            ratio = maximum(abs, target - y[i, :]) / maximum(abs, target)
            println("ROTARY_H $kind $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    if k == 21
        @test result.t[end] ≈ 0.01
        @test minimum(y[5, :]) < -18
        @test argmin(y[5, :]) == argmin(ref[6, :]) == 3
    elseif k in (11, 12)
        torque = y[single ? 3 : 5, :]
        @test maximum(abs, torque) > 1000
        @test minimum(y[1, :]) < 0 < maximum(y[1, :])
    end
end

@testset "502q 유압 회전 작동기" begin
    for solver in ("dense", "sparse"), (kind, count) in (("Single", 20), ("Double", 21)), k in 1:count
        @testset "$solver $kind $k" begin
            compare(kind, k, solver)
        end
        flush(stdout)
    end
end

end
