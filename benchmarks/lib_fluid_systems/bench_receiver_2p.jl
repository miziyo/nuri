# 511a R2026a. 신호별 101시점 최대 오차를 최대 기준 크기의 10⁻⁷과 비교한다.
module ReceiverAccumulatorBenchmark

using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem
using Test

function receiver_case(id)
    example = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", "receiver_accumulator_2p.toml")
    case = load_case(example)
    components = case.params["block"][1]["component"]
    storage = components[1]
    wall = components[4]
    if id == 2
        wall["temperature"] = 340.0
        storage["V_frac_liq_init"] = 0.21
    elseif id == 3
        storage["p_init"] = 5e5
        storage["V_frac_liq_init"] = 0.72
        storage["volume"] = 2.0
        storage["tank_area"] = 0.7
        storage["hc_liq"] = 48.0
        storage["hc_vap"] = 28.0
        wall["temperature"] = 430.0
    elseif id == 4 || id == 5
        storage["delta_T_sub_init"] = 0.0
        storage["delta_T_sup_init"] = 0.0
        if id == 5
            wall["temperature"] = 355.0
        end
    elseif id == 10
        storage["tau_vap_cond"] = 0.025
        storage["delta_T_sub_init"] = 0.0
        storage["delta_T_sup_init"] = 0.0
        wall["temperature"] = 355.0
    elseif id >= 6
        port = id in (6,8,11) ? "bl" : "bv"
        temperature = iseven(id) ? 320.0 : 415.0
        flow = id > 10 ? 0.001 : (0.03, 0.001, -0.03, -0.001)[id - 5]
        push!(components, Dict("name"=>"inlet", "type"=>"reservoir_2p", "nodes"=>["in"],
            "reservoir_temperature"=>temperature))
        if id > 10
            components[end]["energy_spec"] = "quality"
            components[end]["reservoir_quality"] = 0.35
        end
        push!(components, Dict("name"=>"pump", "type"=>"flow_rate_source_2p", "nodes"=>["in",port],
            "power_spec"=>"none"))
        push!(case.params["block"], Dict("name"=>"flow", "type"=>"constant", "value"=>flow))
        case.params["connection"] = [Dict("from"=>"flow:1", "to"=>"net:1")]
    end
    return case
end

@testset "511a 수액기" begin
    for solver in ("dense", "sparse"), id in 1:12
        file = "simscape_lib_fluid_systems_receiver_2p_" * lpad(id, 2, '0') * ".csv"
        rows = readlines(joinpath(dirname(@__DIR__), "data", file))
        reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
        case = receiver_case(id)
        case.params["block"][1]["linear_solver"] = solver
        result = run_case(case)
        outputs = result.outputs["net"]
        @test size(outputs) == (7,101)
        @test maximum(abs, result.t - reference[1,:]) <= 1e-12
        errors = [maximum(abs, outputs[i,:] - reference[i+1,:]) / maximum(abs, reference[i+1,:]) for i in 1:7]
        println("511a ", solver, " ", id, " ", maximum(errors))
        for error in errors
            @test error <= 1e-7
        end
        flush(stdout)
    end
end

end
