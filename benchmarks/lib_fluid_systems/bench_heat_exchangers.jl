# 508a R2026a의 열교환기. 양단 유량·에너지·온도와 전달열의 시간 이력, 열수지 대조.
module ExchangerReference
using Test
using NuriCore: load_case, run_case
using NuriNetwork, NuriSystem
using NuriNetwork: physical_network_from_params, solve_network!, NetworkPoint, exchanger_operating_point

const CONFIGURATIONS = ("G","TL","G-G","G-TL","TL-TL")

# 입구가 고정된 회로에서 초기 대수 평형을 먼저 풀어 벽을 초기화한다. 참조 CSV는 사용하지 않는다.
function initial_operation(net, inputs)
    block = physical_network_from_params(net)
    state = NuriSystem.initial_state(block)
    work = NuriSystem.simulation_internal_state(block)
    solve_network!(work, block, state, inputs, 0.0)
    point = NetworkPoint(work.z, state, inputs, 0.0)
    return collect(exchanger_operating_point(last(block.components), last(block.views), point))
end

function exchanger_case(domain, style, k, solver)
    specific = style == "sd"
    paired = occursin("-", domain)
    stem = specific ? "specific_dissipation_heat_exchanger_" : "heat_exchanger_"
    name = stem * lowercase(replace(domain, "-" => "_"))
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name * ".toml"))
    blocks = case.params["block"]
    net = blocks[end]
    net["linear_solver"] = solver
    parts = Dict(p["name"] => p for p in net["component"])
    exchanger = parts["exchanger"]
    channel = exchanger["side_1"]
    transfer = exchanger["transfer"]
    pressure = specific ? [208000.0, 200000, 150000, 157000] : [201000.0,200000,150000,150600]
    temperatures = [341.0,330,291,303]
    inputs = specific ? [2070.0,0.75] : [490.0,600.0]
    flow = specific ? 2 : 1
    if k in (2,4)
        reverse!(pressure, 1, 2)
    end
    if k in (3,4)
        reverse!(pressure, 3, 4)
        inputs[flow] = -inputs[flow]
    elseif k == 5
        temperatures .= (288,295,336,318)
    elseif k == 6
        temperatures .= 310.0
    elseif k == 7
        pressure[1] = pressure[2] + 80
        pressure[3] = pressure[4] + 125
        inputs[flow] /= 8
    elseif k == 8
        pressure[2] = pressure[1] + 200
        pressure[4] = pressure[3] + 150
        inputs[flow] *= 1.5
    elseif k == 9
        temperatures .= (365,360,278,284)
        if specific
            channel["reference_pressure_Pa"] = 1.6e5
            channel["reference_temperature_K"] = 320.0
        else
            channel["pressure_loss"] = "haaland"
            channel["heat_transfer"] = "gnielinski"
        end
    elseif k == 10
        channel["nominal_temperature_K"] = 312.0
        channel["nominal_pressure_Pa"] = 1.8e5
        if specific
            channel["flow_kg_s"] = [0.01,0.25,0.45,2,5]
            channel["drop_Pa"] = [100,8000,13000,44000,100000]
        else
            channel["pressure_loss"] = "tabulated_darcy"
            channel["heat_transfer"] = "tabulated_nusselt"
        end
    elseif k == 11
        pressure[1] = pressure[2]
    elseif k == 12
        pressure[3] = pressure[4]
        inputs[flow] = 0
    elseif k == 13
        if specific
            channel["threshold_kg_s"] = 0.03
            pressure[1] = 200130
        else
            channel["loss_coefficient"] = 0.7
            channel["heat_transfer"] = "tabulated_colburn"
        end
    elseif k == 14
        temperatures .= (298,326,332,343)
        reverse!(pressure, 1, 2)
        reverse!(pressure, 3, 4)
    elseif k == 16
        reverse!(pressure, 1, 2)
        reverse!(pressure, 3, 4)
    elseif specific && k >= 17
        channel["threshold_kg_s"] = (3e-4,9e-4,3e-4,9e-4,2e-4)[k-16]
        if paired
            exchanger["side_2"]["threshold_kg_s"] = (7e-4,2e-4,7e-4,2e-4,9e-4)[k-16]
        end
        if k <= 18 || k == 21
            pressure[1] = pressure[2]
        end
        if k >= 19
            pressure[3] = pressure[4]
            inputs[2] = 0
        end
    elseif k in (17,18)
        transfer["arrangement"] = "shell_tube"
        transfer["shell_passes"] = k - 16
    elseif 19 <= k <= 22
        transfer["arrangement"] = "cross"
        transfer["cross_flow"] = ("mixed_mixed","unmixed_unmixed","mixed_unmixed","unmixed_mixed")[k-18]
    elseif k == 23
        transfer["arrangement"] = "table"
        transfer["transfer_units"] = [0.2,0.75,1.5,3]
        transfer["capacity_ratios"] = [0.0,0.6,1]
        transfer["effectiveness"] = [[0.19,0.17,0.16],[0.53,0.5,0.45],[0.79,0.65,0.57],[0.94,0.86,0.73]]
    end
    if !paired
        blocks[1]["value"] = inputs[1]
        blocks[2]["value"] = inputs[2]
        parts["controlled_temperature"]["temperature"] = temperatures[3]
    end
    n = paired ? 4 : 2
    for i in 1:n
        part = parts["source_" * ("a1","b1","a2","b2")[i]]
        part["reservoir_pressure"] = pressure[i]
        part["reservoir_temperature"] = temperatures[i]
    end
    if k in (15,16)
        if occursin("TL",domain)
            case.params["simulation"]["method"] = "bdf"
        else
            case.params["simulation"]["maximum_step"] = 2e-5
        end
        for i in 1:div(n,2)
            side = exchanger["side_$i"]
            side["dynamic_compressibility"] = true
            side["initial_pressure_Pa"] = (pressure[2*i-1]+pressure[2*i])/2
        end
    elseif k == 24
        transfer["initial_operating_point"] = initial_operation(net, paired ? Float64[] : inputs)
        transfer["wall_thermal_mass"] = true
        transfer["wall_mass_kg"] = 0.07
        transfer["wall_specific_heat_J_kgK"] = 540.0
    end
    return case
end

function compare(domain, style, k, solver)
    paired = occursin("-",domain)
    case = exchanger_case(domain, style, k, solver)
    result = run_case(case)
    y = result.outputs["net"]
    suffix = replace(domain,"-"=>"")
    file = "simscape_lib_fluid_systems_heat_exchangers_$(style)_$(suffix)_$(lpad(k,2,'0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    signals = split(first(rows), ',')[2:end]
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    count = paired ? 14 : 7
    @test size(y) == (count,101)
    @test size(ref) == (count+1,101)
    @test maximum(abs, result.t - ref[1,:]) < 1e-12
    for (i, signal) in enumerate(signals)
        expected = ref[i+1,:]
        scale = maximum(abs, expected)
        error = maximum(abs, y[i,:] - expected)
        if scale < 1e-10
            println("PAIR $style $domain $solver $k $signal absolute=$error")
            @test error < 1e-10
        elseif (startswith(signal, "phi") || startswith(signal,"Q")) && scale < 0.1
            println("PAIR $style $domain $solver $k $signal W=$error")
            @test error < 1e-6
        else
            ratio = error / scale
            println("PAIR $style $domain $solver $k $signal simscape=$ratio")
            @test ratio < 1e-6
        end
    end
    if k != 15 && k != 16
        @test maximum(abs, y[1,:]+y[4,:]) < 1e-9
        if paired
            @test maximum(abs, y[7,:]+y[10,:]) < 1e-9
        end
    end
    if paired && k != 24
        @test maximum(abs, y[13,:]+y[14,:]) < 1e-7
    end
end

@testset "508a 기체·열액체 열교환기" begin
    for solver in ("dense","sparse"), style in ("ntu","sd"), domain in CONFIGURATIONS, k in 1:(style=="ntu" ? 24 : 21)
        @testset "$style $domain $solver $k" begin
            compare(domain, style, k, solver)
        end
        flush(stdout)
    end
end

end
