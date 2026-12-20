# 501h R2026a의 액면, 양 끝 질량·에너지 유량. 유량과 수위는 최대 상대 오차, 정지 신호는 절대 오차.
module PartiallyFilledPipesBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function conditions(k, tl)
    pa = get(Dict(3=>4e5, 11=>3.2e5, 15=>4e5, 18=>3.2e5, 33=>4e5, 35=>2e5, 36=>2e5), k, 3e5)
    pb = get(Dict(2=>4e5, 4=>3.4e5, 5=>5e5, 9=>3.5e5, 10=>3.12e5, 13=>4e5, 14=>6e5, 16=>3.5e5,
        17=>3.12e5, 20=>4e5, 31=>3.8e5, 34=>4e5, 35=>2e5, 36=>2e5), k, 3e5)
    if 21 <= k <= 29
        pa = (1e5, 3e5, 7e5, 3e5, 5e5, 1e5, 3e5, 3e5, 2e5)[k-20]
        pb = (3e5, 1e5, 2e5, 3.5e5, 6e5, 2e5, 1.8e5, 4e5, 2e5)[k-20]
    end
    if k == 41
        pb = 4.2e5
    elseif k == 43
        pb = 3.12e5
    elseif k == 44
        pb = 3.5e5
    end
    temperatures = if k in (12, 13, 19, 20)
        (320.0, 338.0, 310.0)
    elseif 21 <= k <= 29
        (333.0, 301.0, 312.0)
    elseif k == 33
        (360.0, 275.0, 302.0)
    elseif k == 34
        (275.0, 360.0, 302.0)
    elseif k == 36
        (348.0, 355.0, 308.0)
    elseif k == 39
        (332.0, 300.0, 317.0)
    else
        (293.15, 293.15, 293.15)
    end
    drop = k <= 5 ? 5.0 : 3.0
    level = if k in (8:13) || k in (24:26) || k in (40, 41)
        1.5
    elseif k == 14
        2.9
    elseif k in (30, 31)
        1.1
    elseif k == 32
        tl ? 0.4 : 0.12
    elseif k in (43, 44)
        0.0
    else
        drop
    end
    gravity = k in (35, 36) ? 1e-5 : k in (13, 20) ? 3.72 : 9.81
    upstream = k == 14 ? -0.1 : k in (30, 31) ? -1e-5 : k == 5 || k in (7:13) || k in (24:26) || k in (32, 40, 41, 43, 44) ? 0.0 : 0.2
    return (; pa, pb, temperatures, gravity, level, drop, upstream)
end

function build_pipe(name, k, solver)
    tl = name == "TL"
    (; pa, pb, temperatures, gravity, level, drop, upstream) = conditions(k, tl)
    file = "partially_filled_pipe_$(lowercase(name)).toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", file))
    supply, net = case.params["block"]
    net["linear_solver"] = solver
    supply["value"] = upstream
    parts = Dict(part["name"] => part for part in net["component"])
    pipe = parts["pipe"]
    pipe["level_init"] = level
    pipe["elevation_drop"] = drop
    pipe["g"] = gravity
    if k <= 5
        for key in ("length", "area", "Dh", "length_add", "roughness", "shape_factor", "Re_lam", "Re_tur")
            delete!(pipe, key)
        end
    elseif k in (32, 43, 44)
        pipe["level_check"] = "none"
    end
    parts["reservoir_a"]["reservoir_pressure"] = pa
    parts["reservoir_b"]["reservoir_pressure"] = pb
    if tl
        for (i, port) in enumerate(("reservoir_a", "reservoir_b"))
            parts[port]["area"] = k <= 5 ? 0.01 : 0.00023
            parts[port]["reservoir_temperature"] = temperatures[i]
        end
        pipe["T0"] = temperatures[3]
    elseif k in (12, 19)
        parts["oil"]["rho_L_atm"] = 810.0
        parts["oil"]["nu_atm"] = 6e-5
    elseif 21 <= k <= 29
        parts["oil"]["beta_L_atm"] = 1.5e7
        if k >= 27
            parts["oil"]["air_fraction"] = 0.025
        end
    end
    if k in 37:41
        pipe["reference_pressure"] = (pa + pb) / 2
        inlet = parts["reservoir_a"]
        delete!(inlet, "pressure_spec")
        delete!(inlet, "reservoir_pressure")
        inlet["pressure_input"] = true
        amplitude = (5e4, 5e3, 4e4, 9e3, 2e4)[k-36]
        drive = Dict{String,Any}("name" => "drive", "type" => "sine_wave", "bias" => pa,
            "amplitude" => amplitude, "frequency_SI" => 1.0, "phase" => 0.0)
        push!(case.params["block"], drive)
        case.params["connection"][1]["to"] = "net:2"
        push!(case.params["connection"], Dict("from" => "drive:1", "to" => "net:1"))
    elseif k == 42
        delete!(supply, "value")
        merge!(supply, Dict{String,Any}("type" => "sine_wave", "amplitude" => 0.2, "bias" => 0.0,
            "frequency_SI" => 0.5, "phase" => π / 2))
    end
    return case
end

function compare(name, k, solver)
    result = run_case(build_pipe(name, k, solver))
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_partial_pipes_$(name)_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    signals = name == "TL" ? ("mdot_A", "phi_A", "mdot_B", "phi_B", "level") : ("mdot_A", "mdot_B", "level")
    @test size(y) == (length(signals), 101)
    @test size(ref) == (length(signals) + 1, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    for (i, signal) in enumerate(signals)
        target = ref[i + 1, :]
        scale = maximum(abs, target)
        error = maximum(abs, y[i, :] - target)
        # 무유량 때도 열전도는 남는다. 작은 열전도는 1e-8 W, 영 유량은 1e-11 kg/s 이내다.
        if startswith(signal, "phi") && scale < 0.1
            println("PARTIAL $name $solver $k $signal absolute=$error")
            @test error < 1e-8
        elseif scale < 1e-12
            println("PARTIAL $name $solver $k $signal absolute=$error")
            @test error < 1e-11
        else
            ratio = error / scale
            println("PARTIAL $name $solver $k $signal simscape=$ratio")
            @test ratio < 1e-6
        end
    end
    @test minimum(y[end, :]) >= 0
    @test maximum(y[end, :]) <= conditions(k, name == "TL").drop
end

@testset "501h 부분 충전 관" begin
    for name in ("IL", "TL"), solver in ("dense", "sparse"), k in 1:44
        @testset "$name $solver $k" begin
            compare(name, k, solver)
        end
        flush(stdout)
    end
end

end
