# 503g 2상 유체 고정·가변 용량 펌프. R2026a 회로의 101시점과 비교한다.
module TwoPhaseDisplacementBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

function sine_input!(block, amplitude, bias)
    delete!(block, "value")
    block["type"] = "sine_wave"
    block["amplitude"] = amplitude
    block["bias"] = bias
    block["frequency_SI"] = 1.0
    block["phase"] = 0.0
    return nothing
end

function machine_case(variable, k)
    type = variable ? "variable" : "fixed"
    file = "$(type)_pump_2p.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", file))
    blocks = Dict(block["name"] => block for block in case.params["block"])
    parts = Dict(component["name"] => component for component in blocks["net"]["component"])
    unit = 1e-6 / (2π)
    if k == 1
        return case
    end
    speed = blocks["speed"]
    displacement = 22.0
    machine = parts["machine"]
    p = (3e6, 7e6)
    t = (295.0, 338.0)
    if k == 2
        speed["value"] = -90.0
        displacement = -20.0
    elseif k == 3
        p = (6e6, 1.3e6)
        t = (315.0, 302.0)
        speed["value"] = -125.0
        displacement = 50.0
        machine["no_load_torque"] = 0.75
        machine["mu_nominal"] = 1.25e-3
        machine["vol_eff_nominal"] = 0.87
        machine["mech_eff_nominal"] = 0.81
    elseif k == 4
        p = (5e6, 5e6)
        speed["value"] = 0.0
        displacement = 0.0
    elseif k == 5
        speed["value"] = 0.001
        displacement = -12.0
        machine["no_load_torque"] = 0.3
    elseif k == 6
        speed["value"] = 0.0
        displacement = 0.0
    elseif k == 7
        t = (351.0, 311.0)
        machine["omega_nominal"] = 1300π / 30
        machine["p_nominal"] = 7e6
        machine["area"] = 4e-4
        parts["supply"]["area_A"] = 4e-4
        parts["return"]["area_A"] = 4e-4
        if variable
            sine_input!(blocks["displacement"], 30 * unit, 5 * unit)
        else
            sine_input!(speed, 115.0, 35.0)
        end
    elseif k == 8
        p = (3e6, 3.0004e6)
        t = (283.0, 343.0)
        speed["value"] = -0.003
        displacement = -25.0
    elseif k == 9
        p = (2.5e6, 5.2e6)
        t = (335.0, 316.0)
        speed["value"] = 245.0
        displacement = 26.0
        machine[variable ? "displacement_nominal" : "displacement"] = 36 * unit
    elseif k == 10
        p = (4e6, 1.8e6)
        t = (332.0, 321.0)
        displacement = -32.0
        speed["value"] = 140.0
    end
    if variable && k != 7
        blocks["displacement"]["value"] = displacement * unit
    end
    parts["supply"]["reservoir_pressure"], parts["return"]["reservoir_pressure"] = p
    parts["supply"]["reservoir_temperature"], parts["return"]["reservoir_temperature"] = t
    return case
end

function compare(variable, k, solver)
    name = variable ? "VariablePump" : "FixedPump"
    case = machine_case(variable, k)
    case.params["block"][end]["linear_solver"] = solver
    result = run_case(case)
    outputs = result.outputs["net"]
    file = "simscape_lib_fluid_systems_displacement_pumps_2p_$(name)_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    signals = split(rows[1], ',')[2:end]
    reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(reference) == (10, 101)
    @test size(outputs) == (9, 101)
    @test maximum(abs, result.t - reference[1, :]) < 1e-12
    @test maximum(abs, outputs[1, :] + outputs[3, :]) < 1e-12
    for (i, signal) in enumerate(signals)
        expected = reference[i+1, :]
        error = maximum(abs, outputs[i, :] - expected)
        scale = maximum(abs, expected)
        if scale < 1e-10
            @test error < 1e-10
        else
            ratio = error / scale
            println("DISPLACEMENT_2P $name $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    hydraulic = -(outputs[2, :] + outputs[4, :])
    expected_power = -(reference[3, :] + reference[5, :])
    @test maximum(abs, hydraulic - expected_power) < max(1e-8, 1e-7 * maximum(abs, expected_power))
    if k == 6
        @test maximum(outputs[1, :]) < 0
        @test maximum(hydraulic) < 0
    elseif k == 7
        @test minimum(outputs[1, :]) < 0 < maximum(outputs[1, :])
        @test minimum(hydraulic) < 0 < maximum(hydraulic)
        if variable
            @test minimum(outputs[5, :]) < 0 < maximum(outputs[5, :])
        end
    elseif k == 4
        @test maximum(abs, outputs[1, :]) < 1e-12
        @test maximum(abs, outputs[2, :]) > 0
    end
end

# 역류 구간을 같은 101시점에서 밀집·희소, 시간순·역순, 네 표본 간격으로 대조한다.
function check_reversal(variable, solver)
    case = machine_case(variable, 7)
    params = case.params["block"][end]
    params["linear_solver"] = solver
    block = NuriNetwork.physical_network_from_params(params)
    name = (variable ? "Variable" : "Fixed") * "Pump"
    file = "simscape_lib_fluid_systems_displacement_pumps_2p_$(name)_07.csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    scale = vec(maximum(abs, reference[2:end, :]; dims=2))
    for n in (100, 200, 500, 1000), direction in (:forward, :backward, :cold)
        if direction === :cold && n != 1000
            continue
        end
        work = NuriSystem.simulation_internal_state(block)
        y = zeros(9)
        error = zeros(9)
        samples = direction === :backward ? (n:-1:0) : (0:n)
        for i in samples
            t = i / n
            wave = sin(2π * t)
            u = variable ? [120.0, (5 + 30 * wave) * 1e-6 / (2π)] : [35 + 115 * wave]
            if direction === :cold
                work = NuriSystem.simulation_internal_state(block)
            end
            NuriSystem.simulation_output!(y, block, Float64[], u, t, work, nothing)
            if !all(isfinite, y)
                throw(DomainError(t, "nonfinite result during flow reversal"))
            end
            if iszero(rem(i * 100, n))
                sample = div(i * 100, n) + 1
                error .= max.(error, abs.(y - reference[2:end, sample]))
            end
        end
        ratio = maximum(error ./ scale)
        println("PUMP_2P_REVERSAL $name $solver n=$n direction=$direction simscape=$ratio")
        @test ratio < 1e-7
    end
end

@testset "503g 2상 유체 고정·가변 용량 펌프" begin
    for solver in ("dense", "sparse"), variable in (false, true), k in 1:10
        @testset "$solver variable=$variable $k" begin
            compare(variable, k, solver)
        end
        flush(stdout)
    end
    for solver in ("dense", "sparse"), variable in (false, true)
        check_reversal(variable, solver)
        flush(stdout)
    end
end

end
