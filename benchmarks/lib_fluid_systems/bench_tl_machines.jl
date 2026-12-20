# 503c 열액체 펌프·모터. 각 저장조에서 기계로 들어가는 방향이 양이다.
module ThermalMachineBenchmark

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

function machine_case(pump, variable, k)
    type = variable ? "variable" : "fixed"
    name = pump ? "pump" : "motor"
    file = "$(type)_$(name)_tl.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", file))
    blocks = Dict(block["name"] => block for block in case.params["block"])
    parts = Dict(component["name"] => component for component in blocks["net"]["component"])
    unit = 1e-6 / (2π)
    if k == 1
        return case
    end
    speed = blocks["speed"]
    d = 22.0
    machine = parts["machine"]
    p = (3e6, 7e6)
    t = (295.0, 338.0)
    if k == 2
        speed["value"] = -90.0
        d = -20.0
    elseif k == 3
        p = (6e6, 1.3e6)
        t = (315.0, 302.0)
        speed["value"] = -125.0
        d = 50.0
        machine["no_load_torque"] = 0.75
        machine["mu_nominal"] = 1.25e-3
        machine["vol_eff_nominal"] = 0.87
        machine["mech_eff_nominal"] = 0.81
    elseif k == 4
        p = (5e6, 5e6)
        speed["value"] = 0.0
        d = 0.0
    elseif k == 5
        speed["value"] = 0.001
        d = -12.0
        machine["no_load_torque"] = 0.3
    elseif k == 6
        speed["value"] = 0.0
        d = 0.0
    elseif k == 7
        t = pump ? (351.0, 311.0) : (311.0, 351.0)
        machine["omega_nominal"] = 1300π / 30
        machine["p_nominal"] = 7e6
        for component in ("supply", "return", "machine")
            parts[component]["area"] = 4e-4
        end
        if variable
            sine_input!(blocks["displacement"], 30 * unit, 5 * unit)
        else
            sine_input!(speed, 115.0, 35.0)
        end
    elseif k == 8
        p = (3e6, 3.0004e6)
        t = (283.0, 343.0)
        speed["value"] = -0.003
        d = -25.0
    end
    if variable && k != 7
        blocks["displacement"]["value"] = d * unit
    end
    parts["supply"]["reservoir_pressure"], parts["return"]["reservoir_pressure"] = pump ? p : reverse(p)
    parts["supply"]["reservoir_temperature"], parts["return"]["reservoir_temperature"] = t
    return case
end

# 같은 입력 이력을 조밀·희소 회로에서 시간 순서와 역순으로 푼다. 순수 대수 회로라
# 매 시점의 해는 직전에 사용한 시작값이나 표본 간격에 의존하지 않아야 한다.
function check_reversal(pump, variable, solver)
    case = machine_case(pump, variable, 7)
    params = case.params["block"][end]
    params["linear_solver"] = solver
    block = NuriNetwork.physical_network_from_params(params)
    name = (variable ? "Variable" : "Fixed") * (pump ? "Pump" : "Motor")
    file = "simscape_lib_fluid_systems_tl_machines_$(name)_07.csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    scale = vec(maximum(abs, reference[2:end, :]; dims=2))
    for n in (100, 200, 500, 1000), backward in (false, true)
        work = NuriSystem.simulation_internal_state(block)
        y = zeros(7)
        error = zeros(7)
        samples = backward ? (n:-1:0) : (0:n)
        for i in samples
            t = i / n
            wave = sin(2π * t)
            u = variable ? [120.0, (5 + 30 * wave) * 1e-6 / (2π)] : [35 + 115 * wave]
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
        println("TL_REVERSAL $name $solver n=$n backward=$backward simscape=$ratio")
        @test ratio < 1e-7
    end
end

@testset "503c 열액체 고정·가변 용량 펌프와 모터" begin
    for k in 1:8, variable in (false, true), pump in (true, false)
        name = (variable ? "Variable" : "Fixed") * (pump ? "Pump" : "Motor")
        @testset "$name $k" begin
            result = run_case(machine_case(pump, variable, k))
            outputs = result.outputs["net"]
            file = "simscape_lib_fluid_systems_tl_machines_$(name)_$(lpad(k, 2, '0')).csv"
            rows = readlines(joinpath(dirname(@__DIR__), "data", file))
            signals = split(rows[1], ',')[2:end]
            reference = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
            @test size(reference) == (8, 101)
            @test size(outputs) == (7, 101)
            @test maximum(abs, result.t - reference[1, :]) < 1e-12
            @test maximum(abs, outputs[1, :] + outputs[3, :]) < 1e-12
            for (i, signal) in enumerate(signals)
                expected = reference[i+1, :]
                error = maximum(abs, outputs[i, :] - expected)
                scale = maximum(abs, expected)
                if scale < 1e-12
                    @test maximum(abs, outputs[i, :]) < 1e-12
                    continue
                end
                ratio = error / scale
                println("TL_MACHINE $name $k $signal simscape=$ratio")
                @test ratio < 1e-7
            end
            if k == 7
                @test minimum(outputs[1, :]) < 0 < maximum(outputs[1, :])
                if variable
                    @test minimum(outputs[5, :]) < 0 < maximum(outputs[5, :])
                else
                    # Δp를 고정해 축 속도만 바꾼다. 압력 토크의 부호는 그대로이고 마찰 토크만 반전한다.
                    ideal = (pump ? 1 : -1) * 4e6 * 30e-6 / (2π)
                    @test minimum(outputs[5, :]) < ideal < maximum(outputs[5, :])
                    @test all(>(0), ideal .* outputs[5, :])
                end
            elseif k == 6
                @test abs(outputs[1, 1]) > 1e-4
                @test abs(outputs[2, 1] + outputs[4, 1]) > 1
            end
        end
        flush(stdout)
    end
    for variable in (false, true), pump in (true, false), solver in ("dense", "sparse")
        check_reversal(pump, variable, solver)
        flush(stdout)
    end
end

end
