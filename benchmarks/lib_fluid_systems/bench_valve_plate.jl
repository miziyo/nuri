# 503j 개방, 폐쇄, 위상 이동, 한 바퀴 통과와 양방향 압력차를 Simscape에 대조한다.
module ValvePlateBenchmark

using NuriCore: load_case, run_case
using Test
using NuriNetwork
using NuriSystem

function plate_case(domain, k)
    il = domain == "IL"
    file = il ? "valve_plate_orifice_il.toml" : "porting_plate_variable_orifice_h.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", file))
    angle, net = case.params["block"]
    parts = Dict(part["name"] => part for part in net["component"])
    plate = parts["plate"]
    p = (3e6, 1e6)
    if k == 2
        angle["initial_output"] = π - 0.115
    elseif k == 3
        angle["slope"] = 2π
    elseif k == 4
        angle["initial_output"] = -0.15
        angle["slope"] = 0.24
        plate["phase_angle"] = 0.07
    elseif k == 5
        angle["initial_output"] = 2π - 0.08
        angle["slope"] = 0.24
        plate["phase_angle"] = 0.025
    elseif k in (6, 7)
        angle["slope"] = 0.19
        if k == 7
            angle["initial_output"] = π - 0.18
        end
        plate["piston_pitch_radius"] = 0.06
        plate[il ? "orifice_diameter" : "orifice_diam"] = 0.0072
        plate[il ? "press_angle" : "pressure_angle"] = 0.09
        plate[il ? "area_leak" : "A_leak"] = 4e-9
        plate[il ? "Cd" : "C_d"] = 0.7
        if il
            plate["Re_c"] = 240.0
            plate["smoothing_factor"] = 0.0
        else
            plate["Re_cr"] = 25.0
            plate["tr_slot_angle"] = 0.018
            plate["tr_slot_area"] = 2.5e-6
        end
    elseif k in (8, 9)
        angle["initial_output"] = k == 8 ? 0.002 : π - 0.108
        angle["slope"] = 0.02
        if il
            plate["smoothing_factor"] = 0.08
        else
            plate["tr_slot_angle"] = 0.006
            plate["tr_slot_area"] = 1.5e-6
        end
    elseif k == 10
        p = (2e6 + 4, 2e6)
    elseif k == 11
        p = (1.3e6, 5e6)
        angle["initial_output"] = 0.13
        angle["slope"] = -0.13
    elseif k == 12
        p = (1e6, 1e6)
    elseif k == 13
        angle["initial_output"] = 1.6
        angle["slope"] = 0.0
    elseif k == 14
        angle["initial_output"] = 4.0
        angle["slope"] = 0.0
        p = (1.2e6, 1.5e6)
    end
    key = il ? "reservoir_pressure" : "commanded_pressure"
    parts["supply"][key], parts["sink"][key] = p
    return case
end

function compare(domain, k, solver)
    case = plate_case(domain, k)
    case.params["block"][end]["linear_solver"] = solver
    result = run_case(case)
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_valve_plate_$(domain)_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    n = domain == "IL" ? 1 : 2
    @test size(ref) == (n + 1, 101)
    @test size(y) == (n, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    if domain == "H"
        @test maximum(abs, y[2, :] - 870 * y[1, :]) < 1e-12
    end
    for (i, signal) in enumerate(split(rows[1], ',')[2:end])
        target = ref[i+1, :]
        if k == 12
            @test maximum(abs, target) < 1e-12
            @test maximum(abs, y[i, :]) < 1e-12
        else
            ratio = maximum(abs, target - y[i, :]) / maximum(abs, target)
            println("VALVE_PLATE $domain $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
            if k == 11 || k == 14
                @test maximum(y[i, :]) < 0
            else
                @test minimum(y[i, :]) > 0
            end
        end
    end
    if k == 5
        @test y[1, end] > 1e3 * y[1, 1]
    end
end

@testset "503j 밸브판과 포팅 플레이트" begin
    for solver in ("dense", "sparse"), domain in ("IL", "H"), k in 1:14
        @testset "$solver $domain $k" begin
            compare(domain, k, solver)
        end
        flush(stdout)
    end
end

end
