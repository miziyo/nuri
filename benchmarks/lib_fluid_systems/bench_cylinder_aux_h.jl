# 502n 유압 실린더의 두 유량·두 질량 유량과 로드 반력을 신호별로 비교한다.
module CylinderAuxHydraulicBenchmark

using NuriCore: load_case, run_case
using Test
using NuriNetwork
using NuriSystem

function friction_case!(part, k)
    pa = (3e6, 3e6, 3e6, 3e6, 3e6, 3e6, 3e6, 3e6, 0, 0, -4e4, 4e5, 2e6, 2e6, 2e6, 2e6)
    pb = (2e6, 2e6, 2e6, 2e6, 2e6, 2e6, 2e6, 2e6, 0, 1e6, 7e5, -2e4, 1e6, 1e6, 1e6, 1e6)
    velocity = (0, 0.1, -0.2, 1e-5, -1e-4, 1.05e-4, 0, 0, 0.03, 0.03, 0.03, -0.03, 0, 0, 0.1, -0.2)
    amplitude = (0, 0, 0, 0, 0, 0, 0.2, 2e-4, 0, 0, 0, 0, 0.3, 0.003, 0.04, 0)
    if k >= 8
        part["frc_preload"] = 13
        part["fr_coef"] = 3e-6
        part["frc_brkwy_coef"] = 1.4
        part["visc_coef"] = 45
        part["trans_coef"] = 14
        part["vel_thr"] = 0.001
    end
    return pa[k], pb[k], velocity[k], amplitude[k]
end

function cushion_case!(part, k)
    pa = (1e6, 1.025e6, 1.1e6, 1.25e6, 1e6, 1e6, 1.1e6, 1.1e6, 1e6, 1e6, 1e6, 1e6,
        1.1e6, 1.2e6, 1e6, 1e6, 1e6, 1.08e6, 1.001e6, 1e6)
    pb = (1e6, 1e6, 1e6, 1e6, 1.1e6, 1.1e6, 1e6, 1e6, 1e6, 1e6, 1e6 + 1, 1.2e6,
        1e6, 1e6, 1.2e6, 1.2e6, 1.08e6, 1e6, 1e6, 1.001e6)
    velocity = (0, 0, 0, 0, 0, 0.02, 0.02, -0.02, 0.02, -0.02, 0, 0, 0, 0, 0.01, -0.01,
        0.03, 0.03, -0.02, 0.03)
    if k in (8, 10, 12)
        part["piston_init_pos"] = 0.02
    elseif k >= 17
        part["opening"] = [0.0, 0.01, 0.02]
        part["area"] = [1e-6, 1.5e-6, 4e-6]
        part["var_orif_leak"] = 2e-7
        part["check_leak_area"] = 3e-8
        part["orifice_Re"] = 140
        part["check_Re"] = 160
        part["var_orif_Re"] = 120
    elseif k >= 13
        part["piston_init_pos"] = -0.01
        part["piston_area"] = 0.0002
        part["orient"] = "negative"
        part["orifice_area"] = 2e-6
        part["orifice_C_d"] = 0.64
        part["orifice_Re"] = 160
        part["check_area"] = 0.00016
        part["check_cr_pr"] = 30000
        part["check_op_pr"] = 180000
        part["check_C_d"] = 0.67
        part["var_orif_C_d"] = 0.63
        part["var_orif_Re"] = 80
    end
    return pa[k], pb[k], velocity[k], 0
end

function compare(kind, k, solver)
    name = lowercase(kind)
    example = "cylinder_$(name)_h.toml"
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", example))
    speed, net = case.params["block"]
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    setup = kind == "Friction" ? friction_case! : cushion_case!
    pa, pb, velocity, amplitude = setup(parts[name], k)
    speed["bias"] = velocity
    speed["amplitude"] = amplitude
    parts["supply"]["commanded_pressure"] = pa
    parts["sink"]["commanded_pressure"] = pb
    result = run_case(case)
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_cylinder_aux_h_$(kind)_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(ref) == (6, 101)
    @test size(y) == (5, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    @test maximum(abs, y[2, :] - 870 * y[1, :]) < 1e-12
    @test maximum(abs, y[4, :] - 870 * y[3, :]) < 1e-12
    if kind == "Cushion"
        piston = 13 <= k <= 16 ? -0.0002 : 0.0001
        @test maximum(abs, y[1, :] + y[3, :] .- piston * velocity) < 1e-12
    else
        @test maximum(abs, y[1:4, :]) < 1e-12
    end
    for (i, signal) in enumerate(("q_A", "mdot_A", "q_B", "mdot_B", "force"))
        target = ref[i + 1, :]
        if maximum(abs, target) < 1e-12
            @test maximum(abs, y[i, :]) < 1e-12
        else
            ratio = maximum(abs, target - y[i, :]) / maximum(abs, target)
            println("AUX_H $kind $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
end

@testset "502n 실린더 마찰과 쿠션" begin
    for solver in ("dense", "sparse"), (kind, count) in (("Friction", 16), ("Cushion", 20))
        for k in 1:count
            @testset "$solver $kind $k" begin
                compare(kind, k, solver)
            end
            flush(stdout)
        end
    end
end

end
