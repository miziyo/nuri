# 501f 관성·압축성·고도 및 벽 탄성을 포함한 배관의 양 끝 체적·질량 유량.
module HydraulicPipelinesBenchmark

using Test
using NuriCore: load_case, run_case
using NuriNetwork
using NuriSystem

const CASES = (("Pipe", "hydraulic_pipeline"), ("Low", "hydraulic_pipe_lp"),
    ("Variable", "variable_elevation_hydraulic_pipe_lp"), ("Segments", "segmented_pipeline"),
    ("LowSegments", "segmented_pipe_lp"))

function build_pipe(kind, name, k, solver)
    file = joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", name * ".toml")
    case = load_case(file)
    blocks = case.params["block"]
    drive = first(blocks)
    net = last(blocks)
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    pipe = parts["pipe"]
    variable = kind == "Variable"
    low = startswith(kind, "Low") || variable
    segmented = endswith(kind, "Segments")
    drive["bias"] = (1.2e5, 8e4, 1e5, 1e5, 1e5, 1.5e5, 2e5, 1e5, 1e5, 1.1e5, 1.1e5, 1e5, 1e5, 1e5, 1e5, 1e5)[k]
    drive["amplitude"] = (0, 0, 0, 20000, 7e4, 0, 8e4, 10000, 2e4, 0, 3e4, 1e5, 5e4, 2e4, 5e4, 2e4)[k]
    parts["outlet"]["commanded_pressure"] = k == 3 ? 1.25e5 : k == 6 ? 1.5e5 : 1e5
    start = k == 6 ? 1.1e5 : k == 16 ? 8.5e4 : 1e5
    if k == 6
        parts["fluid"]["alpha"] = 0.025
    elseif k == 10
        parts["fluid"]["alpha"] = 0.0
    elseif k == 11
        parts["fluid"]["density"] = 980.0
        parts["fluid"]["viscosity_kin"] = 9e-6
    end
    if k >= 12
        pipe["length"] = 12.0
        pipe["length_ad"] = 2.4
        pipe["d_in"] = 0.015
        pipe["roughness"] = 2e-5
        pipe["Re_lam"] = 1600
        pipe["Re_turb"] = 3600
    end
    if segmented
        n = 1 + (k >= 8) + (k >= 12)
        pipe["segm_num"] = n
        pipe[low ? "q0" : "initial_flow_rate"] = k == 16 ? 2e-5 : 0.0
        if low
            pipe["p0_vec"] = fill(start, n)
        else
            pipe["initial_pressure"] = start
        end
    else
        pipe[low ? "p0" : "initial_pressure"] = start
        if k in (13, 14)
            pipe["cs_type"] = "noncircular"
            pipe["area"] = 0.00023
            pipe["D_h"] = 0.014
            pipe["s_factor"] = 78.0
        end
    end
    if k >= 15 || (k == 14 && segmented)
        pipe["wall_type"] = "compliant"
        pipe["pr_r_coef"] = 2e-10
        pipe["time_const"] = 0.008
    end
    za = k in (5, 8) ? 0.4 : k in (7, 9) ? 1.5 : k == 16 ? 0.15 : 0.0
    zb = k in (5, 8) ? 1.2 : k in (7, 9) ? -0.25 : k == 16 ? -0.09 : 0.0
    if variable
        blocks[2]["bias"] = za
        blocks[3]["bias"] = zb
        if k < 12
            blocks[2]["amplitude"] = 0.0
            blocks[3]["amplitude"] = 0.0
        end
    elseif low
        pipe["elevation_A"] = za
        pipe["elevation_B"] = zb
    end
    return case, parts["fluid"]["density"]
end

function compare(kind, name, k, solver)
    case, density = build_pipe(kind, name, k, solver)
    result = run_case(case)
    y = result.outputs["net"]
    file = "simscape_lib_fluid_systems_pipelines_h_$(kind)_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", file))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(y) == (4, 101)
    @test size(ref) == (5, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    for (i, signal) in enumerate(("q_A", "mdot_A", "q_B", "mdot_B"))
        target = ref[i + 1, :]
        ratio = maximum(abs, y[i, :] - target) / maximum(abs, target)
        println("PIPE_H $kind $solver $k $signal simscape=$ratio")
        @test ratio < 1e-7
    end
    @test maximum(abs, y[2, :] - density .* y[1, :]) < 1e-12
    @test maximum(abs, y[4, :] - density .* y[3, :]) < 1e-12
    if endswith(kind, "Segments")
        @test y[1, 1] ≈ (k == 16 ? 2e-5 : 0.0) atol=1e-15
        @test y[1, 1] == -y[3, 1]
    end
end

@testset "501f 유압 관과 분할 관" begin
    for (kind, name) in CASES, solver in ("dense", "sparse"), k in 1:16
        @testset "$kind $solver $k" begin
            compare(kind, name, k, solver)
        end
        flush(stdout)
    end
end

end
