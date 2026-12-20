# 500j MATLAB R2026a의 유압 이음 회로 60개를 밀집·희소 해법으로 비교한다.
# 같은 신호의 최대 절댓값에 대한 최대 오차 1e-7, 정지는 절대 오차 1e-12로 검사한다.
module HydraulicFittingBenchmark

using NuriCore: load_case, run_case
using Test
using NuriNetwork
using NuriSystem

const CASES = (("Local", "local_resistance_h"), ("Elbow", "elbow_h"),
    ("Sudden", "sudden_area_change_h"), ("Gradual", "gradual_area_change_h"), ("Bend", "pipe_bend_h"))

function fitting_case(model, file, k, solver)
    case = load_case(joinpath(@__DIR__, "..", "..", "examples", "lib_fluid_systems", file * ".toml"))
    drive, net = case.params["block"]
    net["linear_solver"] = solver
    parts = Dict(part["name"] => part for part in net["component"])
    fit = parts["fitting"]
    drive["bias"] = (3e6, 1e6, 1e6 + 0.5, 1e6, 1.006e6, 1.02e6, 2.5e5, 1e6 - 2, 1e6,
        1e6 + 4200, 1e6 - 6500, 4.8e6)[k]
    drive["amplitude"] = (0, 0, 0, 35000, 18000, 0, 0, 0, 0, 2500, 4900, 75000)[k]
    if k == 2
        parts["sink"]["commanded_pressure"] = 3e6
    elseif k == 6
        parts["fluid"]["density"] = 810.0
        parts["fluid"]["viscosity_kin"] = 6e-5
    elseif k == 7
        parts["sink"]["commanded_pressure"] = 1.8e6
    elseif k == 12
        parts["sink"]["commanded_pressure"] = 4.79e6
    end
    if model == "Local" && k >= 5
        fit["area"] = 0.00017
        fit["kp_d"] = 1.4
        fit["kp_r"] = 2.75
    elseif model == "Elbow"
        if k in (5, 7)
            fit["elbow_diam"] = 0.015
            fit["elbow_angle"] = 45
        elseif k in (6, 8) || k >= 10
            fit["elbow_type"] = "miter"
            fit["elbow_diam"] = k >= 10 ? 0.022 : 0.01
            fit["elbow_angle"] = k >= 10 ? 37 : 90
        end
    elseif model in ("Gradual", "Sudden") && k >= 5
        narrow = model == "Gradual" && k >= 10
        fit["small_diam"] = narrow ? 0.016 : 0.012
        fit["large_diam"] = narrow ? 0.024 : 0.032
        fit["kp_c"] = narrow ? 0.83 : 1.15
        if model == "Gradual"
            fit["angle"] = narrow ? 15 : 76
        end
    elseif model == "Bend"
        if k in (5, 7)
            fit["bend_rad"] = 0.03
            fit["pipe_diam"] = 0.015
            fit["bend_angle"] = 45
            fit["Re_cr"] = 210
        elseif k in (6, 8) || k >= 10
            fit["bend_rad"] = k >= 10 ? 0.08 : 0.09
            fit["pipe_diam"] = k >= 10 ? 0.012 : 0.02
            fit["bend_angle"] = k >= 10 ? 135 : 105
            fit["roughness"] = k >= 10 ? 1e-5 : 5e-5
        end
    end
    if model != "Bend"
        if k in (5, 6, 8, 10, 11)
            fit["lam_spec"] = "reynolds"
            fit["Re_cr"] = 210
        elseif k in (7, 12)
            fit["B_lam"] = 0.985
        end
    end
    return case
end

function compare(model, file, k, solver)
    case = fitting_case(model, file, k, solver)
    result = run_case(case)
    y = result.outputs["net"]
    name = "simscape_lib_fluid_systems_hydraulic_fittings_$(model)_$(lpad(k, 2, '0')).csv"
    rows = readlines(joinpath(dirname(@__DIR__), "data", name))
    ref = reduce(hcat, (parse.(Float64, split(row, ',')) for row in rows[2:end]))
    @test size(ref) == (3, 101)
    @test size(y) == (2, 101)
    @test maximum(abs, result.t - ref[1, :]) < 1e-12
    density = k == 6 ? 810.0 : 870.0
    @test maximum(abs, y[2, :] - density * y[1, :]) < 1e-12
    for (i, signal) in enumerate(("q", "mdot"))
        target = ref[i+1, :]
        if k == 9
            @test maximum(abs, target) < 1e-12
            @test maximum(abs, y[i, :]) < 1e-12
        else
            ratio = maximum(abs, target - y[i, :]) / maximum(abs, target)
            println("HYDRAULIC_FITTING $model $solver $k $signal simscape=$ratio")
            @test ratio < 1e-7
        end
    end
    if k in (4, 5, 12)
        @test minimum(y[1, :]) < 0 < maximum(y[1, :])
    elseif k in (2, 7, 8, 11)
        @test maximum(y[1, :]) < 0
    elseif k != 9
        @test minimum(y[1, :]) > 0
    end
end

@testset "500j 유압 이음" begin
    for solver in ("dense", "sparse"), (model, file) in CASES, k in 1:12
        @testset "$solver $model $k" begin
            compare(model, file, k, solver)
        end
        flush(stdout)
    end
end

end
