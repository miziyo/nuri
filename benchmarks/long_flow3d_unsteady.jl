# 106. 비정상 흐름 검증 (DFG 원기둥, Re 100). 오래 걸리므로 benchmarks/run.jl에 들어가지 않는다.
# 쓰임: julia -t 4 --project=. benchmarks/long_flow3d_unsteady.jl <경우> [H/h ...]
#   경우: 2d2 (기본 격자 32 64 96), 3d3z (기본 32 48), 3d2z (기본 32 48)
#
# 2d2: DFG 2D-2 (examples/flow3d/dfg_2d_2.toml). z 방향 칸 2개 + 미끄럼 벽. t = 8–12 s 통계.
#      기준 구간 (Schäfer·Turek 1996 표 4): c_D,max 3.22–3.24, c_L,max 0.99–1.01, St 0.295–0.305.
#      FeatFlow 가장 가는 격자 (Q2/P1, 6단계): c_D,max 3.2200, c_L,max 0.9859, c_L,min −1.0206, St 0.3019.
#      판정: 가장 가는 격자에서 c_D,max, c_L,max, St가 기준 구간의 가운데 (3.23, 1.00, 0.300)와 3% 안.
# 3d3z: DFG 3D-3Z (examples/flow3d/dfg_3d_3z.toml). U_m(t) = 2.25 sin(π t / 8), 0 ≤ t ≤ 8 s.
#      기준 (Bayraktar·Mierka·Turek 2012, FeatFlow 3 145 728칸): c_D,max 3.2978, c_L,max 0.0028, c_L,min −0.0110.
#      판정: 가장 가는 격자 c_D,max 3% 안. c_L은 크기가 BDIM 힘 잡음 수준이라 출력만.
# 3d2z: DFG 3D-2Z (examples/flow3d/dfg_3d_2z.toml). 일정 유입 U_m = 2.25 m/s. t = 8–12 s 통계.
#      기준 구간 (Schäfer·Turek 1996): c_D,max 3.29–3.31, St 0.29–0.35. 원 논문이 믿을 만한 기준 해가 없다고 적어 출력만.
module Flow3DUnsteadyBenchmark

using NuriCore
using NuriGeometry
using NuriFlow3D
using Printf
using Test
using TOML

const ROOT = dirname(@__DIR__)
const HEIGHT = 0.41

which = isempty(ARGS) ? "2d2" : ARGS[1]
defaults = Dict("2d2" => [32, 64, 96], "3d3z" => [32, 48], "3d2z" => [32, 48])
resolutions = length(ARGS) >= 2 ? parse.(Int, ARGS[2:end]) : defaults[which]
case_files = Dict("2d2" => "dfg_2d_2.toml", "3d3z" => "dfg_3d_3z.toml", "3d2z" => "dfg_3d_2z.toml")

# 2D 경우: z 두께를 칸 2개로, 원기둥 중심·압력 점·기준 면적을 맞춘다.
function set_thin_z!(params, h)
    params["domain"]["upper"][3] = 2 * h
    params["geometry"]["shapes"][1]["center"][3] = h
    params["report"]["reference_area"] = 0.1 * 2 * h
    for pair in params["report"]["pressure_differences"]
        pair["first"][3] = h
        pair["second"][3] = h
    end
    return params
end

results = []
@testset "106. DFG $(which)" begin
    for cells in resolutions
        params = TOML.parsefile(joinpath(ROOT, "examples", "flow3d", case_files[which]))
        h = HEIGHT / cells
        params["grid"]["cell_size"] = h
        if which == "2d2"
            set_thin_z!(params, h)
        end
        history_path = joinpath(tempdir(), "nuri_dfg_$(which)_h$(cells).csv")
        params["output"] = Dict{String, Any}("history" => history_path)
        monitor(simulation, residual) = simulation.steps % 2000 == 0 && (@printf("  H/h=%d t=%.3f steps=%d\n", cells, simulation.time, simulation.steps); flush(stdout))
        elapsed = @elapsed result = run_flow3d(params; monitor=monitor)
        report = Dict(result.report)
        @printf("FLOW3D %s H/h=%d D/h=%.1f cells=%d steps=%d cDmax=%.4f cDmin=%.4f cLmax=%.5f cLmin=%.5f St=%.4f dp_end=%.4f history=%s wall=%.0fs\n",
            which, cells, 0.1 / h, prod(result.simulation.grid.dims), result.run_status.steps,
            report["force_coefficient_x_max"], report["force_coefficient_x_min"],
            report["force_coefficient_y_max"], report["force_coefficient_y_min"],
            get(report, "strouhal_y", NaN), report["delta_p_Pa"], history_path, elapsed)
        flush(stdout)
        push!(results, report)
    end
    finest = results[end]
    if which == "2d2"
        @test abs(finest["force_coefficient_x_max"] / 3.23 - 1) < 0.03
        @test abs(finest["force_coefficient_y_max"] / 1.00 - 1) < 0.03
        @test abs(finest["strouhal_y"] / 0.300 - 1) < 0.03
    elseif which == "3d3z"
        @test abs(finest["force_coefficient_x_max"] / 3.2978 - 1) < 0.03
    else
        @test finest["force_coefficient_x_max"] > 0
    end
end

end
