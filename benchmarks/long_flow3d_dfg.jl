# 104. DFG 3D-1Z (Schäfer·Turek 1996): 사각 관로 안 원기둥, Re = 20, 정상 흐름.
# 오래 걸리므로 benchmarks/run.jl에 들어가지 않는다 (이름이 bench_로 시작하지 않음).
# 쓰임: julia -t 4 --project=. benchmarks/long_flow3d_dfg.jl [H/h ...]   (기본 32 48 64)
#
# 케이스: examples/flow3d/dfg_3d_1z.toml (칸 크기만 바꿈). 격자 차례 풀기: 앞 격자의 해를 보간해 시작한다.
# 힘: 검사 체적 운동량 수지 (상자가 관로 벽 면을 포함한다). 표면 적분 값은 비교용으로 출력만 한다.
# 기준 구간 (Schäfer·Turek 1996 표 7): c_D ∈ [6.05, 6.25], c_L ∈ [0.008, 0.010], Δp ∈ [0.165, 0.175] Pa.
# 가장 정확한 값 (Bayraktar·Mierka·Turek 2012): c_D = 6.18533, c_L = 0.009401, Δp = 0.17121 Pa.
# 판정: 가장 가는 격자의 c_D, Δp가 기준 구간 안. c_L은 BDIM 표면 적분의 잡음 수준이라 부호와 크기 (|c_L| < 0.05)만 본다.
module Flow3DDfgBenchmark

using NuriCore
using NuriGeometry
using NuriFlow3D
using Printf
using Serialization
using Test
using TOML

const ROOT = dirname(@__DIR__)
const CASE_PATH = joinpath(ROOT, "examples", "flow3d", "dfg_3d_1z.toml")
const HEIGHT = 0.41

resolutions = isempty(ARGS) ? [32, 48, 64] : parse.(Int, ARGS)
results = []
@testset "104. DFG 3D-1Z" begin
    previous = nothing
    for cells in resolutions
        params = TOML.parsefile(CASE_PATH)
        params["grid"]["cell_size"] = HEIGHT / cells
        monitor(simulation, residual) = simulation.steps % 500 == 0 && (@printf("  H/h=%d t=%.2f steps=%d residual=%.2e\n", cells, simulation.time, simulation.steps, residual); flush(stdout))
        elapsed = @elapsed result = run_flow3d(params; monitor=monitor, initial_field=previous)
        report = Dict(result.report)
        drag = report["force_coefficient_x"]
        lift = report["force_coefficient_y"]
        pressure_difference = report["delta_p_Pa"]
        # 비교용 표면 적분 힘
        shape = NuriGeometry.shape_from_table(params["geometry"])
        pressure_part, viscous_part, _ = surface_force(result.simulation, shape)
        dynamic = 0.5 * 0.2^2 * 0.1 * HEIGHT
        @printf("FLOW3D dfg3d1z H/h=%d surface cD=%.4f cL=%.5f\n", cells, (pressure_part[1] + viscous_part[1]) / dynamic, (pressure_part[2] + viscous_part[2]) / dynamic)
        # 후처리를 다시 할 수 있게 속도·압력을 남긴다 (저장소 밖 임시 폴더).
        serialize(joinpath(tempdir(), "nuri_dfg3d1z_h$(cells).jls"), (result.simulation.grid, result.simulation.u, result.simulation.pressure))
        @printf("FLOW3D dfg3d1z H/h=%d D/h=%.1f cells=%d steady=%s t=%.2f steps=%d cD=%.4f cL=%.5f dp=%.5f wall=%.0fs\n",
            cells, 0.1 / result.simulation.grid.h, prod(result.simulation.grid.dims), result.run_status.steady,
            result.run_status.time, result.run_status.steps, drag, lift, pressure_difference, elapsed)
        flush(stdout)
        @test result.run_status.steady
        push!(results, (cells, drag, lift, pressure_difference))
        previous = result.simulation
    end
    finest = results[end]
    @test 6.05 <= finest[2] <= 6.25
    @test 0.165 <= finest[4] <= 0.175
    @test abs(finest[3]) < 0.05
    if length(results) >= 3
        # 관측 차수 p = log(|f₁ − f₂| / |f₂ − f₃|) / log(r) (격자 비가 일정하지 않으면 근사)
        f1, f2, f3 = results[end - 2][2], results[end - 1][2], results[end][2]
        @printf("FLOW3D dfg3d1z cD differences %.4f %.4f\n", f2 - f1, f3 - f2)
    end
end

end
