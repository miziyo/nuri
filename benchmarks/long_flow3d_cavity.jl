# 104. 3D 뚜껑 공동 (정육면체 1 m, 뚜껑 z = 1에서 u = 1 m/s): Nuri와 OpenFOAM의 중심선 속도 비교.
# 오래 걸리므로 benchmarks/run.jl에 들어가지 않는다 (이름이 bench_로 시작하지 않음).
# 쓰임: julia -t 4 --project=. benchmarks/long_flow3d_cavity.jl [Re ...]   (기본 100 1000)
#
# 기준: OpenFOAM icoFoam (층류, 정상까지, Gauss linear = 2차 중심, 균일 격자). Nuri도 같은 중심 보간 (CentralScheme)을 쓴다.
#       Re 100은 64³ (2412). Re 1000은 32³ (2412)과 48³ (1912)의 답을 칸 크기 0으로 늘인 값 (오차가 h²에 비례한다고 봄).
#       benchmarks/openfoam/cavity3d.sh와 extract_cavity3d.jl로 만든 data/flow3d/openfoam_cavity_re*_n*.csv.
# 판정: Re 100은 두 중심선에서 max |u_Nuri − u_OpenFOAM| / U_lid ≤ 0.02 (2%).
#       근거: 같은 격자의 2차 방법 두 개의 차이는 이산화 오차 크기다. Kovasznay h = 1/32 오차 ≈ 0.5% U.
#       Re 1000은 칸 32개에 벽의 층이 두세 칸뿐이라 두 방법의 답이 모두 정답에서 9~16% 떨어져 있다. 그래서 서로의 차이가 아니라
#       늘인 값과의 차이를 본다: 중심선 속도의 봉우리 세 개에서 Nuri의 차이가 같은 격자의 OpenFOAM보다 10% 이상 작다 (보고서 195k).
module Flow3DCavityBenchmark

using NuriFlow3D
using Printf
using Test

const DATA = joinpath(@__DIR__, "data", "flow3d")
const CELLS = Dict(100 => 64, 1000 => 32)
const TOLERANCE = 0.02

function read_profile(path)
    rows = Dict{String, Vector{Tuple{Float64, Float64}}}()
    for line in readlines(path)
        if startswith(line, "#") || startswith(line, "line")
            continue
        end
        parts = split(line, ",")
        push!(get!(rows, parts[1], Tuple{Float64, Float64}[]), (parse(Float64, parts[2]), parse(Float64, parts[3])))
    end
    return rows
end

# 봉우리와 양옆 값을 지나는 2차식의 꼭짓점
function peak_value(values)
    middle = clamp(argmax(values), 2, length(values) - 1)
    before, top, after = values[middle - 1], values[middle], values[middle + 1]
    return top + (after - before)^2 / (8 * (2 * top - before - after))
end

# 뒤로 도는 u_x, 내려가는 u_z, 올라가는 u_z의 봉우리 (크기)
profile_peaks(profile) = [peak_value(-last.(profile["ux_of_z"])), peak_value(-last.(profile["uz_of_x"])), peak_value(last.(profile["uz_of_x"]))]

openfoam_profile(reynolds, cells) = read_profile(joinpath(DATA, "openfoam_cavity_re$(reynolds)_n$(cells).csv"))

function compare_same_grid(reynolds, nuri)
    reference = openfoam_profile(reynolds, CELLS[reynolds])
    for line in ("ux_of_z", "uz_of_x")
        difference = maximum(abs(a[2] - b[2]) for (a, b) in zip(nuri[line], reference[line]))
        @printf("FLOW3D cavity Re=%d %s max_difference=%.4f min_nuri=%.4f min_openfoam=%.4f\n",
            reynolds, line, difference, minimum(last.(nuri[line])), minimum(last.(reference[line])))
        @test difference <= TOLERANCE
    end
end

function compare_with_limit(reynolds, nuri)
    coarse, fine = profile_peaks(openfoam_profile(reynolds, 32)), profile_peaks(openfoam_profile(reynolds, 48))
    limit = fine .+ (fine .- coarse) ./ ((48 / 32)^2 - 1)
    ours = profile_peaks(nuri)
    for (name, target, from_nuri, from_openfoam) in zip(("ux_back", "uz_down", "uz_up"), limit, ours, coarse)
        errors = (from_nuri / target - 1, from_openfoam / target - 1)
        @printf("FLOW3D cavity Re=%d %s limit=%.4f nuri=%.4f (%+.1f%%) openfoam=%.4f (%+.1f%%)\n",
            reynolds, name, target, from_nuri, 100 * errors[1], from_openfoam, 100 * errors[2])
        @test abs(errors[1]) <= 0.9 * abs(errors[2])
    end
end

function run_cavity(reynolds)
    params = Dict{String, Any}(
        "fluid" => Dict{String, Any}("viscosity" => 1 / reynolds),
        "domain" => Dict{String, Any}("lower" => [0.0, 0.0, 0.0], "upper" => [1.0, 1.0, 1.0]),
        "boundary" => Dict{String, Any}("z_max" => Dict{String, Any}("type" => "wall", "velocity" => [1.0, 0.0, 0.0])),
        "grid" => Dict{String, Any}("cell_size" => 1 / CELLS[reynolds]),
        "time" => Dict{String, Any}("end_time" => reynolds <= 100 ? 40.0 : 150.0, "steady_tolerance" => 1e-5,
                                    "scheme" => "central"),
    )
    monitor(simulation, residual) = simulation.steps % 1000 == 0 && @printf("  Re=%d t=%.2f steps=%d residual=%.2e\n", reynolds, simulation.time, simulation.steps, residual)
    elapsed = @elapsed result = run_flow3d(params; monitor=monitor)
    simulation = result.simulation
    cells = CELLS[reynolds]
    nuri_path = joinpath(DATA, "nuri_cavity_re$(reynolds)_n$(cells).csv")
    h = 1 / cells
    open(nuri_path, "w") do io
        println(io, "# NuriFlow3D 3D cavity, N=$(cells), Re=$(reynolds), t=$(simulation.time), steady=$(result.run_status.steady)")
        println(io, "line,coordinate,velocity")
        for k in 1:cells
            z = (k - 0.5) * h
            println(io, "ux_of_z,", z, ",", velocity_at(simulation, (0.5, 0.5, z))[1])
        end
        for i in 1:cells
            x = (i - 0.5) * h
            println(io, "uz_of_x,", x, ",", velocity_at(simulation, (x, 0.5, 0.5))[3])
        end
    end
    @printf("FLOW3D cavity Re=%d steady=%s t=%.2f steps=%d wall=%.0fs\n", reynolds, result.run_status.steady, simulation.time, simulation.steps, elapsed)
    return (result, nuri_path)
end

reynolds_list = isempty(ARGS) ? [100, 1000] : parse.(Int, ARGS)
@testset "104. 3D 뚜껑 공동 (OpenFOAM 비교)" begin
    for reynolds in reynolds_list
        result, nuri_path = run_cavity(reynolds)
        @test result.run_status.steady
        nuri = read_profile(nuri_path)
        if reynolds == 1000
            compare_with_limit(reynolds, nuri)
        else
            compare_same_grid(reynolds, nuri)
        end
    end
end

end
