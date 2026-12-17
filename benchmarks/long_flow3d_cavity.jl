# 104. 3D 뚜껑 공동 (정육면체 1 m, 뚜껑 z = 1에서 u = 1 m/s): Nuri와 OpenFOAM의 중심선 속도 비교.
# 오래 걸리므로 benchmarks/run.jl에 들어가지 않는다 (이름이 bench_로 시작하지 않음).
# 쓰임: julia -t 4 --project=. benchmarks/long_flow3d_cavity.jl [Re ...]   (기본 100 1000)
#
# 기준: OpenFOAM 2412 icoFoam (층류, 정상까지, Gauss linear = 2차 중심, 같은 균일 격자).
#       Re 100은 64³, Re 1000은 32³ (conda-forge OpenFOAM은 한 프로세스로만 돌아 64³ Re 1000은 7시간 걸림).
#       benchmarks/openfoam/cavity3d.sh와 extract_cavity3d.jl로 만든 data/flow3d/openfoam_cavity_re*_n*.csv.
#       Nuri도 같은 중심 보간 (CentralScheme)을 쓴다.
# 판정: 두 중심선에서 max |u_Nuri − u_OpenFOAM| / U_lid ≤ 0.02 (2%).
#       근거: 같은 격자의 2차 방법 두 개의 차이는 이산화 오차 크기다. Kovasznay h = 1/32 오차 ≈ 0.5% U.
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
        reference_path = joinpath(DATA, "openfoam_cavity_re$(reynolds)_n$(CELLS[reynolds]).csv")
        reference = read_profile(reference_path)
        nuri = read_profile(nuri_path)
        for line in ("ux_of_z", "uz_of_x")
            difference = maximum(abs(a[2] - b[2]) for (a, b) in zip(nuri[line], reference[line]))
            extreme_nuri = minimum(last.(nuri[line]))
            extreme_reference = minimum(last.(reference[line]))
            @printf("FLOW3D cavity Re=%d %s max_difference=%.4f min_nuri=%.4f min_openfoam=%.4f\n",
                reynolds, line, difference, extreme_nuri, extreme_reference)
            @test difference <= TOLERANCE
        end
    end
end

end
