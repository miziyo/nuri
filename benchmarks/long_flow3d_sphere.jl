# 104. 구 주위 정상 층류 (Re = U D / ν = 100): 항력 계수를 OpenFOAM과 문헌값으로 확인한다.
# 오래 걸리므로 benchmarks/run.jl에 들어가지 않는다 (이름이 bench_로 시작하지 않음).
# 쓰임: julia -t 4 --project=. benchmarks/long_flow3d_sphere.jl [D/h ...]   (기본 8 12)
#
# 영역: x ∈ [−4, 12], y, z ∈ [−4, 4] (D = 1 m, U = 1 m/s), 유입 x 최소, 유출 x 최대, 옆면 미끄럼 벽.
# 기준 1 (같은 영역): OpenFOAM 2412 simpleFoam + snappyHexMesh (표면 h = D/32), benchmarks/openfoam/sphere.sh.
#        data/flow3d/openfoam_sphere_re100.csv. 판정: |C_D − C_D,OF| / C_D,OF ≤ 3% (가장 가는 격자).
# 기준 2 (무한 영역 문헌값): Johnson·Patel 1999 C_D = 1.087 (Re = 100). 옆면 막힘 비 π/4 / 64 = 1.2%가
#        항력을 조금 키우므로 판정에 쓰지 않고 출력만 한다.
module Flow3DSphereBenchmark

using NuriCore
using NuriGeometry
using NuriFlow3D
using Printf
using Test

const DATA = joinpath(@__DIR__, "data", "flow3d")
const TOLERANCE = 0.03
const LITERATURE_DRAG = 1.087

function run_sphere(cells_per_diameter)
    params = Dict{String, Any}(
        "fluid" => Dict{String, Any}("viscosity" => 0.01),
        "domain" => Dict{String, Any}("lower" => [-4.0, -4.0, -4.0], "upper" => [12.0, 4.0, 4.0]),
        "geometry" => Dict{String, Any}("shapes" => Any[Dict{String, Any}("type" => "sphere", "center" => [0.0, 0.0, 0.0], "radius" => 0.5)]),
        "boundary" => Dict{String, Any}(
            "x_min" => Dict{String, Any}("type" => "inflow", "velocity" => [1.0, 0.0, 0.0]),
            "x_max" => "outflow", "y_min" => "slip", "y_max" => "slip", "z_min" => "slip", "z_max" => "slip"),
        "grid" => Dict{String, Any}("cell_size" => 1 / cells_per_diameter),
        "time" => Dict{String, Any}("end_time" => 60.0, "steady_tolerance" => 1e-4),
        "report" => Dict{String, Any}("reference_velocity" => 1.0, "reference_area" => pi / 4),
    )
    monitor(simulation, residual) = simulation.steps % 500 == 0 && (@printf("  D/h=%d t=%.2f steps=%d residual=%.2e\n", cells_per_diameter, simulation.time, simulation.steps, residual); flush(stdout))
    elapsed = @elapsed result = run_flow3d(params; monitor=monitor)
    report = Dict(result.report)
    shape = Sphere((0.0, 0.0, 0.0), 0.5)
    # 보고값은 검사 체적 힘 (기본). 표면 적분은 비교용으로 출력만 한다.
    pressure_part, viscous_part, _ = surface_force(result.simulation, shape)
    surface_drag = (pressure_part[1] + viscous_part[1]) / (0.5 * pi / 4)
    @printf("FLOW3D sphere D/h=%d steady=%s t=%.1f steps=%d Cd_control_volume=%.4f Cd_surface=%.4f wall=%.0fs\n",
        cells_per_diameter, result.run_status.steady, result.run_status.time, result.run_status.steps,
        report["force_coefficient_x"], surface_drag, elapsed)
    flush(stdout)
    return (report["force_coefficient_x"], surface_drag, result.run_status.steady)
end

resolutions = isempty(ARGS) ? [8, 12] : parse.(Int, ARGS)
reference = parse(Float64, split(readlines(joinpath(DATA, "openfoam_sphere_re100.csv"))[end], ",")[2])
@testset "104. 구 항력 (Re = 100)" begin
    drags = Float64[]
    for cells in resolutions
        drag, surface_drag, steady = run_sphere(cells)
        @test steady
        push!(drags, drag)
        @printf("FLOW3D sphere D/h=%d relative_to_openfoam=%.4f relative_to_literature=%.4f\n",
            cells, (drag - reference) / reference, (drag - LITERATURE_DRAG) / LITERATURE_DRAG)
    end
    @test abs(drags[end] - reference) / reference <= TOLERANCE
end

end
