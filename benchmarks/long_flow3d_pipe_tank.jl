# 122. 가는 관과 큰 통 (pipe_tank.step)의 제트: 풀이 결과로 나눈 옥트리를 OpenFOAM icoFoam과 비교한다.
# 오래 걸리므로 benchmarks/run.jl에 들어가지 않는다 (이름이 bench_로 시작하지 않음).
# 쓰임: julia -t 4 --project=. benchmarks/long_flow3d_pipe_tank.jl [지름의 칸 수 ...]   (기본 16)
#
# 기준: 축대칭 5° 쐐기 격자의 icoFoam (OpenFOAM 2412). 칸 0.25, 0.125, 0.0833 mm.
# 다시 만드는 명령: benchmarks/openfoam/pipe_tank.sh <작업 폴더> <Re> <칸 mm>
# 압력 강하는 뒤의 두 격자에서 2차 외삽한 값, 축 속도는 가장 가는 격자의 값이다.
# 판정: 압력 강하 3 % 안, 축 속도 0.05 U 안, 벽 힘이 포트의 압력과 운동량에서 구한 값과 5 % 안.
module PipeTankJetBenchmark

using NuriFlow3D
using NuriGeometry
using Printf
using Test

const DIAMETER = 0.004
const VISCOSITY = 1e-6
const DENSITY = 1000.0
const AXIS_POINTS = (0.013, 0.016, 0.020, 0.024, 0.027)
const REFERENCES = Dict(
    100 => (drop=1.5605, axis=[1.9361, 1.8037, 1.6231, 1.4508, 1.3720]),
    300 => (drop=4.7916, axis=[1.9747, 1.9327, 1.8764, 1.8191, 1.7672]),
)

# 포트를 지나는 운동량 ρ ∫u² dA (N). 두 포트 모두 x에 수직이다.
port_momentum(simulation, opening) = DENSITY * opening.h^2 * sum(simulation.grid.aperture[face] * simulation.u[face]^2 for face in opening.faces)

resolutions = isempty(ARGS) ? [16] : parse.(Int, ARGS)
catalog = boundary_faces(read_step(joinpath(@__DIR__, "..", "examples", "step", "pipe_tank.step"); tolerance_m=2e-6))

@testset "122. 가는 관과 큰 통의 제트" begin
    for reynolds in (100, 300), cells in resolutions
        velocity = reynolds * VISCOSITY / DIAMETER
        ports = [FlowPort("in", catalog, [7]; velocity=velocity, profile=:developed), FlowPort("out", catalog, [6]; pressure=0.0)]
        region = FluidRegion(catalog, ports)
        start = InternalOctreeSimulation(region, internal_octree(region, DIAMETER / cells; cells_across=cells); nu=VISCOSITY,
                                         density=DENSITY, reference_velocity=velocity, reference_length=DIAMETER)
        elapsed = @elapsed result = solve_refined_octree(start, DIAMETER / cells; cells_across=cells, end_time=30.0)
        simulation = result.simulation
        reference = REFERENCES[reynolds]
        drop = port_pressure(simulation, 1) - port_pressure(simulation, 2)
        drop_error = drop / reference.drop - 1
        axis = [velocity_at(simulation, (x, 0.0, 0.0))[1] / velocity for x in AXIS_POINTS]
        axis_error = maximum(abs, axis .- reference.axis)
        force = wall_force(simulation, WallForceSampler(simulation))
        momentum = [port_momentum(simulation, opening) for opening in simulation.openings]
        force_error = (force.pressure[1] + force.friction[1]) / (drop * ports[1].area_m2 + momentum[1] - momentum[2]) - 1
        @printf("PIPE_TANK Re=%d D/h=%d cells=%d drop_error=%.4f axis_error_over_U=%.4f force_error=%.4f seconds=%.0f\n",
                reynolds, cells, count(simulation.grid.active_cells), drop_error, axis_error, force_error, elapsed)
        flush(stdout)
        @test result.status.steady
        @test abs(drop_error) < 0.03
        @test axis_error < 0.05
        @test abs(force_error) < 0.05
    end
end

end
