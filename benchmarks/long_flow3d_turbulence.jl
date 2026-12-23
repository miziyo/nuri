# 136. 내부 유동의 난류 (Realizable k-ε + 벽 법칙): 곧은 관과 비스듬한 관을 마찰 식과, 관-통-관을 OpenFOAM과 비교한다.
# 오래 걸리므로 benchmarks/run.jl에 들어가지 않는다 (이름이 bench_로 시작하지 않음).
# 쓰임: julia -t 4 --project=. benchmarks/long_flow3d_turbulence.jl [straight | fine | slanted | tank ...]   (기본은 모두)
#
# 기준: 매끈한 관의 Prandtl 마찰 식. 관-통-관 (pipe_tank.step)은 축대칭 5° 쐐기 격자의 simpleFoam realizableKE (Ubuntu 24.04의 OpenFOAM 1912).
# 다시 만드는 명령: python3 benchmarks/openfoam/turbulent_pipe_tank.py <작업 폴더> 1e5 [격자 배율, 기본 1]
# 판정 (구현 전에 정함, docs/tasks/136-internal-turbulence.md): 곧은 관 6 % (24칸은 4 %), 비스듬한 관 8 %, 관-통-관의 압력 강하 10 %.
module TurbulentInternalFlowBenchmark

using NuriFlow3D
using NuriGeometry
using Printf
using Test

const VELOCITY = 1.0
const PIPE_DIAMETER = 0.01
const TANK_PIPE_DIAMETER = 0.004
# OpenFOAM의 유입 압력 / (ρ U²). 관 지름에 120칸 (격자 배율 1.5). 80칸 (배율 1)에서는 0.2531이다.
const TANK_PRESSURE_DROP = 0.2516
step_faces(name; tolerance_m) = boundary_faces(read_step(joinpath(@__DIR__, "..", "examples", "step", name); tolerance_m=tolerance_m))

function solve(catalog, ports, diameter, cells, reynolds; end_time)
    region = FluidRegion(catalog, ports)
    simulation = InternalFlowSimulation(region, diameter / cells; nu=VELOCITY * diameter / reynolds, reference_velocity=VELOCITY,
                                        reference_length=diameter, turbulence=true)
    status = run_until_steady!(simulation; end_time=end_time * diameter / VELOCITY)
    return simulation, status
end

# 관 축을 따라 3.5 D부터 9.5 D까지의 압력 기울기와 벽 전체의 마찰을 Prandtl 식의 값으로 나눈 비율
function pipe_friction_ratios(simulation, axis, reynolds)
    grid = simulation.grid
    weight, mean_x, mean_p = 0.0, 0.0, 0.0
    samples = Tuple{Float64, Float64, Float64}[]
    for cell in NuriFlow3D.interior_cells(grid)
        along = sum(NuriFlow3D.cell_center(grid, cell) .* axis)
        if simulation.turbulence.wall_distance[cell] > 0 && 3.5 <= along / PIPE_DIAMETER <= 9.5
            volume = NuriFlow3D.open_volume(simulation.cuts, cell)
            push!(samples, (volume, along, simulation.pressure[cell]))
        end
    end
    weight = sum(first, samples)
    mean_x = sum(s -> s[1] * s[2], samples) / weight
    mean_p = sum(s -> s[1] * s[3], samples) / weight
    slope = sum(s -> s[1] * (s[2] - mean_x) * (s[3] - mean_p), samples) / sum(s -> s[1] * (s[2] - mean_x)^2, samples)
    friction = NuriFlow3D.smooth_pipe_friction(reynolds)
    drag = sum(wall_force(simulation, WallForceSampler(simulation)).friction .* axis)
    return (pressure=-slope * PIPE_DIAMETER * 2 / VELOCITY^2 / friction,
            wall=drag / (pi * PIPE_DIAMETER * 10 * PIPE_DIAMETER * VELOCITY^2 / 8 * friction))
end

function pipe_case(name, step, axis, cells, reynolds, limit)
    catalog = step_faces(step; tolerance_m=5e-6)
    ports = [FlowPort("in", catalog, [3]; velocity=VELOCITY, profile=:developed), FlowPort("out", catalog, [2]; pressure=0.0)]
    elapsed = @elapsed (simulation, status) = solve(catalog, ports, PIPE_DIAMETER, cells, reynolds; end_time=40)
    ratios = pipe_friction_ratios(simulation, axis, reynolds)
    @printf("TURBULENCE %s Re=%.0e D/h=%d steady=%s pressure_error=%.4f wall_error=%.4f limit=%.2f steps=%d seconds=%.0f\n",
            name, reynolds, cells, status.steady, ratios.pressure - 1, ratios.wall - 1, limit, simulation.steps, elapsed)
    flush(stdout)
    @test status.steady
    @test abs(ratios.pressure - 1) < limit
    @test abs(ratios.wall - 1) < limit
end

function tank_case(cells)
    catalog = step_faces("pipe_tank.step"; tolerance_m=2e-6)
    ports = [FlowPort("in", catalog, [7]; velocity=VELOCITY, profile=:developed), FlowPort("out", catalog, [6]; pressure=0.0)]
    elapsed = @elapsed (simulation, status) = solve(catalog, ports, TANK_PIPE_DIAMETER, cells, 1e5; end_time=100)
    drop = (port_pressure(simulation, 1) - port_pressure(simulation, 2)) / VELOCITY^2
    @printf("TURBULENCE tank Re=1e5 D/h=%d steady=%s drop=%.4f error=%.4f limit=0.10 steps=%d seconds=%.0f\n",
            cells, status.steady, drop, drop / TANK_PRESSURE_DROP - 1, simulation.steps, elapsed)
    flush(stdout)
    @test status.steady
    @test abs(drop / TANK_PRESSURE_DROP - 1) < 0.10
end

chosen = isempty(ARGS) ? ["straight", "fine", "slanted", "tank"] : ARGS

@testset "136. 내부 유동의 난류" begin
    if "straight" in chosen
        for reynolds in (2e4, 1e5, 1e6)
            pipe_case("straight", "long_pipe.step", (1.0, 0.0, 0.0), 16, reynolds, 0.06)
        end
    end
    if "fine" in chosen
        pipe_case("straight", "long_pipe.step", (1.0, 0.0, 0.0), 24, 1e5, 0.04)
    end
    if "slanted" in chosen
        pipe_case("slanted", "slanted_pipe.step", (0.8, 0.48, 0.36), 16, 1e5, 0.08)
    end
    if "tank" in chosen
        tank_case(16)
    end
end

end
