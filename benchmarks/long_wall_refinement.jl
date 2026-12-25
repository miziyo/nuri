# 260. 벽 옆의 칸만 가늘게 나눈 격자 (`[wall_refinement]`)를 확인한다. 오래 걸려서 run.jl에 넣지 않는다.
# 쓰임: julia -t 2 --project=. benchmarks/long_wall_refinement.jl [bend2d] [bend3d]   (인수가 없으면 모두)
# bend2d: 180° 꺾인 두께 없는 관. 굵은 격자에서 안쪽 벽 옆만 나눈 답이 같은 크기의 칸으로 고르게 나눈 답과 맞는지 본다.
# bend3d: OpenFOAM 튜토리얼 simpleFoam squareBend. 기준은 같은 난류 모형 (realizableKE)을 쓰고 단면을 30 x 30칸으로 나눈 OpenFOAM 1912의 압력 강하다 (보고서 137i).
# 한계는 결과를 보기 전에 정했다: 고르게 나눈 격자와는 5 %, OpenFOAM과는 다른 난류 튜토리얼처럼 10 %.
module WallRefinementBenchmark

using NuriFlow3D
using Printf
using Test

include("openfoam_tutorial_fixtures.jl")
using .OpenFOAMTutorialFixtures: solve_tutorial

# 단면을 고르게 64칸으로 나눈 2D 관의 유입 압력 (m²/s²). 두께가 칸 하나인 형상을 따로 만들어 풀었다 (1,290걸음, 274초). 보고서 260.
const UNIFORM_BEND_PRESSURE = 23.63
# squareBend의 압력 강하 (m²/s²). 단면 30 x 30칸의 OpenFOAM 풀이다.
const SQUARE_BEND_PRESSURE = 37.4

function print_progress(simulation, residual)
    if simulation.steps % 100 == 0
        @printf("  step %d, change rate %.1e, inlet pressure %.3f\n", simulation.steps, residual, port_pressure(simulation, 1))
        flush(stdout)
    end
end

function compare(title, name, reference, limit)
    @testset "$(title)" begin
        elapsed = @elapsed result = solve_tutorial(name; monitor=print_progress)
        simulation = result.simulation
        drop = port_pressure(simulation, 1) - port_pressure(simulation, 2)
        cells = join(length.(simulation.poisson.cells), "+")
        @printf("WALL REFINEMENT %s steady=%s steps=%d cells=%s pressure_drop=%.3f reference=%.3f difference=%+.2f%% seconds=%.0f\n",
                name, result.run_status.steady, simulation.steps, cells, drop, reference, 100 * (drop / reference - 1), elapsed)
        @test result.run_status.steady
        @test abs(drop / reference - 1) <= limit
    end
end

function main(names)
    if isempty(names) || "bend2d" in names
        compare("180° 꺾인 2D 관", "thin_bend", UNIFORM_BEND_PRESSURE, 0.05)
    end
    if isempty(names) || "bend3d" in names
        compare("180° 꺾인 정사각 단면 관 (simpleFoam squareBend)", "square_bend", SQUARE_BEND_PRESSURE, 0.10)
    end
end

main(ARGS)

end
