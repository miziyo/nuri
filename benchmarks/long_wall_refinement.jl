# 260. 벽 옆의 칸만 가늘게 나눈 격자 (`[wall_refinement]`)를 확인한다. 오래 걸려서 run.jl에 넣지 않는다.
# 쓰임: julia -t 2 --project=. benchmarks/long_wall_refinement.jl [bend2d] [heat2d] [box2d] [bend3d]   (인수가 없으면 모두)
# bend2d: 180° 꺾인 두께 없는 관. 굵은 격자에서 안쪽 벽 옆만 나눈 답이 같은 크기의 칸으로 고르게 나눈 답과 맞는지 본다.
# heat2d: 벽이 뜨거운 같은 2D 관. 안쪽 벽에서 공기로 가는 열을 고르게 나눈 답, 같은 난류 모형의 OpenFOAM 1912와 비교한다 (보고서 261).
#         다시 만드는 명령: python3 benchmarks/openfoam/thin_bend_heat.py <작업 폴더> 80 9000 2
#         벽 옆 칸까지 80칸으로 나누면 (마지막 인수 없이) 0.00750이다. 벽 옆 칸이 벽 법칙이 맞는 자리보다 가늘어서 기준으로 쓰지 않는다.
# box2d: 더운 벽과 찬 벽 사이에서 도는 공기와 복사. 벽 옆만 나눈 답이 같은 크기의 칸으로 고르게 나눈 답과 맞는지 본다 (보고서 262).
# bend3d: OpenFOAM 튜토리얼 simpleFoam squareBend. 기준은 같은 난류 모형 (realizableKE)을 쓰고 단면을 30 x 30칸으로 나눈 OpenFOAM 1912의 압력 강하다 (보고서 137i).
# 한계는 결과를 보기 전에 정했다: 고르게 나눈 격자와는 5 %, OpenFOAM과는 다른 난류 튜토리얼처럼 10 % (열도 137b처럼 10 %).
module WallRefinementBenchmark

using NuriFlow3D
using Printf
using TOML
using Test

include("openfoam_tutorial_fixtures.jl")
using .OpenFOAMTutorialFixtures: ROOT, solve_tutorial

# 단면을 고르게 64칸으로 나눈 2D 관의 유입 압력 (m²/s²). 두께가 칸 하나인 형상을 따로 만들어 풀었다 (1,290걸음, 274초). 보고서 260.
const UNIFORM_BEND_PRESSURE = 23.63
# squareBend의 압력 강하 (m²/s²). 단면 30 x 30칸의 OpenFOAM 풀이다.
const SQUARE_BEND_PRESSURE = 37.4

# 공기로 가는 열 / (밀도 x 비열 x 10 K x 폭 x 10 m/s). 폭을 고르게 64칸으로 나눈 Nuri의 풀이와, 벽 옆 칸만 1.25 mm이고 나머지는 80칸인 OpenFOAM 풀이다.
const UNIFORM_INNER_HEAT = 0.008621
const OPENFOAM_INNER_HEAT = 0.008745
const OPENFOAM_WALL_HEAT = 0.11568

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

function compare_heat()
    @testset "180° 꺾인 2D 관의 열전달" begin
        elapsed = @elapsed result = solve_tutorial("thin_bend_heat"; monitor=print_progress)
        report = Dict(result.report)
        # 두께가 칸 하나인 관의 밀도 x 비열 x 10 K x 유량 (W)
        scale = 1.0 * 1000.0 * 10.0 * abs(port_flow_rate(result.simulation, 1))
        inner = report["inner_heat_W"] / scale
        whole = inner + report["straight_and_outer_heat_W"] / scale
        @printf("WALL REFINEMENT thin_bend_heat steady=%s inner_heat=%.5f uniform=%.5f difference=%+.2f%% openfoam=%.5f difference=%+.2f%% whole=%.5f openfoam=%.5f difference=%+.2f%% balance=%.1e seconds=%.0f\n",
                result.run_status.steady, inner, UNIFORM_INNER_HEAT, 100 * (inner / UNIFORM_INNER_HEAT - 1), OPENFOAM_INNER_HEAT, 100 * (inner / OPENFOAM_INNER_HEAT - 1),
                whole, OPENFOAM_WALL_HEAT, 100 * (whole / OPENFOAM_WALL_HEAT - 1), report["heat_balance_W"] / scale, elapsed)
        @test result.run_status.steady
        @test abs(report["heat_balance_W"]) < 1e-4 * whole * scale
        @test abs(inner / UNIFORM_INNER_HEAT - 1) <= 0.05
        @test abs(inner / OPENFOAM_INNER_HEAT - 1) <= 0.10
        @test abs(whole / OPENFOAM_WALL_HEAT - 1) <= 0.10
    end
end

function compare_box()
    @testset "공기와 복사가 있는 2D 상자" begin
        refined_seconds = @elapsed refined = solve_tutorial("radiating_box")
        params = TOML.parsefile(joinpath(ROOT, "examples", "openfoam_tutorials", "radiating_box.toml"))
        delete!(params, "wall_refinement")
        params["grid"]["cell_size"] /= 2
        uniform_seconds = @elapsed uniform = run_flow3d(params; base_directory=ROOT)
        report, expected = Dict(refined.report), Dict(uniform.report)
        for name in ("hot_heat_W", "hot_radiation_W", "cold_heat_W", "cold_radiation_W")
            @printf("WALL REFINEMENT radiating_box %s=%.5f uniform=%.5f difference=%+.2f%% seconds=%.0f uniform_seconds=%.0f\n",
                    name, report[name], expected[name], 100 * (report[name] / expected[name] - 1), refined_seconds, uniform_seconds)
            @test abs(report[name] / expected[name] - 1) <= 0.05
        end
    end
end

function main(names)
    if isempty(names) || "bend2d" in names
        compare("180° 꺾인 2D 관", "thin_bend", UNIFORM_BEND_PRESSURE, 0.05)
    end
    if isempty(names) || "heat2d" in names
        compare_heat()
    end
    if isempty(names) || "box2d" in names
        compare_box()
    end
    if isempty(names) || "bend3d" in names
        compare("180° 꺾인 정사각 단면 관 (simpleFoam squareBend)", "square_bend", SQUARE_BEND_PRESSURE, 0.10)
    end
end

main(ARGS)

end
