# 난류 자연 대류와 도는 흐름의 OpenFOAM 튜토리얼: 데운 방, 높고 얇은 틈, 회로 기판, 돌면서 들어오는 관.
# 쓰임: julia -t 2 --project=. benchmarks/long_openfoam_buoyant.jl [room] [cavity] [cavity_experiment] [board] [pipe]   (인수가 없으면 cavity_experiment와 board를 뺀 모두)
# cavity_experiment와 board는 지금 불합격이다 (cavity_experiment: 벽의 열이 실험보다 17 % 크다. 보고서 137f. board: 기판의 온도는 새 기준과 4 % 안이지만, 뜨거운 공기 기둥이 흔들려서 정상 판정을 받지 못한다. 튜토리얼 격자의 기준과도 다르다. 보고서 137l). 고친 뒤에 확인하려고 남겼다.
# room의 기준은 데운 수평판의 식 (Lloyd와 Moran 1974)이다. 튜토리얼의 칸에서는 OpenFOAM의 열이 대류 식에 따라 10배 넘게 달라서 기준으로 쓸 수 없다.
# cavity의 기준은 같은 난류 모형 (kOmegaSST)을 쓴 튜토리얼 그대로의 OpenFOAM이다. 만드는 명령: benchmarks/openfoam/buoyant_cavity.sh. 이 모형은 두 툴 모두 실험과 다르다 (보고서 137i).
# cavity_experiment의 기준은 실험 (Betts와 Bokhari 2000)이고, Nuri의 기본 모형 (Realizable k-ε)으로 푼다. 속도의 최댓값은 튜토리얼에 든 실험 자료에서, 누셀 수는 ERCOFTAC UFR 4-10에서 읽었다.
# board의 기준은 벽까지 가는 칸으로 푼 OpenFOAM (kOmegaSST)이다. 만드는 명령: benchmarks/openfoam/circuit_board.sh
# pipe의 기준은 같은 난류 모형의 축대칭 OpenFOAM 풀이다. 만드는 명령: benchmarks/openfoam/swirl_pipe.sh
module BuoyantTutorialBenchmark

using NuriFlow3D
using Printf
using Test

include("openfoam_tutorial_fixtures.jl")
using .OpenFOAMTutorialFixtures: read_cells, solve_tutorial

average(values) = sum(values) / length(values)

function compare_room()
    @testset "데운 방 (buoyantBoussinesq…Foam hotRoom)" begin
        elapsed = @elapsed result = solve_tutorial("hot_room")
        report = Dict(result.report)
        # 넓이 1 m²의 데운 자리: Nu = 0.15 Ra^(1/3), 온도 차이 300 K
        conductivity, nu = 1e-5 / 0.7, 1e-5
        expected = 0.15 * cbrt(9.81 * 3e-3 * 300 / (nu * conductivity)) * conductivity * 300
        @printf("OPENFOAM room heat=%.3f W expected=%.3f W seconds=%.0f\n", report["heater_heat_W"], expected, elapsed)
        @test abs(report["heater_heat_W"] / expected - 1) <= 0.10
    end
end

# 틈의 높이에 대한 비율 => 위로, 아래로 가는 평균 속도의 최댓값 (m/s, 실험)
const CAVITY_PEAKS = [0.1 => (0.193, 0.101), 0.3 => (0.142, 0.135), 0.4 => (0.146, 0.127), 0.5 => (0.140, 0.135), 0.6 => (0.139, 0.144),
                      0.7 => (0.131, 0.150), 0.9 => (0.103, 0.180)]

# 벽의 누셀 수: 폭 76 mm, 높이 2.18 m, 두께 1.9 mm, 온도 차이 19.6 K, 공기의 열전도도 0.026086 W/(m K)
cavity_nusselt(result) = Dict(result.report)["hot_heat_W"] * 0.076 / (2.18 * 1.9e-3 * 0.026086 * 19.6)

# 한계: 속도 차이의 평균은 기준의 가장 큰 속도의 5 %, 벽의 열은 10 %
function compare_cavity()
    @testset "높고 얇은 틈 (buoyantSimpleFoam buoyantCavity)" begin
        elapsed = @elapsed result = solve_tutorial("buoyant_cavity")
        simulation, cells, heat = result.simulation, read_cells("buoyant_cavity"), only(read_cells("buoyant_cavity_heat"))
        middle = simulation.grid.origin[3] + simulation.grid.h / 2
        difference = average(abs(velocity_at(simulation, (cell.x, cell.y, middle))[2] - cell.U_y) for cell in cells) / maximum(cell -> abs(cell.U_y), cells)
        nusselt, expected = cavity_nusselt(result), (heat.hot + heat.cold) / 2
        @printf("OPENFOAM cavity steady=%s velocity=%.4f nusselt=%.3f expected=%.3f (experiment 5.85) seconds=%.0f\n", result.run_status.steady, difference,
                nusselt, expected, elapsed)
        @test result.run_status.steady
        @test difference <= 0.05
        @test abs(nusselt / expected - 1) <= 0.10
    end
end

function compare_cavity_experiment()
    @testset "높고 얇은 틈, 실험과의 비교 (Betts와 Bokhari)" begin
        elapsed = @elapsed result = solve_tutorial("buoyant_cavity"; turbulence=Dict("model" => "realizable_k_epsilon"))
        simulation = result.simulation
        width, height = 0.076, 2.18
        nusselt = cavity_nusselt(result)
        middle = simulation.grid.origin[3] + simulation.grid.h / 2
        peaks = [extrema(velocity_at(simulation, (x, share * height, middle))[2] for x in range(0, width; length=153)) for (share, _) in CAVITY_PEAKS]
        rising = average(last.(peaks)) / average([peak[1] for (_, peak) in CAVITY_PEAKS]) - 1
        falling = -average(first.(peaks)) / average([peak[2] for (_, peak) in CAVITY_PEAKS]) - 1
        @printf("OPENFOAM cavity_experiment steady=%s rising=%.4f falling=%.4f nusselt=%.3f (5.85) seconds=%.0f\n", result.run_status.steady, rising, falling, nusselt, elapsed)
        @test result.run_status.steady
        @test abs(rising) <= 0.10
        @test abs(falling) <= 0.10
        @test abs(nusselt / 5.85 - 1) <= 0.10
    end
end

# 기판마다 두 면의 평균 온도 상승 (K). 기준은 벽까지 가는 칸으로 푼 OpenFOAM이다 (`openfoam/circuit_board.sh`).
# 튜토리얼의 굵은 칸은 자연 대류의 얇은 층을 풀지 못한다. 그 값과도 전처럼 견준다. 지금 불합격이다 (보고서 137j).
const TUTORIAL_BOARD_RISES = [13.2, 63.9]

function compare_board()
    @testset "회로 기판의 냉각 (buoyantSimpleFoam circuitBoardCooling)" begin
        elapsed = @elapsed result = solve_tutorial("circuit_board")
        rises = first.(NuriFlow3D.buoyant_solution(result.simulation).wall_temperatures_K) .- 300
        expected = collect(only(read_cells("circuit_board_rises")))
        @printf("OPENFOAM board steady=%s rises=%s expected=%s (tutorial grid %s) seconds=%.0f\n", result.run_status.steady, round.(rises; digits=2), expected,
                TUTORIAL_BOARD_RISES, elapsed)
        @test result.run_status.steady
        @test all(abs.(rises ./ expected .- 1) .<= 0.10)
        @testset "튜토리얼의 격자" begin
            @test all(abs.(rises ./ TUTORIAL_BOARD_RISES .- 1) .<= 0.10)
        end
    end
end

# 둘레로 평균한 (축 방향, 도는 방향) 속도
function ring_velocity(simulation, x, r)
    speeds = map(0:7) do step
        c, s = cos(step * pi / 4 + 0.2), sin(step * pi / 4 + 0.2)
        velocity = velocity_at(simulation, (x, r * c, r * s))
        (velocity[1], c * velocity[3] - s * velocity[2])
    end
    return average(first.(speeds)), average(last.(speeds))
end

function compare_pipe()
    @testset "돌면서 들어오는 관 (simpleFoam pipeCyclic)" begin
        elapsed = @elapsed result = solve_tutorial("pipe_cyclic")
        # 벽에서 반 칸 안쪽은 속도를 읽을 수 없어서 뺀다.
        cells = filter(cell -> cell.r < 0.475, read_cells("pipe_cyclic"))
        found = [ring_velocity(result.simulation, cell.x, cell.r) for cell in cells]
        differences, spins = Float64[], Float64[]
        for x in unique(cell.x for cell in cells)
            chosen = [(cell, velocity) for (cell, velocity) in zip(cells, found) if cell.x == x]
            push!(differences, sum(cell.r * hypot(axial - cell.U_axial, swirl - cell.U_swirl) for (cell, (axial, swirl)) in chosen) / sum(cell.r for (cell, _) in chosen))
            push!(spins, sum(cell.r^2 * axial * swirl for (cell, (axial, swirl)) in chosen) / sum(cell.r^2 * cell.U_axial * cell.U_swirl for (cell, _) in chosen) - 1)
        end
        @printf("OPENFOAM pipe steady=%s velocity=%s spin=%s seconds=%.0f\n", result.run_status.steady, round.(differences; digits=4), round.(spins; digits=4), elapsed)
        @test result.run_status.steady
        @test average(differences) <= 0.05
        @test maximum(abs, spins) <= 0.10
    end
end

chosen = isempty(ARGS) ? ["room", "cavity", "pipe"] : ARGS
@testset "137f. 난류 자연 대류와 도는 흐름" begin
    for (name, compare) in ("room" => compare_room, "cavity" => compare_cavity, "cavity_experiment" => compare_cavity_experiment, "board" => compare_board, "pipe" => compare_pipe)
        if name in chosen
            compare()
        end
    end
end

end
