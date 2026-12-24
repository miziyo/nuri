# 137c. 난류가 필요한 OpenFOAM 튜토리얼을 Nuri로 풀어 OpenFOAM 1912의 결과와 비교한다. 오래 걸려서 run.jl에 넣지 않는다.
# 쓰임: julia -t 2 --project=. benchmarks/long_openfoam_turbulent.jl [pitz] [cavity] [junction]   (인수가 없으면 모두)
# 기준은 같은 난류 모형 (realizableKE)을 쓰고 칸을 더 가늘게 나눈 OpenFOAM 풀이다. 만드는 명령: benchmarks/openfoam/turbulent_tutorials.sh
# 한계는 결과를 보기 전에 정했다: 속도 차이의 평균은 들어오는 (뚜껑의) 속도의 5 %, 길이와 압력과 유량은 10 %.
module TurbulentTutorialBenchmark

using NuriFlow3D
using Printf
using Test

include("openfoam_tutorial_fixtures.jl")
using .OpenFOAMTutorialFixtures: read_cells, solve_tutorial

const STEP_HEIGHT = 0.0254
# TJunction의 관마다의 평균 속도 (m/s). 1 mm 칸의 OpenFOAM 풀이를 0.3~0.58초에서 평균했다. 흐름이 스스로 흔들려도 이 값은 1 % 안에서만 변한다.
const JUNCTION_SPEEDS = (inlet=7.973, outlet1=3.176, outlet2=4.797)

average(values) = sum(values) / length(values)
middle_z(simulation) = simulation.grid.origin[3] + simulation.grid.h / 2

# 기준 칸의 자리에서 잰 속도 차이의 평균 (m/s)
mean_velocity_difference(simulation, cells) = average(map(cells) do cell
    velocity = velocity_at(simulation, (cell.x, cell.y, middle_z(simulation)))
    hypot(velocity[1] - cell.U_x, velocity[2] - cell.U_y)
end)

# 계단 뒤에서 흐름이 바닥에 다시 붙는 자리 / 계단 높이. 바닥 위 약 2.2 mm의 속도가 앞으로 흐르기 시작하는 곳이다.
function reattachment(places, speeds)
    turn = findfirst(n -> speeds[n] < 0 <= speeds[n + 1], eachindex(speeds)[1:end-1])
    share = speeds[turn] / (speeds[turn] - speeds[turn + 1])
    return (places[turn] + share * (places[turn + 1] - places[turn])) / STEP_HEIGHT
end

function compare_pitz()
    @testset "계단 뒤의 흐름 (simpleFoam pitzDaily)" begin
        elapsed = @elapsed result = solve_tutorial("pitz_daily")
        simulation, cells = result.simulation, read_cells("pitz_daily_uniform")
        difference = mean_velocity_difference(simulation, cells) / 10
        row = argmin(y -> abs(y + STEP_HEIGHT - 0.0022), unique(cell.y for cell in cells))
        floor_cells = sort([cell for cell in cells if cell.y == row && 0.02 < cell.x < 0.205]; by=cell -> cell.x)
        places = [cell.x for cell in floor_cells]
        length_ratio = reattachment(places, [velocity_at(simulation, (x, row, middle_z(simulation)))[1] for x in places]) /
                       reattachment(places, [cell.U_x for cell in floor_cells])
        # 압력 회복: 계단 자리에서 그 뒤 180 mm까지의 압력 상승
        near(x) = [cell for cell in cells if hypot(cell.x - x, cell.y - STEP_HEIGHT / 2) < 2e-3]
        reference_rise = average(cell.p for cell in near(0.18)) - average(cell.p for cell in near(0.0))
        pressure(x) = average(pressure_at(simulation, (cell.x, cell.y, middle_z(simulation))) for cell in near(x))
        rise = pressure(0.18) - pressure(0.0)
        @printf("OPENFOAM pitz steady=%s velocity=%.4f reattachment=%.4f rise=%.4f seconds=%.0f\n", result.run_status.steady, difference,
                length_ratio - 1, rise / reference_rise - 1, elapsed)
        @test result.run_status.steady
        @test difference <= 0.05
        @test abs(length_ratio - 1) <= 0.10
        @test abs(rise / reference_rise - 1) <= 0.10
    end
end

function compare_cavity()
    @testset "난류 공동 (pisoFoam RAS cavity)" begin
        elapsed = @elapsed result = solve_tutorial("turbulent_cavity")
        # 뚜껑 양 끝에서는 해가 무한히 가파르므로 벽에서 2 mm 안은 뺀다.
        cells = [cell for cell in read_cells("turbulent_cavity") if all(value -> 2e-3 < value < 0.098, (cell.x, cell.y))]
        difference = mean_velocity_difference(result.simulation, cells)
        @printf("OPENFOAM cavity steady=%s velocity=%.4f seconds=%.0f\n", result.run_status.steady, difference, elapsed)
        @test result.run_status.steady
        @test difference <= 0.05
    end
end

function compare_junction()
    @testset "T자 관 (pimpleFoam RAS TJunction)" begin
        elapsed = @elapsed result = solve_tutorial("t_junction"; grid=Dict{String, Any}("cell_size" => 2e-3), time=Dict{String, Any}("end_time" => 0.3))
        speeds = [abs(port_flow_rate(result.simulation, number)) / result.simulation.region.ports[number].area_m2 for number in 1:3]
        errors = speeds ./ collect(JUNCTION_SPEEDS) .- 1
        @printf("OPENFOAM junction steady=%s inlet=%.4f outlet1=%.4f outlet2=%.4f seconds=%.0f\n", result.run_status.steady, errors..., elapsed)
        @test all(error -> abs(error) <= 0.10, errors)
    end
end

chosen = isempty(ARGS) ? ["pitz", "cavity", "junction"] : ARGS

@testset "137c. 난류가 필요한 OpenFOAM 튜토리얼" begin
    if "pitz" in chosen
        compare_pitz()
    end
    if "cavity" in chosen
        compare_cavity()
    end
    if "junction" in chosen
        compare_junction()
    end
end

end
