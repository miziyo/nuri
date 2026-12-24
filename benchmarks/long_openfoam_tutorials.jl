# 195. OpenFOAM 튜토리얼을 Nuri로 풀어 OpenFOAM 1912의 결과와 비교한다. 오래 걸려서 run.jl에 넣지 않는다.
# 쓰임: julia --project=. benchmarks/long_openfoam_tutorials.jl [cavity] [benard] [dam] [obstacle] [viscosity] [porous]   (인수가 없으면 모두, 약 15분)
# 기준은 튜토리얼의 칸을 2~4배로 나눈 OpenFOAM 풀이다. 튜토리얼 그대로의 거친 풀이와의 차이도 적는다.
using NuriFlow3D
using Printf
using Test

include("openfoam_tutorial_fixtures.jl")
using .OpenFOAMTutorialFixtures: read_cells, solve_tutorial, velocity_difference, liquid_difference, block_difference, liquid_front_x, oscillation

const SELECTED = isempty(ARGS) ? ["cavity", "benard", "dam", "obstacle", "viscosity", "porous"] : ARGS

# 뚜껑 양 끝에서는 뚜껑과 벽의 속도가 달라 해가 무한히 가파르다. 두 모서리에서 0.01 m 안은 빼고 잰다.
away_from_lid_corners(cell) = min(hypot(cell.x, cell.y - 0.1), hypot(cell.x - 0.1, cell.y - 0.1)) > 0.01

function compare_cavity()
    @testset "공동 (icoFoam cavity, cavityGrade, cavityClipped)" begin
        # 한계 3 %: 가는 OpenFOAM 풀이와의 속도 차이
        for (name, fine, coarse) in (("cavity", "cavity_x4", ("cavity", "cavity_graded")), ("cavity_clipped", "cavity_clipped_x4", ("cavity_clipped",)))
            simulation = solve_tutorial(name).simulation
            difference = velocity_difference(simulation, read_cells(fine); keep=away_from_lid_corners)
            @printf("OPENFOAM %s fine=%.4f", name, difference)
            for reference in coarse
                @printf(" %s=%.4f", reference, velocity_difference(simulation, read_cells(reference); keep=away_from_lid_corners))
            end
            println()
            @test difference <= 0.03
        end
    end
end

# 정상 해가 하나가 아니다: 처음 흔들림에 따라 소용돌이가 12개나 13개가 된다. OpenFOAM과 같은 12개가 되게 온도를 물결 모양으로 시작한다.
function twelve_rolls(cells_per_metre)
    grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / cells_per_metre, (9 * cells_per_metre, cells_per_metre, 2))
    insulated = SideHeat(:gradient, 0.0)
    start(x) = 301 - x[2] - 0.3 * sin(pi * x[2]) * cos(11 * pi * x[1] / 9)
    heat = BoxHeat(grid; diffusivity=1e-3, expansion=1e-3, reference_temperature=300.0, gravity=(0.0, -9.81, 0.0), initial_temperature=start,
                   lower=(insulated, SideHeat(:temperature, 301.0), insulated), upper=(insulated, SideHeat(:temperature, 300.0), insulated))
    wall, mirror = VelocityBC((0.0, 0.0, 0.0)), SlipBC()
    simulation = FlowSimulation(grid, DomainBoundaries((wall, wall, mirror), (wall, wall, mirror)); nu=1e-3,
                                reference_velocity=buoyant_speed(heat, grid), heat=heat)
    run_until_steady!(simulation; end_time=300.0, steady_tolerance=1e-5, check_every=50)
    return simulation
end

roll_count(speeds) = 1 + count(speeds[1:end-1] .* speeds[2:end] .< 0)

# 바닥의 평균 Nusselt 수: 벽과 칸 두 개를 지나는 2차식의 기울기 (Nuri의 `side_heat_flow`와 같은 식).
function floor_nusselt(cells)
    rows = sort(unique(cell.y for cell in cells))
    first_row = [cell.T for cell in cells if cell.y == rows[1]]
    second_row = [cell.T for cell in cells if cell.y == rows[2]]
    return sum(8 * 301 .- 9 .* first_row .+ second_row) / (6 * rows[1]) / length(first_row)
end

function middle_speeds(cells)
    middle = argmin(y -> abs(y - 0.5), unique(cell.y for cell in cells))
    return last.(sort([(cell.x, cell.U_y) for cell in cells if cell.y == middle]))
end

function compare_benard()
    @testset "Bénard 대류 (buoyantBoussinesqPimpleFoam BenardCells)" begin
        fine, coarse = read_cells("benard_cells_x3"), read_cells("benard_cells")
        fine_speeds, coarse_speeds = middle_speeds(fine), middle_speeds(coarse)
        @printf("OPENFOAM benard reference Nu fine=%.4f coarse=%.4f v_max %.5f %.5f rolls %d %d\n", floor_nusselt(fine), floor_nusselt(coarse),
                maximum(abs, fine_speeds), maximum(abs, coarse_speeds), roll_count(fine_speeds), roll_count(coarse_speeds))
        for (cells, limit) in ((16, 0.05), (32, 0.02))
            simulation = twelve_rolls(cells)
            nusselt = side_heat_flow(simulation, 2, :lower) / (1e-3 * 9 * 2 / cells)
            speeds = [velocity_at(simulation, (x, 0.5, 1 / cells))[2] for x in 0.01:0.02:9]
            @printf("OPENFOAM benard cells=%d Nu=%.4f v_max=%.5f rolls=%d\n", cells, nusselt, maximum(abs, speeds), roll_count(speeds))
            @test roll_count(speeds) == roll_count(fine_speeds)
            @test nusselt ≈ floor_nusselt(fine) rtol = limit
            @test maximum(abs, speeds) ≈ maximum(abs, fine_speeds) rtol = limit
        end
    end
end

function compare_dam()
    @testset "댐 붕괴 (interFoam damBreak)" begin
        # 한계: 물 자리의 차이 0.2초 8 %, 0.4초 20 %. 앞끝은 0.2초에 기준 격자의 두 칸 (4 mm) 안
        for (time, limit) in (("0.2", 0.08), ("0.4", 0.20))
            simulation = solve_tutorial("dam_break"; time=Dict{String, Any}("end_time" => parse(Float64, time))).simulation
            fine, coarse = read_cells("dam_break_x3_$(time)"), read_cells("dam_break_$(time)")
            difference = liquid_difference(simulation, fine)
            @printf("OPENFOAM dam t=%s fine=%.4f coarse=%.4f front nuri=%.4f fine=%.4f coarse=%.4f\n", time, difference,
                    liquid_difference(simulation, coarse), liquid_front_x(simulation), liquid_front_x(fine), liquid_front_x(coarse))
            @test difference <= limit
            if time == "0.2"
                @test abs(liquid_front_x(simulation) - liquid_front_x(fine)) <= 4e-3
            end
        end
    end
end

function compare_obstacle()
    @testset "장애물이 있는 댐 붕괴 (interFoam damBreakWithObstacle)" begin
        for (time, limit) in (("0.2", 0.05), ("0.4", 0.10))
            simulation = solve_tutorial("dam_break_with_obstacle"; time=Dict{String, Any}("end_time" => parse(Float64, time))).simulation
            difference = block_difference(simulation, read_cells("dam_break_with_obstacle_x2_$(time)"))
            coarse = block_difference(simulation, read_cells("dam_break_with_obstacle_$(time)"))
            @printf("OPENFOAM obstacle t=%s fine=%.4f coarse=%.4f\n", time, difference, coarse)
            @test difference <= limit
        end
    end
end

mean_of(value, cells) = sum(value, cells) / length(cells)

function compare_viscosity()
    @testset "변하는 점성 (nonNewtonianIcoFoam offsetCylinder)" begin
        # 점성이 0.01에서 10 m²/s까지 변한다. 시각 1초에 두 풀이 모두 거의 정상이다.
        simulation = solve_tutorial("offset_cylinder"; time=Dict{String, Any}("end_time" => 1.0)).simulation
        middle = simulation.grid.h
        outside(cell) = hypot(cell.x, cell.y) > 1.2
        for (name, judged) in (("offset_cylinder_x2", true), ("offset_cylinder", false))
            cells = read_cells(name)
            before = [cell for cell in cells if abs(cell.x + 2.5) < 0.4]
            after = [cell for cell in cells if abs(cell.x - 2.5) < 0.4]
            drop = mean_of(cell -> cell.p, before) - mean_of(cell -> cell.p, after)
            pressure(cell) = pressure_at(simulation, (cell.x, cell.y, middle))
            solved_drop = mean_of(pressure, before) - mean_of(pressure, after)
            difference = velocity_difference(simulation, cells; keep=outside)
            @printf("OPENFOAM viscosity %s velocity=%.4f pressure drop nuri=%.1f openfoam=%.1f\n", name, difference, solved_drop, drop)
            if judged
                @test difference <= 0.07
                @test solved_drop ≈ drop rtol = 0.15
            end
        end
    end
end

# 위아래로 대칭인 흐름이라 그대로 두면 소용돌이가 늦게 자란다. 처음 속도에 작은 흔들림을 넣는다.
function porous_wake(cells_per_metre; settle=100.0, end_time=150.0)
    grid = StaggeredGrid((-2.0, -2.0, 0.0), 1 / cells_per_metre, (8 * cells_per_metre, 4 * cells_per_metre, 2))
    zone = PorousZone((-0.5, -0.5, -1.0), (0.5, 0.5, 1.0), (1000.0, 1000.0, 1000.0))
    start(x) = (1.0, 0.05 * exp(-(x[1] - 1)^2 - x[2]^2), 0.0)
    simulation = FlowSimulation(grid, DomainBoundaries((VelocityBC((1.0, 0.0, 0.0)), SlipBC(), SlipBC()), (OutflowBC(), SlipBC(), SlipBC()));
                                nu=5e-3, porous_zones=[zone], initial_velocity=start, reference_velocity=1.0)
    times, speeds = Float64[], Float64[]
    total, duration = zero(simulation.u), 0.0
    while simulation.time < end_time
        step!(simulation)
        if simulation.time > settle
            push!(times, simulation.time)
            push!(speeds, velocity_at(simulation, (3.0, 0.0, 1 / cells_per_metre))[2])
            total .+= simulation.last_dt .* simulation.u
            duration += simulation.last_dt
        end
    end
    simulation.u .= total ./ duration
    return (simulation, oscillation(times, speeds)...)
end

function compare_porous()
    @testset "다공질 네모 뒤의 소용돌이 (pisoFoam porousBlockage)" begin
        average, frequency, amplitude = porous_wake(8)
        for (name, judged) in (("porous_blockage_x3", true), ("porous_blockage", false))
            history = read_cells(name * "_history")
            fine_frequency, fine_amplitude = oscillation([entry.time for entry in history], [entry.U_y for entry in history])
            difference = velocity_difference(average, read_cells(name))
            @printf("OPENFOAM porous %s mean velocity=%.4f frequency nuri=%.4f openfoam=%.4f amplitude nuri=%.3f openfoam=%.3f\n", name, difference,
                    frequency, fine_frequency, amplitude, fine_amplitude)
            if judged
                @test difference <= 0.05
                @test frequency ≈ fine_frequency rtol = 0.03
                @test amplitude ≈ fine_amplitude rtol = 0.12
            end
        end
    end
end

@testset "195. OpenFOAM 튜토리얼" begin
    if "cavity" in SELECTED
        compare_cavity()
    end
    if "benard" in SELECTED
        compare_benard()
    end
    if "dam" in SELECTED
        compare_dam()
    end
    if "obstacle" in SELECTED
        compare_obstacle()
    end
    if "viscosity" in SELECTED
        compare_viscosity()
    end
    if "porous" in SELECTED
        compare_porous()
    end
end
