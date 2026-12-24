# 195. OpenFOAM 튜토리얼을 Nuri로 풀어 OpenFOAM 1912의 결과와 비교한다. 오래 걸려서 run.jl에 넣지 않는다.
# 쓰임: julia --project=. benchmarks/long_openfoam_tutorials.jl [cavity] [benard] [dam] [obstacle] [waves] [sloshing] [capillary] [mixer] [floating] [flange] [shocks] [viscosity] [porous] [heater] [polymer]   (인수가 없으면 모두, 약 45분)
# 기준은 튜토리얼의 칸을 2~4배로 나눈 OpenFOAM 풀이다. 튜토리얼 그대로의 거친 풀이와의 차이도 적는다.
using NuriFlow3D
using NuriGeometry: signed_distance
using NuriHeat3D
using Printf
using Test

include("openfoam_tutorial_fixtures.jl")
using .OpenFOAMTutorialFixtures: read_cells, solve_flange, solve_tutorial, velocity_difference, liquid_difference, block_difference, liquid_front_x, oscillation, wave_shape, gas_difference, shock_tube_exact, waters_king, interpolate

const SELECTED = isempty(ARGS) ? ["cavity", "benard", "dam", "obstacle", "waves", "sloshing", "capillary", "mixer", "floating", "flange", "shocks", "viscosity", "porous", "heater", "polymer", "weir"] : ARGS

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

const WAVE_PLACES = [2.0, 5.0, 7.5, 10.0, 14.0]

function reference_waves(name, guess)
    rows = read_cells(name)
    levels = [[row[n + 1] for row in rows] for n in eachindex(WAVE_PLACES)]
    return wave_shape([row.time for row in rows], levels, WAVE_PLACES, 3.0, guess)
end

function compare_waves()
    @testset "규칙파 (interFoam waves stokesI, stokesII)" begin
        # 한계: 자리마다의 파도 높이 10 %, 파장 3 %
        for (name, guess) in (("waves_stokes_first", 7.0), ("waves_stokes_second", 5.8))
            recorder = solve_tutorial(name).history
            levels = [recorded_column(recorder, "x_$(x)_height_m") for x in WAVE_PLACES]
            heights, wavelength = wave_shape(recorded_column(recorder, "time_s"), levels, WAVE_PLACES, 3.0, guess)
            for (label, reference, limited) in (("fine", name * "_x2", true), ("coarse", name, false))
                reference_heights, reference_length = reference_waves(reference, guess)
                largest = maximum(abs.(heights ./ reference_heights .- 1))
                @printf("OPENFOAM %s %s mean height nuri=%.4f openfoam=%.4f largest difference=%.4f wavelength %.3f %.3f\n", name, label,
                        sum(heights) / 5, sum(reference_heights) / 5, largest, wavelength, reference_length)
                if limited
                    @test largest <= 0.10
                    @test wavelength ≈ reference_length rtol = 0.03
                end
            end
        end
    end
end

# 5초쯤 물이 천장에 부딪친다. 그 뒤의 튀는 물은 칸과 시간 간격에 따라 갈라지므로 그전까지만 판정한다.
const SLOSHING_JUDGED_TIME = 5.0

function compare_sloshing()
    @testset "흔들리는 수조 (interFoam sloshingTank2D)" begin
        recorder = solve_tutorial("sloshing_tank"; time=Dict("end_time" => SLOSHING_JUDGED_TIME)).history
        times = recorded_column(recorder, "time_s")
        across, height = recorded_column(recorder, "liquid_center_y_m"), recorded_column(recorder, "liquid_center_z_m")
        # 한계: 시간 간격을 줄인 OpenFOAM과 물 중심의 평균 차이 0.10 m. 중심은 옆으로 약 ±1.8 m 움직인다.
        for (name, judged) in (("sloshing_tank_x2_small_step", true), ("sloshing_tank_x2", false), ("sloshing_tank", false))
            rows = [row for row in read_cells(name) if row.time <= SLOSHING_JUDGED_TIME]
            mean_square(values, axis) = sqrt(sum((interpolate(times, values, row.time) - row[axis])^2 for row in rows) / length(rows))
            sideways, upward = mean_square(across, :y), mean_square(height, :z)
            @printf("OPENFOAM %s liquid center difference sideways=%.3f m upward=%.3f m\n", name, sideways, upward)
            if judged
                @test sideways <= 0.10
                @test upward <= 0.05
            end
        end
    end
end

# 두 판 사이 물기둥의 평균 높이 H: H Ḧ = g (H₀ − H) − 12 ν H Ḣ/w². 평형 높이 H₀ = 2 σ cos θ/(ρ g w)다.
# 아래 끝으로 들어오는 물의 운동량을 넣고, 마찰은 다 자란 층류의 값으로 본다.
function capillary_column(times; start=8e-3, tension=0.0707106, angle=45, density=1000.0, width=1e-3, viscosity=1e-6, gravity=9.81, step=1e-6)
    balance = 2 * tension * cosd(angle) / (density * gravity * width)
    level, speed, time, levels = start, 0.0, 0.0, Float64[]
    for target in times
        while time < target
            speed += step * (gravity * (balance - level) / level - 12 * viscosity * speed / width^2)
            level += step * speed
            time += step
        end
        push!(levels, level)
    end
    return levels, balance
end

function compare_capillary()
    @testset "모세관을 오르는 물 (interFoam capillaryRise)" begin
        recorder = solve_tutorial("capillary_rise").history
        times = recorded_column(recorder, "time_s")
        levels = recorded_column(recorder, "liquid_volume_m3") ./ (2e-4 * 1e-3)
        checked = 0.01:0.01:0.5
        exact, balance = capillary_column(checked)
        worst(values) = maximum(abs.(values .- exact)) / balance
        measured = [interpolate(times, levels, time) for time in checked]
        @printf("OPENFOAM capillary_rise nuri largest difference from theory=%.4f mean level after 0.3 s=%.3f mm balance=%.3f mm\n",
                worst(measured), 1e3 * sum(measured[30:end]) / 21, 1e3 * balance)
        # 한계: 이론 (지배 방정식을 너비로 평균한 식)과 평형 높이의 5 %
        @test worst(measured) <= 0.05
        for name in ("capillary_rise", "capillary_rise_coarse")
            rows = read_cells(name)
            # 기준 격자의 두께와 너비는 1 mm다.
            reference = [interpolate([row.time for row in rows], [row.volume / 1e-6 for row in rows], time) for time in checked]
            @printf("OPENFOAM %s openfoam largest difference from theory=%.4f mean level after 0.3 s=%.3f mm\n", name, worst(reference),
                    1e3 * sum(reference[30:end]) / 21)
        end
    end
end

function compare_floating()
    @testset "수조에 매인 뜬 몸 (interFoam floatingObject)" begin
        recorder = solve_tutorial("floating_object").history
        times = recorded_column(recorder, "time_s")
        places = recorded_column(recorder, "floating_position_y_m")
        # OpenFOAM은 회전 방향의 부호를 반대로 적는다.
        angles = -recorded_column(recorder, "floating_rotation_y_deg")
        # 한계: 난류 모형을 끈 가는 OpenFOAM과 2초까지 자리 8 mm, 기울기 1.2도. 몸은 약 26 mm, 7도 흔들린다.
        for (name, judged) in (("floating_object_laminar_x2", true), ("floating_object_laminar", false), ("floating_object_kepsilon", false))
            rows = [row for row in read_cells(name) if row.time <= 1.99]
            place = maximum(abs(interpolate(times, places, row.time) - row.y) for row in rows)
            angle = maximum(abs(interpolate(times, angles, row.time) - row.angle) for row in rows)
            @printf("OPENFOAM %s largest difference place=%.4f m angle=%.2f deg\n", name, place, angle)
            if judged
                @test place <= 0.008
                @test angle <= 1.2
            end
        end
    end
end

function compare_flange()
    @testset "플랜지의 비정상 열전도 (laplacianFoam flange)" begin
        # 한계: 가는 OpenFOAM과의 온도 차이 (제곱 평균)가 온도 범위 300 K의 3 %
        for time in ("0.5", "3")
            fine, coarse = read_cells("flange_fine_$(time)"), read_cells("flange_$(time)")
            temperatures = solve_flange(parse(Float64, time), [fine; coarse])
            difference(range, cells) = sqrt(sum(abs2, temperatures[range] .- [cell.T for cell in cells]) / length(cells)) / 300
            to_fine = difference(1:length(fine), fine)
            @printf("OPENFOAM flange t=%s fine=%.4f coarse=%.4f\n", time, to_fine, difference(length(fine) .+ (1:length(coarse)), coarse))
            @test to_fine <= 0.03
        end
    end
end

# 충격파 관의 밀도, 속도, 압력이 정확한 해와 다른 정도 (평균 절댓값). 왼쪽 밀도, 가운데 속도, 왼쪽 압력으로 나눈다.
function tube_errors(places, states, gas)
    left, right = (1e5 / (gas.gas_constant * 348.432), 1e5), (1e4 / (gas.gas_constant * 278.746), 1e4)
    middle_velocity = shock_tube_exact(left, right, gas.heat_capacity_ratio, 1.0)[2]
    exact = [shock_tube_exact(left, right, gas.heat_capacity_ratio, x / 0.007) for x in places]
    return ntuple(n -> sum(abs(state[n] - solution[n]) for (state, solution) in zip(states, exact)) / length(places) / (left[1], middle_velocity, 1e5)[n], 3)
end

function compare_shocks()
    @testset "충격파 관 (rhoCentralFoam shockTube)" begin
        simulation = solve_tutorial("shock_tube").simulation
        cells = read_cells("shock_tube")
        places = [cell.x for cell in cells]
        states = [gas_state_at(simulation, (x, 0.05, 0.05)) for x in places]
        nuri = tube_errors(places, [(state.density, state.velocity[1], state.pressure) for state in states], simulation.gas)
        openfoam = tube_errors(places, [(cell.rho, cell.U_x, cell.p) for cell in cells], simulation.gas)
        @printf("OPENFOAM shock_tube error to exact density nuri=%.4f openfoam=%.4f velocity %.4f %.4f pressure %.4f %.4f\n",
                nuri[1], openfoam[1], nuri[2], openfoam[2], nuri[3], openfoam[3])
        # 한계 1.5 %: 정확한 해와의 평균 차이
        @test maximum(nuri) <= 0.015
    end
    # 비스듬한 충격파의 θ-β-M 식에서 나온 압력. 점은 예제 파일의 report.probes와 같다.
    # 쐐기: Mach 5, 15°에서 4.7808. 반사: Mach 2.9, 10.94°에서 2.1395, 이어서 Mach 2.3781, 10.94°에서 4.1076.
    # 한계: 식과 2 %, 가는 OpenFOAM과의 밀도와 압력 차이는 아래의 값
    for (name, exact, limit) in (("oblique_shock", ["behind_first_shock" => 2.1395, "behind_second_shock" => 4.1076], 0.03),
                                 ("wedge", ["behind_shock" => 4.7808], 0.04), ("forward_step", Pair{String, Float64}[], 0.05))
        @testset "$(name) (rhoCentralFoam)" begin
            seconds = @elapsed result = solve_tutorial(name)
            fine, coarse = read_cells(name * "_x2"), read_cells(name)
            to_fine, to_coarse = gas_difference(result.simulation, fine), gas_difference(result.simulation, coarse)
            @printf("OPENFOAM %s density fine=%.4f coarse=%.4f pressure fine=%.4f coarse=%.4f wall=%.0fs\n", name,
                    to_fine.density, to_coarse.density, to_fine.pressure, to_coarse.pressure, seconds)
            @test to_fine.density <= limit
            @test to_fine.pressure <= limit
            report = Dict(result.report)
            for (probe, pressure) in exact
                @printf("OPENFOAM %s %s pressure nuri=%.4f exact=%.4f\n", name, probe, report[probe * "_pressure_Pa"], pressure)
                @test report[probe * "_pressure_Pa"] ≈ pressure rtol = 0.02
            end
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

const MIXER_BAND = 0.004

# 반지름 4 mm 띠마다 넓이, 도는 방향 속도의 합, 속력의 합 (몸 밖의 칸만).
function add_mixer_bands!(bands, simulation)
    moving = MovingShape(simulation.shape, simulation.motion, simulation.time)
    grid = simulation.grid
    for i in 2:(grid.dims[1] + 1), j in 2:(grid.dims[2] + 1)
        x, y, z = NuriFlow3D.cell_center(grid, CartesianIndex(i, j, 2))
        if min(signed_distance(moving, (x, y, z)), signed_distance(simulation.fixed.shape, (x, y, z))) < 0
            continue
        end
        velocity = velocity_at(simulation, (x, y, z))
        radius = hypot(x, y)
        band = floor(Int, radius / MIXER_BAND) + 1
        bands[band, 1] += 1
        bands[band, 2] += (x * velocity[2] - y * velocity[1]) / radius
        bands[band, 3] += hypot(velocity[1], velocity[2])
    end
    return bands
end

# 날개 뒤의 소용돌이는 두 OpenFOAM 풀이끼리도 같은 시각에 다른 자리에 있다. 그래서 1~5초의 평균을 비교한다.
# 차이는 칸 크기에 비례해 준다 (칸 2 mm에서 12 %, 1.625 mm에서 10 %).
function compare_mixer()
    @testset "도는 혼합기 (pimpleFoam mixerVesselAMI2D)" begin
        bands = zeros(25, 3)
        monitor(simulation, _) = simulation.time >= 1.0 && add_mixer_bands!(bands, simulation)
        elapsed = @elapsed result = solve_tutorial("mixer_vessel"; monitor=monitor)
        torque = Dict(result.report)["torque_N_m_mean"] / 0.00325   # 깊이 1 m마다
        for (name, limited) in (("mixer_vessel_x4", true), ("mixer_vessel_x2", false), ("mixer_vessel", false))
            profile = read_cells(name)
            areas = [bands[round(Int, row.radius / MIXER_BAND + 0.5), :] for row in profile]
            differences = map(((2, :around), (3, :speed))) do (column, key)
                reference = [row[key] for row in profile]
                found = [area[column] / area[1] for area in areas]
                sqrt(sum(row.radius * d^2 for (row, d) in zip(profile, found .- reference)) / sum(row.radius * r^2 for (row, r) in zip(profile, reference)))
            end
            history = [row for row in read_cells(name * "_history") if row.time >= 1]
            reference_torque = sum(row.torque for row in history) / length(history)
            @printf("OPENFOAM %s around=%.4f speed=%.4f torque nuri=%.4g openfoam=%.4g wall=%.0fs\n", name, differences..., torque, reference_torque, elapsed)
            if limited
                @test maximum(differences) <= 0.10
            end
        end
    end
end

const HEATER_ZONES = ["water", "air", "heater", "left_solid", "right_solid"]   # 기준 CSV의 영역 번호 차례
const HEATER_COLUMNS = (:bottomWater, :topAir, :heater, :leftSolid, :rightSolid)

# 같은 칸 (5 mm)끼리 비교한다. 온도 차이는 히터의 온도 차이 200 K로, 속도 차이는 기준 속도의 제곱 평균으로 나눈다.
function compare_heater()
    @testset "물, 공기, 고체의 열전달 (chtMultiRegionFoam multiRegionHeater)" begin
        elapsed = @elapsed result = solve_tutorial("multi_region_heater")
        flow, history = result.simulation, result.history
        for (name, limited) in (("multi_region_heater_5mm", true), ("multi_region_heater_5mm_linear", false), ("multi_region_heater", false))
            rows = read_cells(name * "_history")
            largest = 0.0
            for row in rows, (n, column) in enumerate(HEATER_COLUMNS)
                largest = max(largest, abs(interpolate(history.times, history.temperatures[n, :], row.time) - row[column]))
            end
            @printf("OPENFOAM %s largest mean temperature difference %.3f K, at %.0f s:", name, largest, rows[end].time)
            for (n, column) in enumerate(HEATER_COLUMNS)
                @printf(" %s %.2f/%.2f", HEATER_ZONES[n], history.temperatures[n, end], rows[end][column])
            end
            println()
            if limited
                @test largest <= 1.0
            end
        end
        cells = read_cells("multi_region_heater_5mm")
        for (number, name) in enumerate(HEATER_ZONES)
            inside = [cell for cell in cells if cell.region == number]
            places = [NuriFlow3D.cell_of_point(flow.grid, (cell.x, cell.y, cell.z)) for cell in inside]
            @test all(place -> flow.zone[place] == number, places)
            difference = [flow.temperature[place] - cell.T for (place, cell) in zip(places, inside)]
            deviation = sqrt(sum(abs2, difference) / length(inside))
            @printf("OPENFOAM multi_region_heater_5mm %s temperature rms %.3f K max %.2f K", name, deviation, maximum(abs, difference))
            @test deviation <= 0.02 * 200
            if NuriFlow3D.is_fluid(flow.materials[number])
                change = sum(sum(abs2, NuriFlow3D.cell_velocity(flow, place) .- (cell.U_x, cell.U_y, cell.U_z)) for (place, cell) in zip(places, inside))
                velocity = sqrt(change / sum(cell.U_x^2 + cell.U_y^2 + cell.U_z^2 for cell in inside))
                @printf(" velocity %.4f", velocity)
                @test velocity <= 0.15
            end
            println()
        end
        @printf("OPENFOAM multi_region_heater wall=%.0fs\n", elapsed)
    end
end

# 기준은 정확한 식이다. 식의 값은 재는 칸의 중심 (가운데에서 반 칸)에서 구한다.
function compare_polymer()
    @testset "갑자기 민 점탄성 유체 (pimpleFoam planarPoiseuille)" begin
        cells = 32
        center_speed(time, distance) = waters_king(time, distance; acceleration=5.0, half_width=1.0, solvent=0.1, polymer=1.0, relaxation=5.0)
        times, speeds = Float64[], Float64[]
        function monitor(simulation, _)
            push!(times, simulation.time)
            push!(speeds, simulation.u[3, cells + 1, 2, 1])
        end
        elapsed = @elapsed solve_tutorial("planar_poiseuille"; monitor=monitor)
        exact = center_speed.(times, 0.5 / cells)
        largest = maximum(abs, speeds .- exact) / maximum(exact)
        rows = read_cells("planar_poiseuille")
        reference = maximum(abs(row.U - center_speed(row.time, row.distance)) for row in rows) / maximum(exact)
        @printf("OPENFOAM planar_poiseuille largest error to exact nuri=%.5f openfoam=%.5f peak %.4f/%.4f wall=%.0fs\n", largest, reference, maximum(speeds), maximum(exact), elapsed)
        @test largest <= 0.005
    end
end

# 한계는 결과를 보기 전에 정했다: 둑 앞과 둑 위의 물 깊이는 5 %.
function compare_weir()
    @testset "둑을 넘는 물 (interFoam weirOverflow)" begin
        # 30초부터는 흐름이 고르다. 둑 위의 수면이 조금 흔들려서 30~40초의 평균을 비교한다.
        elapsed = @elapsed recorder = solve_tutorial("weir_overflow"; time=Dict("end_time" => 40.0)).history
        late = findall(>=(30.0), recorded_column(recorder, "time_s"))
        average(name) = sum(recorded_column(recorder, name)[late]) / length(late)
        for (name, start) in (("weir_overflow_x2", 30), ("weir_overflow", 50))
            rows = [row for row in read_cells(name) if row.time >= start]
            upstream, crest = [sum(row[place] for row in rows) / length(rows) for place in (:upstream, :crest)]
            depths = (average("upstream_height_m"), average("crest_height_m"))
            @printf("OPENFOAM %s upstream %.2f/%.2f m, crest %.2f/%.2f m wall=%.0fs\n", name, depths[1], upstream, depths[2], crest, elapsed)
            if name == "weir_overflow_x2"
                @test depths[1] ≈ upstream rtol = 0.05
                @test depths[2] ≈ crest rtol = 0.05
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
    if "waves" in SELECTED
        compare_waves()
    end
    if "sloshing" in SELECTED
        compare_sloshing()
    end
    if "capillary" in SELECTED
        compare_capillary()
    end
    if "mixer" in SELECTED
        compare_mixer()
    end
    if "floating" in SELECTED
        compare_floating()
    end
    if "flange" in SELECTED
        compare_flange()
    end
    if "shocks" in SELECTED
        compare_shocks()
    end
    if "viscosity" in SELECTED
        compare_viscosity()
    end
    if "porous" in SELECTED
        compare_porous()
    end
    if "heater" in SELECTED
        compare_heater()
    end
    if "polymer" in SELECTED
        compare_polymer()
    end
    if "weir" in SELECTED
        compare_weir()
    end
end
