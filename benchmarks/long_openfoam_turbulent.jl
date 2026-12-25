# 137c. 난류가 필요한 OpenFOAM 튜토리얼을 Nuri로 풀어 OpenFOAM 1912의 결과와 비교한다. 오래 걸려서 run.jl에 넣지 않는다.
# 쓰임: julia -t 2 --project=. benchmarks/long_openfoam_turbulent.jl [pitz] [start] [cavity] [junction] [step] [plate] [elbow]   (인수가 없으면 plate를 뺀 모두)
# plate는 마찰은 맞지만 정상 판정이 불합격이다 (보고서 137i). 약 한 시간 걸린다.
# 기준은 같은 난류 모형 (realizableKE)을 쓰고 칸을 더 가늘게 나눈 OpenFOAM 풀이다. 만드는 명령: benchmarks/openfoam/turbulent_tutorials.sh
# step과 plate의 기준은 튜토리얼의 난류 모형 (kOmegaSST) 그대로 벽까지 푼 OpenFOAM이다. 만드는 명령: benchmarks/openfoam/boundary_layer_tutorials.sh
# elbow는 같은 2D 관로지만 층류다. 기준은 칸을 방향마다 8배로 나눈 OpenFOAM이다. 만드는 명령: benchmarks/openfoam/elbow.sh
# 한계는 결과를 보기 전에 정했다: 속도 차이의 평균은 들어오는 (뚜껑의) 속도의 5 %, 길이와 압력과 유량은 10 %.
module TurbulentTutorialBenchmark

using NuriFlow3D
using Printf
using Test

include("openfoam_tutorial_fixtures.jl")
using TOML
using .OpenFOAMTutorialFixtures: ROOT, read_cells, solve_tutorial

const STEP_HEIGHT = 0.0254
# TJunction의 관마다의 평균 속도 (m/s). 1 mm 칸의 OpenFOAM 풀이다.
const JUNCTION_SPEEDS = (inlet=6.905, outlet1=2.722, outlet2=4.182)

average(values) = sum(values) / length(values)
middle_z(simulation) = simulation.grid.origin[3] + simulation.grid.h / 2

# 기준 칸의 자리에서 잰 속도 차이의 평균 (m/s)
mean_velocity_difference(simulation, cells) = average(map(cells) do cell
    velocity = velocity_at(simulation, (cell.x, cell.y, middle_z(simulation)))
    hypot(velocity[1] - cell.U_x, velocity[2] - cell.U_y)
end)

# 계단 뒤에서 흐름이 바닥에 다시 붙는 자리 / 계단 높이. 바닥 위 약 2.2 mm의 속도가 앞으로 흐르기 시작하는 곳이다.
function reattachment(places, speeds, step_height=STEP_HEIGHT)
    turn = findfirst(n -> speeds[n] < 0 <= speeds[n + 1], eachindex(speeds)[1:end-1])
    share = speeds[turn] / (speeds[turn] - speeds[turn + 1])
    return (places[turn] + share * (places[turn + 1] - places[turn])) / step_height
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

# 멈춘 공기가 흐르기 시작한다 (pimpleFoam pitzDaily). 한계는 0.3초까지의 결과를 보기 전에 정했다: 0.03초의 속도와 0.1~0.3초의 평균 속도가 5 % 안.
# 0.06초에는 떠내려가는 소용돌이들의 자리가 조금 달라 차이가 가장 크다. 한계를 정한 값이 아니므로 적기만 한다 (보고서 137e).
function compare_start()
    @testset "흐르기 시작하는 계단 뒤의 흐름 (pimpleFoam pitzDaily)" begin
        elapsed = @elapsed result = solve_tutorial("pitz_daily_start")
        simulation, cells, times = result.simulation, read_cells("pitz_daily_start"), result.history.frames
        speeds = NuriFlow3D.each_frame(shown -> [velocity_at(shown, (cell.x, cell.y, middle_z(shown))) for cell in cells], simulation, result.history)
        difference(found, name) = average(hypot(u[1] - cell[Symbol(name, "_x")], u[2] - cell[Symbol(name, "_y")]) for (u, cell) in zip(found, cells)) / 10
        at(time) = speeds[argmin(n -> abs(times[n].time_s - time), eachindex(times))]
        settling = [speed for (frame, speed) in zip(times, speeds) if frame.time_s > 0.0999]
        mean_speed = [ntuple(a -> average(speed[n][a] for speed in settling), 3) for n in eachindex(cells)]
        early, middle, last_one, mean_one = difference(at(0.03), "early"), difference(at(0.06), "middle"), difference(at(0.3), "last"), difference(mean_speed, "mean")
        @printf("OPENFOAM start t0.03=%.4f t0.06=%.4f t0.3=%.4f mean=%.4f seconds=%.0f\n", early, middle, last_one, mean_one, elapsed)
        @test abs(simulation.time - 0.3) < 1e-6
        @test early <= 0.05
        @test mean_one <= 0.05
        @test last_one <= 0.05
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
        elapsed = @elapsed result = solve_tutorial("t_junction")
        speeds = [abs(port_flow_rate(result.simulation, number)) / result.simulation.region.ports[number].area_m2 for number in 1:3]
        errors = speeds ./ collect(JUNCTION_SPEEDS) .- 1
        @printf("OPENFOAM junction steady=%s inlet=%.4f outlet1=%.4f outlet2=%.4f seconds=%.0f\n", result.run_status.steady, errors..., elapsed)
        @test all(error -> abs(error) <= 0.10, errors)
    end
end

# backwardFacingStep2D. 다시 붙는 자리는 실험 (Driver와 Seegmiller 1985, 6.26 ± 0.1 H), 속도는 튜토리얼 그대로의 OpenFOAM (kOmegaSST, 벽까지 푸는 격자)과 비교한다.
const BACKWARD_STEP_HEIGHT = 0.0127
const MEASURED_REATTACHMENT = 6.26

function compare_step()
    @testset "뒤로 꺼진 계단 (simpleFoam backwardFacingStep2D)" begin
        elapsed = @elapsed result = solve_tutorial("backward_step")
        simulation = result.simulation
        difference = mean_velocity_difference(simulation, read_cells("backward_step")) / 44.2
        # 바닥 옆 칸의 가운데에서 잰다.
        places = collect(range(1.0, 12.0; step=0.05)) .* BACKWARD_STEP_HEIGHT
        speeds = [velocity_at(simulation, (x, simulation.grid.h / 2, middle_z(simulation)))[1] for x in places]
        length_ratio = reattachment(places, speeds, BACKWARD_STEP_HEIGHT) / MEASURED_REATTACHMENT
        @printf("OPENFOAM step steady=%s velocity=%.4f reattachment=%.4f seconds=%.0f\n", result.run_status.steady, difference, length_ratio - 1, elapsed)
        @test result.run_status.steady
        @test difference <= 0.05
        @test abs(length_ratio - 1) <= 0.10
    end
end

# 앞 끝에서 0.2 m (Re 100만)부터 1.9 m까지, 평판의 마찰 계수와 기준의 차이. 한계는 가장 큰 차이에 준다.
function friction_differences(simulation, reference)
    dynamic = 69.4^2 / 2
    return [NuriFlow3D.turbulent_wall_stress(simulation, (x, 0.0, middle_z(simulation)), (0.0, -1.0, 0.0))[1] / dynamic / friction - 1
            for (; x, friction) in reference if 0.2 < x < 1.9]
end

# turbulentFlatPlate. 벽까지 푸는 OpenFOAM (kOmegaSST)을 튜토리얼보다 방향마다 2배 가늘게 나눈 풀이와 비교한다. 튜토리얼 격자의 마찰은 2.5 % 작다.
# 0.2 m에서 경계층은 4 mm다. 칸 2.5 mm에서는 벽 법칙이 읽는 점이 그 밖에 있으므로, 예제의 답에서 시작해 칸 1.25 mm로 다시 푼다.
# 칸 2.5 mm와 1.25 mm로 푸는 시간 (s). 바람은 0.03초에 평판을 지난다. 둘째 풀이에서 0.016초 뒤에는 마찰이 0.3 % 안에서만 변한다.
const PLATE_TIMES = (0.06, 0.02)
function compare_plate()
    @testset "평판 (simpleFoam turbulentFlatPlate)" begin
        params = TOML.parsefile(joinpath(ROOT, "examples", "openfoam_tutorials", "flat_plate.toml"))
        elapsed = @elapsed begin
            coarse = solve_tutorial("flat_plate"; time=Dict("end_time" => PLATE_TIMES[1]))
            params["geometry"]["step"] = "examples/openfoam_tutorials/shapes/flat_plate_thin.step"
            params["grid"]["cell_size"] = 0.00125
            plan = NuriFlow3D.plan_internal_flow(params; base_directory=ROOT)
            simulation = InternalFlowSimulation(plan.region, 0.00125; turbulence=true, turbulence_intensity=plan.turbulence.intensity,
                                                turbulence_length=plan.turbulence.mixing_length, shear_stress_turbulence=true, nu=plan.nu, density=plan.density,
                                                scheme=plan.scheme, cfl=min(Float64(plan.cfl), 1.0), reference_velocity=plan.reference_velocity, reference_length=plan.length_scale)
            start_from!(simulation, coarse.simulation)
            status = run_until_steady!(simulation; end_time=PLATE_TIMES[2], cfl=Float64(plan.cfl))
        end
        differences, tutorial = friction_differences(simulation, read_cells("flat_plate_friction_x2")), friction_differences(simulation, read_cells("flat_plate_friction"))
        @printf("OPENFOAM plate steady=%s friction=%.4f to %.4f (tutorial grid %.4f to %.4f) seconds=%.0f\n", status.steady, extrema(differences)..., extrema(tutorial)..., elapsed)
        @test status.steady
        @test maximum(abs, differences) <= 0.10
        @testset "튜토리얼의 격자" begin   # 한계를 조금 넘는다 (+11 %)
            @test maximum(abs, tutorial) <= 0.10
        end
    end
end

# 층류 (icoFoam elbow). 멈춘 유체가 흐르기 시작한 뒤 10초의 속도를 비교한다. 한계는 넓은 입구 속도 (1 m/s)의 5 %다.
function compare_elbow()
    @testset "입구가 두 개인 굽은 관 (icoFoam elbow)" begin
        elapsed = @elapsed result = solve_tutorial("elbow")
        difference = mean_velocity_difference(result.simulation, read_cells("elbow_x8"))
        @printf("OPENFOAM elbow time=%.3f velocity=%.4f seconds=%.0f\n", result.simulation.time, difference, elapsed)
        @test abs(result.simulation.time - 10) < 1e-6
        @test difference <= 0.05
    end
end

chosen = isempty(ARGS) ? ["pitz", "start", "cavity", "junction", "step", "elbow"] : ARGS

@testset "137c. 난류가 필요한 OpenFOAM 튜토리얼" begin
    if "pitz" in chosen
        compare_pitz()
    end
    if "start" in chosen
        compare_start()
    end
    if "cavity" in chosen
        compare_cavity()
    end
    if "junction" in chosen
        compare_junction()
    end
    if "step" in chosen
        compare_step()
    end
    if "plate" in chosen
        compare_plate()
    end
    if "elbow" in chosen
        compare_elbow()
    end
end

end
