# 195i. 날개 둘레의 흐름 (simpleFoam airFoil2D)과 날개가 도는 혼합기 (simpleFoam mixerVessel2D)를 OpenFOAM 1912의 결과와 비교한다.
# 오래 걸려서 run.jl에 넣지 않는다. 쓰임: julia -t 2 --project=. benchmarks/long_openfoam_aerodynamic.jl [airfoil] [mixer]   (인수가 없으면 모두)
# 기준은 Nuri와 같은 난류 모형을 쓴 OpenFOAM 풀이다. 만드는 명령: benchmarks/openfoam/aerodynamic_tutorials.sh
# 한계는 결과를 보기 전에 정했다: 양력 5 %, 압력 계수의 제곱 평균 차이 0.1, 혼합기의 토크 10 %, 평균 회전 속도 날개 끝 속도의 5 %.
module AerodynamicTutorialBenchmark

using NuriFlow3D
using Printf
using Test

include("openfoam_tutorial_fixtures.jl")
using .OpenFOAMTutorialFixtures: read_cells, solve_tutorial

# 날개는 불합격이다 (칸 32개: 양력 −1.7 %, 벽 압력 0.129. 칸 64개: 양력 +5.6 %, 벽 압력 0.049). 보고서 195i.
const CHORD = 35.05
# OpenFOAM은 유입을 기울이고, Nuri의 형상은 날개를 그만큼 돌렸다.
const WIND = (25.75, 3.62)
const TIP_SPEED = 104.72 * 0.05
# 기준 풀이에서 날개와 방해판 사이의 원을 지나는 각운동량 (N·m, 두께 1 m와 밀도 1 kg/m³당). mixer_profile.py가 적는다.
const MIXER_TORQUE = 0.00565

thickness(simulation) = simulation.grid.h * simulation.grid.dims[3]
middle_z(simulation) = simulation.grid.origin[3] + thickness(simulation) / 2

# 바람의 방향이 x가 되게 돌린 벡터
turned(x, y) = (x * WIND[1] + y * WIND[2], -x * WIND[2] + y * WIND[1]) ./ hypot(WIND...)

# 날개를 둘러싼 상자를 지나는 운동량으로 잰 양력과 저항 계수. 앞끝이 칸보다 가늘어 벽의 압력을 모은 힘 (`wall_lift`, `wall_drag`)은 많이 틀린다.
function airfoil_coefficients(simulation)
    lower, upper = simulation.grid.origin[3], simulation.grid.origin[3] + thickness(simulation)
    force = enclosed_force(simulation, (-CHORD, -CHORD, lower), (CHORD, CHORD, upper), "airfoil")
    wall = wall_force(simulation, WallForceSampler(simulation))
    scale = simulation.density * sum(abs2, WIND) / 2 * CHORD * thickness(simulation)
    return (lift=force[2] / scale, drag=force[1] / scale, wall_lift=wall.pressure[2] / scale, wall_drag=(wall.pressure[1] + wall.friction[1]) / scale)
end

# 오래 걸리므로 500단계마다 계수를 적는다. 양력이 멈췄는지도 이것으로 본다.
function print_progress(simulation, residual)
    if simulation.steps % 500 == 0
        coefficients = airfoil_coefficients(simulation)
        @printf("  t=%.2f s, step %d, change rate %.1e, lift %.4f, drag %.4f\n", simulation.time, simulation.steps, residual, coefficients.lift, coefficients.drag)
        flush(stdout)
    end
end

function compare_airfoil()
    @testset "날개 둘레의 흐름 (simpleFoam airFoil2D)" begin
        # 칸 64개를 멈춘 유체에서 풀면 처음 생긴 소용돌이가 떠내려갈 때까지 너무 오래 걸린다. 그래서 칸 32개의 답에서 시작한다.
        elapsed = @elapsed begin
            coarse = solve_tutorial("airfoil"; monitor=print_progress)
            result = solve_tutorial("airfoil_fine"; monitor=print_progress, initial_field=coarse.simulation, time=Dict("end_time" => 16.0))
        end
        simulation = result.simulation
        dynamic = sum(abs2, WIND) / 2
        faces = read_cells("airfoil")
        reference_drag, reference_lift = turned(sum(face.p * face.area_x + face.friction_x for face in faces),
                                                sum(face.p * face.area_y + face.friction_y for face in faces)) ./ (dynamic * CHORD * 0.05)
        (; lift, drag, wall_lift, wall_drag) = airfoil_coefficients(simulation)
        total, squares = 0.0, 0.0
        for face in faces
            area = hypot(face.area_x, face.area_y)
            # 벽에서 반 칸 떨어진 유체의 압력
            place = turned(face.x, face.y) .- turned(face.area_x, face.area_y) ./ area .* (simulation.grid.h / 2)
            difference = (pressure_at(simulation, (place..., middle_z(simulation))) - face.p) / dynamic
            total += area
            squares += area * difference^2
        end
        @printf("OPENFOAM airfoil steady=%s lift=%.4f reference=%.4f drag=%.4f reference=%.4f pressure_difference=%.4f wall_lift=%.4f wall_drag=%.4f seconds=%.0f\n",
                result.run_status.steady, lift, reference_lift, drag, reference_drag, sqrt(squares / total), wall_lift, wall_drag, elapsed)
        @test abs(lift / reference_lift - 1) <= 0.05
        @test sqrt(squares / total) <= 0.1
    end
end

# 반지름 `radius`인 원에서 평균한 회전 속도. 날개와 방해판 속의 점은 뺀다.
function mean_swirl(simulation, radius)
    total, count = 0.0, 0
    for degrees in 0.25:0.5:359.75
        from_blade = abs(mod(degrees + 45, 90) - 45)
        from_baffle = abs(mod(degrees, 90) - 45)
        if (radius < 0.05 && from_blade < 2) || (radius > 0.07 && from_baffle < 1)
            continue
        end
        velocity = velocity_at(simulation, (radius * cosd(degrees), radius * sind(degrees), middle_z(simulation)))
        total += velocity[2] * cosd(degrees) - velocity[1] * sind(degrees)
        count += 1
    end
    return total / count
end

# 반지름 `radius`인 원을 지나 바깥으로 나가는 각운동량: ∮ (u_r u_θ − (ν + ν_t) r ∂(u_θ/r)/∂r) r² dθ. 정상 흐름에서는 날개가 유체에 주는 토크와 같다.
function passing_torque(simulation, radius)
    grid, step = simulation.grid, simulation.grid.h
    total, count = 0.0, 720
    for degrees in range(0.25; step=360 / count, length=count)
        direction = (cosd(degrees), sind(degrees))
        at(distance) = begin
            velocity = velocity_at(simulation, (distance .* direction..., middle_z(simulation)))
            (velocity[1] * direction[1] + velocity[2] * direction[2], velocity[2] * direction[1] - velocity[1] * direction[2])
        end
        cell = CartesianIndex(ntuple(a -> a == 3 ? 2 : floor(Int, (radius * direction[a] - grid.origin[a]) / grid.h) + 2, 3))
        slope = (at(radius + step)[2] / (radius + step) - at(radius - step)[2] / (radius - step)) / (2 * step)
        radial, swirl = at(radius)
        total += radial * swirl - (simulation.nu + simulation.turbulence.eddy_viscosity[cell]) * radius * slope
    end
    return total / count * 2 * pi * radius^2
end

function compare_mixer()
    @testset "도는 영역의 혼합기 (simpleFoam mixerVessel2D)" begin
        elapsed = @elapsed result = solve_tutorial("mixer_blades")
        simulation = result.simulation
        torque = sum(radius -> passing_torque(simulation, radius), 0.055:0.001:0.065) / 11
        # 벽에서 두 칸 안은 뺀다.
        rings = [ring for ring in read_cells("mixer_blades") if 0.022 < ring.radius < 0.098]
        difference = sum(abs(mean_swirl(simulation, ring.radius) - ring.swirl) for ring in rings) / length(rings) / TIP_SPEED
        @printf("OPENFOAM mixer steady=%s torque=%.4f swirl=%.4f seconds=%.0f\n", result.run_status.steady, torque / MIXER_TORQUE - 1, difference, elapsed)
        @test abs(torque / MIXER_TORQUE - 1) <= 0.10
        @test difference <= 0.05
    end
end

chosen = isempty(ARGS) ? ["airfoil", "mixer"] : ARGS

@testset "195i. 날개와 혼합기" begin
    if "airfoil" in chosen
        compare_airfoil()
    end
    if "mixer" in chosen
        compare_mixer()
    end
end

end
