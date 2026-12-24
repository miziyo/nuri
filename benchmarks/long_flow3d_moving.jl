# 움직이는 몸 (작업 106) 검증. 오래 걸리므로 benchmarks/run.jl에 들어가지 않는다.
# 쓰임: julia -t 4 --project=. benchmarks/long_flow3d_moving.jl [sphere|rotation|all] [D/h ...]
#
# 1. 진동하는 구 (examples/flow3d/oscillating_sphere.toml): 정지 유체 속 작은 진폭 진동, 비정상 Stokes 해석해
#    (Landau·Lifshitz, 유체역학 §24 문제 5): F = −6π μ R (1 + R/δ) U − (3π R² ρ δ + (2/3) π ρ R³) dU/dt, δ = √(2ν/ω).
#    힘 기록의 마지막 한 주기를 F ≈ a U + b dU/dt + c로 최소제곱 맞춘다. a (저항), b (부가 질량 + Basset)를 해석해와 비교한다.
#    판정: 가장 가는 격자에서 a, b 모두 5% 안. 격자 3개로 관측 차수를 낸다.
#    해석해는 무한 영역 값이다. 6R 거리의 미끄럼 벽 상자가 부가 질량을 약 (R/3)³ 수준 (0.5%) 바꾼다.
# 2. 공 모양 통 안에서 도는 구: Stokes 모멘트 M = −8π μ a³ Ω / (1 − (a/R₀)³), a = 0.5 m, R₀ = 1 m (Re = Ω a²/ν = 0.25).
#    판정: D/h = 12와 16을 칸 크기 0으로 늘인 값이 5% 안, D/h = 16이 10% 안.
module Flow3DMovingBenchmark

using NuriCore
using NuriGeometry
using NuriFlow3D
using Printf
using Test
using TOML

const ROOT = dirname(@__DIR__)
const SPHERE_CASE = joinpath(ROOT, "examples", "flow3d", "oscillating_sphere.toml")

which = isempty(ARGS) ? "all" : ARGS[1]
resolutions = length(ARGS) >= 2 ? parse.(Int, ARGS[2:end]) : [8, 12, 16]

# 최소제곱: F(t) ≈ a U(t) + b U̇(t) + c (정규 방정식)
function fit_force(times, forces, motion, start_time)
    rows = Vector{Vector{Float64}}()
    values = Float64[]
    for n in eachindex(times)
        if times[n] < start_time
            continue
        end
        velocity = body_translation_velocity(motion, times[n])[1]
        acceleration = body_acceleration(motion, times[n])[1]
        push!(rows, [velocity, acceleration, 1.0])
        push!(values, forces[n][1])
    end
    matrix = reduce(vcat, permutedims.(rows))
    return matrix \ values
end

if which == "sphere" || which == "all"
    @testset "106. 진동하는 구 (비정상 Stokes)" begin
        results = []
        for cells_across in resolutions
            params = TOML.parsefile(SPHERE_CASE)
            params["grid"]["cell_size"] = 1.0 / cells_across
            nu = params["fluid"]["viscosity"]
            radius = 0.5
            omega = 2 * pi * params["motion"]["frequency_hz"]
            delta = sqrt(2 * nu / omega)
            mu = nu * params["fluid"]["density"]
            rho = params["fluid"]["density"]
            exact_resistance = -6 * pi * mu * radius * (1 + radius / delta)
            exact_inertia = -(3 * pi * radius^2 * rho * delta + 2 / 3 * pi * rho * radius^3)
            monitor(simulation, residual) = simulation.steps % 500 == 0 && (@printf("  D/h=%d t=%.3f steps=%d\n", cells_across, simulation.time, simulation.steps); flush(stdout))
            elapsed = @elapsed result = run_flow3d(params; monitor=monitor)
            motion = result.simulation.motion
            end_time = params["time"]["end_time"]
            resistance, inertia, offset = fit_force(result.history.times, result.history.forces, motion, end_time - 1.0)
            @printf("FLOW3D sphere D/h=%d resistance=%.5f (exact %.5f, %+.2f%%) inertia=%.5f (exact %.5f, %+.2f%%) offset=%.2e wall=%.0fs\n",
                cells_across, resistance, exact_resistance, 100 * (resistance / exact_resistance - 1),
                inertia, exact_inertia, 100 * (inertia / exact_inertia - 1), offset, elapsed)
            flush(stdout)
            push!(results, (cells_across, resistance / exact_resistance - 1, inertia / exact_inertia - 1))
        end
        finest = results[end]
        @test abs(finest[2]) < 0.05
        @test abs(finest[3]) < 0.05
        if length(results) >= 3
            # 관측 차수 (격자 비 r이 일정하지 않으면 두 쌍의 비로 근사): 오차 e ∝ h^p
            for column in (2, 3)
                e1, e2, e3 = abs(results[end - 2][column]), abs(results[end - 1][column]), abs(results[end][column])
                p12 = log(e1 / e2) / log(results[end - 1][1] / results[end - 2][1])
                p23 = log(e2 / e3) / log(results[end][1] / results[end - 1][1])
                @printf("FLOW3D sphere observed order (column %d): %.2f, %.2f\n", column, p12, p23)
            end
        end
    end
end

# 멈춘 공 모양 통 (반지름 R₀) 안에서 도는 구 (반지름 a): Stokes 흐름의 정확한 모멘트 −8π ν a³ Ω / (1 − (a/R₀)³).
# 처음에는 미끄럼 벽 상자를 이 식과 견주었다. 미끄럼 벽은 통처럼 흐름을 잡지 않으므로 기준이 틀렸다.
function rotating_sphere_torque(cells_across)
    radius, tank_radius, half_width = 0.5, 1.0, 1.25
    h = 2 * radius / cells_across
    cells = 2 * ceil(Int, half_width / h)
    corner = -cells * h / 2
    grid = StaggeredGrid((corner, corner, corner), h, (cells, cells, cells))
    motion = RigidMotion(; center=(0.0, 0.0, 0.0), angular_velocity=(0.0, 0.0, 1.0))
    wall = VelocityBC((0.0, 0.0, 0.0))
    tank = ShapeDifference(Box((0.0, 0.0, 0.0), (4.0, 4.0, 4.0)), Sphere((0.0, 0.0, 0.0), tank_radius))
    simulation = FlowSimulation(grid, DomainBoundaries((wall, wall, wall), (wall, wall, wall)); nu=1.0, shape=Sphere((0.0, 0.0, 0.0), radius),
                                motion=motion, fixed_shape=tank, reference_velocity=radius, scheme=CentralScheme())
    run_transient!(simulation; end_time=0.25)
    return body_torque(simulation) / (-8 * pi * radius^3 / (1 - (radius / tank_radius)^3))
end

if which == "rotation" || which == "all"
    @testset "106. 공 모양 통 안에서 도는 구 (Stokes 모멘트)" begin
        ratios = map((8, 12, 16)) do cells_across
            elapsed = @elapsed ratio = rotating_sphere_torque(cells_across)
            @printf("FLOW3D rotation D/h=%d torque/exact=%.4f wall=%.0fs\n", cells_across, ratio, elapsed)
            flush(stdout)
            ratio
        end
        # 오차는 칸 크기에 비례한다. 마지막 두 격자를 칸 크기 0으로 늘인 값을 판정한다.
        limit = ratios[3] + (ratios[3] - ratios[2]) * 12 / (16 - 12)
        @printf("FLOW3D rotation torque/exact extrapolated to h=0: %.4f\n", limit)
        @test abs(limit - 1) < 0.05
        @test abs(ratios[3] - 1) < 0.10
        @test issorted(ratios)
    end
end

end
