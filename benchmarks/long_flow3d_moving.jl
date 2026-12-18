# 움직이는 몸 (작업 106) 검증. 오래 걸리므로 benchmarks/run.jl에 들어가지 않는다.
# 쓰임: julia -t 4 --project=. benchmarks/long_flow3d_moving.jl [sphere|rotation|all] [D/h ...]
#
# 1. 진동하는 구 (examples/flow3d/oscillating_sphere.toml): 정지 유체 속 작은 진폭 진동, 비정상 Stokes 해석해
#    (Landau·Lifshitz, 유체역학 §24 문제 5): F = −6π μ R (1 + R/δ) U − (3π R² ρ δ + (2/3) π ρ R³) dU/dt, δ = √(2ν/ω).
#    힘 기록의 마지막 한 주기를 F ≈ a U + b dU/dt + c로 최소제곱 맞춘다. a (저항), b (부가 질량 + Basset)를 해석해와 비교한다.
#    판정: 가장 가는 격자에서 a, b 모두 5% 안. 격자 3개로 관측 차수를 낸다.
#    해석해는 무한 영역 값이다. 6R 거리의 미끄럼 벽 상자가 부가 질량을 약 (R/3)³ 수준 (0.5%) 바꾼다.
# 2. 제자리 회전하는 구: Stokes 모멘트 M = −8π μ R³ Ω. 반지름 b의 구 용기 안이면 M = −8π μ R³ Ω / (1 − R³/b³).
#    상자 반폭 b = 2R로 근사해 판정 5% 안 (Re = Ω R²/ν = 0.25).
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

if which == "rotation" || which == "all"
    @testset "106. 제자리 회전하는 구 (Stokes 모멘트)" begin
        radius = 0.5
        half_width = 1.0
        nu = 1.0
        rate = 1.0
        cells_across = resolutions[end]
        h = 2 * radius / cells_across
        cells = round(Int, 2 * half_width / h)
        grid = StaggeredGrid((-half_width, -half_width, -half_width), h, (cells, cells, cells))
        sphere = Sphere((0.0, 0.0, 0.0), radius)
        motion = RigidMotion(; center=(0.0, 0.0, 0.0), angular_velocity=(0.0, 0.0, rate))
        boundaries = DomainBoundaries((SlipBC(), SlipBC(), SlipBC()), (SlipBC(), SlipBC(), SlipBC()))
        simulation = FlowSimulation(grid, boundaries; nu=nu, shape=sphere, motion=motion, reference_velocity=rate * radius,
                                    scheme=CentralScheme())
        elapsed = @elapsed run_transient!(simulation; end_time=1.0)
        moment = surface_moment(simulation, MovingShape(sphere, motion, simulation.time), (0.0, 0.0, 0.0))
        stokes = -8 * pi * nu * radius^3 * rate
        confined = stokes / (1 - (radius / half_width)^3)
        @printf("FLOW3D rotation D/h=%d M_z=%.5f Stokes %.5f (%+.2f%%), confined %.5f (%+.2f%%) wall=%.0fs\n",
            cells_across, moment[3], stokes, 100 * (moment[3] / stokes - 1), confined, 100 * (moment[3] / confined - 1), elapsed)
        @test abs(moment[3] / confined - 1) < 0.05
    end
end

end
