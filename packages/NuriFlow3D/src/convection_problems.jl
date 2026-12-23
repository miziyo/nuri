# 대류 계산식의 비교 문제. 모두 정답 (정확한 해)이 있다.
# 새 방법을 만드는 사람은 이 파일을 고치지 않는다.

# ---- 정해진 흐름에 실려 가는 값 (Alves 등 2003, 5.1절의 문제) ----

# 옆면으로 들어온 값의 분포. 45도로 흘러가면 정답은 φ(x, y) = inlet(y − x)다.
sine_square_inlet(s) = s <= 0 ? 0.0 : (s < 3 / 20 ? sin(10 * pi * s / 3)^2 : 1.0)
step_inlet(s) = s > 0 ? 1.0 : 0.0

"""
    transport_solution(scheme, inlet, cells) -> (field, exact, steady)

한 변이 1인 정사각형에서 ∂φ/∂t + ∂φ/∂x + ∂φ/∂y = 0을 정상 상태까지 푼다 (속도는 45도 방향).
칸은 `cells` × `cells`개이고, 영역 밖 두 겹에는 정답을 채운다. 시간은 2단 전진 (Heun)으로 나아간다.
"""
function transport_solution(scheme::ConvectionScheme, inlet, cells::Integer)
    h = 1 / cells
    exact = [inlet((j - i) * h) for i in -1:cells+2, j in -1:cells+2]
    field, stage = copy(exact), copy(exact)
    field[3:end-2, 3:end-2] .= 0.0
    first_rate, second_rate = zero(field), zero(field)
    courant = 0.25 # 방향마다의 Courant 수
    limit = ceil(Int, 6 * cells / courant)
    for step in 1:limit
        transport_rate!(first_rate, scheme, field)
        @. stage = field + courant * first_rate
        transport_rate!(second_rate, scheme, stage)
        @. field = field + 0.5 * courant * (first_rate + second_rate)
        if step % 20 == 0 && maximum(abs, first_rate) < 1e-9
            return (field, exact, true)
        end
    end
    return (field, exact, false)
end

# 안쪽 칸마다 들어온 양에서 나간 양을 뺀다 (h를 곱한 변화율).
function transport_rate!(rate, scheme, field)
    for j in 3:size(field, 2)-2, i in 3:size(field, 1)-2
        @inbounds begin
            west = upwind_value(scheme, field[i-2, j], field[i-1, j], field[i, j])
            east = upwind_value(scheme, field[i-1, j], field[i, j], field[i+1, j])
            south = upwind_value(scheme, field[i, j-2], field[i, j-1], field[i, j])
            north = upwind_value(scheme, field[i, j-1], field[i, j], field[i, j+1])
            rate[i, j] = west - east + south - north
        end
    end
    return rate
end

function solve_transport(scheme, inlet, cells)
    field, exact, steady = transport_solution(scheme, inlet, cells)
    inside = CartesianIndices((3:cells+2, 3:cells+2))
    error = sum(abs(field[cell] - exact[cell]) for cell in inside) / cells^2
    smallest, largest = extrema(view(field, inside))
    # 정답은 0과 1 사이다. 그 밖으로 나간 크기는 방법이 만든 가짜 진동이다.
    values = ["overshoot" => max(0.0, largest - 1, -smallest), "reached_steady" => steady ? 1.0 : 0.0]
    return (spacing=1 / cells, error=error, values=values, memory_bytes=5 * sizeof(field))
end

# ---- 유동 ----

# 두께 4칸, z는 미끄럼 벽인 2차원 흐름의 경계. x와 y의 면에는 정답을 준다.
function exact_sides(exact)
    condition = VelocityBC(exact)
    return DomainBoundaries((condition, condition, SlipBC()), (condition, condition, SlipBC()))
end

function velocity_error(simulation, exact, time)
    worst = 0.0
    for cell in interior_cells(simulation.grid), d in 1:2
        worst = max(worst, abs(simulation.u[cell, d] - exact(face_center(simulation.grid, cell, d), time)[d]))
    end
    return worst
end

# Kovasznay (1948): 격자 뒤의 층류. 정상 Navier–Stokes 방정식의 정확한 해 (benchmarks/bench_flow3d.jl과 같은 문제).
function solve_kovasznay(scheme, cells)
    reynolds = 40
    lambda = reynolds / 2 - sqrt(reynolds^2 / 4 + 4 * pi^2)
    exact(x, t) = (1 - exp(lambda * x[1]) * cos(2 * pi * x[2]), lambda / (2 * pi) * exp(lambda * x[1]) * sin(2 * pi * x[2]), 0.0)
    grid = StaggeredGrid((-0.5, -0.5, 0.0), 1 / cells, (3 * cells ÷ 2, 2 * cells, 4))
    simulation = FlowSimulation(grid, exact_sides(exact); nu=1 / reynolds, scheme=scheme, initial_velocity=x -> exact(x, 0.0))
    status = run_until_steady!(simulation; end_time=10.0, steady_tolerance=1e-5, check_every=10)
    return (spacing=grid.h, error=velocity_error(simulation, exact, 0.0), values=["reached_steady" => status.steady ? 1.0 : 0.0],
            memory_bytes=Base.summarysize(simulation))
end

# 떠내려가는 Taylor–Green 소용돌이: 비정상 Navier–Stokes 방정식의 정확한 해. 점성이 작아 대류가 답을 정한다.
function solve_moving_vortex(scheme, cells)
    nu, drift, wave = 1e-3, (1.0, 0.5), 2 * pi
    function exact(x, t)
        a, b, decay = wave * (x[1] - drift[1] * t), wave * (x[2] - drift[2] * t), exp(-2 * nu * wave^2 * t)
        return (drift[1] - cos(a) * sin(b) * decay, drift[2] + sin(a) * cos(b) * decay, 0.0)
    end
    grid = StaggeredGrid((0.0, 0.0, 0.0), 1 / cells, (cells, cells, 4))
    simulation = FlowSimulation(grid, exact_sides(exact); nu=nu, scheme=scheme, initial_velocity=x -> exact(x, 0.0), reference_velocity=2.0)
    end_time = 0.5
    while simulation.time < end_time * (1 - 1e-12)
        step!(simulation; dt=min(stable_time_step(simulation), end_time - simulation.time))
        if !isfinite(simulation.u[2, 2, 2, 1])
            break
        end
    end
    return (spacing=grid.h, error=velocity_error(simulation, exact, simulation.time), values=Pair{String, Float64}[], memory_bytes=Base.summarysize(simulation))
end

convection_problems() = [
    NuriCore.ComparisonProblem("sine_square", "convection", "", "45도로 흐르는 물에 실려 가는 매끄러운 분포. 오차는 평균 절대 오차다",
        "Alves, Oliveira, Pinho (2003), 5.1절", [30, 60, 120, 240], true, (scheme, cells) -> solve_transport(scheme, sine_square_inlet, cells)),
    NuriCore.ComparisonProblem("step", "convection", "", "45도로 흐르는 물에 실려 가는 계단 모양. overshoot는 정답의 범위 (0~1) 밖으로 나간 크기다",
        "Alves, Oliveira, Pinho (2003), 5.1절", [30, 60, 120, 240], false, (scheme, cells) -> solve_transport(scheme, step_inlet, cells)),
    NuriCore.ComparisonProblem("kovasznay", "convection", "flow3d.external", "격자 뒤의 정상 층류 (Re 40). 오차는 최대 속도 오차 (m/s)다",
        "Kovasznay (1948), Proc. Camb. Phil. Soc. 44, 58–62", [8, 16, 24], true, solve_kovasznay),
    NuriCore.ComparisonProblem("moving_vortex", "convection", "flow3d.external", "떠내려가는 소용돌이 (점성이 작은 비정상 유동). 오차는 최대 속도 오차 (m/s)다",
        "Taylor, Green (1937)의 해에 일정한 속도를 더한 정확한 해", [16, 32, 64], true, solve_moving_vortex),
]
