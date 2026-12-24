# 비압축성 Navier–Stokes 시간 전진: 2단 예측-보정 (Heun) + 투영법 (Chorin 1968) + BDIM.
#   ∂u/∂t + ∇·(u u) = −∇p + ν ∇²u,   ∇·u = 0   (p는 밀도로 나눈 압력, m²/s²)

"""
    FlowSimulation

3D 비압축성 유동 해석의 상태.

- `grid`, `boundaries`, `nu` (동점성 계수 m²/s), `density` (kg/m³, 힘 계산에만 쓴다)
- `body`: BDIM 계수, `scheme`: 대류 보간
- `u`: 속도 (m/s), `pressure`: 운동학 압력 p/ρ (m²/s²)
- `time` (s), `steps`, `cfl`: 시간 간격 계수, `reference_velocity` (m/s): 시간 간격 하한 계산용
- `poisson_tolerance`: 압력 방정식 잔차 한계 (h·|∇·u| 단위, m/s)
- `shape`: 몸 (처음 위치), `motion`: 몸의 정해진 운동 (`RigidMotion`, 정지한 몸은 `nothing`),
  `body_region`: 움직이는 몸의 계수를 마지막으로 잰 칸 범위
- `heat`: 온도와 부력 (`BoxHeat`). 온도를 풀지 않으면 `nothing`
"""
mutable struct FlowSimulation{S <: ConvectionScheme}
    grid::StaggeredGrid
    boundaries::DomainBoundaries
    nu::Float64
    density::Float64
    body::BodyCoefficients
    scheme::S
    u::Array{Float64, 4}
    u_start::Array{Float64, 4}
    rhs_start::Array{Float64, 4}
    rhs_predicted::Array{Float64, 4}
    scratch::Array{Float64, 4}
    pressure::Array{Float64, 3}
    potential_predictor::Array{Float64, 3}
    potential_corrector::Array{Float64, 3}
    divergence_source::Array{Float64, 3}
    poisson::MultigridPoisson
    time::Float64
    steps::Int
    cfl::Float64
    reference_velocity::Float64
    poisson_tolerance::Float64
    last_dt::Float64
    last_poisson_iterations::Int
    shape::Union{Nothing, Shape}
    motion::Union{Nothing, RigidMotion}
    body_region::CartesianIndices{3, NTuple{3, UnitRange{Int}}}
    heat::Union{Nothing, BoxHeat}
end

"""
    FlowSimulation(grid, boundaries; nu, density=1.0, shape=nothing, scheme=QuickScheme(),
                   cfl=0.5, reference_velocity=1.0, initial_velocity=(0, 0, 0), poisson_tolerance=nothing, heat=nothing)

해석 상태를 만든다. `initial_velocity`는 상수 튜플이거나 함수 `x -> (u₁, u₂, u₃)`이다.
`shape`가 있으면 BDIM 계수를 재고 압력 방정식 계수 L = μ₀를 쓴다.
`motion` (`RigidMotion`)이 있으면 몸이 정해진 운동을 한다: 단계마다 몸 근처 계수와 몸 속도 V를 다시 잰다.
`heat` (`BoxHeat`)가 있으면 온도와 부력을 함께 푼다.
`poisson_tolerance`의 기본값은 1e-6 U_ref (h·∇·u의 최댓값 한계)이다.
"""
function FlowSimulation(grid::StaggeredGrid, boundaries::DomainBoundaries; nu::Real, density::Real=1.0,
                        shape=nothing, scheme::ConvectionScheme=QuickScheme(), cfl::Real=0.5,
                        reference_velocity::Real=1.0, initial_velocity=(0.0, 0.0, 0.0),
                        poisson_tolerance=nothing, epsilon_m=nothing, motion=nothing, heat=nothing)
    if nu <= 0
        throw(ArgumentError("kinematic viscosity nu must be positive, got $(nu)"))
    end
    0 < cfl <= 1 || throw(ArgumentError("cfl must be in (0, 1], got $(cfl)"))
    if reference_velocity <= 0
        throw(ArgumentError("reference_velocity must be positive, got $(reference_velocity)"))
    end
    if motion !== nothing && shape === nothing
        throw(ArgumentError("a body motion needs a shape"))
    end
    epsilon = epsilon_m === nothing ? grid.h : epsilon_m
    body_now = motion === nothing ? shape : MovingShape(shape, motion, 0.0)
    body = shape === nothing ? empty_body(grid) : measure_body(grid, body_now; epsilon_m=epsilon)
    region = CartesianIndices((1:0, 1:0, 1:0))
    if motion !== nothing
        # 처음 위치의 몸 속도 V(x, 0)를 채운다 (μ₀, μ₁은 같은 값으로 다시 잰다).
        region = update_moving_body!(body, grid, body_now, region)
    end
    u = vector_field(grid)
    set_initial_velocity!(u, grid, initial_velocity)
    tolerance = poisson_tolerance === nothing ? 1e-6 * reference_velocity : Float64(poisson_tolerance)
    poisson = MultigridPoisson(grid, body.fluid_fraction)
    simulation = FlowSimulation(grid, boundaries, Float64(nu), Float64(density), body, scheme,
        u, similar(u), similar(u), similar(u), similar(u),
        scalar_field(grid), scalar_field(grid), scalar_field(grid), scalar_field(grid),
        poisson, 0.0, 0, Float64(cfl), Float64(reference_velocity), tolerance, 0.0, 0,
        shape, motion, region, heat)
    apply_velocity_bc!(simulation.u, grid, boundaries, 0.0)
    apply_bdim!(simulation.u, simulation.u, body, grid, simulation.scratch)
    project!(simulation, simulation.potential_predictor)
    return simulation
end

function set_initial_velocity!(u, grid::StaggeredGrid, initial_velocity::Tuple)
    for d in 1:3
        view(u, :, :, :, d) .= initial_velocity[d]
    end
    return u
end

function set_initial_velocity!(u, grid::StaggeredGrid, initial_velocity)
    for cell in CartesianIndices(array_size(grid))
        for d in 1:3
            u[cell, d] = initial_velocity(face_center(grid, cell, d))[d]
        end
    end
    return u
end

"""
    stable_time_step(simulation) -> Float64

명시적 2단 전진의 안정 한계를 합친 시간 간격 (s):

    dt = CFL / (Σ_d max|u_d| / h + 6 ν / h²)

ν 항은 3D 확산의 안정 한계 ν dt / h² ≤ 1/6에서 온다. max|u_d|는 U_ref보다 작지 않게 한다.
온도를 풀면 ν 자리에 ν와 열확산율 α 가운데 큰 값을 쓴다.
"""
function stable_time_step(simulation::FlowSimulation)
    h = simulation.grid.h
    speed_sum = 0.0
    for d in 1:3
        largest = maximum(abs, view(simulation.u, :, :, :, d))
        speed_sum += max(largest, simulation.reference_velocity / sqrt(3.0))
    end
    diffusivity = simulation.heat === nothing ? simulation.nu : max(simulation.nu, simulation.heat.diffusivity)
    return simulation.cfl / (speed_sum / h + 6 * diffusivity / h^2)
end

"""
    divergence_source!(source, u, grid) -> source

b(I) = h² (∇·u)(I) = h Σ_d (u_d(I + e_d) − u_d(I)).
"""
function divergence_source!(source, u, grid::StaggeredGrid)
    h = grid.h
    threaded_slabs(interior_cells(grid)) do cell
        total = 0.0
        @inbounds for d in 1:3
            total += u[cell + unit_offset(d), d] - u[cell, d]
        end
        @inbounds source[cell] = h * total
    end
    return source
end

"""
    project!(simulation, potential) -> (iterations, residual)

투영: ∇·(μ₀ ∇φ) = ∇·u를 풀고 u ← u − μ₀ ∇φ. φ는 `potential` (m²/s, 이전 값이 초기 추정)이다.
"""
function project!(simulation, potential)
    grid = simulation.grid
    h = grid.h
    source = simulation.divergence_source
    divergence_source!(source, simulation.u, grid)
    iterations, residual = solve_poisson!(simulation.poisson, potential, source;
                                          tolerance=simulation.poisson_tolerance * h)
    coefficient = simulation.poisson.levels[1].face_coefficient
    u = simulation.u
    threaded_slabs(interior_cells(grid)) do cell
        @inbounds for d in 1:3
            u[cell, d] -= coefficient[cell, d] * (potential[cell] - potential[cell - unit_offset(d)]) / h
        end
    end
    simulation.last_poisson_iterations += iterations
    return (iterations, residual)
end

"""
    step!(simulation; dt=stable_time_step(simulation)) -> simulation

한 시간 간격 전진 (Heun 예측-보정, 단계마다 BDIM과 투영):

0. 움직이는 몸이면 몸을 tⁿ⁺¹ 위치로 옮긴다 (`move_body!`)
1. 예측: u* = u⁰ + dt r(u⁰), 경계 조건, BDIM, 투영 (φ₁ ≈ dt p)
2. 보정: u = (u* + B(u⁰ + dt r(u*))) / 2, 투영 (φ₂ ≈ dt p / 2). B는 경계 조건 + BDIM
   (WaterLily.jl과 같은 순서: 이미 BDIM을 거친 u*에 μ₀를 다시 곱하지 않는다)
3. 압력 p = 2 φ₂ / dt

r(u)는 대류·확산 항 (`momentum_rhs!`)이고, 온도를 풀면 부력 (`add_buoyancy!`)을 더한다. 온도는 같은 두 단계로 전진한다. 정상 상태에서 해는 dt와 무관하다.
"""
function step!(simulation::FlowSimulation; dt::Real=stable_time_step(simulation))
    grid = simulation.grid
    next_time = simulation.time + dt
    simulation.last_poisson_iterations = 0
    simulation.u_start .= simulation.u
    if simulation.motion !== nothing
        move_body!(simulation, next_time)
    end

    # 1. 예측
    momentum_rhs!(simulation.rhs_start, simulation.u_start, grid, simulation.nu, simulation.scheme)
    add_buoyancy!(simulation.rhs_start, simulation.heat, grid)
    predict_heat!(simulation.heat, simulation, dt)
    @. simulation.u = simulation.u_start + dt * simulation.rhs_start
    finish_stage!(simulation, next_time)
    simulation.potential_predictor .= simulation.pressure .* dt
    project!(simulation, simulation.potential_predictor)

    # 2. 보정: u = (u* + B(u⁰ + dt r(u*))) / 2. B는 경계 조건 + BDIM이다.
    #    u*는 이미 BDIM을 거쳤으므로 평균 전에 다시 BDIM을 걸지 않는다 (전이층에서 μ₀를 두 번 곱하지 않게).
    corrected = simulation.rhs_predicted
    momentum_rhs!(corrected, simulation.u, grid, simulation.nu, simulation.scheme)
    add_buoyancy!(corrected, simulation.heat, grid)
    correct_heat!(simulation.heat, simulation, dt)
    @. corrected = simulation.u_start + dt * corrected
    apply_velocity_bc!(corrected, grid, simulation.boundaries, next_time)
    apply_bdim!(corrected, corrected, simulation.body, grid, simulation.scratch)
    @. simulation.u = 0.5 * (simulation.u + corrected)
    apply_velocity_bc!(simulation.u, grid, simulation.boundaries, next_time)
    simulation.potential_corrector .= simulation.pressure .* (dt / 2)
    project!(simulation, simulation.potential_corrector)
    @. simulation.pressure = simulation.potential_corrector * 2 / dt
    fill_pressure_ghosts!(simulation.pressure, grid)

    simulation.time = next_time
    simulation.steps += 1
    simulation.last_dt = dt
    return simulation
end

"""
    move_body!(simulation, t) -> simulation

움직이는 몸을 시각 t의 위치로 옮긴다: 몸 근처 BDIM 계수와 몸 속도 V를 다시 재고 압력 방정식 계수를 새 μ₀로 바꾼다.
한 단계의 예측과 보정은 모두 새 시각 t = tⁿ + dt의 몸을 쓴다 (WaterLily.jl과 같은 순서).
"""
function move_body!(simulation::FlowSimulation, t::Real)
    moving = MovingShape(simulation.shape, simulation.motion, Float64(t))
    simulation.body_region = update_moving_body!(simulation.body, simulation.grid, moving, simulation.body_region)
    update_coefficients!(simulation.poisson, simulation.body.fluid_fraction)
    return simulation
end

function finish_stage!(simulation::FlowSimulation, time::Real)
    apply_velocity_bc!(simulation.u, simulation.grid, simulation.boundaries, time)
    apply_bdim!(simulation.u, simulation.u, simulation.body, simulation.grid, simulation.scratch)
    return simulation
end

"""
    fill_pressure_ghosts!(pressure, grid)

압력 유령 칸을 옆 안쪽 칸 값으로 채운다 (∂p/∂n = 0). 경계 근처 보간에만 쓴다.
"""
function fill_pressure_ghosts!(pressure, grid::StaggeredGrid)
    for axis in 1:3
        for side in (:lower, :upper)
            ghost_index = ghost_cell_index(grid, axis, side)
            inner_index = adjacent_cell_index(grid, axis, side)
            for plane_cell in boundary_plane(grid, axis)
                pressure[replace_index(plane_cell, axis, ghost_index)] = pressure[replace_index(plane_cell, axis, inner_index)]
            end
        end
    end
    return pressure
end

"""
    max_divergence(simulation) -> Float64

안쪽 칸 |∇·u|의 최댓값 (1/s).
"""
function max_divergence(simulation)
    grid = simulation.grid
    largest = 0.0
    for cell in interior_cells(grid)
        total = 0.0
        for d in 1:3
            total += simulation.u[cell + unit_offset(d), d] - simulation.u[cell, d]
        end
        largest = max(largest, abs(total) / grid.h)
    end
    return largest
end

"""
    run_until_steady!(simulation; end_time, steady_tolerance=1e-5, length_scale=1.0, check_every=20,
                      monitor=nothing) -> NamedTuple

정상 상태 또는 `end_time`까지 전진한다. `check_every` 단계마다 그 사이의 변화로 정상을 판정한다:

    max|u(t) − u(t − Δt)| / Δt · L / U_ref² < steady_tolerance   (무차원 시간 미분)

온도를 풀면 온도의 변화 max|T(t) − T(t − Δt)| / Δt · L / (U_ref ΔT)도 이 한계보다 작아야 한다.
Δt를 여러 단계로 잡아 압력 풀이 허용 오차에서 오는 단계별 잡음이 판정을 가리지 않게 한다.
`monitor(simulation, residual)`가 있으면 판정 때마다 부른다.
결과: (steady, time, steps, residual).
"""
function run_until_steady!(simulation::FlowSimulation; end_time::Real, steady_tolerance::Real=1e-5,
                           length_scale::Real=1.0, check_every::Integer=20, monitor=nothing)
    residual = Inf
    snapshot = copy(simulation.u)
    heat = simulation.heat
    heat_snapshot = heat === nothing ? nothing : copy(heat.temperature)
    snapshot_time = simulation.time
    while simulation.time < end_time
        dt = min(stable_time_step(simulation), end_time - simulation.time)
        if dt <= 1e-14 * max(1.0, end_time)
            break
        end
        step!(simulation; dt=dt)
        if simulation.steps % check_every == 0
            change = 0.0
            for index in eachindex(simulation.u)
                change = max(change, abs(simulation.u[index] - snapshot[index]))
            end
            elapsed = simulation.time - snapshot_time
            residual = change / elapsed * length_scale / simulation.reference_velocity^2
            if heat !== nothing
                lowest, highest = temperature_range(heat, simulation.grid)
                heat_change = 0.0
                for index in eachindex(heat.temperature)
                    heat_change = max(heat_change, abs(heat.temperature[index] - heat_snapshot[index]))
                end
                if highest > lowest
                    residual = max(residual, heat_change / (highest - lowest) / elapsed * length_scale / simulation.reference_velocity)
                end
                heat_snapshot .= heat.temperature
            end
            snapshot .= simulation.u
            snapshot_time = simulation.time
            if monitor !== nothing
                monitor(simulation, residual)
            end
            if residual < steady_tolerance
                return (steady=true, time=simulation.time, steps=simulation.steps, residual=residual)
            end
        end
    end
    return (steady=false, time=simulation.time, steps=simulation.steps, residual=residual)
end
