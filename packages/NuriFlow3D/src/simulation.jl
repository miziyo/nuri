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
    heun_rhs::Union{Nothing,Array{Float64,4}}  # 선택한 경우에만 두 단계의 평균 가속도 (m/s²)
end

"""
    FlowSimulation(grid, boundaries; nu, density=1.0, shape=nothing, scheme=QuickScheme(),
                   cfl=0.5, reference_velocity=1.0, initial_velocity=(0, 0, 0), poisson_tolerance=nothing)

해석 상태를 만든다. `initial_velocity`는 상수 튜플이거나 함수 `x -> (u₁, u₂, u₃)`이다.
`shape`가 있으면 BDIM 계수를 재고 압력 방정식 계수 L = μ₀를 쓴다.
`motion` (`RigidMotion`)이 있으면 몸이 정해진 운동을 한다: 단계마다 몸 근처 계수와 몸 속도 V를 다시 잰다.
`poisson_tolerance`의 기본값은 1e-6 U_ref (h·∇·u의 최댓값 한계)이다.
"""
function FlowSimulation(grid::StaggeredGrid, boundaries::DomainBoundaries; nu::Real, density::Real=1.0,
                        shape=nothing, scheme::ConvectionScheme=QuickScheme(), cfl::Real=0.5,
                        reference_velocity::Real=1.0, initial_velocity=(0.0, 0.0, 0.0),
                        poisson_tolerance=nothing, epsilon_m=nothing, motion=nothing)
    if !isfinite(density) || density <= 0
        throw(ArgumentError("density must be finite and positive"))
    end
    if !isfinite(nu) || nu <= 0
        throw(ArgumentError("kinematic viscosity nu must be positive, got $(nu)"))
    end
    0 < cfl <= 1 || throw(ArgumentError("cfl must be in (0, 1], got $(cfl)"))
    if !isfinite(reference_velocity) || reference_velocity <= 0
        throw(ArgumentError("reference_velocity must be positive, got $(reference_velocity)"))
    end
    if motion !== nothing && shape === nothing
        throw(ArgumentError("a body motion needs a shape"))
    end
    epsilon = epsilon_m === nothing ? grid.h : epsilon_m
    if !isfinite(epsilon) || epsilon <= 0
        throw(ArgumentError("BDIM half width must be finite and positive"))
    end
    body_now = motion === nothing ? shape : MovingShape(shape, motion, 0.0)
    body = shape === nothing ? empty_body(grid) : measure_body(grid, body_now; epsilon_m=epsilon)
    region = CartesianIndices((1:0, 1:0, 1:0))
    if motion !== nothing
        # 처음 위치의 몸 속도 V(x, 0)를 채운다 (μ₀, μ₁은 같은 값으로 다시 잰다).
        region = update_moving_body!(body, grid, body_now, region)
    end
    u = vector_field(grid)
    set_initial_velocity!(u, grid, initial_velocity)
    if !all(isfinite, u)
        throw(ArgumentError("initial velocity must be finite"))
    end
    tolerance = poisson_tolerance === nothing ? 1e-6 * reference_velocity : Float64(poisson_tolerance)
    if !isfinite(tolerance) || tolerance <= 0
        throw(ArgumentError("Poisson tolerance must be finite and positive"))
    end
    poisson = MultigridPoisson(grid, body.fluid_fraction)
    simulation = FlowSimulation(grid, boundaries, Float64(nu), Float64(density), body, scheme,
        u, similar(u), similar(u), similar(u), similar(u),
        scalar_field(grid), scalar_field(grid), scalar_field(grid), scalar_field(grid),
        poisson, 0.0, 0, Float64(cfl), Float64(reference_velocity), tolerance, 0.0, 0,
        shape, motion, region, nothing)
    apply_velocity_bc!(simulation.u, grid, boundaries, 0.0)
    apply_bdim!(simulation.u, simulation.u, body, grid, simulation.scratch)
    project!(simulation, simulation.potential_predictor)
    refresh_tangential_ghosts!(simulation.u,grid,boundaries,0.0)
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

명시적 2단 전진에 쓸 시간 간격 (s)을 계산한다. α = Σ_d max|u_d| / h, β = ν / h²로 둔다.

    dt = min(CFL / (α + 6β), 1 / (α + (6 + 2m/3)β))

m은 한 속도 성분의 접선 방향 중 이차 점성 보정을 받는 최대 축 수다.
각 속도 최댓값은 U_ref / √3 이상으로 두고, m = 0이면 첫 항만 사용한다.
이 식은 벽 확산항의 제약을 고려한 간격 추정이며 이류와 투영을 포함한 안정성 증명은 아니다.
"""
function stable_time_step(simulation::FlowSimulation)
    h = simulation.grid.h
    speed_sum = 0.0
    for d in 1:3
        largest = maximum(abs, view(simulation.u, :, :, :, d))
        speed_sum += max(largest, simulation.reference_velocity / sqrt(3.0))
    end
    nominal = simulation.cfl / (speed_sum / h + 6 * simulation.nu / h^2)
    # 내점의 1축 라플라시안 행 절댓값 합은 4다. 고정 속도 경계의 접선 성분은
    # h²Δu₁ = 8u_b/3 − 4u₁ + 4u₂/3이므로 이 상한이 16/3으로 커진다.
    # Heun법의 음의 실수축 한계 2를 써서 축마다 분모에 (16/3−4)/2 = 2/3을 더한다.
    # m ≤ 2라서 CFL ≤ 9/11이면 항상 기존 간격을 쓸 수 있다.
    if simulation.cfl <= 9/11
        return nominal
    end
    boundaries = simulation.boundaries
    axes_with_wall = 0
    for axis in 1:3
        if simulation.grid.dims[axis] < 2
            continue
        end
        if isa(boundaries.lower[axis],VelocityBC) || isa(boundaries.upper[axis],VelocityBC)
            axes_with_wall += 1
        end
    end
    tangential_count = min(axes_with_wall,2)
    diffusion_bound = (6 + 2*tangential_count/3) * simulation.nu / h^2
    return min(nominal,inv(speed_sum / h + diffusion_bound))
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
function project!(simulation::FlowSimulation, potential)
    grid = simulation.grid
    h = grid.h
    source = simulation.divergence_source
    divergence_source!(source, simulation.u, grid)
    iterations, residual = solve_poisson!(simulation.poisson, potential, source;
                                          tolerance=simulation.poisson_tolerance * h)
    if !isfinite(residual) || residual > simulation.poisson_tolerance * h
        throw(ErrorException("pressure projection failed after $(iterations) iterations, residual $(residual)"))
    end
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

r(u)는 대류·확산 항 (`momentum_rhs!`)이다. 정상 상태에서 해는 dt와 무관하다.
"""
function step!(simulation::FlowSimulation; dt::Real=stable_time_step(simulation))
    grid = simulation.grid
    next_time = simulation.time + dt
    if !isfinite(next_time) || next_time <= simulation.time
        throw(ArgumentError("time step must advance the simulation by a finite positive interval"))
    end
    simulation.last_poisson_iterations = 0
    simulation.u_start .= simulation.u
    if simulation.motion !== nothing
        move_body!(simulation, next_time)
    end

    # 1. 예측
    momentum_rhs!(simulation.rhs_start, simulation.u_start, grid, simulation.nu, simulation.scheme)
    wall_diffusion!(simulation.rhs_start, simulation.u_start, grid, simulation.nu, simulation.boundaries)
    @. simulation.u = simulation.u_start + dt * simulation.rhs_start
    finish_stage!(simulation, next_time)
    simulation.potential_predictor .= simulation.pressure .* dt
    project!(simulation, simulation.potential_predictor)
    refresh_tangential_ghosts!(simulation.u,grid,simulation.boundaries,next_time)

    # 2. 보정: u = (u* + B(u⁰ + dt r(u*))) / 2. B는 경계 조건 + BDIM이다.
    #    u*는 이미 BDIM을 거쳤으므로 평균 전에 다시 BDIM을 걸지 않는다 (전이층에서 μ₀를 두 번 곱하지 않게).
    corrected = simulation.rhs_predicted
    momentum_rhs!(corrected, simulation.u, grid, simulation.nu, simulation.scheme)
    wall_diffusion!(corrected, simulation.u, grid, simulation.nu, simulation.boundaries)
    mean_rhs = simulation.heun_rhs
    if mean_rhs !== nothing
        # 보정 단계의 운동량 우변이 덮어써지기 전에 두 값을 기록한다.
        for cell in interior_cells(grid)
            for component in 1:3
                mean_rhs[cell,component] = 0.5*(simulation.rhs_start[cell,component] + corrected[cell,component])
            end
        end
    end
    @. corrected = simulation.u_start + dt * corrected
    apply_velocity_bc!(corrected, grid, simulation.boundaries, next_time)
    apply_bdim!(corrected, corrected, simulation.body, grid, simulation.scratch)
    @. simulation.u = 0.5 * (simulation.u + corrected)
    apply_velocity_bc!(simulation.u, grid, simulation.boundaries, next_time)
    simulation.potential_corrector .= simulation.pressure .* (dt / 2)
    project!(simulation, simulation.potential_corrector)
    refresh_tangential_ghosts!(simulation.u,grid,simulation.boundaries,next_time)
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
function max_divergence(simulation::FlowSimulation)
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

Δt를 여러 단계로 잡아 압력 풀이 허용 오차에서 오는 단계별 잡음이 판정을 가리지 않게 한다.
`monitor(simulation, residual)`가 있으면 판정 때마다 부른다.
결과: (steady, time, steps, residual).
"""
function run_until_steady!(simulation::FlowSimulation; end_time::Real, steady_tolerance::Real=1e-5,
                           length_scale::Real=1.0, check_every::Integer=20, monitor=nothing)
    if !isfinite(end_time) || end_time < 0 || check_every < 1
        throw(ArgumentError("steady analysis needs a finite nonnegative end time and a positive check interval"))
    end
    if !isfinite(steady_tolerance) || steady_tolerance <= 0 || !isfinite(length_scale) || length_scale <= 0
        throw(ArgumentError("steady tolerance and length scale must be finite and positive"))
    end
    residual = Inf
    snapshot = copy(simulation.u)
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
