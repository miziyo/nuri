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
- `viscosity`: 변하는 점성 (`BoxViscosity`). `nothing`이면 점성은 `nu`로 일정하다
- `porosity`: 다공질 구역 (`BoxPorosity`). 없으면 `nothing`
- `fixed`: 움직이는 몸과 함께 있는 멈춘 몸 (`FixedBody`). 없으면 `nothing`
- `exchange`: 도는 몸이 유체에 준 충격량 (`BodyExchange`, 모멘트를 잰다). 돌지 않으면 `nothing`
- `polymer`: 점탄성 응력 (`BoxPolymer`). 점탄성이 아니면 `nothing`
- `acceleration`: 유체 전체에 주는 가속도 (m/s²). 되풀이되는 관로에서는 압력 기울기를 밀도로 나눈 값이다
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
    viscosity::Union{Nothing, BoxViscosity}
    porosity::Union{Nothing, BoxPorosity}
    fixed::Union{Nothing, FixedBody}
    exchange::Union{Nothing, BodyExchange}
    polymer::Union{Nothing, BoxPolymer}
    acceleration::NTuple{3, Float64}
end

"""
    FlowSimulation(grid, boundaries; nu, density=1.0, shape=nothing, scheme=QuickScheme(),
                   cfl=0.5, reference_velocity=1.0, initial_velocity=(0, 0, 0), poisson_tolerance=nothing, heat=nothing,
                   viscosity_model=nothing, porous_zones=PorousZone[], fixed_shape=nothing, polymer_model=nothing, acceleration=(0, 0, 0))

해석 상태를 만든다. `initial_velocity`는 상수 튜플이거나 함수 `x -> (u₁, u₂, u₃)`이다.
`shape`가 있으면 BDIM 계수를 재고 압력 방정식 계수 L = μ₀를 쓴다.
`motion` (`RigidMotion`)이 있으면 몸이 정해진 운동을 한다: 단계마다 몸 근처 계수와 몸 속도 V를 다시 잰다.
`fixed_shape`는 움직이는 몸과 함께 있는 멈춘 몸이다 (통의 벽, 방해판). 두 몸이 겹치면 안 된다.
`heat` (`BoxHeat`)가 있으면 온도와 부력을 함께 푼다.
`viscosity_model` (`ViscosityModel`)이 있으면 점성은 변형 속도에 따라 변한다. `porous_zones`는 다공질 구역 (`PorousZone`)의 목록이다.
`polymer_model` (`PolymerModel`)이 있으면 점탄성 유체다. 몸은 함께 풀지 않는다. `acceleration`은 유체 전체에 주는 가속도 (m/s²)다.
경계가 `PeriodicBC`인 축은 되풀이된다. 이때 온도는 함께 풀지 않는다.
`poisson_tolerance`의 기본값은 1e-6 U_ref (h·∇·u의 최댓값 한계)이다. 점성 때문에 시간 간격이 짧으면 그만큼 더 줄인다 (`stage_tolerance`).
"""
function FlowSimulation(grid::StaggeredGrid, boundaries::DomainBoundaries; nu::Real, density::Real=1.0,
                        shape=nothing, scheme::ConvectionScheme=QuickScheme(), cfl::Real=0.5,
                        reference_velocity::Real=1.0, initial_velocity=(0.0, 0.0, 0.0),
                        poisson_tolerance=nothing, epsilon_m=nothing, motion=nothing, heat=nothing,
                        viscosity_model=nothing, porous_zones=PorousZone[], fixed_shape=nothing, polymer_model=nothing, acceleration=(0.0, 0.0, 0.0))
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
    if fixed_shape !== nothing && motion === nothing
        throw(ArgumentError("a fixed shape needs a moving body; without a motion, join it to the shape"))
    end
    check_single_layers(grid, boundaries)
    wrapped = periodic_axes(boundaries)
    if !isempty(wrapped) && heat !== nothing
        throw(ArgumentError("the temperature is not available with periodic boundaries"))
    end
    if polymer_model !== nothing && (shape !== nothing || heat !== nothing || viscosity_model !== nothing || !isempty(porous_zones))
        throw(ArgumentError("a viscoelastic fluid cannot be combined with a body, temperature, a viscosity model or porous zones"))
    end
    epsilon = epsilon_m === nothing ? grid.h : epsilon_m
    body_now = motion === nothing ? shape : MovingShape(shape, motion, 0.0)
    body = shape === nothing ? empty_body(grid) : measure_body(grid, body_now; epsilon_m=epsilon)
    region = CartesianIndices((1:0, 1:0, 1:0))
    fixed = nothing
    if motion !== nothing
        # 처음 위치의 몸 속도 V(x, 0)를 채운다 (μ₀, μ₁은 같은 값으로 다시 잰다).
        # 멈춘 몸이 있으면 그 계수를 모든 칸에 먼저 놓는다.
        if fixed_shape !== nothing
            fixed = FixedBody(grid, fixed_shape; epsilon_m=epsilon)
            region = CartesianIndices(array_size(grid))
        end
        region = update_moving_body!(body, grid, body_now, region, fixed)
    end
    u = vector_field(grid)
    set_initial_velocity!(u, grid, initial_velocity)
    tolerance = poisson_tolerance === nothing ? 1e-6 * reference_velocity : Float64(poisson_tolerance)
    poisson = MultigridPoisson(grid, body.fluid_fraction; periodic_axes=wrapped)
    simulation = FlowSimulation(grid, boundaries, Float64(nu), Float64(density), body, scheme,
        u, similar(u), similar(u), similar(u), similar(u),
        scalar_field(grid), scalar_field(grid), scalar_field(grid), scalar_field(grid),
        poisson, 0.0, 0, Float64(cfl), Float64(reference_velocity), tolerance, 0.0, 0,
        shape, motion, region, heat,
        viscosity_model === nothing ? nothing : BoxViscosity(grid, viscosity_model),
        isempty(porous_zones) ? nothing : BoxPorosity(grid, porous_zones), fixed,
        is_turning(motion) ? BodyExchange(grid) : nothing,
        polymer_model === nothing ? nothing : BoxPolymer(grid, polymer_model, wrapped), Tuple(Float64.(acceleration)))
    apply_velocity_bc!(simulation.u, grid, boundaries, 0.0)
    apply_bdim!(simulation.u, simulation.u, body, grid, simulation.scratch)
    project!(simulation, simulation.potential_predictor)
    apply_tangential_bc!(simulation.u, grid, boundaries, 0.0)
    current_viscosity!(simulation, simulation.viscosity)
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

    dt = CFL / (Σ_d max|u_d| / h + 6 ν / h² + ν D + F |u| / 2 + 1/λ + √(3 (ν_p/λ + τ)) / h)

ν 항은 3D 확산의 안정 한계 ν dt / h² ≤ 1/6에서 온다. max|u_d|는 U_ref보다 작지 않게 한다.
온도를 풀면 ν 자리에 ν와 열확산율 α 가운데 큰 값을 쓴다. 점성이 변하면 마지막으로 잰 점성 가운데 가장 큰 값을 쓴다.
D와 F는 다공질 구역의 저항 (`PorousZone`), λ, ν_p, τ는 점탄성 유체의 값 (`BoxPolymer`)이다.
"""
function stable_time_step(simulation::FlowSimulation)
    h = simulation.grid.h
    speed_sum = 0.0
    for d in 1:3
        largest = maximum(abs, view(simulation.u, :, :, :, d))
        speed_sum += max(largest, simulation.reference_velocity / sqrt(3.0))
    end
    nu = simulation.viscosity === nothing ? simulation.nu : simulation.viscosity.largest
    diffusivity = simulation.heat === nothing ? nu : max(nu, simulation.heat.diffusivity)
    return simulation.cfl / (speed_sum / h + 6 * diffusivity / h^2 + largest_drag_rate(simulation.porosity, nu, speed_sum) + polymer_rate_limit(simulation.polymer, h))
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
    project!(simulation, potential; tolerance=simulation.poisson_tolerance) -> (iterations, residual)

투영: ∇·(μ₀ ∇φ) = ∇·u를 풀고 u ← u − μ₀ ∇φ. φ는 `potential` (m²/s, 이전 값이 초기 추정)이다.
"""
function project!(simulation, potential; tolerance::Real=simulation.poisson_tolerance)
    grid = simulation.grid
    h = grid.h
    source = simulation.divergence_source
    divergence_source!(source, simulation.u, grid)
    iterations, residual = solve_poisson!(simulation.poisson, potential, source;
                                          tolerance=tolerance * h)
    wrap_level!(potential, simulation.poisson.levels[1])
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

# 압력은 p = 2 φ/dt이므로 φ의 오차가 같으면 시간 간격이 짧을수록 압력의 오차가 커진다.
# 점성이 시간 간격을 정하는 흐름에서는 대류가 정하는 간격 (CFL h / (√3 U_ref))에 견준 비율만큼 한계를 줄인다.
stage_tolerance(simulation::FlowSimulation, dt::Real) =
    simulation.poisson_tolerance * min(1.0, sqrt(3.0) * simulation.reference_velocity * dt / (simulation.cfl * simulation.grid.h))

"""
    step!(simulation; dt=stable_time_step(simulation)) -> simulation

한 시간 간격 전진 (Heun 예측-보정, 단계마다 BDIM과 투영):

0. 움직이는 몸이면 몸을 tⁿ⁺¹ 위치로 옮긴다 (`move_body!`)
1. 예측: u* = u⁰ + dt r(u⁰), 경계 조건, BDIM, 투영 (φ₁ ≈ dt p)
2. 보정: u = (u* + B(u⁰ + dt r(u*))) / 2, 투영 (φ₂ ≈ dt p / 2). B는 경계 조건 + BDIM
   (WaterLily.jl과 같은 순서: 이미 BDIM을 거친 u*에 μ₀를 다시 곱하지 않는다)
3. 압력 p = 2 φ₂ / dt

r(u)는 대류·확산 항 (`momentum_rhs!`)이고, 온도를 풀면 부력 (`add_buoyancy!`), 다공질 구역이 있으면 그 저항 (`add_porous_drag!`), 점탄성 유체면 응력 (`add_polymer_stress!`)을 더한다. 온도와 응력은 같은 두 단계로 전진한다. 정상 상태에서 해는 dt와 무관하다.
"""
function step!(simulation::FlowSimulation; dt::Real=stable_time_step(simulation))
    grid = simulation.grid
    next_time = simulation.time + dt
    simulation.last_poisson_iterations = 0
    tolerance = stage_tolerance(simulation, dt)
    simulation.u_start .= simulation.u
    start_exchange!(simulation.exchange)
    if simulation.motion !== nothing
        move_body!(simulation, next_time)
    end

    # 1. 예측
    viscosity = current_viscosity!(simulation, simulation.viscosity)
    momentum_rhs!(simulation.rhs_start, simulation.u_start, grid, viscosity, simulation.scheme)
    add_porous_drag!(simulation.rhs_start, simulation.porosity, viscosity, simulation.u_start, grid)
    add_buoyancy!(simulation.rhs_start, simulation.heat, grid)
    add_polymer_stress!(simulation.rhs_start, simulation.polymer, grid)
    add_acceleration!(simulation.rhs_start, simulation.acceleration)
    predict_heat!(simulation.heat, simulation, dt)
    predict_polymer!(simulation.polymer, simulation.u, grid, dt)
    @. simulation.u = simulation.u_start + dt * simulation.rhs_start
    finish_stage!(simulation, next_time)
    simulation.potential_predictor .= simulation.pressure .* dt
    project!(simulation, simulation.potential_predictor; tolerance=tolerance)
    exchange_pressure!(simulation.exchange, simulation, simulation.potential_predictor, 0.5)
    apply_tangential_bc!(simulation.u, grid, simulation.boundaries, next_time)

    # 2. 보정: u = (u* + B(u⁰ + dt r(u*))) / 2. B는 경계 조건 + BDIM이다.
    #    u*는 이미 BDIM을 거쳤으므로 평균 전에 다시 BDIM을 걸지 않는다 (전이층에서 μ₀를 두 번 곱하지 않게).
    corrected = simulation.rhs_predicted
    viscosity = current_viscosity!(simulation, simulation.viscosity)
    momentum_rhs!(corrected, simulation.u, grid, viscosity, simulation.scheme)
    add_porous_drag!(corrected, simulation.porosity, viscosity, simulation.u, grid)
    add_buoyancy!(corrected, simulation.heat, grid)
    add_polymer_stress!(corrected, simulation.polymer, grid)
    add_acceleration!(corrected, simulation.acceleration)
    correct_heat!(simulation.heat, simulation, dt)
    correct_polymer!(simulation.polymer, simulation.u, grid, dt)
    @. corrected = simulation.u_start + dt * corrected
    apply_velocity_bc!(corrected, grid, simulation.boundaries, next_time)
    apply_exchanged_bdim!(simulation, corrected, 0.5)
    @. simulation.u = 0.5 * (simulation.u + corrected)
    apply_velocity_bc!(simulation.u, grid, simulation.boundaries, next_time)
    simulation.potential_corrector .= simulation.pressure .* (dt / 2)
    project!(simulation, simulation.potential_corrector; tolerance=tolerance)
    exchange_pressure!(simulation.exchange, simulation, simulation.potential_corrector, 1.0)
    apply_tangential_bc!(simulation.u, grid, simulation.boundaries, next_time)
    @. simulation.pressure = simulation.potential_corrector * 2 / dt
    fill_pressure_ghosts!(simulation.pressure, grid)
    wrap_level!(simulation.pressure, simulation.poisson.levels[1])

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
    simulation.body_region = update_moving_body!(simulation.body, simulation.grid, moving, simulation.body_region, simulation.fixed)
    update_coefficients!(simulation.poisson, simulation.body.fluid_fraction)
    return simulation
end

function add_acceleration!(rhs, acceleration)
    for d in 1:3
        if acceleration[d] != 0
            view(rhs, :, :, :, d) .+= acceleration[d]
        end
    end
    return rhs
end

function finish_stage!(simulation::FlowSimulation, time::Real)
    apply_velocity_bc!(simulation.u, simulation.grid, simulation.boundaries, time)
    apply_exchanged_bdim!(simulation, simulation.u, 0.5)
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
        remaining = end_time - simulation.time
        if remaining <= 1e-14 * max(1.0, end_time)
            break
        end
        # 마지막 단계만 아주 짧으면 압력 p = 2 φ/Δt가 튄다. 남은 시간을 같은 길이의 단계로 나눠 끝 시각에 맞춘다.
        dt = remaining / ceil(remaining / stable_time_step(simulation))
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

# 점성이 변하는 상자 유동의 점성 (힘을 잴 때 쓴다).
viscosity_at_rate(simulation::FlowSimulation, rate::Real) =
    simulation.viscosity === nothing ? simulation.nu : simulation.viscosity.model(rate)

viscosity_at(simulation::FlowSimulation, position) =
    simulation.viscosity === nothing ? simulation.nu : simulation.viscosity.model(strain_rate_at(simulation, position))
