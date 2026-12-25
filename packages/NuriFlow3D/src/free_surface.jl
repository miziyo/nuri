# 자유 수면 유동: 액체와 기체 두 유체의 비압축성 Navier–Stokes (한 유체 식).
#   ∂(ρu)/∂t + ∇·(ρu u) = −∇p + ∇·(μ(∇u + ∇uᵀ)) + ρ g + σ κ n δ_s,   ∇·u = 0,   ∂f/∂t + ∇·(u f) = 0
# f는 칸 안 액체의 부피 비율이다. σ는 표면 장력, κ는 수면의 곡률이다 (`surface_tension.jl`).

const POISSON_RELATIVE_TOLERANCE = 1e-7
const GRAVITY_WAVE_FACTOR = 0.5
const VISCOUS_SAFETY = 0.5
const RESOLVED_FULL = 0.99
const SMALLEST_OPEN_SHARE = 1e-3
const CURVATURE_PARTS = 4

"""
    FreeSurfaceSimulation

자유 수면 유동 해석의 상태.

- `grid`, `boundaries` (벽, 미끄럼 벽, 액체 유입 `LiquidInflowBC`, 열린 경계 `OpenBC`, 파도 `WaveBC`, 흡수 `AbsorbingBC`), `fluids` (`FluidPair`), `gravity` g (m/s²)
- `fraction`: 액체 부피 비율 f, `u`: 속도 (m/s), `pressure`: 압력 (Pa, 기준 칸에서 0)
- `body`: 정지한 몸의 BDIM 계수, `shape`: 몸 (없으면 `nothing`)
- `pressure_reference`: 압력을 0으로 두는 칸. 중력 반대쪽으로 가장 먼 기체 칸이다.
- `viscous_rate`: 지난 단계의 점성 감쇠율 최댓값 (1/s). 시간 간격 한계에 쓴다.
- `velocity_lead`: 속도가 수면보다 앞선 시간 (s, 약 Δt/2). `step!` 설명을 본다.
- `entered_volume`, `left_volume`: 처음부터 경계를 지나 들어온 액체와 나간 액체의 부피 (m³)
- `floating`: 떠 있는 몸 (`FloatingBody`, 없으면 `nothing`)
- `surface_tension` σ (N/m, 0이면 끔), `curvature` κ와 지난 단계의 `old_curvature` (1/m, 수면 근처가 아니면 NaN)
- `wall_slopes`: 벽마다 접촉각의 cot θ (`contact_slope`). 0이면 90°다.
- `tank_motion`: 흔들리는 수조의 운동 (`TankMotion`, 없으면 `nothing`). 있으면 자리와 속도는 모두 수조 좌표의 값이다.
"""
mutable struct FreeSurfaceSimulation
    grid::StaggeredGrid
    boundaries::DomainBoundaries
    fluids::FluidPair
    gravity::NTuple{3, Float64}
    body::BodyCoefficients
    shape::Union{Nothing, Shape}
    fraction::Array{Float64, 3}
    fraction_work::Array{Float64, 3}
    compression::Array{Float64, 3}
    volume_flux::Array{Float64, 3}
    viscosity::Array{Float64, 3}
    u::Array{Float64, 4}
    u_work::Array{Float64, 4}
    transport_u::Array{Float64, 4}
    scratch::Array{Float64, 4}
    face_coefficient::Array{Float64, 4}
    lower_share::Array{Float64, 4}
    upper_share::Array{Float64, 4}
    pressure::Array{Float64, 3}
    potential::Array{Float64, 3}
    divergence_source::Array{Float64, 3}
    poisson::MultigridPoisson
    pressure_reference::CartesianIndex{3}
    reference_velocity::Float64
    poisson_tolerance::Float64
    cfl::Float64
    viscous_rate::Float64
    velocity_lead::Float64
    time::Float64
    steps::Int
    last_dt::Float64
    last_poisson_iterations::Int
    entered_volume::Float64
    left_volume::Float64
    floating::Union{Nothing, FloatingBody}
    surface_tension::Float64
    curvature::Array{Float64, 3}
    old_curvature::Array{Float64, 3}
    column_work::Array{Float64, 3}
    tank_motion::Union{Nothing, TankMotion}
    wall_slopes::WallSlopes
end

"""
    GroundedShape(shape, shifts)

수조 벽에 놓인 몸을 벽 바깥으로 늘인 도형: 원래 도형과 벽 쪽으로 옮긴 복사본들의 합집합이다.

    d(x) = min(d₀(x), min_i d₀(x − s_i))

바닥에 놓인 상자의 부호 거리는 바닥면에서 0이다. 그대로 쓰면 BDIM이 몸과 바닥 사이에 물이 새는 얇은 층을 만든다.
"""
struct GroundedShape{S <: Shape} <: Shape
    shape::S
    shifts::Vector{NTuple{3, Float64}}
end

function NuriGeometry.signed_distance(grounded::GroundedShape, x)
    distance = signed_distance(grounded.shape, x)
    for shift in grounded.shifts
        moved = (x[1] - shift[1], x[2] - shift[2], x[3] - shift[3])
        distance = min(distance, signed_distance(grounded.shape, moved))
    end
    return distance
end

NuriGeometry.bounding_box(grounded::GroundedShape) = bounding_box(grounded.shape)

"""
    ground_shape(shape, grid) -> Shape

몸의 상자가 영역 경계 면에 닿으면 (반 칸 안) 그 면 바깥으로 3칸 옮긴 복사본을 더한다. 닿은 면이 없으면 그대로 돌려준다.
"""
function ground_shape(shape::Shape, grid::StaggeredGrid)
    box = bounding_box(shape)
    upper = domain_upper(grid)
    distance = 3 * grid.h
    shifts = NTuple{3, Float64}[]
    for axis in 1:3
        if box.lo[axis] <= grid.origin[axis] + grid.h / 2
            push!(shifts, ntuple(d -> d == axis ? -distance : 0.0, 3))
        end
        if box.hi[axis] >= upper[axis] - grid.h / 2
            push!(shifts, ntuple(d -> d == axis ? distance : 0.0, 3))
        end
    end
    return isempty(shifts) ? shape : GroundedShape(shape, shifts)
end

"""
    measure_slip_body(grid, shape) -> BodyCoefficients

자유 수면 유동에서 쓰는 몸 계수: 속도 면마다 몸에 가리지 않은 **넓이 비율** A (0~1)를 `fluid_fraction`에 넣는다.
벽을 뚫는 유량만 막고 벽을 따라가는 속도는 줄이지 않는다 (미끄럼 벽). μ₁ = 0이다.

A는 면 중심의 부호 거리 d (유체 쪽 양수)와 단위 법선 n으로 만든 평면이 면 (한 변 h의 정사각형)을 자른 넓이다:

    A = |{(a, b) ∈ [−1/2, 1/2]² : d/h + n_a a + n_b b > 0}|     (a, b는 면 안의 두 방향)

저장하는 속도 u는 면 전체로 평균한 속도 (유량/h²)다. 유체의 진짜 속도는 u/A이고, 운동량은 이 값으로 나른다
(`transport!`). 그래서 일부만 열린 면에서도 정상 흐름이 속도를 잃지 않는다. A를 단계마다 곱하기만 하면
둥근 벽을 지나는 물이 저항을 받아 위어 유량이 6% 작게 나왔다. 점착 벽 BDIM (`measure_body`)도 같은 이유로 쓰지 않는다:
물의 실제 경계층은 √(ν t) ≈ 1 mm로 칸보다 훨씬 얇다.
"""
function measure_slip_body(grid::StaggeredGrid, shape::Shape)
    h = grid.h
    fraction = ones((array_size(grid)..., 3))
    moment = zeros((array_size(grid)..., 3, 3))
    threaded_slabs(CartesianIndices(array_size(grid))) do cell
        for d in 1:3
            position = face_center(grid, cell, d)
            distance = signed_distance(shape, position)
            # 면의 가장 먼 점은 중심에서 h/√2 떨어져 있다.
            if distance >= h
                continue
            elseif distance <= -h
                fraction[cell, d] = 0.0
            else
                fraction[cell, d] = open_face_share(distance / h, distance_gradient(shape, position, h / 4), d)
            end
        end
    end
    return BodyCoefficients(fraction, moment, vector_field(grid), true, h)
end

# 면 (수직 방향 `axis`)에서 부호 거리가 양수인 넓이 비율. `distance`는 칸 폭으로 나눈 값이다.
function open_face_share(distance::Float64, normal, axis::Integer)
    a, b = axis == 1 ? (2, 3) : axis == 2 ? (1, 3) : (1, 2)
    if abs(normal[a]) + abs(normal[b]) < 1e-9
        return distance > 1e-9 ? 1.0 : 0.0
    end
    # 몸 쪽 (d ≤ 0): −n·x ≥ d이므로 유체 쪽은 (−n)·x < d. 단위 칸 좌표 (0~1)로 옮긴다.
    outward = (-normal[a], -normal[b], 0.0)
    share = plane_volume(outward, distance + (outward[1] + outward[2]) / 2)
    return share < SMALLEST_OPEN_SHARE ? 0.0 : share
end

"""
    FreeSurfaceSimulation(grid, boundaries, liquid; fluids, gravity=(0, 0, -9.81), shape=nothing,
                          cfl=0.4, initial_velocity=(0, 0, 0), reference_velocity=nothing, floating=nothing, surface_tension=0, contact_angle_deg=90,
                          tank_motion=nothing)

처음 액체 영역 `liquid`에서 해석 상태를 만든다. `liquid`는 도형 (`Shape`, 안쪽이 액체)이거나
칸마다의 부피 비율을 주는 함수 `(center, h) -> f`이다.
`cfl` C는 Σ_d |u_d| Δt/h의 한계이고 0.5 이하여야 한다 (Weymouth·Yue 2010의 부피 비율 한계).
벽에 닿은 몸은 벽 바깥으로 늘여서 잰다 (`ground_shape`). 몸의 벽은 미끄럼 벽이다 (`measure_slip_body`).
`floating`은 물에 떠 있는 몸 (`FloatingBody`)이다. 처음 액체 영역은 몸이 없는 것처럼 정한다.
`surface_tension`은 표면 장력 σ (N/m)다. `contact_angle_deg`는 점착 벽 (`VelocityBC`)의 접촉각 (도, 액체 쪽)이다. 미끄럼 벽과 몸에서는 늘 90°다.
`tank_motion` (`TankMotion`)을 주면 수조가 흔들린다. 닫힌 수조에서만 쓴다. 처음 물은 바깥에서 멈춰 있다.
기준 속도의 기본값은 √(|g| L) (L은 중력 방향 영역 길이), 처음 속도, √(σ/(ρ_l ℓ)) (ℓ은 영역의 짧은 변) 가운데 큰 값이다.
"""
function FreeSurfaceSimulation(grid::StaggeredGrid, boundaries::DomainBoundaries, liquid; fluids::FluidPair,
                               gravity=(0.0, 0.0, -9.81), shape=nothing, cfl::Real=0.4,
                               initial_velocity=(0.0, 0.0, 0.0), reference_velocity=nothing,
                               floating::Union{Nothing, FloatingBody}=nothing, surface_tension::Real=0.0, contact_angle_deg::Real=90.0,
                               tank_motion::Union{Nothing, TankMotion}=nothing)
    check_fluids(fluids)
    check_single_layers(grid, boundaries)
    check_free_surface_boundaries(boundaries, gravity)
    check_tank_motion(tank_motion, boundaries, floating, initial_velocity)
    if cfl <= 0 || cfl > 0.5
        throw(ArgumentError("cfl must be in (0, 0.5] for the volume fraction transport, got $(cfl)"))
    end
    if surface_tension < 0
        throw(ArgumentError("surface tension must not be negative, got $(surface_tension)"))
    end
    if contact_angle_deg < 1 || contact_angle_deg > 179
        throw(ArgumentError("contact_angle_deg must be between 1 and 179, got $(contact_angle_deg)"))
    end
    if contact_angle_deg != 90 && surface_tension == 0
        throw(ArgumentError("a contact angle needs surface tension"))
    end
    gravity_vector = (Float64(gravity[1]), Float64(gravity[2]), Float64(gravity[3]))
    body = shape === nothing ? empty_body(grid) : measure_slip_body(grid, ground_shape(shape, grid))
    if floating !== nothing
        attach_floating_body!(body, floating, grid)
    end
    fraction = scalar_field(grid)
    set_liquid_fraction!(fraction, grid, liquid; parts=surface_tension > 0 ? CURVATURE_PARTS : 1)
    if floating !== nothing
        floating.initial_liquid = outer_liquid_cells(fraction, floating, grid)
    end
    u = vector_field(grid)
    set_initial_velocity!(u, grid, tank_motion === nothing ? initial_velocity : resting_liquid_velocity(tank_motion))
    speed = reference_velocity === nothing ? automatic_reference_velocity(grid, gravity_vector, u, Float64(surface_tension) / fluids.liquid_density) : Float64(reference_velocity)
    if speed <= 0
        throw(ArgumentError("a free surface run needs gravity, surface tension, an initial velocity or a positive reference_velocity"))
    end
    face_coefficient = ones((array_size(grid)..., 3))
    simulation = FreeSurfaceSimulation(grid, boundaries, fluids, gravity_vector, body, shape,
        fraction, similar(fraction), similar(fraction), scalar_field(grid), scalar_field(grid),
        u, similar(u), similar(u), similar(u), face_coefficient,
        vector_field(grid), vector_field(grid),
        scalar_field(grid), scalar_field(grid), scalar_field(grid),
        MultigridPoisson(grid, face_coefficient; fixed_pressure_sides=open_sides(boundaries)), CartesianIndex(2, 2, 2), speed,
        POISSON_RELATIVE_TOLERANCE * speed, Float64(cfl), 0.0, 0.0, 0.0, 0, 0.0, 0, 0.0, 0.0, floating,
        Float64(surface_tension), fill(NaN, array_size(grid)), scalar_field(grid), scalar_field(grid), tank_motion,
        wall_contact_slopes(boundaries, contact_angle_deg))
    simulation.pressure_reference = highest_gas_cell(simulation)
    simulation.viscous_rate = viscous_rate(simulation)
    follow_inflow_surface!(simulation)
    apply_velocity_bc!(u, grid, boundaries, 0.0)
    close_body_faces!(simulation)
    extrapolate_open_faces!(simulation)
    update_density_coefficients!(simulation)
    project_free_surface!(simulation)
    apply_velocity_bc!(u, grid, boundaries, 0.0)
    simulation.potential .= 0.0
    return simulation
end

# 경계 면마다 cot θ. 점착 벽에만 접촉각을 준다.
function wall_contact_slopes(boundaries::DomainBoundaries, contact_angle_deg::Real)
    slope = contact_slope(contact_angle_deg)
    wall_slope(condition) = condition isa VelocityBC ? slope : 0.0
    return ntuple(axis -> (wall_slope(boundaries.lower[axis]), wall_slope(boundaries.upper[axis])), 3)
end

# 흔들리는 수조는 닫힌 수조에서만 푼다. 떠 있는 몸과 처음 속도는 함께 쓸 수 없다.
function check_tank_motion(motion, boundaries::DomainBoundaries, floating, initial_velocity)
    if motion === nothing
        return nothing
    end
    is_closed(condition) = condition isa SlipBC || (condition isa VelocityBC && condition.velocity isa ConstantVelocity)
    if !all(is_closed, (boundaries.lower..., boundaries.upper...))
        throw(ArgumentError("a moving tank must be closed: use only wall and slip boundaries"))
    end
    if floating !== nothing
        throw(ArgumentError("a moving tank cannot hold a floating body yet"))
    end
    if initial_velocity != (0.0, 0.0, 0.0)
        throw(ArgumentError("a moving tank starts with liquid at rest outside the tank; remove the initial velocity"))
    end
    return nothing
end

# 시각 `time`의 수조 좌표. 수조가 움직이지 않으면 중력만 있다.
function current_frame(simulation::FreeSurfaceSimulation, time::Float64)
    motion = simulation.tank_motion
    return motion === nothing ? still_frame(simulation.gravity) : tank_frame(motion, simulation.gravity, time)
end

function check_fluids(fluids::FluidPair)
    if fluids.liquid_density <= 0 || fluids.gas_density <= 0
        throw(ArgumentError("liquid and gas densities must be positive"))
    end
    if fluids.liquid_viscosity <= 0 || fluids.gas_viscosity <= 0
        throw(ArgumentError("liquid and gas viscosities must be positive"))
    end
    if fluids.liquid_density < fluids.gas_density
        throw(ArgumentError("liquid density $(fluids.liquid_density) must not be smaller than gas density $(fluids.gas_density)"))
    end
    return nothing
end

# 중력이 좌표축 하나의 음의 방향인가
points_down(gravity) = count(!=(0), gravity) == 1 && minimum(gravity) < 0

# 자유 수면에서 쓸 수 있는 경계 조건인지 본다. 들어오는 유체의 액체 비율을 모르는 조건은 오류를 낸다.
function check_free_surface_boundaries(boundaries::DomainBoundaries, gravity)
    conditions = (boundaries.lower..., boundaries.upper...)
    has_inflow = any(condition -> condition isa LiquidInflowBC || condition isa WaveBC, conditions)
    has_open = any(condition -> condition isa OpenBC, conditions)
    if has_inflow && !has_open
        throw(ArgumentError("liquid inflow and waves need at least one open boundary where gas or liquid can leave"))
    end
    if has_open && count(!=(0), gravity) != 1
        throw(ArgumentError("open boundaries need gravity along one coordinate axis, got $(gravity)"))
    end
    for condition in conditions
        if condition isa LiquidInflowBC && condition.speed < 0
            throw(ArgumentError("liquid inflow speed must not be negative, got $(condition.speed)"))
        end
        if condition isa LiquidInflowBC && condition.follow_surface && !points_down(gravity)
            throw(ArgumentError("an inflow that follows the surface needs gravity along a negative axis direction, got $(gravity)"))
        end
        if condition isa SlipBC || condition isa LiquidInflowBC || condition isa OpenBC || condition isa WaveBC || condition isa AbsorbingBC
            continue
        end
        if condition isa VelocityBC && condition.velocity isa ConstantVelocity
            continue
        end
        throw(ArgumentError("free surface flow supports only wall, slip, liquid inflow, open, wave and absorbing boundaries"))
    end
    vertical = argmax(abs.(gravity))
    for condition in (boundaries.lower[vertical], boundaries.upper[vertical])
        if condition isa LiquidInflowBC && condition.follow_surface
            throw(ArgumentError("an inflow that follows the surface must be on a side face"))
        end
    end
    for (condition, axis, side) in relaxation_zones(boundaries)
        if count(!=(0), gravity) != 1 || axis == vertical
            throw(ArgumentError("wave and absorbing boundaries need gravity along one axis and must be on a side face"))
        end
        if condition isa WaveBC && (condition.vertical != vertical || condition.upward * gravity[vertical] >= 0)
            throw(ArgumentError("the wave boundary's vertical axis does not point against gravity $(gravity)"))
        end
        if condition.zone_length <= 0 || zone_period(condition) <= 0
            throw(ArgumentError("a relaxation zone needs positive length and period, got $(condition.zone_length) m, $(zone_period(condition)) s"))
        end
    end
    for axis in 1:3
        for condition in (boundaries.lower[axis], boundaries.upper[axis])
            if condition isa VelocityBC && condition.velocity.value[axis] != 0
                throw(ArgumentError("free surface flow does not support flow through the boundary normal to axis $(axis)"))
            end
        end
    end
    return nothing
end

function automatic_reference_velocity(grid::StaggeredGrid, gravity, u, kinematic_tension::Float64)
    longest = 0.0
    for d in 1:3
        longest += abs(gravity[d]) * grid.dims[d] * grid.h
    end
    return max(sqrt(longest), maximum(abs, u), sqrt(kinematic_tension / (minimum(grid.dims) * grid.h)))
end

"""
    set_liquid_fraction!(fraction, grid, liquid; parts=1)

처음 부피 비율을 채운다. 도형이면 칸 중심의 부호 거리 d (안쪽 음수)와 법선 n = ∇d로 칸 안 경계면을
평면으로 보고 부피를 잰다: f = V(n, α), α = Σ n_i/2 − d/h. 평면 경계면 (정지 수면)에서 정확하다.
`parts`를 주면 칸을 방향마다 그 수로 나눠 잰다. 평면으로 보면 굽은 수면의 부피가 약 κh/24만큼 틀리고, 높이 함수 곡률은
칸을 줄여도 2% 틀린 채로 남는다. 표면 장력이 있으면 `CURVATURE_PARTS`를 쓴다.
"""
function set_liquid_fraction!(fraction, grid::StaggeredGrid, liquid::Shape; parts::Integer=1)
    h = grid.h
    threaded_slabs(interior_cells(grid)) do cell
        center = cell_center(grid, cell)
        distance = signed_distance(liquid, center)
        if distance >= h * sqrt(3.0) / 2
            fraction[cell] = 0.0
        elseif distance <= -h * sqrt(3.0) / 2
            fraction[cell] = 1.0
        else
            fraction[cell] = divided_liquid_share(liquid, center, h, parts)
        end
    end
    return fill_scalar_ghosts!(fraction, grid)
end

# 칸을 parts³개로 나눠 평면으로 잰 액체 비율의 평균.
function divided_liquid_share(liquid::Shape, center, h::Float64, parts::Integer)
    small = h / parts
    total = 0.0
    for part in CartesianIndices((1:parts, 1:parts, 1:parts))
        point = parts == 1 ? center : ntuple(a -> center[a] + (part[a] - (parts + 1) / 2) * small, 3)
        distance = signed_distance(liquid, point)
        normal = distance_gradient(liquid, point, small / 100)
        total += plane_volume(normal, (normal[1] + normal[2] + normal[3]) / 2 - distance / small)
    end
    return total / parts^3
end

function set_liquid_fraction!(fraction, grid::StaggeredGrid, liquid; parts::Integer=1)
    for cell in interior_cells(grid)
        fraction[cell] = clamp(Float64(liquid(cell_center(grid, cell), grid.h)), 0.0, 1.0)
    end
    return fill_scalar_ghosts!(fraction, grid)
end

"""
    liquid_below_level(gravity_axis, level) -> function

수평 수면: 축 `gravity_axis` 좌표가 `level` (m)보다 낮은 부분이 액체다. 칸의 부피 비율은 정확하다:
f = clamp((level − x_아래)/h, 0, 1).
"""
function liquid_below_level(gravity_axis::Integer, level::Real)
    return (center, h) -> (level - (center[gravity_axis] - h / 2)) / h
end

# 칸의 유체 비율: 여섯 면 μ₀의 평균.
function cell_fluid_fraction(body::BodyCoefficients, cell::CartesianIndex{3})
    total = 0.0
    for d in 1:3
        total += body.fluid_fraction[cell, d] + body.fluid_fraction[cell + unit_offset(d), d]
    end
    return total / 6
end

# 중력 반대쪽으로 가장 먼, 몸 밖의 기체 칸. 기체가 없으면 가장 먼 칸.
function highest_gas_cell(simulation::FreeSurfaceSimulation)
    best = CartesianIndex(2, 2, 2)
    best_score = -Inf
    for cell in interior_cells(simulation.grid)
        center = cell_center(simulation.grid, cell)
        score = 0.0
        for d in 1:3
            score -= simulation.gravity[d] * center[d]
        end
        if simulation.fraction[cell] > 0.5 || cell_fluid_fraction(simulation.body, cell) < 1
            score -= 1e6 * (1 + abs(score))
        end
        if score > best_score
            best_score = score
            best = cell
        end
    end
    return best
end

"""
    stable_time_step(simulation::FreeSurfaceSimulation) -> Float64

다섯 한계 가운데 작은 값 (s):

- 이송: C h / max_칸 Σ_d |u_d|
- 중력파: ½ √(h/|g|) (흔들리는 수조에서는 겉보기 힘을 더한 가속도). 칸 크기 파동의 진동수 √(π g/h)를 따라가는 한계다.
- 표면 장력: `capillary_time_step`
- 점성: ½ / (면마다의 점성 감쇠율 최댓값)
- 지난 간격의 1.5배 (처음 단계 뒤): 정지 상태에서 갑자기 빨라지는 흐름
"""
function stable_time_step(simulation::FreeSurfaceSimulation)
    grid = simulation.grid
    h = grid.h
    fastest = largest_cell_speed(simulation.u, grid)
    dt = simulation.cfl * h / max(fastest, 1e-3 * simulation.reference_velocity)
    gravity_size = largest_acceleration(current_frame(simulation, simulation.time), grid)
    if gravity_size > 0
        dt = min(dt, GRAVITY_WAVE_FACTOR * sqrt(h / gravity_size))
    end
    dt = min(dt, capillary_time_step(simulation.fluids, simulation.surface_tension, h))
    if simulation.viscous_rate > 0
        dt = min(dt, VISCOUS_SAFETY / simulation.viscous_rate)
    end
    if simulation.last_dt > 0
        dt = min(dt, 1.5 * simulation.last_dt)
    end
    return dt
end

# 영역의 꼭짓점 가운데 가장 큰 가속도 (m/s²). 멈춘 수조에서는 |g|다.
function largest_acceleration(frame::TankFrame, grid::StaggeredGrid)
    corners = Iterators.product(zip(grid.origin, domain_upper(grid))...)
    return maximum(norm3(ntuple(d -> frame_acceleration(frame, corner, d), 3)) for corner in corners)
end

# max_칸 Σ_d max(|u_d 아래 면|, |u_d 위 면|).
function largest_cell_speed(u, grid::StaggeredGrid)
    slab_maximum = zeros(grid.dims[3] + 2)
    threaded_slabs(interior_cells(grid)) do cell
        total = 0.0
        @inbounds for d in 1:3
            total += max(abs(u[cell, d]), abs(u[cell + unit_offset(d), d]))
        end
        @inbounds slab_maximum[cell[3]] = max(slab_maximum[cell[3]], total)
    end
    return maximum(slab_maximum)
end

"""
    step!(simulation::FreeSurfaceSimulation; dt=stable_time_step(simulation)) -> simulation

한 시간 간격 전진:

1. 수송: 방향마다 f와 운동량을 같은 유량으로 나른다 (`sweep_fraction!`, `sweep_momentum!`). 나르는 속도는 uⁿ이다.
2. 힘: 새 밀도 ρⁿ⁺¹로 점성력과 중력 Δt g를 더한다.
3. 경계 조건과 몸 (BDIM).
4. 투영: ∇·((μ₀/ρ_s) ∇p) = ∇·u*/Δt, uⁿ⁺¹ = u* − Δt (μ₀/ρ_s) ∇p. ρ_s는 새 수면에서 잰다 (`update_density_coefficients!`).

수면은 uⁿ으로 옮기고 속도는 새 수면의 압력으로 고친다. 중력파에 대해 심플렉틱 Euler 방법이라
진폭이 저절로 커지지 않고 진동수 오차는 Δt²에 비례한다. 이 순서에서 속도는 수면보다 Δt/2 앞선 시각의 값이다.
그래서 첫 단계 앞에 2~4를 Δt/2만큼 한 번 더 한다. 빼면 수면 운동이 Δt/2만큼 늦어진다.
간격이 바뀌면 힘을 주는 시간을 조절해 앞선 시간을 Δt/2로 맞춘다 (`velocity_lead`).
"""
function step!(simulation::FreeSurfaceSimulation; dt::Real=stable_time_step(simulation))
    next_time = simulation.time + dt
    simulation.last_poisson_iterations = 0
    if simulation.steps == 0
        restore_open_velocity!(simulation)
        apply_forces_and_project!(simulation, dt / 2, simulation.time)
        simulation.velocity_lead = dt / 2
    end
    transport!(simulation, Float64(dt), next_time)
    move_floating_body!(simulation, Float64(dt))
    relax_waves!(simulation, Float64(dt), next_time)
    follow_inflow_surface!(simulation)
    # 수송 뒤 속도가 앞선 시간은 lead − Δt다. 다시 Δt/2 앞서게 만든다. 간격이 일정하면 kick = Δt이다.
    kick = max(dt / 2, dt + dt / 2 - simulation.velocity_lead)
    apply_forces_and_project!(simulation, kick, next_time)
    simulation.velocity_lead += kick - dt
    simulation.time = next_time
    simulation.steps += 1
    simulation.last_dt = dt
    return simulation
end

# 힘 (점성, 중력), 경계 조건, 몸, 투영을 간격 dt 동안 한다. 밀도는 지금 부피 비율에서 만든다.
function apply_forces_and_project!(simulation::FreeSurfaceSimulation, dt::Float64, time::Float64)
    grid = simulation.grid
    frame = current_frame(simulation, time)
    add_body_forces!(simulation, dt, frame)
    if simulation.floating !== nothing
        push_body!(simulation.floating, simulation.gravity, dt)
    end
    apply_velocity_bc!(simulation.u, grid, simulation.boundaries, time)
    close_body_faces!(simulation)
    update_density_coefficients!(simulation)
    extrapolate_open_faces!(simulation)
    add_surface_tension!(simulation, dt, frame)
    # φ = Δt p/ρ_g. 지난 압력에서 시작한다.
    to_potential = dt / simulation.fluids.gas_density
    simulation.potential .= simulation.pressure .* to_potential
    set_open_pressure!(simulation, to_potential)
    project_free_surface!(simulation)
    record_body_load!(simulation, dt)
    apply_velocity_bc!(simulation.u, grid, simulation.boundaries, time)
    # 열린 경계가 있으면 압력의 기준은 대기다. 없으면 기준 칸을 0으로 둔다.
    reference = isempty(open_sides(simulation.boundaries)) ? simulation.potential[simulation.pressure_reference] : 0.0
    simulation.pressure .= (simulation.potential .- reference) ./ to_potential
    fill_pressure_ghosts!(simulation.pressure, grid)
    return simulation
end

"""
    add_surface_tension!(simulation, dt, frame)

표면 장력을 속도에 더한다:

    u ← u + (Δt/ρ_g) L σ κ (f(I) − f(I − e))/h

L은 압력 방정식의 면 계수다. 표면 장력이 있으면 L의 밀도는 운동량 검사 체적의 밀도와 같다 (`update_density_coefficients!`).
그래서 κ가 일정하면 압력 p = σ κ f가 이 힘을 정확히 상쇄하고, 물방울이 받는 힘의 합도 0에 가깝다.

- κ에는 지난 단계에서 바뀐 양의 `CURVATURE_LEAD`배를 더한다. 칸 크기 잔물결의 떨림을 줄인다. 큰 물결에는 거의 영향이 없다.
- 두 칸 중심 사이의 정확한 평균 밀도 ρ_θ와 L의 밀도 ρ̄가 다르다. 중력을 Δt g (ρ_θ/ρ̄ − 1)만큼 고쳐서 정지한 물의 압력 차를 정확하게 둔다.
"""
function add_surface_tension!(simulation::FreeSurfaceSimulation, dt::Float64, frame::TankFrame)
    sigma = simulation.surface_tension
    if sigma == 0
        return simulation
    end
    grid = simulation.grid
    fluids = simulation.fluids
    simulation.old_curvature, simulation.curvature = simulation.curvature, simulation.old_curvature
    curvature = measure_curvature!(simulation.curvature, simulation.fraction, grid, simulation.column_work; walls=simulation.wall_slopes)
    old_curvature = simulation.old_curvature
    # 유령 칸은 재지 않는다. 안쪽 면은 안쪽 칸 두 개만 본다.
    function leading_curvature(cell)
        @inbounds value = curvature[cell]
        @inbounds old = old_curvature[cell]
        return isnan(old) ? value : value + CURVATURE_LEAD * (value - old)
    end
    for d in 1:3
        threaded_slabs(free_faces(grid, d)) do cell
            below = cell - unit_offset(d)
            @inbounds upper = clamp(simulation.fraction[cell], 0.0, 1.0)
            @inbounds lower = clamp(simulation.fraction[below], 0.0, 1.0)
            jump = upper - lower
            @inbounds share = 0.5 * (simulation.upper_share[below, d] + simulation.lower_share[cell, d])
            weight = mixture_density(fluids, share) - face_density(fluids, simulation.fraction, cell, d)
            force = frame_acceleration(frame, face_center(grid, cell, d), d) * weight
            if jump != 0
                force += sigma * face_curvature(leading_curvature(below), leading_curvature(cell), lower, upper) * jump / grid.h
            end
            @inbounds simulation.u[cell, d] += dt * simulation.face_coefficient[cell, d] / fluids.gas_density * force
        end
    end
    return simulation
end

# 압력을 정한 열린 경계의 목록 (축, 아래 또는 위).
function open_sides(boundaries::DomainBoundaries)
    sides = Tuple{Int, Symbol}[]
    for axis in 1:3
        if boundaries.lower[axis] isa OpenBC
            push!(sides, (axis, :lower))
        end
        if boundaries.upper[axis] isa OpenBC
            push!(sides, (axis, :upper))
        end
    end
    return sides
end

function oriented_boundaries(simulation::FreeSurfaceSimulation)
    vertical = argmax(abs.(simulation.gravity))
    return FreeSurfaceBoundaries(simulation.boundaries, vertical, simulation.gravity[vertical] > 0 ? -1.0 : 1.0, simulation.time)
end

# 열린 경계 면의 예측 속도: 안쪽 바로 옆 면의 값 (∂u_n/∂n = 0). 투영이 경계 압력과의 차이로 고친다.
function extrapolate_open_faces!(simulation::FreeSurfaceSimulation)
    grid = simulation.grid
    for (axis, side) in open_sides(simulation.boundaries)
        inward = side == :lower ? unit_offset(axis) : -unit_offset(axis)
        for cell in boundary_face_cells(grid, axis, boundary_face_index(grid, axis, side))
            simulation.u[cell, axis] = simulation.u[cell + inward, axis]
        end
    end
    return simulation
end

# 열린 경계 면의 압력 계수 2 μ₀ ρ_g/ρ_s: 칸 중심에서 면까지 반 칸이라 2배다. ρ_s는 그 반 칸 선분에서 잰다.
function set_open_coefficients!(simulation::FreeSurfaceSimulation)
    grid = simulation.grid
    fluids = simulation.fluids
    for (axis, side) in open_sides(simulation.boundaries)
        for cell in boundary_face_cells(grid, axis, boundary_face_index(grid, axis, side))
            share = side == :lower ? simulation.lower_share[cell, axis] : simulation.upper_share[cell - unit_offset(axis), axis]
            simulation.face_coefficient[cell, axis] = 2 * simulation.body.fluid_fraction[cell, axis] * fluids.gas_density /
                                                      mixture_density(fluids, share)
        end
    end
    return simulation
end

# 열린 경계의 압력 (`OpenBC`의 식)을 φ = Δt p/ρ_g로 바꿔 유령 칸에 넣는다.
function set_open_pressure!(simulation::FreeSurfaceSimulation, to_potential::Float64)
    grid = simulation.grid
    fluids = simulation.fluids
    boundaries = oriented_boundaries(simulation)
    weight = abs(simulation.gravity[boundaries.vertical])
    top = max(height_above(boundaries, grid.origin), height_above(boundaries, domain_upper(grid)))
    for (axis, side) in open_sides(simulation.boundaries)
        condition = side == :lower ? simulation.boundaries.lower[axis] : simulation.boundaries.upper[axis]
        ghost_shift = side == :lower ? -unit_offset(axis) : CartesianIndex(0, 0, 0)
        for cell in boundary_face_cells(grid, axis, boundary_face_index(grid, axis, side))
            height = height_above(boundaries, face_center(grid, cell, axis))
            pressure = weight * (fluids.gas_density * (top - height) +
                                 (fluids.liquid_density - fluids.gas_density) * max(condition.liquid_level - height, 0.0))
            simulation.potential[cell + ghost_shift] = pressure * to_potential
        end
    end
    return simulation
end

# 투영. `project!`은 칸마다 아래 면을 고치므로 위쪽 열린 경계의 면은 여기서 고친다.
function project_free_surface!(simulation::FreeSurfaceSimulation)
    if simulation.floating !== nothing
        return project_with_body!(simulation)
    end
    result = project!(simulation, simulation.potential)
    correct_upper_open_faces!(simulation)
    return result
end

function correct_upper_open_faces!(simulation::FreeSurfaceSimulation)
    grid = simulation.grid
    coefficient = simulation.face_coefficient
    for (axis, side) in open_sides(simulation.boundaries)
        if side == :lower
            continue
        end
        for cell in boundary_face_cells(grid, axis, boundary_face_index(grid, axis, side))
            difference = simulation.potential[cell] - simulation.potential[cell - unit_offset(axis)]
            simulation.u[cell, axis] -= coefficient[cell, axis] * difference / grid.h
        end
    end
    return simulation
end

"""
    project_with_body!(simulation)

압력과 떠 있는 몸의 속도를 함께 푼다. φ = Δt p/ρ_g일 때

    u ← u − (L/A) Δφ/h,   (V_c, ω) ← (V_c, ω) − h² ρ_g M⁻¹ Σ_면 s N Δφ,   ∇·(A u + s V) = 0

첫 두 식을 셋째 식에 넣으면 ∇·(L ∇φ)에 6계수 항 (`RigidCoupling`)을 더한 대칭 방정식이 된다.
"""
function project_with_body!(simulation::FreeSurfaceSimulation)
    grid = simulation.grid
    h = grid.h
    floating = simulation.floating
    gas_density = simulation.fluids.gas_density
    potential = simulation.potential
    source = divergence_source!(simulation.divergence_source, simulation.u, grid)
    coupling = RigidCoupling(floating, h^3 * gas_density)
    iterations, residual = solve_poisson!(simulation.poisson, potential, source;
                                          tolerance=simulation.poisson_tolerance * h, coupling=coupling)
    coefficient = simulation.poisson.levels[1].face_coefficient
    u = simulation.u
    old_velocity = floating.velocity
    old_angular = floating.angular_velocity
    kick_body!(floating, coupling_sum(floating, potential) .* (-h^2 * gas_density))
    velocity_change = floating.velocity .- old_velocity
    angular_change = floating.angular_velocity .- old_angular
    threaded_slabs(interior_cells(grid)) do cell
        @inbounds for d in 1:3
            u[cell, d] -= coefficient[cell, d] * (potential[cell] - potential[cell - unit_offset(d)]) / h
        end
    end
    threaded_slabs(floating.region) do cell
        for d in 1:3
            solid = floating.solid_share[cell, d]
            if solid > 0
                position = face_center(grid, cell, d)
                change = velocity_change[d] + cross_product(angular_change, position .- floating.position)[d]
                u[cell, d] += solid * change
                simulation.body.body_velocity[cell, d] += change
            end
        end
    end
    correct_upper_open_faces!(simulation)
    simulation.last_poisson_iterations += iterations
    return (iterations, residual)
end

# 몸이 물에서 받는 압력 힘 (N)과 무게 중심 둘레 모멘트 (N m). φ의 상수는 힘을 바꾸지 않는다.
function record_body_load!(simulation::FreeSurfaceSimulation, dt::Float64)
    floating = simulation.floating
    if floating === nothing
        return simulation
    end
    load = coupling_sum(floating, simulation.potential) .* (-simulation.grid.h^2 * simulation.fluids.gas_density / dt)
    floating.force = (load[1], load[2], load[3])
    floating.moment = (load[4], load[5], load[6])
    return simulation
end

# 유체 속도에서 면 유량 속도를 만든다: 정지한 몸은 A u, 떠 있는 몸은 A u + s V.
function close_body_faces!(simulation::FreeSurfaceSimulation)
    floating = simulation.floating
    if floating === nothing
        return apply_bdim!(simulation.u, simulation.u, simulation.body, simulation.grid, simulation.scratch)
    end
    threaded_slabs(interior_cells(simulation.grid)) do cell
        @inbounds for d in 1:3
            share = simulation.body.fluid_fraction[cell, d]
            if share < 1 && floating.solid_share[cell, d] == 0
                simulation.u[cell, d] *= share
            end
        end
    end
    return combine_body_velocity!(simulation.u, simulation.body, floating, simulation.grid)
end

# 면 평균 속도 u를 유체의 진짜 속도 u/A로 바꾼다. 힘을 준 뒤 `apply_bdim!`이 다시 A를 곱한다.
function restore_open_velocity!(simulation::FreeSurfaceSimulation)
    floating = simulation.floating
    if floating !== nothing
        separate_body_velocity!(simulation.u, simulation.body, floating, simulation.grid)
    end
    if !simulation.body.has_body
        return simulation
    end
    open_share = floating === nothing ? simulation.body.fluid_fraction : floating.fixed_share
    threaded_slabs(CartesianIndices(array_size(simulation.grid))) do cell
        @inbounds for d in 1:3
            share = open_share[cell, d]
            if share > 0 && share < 1 && (floating === nothing || floating.solid_share[cell, d] == 0)
                simulation.u[cell, d] /= share
            end
        end
    end
    return simulation
end

# 수면을 따라가는 유입 창의 위쪽 끝을 경계 옆 칸의 평균 물 깊이에 맞춘다. 유량은 그대로 둔다. 물이 얕아도 창은 한 칸보다 낮아지지 않는다.
function follow_inflow_surface!(simulation::FreeSurfaceSimulation)
    grid = simulation.grid
    vertical = argmax(abs.(simulation.gravity))
    for axis in 1:3, side in (:lower, :upper)
        condition = side == :lower ? simulation.boundaries.lower[axis] : simulation.boundaries.upper[axis]
        follows = condition isa LiquidInflowBC && condition.follow_surface
        if !follows
            continue
        end
        layer = side == :lower ? 2 : grid.dims[axis] + 1
        cells = boundary_face_cells(grid, axis, layer)
        depth = grid.h * grid.dims[vertical] * sum(cell -> simulation.fraction[cell], cells) / length(cells)
        bottom = condition.window_lower[vertical]
        old_depth = condition.window_upper[vertical] - bottom
        new_depth = clamp(depth, grid.h, grid.h * grid.dims[vertical])
        condition.speed *= old_depth / new_depth
        condition.window_upper = Base.setindex(condition.window_upper, bottom + new_depth, vertical)
    end
    return simulation
end

# 이번 방향의 경계 면을 지난 액체 부피를 더한다.
function count_boundary_liquid!(simulation::FreeSurfaceSimulation, axis::Integer)
    grid = simulation.grid
    cell_volume = grid.h^3
    for side in (:lower, :upper)
        inward = side == :lower ? 1.0 : -1.0
        for cell in boundary_face_cells(grid, axis, boundary_face_index(grid, axis, side))
            entered = inward * simulation.volume_flux[cell] * cell_volume
            if entered > 0
                simulation.entered_volume += entered
            else
                simulation.left_volume -= entered
            end
        end
    end
    return simulation
end

# 몸을 옮기고 새 자리에서 넓이 비율을 다시 잰다.
function move_floating_body!(simulation::FreeSurfaceSimulation, dt::Float64)
    floating = simulation.floating
    if floating === nothing
        return simulation
    end
    advance_body!(floating, dt)
    measure_floating_body!(simulation.body, floating, simulation.grid)
    entered = (simulation.entered_volume - simulation.left_volume) / simulation.grid.h^3
    settle_liquid!(simulation.fraction, floating, simulation.grid, floating.initial_liquid + entered)
    return simulation
end

# 완화 구역의 수면과 속도를 목표값 쪽으로 당긴다 (`waves.jl`). 더하고 뺀 물은 경계를 지난 물로 센다.
function relax_waves!(simulation::FreeSurfaceSimulation, dt::Float64, next_time::Float64)
    grid = simulation.grid
    zones = relaxation_zones(simulation.boundaries)
    if isempty(zones)
        return simulation
    end
    orientation = oriented_boundaries(simulation)
    for (condition, axis, side) in zones
        added, removed = relax_level!(simulation.fraction, grid, condition, axis, side, orientation.vertical, orientation.upward, next_time, dt)
        simulation.entered_volume += added * grid.h^3
        simulation.left_volume += removed * grid.h^3
        relax_velocity!(simulation.u, grid, condition, axis, side, orientation.vertical, orientation.upward, next_time - dt / 2, dt)
    end
    fill_scalar_ghosts!(simulation.fraction, grid)
    return simulation
end

function transport!(simulation::FreeSurfaceSimulation, dt::Float64, next_time::Float64)
    grid = simulation.grid
    simulation.transport_u .= simulation.u
    simulation.compression .= ifelse.(simulation.fraction .> 0.5, 1.0, 0.0)
    boundaries = oriented_boundaries(simulation)
    restore_open_velocity!(simulation)
    if simulation.floating !== nothing
        fill_covered_fraction!(simulation.fraction, simulation.body, simulation.floating, grid)
        start_liquid_account!(simulation.floating, simulation.fraction, grid)
    end
    order = SWEEP_ORDERS[simulation.steps % length(SWEEP_ORDERS) + 1]
    for axis in order
        sweep_fraction!(simulation.fraction_work, simulation.volume_flux, simulation.fraction, simulation.compression,
                        simulation.transport_u, grid, axis, dt, boundaries)
        count_boundary_liquid!(simulation, axis)
        if simulation.floating !== nothing
            count_open_flux!(simulation.floating, simulation.body, simulation.transport_u, simulation.volume_flux, grid, axis, dt)
        end
        simulation.u_work .= simulation.u
        sweep_momentum!(simulation.u_work, simulation.u, simulation.transport_u, simulation.volume_flux,
                        simulation.fraction, simulation.fraction_work, simulation.fluids, grid, axis, dt)
        simulation.fraction, simulation.fraction_work = simulation.fraction_work, simulation.fraction
        simulation.u, simulation.u_work = simulation.u_work, simulation.u
        apply_velocity_bc!(simulation.u, grid, simulation.boundaries, next_time)
    end
    return simulation
end

"""
    segment_liquid_share(center_offset, slope) -> Float64

칸 중심에서 한 면 중심까지의 반 칸 선분 (길이 1/2) 가운데 액체 쪽 (n·x ≤ α)의 비율.
`center_offset` = α − Σ n_i/2 (중심이 액체면 양수), `slope` = 그 방향의 법선 성분 (선분을 따라가면 n·x가 slope/2만큼 는다).
"""
function segment_liquid_share(center_offset::Float64, slope::Float64)
    end_offset = center_offset - slope / 2
    if center_offset >= 0 && end_offset >= 0
        return 1.0
    elseif center_offset <= 0 && end_offset <= 0
        return 0.0
    elseif center_offset > 0
        return center_offset / (center_offset - end_offset)
    end
    return end_offset / (end_offset - center_offset)
end

"""
    is_resolved_interface(fraction, cell, normal) -> Bool

경계면 칸이 격자로 풀린 수면의 일부인지 본다. 법선의 가장 큰 성분 방향으로 두 칸 안에
액체 쪽에는 가득 찬 칸 (f ≥ 0.99)이, 기체 쪽에는 빈 칸 (f ≤ 0.01)이 있어야 한다.
물보라 조각과 얇은 막은 아니다.
"""
function is_resolved_interface(fraction, cell::CartesianIndex{3}, normal::NTuple{3, Float64})
    axis = argmax(abs.(normal))
    toward_gas = normal[axis] > 0 ? 1 : -1
    fullest = 0.0
    emptiest = 1.0
    for distance in 1:2
        gas_index = clamp(cell[axis] + toward_gas * distance, 1, size(fraction, axis))
        liquid_index = clamp(cell[axis] - toward_gas * distance, 1, size(fraction, axis))
        emptiest = min(emptiest, fraction[replace_index(cell, axis, gas_index)])
        fullest = max(fullest, fraction[replace_index(cell, axis, liquid_index)])
    end
    return fullest >= RESOLVED_FULL && emptiest <= 1 - RESOLVED_FULL
end

# 칸마다 중심에서 여섯 면까지 반 칸 선분의 액체 비율을 잰다 (칸 안 평면 경계면 사용).
function update_segment_shares!(simulation::FreeSurfaceSimulation)
    lower_share = simulation.lower_share
    upper_share = simulation.upper_share
    fraction = simulation.fraction
    threaded_slabs(interior_cells(simulation.grid)) do cell
        @inbounds value = clamp(fraction[cell], 0.0, 1.0)
        normal = (0.0, 0.0, 0.0)
        if value > PURE_CELL_TOLERANCE && value < 1 - PURE_CELL_TOLERANCE
            normal = interface_normal(fraction, cell)
            if normal != (0.0, 0.0, 0.0) && !is_resolved_interface(fraction, cell, normal)
                normal = (0.0, 0.0, 0.0)
            end
        end
        if normal == (0.0, 0.0, 0.0)
            @inbounds for d in 1:3
                lower_share[cell, d] = value
                upper_share[cell, d] = value
            end
        else
            center_offset = plane_offset(normal, value) - (normal[1] + normal[2] + normal[3]) / 2
            @inbounds for d in 1:3
                lower_share[cell, d] = segment_liquid_share(center_offset, -normal[d])
                upper_share[cell, d] = segment_liquid_share(center_offset, normal[d])
            end
        end
    end
    return simulation
end

"""
    update_density_coefficients!(simulation)

압력 방정식의 면 계수 L = μ₀ ρ_g/ρ_s (기체 1, 액체 ρ_g/ρ_l)를 새 수면에서 만든다.

ρ_s = θ ρ_l + (1 − θ) ρ_g이고 θ는 두 칸 중심을 잇는 선분 가운데 액체에 든 비율이다. 압력은 칸 중심 값이므로
이 밀도를 써야 정지한 물의 압력 차 g ∫ρ dx가 정확하고, 얇게 젖은 칸 (f < 1/2, 중심은 기체)의 가벼운 유체가
g 크기의 가짜 가속도를 받지 않는다. 칸 평균 밀도를 쓰면 작은 파도에서 물 속도의 20배인 가짜 속도가 생겼다.

격자로 풀리지 않은 조각 (물보라, 얇은 막: `is_resolved_interface`가 거짓)에는 θ 대신 칸 평균 f를 쓴다.
그러면 ρ_s가 운동량 검사 체적의 밀도와 같다. 조각에 θ를 쓰면 물이 든 칸이 기체처럼 가속되어
운동량이 만들어지고, 댐 붕괴의 물보라에서 공기 속도가 90 m/s까지 커졌다.

표면 장력이 있으면 모든 면에 칸 평균 f의 밀도를 쓴다. θ의 밀도를 쓰면 힘을 받는 질량과 나르는 질량이 달라서
정지한 물방울이 저절로 움직였다. 중력 쪽 오차는 `add_surface_tension!`이 고친다.
"""
function update_density_coefficients!(simulation::FreeSurfaceSimulation)
    fluids = simulation.fluids
    update_segment_shares!(simulation)
    threaded_slabs(interior_cells(simulation.grid)) do cell
        @inbounds for d in 1:3
            share = 0.5 * (simulation.upper_share[cell - unit_offset(d), d] + simulation.lower_share[cell, d])
            density = simulation.surface_tension > 0 ? face_density(fluids, simulation.fraction, cell, d) : mixture_density(fluids, share)
            simulation.face_coefficient[cell, d] = simulation.body.fluid_fraction[cell, d] * fluids.gas_density / density
        end
    end
    set_open_coefficients!(simulation)
    return update_coefficients!(simulation.poisson, simulation.face_coefficient)
end

# 칸 점성 μ (Pa·s): 1/μ = f/μ_l + (1 − f)/μ_g.
function update_cell_viscosity!(simulation::FreeSurfaceSimulation)
    fluids = simulation.fluids
    threaded_slabs(CartesianIndices(array_size(simulation.grid))) do cell
        @inbounds bounded = clamp(simulation.fraction[cell], 0.0, 1.0)
        @inbounds simulation.viscosity[cell] = 1 / (bounded / fluids.liquid_viscosity + (1 - bounded) / fluids.gas_viscosity)
    end
    return simulation.viscosity
end

# 성분 d의 검사 체적에서 e 방향 아래 면의 점성: d = e이면 칸 값, 아니면 모서리에 닿은 네 칸의 조화 평균.
function face_viscosity(viscosity, cell::CartesianIndex{3}, d::Integer, e::Integer)
    if d == e
        @inbounds return viscosity[cell - unit_offset(d)]
    end
    side = unit_offset(d)
    below = unit_offset(e)
    @inbounds inverse_sum = 1 / viscosity[cell] + 1 / viscosity[cell - side] +
                            1 / viscosity[cell - below] + 1 / viscosity[cell - side - below]
    return 4 / inverse_sum
end

"""
    add_body_forces!(simulation, dt, frame)

점성력과 중력을 더한다: u ← u + Δt [ (1/ρ) Σ_e ∂/∂x_e (μ (∂u_d/∂x_e + ∂u_e/∂x_d)) + g_d ].
흔들리는 수조에서 g는 수조 좌표의 가속도 (`TankFrame`)다.
"""
function add_body_forces!(simulation::FreeSurfaceSimulation, dt::Float64, frame::TankFrame)
    grid = simulation.grid
    h = grid.h
    viscosity = update_cell_viscosity!(simulation)
    u = simulation.u
    new_u = simulation.u_work
    new_u .= u
    slab_rate = zeros(grid.dims[3] + 2)
    for d in 1:3
        threaded_slabs(free_faces(grid, d)) do cell
            density = face_density(simulation.fluids, simulation.fraction, cell, d)
            force = 0.0
            rate = 0.0
            for e in 1:3
                lower = face_viscosity(viscosity, cell, d, e)
                upper = face_viscosity(viscosity, cell + unit_offset(e), d, e)
                force += upper * strain_rate(u, cell + unit_offset(e), d, e) - lower * strain_rate(u, cell, d, e)
                rate += (d == e ? 2 : 1) * (lower + upper)
            end
            push = frame_acceleration(frame, face_center(grid, cell, d), d) + coriolis_acceleration(frame, u, cell, d)
            @inbounds new_u[cell, d] = u[cell, d] + dt * (force / (density * h^2) + push)
            @inbounds slab_rate[cell[3]] = max(slab_rate[cell[3]], rate / (density * h^2))
        end
    end
    simulation.u, simulation.u_work = new_u, u
    simulation.viscous_rate = maximum(slab_rate)
    return simulation
end

# h (∂u_d/∂x_e + ∂u_e/∂x_d), 성분 d 검사 체적의 e 방향 아래 면에서.
function strain_rate(u, cell::CartesianIndex{3}, d::Integer, e::Integer)
    @inbounds return (u[cell, d] - u[cell - unit_offset(e), d]) + (u[cell, e] - u[cell - unit_offset(d), e])
end

# 처음 상태의 점성 감쇠율 최댓값 (1/s).
function viscous_rate(simulation::FreeSurfaceSimulation)
    grid = simulation.grid
    viscosity = update_cell_viscosity!(simulation)
    largest = 0.0
    for d in 1:3
        for cell in free_faces(grid, d)
            rate = 0.0
            for e in 1:3
                weight = d == e ? 2 : 1
                rate += weight * (face_viscosity(viscosity, cell, d, e) + face_viscosity(viscosity, cell + unit_offset(e), d, e))
            end
            largest = max(largest, rate / (face_density(simulation.fluids, simulation.fraction, cell, d) * grid.h^2))
        end
    end
    return largest
end
