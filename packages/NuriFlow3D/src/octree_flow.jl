# 옥트리 격자 위 비압축성 유동 (작업 107): 칸 중심 속도 + 면 수직 속도, 근사 투영 (Almgren·Bell·Szymczak 1996),
# Heun 예측-보정, BDIM 몰입 경계 (칸 중심). 균일 격자 풀이기 (`FlowSimulation`)와 같은 순서를 따른다.
#
#   ∂u/∂t + ∇·(u_f u) = −∇p + ν ∇²u,   ∇·u_f = 0
#
# u (칸 중심, 3성분)는 운동량을 나른다. u_f (면 수직 속도)는 칸 속도를 면으로 보간한 뒤 투영해 발산이 0이다.
# u_f는 단계마다 새로 만들지 않고 이어 간다: 칸 속도의 변화량만 면으로 옮긴다 (`advance_face_velocity!`, 작업 107c).
# 대류는 u_f로 나르므로 질량이 정확히 보존된다. 칸 속도는 면 압력 기울기의 평균으로 보정한다 (근사 투영).

"""
    OctreeFlowSimulation

옥트리 격자 유동 상태.

- `mesh`, `boundaries`, `nu` (m²/s), `density` (kg/m³), `scheme` (`CentralScheme` 또는 `QuickScheme`)
- `u`: 칸 속도 (칸 수 × 3, m/s), `face_velocity`: 면 수직 속도 (m/s), `pressure`: 칸 운동학 압력 p/ρ (m²/s²)
- BDIM: `fluid_fraction` (칸 μ₀), `first_moment` (칸 μ₁ n, m), `face_fraction` (면 μ₀, 압력 방정식 계수)
- `time` (s), `steps`, `cfl`, `reference_velocity` (m/s), `poisson_tolerance` (m/s)
"""
mutable struct OctreeFlowSimulation{S <: ConvectionScheme}
    mesh::OctreeFlowMesh
    boundaries::DomainBoundaries
    nu::Float64
    density::Float64
    scheme::S
    u::Matrix{Float64}
    face_velocity::Vector{Float64}
    pressure::Vector{Float64}
    fluid_fraction::Vector{Float64}
    first_moment::Matrix{Float64}
    face_fraction::Vector{Float64}
    has_body::Bool
    shape::Union{Nothing, Shape}
    poisson::OctreePoisson
    u_start::Matrix{Float64}
    rhs::Matrix{Float64}
    corrected::Matrix{Float64}
    face_flux::Matrix{Float64}
    gradient::Array{Float64, 3}
    face_velocity_start::Vector{Float64}
    face_velocity_predicted::Vector{Float64}
    potential_predictor::Vector{Float64}
    potential_corrector::Vector{Float64}
    source::Vector{Float64}
    time::Float64
    steps::Int
    cfl::Float64
    reference_velocity::Float64
    poisson_tolerance::Float64
    last_dt::Float64
    last_poisson_iterations::Int
end

"""
    OctreeFlowSimulation(mesh, boundaries; nu, density=1.0, shape=nothing, scheme=QuickScheme(), cfl=0.5,
                         reference_velocity=1.0, initial_velocity=(0, 0, 0), poisson_tolerance=nothing)

옥트리 격자 유동 상태를 만든다. `initial_velocity`는 상수 튜플이거나 함수 `x -> (u₁, u₂, u₃)`이다.
몸이 있으면 칸 중심과 면 중심에서 BDIM 계수를 잰다 (커널 반폭 ε = 그 칸의 h).
"""
function OctreeFlowSimulation(mesh::OctreeFlowMesh, boundaries::DomainBoundaries; nu::Real, density::Real=1.0,
                              shape=nothing, scheme::ConvectionScheme=QuickScheme(), cfl::Real=0.5,
                              reference_velocity::Real=1.0, initial_velocity=(0.0, 0.0, 0.0), poisson_tolerance=nothing)
    if nu <= 0
        throw(ArgumentError("kinematic viscosity nu must be positive, got $(nu)"))
    end
    if cfl <= 0 || cfl > 1
        throw(ArgumentError("cfl must be in (0, 1], got $(cfl)"))
    end
    cells = cell_count(mesh)
    faces = face_count(mesh)
    fraction = ones(cells)
    moment = zeros(cells, 3)
    face_fraction = ones(faces)
    if shape !== nothing
        measure_octree_body!(fraction, moment, face_fraction, mesh, shape)
    end
    u = zeros(cells, 3)
    for c in 1:cells
        value = initial_velocity isa Tuple ? initial_velocity : initial_velocity(mesh.centers[c])
        for d in 1:3
            u[c, d] = value[d]
        end
    end
    tolerance = poisson_tolerance === nothing ? 1e-6 * reference_velocity : Float64(poisson_tolerance)
    poisson = OctreePoisson(mesh, face_fraction)
    simulation = OctreeFlowSimulation(mesh, boundaries, Float64(nu), Float64(density), scheme,
        u, zeros(faces), zeros(cells), fraction, moment, face_fraction, shape !== nothing, shape, poisson,
        zeros(cells, 3), zeros(cells, 3), zeros(cells, 3), zeros(faces, 3), zeros(cells, 3, 3), zeros(faces), zeros(faces),
        zeros(cells), zeros(cells), zeros(cells),
        0.0, 0, Float64(cfl), Float64(reference_velocity), tolerance, 0.0, 0)
    apply_octree_bdim!(simulation, simulation.u, 1.0)
    interpolate_face_velocity!(simulation, simulation.u, 0.0)
    project_octree!(simulation, simulation.potential_predictor, 1.0)
    return simulation
end

# 칸 μ₀, μ₁ n과 면 μ₀를 잰다. 커널 반폭은 그 칸 (면은 작은 쪽 칸)의 h다.
function measure_octree_body!(fraction, moment, face_fraction, mesh::OctreeFlowMesh, shape::Shape)
    for c in 1:cell_count(mesh)
        epsilon = mesh.sizes[c]
        position = mesh.centers[c]
        distance = signed_distance(shape, position)
        if distance >= epsilon
            continue
        end
        fraction[c] = smoothing_kernel_zero(distance / epsilon)
        if distance <= -epsilon
            continue
        end
        normal = distance_gradient(shape, position, epsilon / 4)
        first = epsilon * smoothing_kernel_first(distance / epsilon)
        for e in 1:3
            moment[c, e] = first * normal[e]
        end
    end
    for f in 1:face_count(mesh)
        epsilon = sqrt(mesh.face_area[f])
        distance = signed_distance(shape, mesh.face_center[f])
        face_fraction[f] = smoothing_kernel_zero(distance / epsilon)
    end
    return nothing
end

"""
    face_interpolation_weight(mesh, f) -> Float64

면 f에서 아래 칸 값의 무게 θ: φ_f = θ φ_아래 + (1 − θ) φ_위. 축 방향 거리에 반비례한다:
θ = (h_위/2) / ((h_아래 + h_위)/2).
"""
function face_interpolation_weight(mesh::OctreeFlowMesh, f::Integer)
    lower_half = mesh.sizes[mesh.face_lower[f]] / 2
    upper_half = mesh.sizes[mesh.face_upper[f]] / 2
    return upper_half / (lower_half + upper_half)
end

# 경계 면 f의 바깥 칸 (안쪽 칸 번호)과 경계 조건, 바깥 법선 부호.
function boundary_face_info(simulation::OctreeFlowSimulation, f::Integer)
    mesh = simulation.mesh
    axis = mesh.face_axis[f]
    is_lower = mesh.face_upper[f] != 0
    inside = is_lower ? mesh.face_upper[f] : mesh.face_lower[f]
    condition = is_lower ? simulation.boundaries.lower[axis] : simulation.boundaries.upper[axis]
    outward = is_lower ? -1 : 1
    return (inside, condition, outward)
end

# BDIM을 한 단계에 모두 거는 기준 CFL (`wall_share`).
const WALL_CFL = 0.5

# 면 평균에 쓰는 2점 Gauss 좌표 (면 반폭 단위): ±1/√3. 방향마다 3차식까지 정확하다.
const FACE_GAUSS_POINT = 1 / sqrt(3.0)

"""
    face_average_velocity(velocity, position, axis, width, t) -> NTuple{3, Float64}

축 `axis`에 수직이고 변 길이가 `width` (m)인 정사각형 면에서 경계 속도 `velocity(x, t)`의 평균 (2 × 2 Gauss 점).
면 중심값 하나는 포물선 유량을 방향마다 h²/(2H²)배 크게 잰다 (H/8 칸 두 방향이면 1.6%, 항력 약 3%).
"""
function face_average_velocity(velocity, position, axis::Integer, width::Real, t::Real)
    first = axis == 1 ? 2 : 1
    second = axis == 3 ? 2 : 3
    offset = FACE_GAUSS_POINT * width / 2
    total = (0.0, 0.0, 0.0)
    for first_sign in (-1, 1)
        for second_sign in (-1, 1)
            point = ntuple(3) do a
                shift = a == first ? first_sign * offset : (a == second ? second_sign * offset : 0.0)
                position[a] + shift
            end
            value = velocity(point, t)
            total = (total[1] + value[1], total[2] + value[2], total[3] + value[3])
        end
    end
    return (total[1] / 4, total[2] / 4, total[3] / 4)
end

face_average_velocity(velocity::ConstantVelocity, position, axis::Integer, width::Real, t::Real) = velocity(position, t)

# 경계 면의 속도 값 (3성분)과 확산 플럭스에 쓸 "벽 값이 있는지". `width`는 면의 변 길이 (m)다.
function boundary_face_value(condition::VelocityBC, inside_value, position, axis, width, t)
    return (face_average_velocity(condition.velocity, position, axis, width, t), true)
end

function boundary_face_value(condition::SlipBC, inside_value, position, axis, width, t)
    value = ntuple(d -> d == axis ? 0.0 : inside_value[d], 3)
    return (value, false)
end

function boundary_face_value(condition::OutflowBC, inside_value, position, axis, width, t)
    return (inside_value, false)
end

"""
    cell_gradients!(gradient, simulation, field)

칸마다 Green–Gauss 기울기 ∇φ_c = (1/V_c) Σ_f φ_f n_f A_f (성분 d, 방향 e: `gradient[c, d, e]`).
면값은 거리 가중 중심 보간, 경계 면은 경계 조건 값 (미끄럼·유출은 안쪽 값)이다.
"""
function cell_gradients!(gradient, simulation::OctreeFlowSimulation, field)
    mesh = simulation.mesh
    gradient .= 0.0
    for f in 1:face_count(mesh)
        axis = mesh.face_axis[f]
        lower = mesh.face_lower[f]
        upper = mesh.face_upper[f]
        area = mesh.face_area[f]
        if lower != 0 && upper != 0
            weight = face_interpolation_weight(mesh, f)
            for d in 1:3
                value = weight * field[lower, d] + (1 - weight) * field[upper, d]
                gradient[lower, d, axis] += value * area
                gradient[upper, d, axis] -= value * area
            end
        else
            inside, condition, outward = boundary_face_info(simulation, f)
            inside_value = (field[inside, 1], field[inside, 2], field[inside, 3])
            value, _ = boundary_face_value(condition, inside_value, mesh.face_center[f], axis, sqrt(mesh.face_area[f]), simulation.time)
            for d in 1:3
                gradient[inside, d, axis] += outward * value[d] * area
            end
        end
    end
    for c in 1:cell_count(mesh)
        for d in 1:3
            for e in 1:3
                gradient[c, d, e] /= mesh.volumes[c]
            end
        end
    end
    return gradient
end

# 폴더에서 더한 방법 (`upwind_value`)의 면값. 옥트리에는 φ_UU 칸이 없을 수 있어 기울기로 만든다: φ_UU = φ_D − 2 ∇φ_U · (x_D − x_U).
# 면이 두 칸의 가운데가 아니면 가운데로 셈한 값의 치우침 (φ_f − φ_U)에 2w를 곱한다 (w는 면까지의 거리 비율).
@inline function added_scheme_value(scheme::ConvectionScheme, u, gradient, mesh, d, (donor, receiver, share))
    upwind, downwind = u[donor, d], u[receiver, d]
    along = 0.0
    for e in 1:3
        along += gradient[donor, d, e] * (mesh.centers[receiver][e] - mesh.centers[donor][e])
    end
    return upwind + 2 * share * (upwind_value(scheme, downwind - 2 * along, upwind, downwind) - upwind)
end

"""
    octree_momentum_rhs!(rhs, simulation, u, t) -> rhs

칸마다 r_c = −(1/V_c) Σ_f s_f F_f, 면 플럭스 (운동량, m⁴/s²):

    F_f = u_f A_f φ_f − ν A_f (u_위 − u_아래) / d_f

u_f는 면 수직 속도 (발산 0), φ_f는 면의 운동량 값이다. `CentralScheme`은 거리 가중 중심 보간,
`QuickScheme`은 중심 보간과 선형 풍상 φ_U + ∇φ_U · (x_f − x_U)의 평균이다 (U는 상류 칸, D는 하류 칸).
크기가 같은 칸에서는 φ_f = ¾ φ_U + ⅜ φ_D − ⅛ φ_UU로 균일 격자의 QUICK과 같다. 폴더에서 더한 방법은 `added_scheme_value`를 쓴다.
경계 면: 속도 지정 경계는 확산 플럭스 −ν A (u_b − u_c)/(h/2), 미끄럼·유출은 확산 없음.
"""
function octree_momentum_rhs!(rhs, simulation::OctreeFlowSimulation, u, t::Real)
    mesh = simulation.mesh
    nu = simulation.nu
    flux = simulation.face_flux
    scheme = simulation.scheme
    upwind = scheme isa QuickScheme
    if !isa(scheme, CentralScheme)
        cell_gradients!(simulation.gradient, simulation, u)
    end
    gradient = simulation.gradient
    Threads.@threads for f in 1:face_count(mesh)
        axis = mesh.face_axis[f]
        lower = mesh.face_lower[f]
        upper = mesh.face_upper[f]
        area = mesh.face_area[f]
        normal_velocity = simulation.face_velocity[f]
        if lower != 0 && upper != 0
            weight = face_interpolation_weight(mesh, f)
            for d in 1:3
                if upwind
                    donor = normal_velocity >= 0 ? lower : upper
                    value = u[donor, d]
                    for e in 1:3
                        value += gradient[donor, d, e] * (mesh.face_center[f][e] - mesh.centers[donor][e])
                    end
                    centered = weight * u[lower, d] + (1 - weight) * u[upper, d]
                    value = 0.5 * (value + centered)
                elseif !isa(scheme, CentralScheme)
                    value = added_scheme_value(scheme, u, gradient, mesh, d, normal_velocity >= 0 ? (lower, upper, 1 - weight) : (upper, lower, weight))
                else
                    value = weight * u[lower, d] + (1 - weight) * u[upper, d]
                end
                diffusive = nu * area * (u[upper, d] - u[lower, d]) / mesh.face_distance[f]
                flux[f, d] = normal_velocity * area * value - diffusive
            end
        else
            inside, condition, outward = boundary_face_info(simulation, f)
            inside_value = (u[inside, 1], u[inside, 2], u[inside, 3])
            value, has_wall = boundary_face_value(condition, inside_value, mesh.face_center[f], axis, sqrt(mesh.face_area[f]), t)
            for d in 1:3
                # 바깥 법선 방향 플럭스를 위쪽 (+축) 방향 플럭스로 바꾼다: F_축 = outward × F_바깥
                outward_flux = outward * normal_velocity * area * value[d]
                if has_wall
                    outward_flux -= nu * area * (value[d] - u[inside, d]) / mesh.face_distance[f]
                end
                flux[f, d] = outward * outward_flux
            end
        end
    end
    Threads.@threads for c in 1:cell_count(mesh)
        for d in 1:3
            total = 0.0
            for (f, side) in mesh.cell_faces[c]
                total -= side * flux[f, d]
            end
            rhs[c, d] = total / mesh.volumes[c]
        end
    end
    return rhs
end

"""
    apply_octree_bdim!(simulation, u, share) -> u

칸 중심 BDIM: B(u) = μ₀ u + μ₁ n · ∇u (정지한 몸, V = 0). ∇u는 Green–Gauss 기울기다.
한 단계에 B를 다 걸지 않고 몫 `share` (0보다 크고 1 이하)만 건다: u ← (1 − s) u + s B(u). 몫은 `wall_share`가 정한다.
"""
function apply_octree_bdim!(simulation::OctreeFlowSimulation, u, share::Real)
    if !simulation.has_body
        return u
    end
    gradient = simulation.gradient
    cell_gradients!(gradient, simulation, u)
    for c in 1:cell_count(simulation.mesh)
        fraction = simulation.fluid_fraction[c]
        if fraction == 1.0
            continue
        end
        for d in 1:3
            value = fraction * u[c, d]
            for e in 1:3
                value += simulation.first_moment[c, e] * gradient[c, d, e]
            end
            simulation.corrected[c, d] = (1 - share) * u[c, d] + share * value
        end
    end
    for c in 1:cell_count(simulation.mesh)
        if simulation.fluid_fraction[c] != 1.0
            for d in 1:3
                u[c, d] = simulation.corrected[c, d]
            end
        end
    end
    return u
end

"""
    wall_share(simulation, dt) -> Float64

한 단계에 거는 BDIM의 몫 s = min(1, dt / τ). τ는 CFL 0.5일 때의 시간 간격이다.
정상 상태에서는 dt · (흐름의 변화율) = s (u − B(u))이다. s가 dt에 비례하면 두 변의 dt가 지워져
벽 근처의 속도가 시간 간격과 무관하다. s = 1로 고정하면 dt가 작을수록 전이층이 더 깎여 몸이 두꺼워진다.
"""
function wall_share(simulation::OctreeFlowSimulation, dt::Real)
    wall_time = stable_time_step(simulation) * WALL_CFL / simulation.cfl
    return min(1.0, dt / wall_time)
end

"""
    interpolate_face_velocity!(simulation, u, t)

칸 속도를 면 수직 속도로 옮긴다: 안쪽 면은 거리 가중 중심 보간, 경계 면은 경계 조건
(속도 지정: 지정값, 미끄럼: 0, 유출: 안쪽 칸 값). 유출 면 전체에 같은 값을 더해 순 유량을 0으로 맞춘다.
"""
function interpolate_face_velocity!(simulation::OctreeFlowSimulation, u, t::Real)
    mesh = simulation.mesh
    outflow_area = 0.0
    net_outflow = 0.0
    for f in 1:face_count(mesh)
        axis = mesh.face_axis[f]
        lower = mesh.face_lower[f]
        upper = mesh.face_upper[f]
        if lower != 0 && upper != 0
            weight = face_interpolation_weight(mesh, f)
            simulation.face_velocity[f] = weight * u[lower, axis] + (1 - weight) * u[upper, axis]
            continue
        end
        inside, condition, outward = boundary_face_info(simulation, f)
        inside_value = (u[inside, 1], u[inside, 2], u[inside, 3])
        value, _ = boundary_face_value(condition, inside_value, mesh.face_center[f], axis, sqrt(mesh.face_area[f]), t)
        simulation.face_velocity[f] = value[axis]
        net_outflow += outward * value[axis] * mesh.face_area[f]
        if condition isa OutflowBC
            outflow_area += mesh.face_area[f]
        end
    end
    if outflow_area > 0
        for f in 1:face_count(mesh)
            if mesh.face_lower[f] != 0 && mesh.face_upper[f] != 0
                continue
            end
            inside, condition, outward = boundary_face_info(simulation, f)
            if condition isa OutflowBC
                simulation.face_velocity[f] -= outward * net_outflow / outflow_area
            end
        end
    end
    return simulation
end

"""
    advance_face_velocity!(simulation, u, t, dt)

투영 전의 면 속도를 지난 단계의 면 속도에서 이어 간다:

    u_f = u_fⁿ + avg(u − uⁿ) + θ [avg(uⁿ) − u_fⁿ],   θ = min(1, Δt (U/d_f + ν/d_f²))

avg는 거리 가중 면 보간, uⁿ과 u_fⁿ은 단계 시작의 값 (`u_start`, `face_velocity_start`), U는 기준 속도다.
단계마다 u_f = avg(u)로 새로 만들면 몸 근처 칸 속도의 발산이 Δt와 무관한 크기로 되풀이해 들어온다.
이를 지우는 압력은 1/Δt에 비례해 커져서, 정상 해와 힘이 시간 간격에 따라 달라진다.
θ 항은 면 속도와 칸 속도가 멀어지지 않게 당긴다. Δt에 비례하므로 정상 해를 Δt에 묶지 않는다.
경계 면은 `interpolate_face_velocity!`의 값 (경계 조건)이다.
"""
function advance_face_velocity!(simulation::OctreeFlowSimulation, u, t::Real, dt::Real)
    mesh = simulation.mesh
    interpolate_face_velocity!(simulation, u, t)
    for f in 1:face_count(mesh)
        lower = mesh.face_lower[f]
        upper = mesh.face_upper[f]
        if lower == 0 || upper == 0
            continue
        end
        axis = mesh.face_axis[f]
        weight = face_interpolation_weight(mesh, f)
        start_average = weight * simulation.u_start[lower, axis] + (1 - weight) * simulation.u_start[upper, axis]
        start = simulation.face_velocity_start[f]
        distance = mesh.face_distance[f]
        pull = min(1.0, dt * (simulation.reference_velocity / distance + simulation.nu / distance^2))
        simulation.face_velocity[f] = start + (simulation.face_velocity[f] - start_average) + pull * (start_average - start)
    end
    return simulation
end

"""
    project_octree!(simulation, potential, weight) -> (iterations, residual)

면 속도 투영: Σ_f w_f (φ_n − φ_c) = Σ_f s_f u_f A_f를 풀고 u_f ← u_f − μ₀_f (φ_위 − φ_아래)/d_f.
칸 속도는 칸 양쪽 면 보정 (μ₀_f ∂φ/∂n)의 넓이 가중 평균의 평균으로 보정한다 (근사 투영).
`weight`는 쓰지 않고 남겨 둔 자리이며 1이다.
"""
function project_octree!(simulation::OctreeFlowSimulation, potential, weight::Real)
    mesh = simulation.mesh
    source = simulation.source
    source .= 0.0
    for f in 1:face_count(mesh)
        flux = simulation.face_velocity[f] * mesh.face_area[f]
        lower = mesh.face_lower[f]
        upper = mesh.face_upper[f]
        if lower != 0
            source[lower] += flux
        end
        if upper != 0
            source[upper] -= flux
        end
    end
    iterations, residual = solve_octree_poisson!(simulation.poisson, potential, source;
                                                 tolerance=simulation.poisson_tolerance * minimum(mesh.sizes)^2)
    # 면 기울기와 칸 기울기 (양쪽 면의 넓이 가중 평균의 평균)
    gradient_sum = zeros(cell_count(mesh), 3, 2)
    area_sum = zeros(cell_count(mesh), 3, 2)
    for f in 1:face_count(mesh)
        lower = mesh.face_lower[f]
        upper = mesh.face_upper[f]
        if lower == 0 || upper == 0
            continue
        end
        axis = mesh.face_axis[f]
        # 면 보정 μ₀_f ∂φ/∂n. 칸 보정도 같은 값 (μ₀_f를 곱한 기울기)의 평균을 쓴다: 몸 안 쪽 면은 μ₀_f ≈ 0이라
        # 약하게 이어진 칸의 큰 φ가 칸 속도로 새지 않는다.
        face_gradient = simulation.face_fraction[f] * (potential[upper] - potential[lower]) / mesh.face_distance[f]
        simulation.face_velocity[f] -= face_gradient
        area = mesh.face_area[f]
        gradient_sum[lower, axis, 2] += face_gradient * area
        area_sum[lower, axis, 2] += area
        gradient_sum[upper, axis, 1] += face_gradient * area
        area_sum[upper, axis, 1] += area
    end
    for c in 1:cell_count(mesh)
        for axis in 1:3
            total = 0.0
            for side in 1:2
                if area_sum[c, axis, side] > 0
                    total += gradient_sum[c, axis, side] / area_sum[c, axis, side]
                end
            end
            simulation.u[c, axis] -= total / 2
        end
    end
    simulation.last_poisson_iterations += iterations
    return (iterations, residual)
end

"""
    stable_time_step(simulation::OctreeFlowSimulation) -> Float64

dt = CFL / (Σ_d max|u_d| / h_min + 6 ν / h_min²). 가장 작은 칸이 시간 간격을 정한다 (칸마다 다른 시간 간격은 쓰지 않는다).
"""
function stable_time_step(simulation::OctreeFlowSimulation)
    h = minimum(simulation.mesh.sizes)
    speed_sum = 0.0
    for d in 1:3
        largest = maximum(abs, view(simulation.u, :, d))
        speed_sum += max(largest, simulation.reference_velocity / sqrt(3.0))
    end
    return simulation.cfl / (speed_sum / h + 6 * simulation.nu / h^2)
end

"""
    step!(simulation::OctreeFlowSimulation; dt) -> simulation

한 시간 간격 (균일 격자 `step!`과 같은 Heun 순서):

1. 예측: u* = u⁰ + dt r(u⁰), BDIM, 면 속도 이어 가기, 투영 (φ₁ ≈ dt p)
2. 보정: u = ½(u* + B(u⁰ + dt r(u*))), 면 속도도 같은 평균, 투영 (φ₂ ≈ dt p / 2)
3. p = 2 φ₂ / dt
"""
function step!(simulation::OctreeFlowSimulation; dt::Real=stable_time_step(simulation))
    next_time = simulation.time + dt
    simulation.last_poisson_iterations = 0
    simulation.u_start .= simulation.u
    simulation.face_velocity_start .= simulation.face_velocity
    share = wall_share(simulation, dt)
    # 1. 예측
    octree_momentum_rhs!(simulation.rhs, simulation, simulation.u_start, simulation.time)
    @. simulation.u = simulation.u_start + dt * simulation.rhs
    apply_octree_bdim!(simulation, simulation.u, share)
    advance_face_velocity!(simulation, simulation.u, next_time, dt)
    # 초기 추정값: 지난 단계의 φ₁ (φ₁/dt는 2φ₂/dt와 조금 달라, 지난 압력에서 시작하면 반복이 두 배 든다)
    if simulation.steps == 0
        simulation.potential_predictor .= 0.0
    else
        simulation.potential_predictor .*= dt / simulation.last_dt
    end
    project_octree!(simulation, simulation.potential_predictor, 1.0)
    simulation.face_velocity_predicted .= simulation.face_velocity
    # 2. 보정
    octree_momentum_rhs!(simulation.rhs, simulation, simulation.u, next_time)
    predicted = copy(simulation.u)
    @. simulation.u = simulation.u_start + dt * simulation.rhs
    apply_octree_bdim!(simulation, simulation.u, share)
    advance_face_velocity!(simulation, simulation.u, next_time, dt)
    @. simulation.u = 0.5 * (predicted + simulation.u)
    @. simulation.face_velocity = 0.5 * (simulation.face_velocity_predicted + simulation.face_velocity)
    simulation.potential_corrector .= simulation.pressure .* (dt / 2)
    project_octree!(simulation, simulation.potential_corrector, 1.0)
    @. simulation.pressure = simulation.potential_corrector * 2 / dt
    simulation.time = next_time
    simulation.steps += 1
    simulation.last_dt = dt
    return simulation
end

"""
    max_divergence(simulation::OctreeFlowSimulation) -> Float64

칸마다 면 속도 발산 |Σ_f s_f u_f A_f| / V_c의 최댓값 (1/s).
"""
function max_divergence(simulation::OctreeFlowSimulation)
    mesh = simulation.mesh
    divergence = zeros(cell_count(mesh))
    for f in 1:face_count(mesh)
        flux = simulation.face_velocity[f] * mesh.face_area[f]
        if mesh.face_lower[f] != 0
            divergence[mesh.face_lower[f]] += flux
        end
        if mesh.face_upper[f] != 0
            divergence[mesh.face_upper[f]] -= flux
        end
    end
    return maximum(abs.(divergence) ./ mesh.volumes)
end

"""
    run_until_steady!(simulation::OctreeFlowSimulation; end_time, steady_tolerance=1e-5, length_scale=1.0,
                      check_every=20, monitor=nothing) -> NamedTuple

끝 시각은 한 단계 안에서 넘을 수 있다. 균일 격자 `run_until_steady!`와 같은 판정: check_every 단계 사이의 변화 max|Δu|/Δt · L/U² < steady_tolerance.
"""
function run_until_steady!(simulation::OctreeFlowSimulation; end_time::Real, steady_tolerance::Real=1e-5,
                           length_scale::Real=1.0, check_every::Integer=20, monitor=nothing)
    residual = Inf
    snapshot = copy(simulation.u)
    snapshot_time = simulation.time
    while simulation.time < end_time - 1e-12 * max(1.0, end_time)
        # 마지막 단계도 줄이지 않는다: 압력은 φ/Δt라서 Δt를 갑자기 줄이면 그 단계의 압력과 힘이 튄다.
        step!(simulation)
        if simulation.steps % check_every == 0
            change = maximum(abs.(simulation.u .- snapshot))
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
