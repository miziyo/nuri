# 옥트리 격자 위 비압축성 유동 (작업 107): 칸 중심 속도 + 면 수직 속도, 근사 투영 (Almgren·Bell·Szymczak 1996),
# Heun 예측-보정, BDIM 몰입 경계 (칸 중심). 균일 격자 풀이기 (`FlowSimulation`)와 같은 순서를 따른다.
#
#   ∂u/∂t + ∇·(u_f u) = −∇p + ν ∇²u,   ∇·u_f = 0
#
# u (칸 중심, 3성분)는 운동량을 나른다. u_f (면 수직 속도)는 칸 속도를 면으로 보간한 뒤 투영해 발산이 0이다.
# 대류는 u_f로 나르므로 질량이 정확히 보존된다. 칸 속도는 면 압력 기울기의 평균으로 보정한다 (근사 투영).

"""
    OctreeFlowSimulation

옥트리 격자 유동 상태.

- `mesh`, `boundaries`, `nu` (m²/s), `density` (kg/m³), `scheme` (`CentralScheme` 또는 `QuickScheme` = 선형 풍상)
- `u`: 칸 속도 (칸 수 × 3, m/s), `face_velocity`: 면 수직 속도 (m/s), `pressure`: 칸 운동학 압력 p/ρ (m²/s²)
- BDIM: `fluid_fraction` (칸 μ₀), `first_moment` (칸 μ₁ n, m), `face_fraction` (면 μ₀, 압력 방정식 계수)
- `time` (s), `steps`, `cfl`, `reference_velocity` (m/s), `poisson_tolerance` (m/s)
"""
mutable struct OctreeFlowSimulation{S <: ConvectionScheme, W <: OctreeWallScheme}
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
    wall::W
    has_body::Bool
    shape::Union{Nothing, Shape}
    poisson::OctreePoisson
    u_start::Matrix{Float64}
    rhs::Matrix{Float64}
    heun_rhs::Matrix{Float64}  # 두 운동량 우변 평균 (m/s²)
    corrected::Matrix{Float64}
    face_flux::Matrix{Float64}
    gradient::Array{Float64, 3}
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
    projected_velocity::Matrix{Float64}
    projection_areas::Array{Float64,3}
    inflow_quadrature::Symbol
    gradient_time::Symbol
end

# 투영에서 쓰는 안쪽 면 넓이는 정지한 격자에서 일정하다.
function projection_areas(mesh::OctreeFlowMesh)
    areas = zeros(cell_count(mesh),3,2)
    for face in 1:face_count(mesh)
        lower = mesh.face_lower[face]
        upper = mesh.face_upper[face]
        if lower != 0 && upper != 0
            axis = mesh.face_axis[face]
            areas[lower,axis,2] += mesh.face_area[face]
            areas[upper,axis,1] += mesh.face_area[face]
        end
    end
    return areas
end

"""
    OctreeFlowSimulation(mesh, boundaries; nu, density=1.0, shape=nothing, scheme=QuickScheme(), cfl=0.5,
                         reference_velocity=1.0, initial_velocity=(0, 0, 0), poisson_tolerance=nothing,
                         wall_model=:cell_bdim, inflow_quadrature=:midpoint, pressure_scheme=:two_point,
                         gradient_time=:legacy)

실험용 `:grouped`는 열린 2:1 면의 네 칸을, `:paired`는 대각선 쌍을 평균한다.
두 방식 모두 원래 대각 질량 에너지의 수축은 보장하지 않는다.
Heun 경계 기울기의 시각은 기존 설정과 재시작 호환을 위해 기본 `:legacy`다.
`:stage`를 고르면 예측장의 QUICK 및 BDIM 기울기에 해당 단계 시각을 쓴다.

포물선 유입에서는 기본값 `:midpoint`가 면 중심의 값을 쓴다. `:integrated`는 유량과
운동량에 면적 평균 ⟨uₙ⟩ (m/s), ⟨uₙ²⟩ (m²/s²)를 각각 적용한다.
옥트리 격자 유동 상태를 만든다. `initial_velocity`는 상수 튜플이거나 함수 `x -> (u₁, u₂, u₃)`이다.
정지 물체의 기본값 `wall_model=:cell_bdim`은 반폭 ε=h인 칸 중심 BDIM이다.
실험값 `:face_bdim`은 면 중심에서 μ₀ I(u)+μ₁ n⋅I(∇u)를 쓰고, `:linear_shear`는 칸에서
선형 점착 전단의 이산 잔차를 제거한다. `:balanced_shear`는 같은 보정을 칸과 면에 각각 적용한다.
세 실험값은 커널 분산을 h²/12로 맞춘다.
"""
function OctreeFlowSimulation(mesh::OctreeFlowMesh, boundaries::DomainBoundaries; nu::Real, density::Real=1.0,
                              shape=nothing, scheme::ConvectionScheme=QuickScheme(), cfl::Real=0.5,
                              reference_velocity::Real=1.0, initial_velocity=(0.0, 0.0, 0.0), poisson_tolerance=nothing,
                              wall_model::Symbol=:cell_bdim, inflow_quadrature::Symbol=:midpoint,
                              pressure_scheme::Symbol=:two_point, gradient_time::Symbol=:legacy)
    if gradient_time ∉ (:legacy, :stage)
        throw(ArgumentError("gradient_time must be legacy or stage"))
    end
    if inflow_quadrature ∉ (:midpoint, :integrated)
        throw(ArgumentError("inflow_quadrature must be midpoint or integrated"))
    end
    if wall_model ∉ (:cell_bdim, :face_bdim, :linear_shear, :balanced_shear)
        throw(ArgumentError("wall_model must be cell_bdim, face_bdim, linear_shear or balanced_shear"))
    end
    if !isfinite(density) || density <= 0
        throw(ArgumentError("density must be finite and positive"))
    end
    if !isfinite(nu) || nu <= 0
        throw(ArgumentError("kinematic viscosity nu must be positive, got $(nu)"))
    end
    if !isfinite(reference_velocity) || reference_velocity <= 0
        throw(ArgumentError("reference_velocity must be finite and positive"))
    end
    if !isfinite(cfl) || cfl <= 0 || cfl > 1
        throw(ArgumentError("cfl must be in (0, 1], got $(cfl)"))
    end
    cells = cell_count(mesh)
    faces = face_count(mesh)
    fraction = ones(cells)
    moment = zeros(cells, 3)
    face_fraction = ones(faces)
    if shape !== nothing
        measure_octree_body!(fraction, moment, face_fraction, mesh, shape; model=wall_model)
    end
    u = zeros(cells, 3)
    for c in 1:cells
        value = initial_velocity isa Tuple ? initial_velocity : initial_velocity(mesh.centers[c])
        for d in 1:3
            u[c, d] = value[d]
        end
    end
    tolerance = poisson_tolerance === nothing ? 1e-6 * reference_velocity : Float64(poisson_tolerance)
    if !isfinite(tolerance) || tolerance <= 0
        throw(ArgumentError("Poisson tolerance must be finite and positive"))
    end
    if !all(isfinite, u)
        throw(ArgumentError("initial velocity must be finite"))
    end
    poisson = OctreePoisson(mesh, face_fraction; pressure_scheme)
    wall = make_wall_scheme(mesh, shape, fraction, moment, face_fraction, wall_model)
    simulation = OctreeFlowSimulation(mesh, boundaries, Float64(nu), Float64(density), scheme,
        u, zeros(faces), zeros(cells), fraction, moment, face_fraction, wall, shape !== nothing, shape, poisson,
        zeros(cells, 3), zeros(cells, 3), zeros(cells, 3), zeros(cells, 3), zeros(faces, 3), zeros(cells, 3, 3),
        zeros(cells), zeros(cells), zeros(cells),
        0.0, 0, Float64(cfl), Float64(reference_velocity), tolerance, 0.0, 0, zeros(cells,3), projection_areas(mesh), inflow_quadrature, gradient_time)
    apply_octree_bdim!(simulation, simulation.u, 0.0; stage=:predictor)
    interpolate_face_velocity!(simulation, simulation.u, 0.0; from_stage=true)
    project_octree!(simulation, simulation.potential_predictor, 1.0)
    return simulation
end

# 칸 μ₀, μ₁ n과 면 μ₀를 잰다. 면에서는 작은 쪽 칸의 h로 커널 반폭을 정한다.
function measure_octree_body!(fraction, moment, face_fraction, mesh::OctreeFlowMesh, shape::Shape; model=:cell_bdim)
    for c in 1:cell_count(mesh)
        epsilon = wall_width(mesh.sizes[c],model)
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
        epsilon = wall_width(sqrt(mesh.face_area[f]),model)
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

# 경계 면의 속도 값 (3성분)과 확산 플럭스에 쓸 "벽 값이 있는지".
function boundary_face_value(condition::VelocityBC, inside_value, position, axis, t)
    value = condition.velocity(position, t)
    return ((value[1], value[2], value[3]), true)
end

function boundary_face_value(condition::SlipBC, inside_value, position, axis, t)
    value = ntuple(d -> d == axis ? 0.0 : inside_value[d], 3)
    return (value, false)
end

function boundary_face_value(condition::OutflowBC, inside_value, position, axis, t)
    return (inside_value, false)
end

# 대부분인 고정 벽과 유출은 구체적인 자료형을 유지한다. 사용자 속도 함수도 기하 자료와 같은
# Float64 성분으로 정리해 경계 면마다 동적으로 형을 찾는 비용을 줄인다.
@inline function boundary_data(condition, inside_value, position, axis, t)::Tuple{NTuple{3,Float64},Bool}
    if condition isa VelocityBC{ConstantVelocity}
        return (condition.velocity.value, true)
    elseif condition isa OutflowBC
        return (inside_value, false)
    elseif condition isa SlipBC
        return boundary_face_value(condition, inside_value, position, axis, t)
    end
    return boundary_face_value(condition, inside_value, position, axis, t)
end

# 정사각형 유입 면의 법선 속도와 운동량을 별도로 적분한다.
# 한 방향에서 f(η)=4η(1−η), 면 중심 η, 무차원 폭 δ=h/H라 두면
# ⟨f⟩=f(η)−δ²/3, Var(f)=f′(η)²δ²/12+4δ⁴/45이다.
# 포물선 방향이 둘이면 두 일차 모멘트와 두 이차 모멘트를 각각 곱한다.
function inflow_moments(profile,position,area,t)
    peak = profile.peak_velocity * profile.time_factor(t)
    mean_speed = peak
    mean_squared = peak^2
    for direction in profile.profile_axes
        extent = profile.upper[direction] - profile.lower[direction]
        center = (position[direction]-profile.lower[direction])/extent
        width_squared = area/extent^2
        average = 4*center*(1-center) - width_squared/3
        derivative = 4*(1-2*center)
        variance = derivative^2*width_squared/12 + 4*width_squared^2/45
        mean_speed *= average
        mean_squared *= average^2 + variance
    end
    return mean_speed,mean_squared
end

# 면에 수직인 속도 u_n과 같은 성분의 대류항에만 ⟨u_n²⟩−⟨u_n⟩²을 더한다.
# 속도 지정 상수, 임의의 사용자 함수, 미끄럼 및 유출의 처리는 바뀌지 않는다.
@inline function octree_face_data(simulation,condition,inside_value,face,t)::Tuple{NTuple{3,Float64},Bool,Float64}
    mesh = simulation.mesh
    axis = mesh.face_axis[face]
    position = mesh.face_center[face]
    if simulation.inflow_quadrature == :integrated && condition isa VelocityBC
        profile = condition.velocity
        if profile isa ParabolicChannelProfile && profile.axis == axis
            mean_speed,mean_squared = inflow_moments(profile,position,mesh.face_area[face],t)
            velocity = ntuple(i -> i == axis ? mean_speed : 0.0,3)
            return velocity,true,mean_squared-mean_speed^2
        end
    end
    value,has_wall = boundary_data(condition,inside_value,position,axis,t)
    return value,has_wall,0.0
end

"""
    cell_gradients!(gradient, simulation, field, t=simulation.time)

칸마다 Green–Gauss 기울기 ∇φ_c = (1/V_c) Σ_f φ_f n_f A_f (성분 d, 방향 e: `gradient[c, d, e]`).
면값은 거리 가중 중심 보간, 경계 면은 단계 시각 t (s)의 경계 조건 값 (미끄럼·유출은 안쪽 값)이다.
"""
function cell_gradients!(gradient, simulation::OctreeFlowSimulation, field, t::Real=simulation.time)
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
            value, _, _ = octree_face_data(simulation,condition,inside_value,f,t)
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

"""
    octree_momentum_rhs!(rhs, simulation, u, t) -> rhs

칸마다 r_c = −(1/V_c) Σ_f s_f F_f, 면 플럭스 (운동량, m⁴/s²):

    F_f = u_f A_f φ_f − ν A_f (u_위 − u_아래) / d_f

u_f는 면 수직 속도 (발산 0), φ_f는 면의 운동량 값이다. `CentralScheme`은 거리 가중 중심 보간,
`QuickScheme`은 선형 풍상 φ_f = φ_U + ∇φ_U · (x_f − x_U) (옥트리 칸에서 QUICK의 자리를 대신한다).
경계 면: 속도 지정 경계는 확산 플럭스 −ν A (u_b − u_c)/(h/2), 미끄럼·유출은 확산 없음.
"""
function octree_momentum_rhs!(rhs, simulation::OctreeFlowSimulation, u, t::Real; gradient_time=t)
    mesh = simulation.mesh
    nu = simulation.nu
    flux = simulation.face_flux
    upwind = simulation.scheme isa QuickScheme
    if upwind
        cell_gradients!(simulation.gradient, simulation, u, gradient_time)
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
                else
                    value = weight * u[lower, d] + (1 - weight) * u[upper, d]
                end
                diffusive = nu * area * (u[upper, d] - u[lower, d]) / mesh.face_distance[f]
                flux[f, d] = normal_velocity * area * value - diffusive
            end
        else
            inside, condition, outward = boundary_face_info(simulation, f)
            inside_value = (u[inside, 1], u[inside, 2], u[inside, 3])
            value, has_wall, variance = octree_face_data(simulation,condition,inside_value,f,t)
            for d in 1:3
                # 바깥 법선 방향 플럭스를 위쪽 (+축) 방향 플럭스로 바꾼다: F_축 = outward × F_바깥
                outward_flux = outward * normal_velocity * area * value[d]
                if d == axis && variance != 0.0
                    outward_flux += outward * area * variance
                end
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
    apply_octree_bdim!(simulation, u, t) -> u

칸 중심 BDIM: u = μ₀ u* + μ₁ n · ∇u* (정지한 몸, V = 0). ∇u*는 Green–Gauss 기울기다.
"""
function apply_octree_bdim!(simulation::OctreeFlowSimulation, u, t::Real; dt=simulation.last_dt, stage=:none)
    if !simulation.has_body
        return u
    end
    gradient = simulation.gradient
    cell_gradients!(gradient, simulation, u, t)
    if stage != :none
        predict_wall_faces!(simulation.wall,simulation,u,stage == :corrector,dt)
    end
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
            simulation.corrected[c, d] = value
        end
    end
    if simulation.wall isa Union{LinearShearBDIM,BalancedShearBDIM}
        preserve_linear_shear!(simulation,u,dt)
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
    interpolate_face_velocity!(simulation, u, t)

칸 속도를 면 수직 속도로 옮긴다: 안쪽 면은 거리 가중 중심 보간, 경계 면은 경계 조건
(속도 지정: 지정값, 미끄럼: 0, 유출: 안쪽 칸 값). 유출 면 전체에 같은 값을 더해 순 유량을 0으로 맞춘다.
"""
function interpolate_face_velocity!(simulation::OctreeFlowSimulation, u, t::Real; from_stage=false)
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
        value, _, _ = octree_face_data(simulation,condition,inside_value,f,t)
        simulation.face_velocity[f] = value[axis]
        net_outflow += outward * value[axis] * mesh.face_area[f]
        if condition isa OutflowBC
            outflow_area += mesh.face_area[f]
        end
    end
    transfer_wall_faces!(simulation.wall,simulation,from_stage)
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
    project_octree!(simulation, potential, weight) -> (iterations, residual)

면 속도 투영: Σ_f w_f (φ_n − φ_c) = Σ_f s_f u_f A_f를 풀고 u_f ← u_f − μ₀_f (φ_위 − φ_아래)/d_f.
실험용 열린 전환면은 위 차분 대신 행렬과 동일한 묶음 또는 대각선 쌍 차분을 쓴다.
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
    if !isfinite(residual) || residual > simulation.poisson_tolerance * minimum(mesh.sizes)^2
        throw(ErrorException("pressure projection failed after $(iterations) iterations, residual $(residual)"))
    end
    # 면 기울기와 칸 기울기 (양쪽 면의 넓이 가중 평균의 평균)
    # 우변 계산이 끝나면 기울기 저장소의 첫 두 면을 투영 작업 공간으로 쓴다.
    gradient_sum = simulation.gradient
    fill!(view(gradient_sum,:,:,1:2),0.0)
    area_sum = simulation.projection_areas
    for f in 1:face_count(mesh)
        lower = mesh.face_lower[f]
        upper = mesh.face_upper[f]
        if lower == 0 || upper == 0
            continue
        end
        axis = mesh.face_axis[f]
        # 면 보정 μ₀_f ∂φ/∂n. 칸 보정도 같은 값 (μ₀_f를 곱한 기울기)의 평균을 쓴다: 몸 안 쪽 면은 μ₀_f ≈ 0이라
        # 약하게 이어진 칸의 큰 φ가 칸 속도로 새지 않는다.
        groups = simulation.poisson.transitions
        if groups!==nothing && mesh.sizes[lower]!=mesh.sizes[upper] && haskey(groups,f)
            # 묶음은 μ₀=1인 네 면에서만 허용한다.
            face_gradient = octree_normal_gradient(mesh,groups,potential,f)
        else
            # 재시작 일관성을 위해 부분 유체 면의 곱셈과 나눗셈 순서를 유지한다.
            face_gradient = simulation.face_fraction[f] * (potential[upper] - potential[lower]) / mesh.face_distance[f]
        end
        simulation.face_velocity[f] -= face_gradient
        area = mesh.face_area[f]
        gradient_sum[lower, axis, 2] += face_gradient * area
        gradient_sum[upper, axis, 1] += face_gradient * area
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

1. 예측: u* = u⁰ + dt r(u⁰), BDIM, 면 보간, 투영 (φ₁ ≈ dt p)
2. 보정: u = ½(u* + B(u⁰ + dt r(u*))), 면 보간, 투영 (φ₂ ≈ dt p / 2)
3. p = 2 φ₂ / dt
"""
function step!(simulation::OctreeFlowSimulation; dt::Real=stable_time_step(simulation))
    next_time = simulation.time + dt
    if !isfinite(next_time) || next_time <= simulation.time
        throw(ArgumentError("time step must advance the simulation by a finite positive interval"))
    end
    simulation.last_poisson_iterations = 0
    simulation.u_start .= simulation.u
    # 경계에 직접 주는 값은 항상 단계 시각을 쓴다. 기울기만 기존 경로나 단계 경로를 선택한다.
    boundary_time = simulation.gradient_time === :stage ? next_time : simulation.time
    # 1. 예측
    octree_momentum_rhs!(simulation.rhs, simulation, simulation.u_start, simulation.time)
    simulation.heun_rhs .= simulation.rhs
    @. simulation.u = simulation.u_start + dt * simulation.rhs
    apply_octree_bdim!(simulation, simulation.u, boundary_time; dt=dt, stage=:predictor)
    interpolate_face_velocity!(simulation, simulation.u, next_time; from_stage=true)
    simulation.potential_predictor .= simulation.pressure .* dt
    project_octree!(simulation, simulation.potential_predictor, 1.0)
    # 2. 보정
    octree_momentum_rhs!(simulation.rhs, simulation, simulation.u, next_time; gradient_time=boundary_time)
    @. simulation.heun_rhs = 0.5 * (simulation.heun_rhs + simulation.rhs)
    predicted = simulation.projected_velocity
    copyto!(predicted,simulation.u)
    @. simulation.u = simulation.u_start + dt * simulation.rhs
    apply_octree_bdim!(simulation, simulation.u, boundary_time; dt=dt, stage=:corrector)
    @. simulation.u = 0.5 * (predicted + simulation.u)
    interpolate_face_velocity!(simulation, simulation.u, next_time; from_stage=true)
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

균일 격자 `run_until_steady!`와 같은 판정: check_every 단계 사이의 변화 max|Δu|/Δt · L/U² < steady_tolerance.
"""
function run_until_steady!(simulation::OctreeFlowSimulation; end_time::Real, steady_tolerance::Real=1e-5,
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
