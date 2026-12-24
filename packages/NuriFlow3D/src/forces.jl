# 결과 읽기: 임의 점의 속도·압력 보간, 검사 체적 운동량 수지로 몸에 걸리는 힘.

# 엇갈림 위치를 고려한 실수 배열 번호. 칸 중심 번호 = (x − origin)/h + 1.5,
# 성분 d의 면 번호는 d 방향만 (x − origin)/h + 2.
function fractional_index(grid::StaggeredGrid, point, staggered_axis::Integer)
    index = zeros(3)
    for a in 1:3
        shift = a == staggered_axis ? 2.0 : 1.5
        index[a] = (point[a] - grid.origin[a]) / grid.h + shift
    end
    return index
end

function trilinear(field, grid::StaggeredGrid, point, staggered_axis::Integer, component)
    index = fractional_index(grid, point, staggered_axis)
    base = zeros(Int, 3)
    weight = zeros(3)
    for a in 1:3
        largest_base = size(field, a) - 1
        base[a] = clamp(floor(Int, index[a]), 1, largest_base)
        weight[a] = clamp(index[a] - base[a], 0.0, 1.0)
    end
    total = 0.0
    for corner in CartesianIndices((0:1, 0:1, 0:1))
        factor = 1.0
        for a in 1:3
            factor *= corner[a] == 1 ? weight[a] : 1 - weight[a]
        end
        cell = CartesianIndex(base[1] + corner[1], base[2] + corner[2], base[3] + corner[3])
        total += factor * (component === nothing ? field[cell] : field[cell, component])
    end
    return total
end

"""
    velocity_at(simulation, point) -> NTuple{3, Float64}

점 `point` (m)의 속도 (m/s). 성분마다 자기 엇갈림 위치에서 3선형 보간한다.
"""
function velocity_at(simulation, point)
    return (trilinear(simulation.u, simulation.grid, point, 1, 1),
            trilinear(simulation.u, simulation.grid, point, 2, 2),
            trilinear(simulation.u, simulation.grid, point, 3, 3))
end

"""
    pressure_at(simulation, point) -> Float64

점 `point`의 운동학 압력 p/ρ (m²/s²). 칸 중심 값의 3선형 보간이다.
"""
pressure_at(simulation, point) = trilinear(simulation.pressure, simulation.grid, point, 0, nothing)

# 속도 기울기 ∂u_d/∂x_b (중심 차분, 간격 h/2).
function velocity_gradient(simulation, point, d::Integer, b::Integer)
    step = simulation.grid.h / 2
    forward = (point[1] + (b == 1 ? step : 0.0), point[2] + (b == 2 ? step : 0.0), point[3] + (b == 3 ? step : 0.0))
    backward = (point[1] - (b == 1 ? step : 0.0), point[2] - (b == 2 ? step : 0.0), point[3] - (b == 3 ? step : 0.0))
    return (velocity_at(simulation, forward)[d] - velocity_at(simulation, backward)[d]) / (2 * step)
end

"""
    control_volume_force(simulation, lower, upper) -> NTuple{3, Float64}

정상 상태에서 상자 [lower, upper] (m) 안의 몸이 받는 힘 (N):

    F_d = −ρ ∮ (u_d u_n + p n_d − ν (∂u_d/∂n + ∂u_n/∂x_d)) dA

n은 상자의 바깥 법선이다. 상자 면은 가장 가까운 칸 면으로 맞춘다. 면은 h × h 조각의 중점 규칙으로 적분한다.
비정상 흐름에서는 상자 안 운동량의 시간 변화 항이 빠지므로 시간 평균에만 쓴다.
비정상 힘은 `TransientForceRecorder`가 시간 변화 항을 더해 계산한다.
"""
function control_volume_force(simulation, lower, upper)
    lower_index, upper_index = box_plane_indices(simulation.grid, lower, upper)
    transport, pressure = control_volume_flux_force(simulation, lower_index, upper_index)
    return ntuple(d -> transport[d] + pressure[d], 3)
end

# 상자 면을 가장 가까운 칸 면 번호 (0 … N)로 맞춘다.
function box_plane_indices(grid::StaggeredGrid, lower, upper)
    h = grid.h
    lower_index = [round(Int, (lower[a] - grid.origin[a]) / h) for a in 1:3]
    upper_index = [round(Int, (upper[a] - grid.origin[a]) / h) for a in 1:3]
    for a in 1:3
        if lower_index[a] < 0 || upper_index[a] <= lower_index[a] || upper_index[a] > grid.dims[a]
            throw(ArgumentError("control volume must lie inside the domain, axis $(a)"))
        end
    end
    return (lower_index, upper_index)
end

# 상자 면 적분 −ρ ∮ (u_d u_n + p n_d − ν (∂u_d/∂n + ∂u_n/∂x_d)) dA (N). 상자는 칸 면 번호로 준다.
# 결과: (운동량 수송 + 점성 몫, 압력 몫). 비정상 기록에서 두 몫의 시간 위치가 다르므로 나눠 돌려준다.
function control_volume_flux_force(simulation, lower_index, upper_index)
    grid = simulation.grid
    h = grid.h
    force = zeros(3)
    pressure_force = zeros(3)
    for axis in 1:3
        others = [b for b in 1:3 if b != axis]
        for side in (-1, 1)
            plane_index = side < 0 ? lower_index[axis] : upper_index[axis]
            plane_coordinate = grid.origin[axis] + plane_index * h
            for second in lower_index[others[2]]:(upper_index[others[2]] - 1)
                for first in lower_index[others[1]]:(upper_index[others[1]] - 1)
                    point = zeros(3)
                    point[axis] = plane_coordinate
                    point[others[1]] = grid.origin[others[1]] + (first + 0.5) * h
                    point[others[2]] = grid.origin[others[2]] + (second + 0.5) * h
                    position = (point[1], point[2], point[3])
                    velocity = velocity_at(simulation, position)
                    pressure = pressure_at(simulation, position)
                    normal_velocity = side * velocity[axis]
                    nu = viscosity_at(simulation, position)
                    for d in 1:3
                        stress = nu * (velocity_gradient(simulation, position, d, axis) +
                                       velocity_gradient(simulation, position, axis, d))
                        flux = velocity[d] * normal_velocity - side * stress
                        force[d] -= flux * h^2
                        if d == axis
                            pressure_force[d] -= side * pressure * h^2
                        end
                    end
                end
            end
        end
    end
    rho = simulation.density
    return ((rho * force[1], rho * force[2], rho * force[3]), (rho * pressure_force[1], rho * pressure_force[2], rho * pressure_force[3]))
end

# 몸 표면 점 x_s의 바깥 법선 n과, 유체 쪽 두 점 (거리 s₁ = 1.5 h, s₂ = 3 h).
# BDIM 전이층 (|d| < ε = h) 밖에서 값을 읽어 표면으로 외삽한다.
const SURFACE_SAMPLE_FIRST = 1.5
const SURFACE_SAMPLE_SECOND = 3.0

"""
    surface_pressure(simulation, shape, point) -> Float64

몸 표면의 운동학 압력 p/ρ (m²/s²). `point`를 표면으로 옮긴 뒤 (x_s = x − d n),
유체 쪽 두 점의 압력으로 선형 외삽한다: p_s = (s₂ p(s₁) − s₁ p(s₂)) / (s₂ − s₁).
"""
function surface_pressure(simulation, shape::Shape, point)
    h = simulation.grid.h
    normal = distance_gradient(shape, point, h / 4)
    distance = signed_distance(shape, point)
    surface = (point[1] - distance * normal[1], point[2] - distance * normal[2], point[3] - distance * normal[3])
    first = SURFACE_SAMPLE_FIRST * h
    second = SURFACE_SAMPLE_SECOND * h
    p_first = pressure_at(simulation, offset_point(surface, normal, first))
    p_second = pressure_at(simulation, offset_point(surface, normal, second))
    return (second * p_first - first * p_second) / (second - first)
end

# 몸 표면 점의 속도 (m/s): 정지한 몸은 0, 움직이는 몸은 강체 속도.
surface_velocity(shape::Shape, point) = (0.0, 0.0, 0.0)
surface_velocity(shape::MovingShape, point) = body_point_velocity(shape.motion, point, shape.time)

offset_point(point, normal, distance) = (point[1] + distance * normal[1], point[2] + distance * normal[2], point[3] + distance * normal[3])

"""
    surface_force(simulation, shape) -> (pressure_force, viscous_force, area)

몸 표면 적분으로 몸이 받는 힘 (N):

    F = ∮ (−p n + μ ∂w/∂n) dA,   w = u − V_s

점착 벽에서 점성 응력 벡터는 τ·n = μ ∂w/∂n이다 (∂w_n/∂n = 0). V_s는 표면 속도 (정지한 몸은 0,
`MovingShape`는 강체 속도. 회전하는 몸에서는 강체 회전의 변형률이 0이라 이 식이 그대로 맞는다).
표면 적분은 부드러운 델타 함수 δ_ε(d) = (1 + cos(π d/ε)) / (2ε) (|d| < ε, ε = h)로 칸 합으로 바꾼다:
∮ f dA ≈ Σ f(x_s) δ_ε(d) h³. f는 표면점 x_s에서 유체 쪽 두 점으로 외삽한다:
p_s는 선형 외삽, ∂u/∂n은 u(0) = 0을 쓰는 2차 곡선 u(s) = a s + b s²의 기울기 a
= (s₂² u(s₁) − s₁² u(s₂)) / (s₁ s₂ (s₂ − s₁)).
압력은 표면 평균 p̄를 뺀 값을 쓴다 (이산 합 Σ δ_ε n h³이 0이 아닐 때 압력 기준값이 힘에 새지 않게).
`area`는 같은 방법으로 잰 겉넓이 Σ δ_ε h³ (적분 점검용, m²)다.
"""
function surface_force(simulation, shape::Shape)
    samples = surface_samples(simulation, shape)
    pressure_force = zeros(3)
    viscous_force = zeros(3)
    for n in eachindex(samples.weights)
        mu = simulation.density * viscosity_at_rate(simulation, norm3(samples.slopes[n]))
        for d in 1:3
            pressure_force[d] -= simulation.density * samples.pressures[n] * samples.normals[n][d] * samples.weights[n]
            viscous_force[d] += mu * samples.slopes[n][d] * samples.weights[n]
        end
    end
    return (Tuple(pressure_force), Tuple(viscous_force), samples.area)
end

"""
    surface_moment(simulation, shape, reference_point) -> NTuple{3, Float64}

몸 표면 적분으로 몸이 받는 모멘트 (N m), 기준점 x₀ (m) 둘레:

    M = ∮ (x_s − x₀) × (−p n + μ ∂w/∂n) dA,   w = u − V_s

표면점, 법선, 표면 압력, 법선 미분은 `surface_force`와 같은 방법으로 잰다.
"""
function surface_moment(simulation, shape::Shape, reference_point)
    samples = surface_samples(simulation, shape)
    moment = zeros(3)
    for n in eachindex(samples.weights)
        mu = simulation.density * viscosity_at_rate(simulation, norm3(samples.slopes[n]))
        traction = ntuple(3) do d
            -simulation.density * samples.pressures[n] * samples.normals[n][d] + mu * samples.slopes[n][d]
        end
        arm = ntuple(a -> samples.points[n][a] - reference_point[a], 3)
        moment[1] += (arm[2] * traction[3] - arm[3] * traction[2]) * samples.weights[n]
        moment[2] += (arm[3] * traction[1] - arm[1] * traction[3]) * samples.weights[n]
        moment[3] += (arm[1] * traction[2] - arm[2] * traction[1]) * samples.weights[n]
    end
    return Tuple(moment)
end

# 표면 적분 표본: 띠 (|d| < ε = h) 칸마다 무게 δ_ε h³, 표면점, 법선, 표면 압력 (표면 평균을 뺀 값), 상대 속도의 법선 미분.
function surface_samples(simulation, shape::Shape)
    grid = simulation.grid
    h = grid.h
    epsilon = h
    first = SURFACE_SAMPLE_FIRST * h
    second = SURFACE_SAMPLE_SECOND * h
    weights = Float64[]
    points = NTuple{3, Float64}[]
    normals = NTuple{3, Float64}[]
    pressures = Float64[]
    slopes = NTuple{3, Float64}[]
    # 몸 상자 근처 칸만 본다.
    nearby = intersect(interior_cells(grid), body_region(grid, shape, 2 * h))
    for cell in nearby
        center = cell_center(grid, cell)
        distance = signed_distance(shape, center)
        if abs(distance) >= epsilon
            continue
        end
        weight = (1 + cos(pi * distance / epsilon)) / (2 * epsilon) * h^3
        normal = distance_gradient(shape, center, h / 4)
        surface = (center[1] - distance * normal[1], center[2] - distance * normal[2], center[3] - distance * normal[3])
        point_first = offset_point(surface, normal, first)
        point_second = offset_point(surface, normal, second)
        p_first = pressure_at(simulation, point_first)
        p_second = pressure_at(simulation, point_second)
        u_first = velocity_at(simulation, point_first)
        u_second = velocity_at(simulation, point_second)
        # 몸 표면 속도 V_s를 뺀 상대 속도 w = u − V_s로 기울기를 잰다 (w(0) = 0).
        wall = surface_velocity(shape, surface)
        slope = ntuple(d -> (second^2 * (u_first[d] - wall[d]) - first^2 * (u_second[d] - wall[d])) / (first * second * (second - first)), 3)
        push!(weights, weight)
        push!(points, surface)
        push!(normals, normal)
        push!(pressures, (second * p_first - first * p_second) / (second - first))
        push!(slopes, slope)
    end
    # 압력의 상수 기준을 뺀다. 닫힌 면에서 ∮ n dA = 0이라 참 힘은 상수 압력과 무관하지만,
    # 이산 합 Σ w n은 정확히 0이 아니므로 p − p̄ (p̄ = Σ w p / Σ w)를 쓴다.
    area = sum(weights)
    mean_pressure = sum(weights .* pressures) / area
    pressures .-= mean_pressure
    return (weights=weights, points=points, normals=normals, pressures=pressures, slopes=slopes, area=area)
end
