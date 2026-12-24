# 경계 자료 몰입법 (BDIM, Weymouth·Yue 2011; 2차 보정 Maertens·Weymouth 2015).
# 형상의 부호 거리 d로 각 속도 면의 "유체 비율" μ₀와 보정 계수 μ₁을 만든다.
# 같은 방식을 쓰는 공개 코드: WaterLily.jl (Weymouth·Font 2023).

"""
    smoothing_kernel_zero(r) -> Float64

0차 적분 커널 μ₀(r) = 1/2 + r/2 + sin(π r)/(2π), r = d/ε ∈ [−1, 1].
r ≤ −1 (몸 안)에서 0, r ≥ 1 (유체)에서 1이다. 부드러운 체적 비율로 읽는다.
"""
function smoothing_kernel_zero(r::Real)
    if r <= -1
        return 0.0
    end
    if r >= 1
        return 1.0
    end
    return 0.5 + 0.5 * r + sin(pi * r) / (2 * pi)
end

"""
    smoothing_kernel_first(r) -> Float64

1차 적분 커널 (무차원) κ₁(r) = (1 − r²)/4 − (r sin(π r) + (1 + cos(π r))/π) / (2π).
μ₁ = ε κ₁(d/ε)이다. 경계 근처 속도의 법선 미분을 보정해 경계 조건 오차를 2차로 줄인다.
유도: 커널 φ(t) = (1 + cos πt)/2의 유체 쪽 1차 모멘트 κ₁(r) = ∫_{−r}^{1} t φ(t) dt.
"""
function smoothing_kernel_first(r::Real)
    if abs(r) >= 1
        return 0.0
    end
    return 0.25 * (1 - r^2) - (r * sin(pi * r) + (1 + cos(pi * r)) / pi) / (2 * pi)
end

"""
    BodyCoefficients

BDIM 계수 (각 속도 면).

- `fluid_fraction` μ₀ (무차원, 몸 안 0, 유체 1). 압력 방정식의 면 계수로도 쓴다.
- `first_moment` μ₁ n (m): 성분 d, 방향 e의 값 `first_moment[I, d, e]`.
- `body_velocity` V (m/s): 몸의 속도. 정지한 몸은 0, 움직이는 몸은 `update_moving_body!`가 몸 근처에 채운다.
- `has_body`: 몸이 없으면 BDIM 단계를 건너뛴다.
"""
struct BodyCoefficients
    fluid_fraction::Array{Float64, 4}
    first_moment::Array{Float64, 5}
    body_velocity::Array{Float64, 4}
    has_body::Bool
    epsilon_m::Float64
end

"""
    empty_body(grid) -> BodyCoefficients

몸이 없는 영역: μ₀ = 1, μ₁ = 0.
"""
function empty_body(grid::StaggeredGrid)
    fraction = ones((array_size(grid)..., 3))
    moment = zeros((array_size(grid)..., 3, 3))
    return BodyCoefficients(fraction, moment, vector_field(grid), false, 0.0)
end

"""
    measure_body(grid, shape; epsilon_m=grid.h) -> BodyCoefficients

모든 속도 면에서 부호 거리 d (m, 유체 쪽 양수)를 재서 BDIM 계수를 만든다.

- μ₀ = κ₀(d/ε)
- μ₁ = ε κ₁(d/ε) n, n = ∇d / |∇d| (중심 차분, 간격 ε/4)

ε는 커널 반폭이다. 기본값 h (전이 폭 2h, WaterLily 기본값과 같다).
"""
function measure_body(grid::StaggeredGrid, shape::Shape; epsilon_m::Real=grid.h)
    epsilon = Float64(epsilon_m)
    if epsilon <= 0
        throw(ArgumentError("BDIM kernel half width must be positive, got $(epsilon)"))
    end
    fraction = ones((array_size(grid)..., 3))
    moment = zeros((array_size(grid)..., 3, 3))
    all_cells = CartesianIndices(array_size(grid))
    threaded_slabs(all_cells) do cell
        for d in 1:3
            measure_face!(fraction, moment, cell, d, shape, face_center(grid, cell, d), epsilon)
        end
    end
    return BodyCoefficients(fraction, moment, vector_field(grid), true, epsilon)
end

# 면 하나 (칸 cell, 성분 d, 위치 position)의 μ₀와 μ₁ n을 잰다. 유체 쪽 먼 면 (d ≥ ε)은 그대로 둔다.
function measure_face!(fraction, moment, cell, d::Integer, shape::Shape, position, epsilon::Float64)
    distance = signed_distance(shape, position)
    if distance >= epsilon
        return nothing
    end
    fraction[cell, d] = smoothing_kernel_zero(distance / epsilon)
    if distance <= -epsilon
        return nothing
    end
    normal = distance_gradient(shape, position, epsilon / 4)
    first = epsilon * smoothing_kernel_first(distance / epsilon)
    for e in 1:3
        moment[cell, d, e] = first * normal[e]
    end
    return nothing
end

"""
    body_region(grid, shape, margin_m) -> CartesianIndices

몸의 상자를 `margin_m` (m)만큼 넓힌 영역을 덮는 칸 번호 범위 (유령 칸 포함 배열 번호).
"""
function body_region(grid::StaggeredGrid, shape::Shape, margin_m::Real)
    box = bounding_box(shape)
    ranges = ntuple(3) do a
        first_index = floor(Int, (box.lo[a] - margin_m - grid.origin[a]) / grid.h) + 1
        last_index = ceil(Int, (box.hi[a] + margin_m - grid.origin[a]) / grid.h) + 2
        clamp(first_index, 1, grid.dims[a] + 2):clamp(last_index, 1, grid.dims[a] + 2)
    end
    return CartesianIndices(ranges)
end

"""
    FixedBody(grid, shape; epsilon_m=grid.h)

움직이는 몸과 함께 두는 멈춘 몸 (통의 벽, 방해판). 시간에 따라 변하지 않으므로 한 번만 잰다.

- `coefficients`: 멈춘 몸만 있을 때의 BDIM 계수
- `distances`: 속도 면마다 멈춘 몸까지의 부호 거리 (m)
"""
struct FixedBody
    shape::Shape
    coefficients::BodyCoefficients
    distances::Array{Float64, 4}
end

function FixedBody(grid::StaggeredGrid, shape::Shape; epsilon_m::Real=grid.h)
    distances = vector_field(grid)
    threaded_slabs(CartesianIndices(array_size(grid))) do cell
        for d in 1:3
            distances[cell, d] = signed_distance(shape, face_center(grid, cell, d))
        end
    end
    return FixedBody(shape, measure_body(grid, shape; epsilon_m=epsilon_m), distances)
end

"""
    update_moving_body!(body, grid, moving, previous_region, fixed=nothing) -> region

움직이는 몸 (`MovingShape`, 시각 t)의 BDIM 계수를 다시 잰다.

1. 지난 영역 `previous_region`을 유체로 되돌린다: μ₀ = 1, μ₁ = 0, V = 0. 멈춘 몸 `fixed` (`FixedBody`)가 있으면 그 몸만 있을 때의 값으로 되돌린다.
2. 새 영역 (몸 상자 + ε + 2h)의 면마다 μ₀, μ₁ n과 몸 속도 V(x, t) = ṡ + Ω × (x − c₀ − s)를 잰다.
   멈춘 몸이 더 가까운 면은 그대로 둔다 (V = 0).
   몸에서 ε + 2h보다 먼 칸은 건너뛴다: μ₀ < 1인 면과 그 옆 면 (∇f에 쓴다)은 모두 그 안에 있다.

몸 근처만 다시 재므로 한 단계 비용이 영역 전체 측정보다 훨씬 작다. 새 영역을 돌려준다.
"""
function update_moving_body!(body::BodyCoefficients, grid::StaggeredGrid, moving::MovingShape, previous_region,
                             fixed::Union{Nothing, FixedBody}=nothing)
    for cell in previous_region
        for d in 1:3
            body.fluid_fraction[cell, d] = fixed === nothing ? 1.0 : fixed.coefficients.fluid_fraction[cell, d]
            body.body_velocity[cell, d] = 0.0
            for e in 1:3
                body.first_moment[cell, d, e] = fixed === nothing ? 0.0 : fixed.coefficients.first_moment[cell, d, e]
            end
        end
    end
    epsilon = body.epsilon_m
    region = body_region(grid, moving, epsilon + 2 * grid.h)
    # 칸 중심에서 면 중심까지는 h/2이고, 부호 거리는 그보다 많이 변하지 않는다.
    reach = epsilon + 2.5 * grid.h
    threaded_slabs(region) do cell
        if signed_distance(moving, cell_center(grid, cell)) > reach
            return nothing
        end
        for d in 1:3
            position = face_center(grid, cell, d)
            if fixed !== nothing && fixed.distances[cell, d] < signed_distance(moving, position)
                continue
            end
            body.body_velocity[cell, d] = body_point_velocity(moving.motion, position, moving.time)[d]
            measure_face!(body.fluid_fraction, body.first_moment, cell, d, moving, position, epsilon)
        end
    end
    return region
end

# 부호 거리의 단위 기울기 (바깥 법선).
function distance_gradient(shape::Shape, position, step::Float64)
    gradient = zeros(3)
    for e in 1:3
        forward = (position[1] + (e == 1 ? step : 0.0), position[2] + (e == 2 ? step : 0.0), position[3] + (e == 3 ? step : 0.0))
        backward = (position[1] - (e == 1 ? step : 0.0), position[2] - (e == 2 ? step : 0.0), position[3] - (e == 3 ? step : 0.0))
        gradient[e] = (signed_distance(shape, forward) - signed_distance(shape, backward)) / (2 * step)
    end
    magnitude = sqrt(gradient[1]^2 + gradient[2]^2 + gradient[3]^2)
    if magnitude < 1e-12
        return (0.0, 0.0, 0.0)
    end
    return (gradient[1] / magnitude, gradient[2] / magnitude, gradient[3] / magnitude)
end

"""
    apply_bdim!(u, predicted, body, grid, scratch) -> u

BDIM 속도 갱신 (Maertens·Weymouth 2015 식 (13)의 꼴):

    u = V + μ₀ f + μ₁ n · ∇f,   f = u* − V

u*는 몸을 모르는 예측 속도 (`predicted`, `u`와 같은 배열이어도 된다)다. 유체 쪽 (μ₀ = 1, μ₁ = 0)에서는 u = u*이다.
"""
function apply_bdim!(u, predicted, body::BodyCoefficients, grid::StaggeredGrid, scratch)
    if !body.has_body
        return u
    end
    h = grid.h
    # f = u* − V
    scratch .= predicted .- body.body_velocity
    threaded_slabs(interior_cells(grid)) do cell
        for d in 1:3
            fraction = body.fluid_fraction[cell, d]
            if fraction == 1.0
                continue
            end
            value = fraction * scratch[cell, d]
            for e in 1:3
                moment = body.first_moment[cell, d, e]
                if moment != 0.0
                    offset = unit_offset(e)
                    derivative = (scratch[cell + offset, d] - scratch[cell - offset, d]) / (2 * h)
                    value += moment * derivative
                end
            end
            u[cell, d] = body.body_velocity[cell, d] + value
        end
    end
    return u
end
