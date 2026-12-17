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
- `body_velocity` V (m/s): 몸의 속도. 지금은 정지한 몸만 다룬다 (V = 0).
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
            position = face_center(grid, cell, d)
            distance = signed_distance(shape, position)
            if distance >= epsilon
                continue
            end
            fraction[cell, d] = smoothing_kernel_zero(distance / epsilon)
            if distance <= -epsilon
                continue
            end
            normal = distance_gradient(shape, position, epsilon / 4)
            first = epsilon * smoothing_kernel_first(distance / epsilon)
            for e in 1:3
                moment[cell, d, e] = first * normal[e]
            end
        end
    end
    return BodyCoefficients(fraction, moment, vector_field(grid), true, epsilon)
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
