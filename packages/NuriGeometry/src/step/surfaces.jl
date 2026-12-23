# STEP 면의 바탕 곡면이다. 곡면마다 점 S(u, v), 매개변수 역계산, 주기, 특이점, 곡률을 정의한다.
# 모든 곡면의 자연 법선은 S_u × S_v 방향이다. 좌표는 이미 m로 바뀐 값이다.

"""
    StepSurface

STEP 곡면 S(u, v)의 상위 타입.

- `surface_point(surface, u, v)`: 점 (m).
- `surface_parameters(surface, p, guess)`: p에 가장 가까운 점의 (u, v). `guess`는 앞 점의 (u, v) 또는 `nothing`.
- `surface_periods(surface)`: (u 주기, v 주기). 주기가 없으면 0.
- `surface_poles(surface)`: 한 매개변수 선 전체가 한 점으로 모이는 특이점 (구의 극, 원뿔 꼭짓점).
- `surface_curvature(surface, u, v)`: 주곡률의 합 |κ₁ + κ₂| (1/m).
"""
abstract type StepSurface end

surface_periods(::StepSurface) = (0.0, 0.0)

"""
    SurfacePole(free_axis, fixed_value, point)

특이점. `free_axis`가 1이면 v = `fixed_value`인 선 (u가 자유), 2면 u = `fixed_value`인 선이 한 점 `point`다.
"""
struct SurfacePole
    free_axis::Int
    fixed_value::Float64
    point::Point3
end

surface_poles(::StepSurface) = SurfacePole[]

"""
    AxisFrame(origin, x, y, z)

오른손 직교 좌표계 (단위 벡터). STEP의 AXIS2_PLACEMENT_3D다.
"""
struct AxisFrame
    origin::Point3
    x::Point3
    y::Point3
    z::Point3
end

function unit3(vector::Point3)
    size = norm3(vector)
    if size <= 0
        throw(ArgumentError("a direction must be nonzero"))
    end
    return scale3(vector, 1 / size)
end

function AxisFrame(origin::Point3, z_direction::Point3, x_hint::Union{Nothing, Point3})
    z = unit3(z_direction)
    x = nothing
    if x_hint !== nothing
        projected = sub3(x_hint, scale3(z, dot3(x_hint, z)))
        if norm3(projected) > 1e-9 * norm3(x_hint)
            x = unit3(projected)
        end
    end
    if x === nothing
        # 기준 방향이 없으면 z와 가장 덜 나란한 좌표축을 쓴다.
        axis = argmin(abs.(z))
        hint = ntuple(index -> index == axis ? 1.0 : 0.0, 3)
        x = unit3(sub3(hint, scale3(z, dot3(hint, z))))
    end
    return AxisFrame(origin, x, cross3(z, x), z)
end

local_coordinates(frame::AxisFrame, p::Point3) =
    (dot3(sub3(p, frame.origin), frame.x), dot3(sub3(p, frame.origin), frame.y), dot3(sub3(p, frame.origin), frame.z))

global_point(frame::AxisFrame, x::Float64, y::Float64, z::Float64) =
    add3(frame.origin, add3(scale3(frame.x, x), add3(scale3(frame.y, y), scale3(frame.z, z))))

"""
    PlaneSurface(frame)

평면 S(u, v) = o + u x + v y.
"""
struct PlaneSurface <: StepSurface
    frame::AxisFrame
end

surface_point(surface::PlaneSurface, u::Float64, v::Float64) = global_point(surface.frame, u, v, 0.0)
surface_curvature(::PlaneSurface, u::Float64, v::Float64) = 0.0

function surface_parameters(surface::PlaneSurface, p::Point3, guess)
    x, y, _ = local_coordinates(surface.frame, p)
    return (x, y)
end

"""
    ConeSurface(frame, radius_m, slope)

원기둥 (slope = 0)과 원뿔. S(u, v) = o + (R + v tan α)(cos u x + sin u y) + v z, slope = tan α.
"""
struct ConeSurface <: StepSurface
    frame::AxisFrame
    radius_m::Float64
    slope::Float64
end

surface_periods(::ConeSurface) = (2 * pi, 0.0)

function surface_point(surface::ConeSurface, u::Float64, v::Float64)
    radius = surface.radius_m + v * surface.slope
    sine, cosine = sincos(u)
    return global_point(surface.frame, radius * cosine, radius * sine, v)
end

function surface_parameters(surface::ConeSurface, p::Point3, guess)
    x, y, z = local_coordinates(surface.frame, p)
    # 꼭짓점 너머의 반대쪽 원뿔에서는 반지름이 음수라 각이 반대다.
    if surface.radius_m + z * surface.slope < 0
        return (atan(-y, -x), z)
    end
    return (atan(y, x), z)
end

function surface_poles(surface::ConeSurface)
    if surface.slope == 0
        return SurfacePole[]
    end
    apex_v = -surface.radius_m / surface.slope
    return [SurfacePole(1, apex_v, global_point(surface.frame, 0.0, 0.0, apex_v))]
end

function surface_curvature(surface::ConeSurface, u::Float64, v::Float64)
    radius = abs(surface.radius_m + v * surface.slope)
    # 원뿔의 0이 아닌 주곡률은 cos α / r다.
    return 1 / max(radius * sqrt(1 + surface.slope^2), floatmin(Float64))
end

"""
    SphereSurface(frame, radius_m)

구 S(u, v) = o + R cos v (cos u x + sin u y) + R sin v z.
"""
struct SphereSurface <: StepSurface
    frame::AxisFrame
    radius_m::Float64
end

surface_periods(::SphereSurface) = (2 * pi, 0.0)

function surface_point(surface::SphereSurface, u::Float64, v::Float64)
    sine_u, cosine_u = sincos(u)
    sine_v, cosine_v = sincos(v)
    radius = surface.radius_m
    return global_point(surface.frame, radius * cosine_v * cosine_u, radius * cosine_v * sine_u, radius * sine_v)
end

function surface_parameters(surface::SphereSurface, p::Point3, guess)
    x, y, z = local_coordinates(surface.frame, p)
    return (atan(y, x), atan(z, hypot(x, y)))
end

function surface_poles(surface::SphereSurface)
    radius = surface.radius_m
    return [SurfacePole(1, -pi / 2, global_point(surface.frame, 0.0, 0.0, -radius)),
            SurfacePole(1, pi / 2, global_point(surface.frame, 0.0, 0.0, radius))]
end

surface_curvature(surface::SphereSurface, u::Float64, v::Float64) = 2 / surface.radius_m

"""
    TorusSurface(frame, major_radius_m, minor_radius_m)

원환 S(u, v) = o + (R + r cos v)(cos u x + sin u y) + r sin v z.
R < r (스스로 만나는 원환)이면 바깥쪽 부분만 쓰고, 축과 만나는 두 점이 특이점이다.
"""
struct TorusSurface <: StepSurface
    frame::AxisFrame
    major_radius_m::Float64
    minor_radius_m::Float64
end

is_spindle(surface::TorusSurface) = surface.major_radius_m < surface.minor_radius_m
surface_periods(surface::TorusSurface) = is_spindle(surface) ? (2 * pi, 0.0) : (2 * pi, 2 * pi)

function surface_point(surface::TorusSurface, u::Float64, v::Float64)
    sine_u, cosine_u = sincos(u)
    sine_v, cosine_v = sincos(v)
    radius = surface.major_radius_m + surface.minor_radius_m * cosine_v
    return global_point(surface.frame, radius * cosine_u, radius * sine_u, surface.minor_radius_m * sine_v)
end

function surface_parameters(surface::TorusSurface, p::Point3, guess)
    x, y, z = local_coordinates(surface.frame, p)
    return (atan(y, x), atan(z, hypot(x, y) - surface.major_radius_m))
end

function surface_poles(surface::TorusSurface)
    if !is_spindle(surface)
        return SurfacePole[]
    end
    limit = acos(-surface.major_radius_m / surface.minor_radius_m)
    height = surface.minor_radius_m * sin(limit)
    return [SurfacePole(1, -limit, global_point(surface.frame, 0.0, 0.0, -height)),
            SurfacePole(1, limit, global_point(surface.frame, 0.0, 0.0, height))]
end

function surface_curvature(surface::TorusSurface, u::Float64, v::Float64)
    radius = surface.major_radius_m + surface.minor_radius_m * cos(v)
    # κ₁ = 1/r, κ₂ = cos v / (R + r cos v)
    return abs(1 / surface.minor_radius_m + cos(v) / max(radius, 1e-12 * surface.minor_radius_m))
end

"""
    BSplineSurface(degrees, knots_u, knots_v, poles, weights)

B-스플라인 곡면 S(u, v) = Σ N_i(u) N_j(v) w_ij P_ij / Σ N_i(u) N_j(v) w_ij.
마주 보는 두 변이 같은 곡선이면 그 방향으로 닫힌 것으로 보고, 한 변이 한 점이면 특이점으로 본다.
"""
struct BSplineSurface <: StepSurface
    degrees::NTuple{2, Int}
    knots_u::Vector{Float64}
    knots_v::Vector{Float64}
    poles::Matrix{Point3}
    weights::Matrix{Float64}
    first_parameters::NTuple{2, Float64}
    last_parameters::NTuple{2, Float64}
    periods::NTuple{2, Float64}
    singular_points::Vector{SurfacePole}
    sample_u::Vector{Float64}
    sample_v::Vector{Float64}
    sample_points::Matrix{Point3}
end

const MAX_SURFACE_SAMPLES = 80

function BSplineSurface(degrees::NTuple{2, Int}, knots_u::Vector{Float64}, knots_v::Vector{Float64},
                        poles::Matrix{Point3}, weights::Matrix{Float64})
    check_knots(knots_u, degrees[1], size(poles, 1))
    check_knots(knots_v, degrees[2], size(poles, 2))
    if size(weights) != size(poles) || !all(weights .> 0)
        throw(ArgumentError("B-spline surface weights must be positive, one per control point"))
    end
    first_parameters = (knots_u[degrees[1] + 1], knots_v[degrees[2] + 1])
    last_parameters = (knots_u[size(poles, 1) + 1], knots_v[size(poles, 2) + 1])
    sample_u = surface_samples(knots_u, degrees[1], size(poles, 1))
    sample_v = surface_samples(knots_v, degrees[2], size(poles, 2))
    open_surface = BSplineSurface(degrees, knots_u, knots_v, poles, weights, first_parameters, last_parameters,
                                  (0.0, 0.0), SurfacePole[], sample_u, sample_v, Matrix{Point3}(undef, 0, 0))
    samples = [surface_point(open_surface, u, v) for u in sample_u, v in sample_v]
    size_m = maximum(norm3(sub3(point, samples[1, 1])) for point in samples)
    tolerance = CLOSED_GEOMETRY_TOLERANCE * size_m
    same_points(first, second) = all(norm3(sub3(a, b)) <= tolerance for (a, b) in zip(first, second))
    is_point(line) = all(norm3(sub3(point, line[1])) <= tolerance for point in line)

    singular_points = SurfacePole[]
    for (column, value) in ((1, first_parameters[2]), (size(samples, 2), last_parameters[2]))
        if is_point(view(samples, :, column))
            push!(singular_points, SurfacePole(1, value, samples[1, column]))
        end
    end
    for (row, value) in ((1, first_parameters[1]), (size(samples, 1), last_parameters[1]))
        if is_point(view(samples, row, :))
            push!(singular_points, SurfacePole(2, value, samples[row, 1]))
        end
    end
    closed_u = same_points(view(samples, 1, :), view(samples, size(samples, 1), :)) && !is_point(view(samples, 1, :))
    closed_v = same_points(view(samples, :, 1), view(samples, :, size(samples, 2))) && !is_point(view(samples, :, 1))
    periods = (closed_u ? last_parameters[1] - first_parameters[1] : 0.0,
               closed_v ? last_parameters[2] - first_parameters[2] : 0.0)
    return BSplineSurface(degrees, knots_u, knots_v, poles, weights, first_parameters, last_parameters,
                          periods, singular_points, sample_u, sample_v, samples)
end

# 매듭 구간마다 차수 + 2개 (전체 MAX_SURFACE_SAMPLES 이하)의 표본 매개변수
function surface_samples(knots, degree, pole_count)
    breaks = distinct_domain_knots(knots, degree, pole_count)
    pieces = clamp(MAX_SURFACE_SAMPLES ÷ (length(breaks) - 1), 1, degree + 2)
    parameters = Float64[]
    for index in 1:(length(breaks) - 1)
        for piece in 0:(pieces - 1)
            push!(parameters, breaks[index] + (breaks[index + 1] - breaks[index]) * piece / pieces)
        end
    end
    push!(parameters, breaks[end])
    return parameters
end

surface_periods(surface::BSplineSurface) = surface.periods
surface_poles(surface::BSplineSurface) = surface.singular_points

# 점과 1계 미분 S, S_u, S_v
function surface_derivatives(surface::BSplineSurface, u::Float64, v::Float64)
    wrapped_u = wrap_parameter(u, surface.first_parameters[1], surface.periods[1])
    wrapped_v = wrap_parameter(v, surface.first_parameters[2], surface.periods[2])
    inner_u = clamp(wrapped_u, surface.first_parameters[1], surface.last_parameters[1])
    inner_v = clamp(wrapped_v, surface.first_parameters[2], surface.last_parameters[2])
    span_u = knot_span(surface.knots_u, surface.degrees[1], size(surface.poles, 1), inner_u)
    span_v = knot_span(surface.knots_v, surface.degrees[2], size(surface.poles, 2), inner_v)
    values_u, slopes_u = basis_functions(surface.knots_u, surface.degrees[1], span_u, inner_u)
    values_v, slopes_v = basis_functions(surface.knots_v, surface.degrees[2], span_v, inner_v)
    # 가중 좌표 A = Σ N N w P와 가중치 w = Σ N N w, 그리고 각각의 미분
    zero_point = (0.0, 0.0, 0.0)
    sum_point = zero_point
    sum_u = zero_point
    sum_v = zero_point
    weight = 0.0
    weight_u = 0.0
    weight_v = 0.0
    for j in 1:(surface.degrees[2] + 1)
        for i in 1:(surface.degrees[1] + 1)
            row = span_u - surface.degrees[1] - 1 + i
            column = span_v - surface.degrees[2] - 1 + j
            pole_weight = surface.weights[row, column]
            pole = surface.poles[row, column]
            factor = values_u[i] * values_v[j] * pole_weight
            factor_u = slopes_u[i] * values_v[j] * pole_weight
            factor_v = values_u[i] * slopes_v[j] * pole_weight
            sum_point = add3(sum_point, scale3(pole, factor))
            sum_u = add3(sum_u, scale3(pole, factor_u))
            sum_v = add3(sum_v, scale3(pole, factor_v))
            weight += factor
            weight_u += factor_u
            weight_v += factor_v
        end
    end
    point = scale3(sum_point, 1 / weight)
    slope_u = scale3(sub3(sum_u, scale3(point, weight_u)), 1 / weight)
    slope_v = scale3(sub3(sum_v, scale3(point, weight_v)), 1 / weight)
    return point, slope_u, slope_v
end

surface_point(surface::BSplineSurface, u::Float64, v::Float64) = surface_derivatives(surface, u, v)[1]

function surface_parameters(surface::BSplineSurface, p::Point3, guess)
    size_m = norm3(sub3(surface.sample_points[1, 1], surface.sample_points[end, end])) +
             norm3(sub3(surface.sample_points[1, end], surface.sample_points[end, 1]))
    if guess !== nothing
        near, distance = refine_parameters(surface, p, guess)
        if distance <= 1e-6 * size_m
            return near
        end
    end
    # 표본 가운데 가까운 몇 개에서 다시 출발해 가장 좋은 것을 고른다.
    distances = [norm3(sub3(point, p)) for point in surface.sample_points]
    best = guess === nothing ? (0.0, 0.0) : guess
    best_distance = Inf
    for index in partialsortperm(vec(distances), 1:min(4, length(distances)))
        position = CartesianIndices(distances)[index]
        start = (surface.sample_u[position[1]], surface.sample_v[position[2]])
        candidate, distance = refine_parameters(surface, p, start)
        if distance < best_distance
            best = candidate
            best_distance = distance
        end
        if best_distance <= 1e-7 * size_m
            break
        end
    end
    return best
end

# Gauss–Newton으로 |S(u, v) − p|²를 줄인다. 닫히지 않은 방향은 정의역 안에 묶는다.
function refine_parameters(surface::StepSurface, p::Point3, start)
    u, v = start
    lo, hi, periods = parameter_limits(surface)
    point, slope_u, slope_v = surface_derivatives(surface, u, v)
    distance = norm3(sub3(p, point))
    for _ in 1:40
        residual = sub3(p, point)
        step_u, step_v = least_squares_step(slope_u, slope_v, residual)
        # 경계에서 밖으로 나가는 방향은 고정하고 남은 방향만 다시 푼다.
        blocked_u = periods[1] == 0 && ((u <= lo[1] && step_u < 0) || (u >= hi[1] && step_u > 0))
        blocked_v = periods[2] == 0 && ((v <= lo[2] && step_v < 0) || (v >= hi[2] && step_v > 0))
        if blocked_u
            step_u = 0.0
            step_v = blocked_v ? 0.0 : dot3(slope_v, residual) / max(dot3(slope_v, slope_v), floatmin(Float64))
        elseif blocked_v
            step_v = 0.0
            step_u = dot3(slope_u, residual) / max(dot3(slope_u, slope_u), floatmin(Float64))
        end
        # 거리가 줄 때까지 걸음을 반으로 줄인다.
        accepted = false
        factor = 1.0
        for _ in 1:12
            next_u = periods[1] > 0 ? u + factor * step_u : clamp(u + factor * step_u, lo[1], hi[1])
            next_v = periods[2] > 0 ? v + factor * step_v : clamp(v + factor * step_v, lo[2], hi[2])
            next_point, next_slope_u, next_slope_v = surface_derivatives(surface, next_u, next_v)
            next_distance = norm3(sub3(p, next_point))
            if next_distance < distance
                u = next_u
                v = next_v
                point = next_point
                slope_u = next_slope_u
                slope_v = next_slope_v
                accepted = distance - next_distance > 1e-15 * (distance + norm3(slope_u) + norm3(slope_v))
                distance = next_distance
                break
            end
            factor /= 2
        end
        if !accepted
            break
        end
    end
    return (u, v), distance
end

parameter_limits(surface::BSplineSurface) = (surface.first_parameters, surface.last_parameters, surface.periods)

# min |S_u a + S_v b − r|의 해. S_u와 S_v가 나란하면 (특이점 근처) 큰 쪽만 쓴다.
function least_squares_step(slope_u::Point3, slope_v::Point3, residual::Point3)
    uu = dot3(slope_u, slope_u)
    uv = dot3(slope_u, slope_v)
    vv = dot3(slope_v, slope_v)
    right_u = dot3(slope_u, residual)
    right_v = dot3(slope_v, residual)
    determinant = uu * vv - uv^2
    if determinant > 1e-14 * uu * vv
        return (vv * right_u - uv * right_v) / determinant, (uu * right_v - uv * right_u) / determinant
    elseif uu >= vv && uu > 0
        return right_u / uu, 0.0
    elseif vv > 0
        return 0.0, right_v / vv
    end
    return 0.0, 0.0
end

"""
    ExtrusionSurface(curve, direction)

곡선을 곧게 민 곡면 S(u, v) = C(u) + v d (d는 단위 벡터).
"""
struct ExtrusionSurface <: StepSurface
    curve::StepCurve
    direction::Point3
end

surface_periods(surface::ExtrusionSurface) = (curve_period(surface.curve), 0.0)
surface_point(surface::ExtrusionSurface, u::Float64, v::Float64) =
    add3(curve_point(surface.curve, u), scale3(surface.direction, v))

function surface_parameters(surface::ExtrusionSurface, p::Point3, guess)
    # 미는 방향에서 본 2차원 곡선 위의 가장 가까운 점을 찾는다.
    flat_offset(t) = begin
        offset = sub3(p, curve_point(surface.curve, t))
        sub3(offset, scale3(surface.direction, dot3(offset, surface.direction)))
    end
    u = closest_curve_parameter(surface.curve, t -> norm3(flat_offset(t)), p, guess === nothing ? nothing : guess[1])
    v = dot3(sub3(p, curve_point(surface.curve, u)), surface.direction)
    return (u, v)
end

"""
    RevolutionSurface(curve, frame)

곡선을 축 둘레로 돌린 곡면 S(u, v) = Rot(z, u) C(v). `frame.z`가 축, u가 회전각이다.
"""
struct RevolutionSurface <: StepSurface
    curve::StepCurve
    frame::AxisFrame
end

surface_periods(surface::RevolutionSurface) = (2 * pi, curve_period(surface.curve))

function surface_point(surface::RevolutionSurface, u::Float64, v::Float64)
    x, y, z = local_coordinates(surface.frame, curve_point(surface.curve, v))
    sine, cosine = sincos(u)
    return global_point(surface.frame, cosine * x - sine * y, sine * x + cosine * y, z)
end

function surface_parameters(surface::RevolutionSurface, p::Point3, guess)
    x, y, z = local_coordinates(surface.frame, p)
    radius = hypot(x, y)
    # 반지름–높이 평면에서 곡선 위의 가장 가까운 점을 찾는다.
    profile_distance(t) = begin
        curve_x, curve_y, curve_z = local_coordinates(surface.frame, curve_point(surface.curve, t))
        hypot(hypot(curve_x, curve_y) - radius, curve_z - z)
    end
    v = closest_curve_parameter(surface.curve, profile_distance, p, guess === nothing ? nothing : guess[2])
    curve_x, curve_y, _ = local_coordinates(surface.frame, curve_point(surface.curve, v))
    return (atan(y, x) - atan(curve_y, curve_x), v)
end

function surface_poles(surface::RevolutionSurface)
    poles = SurfacePole[]
    if surface.curve isa BSplineCurve && !surface.curve.closed
        for t in (surface.curve.first_parameter, surface.curve.last_parameter)
            point = curve_point(surface.curve, t)
            x, y, _ = local_coordinates(surface.frame, point)
            size_m = norm3(sub3(surface.curve.sample_points[end], surface.curve.sample_points[1]))
            if hypot(x, y) <= CLOSED_GEOMETRY_TOLERANCE * size_m
                push!(poles, SurfacePole(1, t, point))
            end
        end
    end
    return poles
end

curve_search_samples(curve::BSplineCurve, p::Point3) = curve.sample_parameters
curve_search_samples(::EllipseCurve, p::Point3) = [2 * pi * index / 32 for index in 0:32]
curve_search_samples(curve::PolylineCurve, p::Point3) = [Float64(index) for index in 0:(length(curve.points) - 1)]
curve_search_samples(curve::CompositeCurve, p::Point3) = [index / 16 for index in 0:(16 * length(curve.pieces))]
curve_search_samples(curve::OffsetCurve, p::Point3) = curve_search_samples(curve.base, p)
function curve_search_samples(curve::StepCurve, p::Point3)
    # 끝이 없는 곡선 (직선, 포물선, 쌍곡선)은 p의 투영 근처를 넓게 본다.
    center = curve_parameter(curve, p)
    width = 1.0 + abs(center)
    return [center + width * index / 32 for index in -64:64]
end

# distance(t)가 가장 작은 t: 표본에서 고른 구간을 황금 분할로 좁힌다. guess가 있으면 가까운 최솟값을 먼저 고른다.
function closest_curve_parameter(curve::StepCurve, distance, p::Point3, guess)
    samples = curve_search_samples(curve, p)
    values = [distance(t) for t in samples]
    period = curve_period(curve)
    candidates = Tuple{Float64, Float64}[]
    for index in eachindex(samples)
        left = values[max(index - 1, 1)]
        right = values[min(index + 1, length(values))]
        if values[index] <= left && values[index] <= right
            lo = samples[max(index - 1, 1)]
            hi = samples[min(index + 1, length(samples))]
            t = golden_section(distance, lo, hi)
            push!(candidates, (distance(t), t))
        end
    end
    best_distance = minimum(first, candidates)
    scale = maximum(values)
    good = [t for (value, t) in candidates if value <= best_distance + 1e-7 * scale]
    if guess === nothing
        return good[1]
    end
    separation(t) = period > 0 ? abs(rem(t - guess, period, RoundNearest)) : abs(t - guess)
    return good[argmin(separation.(good))]
end

function golden_section(distance, lo::Float64, hi::Float64)
    ratio = (sqrt(5.0) - 1) / 2
    a = lo
    b = hi
    c = b - ratio * (b - a)
    d = a + ratio * (b - a)
    value_c = distance(c)
    value_d = distance(d)
    for _ in 1:60
        if value_c < value_d
            b = d
            d = c
            value_d = value_c
            c = b - ratio * (b - a)
            value_c = distance(c)
        else
            a = c
            c = d
            value_c = value_d
            d = a + ratio * (b - a)
            value_d = distance(d)
        end
    end
    return (a + b) / 2
end

"""
    OffsetSurface(base, distance_m)

바탕 곡면을 법선 방향으로 띄운 곡면 S'(u, v) = S(u, v) + d n(u, v).
"""
struct OffsetSurface <: StepSurface
    base::StepSurface
    distance_m::Float64
end

surface_periods(surface::OffsetSurface) = surface_periods(surface.base)
surface_point(surface::OffsetSurface, u::Float64, v::Float64) =
    add3(surface_point(surface.base, u, v), scale3(surface_normal(surface.base, u, v), surface.distance_m))

function surface_parameters(surface::OffsetSurface, p::Point3, guess)
    # 띄운 점은 바탕 곡면의 같은 법선 위에 있으므로 바탕 곡면으로의 투영이 같은 (u, v)를 준다.
    u, v = surface_parameters(surface.base, p, guess)
    return refine_parameters(surface, p, (u, v))[1]
end

parameter_limits(surface::OffsetSurface) = parameter_limits(surface.base)
parameter_limits(surface::StepSurface) = ((-Inf, -Inf), (Inf, Inf), surface_periods(surface))

curve_limits(::StepCurve) = (-Inf, Inf)
curve_limits(curve::BSplineCurve) = (curve.first_parameter, curve.last_parameter)
curve_limits(curve::CompositeCurve) = (0.0, Float64(length(curve.pieces)))
curve_limits(curve::OffsetCurve) = curve_limits(curve.base)

function parameter_limits(surface::ExtrusionSurface)
    lo, hi = curve_limits(surface.curve)
    return (lo, -Inf), (hi, Inf), surface_periods(surface)
end

function parameter_limits(surface::RevolutionSurface)
    lo, hi = curve_limits(surface.curve)
    return (-Inf, lo), (Inf, hi), surface_periods(surface)
end

"""
    RotatedParameters(base)

같은 곡면을 (a, b) = (v, −u)로 다시 매개변수화한 것. 법선 방향은 그대로다.
v 방향으로 감긴 경계를 u 방향으로 감긴 경우와 같은 식으로 다루는 데 쓴다.
"""
struct RotatedParameters <: StepSurface
    base::StepSurface
end

surface_periods(surface::RotatedParameters) = reverse(surface_periods(surface.base))

function parameter_limits(surface::RotatedParameters)
    lo, hi, periods = parameter_limits(surface.base)
    return (lo[2], -hi[1]), (hi[2], -lo[1]), reverse(periods)
end

surface_point(surface::RotatedParameters, a::Float64, b::Float64) = surface_point(surface.base, -b, a)

function surface_parameters(surface::RotatedParameters, p::Point3, guess)
    base_guess = guess === nothing ? nothing : (-guess[2], guess[1])
    u, v = surface_parameters(surface.base, p, base_guess)
    return (v, -u)
end

function surface_poles(surface::RotatedParameters)
    # v = v*인 극은 a = v*, u = u*인 극은 b = −u*가 된다.
    return [pole.free_axis == 1 ? SurfacePole(2, pole.fixed_value, pole.point) : SurfacePole(1, -pole.fixed_value, pole.point)
            for pole in surface_poles(surface.base)]
end

surface_curvature(surface::RotatedParameters, a::Float64, b::Float64) = surface_curvature(surface.base, -b, a)

# 매개변수 방향의 차분 간격. 닫힌 범위가 있으면 범위의 1e-4, 없으면 곡면 크기를 모르므로 1e-6이다.
function difference_steps(surface::StepSurface)
    lo, hi, periods = parameter_limits(surface)
    return ntuple(2) do axis
        width = periods[axis] > 0 ? periods[axis] : hi[axis] - lo[axis]
        isfinite(width) ? 1e-4 * width : 1e-6
    end
end

# 해석식이 없는 곡면의 1계 미분: 중심 차분 (경계에서는 안쪽 차분)
function surface_derivatives(surface::StepSurface, u::Float64, v::Float64)
    step_u, step_v = difference_steps(surface)
    lo, hi, periods = parameter_limits(surface)
    u_low, u_high = difference_range(u, step_u, lo[1], hi[1], periods[1])
    v_low, v_high = difference_range(v, step_v, lo[2], hi[2], periods[2])
    slope_u = scale3(sub3(surface_point(surface, u_high, v), surface_point(surface, u_low, v)), 1 / (u_high - u_low))
    slope_v = scale3(sub3(surface_point(surface, u, v_high), surface_point(surface, u, v_low)), 1 / (v_high - v_low))
    return surface_point(surface, u, v), slope_u, slope_v
end

function difference_range(center, step, lo, hi, period)
    if period > 0
        return center - step, center + step
    end
    return max(center - step, lo), min(center + step, hi)
end

"""
    surface_normal(surface, u, v) -> Point3

자연 단위 법선 n = S_u × S_v / |S_u × S_v|. 특이점에서는 영벡터를 준다.
"""
function surface_normal(surface::StepSurface, u::Float64, v::Float64)
    _, slope_u, slope_v = surface_derivatives(surface, u, v)
    normal = cross3(slope_u, slope_v)
    size = norm3(normal)
    if size <= 1e-300
        return (0.0, 0.0, 0.0)
    end
    return scale3(normal, 1 / size)
end

"""
    surface_curvature(surface, u, v) -> Float64

일반 곡면의 |κ₁ + κ₂| = |(E N − 2 F M + G L) / (E G − F²)|. 2계 미분은 1계 미분의 차분으로 구한다.
"""
function surface_curvature(surface::StepSurface, u::Float64, v::Float64)
    step_u, step_v = difference_steps(surface)
    lo, hi, periods = parameter_limits(surface)
    u_low, u_high = difference_range(u, 10 * step_u, lo[1], hi[1], periods[1])
    v_low, v_high = difference_range(v, 10 * step_v, lo[2], hi[2], periods[2])
    _, slope_u, slope_v = surface_derivatives(surface, u, v)
    _, slope_u_low, slope_v_low = surface_derivatives(surface, u_low, v)
    _, slope_u_high, slope_v_high = surface_derivatives(surface, u_high, v)
    _, _, slope_v_bottom = surface_derivatives(surface, u, v_low)
    _, _, slope_v_top = surface_derivatives(surface, u, v_high)
    second_uu = scale3(sub3(slope_u_high, slope_u_low), 1 / (u_high - u_low))
    second_uv = scale3(sub3(slope_v_high, slope_v_low), 1 / (u_high - u_low))
    second_vv = scale3(sub3(slope_v_top, slope_v_bottom), 1 / (v_high - v_low))
    normal = surface_normal(surface, u, v)
    e = dot3(slope_u, slope_u)
    f = dot3(slope_u, slope_v)
    g = dot3(slope_v, slope_v)
    determinant = e * g - f^2
    if determinant <= 1e-14 * e * g
        return 0.0
    end
    numerator = e * dot3(second_vv, normal) - 2 * f * dot3(second_uv, normal) + g * dot3(second_uu, normal)
    return abs(numerator / determinant)
end
