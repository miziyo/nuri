# STEP 모서리의 3차원 곡선이다. 곡선마다 점, 매개변수 역계산, 주기를 정의한다.
# 좌표는 이미 m로 바뀐 값이다.

"""
    StepCurve

STEP 곡선 C(t)의 상위 타입. 하위 타입은 `curve_point(curve, t)`와 `curve_parameter(curve, p)`를 정의한다.
닫힌 곡선은 `curve_period`가 0보다 크다.
"""
abstract type StepCurve end

curve_period(::StepCurve) = 0.0

# 곡선을 나누기 시작할 때 꼭 넣는 매개변수 (매듭 등). t0 < t1이다.
initial_breaks(::StepCurve, t0::Float64, t1::Float64) = [t0, t1]

"""
    LineCurve(origin, direction)

직선 C(t) = o + t d (d는 단위 벡터, t는 m).
"""
struct LineCurve <: StepCurve
    origin::Point3
    direction::Point3
end

curve_point(curve::LineCurve, t::Float64) = add3(curve.origin, scale3(curve.direction, t))
curve_parameter(curve::LineCurve, p::Point3) = dot3(sub3(p, curve.origin), curve.direction)

"""
    EllipseCurve(center, major, minor)

타원 (원 포함) C(t) = c + cos t a + sin t b. a, b는 서로 수직인 반축 벡터 (m), 주기 2π.
"""
struct EllipseCurve <: StepCurve
    center::Point3
    major::Point3
    minor::Point3
end

curve_period(::EllipseCurve) = 2 * pi

function curve_point(curve::EllipseCurve, t::Float64)
    sine, cosine = sincos(t)
    return add3(curve.center, add3(scale3(curve.major, cosine), scale3(curve.minor, sine)))
end

function curve_parameter(curve::EllipseCurve, p::Point3)
    offset = sub3(p, curve.center)
    cosine = dot3(offset, curve.major) / dot3(curve.major, curve.major)
    sine = dot3(offset, curve.minor) / dot3(curve.minor, curve.minor)
    return atan(sine, cosine)
end

function initial_breaks(::EllipseCurve, t0::Float64, t1::Float64)
    pieces = max(1, ceil(Int, (t1 - t0) / (pi / 4) - 1e-9))
    return [t0 + (t1 - t0) * index / pieces for index in 0:pieces]
end

"""
    HyperbolaCurve(center, major, minor)

쌍곡선 가지 C(t) = c + cosh t a + sinh t b.
"""
struct HyperbolaCurve <: StepCurve
    center::Point3
    major::Point3
    minor::Point3
end

curve_point(curve::HyperbolaCurve, t::Float64) =
    add3(curve.center, add3(scale3(curve.major, cosh(t)), scale3(curve.minor, sinh(t))))
curve_parameter(curve::HyperbolaCurve, p::Point3) =
    asinh(dot3(sub3(p, curve.center), curve.minor) / dot3(curve.minor, curve.minor))
initial_breaks(::HyperbolaCurve, t0::Float64, t1::Float64) = collect(range(t0, t1; length=5))

"""
    ParabolaCurve(vertex, axis, tangent, focal_m)

포물선 C(t) = v + f t² x + 2 f t y.
"""
struct ParabolaCurve <: StepCurve
    vertex::Point3
    axis::Point3
    tangent::Point3
    focal_m::Float64
end

curve_point(curve::ParabolaCurve, t::Float64) =
    add3(curve.vertex, add3(scale3(curve.axis, curve.focal_m * t^2), scale3(curve.tangent, 2 * curve.focal_m * t)))
curve_parameter(curve::ParabolaCurve, p::Point3) =
    dot3(sub3(p, curve.vertex), curve.tangent) / (2 * curve.focal_m)
initial_breaks(::ParabolaCurve, t0::Float64, t1::Float64) = collect(range(t0, t1; length=5))

"""
    BSplineCurve(degree, knots, poles, weights)

B-스플라인 곡선 C(t) = Σ N_i(t) w_i P_i / Σ N_i(t) w_i. 유리 곡선이 아니면 w_i = 1이다.
처음과 끝이 같은 점이면 닫힌 곡선으로 보고 주기를 정의역 길이로 둔다.
"""
struct BSplineCurve <: StepCurve
    degree::Int
    knots::Vector{Float64}
    poles::Vector{Point3}
    weights::Vector{Float64}
    first_parameter::Float64
    last_parameter::Float64
    closed::Bool
    sample_parameters::Vector{Float64}
    sample_points::Vector{Point3}
end

const CLOSED_GEOMETRY_TOLERANCE = 1e-7

function BSplineCurve(degree::Int, knots::Vector{Float64}, poles::Vector{Point3}, weights::Vector{Float64})
    check_knots(knots, degree, length(poles))
    if length(weights) != length(poles) || !all(weights .> 0)
        throw(ArgumentError("B-spline curve weights must be positive, one per control point"))
    end
    first_parameter = knots[degree + 1]
    last_parameter = knots[length(poles) + 1]
    open_curve = BSplineCurve(degree, knots, poles, weights, first_parameter, last_parameter, false, Float64[], Point3[])
    # 역계산의 출발점으로 쓸 표본: 매듭 구간마다 2(p + 1)개
    parameters = Float64[]
    breaks = distinct_domain_knots(knots, degree, length(poles))
    pieces = 2 * (degree + 1)
    for index in 1:(length(breaks) - 1)
        for piece in 0:(pieces - 1)
            push!(parameters, breaks[index] + (breaks[index + 1] - breaks[index]) * piece / pieces)
        end
    end
    push!(parameters, last_parameter)
    points = [curve_point(open_curve, t) for t in parameters]
    size_m = maximum(norm3(sub3(point, points[1])) for point in points)
    closed = norm3(sub3(points[end], points[1])) <= CLOSED_GEOMETRY_TOLERANCE * size_m
    return BSplineCurve(degree, knots, poles, weights, first_parameter, last_parameter, closed, parameters, points)
end

curve_period(curve::BSplineCurve) = curve.closed ? curve.last_parameter - curve.first_parameter : 0.0

function curve_derivatives(curve::BSplineCurve, t::Float64)
    parameter = clamp(wrap_parameter(t, curve.first_parameter, curve_period(curve)), curve.first_parameter, curve.last_parameter)
    span = knot_span(curve.knots, curve.degree, length(curve.poles), parameter)
    values, slopes = basis_functions(curve.knots, curve.degree, span, parameter)
    weighted = (0.0, 0.0, 0.0)
    weighted_slope = (0.0, 0.0, 0.0)
    weight = 0.0
    weight_slope = 0.0
    for index in 1:(curve.degree + 1)
        pole_index = span - curve.degree - 1 + index
        pole_weight = curve.weights[pole_index]
        pole = curve.poles[pole_index]
        weighted = add3(weighted, scale3(pole, values[index] * pole_weight))
        weighted_slope = add3(weighted_slope, scale3(pole, slopes[index] * pole_weight))
        weight += values[index] * pole_weight
        weight_slope += slopes[index] * pole_weight
    end
    point = scale3(weighted, 1 / weight)
    # 몫의 미분: C' = (A' − w' C) / w
    slope = scale3(sub3(weighted_slope, scale3(point, weight_slope)), 1 / weight)
    return point, slope
end

curve_point(curve::BSplineCurve, t::Float64) = curve_derivatives(curve, t)[1]

# 닫힌 정의역에서 t를 [first, first + period]로 옮긴다. 주기가 0이면 그대로 둔다.
function wrap_parameter(t::Float64, first_parameter::Float64, period::Float64)
    if period <= 0 || first_parameter <= t <= first_parameter + period
        return t
    end
    return first_parameter + mod(t - first_parameter, period)
end

function curve_parameter(curve::BSplineCurve, p::Point3)
    best = argmin([norm3(sub3(point, p)) for point in curve.sample_points])
    t = curve.sample_parameters[best]
    # Gauss–Newton: |C(t) − p|²의 정류점 (C − p)·C' = 0
    for _ in 1:30
        point, slope = curve_derivatives(curve, t)
        slope_squared = dot3(slope, slope)
        if slope_squared <= 0
            break
        end
        step = dot3(sub3(p, point), slope) / slope_squared
        next = clamp(t + step, curve.first_parameter, curve.last_parameter)
        moved = abs(next - t)
        t = next
        if moved <= 1e-14 * (curve.last_parameter - curve.first_parameter)
            break
        end
    end
    return t
end

function initial_breaks(curve::BSplineCurve, t0::Float64, t1::Float64)
    breaks = Float64[t0]
    period = curve_period(curve)
    for shift in (0.0, period)
        for knot in distinct_domain_knots(curve.knots, curve.degree, length(curve.poles))
            # 다음 주기의 첫 매듭과 이번 주기의 끝 매듭은 같은 자리다. 더할 때의 반올림 차이로 변을 만들지 않는다.
            if shift > 0 && knot == curve.first_parameter
                continue
            end
            if t0 < knot + shift < t1
                push!(breaks, knot + shift)
            end
        end
    end
    push!(breaks, t1)
    breaks = sort!(unique(breaks))
    if curve.degree == 1
        return breaks
    end
    # 구간마다 반으로 나눠 대칭인 S자 구간을 놓치지 않는다.
    middles = [(breaks[index] + breaks[index + 1]) / 2 for index in 1:(length(breaks) - 1)]
    return sort!(vcat(breaks, middles))
end

"""
    PolylineCurve(points)

꺾은선. t는 꼭짓점 번호 − 1에서 직선 보간한다.
"""
struct PolylineCurve <: StepCurve
    points::Vector{Point3}
end

function curve_point(curve::PolylineCurve, t::Float64)
    segment = clamp(floor(Int, t) + 1, 1, length(curve.points) - 1)
    fraction = t - (segment - 1)
    a = curve.points[segment]
    b = curve.points[segment + 1]
    return add3(a, scale3(sub3(b, a), fraction))
end

function curve_parameter(curve::PolylineCurve, p::Point3)
    best_parameter = 0.0
    best_distance = Inf
    for segment in 1:(length(curve.points) - 1)
        a = curve.points[segment]
        direction = sub3(curve.points[segment + 1], a)
        length_squared = dot3(direction, direction)
        fraction = length_squared > 0 ? clamp(dot3(sub3(p, a), direction) / length_squared, 0.0, 1.0) : 0.0
        distance = norm3(sub3(p, add3(a, scale3(direction, fraction))))
        if distance < best_distance
            best_distance = distance
            best_parameter = segment - 1 + fraction
        end
    end
    return best_parameter
end

function initial_breaks(curve::PolylineCurve, t0::Float64, t1::Float64)
    inner = [Float64(knot) for knot in 0:(length(curve.points) - 1) if t0 < knot < t1]
    return vcat(t0, inner, t1)
end

"""
    CurvePiece(curve, first_parameter, last_parameter)

곡선의 한 부분. 끝 값이 시작 값보다 작으면 거꾸로 간다.
"""
struct CurvePiece
    curve::StepCurve
    first_parameter::Float64
    last_parameter::Float64
end

piece_parameter(piece::CurvePiece, fraction::Float64) =
    piece.first_parameter + (piece.last_parameter - piece.first_parameter) * fraction
piece_point(piece::CurvePiece, fraction::Float64) = curve_point(piece.curve, piece_parameter(piece, fraction))
reverse_piece(piece::CurvePiece) = CurvePiece(piece.curve, piece.last_parameter, piece.first_parameter)

"""
    CompositeCurve(pieces)

차례로 이어 붙인 곡선 (COMPOSITE_CURVE). t의 정수 부분은 조각 번호 − 1, 나머지는 조각 안의 비율이다.
끝이 시작점과 같으면 닫힌 곡선이고 주기는 조각 수다.
"""
struct CompositeCurve <: StepCurve
    pieces::Vector{CurvePiece}
    closed::Bool
end

function CompositeCurve(pieces::Vector{CurvePiece})
    first_point = piece_point(pieces[1], 0.0)
    last_point = piece_point(pieces[end], 1.0)
    size_m = maximum(norm3(sub3(piece_point(piece, fraction), first_point)) for piece in pieces for fraction in (0.25, 0.5, 1.0))
    return CompositeCurve(pieces, norm3(sub3(last_point, first_point)) <= COMPOSITE_CLOSING_RATIO * size_m)
end

# 조각의 끝점은 CAD의 모델 허용 오차만큼 어긋날 수 있다.
const COMPOSITE_CLOSING_RATIO = 1e-5

curve_period(curve::CompositeCurve) = curve.closed ? Float64(length(curve.pieces)) : 0.0

# 조각과 그 안의 비율
function locate_piece(curve::CompositeCurve, t::Float64)
    place = wrap_parameter(t, 0.0, curve_period(curve))
    number = clamp(floor(Int, place) + 1, 1, length(curve.pieces))
    return curve.pieces[number], place - (number - 1)
end

function curve_point(curve::CompositeCurve, t::Float64)
    piece, fraction = locate_piece(curve, t)
    return piece_point(piece, clamp(fraction, 0.0, 1.0))
end

function curve_parameter(curve::CompositeCurve, p::Point3)
    best_parameter = 0.0
    best_distance = Inf
    for (number, piece) in enumerate(curve.pieces)
        width = piece.last_parameter - piece.first_parameter
        offset = curve_parameter(piece.curve, p) - piece.first_parameter
        period = curve_period(piece.curve)
        if period > 0
            offset = width > 0 ? mod(offset, period) : -mod(-offset, period)
        end
        for fraction in (clamp(offset / width, 0.0, 1.0), 0.0, 1.0)
            distance = norm3(sub3(piece_point(piece, fraction), p))
            if distance < best_distance
                best_distance = distance
                best_parameter = number - 1 + fraction
            end
        end
    end
    return best_parameter
end

function initial_breaks(curve::CompositeCurve, t0::Float64, t1::Float64)
    breaks = [t0, t1]
    for shift in (0.0, curve_period(curve)), (number, piece) in enumerate(curve.pieces)
        lo, hi = minmax(piece.first_parameter, piece.last_parameter)
        for inner in initial_breaks(piece.curve, lo, hi)
            t = number - 1 + (inner - piece.first_parameter) / (piece.last_parameter - piece.first_parameter) + shift
            if t0 < t < t1
                push!(breaks, t)
            end
        end
    end
    return sort!(unique(breaks))
end

"""
    OffsetCurve(base, distance_m, reference_direction)

간격 띄운 곡선 (OFFSET_CURVE_3D) C(t) = B(t) + d (V × T)/|V × T|. V는 기준 방향, T는 바탕 곡선의 접선이다.
"""
struct OffsetCurve <: StepCurve
    base::StepCurve
    distance_m::Float64
    reference_direction::Point3
end

curve_period(curve::OffsetCurve) = curve_period(curve.base)
initial_breaks(curve::OffsetCurve, t0::Float64, t1::Float64) = initial_breaks(curve.base, t0, t1)

function curve_point(curve::OffsetCurve, t::Float64)
    side = cross3(curve.reference_direction, curve_tangent(curve.base, t))
    return add3(curve_point(curve.base, t), scale3(side, curve.distance_m / norm3(side)))
end

curve_parameter(curve::OffsetCurve, p::Point3) = closest_curve_parameter(curve, t -> norm3(sub3(curve_point(curve, t), p)), p, nothing)

# 접선 벡터 (크기는 상관없다). 해석식이 없는 곡선은 중심 차분으로 구한다.
curve_tangent(curve::LineCurve, t::Float64) = curve.direction
curve_tangent(curve::BSplineCurve, t::Float64) = curve_derivatives(curve, t)[2]
curve_tangent(curve::StepCurve, t::Float64) = sub3(curve_point(curve, t + 1e-5), curve_point(curve, t - 1e-5))
function curve_tangent(curve::CompositeCurve, t::Float64)
    piece, fraction = locate_piece(curve, t)
    tangent = curve_tangent(piece.curve, piece_parameter(piece, fraction))
    return piece.last_parameter > piece.first_parameter ? tangent : scale3(tangent, -1.0)
end

# 현의 처짐이 현 길이의 이 비율보다 크면 나눈다. 원호에서 처짐/현 = tan(φ/4)/2이므로 φ ≈ 16°에 해당한다.
# 허용 오차보다 작은 필렛과 구멍도 모양을 유지하게 하는 기준이다.
const MAX_SAG_RATIO = 0.035

"""
    needs_split(sag_m, chord_m, tolerance_m) -> Bool

현의 처짐이 허용 오차보다 크거나 현 길이에 비해 크면 참이다. 아주 짧은 현은 더 나누지 않는다.
"""
function needs_split(sag_m::Float64, chord_m::Float64, tolerance_m::Float64)
    if sag_m > tolerance_m
        return true
    end
    return sag_m > MAX_SAG_RATIO * chord_m && sag_m > 1e-3 * tolerance_m
end

"""
    curve_polyline(curve, start_point, end_point, closed_edge, tolerance_m) -> Vector{Point3}

모서리 곡선을 `start_point`에서 `end_point`까지 꺾은선으로 바꾼다.
닫힌 곡선은 매개변수가 커지는 방향으로 간다. 현과 곡선의 거리가 `tolerance_m`보다 작을 때까지 반으로 나눈다. 두 끝은 주어진 점을 그대로 쓴다.
"""
function curve_polyline(curve::StepCurve, start_point::Point3, end_point::Point3, closed_edge::Bool, tolerance_m::Float64)
    period = curve_period(curve)
    t0 = curve_parameter(curve, start_point)
    t1 = curve_parameter(curve, end_point)
    # 처음 매듭이 p+1번인 곡선은 첫 제어점을 정확히 지난다. 그 점에서 한 바퀴 돌 때는
    # 역계산한 값에 주기를 더하지 않고 두 끝 매듭을 그대로 써서 길이가 0인 변을 막는다.
    if closed_edge && curve isa BSplineCurve && starts_at_first_knot(curve, start_point, t0)
        t0 = curve.first_parameter
        t1 = curve.last_parameter
    elseif period > 0
        if closed_edge
            t1 = t0 + period
        else
            # 끝이 시작보다 앞이면 한 바퀴 뒤의 값이다.
            t1 = t0 + mod(t1 - t0, period)
            if t1 - t0 <= 1e-12 * period
                t1 = t0 + period
            end
        end
    elseif closed_edge && curve isa PolylineCurve
        t0 = 0.0
        t1 = Float64(length(curve.points) - 1)
    elseif closed_edge && curve isa BSplineCurve
        t0 = curve.first_parameter
        t1 = curve.last_parameter
    end
    if t1 == t0
        return closed_edge ? [start_point] : [start_point, end_point]
    end
    # 열린 곡선은 방향 표시가 틀린 파일이 있어도 두 끝점 사이를 그대로 따라간다.
    breaks = t0 < t1 ? initial_breaks(curve, t0, t1) : reverse(initial_breaks(curve, t1, t0))
    points = Point3[start_point]
    for index in 1:(length(breaks) - 1)
        a = index == 1 ? start_point : curve_point(curve, breaks[index])
        b = index == length(breaks) - 1 ? end_point : curve_point(curve, breaks[index + 1])
        append_curve_segment!(points, curve, breaks[index], a, breaks[index + 1], b, tolerance_m, 0)
    end
    return points
end

# 제어점과 곡선에서 계산한 점이 반올림 때문에 다를 수 있어, 정확히 같은 두 경우를 각각 본다.
function starts_at_first_knot(curve::BSplineCurve, point::Point3, t::Float64)
    if t == curve.first_parameter
        return true
    end
    return first(curve.knots) == curve.first_parameter && point == first(curve.poles)
end

const MAX_CURVE_DEPTH = 16

function append_curve_segment!(points, curve::StepCurve, ta::Float64, a::Point3, tb::Float64, b::Point3, tolerance_m, depth)
    middle_t = (ta + tb) / 2
    middle = curve_point(curve, middle_t)
    sag = distance_to_segment(middle, a, b)
    if depth < MAX_CURVE_DEPTH && needs_split(sag, norm3(sub3(b, a)), tolerance_m)
        append_curve_segment!(points, curve, ta, a, middle_t, middle, tolerance_m, depth + 1)
        append_curve_segment!(points, curve, middle_t, middle, tb, b, tolerance_m, depth + 1)
    else
        push!(points, b)
    end
    return nothing
end

function distance_to_segment(p::Point3, a::Point3, b::Point3)
    direction = sub3(b, a)
    length_squared = dot3(direction, direction)
    fraction = length_squared > 0 ? clamp(dot3(sub3(p, a), direction) / length_squared, 0.0, 1.0) : 0.0
    return norm3(sub3(p, add3(a, scale3(direction, fraction))))
end
