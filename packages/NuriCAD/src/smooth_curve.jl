# 점을 차례로 지나는 매끈한 곡선. 엔진 (OpenCASCADE의 GeomAPI_Interpolate)과 같은 곡선을 셈해서, 화면과 안팎 판정에 쓴다.

"""
    SmoothCurve(points)

`points`를 차례로 지나는 3차 스플라인 (이어진 자리에서 2차 미분까지 같다).

- 매개변수는 점 사이의 곧은 거리를 더한 것이다.
- 끝의 기울기는 끝의 점 넷 (모자라면 셋이나 둘)을 지나는 다항식의 기울기다.
"""
struct SmoothCurve
    places::Vector{Float64}
    points::Vector{NTuple{2, Float64}}
    slopes::Vector{NTuple{2, Float64}}
end

function SmoothCurve(points::AbstractVector)
    corners = [Float64.(Tuple(point)) for point in points]
    places = cumsum([0.0; [distance2(corners[index], corners[index + 1]) for index in 1:(length(corners) - 1)]])
    count = length(corners)
    used = min(4, count)
    first_slope = polynomial_slope(places[1:used], corners[1:used], places[1])
    last_slope = polynomial_slope(places[(end - used + 1):end], corners[(end - used + 1):end], places[end])
    # 가운데 점마다 2차 미분이 이어지는 조건: s₋/h₋ + 2 s (1/h₋ + 1/h₊) + s₊/h₊ = 3 (Δ₋/h₋² + Δ₊/h₊²)
    matrix = zeros(count, count)
    right = zeros(count, 2)
    matrix[1, 1] = 1
    matrix[count, count] = 1
    right[1, :] .= first_slope
    right[count, :] .= last_slope
    for index in 2:(count - 1)
        before = places[index] - places[index - 1]
        after = places[index + 1] - places[index]
        matrix[index, index - 1] = 1 / before
        matrix[index, index] = 2 * (1 / before + 1 / after)
        matrix[index, index + 1] = 1 / after
        right[index, :] .= 3 .* ((corners[index] .- corners[index - 1]) ./ before^2 .+ (corners[index + 1] .- corners[index]) ./ after^2)
    end
    slopes = matrix \ right
    return SmoothCurve(places, corners, [(slopes[index, 1], slopes[index, 2]) for index in 1:count])
end

# 점을 모두 지나는 다항식 (라그랑주)의 기울기
function polynomial_slope(places, points, at)
    slope = (0.0, 0.0)
    for index in eachindex(places)
        others = [place for place in places if place != places[index]]
        scale = prod(places[index] - other for other in others)
        change = sum(prod(at - other for other in others if other != skipped; init=1.0) for skipped in others)
        slope = slope .+ points[index] .* (change / scale)
    end
    return slope
end

"""
    curve_point(curve, place) -> NTuple{2, Float64}

매개변수가 `place`인 점. 두 점 사이에서는 양 끝의 자리와 기울기가 정하는 3차식 (에르미트)이다.
"""
function curve_point(curve::SmoothCurve, place::Real)
    index = clamp(searchsortedlast(curve.places, place), 1, length(curve.places) - 1)
    width = curve.places[index + 1] - curve.places[index]
    t = (place - curve.places[index]) / width
    return (1 + 2t) * (1 - t)^2 .* curve.points[index] .+ t * (1 - t)^2 * width .* curve.slopes[index] .+
           t^2 * (3 - 2t) .* curve.points[index + 1] .+ t^2 * (t - 1) * width .* curve.slopes[index + 1]
end

"""
    curve_points(curve, pieces) -> Vector{NTuple{2, Float64}}

이웃한 두 점 사이를 `pieces`개로 나눈 꺾은선.
"""
function curve_points(curve::SmoothCurve, pieces::Integer)
    places = [curve.places[1]]
    for index in 1:(length(curve.places) - 1)
        append!(places, range(curve.places[index], curve.places[index + 1]; length=pieces + 1)[2:end])
    end
    return [curve_point(curve, place) for place in places]
end
