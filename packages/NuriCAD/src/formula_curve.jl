# 식으로 정한 곡선: 변수 t의 식 두 개가 가로와 세로를 준다. 곡선 위의 점을 골라 매끈한 곡선 (SmoothCurve)으로 바꾼다.

const FORMULA_GAP_MM = 1e-3        # 앞 선의 끝과 곡선의 시작이 이만큼 어긋나도 이어진 것으로 본다 (손으로 적은 값의 반올림)
const FORMULA_TOLERANCE = 1e-5     # 매끈한 곡선이 식에서 벗어나도 되는 거리 (곡선의 크기에 대한 비)
const FIRST_FORMULA_PIECES = 16
const MOST_FORMULA_PIECES = 1024
# 곡선을 견주는 자리. 가운데가 아닌 곳을 봐야, 점 사이에서 똑같이 물결치는 곡선도 찾는다.
const FORMULA_CHECKS = (0.37, 0.71)

"""
    formula_edges(id, table, model, where) -> (start, edges)

`formula = [가로, 세로]`와 `range = [처음 t, 마지막 t]`로 정한 곡선의 시작점 (mm)과, 형상 엔진에 넘길 변의 목록.
`corners` (t의 목록이나 간격)가 있으면 거기서 나누고, 변의 이름은 `<id>1`, `<id>2`, ...다.
"""
function formula_edges(id, table, model::CadModel, where::AbstractString)
    check_keys(table, ("id", "formula", "range", "corners"), where)
    formula = required_entry(table, "formula", where)
    if !isa(formula, AbstractVector) || length(formula) != 2
        throw(ModelError("bad_value", "`formula` needs two expressions of t [across, up]"; where="$(where).formula"))
    end
    ends = required_entry(table, "range", where)
    if !isa(ends, AbstractVector) || length(ends) != 2
        throw(ModelError("bad_value", "`range` needs the first and the last t"; where="$(where).range"))
    end
    first_t, last_t = (plain_number(value, model, "$(where).range") for value in ends)
    if first_t == last_t
        throw(ModelError("bad_value", "the range of t has no length"; where="$(where).range"))
    end
    point_at(t) = Tuple(formula_length(value, t, model, "$(where).formula") for value in formula)
    stops = [first_t; formula_corners(get(table, "corners", Any[]), first_t, last_t, model, "$(where).corners"); last_t]
    edges = map(1:(length(stops) - 1)) do number
        points = formula_points(point_at, stops[number], stops[number + 1], "$(where).formula")
        name = length(stops) == 2 ? id : "$(id)$(number)"
        return Dict{String, Any}("id" => name, "to" => collect(points[end]), "spline_mm" => collect.(points[2:(end - 1)]),
                                "fit_mm" => FORMULA_TOLERANCE * extent(points))
    end
    return collect(point_at(first_t)), edges
end

# 식의 값 (mm). t는 단위가 없는 숫자이고, 이름이 같은 치수보다 먼저다.
function formula_length(value, t, model::CadModel, where::AbstractString)
    known = parameter_lookup(model, where)
    quantity = evaluate_expression(value, name -> name == "t" ? Quantity(t, 0) : known(name); where=where)
    if quantity.power != 1 && !(quantity.power == 0 && quantity.value == 0)
        throw(ModelError("missing_unit", "$(repr(value)) is not a length"; where=where, hint="Write for example \"5 mm * cos(t)\"."))
    end
    return quantity.value
end

# 처음과 마지막 사이에서 곡선이 꺾이는 t. 숫자 하나이면 그 간격마다 꺾인다.
function formula_corners(value, first_t, last_t, model::CadModel, where::AbstractString)
    way = sign(last_t - first_t)
    if !isa(value, AbstractVector)
        spacing = plain_number(value, model, where)
        if spacing <= 0
            throw(ModelError("bad_value", "the distance between corners must be larger than 0, got $(spacing)"; where=where))
        end
        # 마지막 조각이 반올림만큼만 남으면 만들지 않는다.
        count = ceil(Int, abs(last_t - first_t) / spacing - 1e-9)
        if count > MOST_FORMULA_PIECES
            throw(ModelError("bad_value", "the curve has too many corners ($(count))"; where=where))
        end
        return [first_t + way * spacing * number for number in 1:(count - 1)]
    end
    corners = [plain_number(entry, model, where) for entry in value]
    if any(<=(0), way .* diff([first_t; corners; last_t]))
        throw(ModelError("bad_value", "`corners` must go in order from $(first_t) to $(last_t)"; where=where))
    end
    return corners
end

# 식에 충분히 가까워질 때까지 점을 두 배로 늘린다.
function formula_points(point_at, first_t, last_t, where::AbstractString)
    pieces = FIRST_FORMULA_PIECES
    while true
        width = (last_t - first_t) / pieces
        points = [point_at(number == pieces ? last_t : first_t + number * width) for number in 0:pieces]
        if any(distance2(points[number], points[number + 1]) == 0 for number in 1:pieces)
            throw(ModelError("bad_curve", "the point does not move when t changes"; where=where))
        end
        curve = SmoothCurve(points)
        size_mm = extent(points)
        is_close = all(curve_gap(curve, number, point_at(first_t + (number - 1 + part) * width)) <= FORMULA_TOLERANCE * size_mm
                       for number in 1:pieces, part in FORMULA_CHECKS)
        if is_close
            return points
        elseif pieces >= MOST_FORMULA_PIECES
            throw(ModelError("bad_curve", "the curve is not smooth between t = $(first_t) and t = $(last_t)"; where=where,
                             hint="Write the values of t where the curve has a sharp corner in `corners`."))
        end
        pieces *= 2
    end
end

# 점을 모두 감싼 사각형의 대각선
extent(points) = hypot((maximum(point[axis] for point in points) - minimum(point[axis] for point in points) for axis in 1:2)...)

# 점에서 곡선의 number번째 조각까지의 거리. 조각은 짧으므로 가장 가까운 자리가 하나다 (황금 분할).
function curve_gap(curve::SmoothCurve, number::Integer, point)
    low, high = curve.places[number], curve.places[number + 1]
    gap(place) = distance2(curve_point(curve, place), point)
    ratio = (sqrt(5) - 1) / 2
    left, right = high - ratio * (high - low), low + ratio * (high - low)
    left_gap, right_gap = gap(left), gap(right)
    for _ in 1:40
        if left_gap < right_gap
            high, right, right_gap = right, left, left_gap
            left = high - ratio * (high - low)
            left_gap = gap(left)
        else
            low, left, left_gap = left, right, right_gap
            right = low + ratio * (high - low)
            right_gap = gap(right)
        end
    end
    return min(left_gap, right_gap)
end
