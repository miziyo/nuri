# 밸브와 오리피스의 열림량에서 유동 면적을 구하는 기하 식과 표 보간을 정의한다.
# 열림량 h [m]는 조절 부재 위치에서 닫힘 위치를 뺀 값에 열림 방향 (+1 또는 −1)을 곱한 것이다.

"""
    valve_parameter(value, name)

실수 매개변수를 Float64로 바꾼다. 유한한 실수가 아니면 오류를 낸다.
"""
valve_parameter(value, name) = liquid_parameter(value, name)

"""
    positive_valve_parameter(value, name)

양수 매개변수를 검사해 Float64로 반환한다.
"""
positive_valve_parameter(value, name) = positive_liquid_parameter(value, name)

"""
    nonnegative_valve_parameter(value, name)

0 이상인 매개변수를 검사해 Float64로 반환한다.
"""
function nonnegative_valve_parameter(value, name)
    parameter = liquid_parameter(value, name)
    if parameter < 0
        throw(ArgumentError("$name must be nonnegative"))
    end
    return parameter
end

"""
    orientation_sign(value)

열림 방향을 검사한다. `:positive`는 +1, `:negative`는 −1을 반환한다.
"""
function orientation_sign(value)
    orientation = liquid_choice(value, :opening_orientation, (:positive, :negative))
    if orientation === :positive
        return 1.0
    end
    return -1.0
end

"""
    opening_kink_points(smoothing_factor)

`smoothed_opening_fraction`의 이음점 λ다. f = 0이면 (0, 1), f > 0이면 (0, w, 1 − w, 1)이고 w = f/2다.
이음점에서 λ_s의 2차 미분이 끊긴다. 밸브의 `locate_kinks`는 이 점에 감시 함수를 둔다.
"""
function opening_kink_points(smoothing_factor)
    if smoothing_factor == 0
        return (0.0, 1.0)
    end
    width = smoothing_factor / 2
    return (0.0, width, 1 - width, 1.0)
end

"""
    write_opening_kink_guards!(g, view, index, fraction, smoothing_factor)

감시 함수 g[view.guards[index + i]] = λ − λ_이음점,i를 쓰고 마지막으로 쓴 번호를 반환한다.
"""
function write_opening_kink_guards!(g, view, index, fraction, smoothing_factor)
    for kink in opening_kink_points(smoothing_factor)
        index += 1
        g[view.guards[index]] = fraction - kink
    end
    return index
end

"""
    smoothed_opening_fraction(fraction, smoothing_factor)

정규화 열림 λ를 [0, 1]로 자른다. 매끈하게 하는 계수 f > 0이면 양 끝을 2차 다항식으로 잇는다
(Simscape `smoothLimit`, PC Simscape 기록과 4.5e-13 안에서 일치). w = f/2일 때

    λ ≤ 0:           λ_s = 0
    0 < λ < w:       λ_s = λ²/(2w(1 − w))
    w ≤ λ ≤ 1 − w:   λ_s = (λ − w/2)/(1 − w)
    1 − w < λ < 1:   λ_s = 1 − (1 − λ)²/(2w(1 − w))
    λ ≥ 1:           λ_s = 1

f = 0이면 λ_s = min(max(λ, 0), 1)이다. 닫힌 쪽 (λ ≤ 0)에서는 정확히 0이다.
"""
function smoothed_opening_fraction(fraction, smoothing_factor)
    if smoothing_factor == 0
        return min(max(fraction, 0.0), 1.0)
    end
    width = smoothing_factor / 2
    # 두 끝 구간의 2차식 분모 2w(1 − w).
    denominator = 2 * width * (1 - width)
    if fraction <= 0
        return zero(fraction)
    elseif fraction < width
        return fraction^2 / denominator
    elseif fraction <= 1 - width
        return (fraction - width / 2) / (1 - width)
    elseif fraction < 1
        return 1 - (1 - fraction)^2 / denominator
    end
    return one(fraction)
end

"""
    linear_opening_area(opening_m, travel_m, maximum_area_m2, leakage_area_m2, smoothing_factor)

열림량 h [m]에 비례하는 면적 S [m²]를 반환한다.

    λ = h/Δh,  S = S_leak + λ_s (S_max − S_leak)

Δh [m]는 닫힘에서 완전 열림까지의 이동 거리, λ_s는 `smoothed_opening_fraction`이다.
"""
function linear_opening_area(opening_m, travel_m, maximum_area_m2, leakage_area_m2, smoothing_factor)
    fraction = opening_m / travel_m
    smoothed = smoothed_opening_fraction(fraction, smoothing_factor)
    return leakage_area_m2 + smoothed * (maximum_area_m2 - leakage_area_m2)
end

"""
    round_hole_area(diameter_m, opening_m)

지름 d [m]의 둥근 구멍이 h [m]만큼 열렸을 때의 활꼴 면적 [m²]이다.

    θ = 2 acos(1 − 2h/d),  S = d²/8 (θ − sin θ)

h ≤ 0이면 0, h ≥ d이면 π d²/4다.
"""
function round_hole_area(diameter_m, opening_m)
    if opening_m <= 0
        return 0.0
    end
    if opening_m >= diameter_m
        return π * diameter_m^2 / 4
    end
    # 가운데각 θ [rad]로 활꼴 면적을 쓴다.
    angle_rad = 2 * acos(1 - 2 * opening_m / diameter_m)
    return diameter_m^2 / 8 * (angle_rad - sin(angle_rad))
end

"""
    circle_overlap_area(radius_1_m, radius_2_m, distance_m)

반지름 r₁, r₂ [m]인 두 원의 중심 거리가 c [m]일 때 겹친 면적 [m²]이다.

    S = r₁² acos((c² + r₁² − r₂²)/(2 c r₁)) + r₂² acos((c² + r₂² − r₁²)/(2 c r₂))
        − 1/2 √((−c + r₁ + r₂)(c + r₁ − r₂)(c − r₁ + r₂)(c + r₁ + r₂))

c ≥ r₁ + r₂이면 0, c ≤ |r₁ − r₂|이면 작은 원의 면적이다.
"""
function circle_overlap_area(radius_1_m, radius_2_m, distance_m)
    if distance_m >= radius_1_m + radius_2_m
        return 0.0
    end
    if distance_m <= abs(radius_1_m - radius_2_m)
        smaller_m = min(radius_1_m, radius_2_m)
        return π * smaller_m^2
    end
    cosine_1 = (distance_m^2 + radius_1_m^2 - radius_2_m^2) / (2 * distance_m * radius_1_m)
    cosine_2 = (distance_m^2 + radius_2_m^2 - radius_1_m^2) / (2 * distance_m * radius_2_m)
    sector_1 = radius_1_m^2 * acos(cosine_1)
    sector_2 = radius_2_m^2 * acos(cosine_2)
    # 헤론 꼴의 곱은 두 중심과 교점이 이루는 사각형 넓이의 4배를 준다.
    product = (-distance_m + radius_1_m + radius_2_m) * (distance_m + radius_1_m - radius_2_m) *
        (distance_m - radius_1_m + radius_2_m) * (distance_m + radius_1_m + radius_2_m)
    return sector_1 + sector_2 - sqrt(max(product, 0.0)) / 2
end

"""
    valve_table(breakpoints, values, name)

1차원 표의 격자점과 값을 검사한다. 격자점은 2개 이상이고 엄격히 증가해야 한다.
"""
function valve_table(breakpoints, values, name)
    breakpoints = Float64[valve_parameter(value, name) for value in breakpoints]
    values = Float64[valve_parameter(value, name) for value in values]
    if length(breakpoints) < 2
        throw(ArgumentError("$name needs at least two breakpoints"))
    end
    if length(values) != length(breakpoints)
        throw(ArgumentError("$name values must match its breakpoints"))
    end
    for i in 2:length(breakpoints)
        if breakpoints[i] <= breakpoints[i - 1]
            throw(ArgumentError("$name breakpoints must be strictly increasing"))
        end
    end
    return breakpoints, values
end

"""
    table_segment(breakpoints, x)

x가 들어가는 구간 번호 i (격자점 xᵢ, xᵢ₊₁)를 반환한다. 범위 밖이면 끝 구간을 쓴다.
"""
function table_segment(breakpoints, x)
    count = length(breakpoints)
    i = searchsortedlast(breakpoints, x)
    return min(max(i, 1), count - 1)
end

"""
    table_value(breakpoints, values, x, extrapolation)

1차원 표의 선형 보간값과 기울기 (y, dy/dx)를 반환한다.
범위 밖은 `extrapolation`이 `:linear`이면 끝 구간 직선, `:nearest`이면 끝값 (기울기 0)이다.
"""
function table_value(breakpoints, values, x, extrapolation)
    if extrapolation === :nearest
        if x <= first(breakpoints)
            return first(values), 0.0
        end
        if x >= last(breakpoints)
            return last(values), 0.0
        end
    end
    i = table_segment(breakpoints, x)
    slope = (values[i + 1] - values[i]) / (breakpoints[i + 1] - breakpoints[i])
    return values[i] + slope * (x - breakpoints[i]), slope
end

"""
    table_value_2d(row_breakpoints, column_breakpoints, values, x, y, extrapolation)

2차원 표 z = T(x, y)의 쌍선형 보간값과 ∂z/∂y를 반환한다. 행렬 values의 행은 x, 열은 y다.
`:nearest`이면 범위 밖의 x, y를 끝 격자점으로 자르고, 잘린 방향의 기울기는 0이다.
"""
function table_value_2d(row_breakpoints, column_breakpoints, values, x, y, extrapolation)
    column_clipped = false
    if extrapolation === :nearest
        x = min(max(x, first(row_breakpoints)), last(row_breakpoints))
        if y < first(column_breakpoints) || y > last(column_breakpoints)
            column_clipped = true
        end
        y = min(max(y, first(column_breakpoints)), last(column_breakpoints))
    end
    i = table_segment(row_breakpoints, x)
    j = table_segment(column_breakpoints, y)
    row_weight = (x - row_breakpoints[i]) / (row_breakpoints[i + 1] - row_breakpoints[i])
    column_step = column_breakpoints[j + 1] - column_breakpoints[j]
    column_weight = (y - column_breakpoints[j]) / column_step
    # x 방향으로 먼저 보간한 두 값을 y 방향으로 잇는다.
    lower = values[i, j] + row_weight * (values[i + 1, j] - values[i, j])
    upper = values[i, j + 1] + row_weight * (values[i + 1, j + 1] - values[i, j + 1])
    value = lower + column_weight * (upper - lower)
    slope = column_clipped ? 0.0 : (upper - lower) / column_step
    return value, slope
end

"""
    table_extrapolation(value)

표 밖 처리 방법을 검사한다 (`:linear` 또는 `:nearest`).
"""
function table_extrapolation(value)
    return liquid_choice(value, :extrapolation, (:linear, :nearest))
end
