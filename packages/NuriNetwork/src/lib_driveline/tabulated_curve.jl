# Driveline 부품이 쓰는 1차원 표 함수 y = f(x)와 기울기 df/dx를 정의한다.

"""
    TabulatedCurve(breakpoints, values; extrapolation=:linear)

증가하는 중단점 x₁ < x₂ < … < xₙ (n ≥ 2)과 값 y₁ … yₙ로 구간 선형 함수 y = f(x)를 만든다.
구간 [xᵢ, xᵢ₊₁] 안에서 f(x) = yᵢ + sᵢ (x − xᵢ), 기울기 sᵢ = (yᵢ₊₁ − yᵢ) / (xᵢ₊₁ − xᵢ)이다.
표 밖은 `extrapolation`이 정한다.

- `:linear`: 끝 구간의 기울기로 늘인다. f(x) = y₁ + s₁ (x − x₁) (x < x₁).
- `:nearest`: 끝 값을 그대로 쓴다. f(x) = y₁ (x < x₁), 기울기 0.
"""
struct TabulatedCurve
    breakpoints::Vector{Float64}
    values::Vector{Float64}
    extrapolation::Symbol

    function TabulatedCurve(breakpoints, values; extrapolation=:linear)
        breakpoints = Float64.(collect(breakpoints))
        values = Float64.(collect(values))
        if length(breakpoints) < 2
            throw(ArgumentError("a tabulated curve needs at least two breakpoints"))
        end
        if length(values) != length(breakpoints)
            throw(ArgumentError("breakpoints and values must have the same length"))
        end
        if !all(isfinite, breakpoints) || !all(isfinite, values)
            throw(ArgumentError("breakpoints and values must be finite"))
        end
        for i in 1:(length(breakpoints) - 1)
            if breakpoints[i + 1] <= breakpoints[i]
                throw(ArgumentError("breakpoints must be strictly increasing"))
            end
        end
        if extrapolation != :linear && extrapolation != :nearest
            throw(ArgumentError("extrapolation must be :linear or :nearest"))
        end
        return new(breakpoints, values, extrapolation)
    end
end

# x가 속한 구간 번호 i (1 ≤ i ≤ n − 1)를 이분 탐색으로 찾는다. 표 밖은 끝 구간이다.
@inline function curve_segment(curve::TabulatedCurve, x)
    count = length(curve.breakpoints)
    upper = searchsortedlast(curve.breakpoints, x)
    if upper < 1
        return 1
    end
    if upper > count - 1
        return count - 1
    end
    return upper
end

"""
    curve_value_slope(curve, x)

표 함수의 값 f(x)와 기울기 df/dx를 함께 반환한다.
중단점 위에서는 오른쪽 구간의 기울기를 쓴다. `:nearest` 외삽 구간의 기울기는 0이다.
"""
@inline function curve_value_slope(curve::TabulatedCurve, x)
    breakpoints = curve.breakpoints
    values = curve.values
    first_x = breakpoints[1]
    last_x = breakpoints[end]
    if curve.extrapolation == :nearest
        if x < first_x
            return values[1], 0.0
        end
        if x > last_x
            return values[end], 0.0
        end
    end
    i = curve_segment(curve, x)
    # 구간의 기울기 sᵢ = Δy / Δx.
    slope = (values[i + 1] - values[i]) / (breakpoints[i + 1] - breakpoints[i])
    value = values[i] + slope * (x - breakpoints[i])
    return value, slope
end

"""
    curve_value(curve, x)

표 함수의 값 f(x)를 반환한다.
"""
@inline curve_value(curve::TabulatedCurve, x) = curve_value_slope(curve, x)[1]
