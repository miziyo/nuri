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

"""
    SmoothCurve(breakpoints, values; extrapolation=:linear)

MATLAB `makima` (Simscape의 smooth 보간)으로 잇는 3차 에르미트 표 함수다. 중단점 x₁ < … < xₙ (n ≥ 3)의
기울기 dᵢ는 `makima_slopes`가 정한다. 구간 [xᵢ, xᵢ₊₁]에서 h = xᵢ₊₁ − xᵢ, t = (x − xᵢ) / h로

    f = (2t³ − 3t² + 1) yᵢ + (t³ − 2t² + t) h dᵢ + (−2t³ + 3t²) yᵢ₊₁ + (t³ − t²) h dᵢ₊₁

이다. 표 밖은 `:linear`면 끝점의 기울기 d₁, dₙ으로 늘이고, `:nearest`면 끝 값을 쓴다.
"""
struct SmoothCurve
    breakpoints::Vector{Float64}
    values::Vector{Float64}
    slopes::Vector{Float64}
    extrapolation::Symbol

    function SmoothCurve(breakpoints, values; extrapolation=:linear)
        table = TabulatedCurve(breakpoints, values; extrapolation)
        if length(table.breakpoints) < 3
            throw(ArgumentError("a smooth curve needs at least three breakpoints"))
        end
        slopes = makima_slopes(table.breakpoints, table.values)
        return new(table.breakpoints, table.values, slopes, extrapolation)
    end
end

@inline function curve_value_slope(curve::SmoothCurve, x)
    breakpoints = curve.breakpoints
    values = curve.values
    slopes = curve.slopes
    if x < breakpoints[1]
        if curve.extrapolation == :nearest
            return values[1], 0.0
        end
        return values[1] + slopes[1] * (x - breakpoints[1]), slopes[1]
    end
    if x > breakpoints[end]
        if curve.extrapolation == :nearest
            return values[end], 0.0
        end
        return values[end] + slopes[end] * (x - breakpoints[end]), slopes[end]
    end
    i = clamp(searchsortedlast(breakpoints, x), 1, length(breakpoints) - 1)
    width = breakpoints[i + 1] - breakpoints[i]
    t = (x - breakpoints[i]) / width
    value = (2t^3 - 3t^2 + 1) * values[i] + (t^3 - 2t^2 + t) * width * slopes[i] +
        (-2t^3 + 3t^2) * values[i + 1] + (t^3 - t^2) * width * slopes[i + 1]
    # df/dx = (df/dt) / h.
    rate = (6t^2 - 6t) * values[i] + (3t^2 - 4t + 1) * width * slopes[i] +
        (-6t^2 + 6t) * values[i + 1] + (3t^2 - 2t) * width * slopes[i + 1]
    return value, rate / width
end

@inline curve_value(curve::SmoothCurve, x) = curve_value_slope(curve, x)[1]

"""
    PolynomialCurve(positive_coefficients, negative_coefficients)

상수항 없는 5차 이하 다항식 특성이다 (`.ssc` 비선형 스프링·감쇠기의 polynomial 매개변수화).
계수 cᵢ는 xⁱ에 곱한다 (i = 1, 2, …).

    x ≥ 0:  f(x) = Σ pᵢ xⁱ
    x < 0:  f(x) = −Σ nᵢ |x|ⁱ

대칭 (symmetric)이면 n = p라서 f는 홀함수 f(x) = sign(x) Σ cᵢ |x|ⁱ다.
"""
struct PolynomialCurve
    positive_coefficients::Vector{Float64}
    negative_coefficients::Vector{Float64}

    function PolynomialCurve(positive_coefficients, negative_coefficients)
        positive = checked_polynomial_coefficients(positive_coefficients)
        negative = checked_polynomial_coefficients(negative_coefficients)
        return new(positive, negative)
    end
end

function checked_polynomial_coefficients(coefficients)
    values = Float64.(collect(coefficients))
    if isempty(values)
        throw(ArgumentError("polynomial coefficients must not be empty"))
    end
    for value in values
        if !isfinite(value)
            throw(ArgumentError("polynomial coefficients must be finite"))
        end
    end
    return values
end

# Σ cᵢ yⁱ과 기울기 Σ i cᵢ yⁱ⁻¹ (y ≥ 0).
@inline function polynomial_value_slope(coefficients, y)
    value = 0.0
    slope = 0.0
    power = 1.0
    for (i, coefficient) in enumerate(coefficients)
        # 이때 power = yⁱ⁻¹이다.
        slope += i * coefficient * power
        power *= y
        value += coefficient * power
    end
    return value, slope
end

@inline function curve_value_slope(curve::PolynomialCurve, x)
    if x >= 0
        return polynomial_value_slope(curve.positive_coefficients, x)
    end
    # f(x) = −g(−x)이면 f′(x) = g′(−x)다.
    value, slope = polynomial_value_slope(curve.negative_coefficients, -x)
    return -value, slope
end

@inline curve_value(curve::PolynomialCurve, x) = curve_value_slope(curve, x)[1]

"""
    nonlinear_characteristic(parameterization, coefficients, negative_coefficients, breakpoints, values,
                             extrapolation)

`:polynomial`이면 `PolynomialCurve` (negative_coefficients가 `nothing`이면 대칭), `:table`이면
`TabulatedCurve`를 만든다. 표에 원점이 없으면 (0, 0)을 넣는다 (`.ssc`와 같다).
"""
function nonlinear_characteristic(parameterization, coefficients, negative_coefficients, breakpoints, values,
                                  extrapolation)
    if parameterization === :polynomial
        if negative_coefficients === nothing
            return PolynomialCurve(coefficients, coefficients)
        end
        return PolynomialCurve(coefficients, negative_coefficients)
    elseif parameterization === :table
        x = Float64.(collect(breakpoints))
        y = Float64.(collect(values))
        if length(x) == length(y)
            has_origin = 0.0 in x
            if !has_origin
                position = searchsortedfirst(x, 0.0)
                insert!(x, position, 0.0)
                insert!(y, position, 0.0)
            end
        end
        return TabulatedCurve(x, y; extrapolation=extrapolation)
    end
    throw(ArgumentError("parameterization must be :polynomial or :table"))
end
