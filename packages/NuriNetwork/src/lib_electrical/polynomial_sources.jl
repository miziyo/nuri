# SPICE 다항식 제어 원천 (PVCVS, PVCCS, PCCVS, PCCCS와 제어 둘인 판)을 조립한다.

"""
    spice_polynomial_exponents(control_count, term_count)

SPICE POLY 항의 지수 목록을 돌려준다. 항은 전체 차수 순서이고 같은 차수 안에서는 x₁의 지수가 큰 것부터다.
제어 둘이면 1, x₁, x₂, x₁², x₁x₂, x₂², x₁³, … 순서다. 각 원소는 (x₁의 지수, x₂의 지수)다.
"""
function spice_polynomial_exponents(control_count, term_count)
    exponents = Tuple{Int, Int}[]
    degree = 0
    while length(exponents) < term_count
        if control_count == 1
            push!(exponents, (degree, 0))
        else
            for second in 0:degree
                push!(exponents, (degree - second, second))
            end
        end
        degree += 1
    end
    return exponents[1:term_count]
end

"""
    PolynomialControlledSource(; control=:voltage, output=:voltage, control_count=1, coefficients=[0, 1])

SPICE 다항식 제어 원천이다. 포트 순서는 (in1+, in1−, [in2+, in2−,] out+, out−)다.
제어값 xₖ는 `control = :voltage`이면 단자쌍 전압 [V], `:current`이면 inₖ+로 들어가는 단락 전류 [A]다
(전류 제어 단자쌍의 전압은 0이다). 출력 y = Σⱼ pⱼ x₁^aⱼ x₂^bⱼ이고 항 순서는 `spice_polynomial_exponents`다.
`output = :voltage`이면 v_out = y [V], `:current`이면 out−에서 들어가 out+로 나가는 전류 i_out = y [A]다.
"""
struct PolynomialControlledSource <: Component
    control::Symbol
    output::Symbol
    control_count::Int
    coefficients::Vector{Float64}
    exponents::Vector{Tuple{Int, Int}}

    function PolynomialControlledSource(; control=:voltage, output=:voltage, control_count=1, coefficients=[0, 1])
        if control !== :voltage && control !== :current
            throw(ArgumentError("control must be :voltage or :current"))
        end
        if output !== :voltage && output !== :current
            throw(ArgumentError("output must be :voltage or :current"))
        end
        if control_count != 1 && control_count != 2
            throw(ArgumentError("control_count must be 1 or 2"))
        end
        values = Float64.(collect(coefficients))
        if isempty(values) || !all(isfinite, values)
            throw(ArgumentError("coefficients must be finite and nonempty"))
        end
        exponents = spice_polynomial_exponents(control_count, length(values))
        return new(control, output, Int(control_count), values, exponents)
    end
end

port_domains(component::PolynomialControlledSource) = ntuple(_ -> Electrical, 2 * component.control_count + 2)
is_linear(::PolynomialControlledSource) = false

function component_internals(component::PolynomialControlledSource)
    count = component.control === :current ? component.control_count : 0
    if component.output === :voltage
        count += 1
    end
    return count
end

"""
    polynomial_output(component, first_control, second_control)

(y, ∂y/∂x₁, ∂y/∂x₂)를 돌려준다. 식은 `PolynomialControlledSource`의 설명과 같다.
"""
function polynomial_output(component::PolynomialControlledSource, first_control, second_control)
    value = 0.0
    first_slope = 0.0
    second_slope = 0.0
    for (coefficient, (first_power, second_power)) in zip(component.coefficients, component.exponents)
        first_term = first_control^first_power
        second_term = second_control^second_power
        value += coefficient * first_term * second_term
        if first_power > 0
            first_slope += coefficient * first_power * first_control^(first_power - 1) * second_term
        end
        if second_power > 0
            second_slope += coefficient * second_power * first_term * second_control^(second_power - 1)
        end
    end
    return value, first_slope, second_slope
end

# 제어 단자쌍 k의 값을 읽는다. 전류 제어면 단락 식 v_k = 0과 단락 전류의 흐름을 조립한다.
@inline function polynomial_control_value!(residual, jacobian, component, view, point, k)
    positive_port = 2 * k - 1
    negative_port = 2 * k
    if component.control === :voltage
        return across(point, view, positive_port) - across(point, view, negative_port)
    end
    control_current_A = internal(point, view, k)
    add_flow!(residual, view, positive_port, control_current_A)
    add_flow!(residual, view, negative_port, -control_current_A)
    stamp_internal_flow!(jacobian, view, positive_port, negative_port, k, 1.0)
    add_equation!(residual, view, k, across(point, view, positive_port) - across(point, view, negative_port))
    stamp_across_difference!(jacobian, view, k, positive_port, negative_port)
    return control_current_A
end

# 행 row에 coefficient · ∂x_k/∂z를 더한다 (전압 제어는 단자쌍 위치량, 전류 제어는 내부 전류).
@inline function stamp_control_slope!(jacobian, component, view, row, k, coefficient)
    if component.control === :voltage
        add_jacobian!(jacobian, row, port_node(view, 2 * k - 1), coefficient)
        add_jacobian!(jacobian, row, port_node(view, 2 * k), -coefficient)
    else
        add_jacobian!(jacobian, row, view.internals[k], coefficient)
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::PolynomialControlledSource, view, point, mode)
    first_control = polynomial_control_value!(residual, jacobian, component, view, point, 1)
    second_control = 0.0
    if component.control_count == 2
        second_control = polynomial_control_value!(residual, jacobian, component, view, point, 2)
    end
    output_value, first_slope, second_slope = polynomial_output(component, first_control, second_control)
    slopes = (first_slope, second_slope)
    output_positive = 2 * component.control_count + 1
    output_negative = output_positive + 1

    if component.output === :current
        # 출력 전류 y는 out+로 나간다: out+ 절점에 −y, out− 절점에 +y.
        add_flow!(residual, view, output_positive, -output_value)
        add_flow!(residual, view, output_negative, output_value)
        for k in 1:component.control_count
            stamp_control_slope!(jacobian, component, view, port_node(view, output_positive), k, -slopes[k])
            stamp_control_slope!(jacobian, component, view, port_node(view, output_negative), k, slopes[k])
        end
        return nothing
    end

    # 출력 전압: 내부 전류 i_out으로 v_out − y = 0을 지킨다.
    equation = component_internals(component)
    output_current_A = internal(point, view, equation)
    add_flow!(residual, view, output_positive, output_current_A)
    add_flow!(residual, view, output_negative, -output_current_A)
    stamp_internal_flow!(jacobian, view, output_positive, output_negative, equation, 1.0)
    output_voltage_V = across(point, view, output_positive) - across(point, view, output_negative)
    add_equation!(residual, view, equation, output_voltage_V - output_value)
    stamp_across_difference!(jacobian, view, equation, output_positive, output_negative)
    for k in 1:component.control_count
        stamp_control_slope!(jacobian, component, view, view.internals[equation], k, -slopes[k])
    end
    return nothing
end

"""
    PVCVS(; coefficients=[0, 1])

SPICE PVCVS: 제어 전압 하나의 다항식으로 출력 전압을 정한다 (`PolynomialControlledSource`).
"""
PVCVS(; coefficients=[0, 1]) = PolynomialControlledSource(; control=:voltage, output=:voltage, control_count=1, coefficients)

"""
    PVCVS2(; coefficients=[0, 1, 1])

SPICE PVCVS2: 제어 전압 둘의 다항식으로 출력 전압을 정한다.
"""
PVCVS2(; coefficients=[0, 1, 1]) = PolynomialControlledSource(; control=:voltage, output=:voltage, control_count=2, coefficients)

"""
    PVCCS(; coefficients=[0, 1])

SPICE PVCCS: 제어 전압 하나의 다항식으로 출력 전류를 정한다.
"""
PVCCS(; coefficients=[0, 1]) = PolynomialControlledSource(; control=:voltage, output=:current, control_count=1, coefficients)

"""
    PVCCS2(; coefficients=[0, 1, 1])

SPICE PVCCS2: 제어 전압 둘의 다항식으로 출력 전류를 정한다.
"""
PVCCS2(; coefficients=[0, 1, 1]) = PolynomialControlledSource(; control=:voltage, output=:current, control_count=2, coefficients)

"""
    PCCVS(; coefficients=[0, 1])

SPICE PCCVS: 제어 전류 하나의 다항식으로 출력 전압을 정한다.
"""
PCCVS(; coefficients=[0, 1]) = PolynomialControlledSource(; control=:current, output=:voltage, control_count=1, coefficients)

"""
    PCCVS2(; coefficients=[0, 1, 1])

SPICE PCCVS2: 제어 전류 둘의 다항식으로 출력 전압을 정한다.
"""
PCCVS2(; coefficients=[0, 1, 1]) = PolynomialControlledSource(; control=:current, output=:voltage, control_count=2, coefficients)

"""
    PCCCS(; coefficients=[0, 1])

SPICE PCCCS: 제어 전류 하나의 다항식으로 출력 전류를 정한다.
"""
PCCCS(; coefficients=[0, 1]) = PolynomialControlledSource(; control=:current, output=:current, control_count=1, coefficients)

"""
    PCCCS2(; coefficients=[0, 1, 1])

SPICE PCCCS2: 제어 전류 둘의 다항식으로 출력 전류를 정한다.
"""
PCCCS2(; coefficients=[0, 1, 1]) = PolynomialControlledSource(; control=:current, output=:current, control_count=2, coefficients)
