# 상태만 들어 있는 비선형 제약식 (예: 진자의 x² + y² = l²)을 대수 미지수가 나올 때까지 시간으로 미분한다.
#
# 이런 식은 힘을 정하지 못해 풀이 행렬이 특이하다. 식을 미분하고 다른 식이 준 `der(x) == u`를 넣으면 제약은
# x u + y v = 0이 되고, 한 번 더 미분하면 장력이 나온다. 일차 제약은 회로망의 종속 상태 풀이가 맡으므로 그대로 둔다.

const CONSTRAINT_DIFFERENTIATION_LIMIT = 3

# 미분한 식만 풀면 적분 오차가 쌓여 제약에서 멀어진다. 진자의 길이가 50초에 1.5e-5배 늘고 각도가 3e-4 rad 어긋났다.
# 그래서 제약 g의 k번째 미분 대신 (d/dt + α)ᵏ g = 0을 푼다 (Baumgarte 안정화). 제약을 만족하는 해는 바뀌지 않고
# 벗어난 크기는 시간 상수 1/α로 줄어든다. α는 보통 기구의 고유 진동보다 느리지 않으면서 식을 뻣뻣하게 만들지 않는 값이다.
const CONSTRAINT_RETURN_RATE_1_S = 10.0

is_zero_node(node) = node isa Real && iszero(node)
is_one_node(node) = node isa Real && isone(node)

sum_node(a, b) = is_zero_node(a) ? b : is_zero_node(b) ? a : :($a + $b)
difference_node(a, b) = is_zero_node(b) ? a : is_zero_node(a) ? :(-1.0 * $b) : :($a - $b)
quotient_node(a, b) = is_zero_node(a) ? 0.0 : is_one_node(b) ? a : :($a / $b)
function product_node(a, b)
    if is_zero_node(a) || is_zero_node(b)
        return 0.0
    end
    return is_one_node(a) ? b : is_one_node(b) ? a : :($a * $b)
end

"정의를 펼치고 스칼라 매개변수와 배열의 원소를 수로 바꾼 식을 준다. 상태가 아닌 이름이 있으면 `nothing`이다."
function state_expression(node, states, parameters, definitions, depth=0)
    if node isa Real
        return node
    end
    name = dotted_name(node)
    if name !== nothing
        if haskey(states, name)
            return node
        elseif haskey(parameters, name)
            return parameters[name] isa Real ? parameters[name] : nothing
        elseif haskey(definitions, name) && depth < 20
            return state_expression(definitions[name], states, parameters, definitions, depth + 1)
        end
        return name == "pi" ? Float64(pi) : nothing
    elseif !isa(node, Expr) || node.head !== :call || node.args[1] === :der || node.args[1] === :lookup
        return nothing
    end
    parts = [state_expression(part, states, parameters, definitions, depth) for part in node.args[2:end]]
    return any(isnothing, parts) ? nothing : Expr(:call, node.args[1], parts...)
end

"식 `node`의 시간 미분이다. 상태의 미분은 `rate(이름)`이 준다. 미분할 줄 모르는 함수가 있으면 `nothing`이다."
function time_derivative_node(node, rate)
    if node isa Real
        return 0.0
    end
    name = dotted_name(node)
    if name !== nothing
        return rate(name)
    end
    operation = node.args[1]
    parts = node.args[2:end]
    slopes = [time_derivative_node(part, rate) for part in parts]
    if any(isnothing, slopes)
        return nothing
    end
    a = parts[1]
    if operation === :+
        return foldl(sum_node, slopes)
    elseif operation === :-
        return length(parts) == 1 ? product_node(-1.0, slopes[1]) : difference_node(slopes[1], slopes[2])
    elseif operation === :*
        terms = map(eachindex(parts)) do k
            foldl(product_node, [j == k ? slopes[j] : parts[j] for j in eachindex(parts)])
        end
        return foldl(sum_node, terms)
    elseif operation === :/
        b = parts[2]
        return quotient_node(difference_node(product_node(slopes[1], b), product_node(a, slopes[2])), :($b * $b))
    elseif operation === :^ && parts[2] isa Real
        power = parts[2]
        lowered = power == 2 ? a : :($a ^ $(power - 1))
        return product_node(product_node(power, lowered), slopes[1])
    end
    outer = operation === :sin ? :(cos($a)) : operation === :cos ? :(-1.0 * sin($a)) :
        operation === :exp ? :(exp($a)) : operation === :sqrt ? :(0.5 / sqrt($a)) :
        operation === :log ? :(1.0 / $a) : operation === :tan ? :(1.0 + tan($a)^2) : nothing
    return outer === nothing ? nothing : product_node(outer, slopes[1])
end

is_constraint_equation(node) = node isa Expr && node.head === :call && node.args[1] === :(==) && length(node.args) == 3

function mentions_state(node, states)
    name = dotted_name(node)
    if name !== nothing
        return haskey(states, name)
    end
    return node isa Expr && any(part -> mentions_state(part, states), node.args)
end

# `der(x) == 식`이 준 상태의 미분. 식이 대수 미지수를 담아도 된다.
function explicit_rates(nodes)
    rates = Dict{String, Any}()
    for node in nodes
        if !is_constraint_equation(node)
            continue
        end
        for (left, right) in ((node.args[2], node.args[3]), (node.args[3], node.args[2]))
            if left isa Expr && left.head === :call && left.args[1] === :der && length(left.args) == 2
                name = dotted_name(left.args[2])
                name === nothing || get!(rates, name, right)
            end
        end
    end
    return rates
end

"""
    differentiate_constraints(nodes, states, parameters, definitions) -> Vector

상태에 비선형인 제약식을 대수 미지수나 `der`가 나올 때까지 미분한 식으로 바꾼다. 다른 식은 그대로 돌려준다.
시작값이 제약을 만족해야 한다. 제약에서 벗어난 크기는 1/`CONSTRAINT_RETURN_RATE_1_S` 초의 시간 상수로 줄인다.
"""
function differentiate_constraints(nodes, states, parameters, definitions)
    rates = explicit_rates(nodes)
    rate(name) = get(rates, name, :(der($(Meta.parse(name)))))
    return map(nodes) do original
        if !is_constraint_equation(original)
            return original
        end
        current = state_expression(:($(original.args[2]) - $(original.args[3])), states, parameters, definitions)
        if current === nothing || !mentions_state(current, states)
            return original
        end
        # 계수까지 상태에 따라 변하는 미분만 비선형 제약이다.
        plain = time_derivative_node(current, name -> Symbol("rate of ", name))
        if plain === nothing || !mentions_state(plain, states)
            return original
        end
        levels = Any[current]    # 제약과 그 미분들
        for order in 1:CONSTRAINT_DIFFERENTIATION_LIMIT
            derivative = time_derivative_node(current, rate)
            if derivative === nothing
                return original
            end
            current = state_expression(derivative, states, parameters, definitions)
            if current === nothing
                # Σ C(k, j) α^(k−j) g⁽ʲ⁾ = 0이다. k번째 미분에는 대수 미지수가 있다.
                returning = [product_node(binomial(order, j) * CONSTRAINT_RETURN_RATE_1_S^(order - j), levels[j+1])
                    for j in 0:order-1]
                return :($(foldl(sum_node, returning; init=derivative)) == 0.0)
            end
            push!(levels, current)
        end
        return original
    end
end
