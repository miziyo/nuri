# 단위 시간 간격에서 BDF 미분 계수와 다음 점의 외삽 계수를 구한다.

# 라그랑주 기저 L_node의 분모는 ∏(node - other)다.
function lagrange_denominator(nodes, node)
    denominator = 1
    for other in nodes
        if other != node
            denominator *= node - other
        end
    end
    return denominator
end

function bdf_coefficients(q)
    nodes = 1:-1:(1 - q)
    coefficients = Vector{Float64}(undef, q + 1)
    for (i, node) in enumerate(nodes)
        # 분자 ∏(t - other)를 곱의 법칙으로 미분한 뒤 t = 1을 대입한다.
        numerator = 0
        for omitted in nodes
            if omitted == node
                continue
            end
            product = 1
            for other in nodes
                if other != node && other != omitted
                    product *= 1 - other
                end
            end
            numerator += product
        end
        coefficients[i] = numerator / lagrange_denominator(nodes, node)
    end
    return coefficients
end

function predictor_coefficients(q)
    nodes = 0:-1:-q
    coefficients = Vector{Float64}(undef, q + 1)
    for (i, node) in enumerate(nodes)
        numerator = 1
        for other in nodes
            if other != node
                numerator *= 1 - other
            end
        end
        coefficients[i] = numerator / lagrange_denominator(nodes, node)
    end
    return coefficients
end
