# 단위 시간 간격에서 BDF 미분 계수와 다음 점의 외삽 계수를 구한다.

bdf_kappa(::BDF, q) = 0.0

function bdf_kappa(::NDF, q)
    # 예측 오차 x_next − x_pred = ∇^(q+1)x_next는 국소 오차와 같은 도함수를 담는다.
    # 음의 κ_q를 택하면 오차의 주항 계수 1/(q+1)에 κ_q γ_q가 더해져 작아진다.
    # 5차는 이미 안정 각도가 51°로 작으므로 보정하지 않는다.
    return (-0.1850, -1 / 9, -0.0823, -0.0415, 0.0)[q]
end

bdf_leading_coefficient(gamma, kappa_gamma) = gamma - kappa_gamma

function bdf_error_scale(kappa_gamma, q)
    # ‖차분‖_w/(q+1)에 곱하면 κ_q γ_q + 1/(q+1)을 적용한 것과 같다.
    return 1 + kappa_gamma * (q + 1)
end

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
