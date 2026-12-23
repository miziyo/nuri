# 27절점 3차원 2차 라그랑주 요소 (Q2 육면체)의 형상 함수와 가우스 적분점이다.
# 굽힘에서 1차 요소 (Q1)는 전단 잠김으로 처짐을 크게 줄이므로, 2차 요소를 쓴다.

"""
    lagrange_quadratic(ξ) -> (values, derivatives)

기준 구간 [−1, 1]의 절점 −1, 0, 1에 대한 1차원 2차 라그랑주 함수와 도함수:

    ℓ₁ = ξ(ξ − 1)/2,   ℓ₂ = 1 − ξ²,   ℓ₃ = ξ(ξ + 1)/2.
"""
function lagrange_quadratic(xi::Real)
    values = (xi * (xi - 1) / 2, 1 - xi^2, xi * (xi + 1) / 2)
    derivatives = (xi - 0.5, -2 * xi, xi + 0.5)
    return values, derivatives
end

"""
    Q2_NODE_COUNT

요소 절점 수 27. 요소 안 절점 번호 a = 1 + l₁ + 3 l₂ + 9 l₃ (lᵢ ∈ {0, 1, 2}, x 방향이 가장 빠름).
"""
const Q2_NODE_COUNT = 27

"""
    q2_shape(ξ, η, ζ, element_size_m) -> (N, ∇N)

절점 a의 형상 함수 N_a = ℓ_{l₁}(ξ) ℓ_{l₂}(η) ℓ_{l₃}(ζ)와 물리 기울기
∂N_a/∂x = (2/h) ∂N_a/∂ξ. 요소는 변 길이 h인 정육면체다.
`N`은 길이 27, `∇N`은 27×3 행렬이다.
"""
function q2_shape(xi::Real, eta::Real, zeta::Real, element_size_m::Real)
    values_x, slopes_x = lagrange_quadratic(xi)
    values_y, slopes_y = lagrange_quadratic(eta)
    values_z, slopes_z = lagrange_quadratic(zeta)
    reference_to_physical = 2 / element_size_m
    shape = zeros(Q2_NODE_COUNT)
    gradient = zeros(Q2_NODE_COUNT, 3)
    for local_z in 1:3
        for local_y in 1:3
            for local_x in 1:3
                a = local_x + 3 * (local_y - 1) + 9 * (local_z - 1)
                shape[a] = values_x[local_x] * values_y[local_y] * values_z[local_z]
                gradient[a, 1] = reference_to_physical * slopes_x[local_x] * values_y[local_y] * values_z[local_z]
                gradient[a, 2] = reference_to_physical * values_x[local_x] * slopes_y[local_y] * values_z[local_z]
                gradient[a, 3] = reference_to_physical * values_x[local_x] * values_y[local_y] * slopes_z[local_z]
            end
        end
    end
    return shape, gradient
end

"""
    q2_values(reference) -> NTuple{27, Float64}

기준 좌표 (ξ, η, ζ)의 형상 함수 값 N. 기울기가 필요 없을 때 쓴다. `q2_shape`와 달리 배열을 만들지 않는다.
"""
function q2_values(reference)
    x, y, z = lagrange_quadratic(reference[1])[1], lagrange_quadratic(reference[2])[1], lagrange_quadratic(reference[3])[1]
    return ntuple(a -> x[(a - 1) % 3 + 1] * y[((a - 1) ÷ 3) % 3 + 1] * z[(a - 1) ÷ 9 + 1], Val(Q2_NODE_COUNT))
end

"""
    gauss_legendre(order) -> (points, weights)

[−1, 1]의 가우스–르장드르 적분점 (2점: 3차까지 정확, 3점: 5차까지, 5점: 9차까지 정확).
"""
function gauss_legendre(order::Integer)
    if order == 2
        point = 1 / sqrt(3.0)
        return (-point, point), (1.0, 1.0)
    end
    if order == 3
        point = sqrt(0.6)
        return (-point, 0.0, point), (5 / 9, 8 / 9, 5 / 9)
    end
    if order == 5
        inner = sqrt(5 - 2 * sqrt(10 / 7)) / 3
        outer = sqrt(5 + 2 * sqrt(10 / 7)) / 3
        inner_weight = (322 + 13 * sqrt(70)) / 900
        outer_weight = (322 - 13 * sqrt(70)) / 900
        return (-outer, -inner, 0.0, inner, outer), (outer_weight, inner_weight, 128 / 225, inner_weight, outer_weight)
    end
    throw(ArgumentError("Gauss order must be 2, 3 or 5, got $(order)"))
end
