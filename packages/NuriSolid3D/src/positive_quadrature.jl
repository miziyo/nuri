# 소성 해석의 잘린 요소 적분점. 모든 점이 형상 안에 있고 가중치가 양수다.
# `fitted_quadrature`의 가중치는 음수일 수 있다. 재료가 선형이면 괜찮지만, 항복한 점의 가중치가 음수면 강성이 양의 정부호를 잃는다.

# 성분마다 4차까지의 다항식 125개를 맞춘다. 가장 큰 남은 오차가 이 비율보다 작으면 멈춘다.
const POSITIVE_FIT_TOLERANCE = 1e-8

"""
    positive_weights(moments, target; tolerance) -> Vector{Float64}

w ≥ 0 가운데 |A w − b|가 가장 작은 것 (Lawson–Hanson의 NNLS). A는 `moments` (맞출 적분 × 점), b는 `target`이다.
0이 아닌 w는 많아야 b의 길이만큼이다.
"""
function positive_weights(moments::AbstractMatrix, target::AbstractVector; tolerance::Real=POSITIVE_FIT_TOLERANCE)
    weights = zeros(size(moments, 2))
    chosen = Int[]
    # 고른 점의 정규 방정식 Aᵀ A w = Aᵀ b. 점을 더할 때 한 줄만 새로 잰다.
    products = zeros(length(target), length(target))
    projected = zeros(length(target))
    residual = copy(target)
    limit = tolerance * norm(target)
    gains = zeros(size(moments, 2))
    while length(chosen) < length(target) && norm(residual) > limit
        mul!(gains, transpose(moments), residual)
        gains[chosen] .= -Inf
        best = argmax(gains)
        if gains[best] <= limit
            break
        end
        push!(chosen, best)
        size_now = length(chosen)
        for (row, other) in enumerate(chosen)
            products[row, size_now] = products[size_now, row] = dot(view(moments, :, other), view(moments, :, best))
        end
        projected[size_now] = dot(view(moments, :, best), target)
        while !isempty(chosen)
            used = 1:length(chosen)
            factorization = cholesky!(Symmetric(products[used, used]); check=false)
            if !issuccess(factorization)
                # 새 점이 고른 점들과 거의 같은 방정식을 준다. 더 고르지 않는다.
                weights[chosen[end]] = 0.0
                pop!(chosen)
                return weights
            end
            solved = factorization \ projected[used]
            if all(>(0), solved)
                weights[chosen] = solved
                break
            end
            # 처음으로 음수가 되는 점까지만 가고, 0이 된 점을 뺀다.
            step, first_negative = findmin(k -> solved[k] <= 0 ? weights[chosen[k]] / (weights[chosen[k]] - solved[k]) : Inf, used)
            weights[chosen] .+= step .* (solved .- weights[chosen])
            weights[chosen[first_negative]] = 0.0
            kept = [k for k in used if weights[chosen[k]] > 0]
            products[1:length(kept), 1:length(kept)] = products[kept, kept]
            projected[1:length(kept)] = projected[kept]
            weights[setdiff(chosen, chosen[kept])] .= 0.0
            chosen = chosen[kept]
        end
        residual = target - view(moments, :, chosen) * weights[chosen]
    end
    return weights
end

# 소성 해석에서 형상 밖의 가중치 α. 항복한 금속은 탄성의 1/100보다 무르므로 (굳는 기울기 / E), 탄성인 형상 밖이 1e-4이면 하중을 나눠 받는다.
# 구멍 난 판의 변위가 1e-4에서 11%, 1e-5에서 1.5% 작았다.
const PLASTIC_FICTITIOUS_WEIGHT = 1e-6

default_fictitious_weight(is_plastic::Bool) = is_plastic ? PLASTIC_FICTITIOUS_WEIGHT : DEFAULT_FICTITIOUS_WEIGHT

"""
    positive_quadrature(mesh, element, region; subdivision_depth, fictitious_weight) -> ElementQuadrature

잘린 요소의 적분점: 형상 안의 양수 가중치 점 (`is_physical`이 참, 많아야 125개)과, 요소 전체에 α를 곱한 3×3×3 가우스 점 (`is_physical`이 거짓)이다.
앞의 점은 형상을 잘게 자른 적분점에서 고른다. 성분마다 4차 이하인 다항식의 적분이 `element_quadrature`와 같다.
뒤의 점은 빈 자리의 가상 재료이므로 언제나 탄성이다.
"""
function positive_quadrature(mesh::SolidMesh, element::Integer, region::ImplicitRegion; subdivision_depth::Integer=DEFAULT_SUBDIVISION_DEPTH,
                             fictitious_weight::Real=PLASTIC_FICTITIOUS_WEIGHT)
    h = element_size(mesh, element)
    exact = FinePoints(NTuple{3, Float64}[], Float64[])
    add_shape_part!(exact, mesh, region, element, subdivision_depth, 1.0 - fictitious_weight)
    volume_m3 = sum(exact.weights_m3; init=0.0)
    rule = ElementQuadrature()
    if volume_m3 > TOUCHING_VOLUME_FRACTION * h^3
        candidates = unique([point for (point, weight_m3) in zip(exact.reference_points, exact.weights_m3) if weight_m3 > 0])
        target = legendre_moments(exact.reference_points) * exact.weights_m3
        weights = positive_weights(legendre_moments(candidates), target)
        # 섞은 적분 (`add_shape_part!`)의 값에는 꼭 맞는 양수 가중치가 없을 수 있다. 부피는 언제나 맞춘다.
        weights .*= volume_m3 / sum(weights)
        for (point, weight_m3) in zip(candidates, weights)
            if weight_m3 > 0
                add_point!(rule, point, weight_m3, true, h)
            end
        end
    end
    gauss = FinePoints(NTuple{3, Float64}[], Float64[])
    add_gauss_box!(gauss, mesh, element, Float64(fictitious_weight))
    for (point, weight_m3) in zip(gauss.reference_points, gauss.weights_m3)
        add_point!(rule, point, weight_m3, false, h)
    end
    return rule
end

# 점마다 (열) 르장드르 다항식의 곱 P_i(ξ) P_j(η) P_k(ζ), i, j, k ≤ 4.
function legendre_moments(points)
    moments = Matrix{Float64}(undef, 125, length(points))
    for (column, point) in enumerate(points)
        x, y, z = map(legendre_values, point)
        for k in 1:5, j in 1:5, i in 1:5
            moments[i + 5 * (j - 1) + 25 * (k - 1), column] = x[i] * y[j] * z[k]
        end
    end
    return moments
end

legendre_values(x::Real) = (1.0, x, (3 * x^2 - 1) / 2, (5 * x^3 - 3 * x) / 2, (35 * x^4 - 30 * x^2 + 3) / 8)
