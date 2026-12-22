# B-스플라인 기저 함수와 그 1계 미분이다 (Piegl & Tiller, The NURBS Book, 2장).
# 유리 (NURBS) 곡선과 곡면도 같은 기저를 쓴다.

"""
    knot_span(knots, degree, pole_count, t) -> Int

U_k ≤ t < U_{k+1}인 구간 번호 k. 끝점에서는 마지막 구간을 준다. k는 degree+1 ≤ k ≤ pole_count다.
"""
function knot_span(knots::Vector{Float64}, degree::Int, pole_count::Int, t::Float64)
    if t >= knots[pole_count + 1]
        # 마지막의 길이가 0이 아닌 구간을 찾는다.
        span = pole_count
        while span > degree + 1 && knots[span] >= knots[span + 1]
            span -= 1
        end
        return span
    end
    if t <= knots[degree + 1]
        span = degree + 1
        while span < pole_count && knots[span + 1] <= knots[span]
            span += 1
        end
        return span
    end
    return searchsortedlast(knots, t)
end

"""
    basis_functions(knots, degree, span, t) -> (values, derivatives)

구간 `span`에서 0이 아닌 기저 N_{span−p}..N_{span} (p = degree)의 값과 1계 미분.

Cox–de Boor 점화식: N_{i,p} = (t − U_i)/(U_{i+p} − U_i) N_{i,p−1} + (U_{i+p+1} − t)/(U_{i+p+1} − U_{i+1}) N_{i+1,p−1}.
미분: N'_{i,p} = p [N_{i,p−1}/(U_{i+p} − U_i) − N_{i+1,p−1}/(U_{i+p+1} − U_{i+1})].
"""
function basis_functions(knots::Vector{Float64}, degree::Int, span::Int, t::Float64)
    values = zeros(degree + 1)
    lower_values = zeros(degree + 1)
    values[1] = 1.0
    for order in 1:degree
        if order == degree
            copyto!(lower_values, values)
        end
        saved = 0.0
        for index in 1:order
            left_knot = knots[span + index - order]
            right_knot = knots[span + index]
            ratio = values[index] / (right_knot - left_knot)
            values[index] = saved + (right_knot - t) * ratio
            saved = (t - left_knot) * ratio
        end
        values[order + 1] = saved
    end
    derivatives = zeros(degree + 1)
    for index in 1:degree
        # lower_values[index]는 차수 p − 1의 기저 N_{span−p+index, p−1}이다.
        slope = degree * lower_values[index] / (knots[span + index] - knots[span + index - degree])
        derivatives[index] -= slope
        derivatives[index + 1] += slope
    end
    return values, derivatives
end

"""
    expand_knots(multiplicities, distinct_knots) -> Vector{Float64}

서로 다른 매듭과 중복도로 전체 매듭 벡터를 만든다.
"""
function expand_knots(multiplicities, distinct_knots)
    knots = Float64[]
    for (multiplicity, knot) in zip(multiplicities, distinct_knots)
        for _ in 1:multiplicity
            push!(knots, Float64(knot))
        end
    end
    return knots
end

# 매듭 벡터가 단조이고 길이가 (제어점 수 + 차수 + 1)인지 검사한다.
function check_knots(knots::Vector{Float64}, degree::Int, pole_count::Int)
    if degree < 1
        throw(ArgumentError("B-spline degree must be at least 1, got $(degree)"))
    end
    if length(knots) != pole_count + degree + 1
        throw(ArgumentError("B-spline needs $(pole_count + degree + 1) knots, got $(length(knots))"))
    end
    if !issorted(knots) || knots[degree + 1] >= knots[pole_count + 1]
        throw(ArgumentError("B-spline knots must be nondecreasing with a nonempty domain"))
    end
    return nothing
end

# 정의역 안의 서로 다른 매듭 값
function distinct_domain_knots(knots::Vector{Float64}, degree::Int, pole_count::Int)
    return unique(knots[(degree + 1):(pole_count + 1)])
end
