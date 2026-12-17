# 목표값 Q (사용자가 알고 싶은 값)와 쌍대 (adjoint) 문제.
#
# 목표값은 선형 범함수 J(T) = ∫_Ω j T dx 꼴로 둔다 (영역 평균 온도).
# 쌍대 해 z는 a(v, z) = J(v)를 모든 v에 대해 만족한다. 열전도의 a는 대칭이므로 K z = j를 푼다.
# 쌍대 해는 "어디의 오차가 목표값에 얼마나 영향을 주는가"를 나타내는 민감도다.

"""
    RegionAverageTemperature(region; name="region average temperature")

목표값 Q = (1/|R ∩ Ω|) ∫_{R ∩ Ω} T dx (K). R은 영역 도형이다 (예: 칩 아래의 작은 상자).
최고 온도처럼 매끄럽지 않은 값 대신, 그곳을 담는 작은 영역의 평균을 쓴다 (쌍대 해가 존재하도록).
"""
struct RegionAverageTemperature{S <: Shape}
    region::S
    name::String
end

RegionAverageTemperature(region::Shape; name::AbstractString="region average temperature") =
    RegionAverageTemperature(region, String(name))

"""
    goal_weights(goal, space) -> Vector{Float64}

목표값의 하중 벡터 j_i = J(N_i) (자유 절점 공간). J(T_h) = jᵀ T_free.
R ∩ Ω의 적분점은 같은 칸에서 형상 `ShapeIntersection(Ω, R)`로 새로 만든다.
"""
function goal_weights(goal::RegionAverageTemperature, space::Q1Space)
    intersection = ImplicitRegion(ShapeIntersection(space.shape, goal.region))
    weights_all = zeros(node_count(space))
    total_volume = 0.0
    for element_number in 1:element_count(space)
        h = space.element_sizes[element_number]
        corner = space.element_corners[element_number]
        quadrature = element_quadrature(intersection, corner, h; subdivisions=1)
        nodes = view(space.element_nodes, :, element_number)
        for (xi, weight) in zip(quadrature.volume_points, quadrature.volume_weights)
            values = q1_shape_values(xi)
            for a in 1:8
                weights_all[nodes[a]] += weight * values[a]
            end
            total_volume += weight
        end
    end
    if total_volume <= 0
        throw(ArgumentError("goal region '$(goal.name)' does not overlap the shape"))
    end
    return Vector(space.constraint' * weights_all) / total_volume
end

"""
    GoalEvaluation

목표값 계산 결과: 값 Q (K), 기준 온도 T_ref (K), 목표 하중 j, 쌍대 해 z (자유 절점과 전체 절점).
"""
struct GoalEvaluation
    value_K::Float64
    reference_K::Float64
    weights::Vector{Float64}
    dual_free::Vector{Float64}
    dual::Vector{Float64}
end

"""
    goal_rise(evaluation) -> Float64

기준 온도 위로 오른 값 Q − T_ref (K). 상대 영향은 이 값으로 나눈다 (절대 온도로 나누면 영향이 작아 보인다).
"""
goal_rise(evaluation::GoalEvaluation) = evaluation.value_K - evaluation.reference_K

"""
    evaluate_goal(goal, solution; reference_K=reference_temperature(problem)) -> GoalEvaluation

정상 해에서 목표값 Q = jᵀ T와 쌍대 해 K z = j를 구한다.
"""
function evaluate_goal(goal::RegionAverageTemperature, solution::HeatSolution;
                       reference_K::Real=reference_temperature(solution.operator.problem))
    operator = solution.operator
    space = operator.space
    weights = goal_weights(goal, space)
    value = dot(weights, solution.free_temperature_K)
    dual_free, _ = solve_spd(operator.stiffness, weights; tolerance=1e-10)
    return GoalEvaluation(value, Float64(reference_K), weights, dual_free, expand_solution(space, dual_free))
end
