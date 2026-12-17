# 큰 변형 (기하 비선형) 해석이 필요한지 자동으로 판단한다.
# 선형 해를 큰 변형 평형식에 넣고, 남는 힘으로 변위를 한 번 고쳐 그 크기를 본다 (뉴턴 첫 반복의 추정).

"""
    NonlinearityAssessment

- `estimate`: 추정 영향 η = max|Δu| / max|u_lin| (무차원). 큰 변형으로 풀면 변위가 이만큼 바뀐다는 1차 추정.
- `max_rotation_rad`: 형상 안 적분점의 최대 회전각 |ω| (rad), ω = (H − Hᵀ)/2의 축 벡터 크기.
- `max_strain`: 최대 주 변형률 크기 max|εᵢ|.
- `tolerance`: 문턱. `needed = estimate > tolerance`.
- `reason`: 사람이 읽는 판단 이유.
"""
struct NonlinearityAssessment
    estimate::Float64
    max_rotation_rad::Float64
    max_strain::Float64
    tolerance::Float64
    needed::Bool
    reason::String
end

# 큰 변형률 경고 문턱: St. Venant–Kirchhoff 재료는 변형률이 작을 때만 맞다.
const LARGE_STRAIN_WARNING = 0.05

"""
    linear_kinematics_extremes(solution) -> (max_rotation_rad, max_strain)

선형 해의 형상 안 적분점에서 회전각 |ω| = √(ω₃₂² + ω₁₃² + ω₂₁²)와 최대 주 변형률 max|eig(ε)|.
"""
function linear_kinematics_extremes(solution::SolidSolution)
    problem = solution.problem
    max_rotation = 0.0
    max_strain = 0.0
    for (position, rule) in enumerate(problem.rules)
        element_displacement = element_displacement_matrix(solution.u, problem.element_dofs[position])
        for point in eachindex(rule.weights_m3)
            if !rule.is_physical[point]
                continue
            end
            displacement_grad = displacement_gradient(element_displacement, rule.shape_gradients[point])
            rotation = (displacement_grad - transpose(displacement_grad)) / 2
            angle = sqrt(rotation[3, 2]^2 + rotation[1, 3]^2 + rotation[2, 1]^2)
            max_rotation = max(max_rotation, angle)
            strain = Symmetric((displacement_grad + transpose(displacement_grad)) / 2)
            max_strain = max(max_strain, maximum(abs, eigvals(strain)))
        end
    end
    return max_rotation, max_strain
end

"""
    assess_geometric_nonlinearity(linear_solution; tolerance=0.01, solver=SkylineLDLT()) -> NonlinearityAssessment

선형 해 u_lin은 K₀ u_lin = f를 만족한다. 큰 변형 평형식의 잔차

    r = f_int^NL(u_lin) − f_ext

는 선형 이론이 빠뜨린 힘 (회전에 따른 변형률의 2차 항, 응력 강화)이다. u_lin에서의 접선 강성 K_T로
뉴턴 반복을 한 번 하면

    Δu = −K_T(u_lin)⁻¹ r,   η = max_n |Δu_n| / max_n |u_lin,n|

이고, η를 큰 변형의 영향 추정으로 쓴다. K₀를 쓰지 않는 까닭: 회전한 보에서 2차 항이 만드는 큰 축력을
K₀는 원래 축 방향으로만 받아서, 가는 보의 영향을 수천 배 부풀린다. K_T는 회전한 축 방향 강성을 가지므로 이 문제가 없다.

η > `tolerance`이면 큰 변형 해석이 필요하다고 판단한다. K_T가 특이하거나 음의 피벗이 있으면
(선형 해의 하중이 좌굴·뜀 좌굴 하중을 넘음) η와 관계없이 필요하다고 판단하고 경고를 붙인다.
"""
function assess_geometric_nonlinearity(linear_solution::SolidSolution; tolerance::Real=0.01,
                                       solver::AbstractLinearSolver=SkylineLDLT())
    if linear_solution.nonlinear
        throw(ArgumentError("assessment needs a linear solution"))
    end
    problem = linear_solution.problem
    u_linear = linear_solution.u
    tangent_stiffness, nonlinear_internal_force = assemble_system(problem, u_linear, true)
    residual = nonlinear_internal_force .- problem.external_force
    tangent_lost_stability = false
    correction = zeros(length(u_linear))
    try
        factorization = factorize_stiffness(solver, tangent_stiffness)
        tangent_lost_stability = negative_pivot_count(factorization) > 0
        correction = solve_factored(factorization, -residual)
    catch exception
        # 특이 행렬은 factorize_stiffness가 ArgumentError로 알린다. 그 밖의 오류는 다시 던진다.
        if exception isa ArgumentError
            tangent_lost_stability = true
        else
            rethrow()
        end
    end

    max_linear = 0.0
    max_correction = 0.0
    for node in 1:problem.mesh.node_count
        linear_magnitude = sqrt(u_linear[3 * node - 2]^2 + u_linear[3 * node - 1]^2 + u_linear[3 * node]^2)
        correction_magnitude = sqrt(correction[3 * node - 2]^2 + correction[3 * node - 1]^2 + correction[3 * node]^2)
        max_linear = max(max_linear, linear_magnitude)
        max_correction = max(max_correction, correction_magnitude)
    end
    estimate = max_linear > 0 ? max_correction / max_linear : 0.0
    max_rotation, max_strain = linear_kinematics_extremes(linear_solution)

    needed = estimate > tolerance || tangent_lost_stability
    estimate_percent = round(100 * estimate; sigdigits=2)
    tolerance_percent = round(100 * tolerance; sigdigits=2)
    rotation_degrees = round(rad2deg(max_rotation); sigdigits=2)
    strain_percent = round(100 * max_strain; sigdigits=2)
    reason = "선형 해를 큰 변형 평형식에 넣어 고친 변위가 최대 변위의 $(estimate_percent)% (문턱 $(tolerance_percent)%)"
    reason *= "; 최대 회전 $(rotation_degrees)°, 최대 변형률 $(strain_percent)%"
    if tangent_lost_stability
        reason *= "; 선형 해의 변형 상태에서 접선 강성이 양의 정부호를 잃음 (좌굴 가능성, 좌굴 해석으로 확인 필요)"
    end
    if needed
        reason *= " → 큰 변형 해석을 켬"
    else
        reason *= " → 선형 해석으로 충분"
    end
    if max_strain > LARGE_STRAIN_WARNING
        reason *= ". 경고: 변형률이 $(round(100 * LARGE_STRAIN_WARNING; sigdigits=2))%를 넘음, 재료 비선형 (초탄성·소성) 검토 필요"
    end
    return NonlinearityAssessment(estimate, max_rotation, max_strain, Float64(tolerance), needed, reason)
end
