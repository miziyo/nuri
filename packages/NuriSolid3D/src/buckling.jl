# 선형 좌굴 해석: 하중을 몇 배로 키우면 구조가 좌굴하는지 (좌굴 하중 계수 λ)를 구한다.
# 선형 해의 응력으로 기하 (초기 응력) 강성 K_σ를 만들고, (K₀ + λ K_σ) φ = 0의 가장 작은 양의 λ를 부분 공간 반복으로 찾는다.

"""
    geometric_stiffness(problem, u_linear) -> SparseMatrixCSC

선형 해의 응력 S = λ_L tr(ε) I + 2μ ε로 만든 기하 강성 (하중 1배 기준):

    K_σ[(a,i),(b,i)] = Σ_q w_q ∇N_a · S ∇N_b.

압축 응력이 있으면 K_σ는 음의 방향 강성을 더한다 (좌굴을 부른다). 벌칙 항은 넣지 않는다.
"""
function geometric_stiffness(problem::SolidProblem, u_linear::AbstractVector)
    N = dof_count(problem)
    rows = Int[]
    columns = Int[]
    entries = Float64[]
    for (position, rule) in enumerate(problem.rules)
        dofs = problem.element_dofs[position]
        element_displacement = element_displacement_matrix(u_linear, dofs)
        element_matrix = zeros(Q2_NODE_COUNT, Q2_NODE_COUNT)
        for point in eachindex(rule.weights_m3)
            gradients = rule.shape_gradients[point]
            displacement_grad = displacement_gradient(element_displacement, gradients)
            stress = second_piola_stress(problem.material, strain_measure(displacement_grad, false))
            element_matrix .+= rule.weights_m3[point] .* (gradients * stress * transpose(gradients))
        end
        for b in 1:Q2_NODE_COUNT
            for a in 1:Q2_NODE_COUNT
                for i in 1:3
                    push!(rows, dofs[3 * (a - 1) + i])
                    push!(columns, dofs[3 * (b - 1) + i])
                    push!(entries, element_matrix[a, b])
                end
            end
        end
    end
    return sparse(rows, columns, entries, N, N)
end

"""
    BucklingResult

- `load_factors`: 가장 작은 양의 좌굴 하중 계수 λ₁ ≤ λ₂ ≤ … (하중을 λ배하면 좌굴). 양의 λ가 없으면 빈 목록.
- `modes`: 좌굴 모드 φ (열마다 하나, 최대 성분 1로 정규화).
- `iterations`: 부분 공간 반복 수.
"""
struct BucklingResult
    load_factors::Vector{Float64}
    modes::Matrix{Float64}
    iterations::Int
end

"""
    linear_buckling(linear_solution; mode_count=1, subspace_size=12, tolerance=1e-8,
                    max_iterations=200, solver=SkylineLDLT()) -> BucklingResult

좌굴 고윳값 문제 (K₀ + λ K_σ) φ = 0을 μ = 1/λ로 바꾼다:

    −K₀⁻¹ K_σ φ = μ φ.

가장 큰 양의 μ가 가장 작은 양의 λ다. 부분 공간 반복 (Bathe):
1. Y = K₀⁻¹ (−K_σ X) (열 `subspace_size`개).
2. 축소 행렬 A = Yᵀ K₀ Y, B = Yᵀ (−K_σ) Y로 B z = μ A z를 풀고 X = Y Z.
3. 양의 μ 가운데 큰 쪽 `mode_count`개의 상대 변화가 `tolerance`보다 작으면 멈춘다.
K_σ는 부호가 정해지지 않으므로 음의 μ (하중 방향을 바꾸면 좌굴)도 부분 공간에 함께 둔다.
"""
function linear_buckling(linear_solution::SolidSolution; mode_count::Integer=1, subspace_size::Integer=12,
                         tolerance::Real=1e-8, max_iterations::Integer=200,
                         solver::AbstractLinearSolver=SkylineLDLT())
    problem = linear_solution.problem
    N = dof_count(problem)
    subspace = min(subspace_size, N)
    if mode_count < 1 || max_iterations < 1 || !isfinite(tolerance) || tolerance <= 0
        throw(ArgumentError("좌굴 모드 수, 반복 한도와 유한한 허용오차는 양수여야 합니다."))
    end
    if !all(isfinite,linear_solution.u)
        throw(ErrorException("선형 변위에 유한하지 않은 값이 있습니다."))
    end
    if mode_count > subspace
        throw(ArgumentError("mode_count ($(mode_count)) must not exceed subspace_size ($(subspace))"))
    end
    stiffness, _ = assemble_system(problem, zeros(N), false)
    factorization = factorize_stiffness(solver, stiffness)
    negative_geometric = -geometric_stiffness(problem, linear_solution.u)

    if !all(isfinite,nonzeros(negative_geometric))
        throw(ErrorException("기하 강성에 유한하지 않은 값이 있습니다."))
    end
    # 무하중 등으로 기하 강성이 정확히 0이면 양의 μ가 없고 부분 공간도 만들 수 없다.
    if all(iszero,nonzeros(negative_geometric))
        return BucklingResult(Float64[], zeros(N,0), 0)
    end

    # 정해진 시작 벡터 (난수 대신 서로 다른 진동수의 사인): 재현할 수 있게 한다.
    vectors = zeros(N, subspace)
    for column in 1:subspace
        for row in 1:N
            vectors[row, column] = sin(0.7 * column * row + 0.3 * column)
        end
    end
    previous = fill(Inf, mode_count)
    ritz_values = Float64[]
    iterations = 0
    finished = false
    while iterations < max_iterations
        iterations += 1
        projected = zeros(N, subspace)
        for column in 1:subspace
            projected[:, column] = solve_factored(factorization, negative_geometric * vectors[:, column])
        end
        reduced_stiffness = Symmetric(transpose(projected) * (stiffness * projected))
        reduced_geometric = Symmetric(transpose(projected) * (negative_geometric * projected))
        if !all(isfinite,reduced_geometric) || !all(isfinite,reduced_stiffness)
            throw(ErrorException("좌굴 축소 행렬에 유한하지 않은 값이 있습니다."))
        end
        decomposition = eigen(reduced_geometric, reduced_stiffness)
        if !all(isfinite,decomposition.values) || !all(isfinite,decomposition.vectors)
            throw(ErrorException("좌굴 고윳값 또는 고유벡터가 유한하지 않습니다."))
        end
        order = sortperm(decomposition.values; rev=true)
        ritz_values = decomposition.values[order]
        vectors = projected * decomposition.vectors[:, order]
        for column in 1:subspace
            magnitude = maximum(abs, view(vectors,:,column))
            if !isfinite(magnitude) || magnitude == 0
                throw(ErrorException("좌굴 모드 벡터를 정규화할 수 없습니다."))
            end
            vectors[:, column] ./= magnitude
        end
        positive = [value for value in ritz_values if value > 0]
        if length(positive) >= mode_count
            current = positive[1:mode_count]
            change = maximum(abs.(current .- previous) ./ current)
            previous = current
            if change < tolerance
                finished = true
                break
            end
        elseif all(<=(0), ritz_values) && iterations > 3
            # 양의 μ가 없음: 이 하중 방향으로는 좌굴하지 않는다 (예: 인장만 있음).
            finished = true
            break
        end
    end
    if !finished
        throw(NuriCore.ConvergenceError("좌굴 부분 공간 반복이 $(max_iterations)회 안에 수렴하지 않았습니다."))
    end
    positive_columns = [column for column in 1:subspace if ritz_values[column] > 0]
    kept = positive_columns[1:min(mode_count, length(positive_columns))]
    load_factors = [1 / ritz_values[column] for column in kept]
    result = BucklingResult(load_factors, vectors[:, kept], iterations)
    check_buckling_values(result)
    return result
end

# 빈 목록은 양의 계수를 찾지 못한 경우에만 쓴다. 나눗셈의 오버플로는 오류다.
function check_buckling_values(result::BucklingResult)
    if !all(isfinite,result.modes) || any(value -> !isfinite(value) || value <= 0,result.load_factors)
        throw(ErrorException("좌굴 모드가 유한하지 않거나 하중 계수가 유한한 양수가 아닙니다."))
    end
    return nothing
end

# 좌굴 하중 계수가 이보다 작으면 경고한다 (EN 1993-1-1 5.2.1: α_cr ≥ 10이면 1차 (선형) 해석으로 충분).
const BUCKLING_WARNING_FACTOR = 10.0

"""
    buckling_reason(result) -> (warning::Bool, reason::String)

λ₁ ≤ 1: 주어진 하중에서 좌굴한다. 1 < λ₁ < 10: 결함 (초기 휨)이 있으면 변위가 선형 해의 약 1/(1 − 1/λ₁)배로
커질 수 있다 (증폭 계수). λ₁ ≥ 10 또는 양의 λ가 없으면 경고를 표시하지 않는다.
"""
function buckling_reason(result::BucklingResult)
    check_buckling_values(result)
    if isempty(result.load_factors)
        return false, "해당 없음 (이 하중 방향에서 양의 좌굴 하중 계수를 찾지 못함)"
    end
    factor = result.load_factors[1]
    factor_text = round(factor; sigdigits=3)
    if factor <= 1
        return true, "좌굴 하중 계수 λ = $(factor_text) ≤ 1: 주어진 하중에서 좌굴함. 선형·큰 변형 정적 결과를 믿을 수 없음, 하중이나 형상을 바꿔야 함"
    end
    if factor < BUCKLING_WARNING_FACTOR
        amplification = 1 / (1 - 1 / factor)
        return true, "좌굴 하중 계수 λ = $(factor_text) < $(BUCKLING_WARNING_FACTOR): 초기 휨이 있으면 변위가 약 $(round(amplification; sigdigits=3))배까지 커질 수 있음 (EN 1993-1-1 5.2.1 기준 2차 효과 검토)"
    end
    return false, "좌굴 하중 계수 λ = $(factor_text) ≥ $(BUCKLING_WARNING_FACTOR): 좌굴 걱정 없음"
end
