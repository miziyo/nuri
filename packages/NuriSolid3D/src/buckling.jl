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
                    max_iterations=200, solver=MultifrontalLDLT()) -> BucklingResult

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
                         solver::AbstractLinearSolver=MultifrontalLDLT())
    problem = linear_solution.problem
    N = dof_count(problem)
    subspace = min(subspace_size, N)
    if mode_count > subspace
        throw(ArgumentError("mode_count ($(mode_count)) must not exceed subspace_size ($(subspace))"))
    end
    stiffness, _ = assemble_system(problem, zeros(N), false)
    factorization = factorize_system(solver, problem, stiffness)
    negative_geometric = -geometric_stiffness(problem, linear_solution.u)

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
    while iterations < max_iterations
        iterations += 1
        projected = zeros(N, subspace)
        for column in 1:subspace
            projected[:, column] = solve_factored(factorization, negative_geometric * vectors[:, column])
        end
        reduced_stiffness = Symmetric(transpose(projected) * (stiffness * projected))
        reduced_geometric = Symmetric(transpose(projected) * (negative_geometric * projected))
        decomposition = eigen(reduced_geometric, reduced_stiffness)
        order = sortperm(decomposition.values; rev=true)
        ritz_values = decomposition.values[order]
        vectors = projected * decomposition.vectors[:, order]
        for column in 1:subspace
            vectors[:, column] ./= maximum(abs, vectors[:, column])
        end
        positive = [value for value in ritz_values if value > 0]
        if length(positive) >= mode_count
            current = positive[1:mode_count]
            change = maximum(abs.(current .- previous) ./ current)
            previous = current
            if change < tolerance
                break
            end
        elseif all(<=(0), ritz_values) && iterations > 3
            # 양의 μ가 없음: 이 하중 방향으로는 좌굴하지 않는다 (예: 인장만 있음).
            break
        end
    end
    positive_columns = [column for column in 1:subspace if ritz_values[column] > 0]
    kept = positive_columns[1:min(mode_count, length(positive_columns))]
    load_factors = [1 / ritz_values[column] for column in kept]
    return BucklingResult(load_factors, vectors[:, kept], iterations)
end

# 좌굴 하중 계수가 이보다 작으면 경고한다 (EN 1993-1-1 5.2.1: α_cr ≥ 10이면 1차 (선형) 해석으로 충분).
const BUCKLING_WARNING_FACTOR = 10.0

"""
    buckling_reason(result) -> (warning::Bool, reason::String)

λ₁ ≤ 1: 주어진 하중에서 좌굴한다. 1 < λ₁ < 10: 결함 (초기 휨)이 있으면 변위가 선형 해의 약 1/(1 − 1/λ₁)배로
커질 수 있다 (증폭 계수). λ₁ ≥ 10 또는 양의 λ가 없으면 좌굴 걱정이 없다.
"""
function buckling_reason(result::BucklingResult)
    if isempty(result.load_factors)
        return false, "이 하중 방향으로는 좌굴하지 않음 (압축이 좌굴을 부르지 않음)"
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
