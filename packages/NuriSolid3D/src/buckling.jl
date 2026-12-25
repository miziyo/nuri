# 선형 좌굴 해석: 하중을 몇 배로 키우면 구조가 좌굴하는지 (좌굴 하중 계수 λ)를 구한다.
# 선형 해의 응력으로 기하 (초기 응력) 강성 K_σ를 만들고, (K₀ + λ K_σ) φ = 0의 가장 작은 양의 λ를 블록 크릴로프 부분 공간에서 찾는다.

"""
    geometric_stiffness(problem, u_linear) -> SparseMatrixCSC

선형 해의 응력 S = λ_L tr(ε) I + 2μ ε − p_T I로 (p_T는 온도 변화의 열 압력) 만든 기하 강성 (하중 1배 기준):

    K_σ[(a,i),(b,i)] = Σ_q w_q ∇N_a · S ∇N_b.

압축 응력이 있으면 K_σ는 음의 방향 강성을 더한다 (좌굴을 부른다). 벌칙 항은 넣지 않는다.
잘린 요소에서는 S를 형상 안의 평균으로 바꾼다. 줄인 적분점 (`fitted_quadrature`)은 ∇N_a ∇N_b까지만 정확해서,
S가 요소 안에서 변하면 재료가 적은 요소에서 재료의 양보다 큰 오차가 남고, 그 오차도 가짜 모드를 만든다.
형상 밖의 약한 가상 영역은 질량 행렬처럼 뺀다 (`shape_integral`). 넣으면 그곳만 좌굴하는 가짜 모드가 생긴다
(강성과 기하 강성에 같은 α가 곱해져서 α가 아무리 작아도 그 모드의 λ는 커지지 않는다).
걸린 절점을 없앤 행렬이고, 자리는 `assemble_reduced`의 강성과 같다.
"""
function geometric_stiffness(problem::SolidProblem, u_linear::AbstractVector)
    full_rules = full_element_rules(problem.mesh)
    return assemble_component_matrix(problem) do position
        element = problem.mesh.active_elements[position]
        displacement = element_displacement_matrix(u_linear, problem.element_dofs[position])
        stress_at(gradients, reference) = second_piola_stress(problem.material, strain_measure(displacement_gradient(displacement, gradients), false),
                                                              thermal_pressure_at(problem, reference_to_physical(problem.mesh, element, reference)))
        if problem.mesh.state[element] == :inside
            return stress_stiffness(stress_at, problem.rules[position])
        end
        # 부피도 같은 적분점으로 재야 평균이 맞다. `volume_fraction`은 다른 방법으로 잰 값이라 요소 부피의 1 %까지 다르다.
        volume_m3 = shape_integral(rule -> sum(rule.weights_m3), problem, full_rules, position)
        if volume_m3 <= TOUCHING_VOLUME_FRACTION * element_size(problem.mesh, element)^3
            return zeros(Q2_NODE_COUNT, Q2_NODE_COUNT)
        end
        stress_sum = shape_integral(rule -> sum(rule.weights_m3 .* stress_at.(rule.shape_gradients, rule.reference_points)), problem, full_rules, position)
        mean_stress = stress_sum ./ volume_m3
        return shape_integral(rule -> stress_stiffness((_, _) -> mean_stress, rule), problem, full_rules, position)
    end
end

# Σ_q w_q ∇N_a · S ∇N_b (한 성분, 27 × 27)
function stress_stiffness(stress_at, rule::ElementQuadrature)
    matrix = zeros(Q2_NODE_COUNT, Q2_NODE_COUNT)
    for (weight_m3, gradients, reference) in zip(rule.weights_m3, rule.shape_gradients, rule.reference_points)
        matrix .+= weight_m3 .* (gradients * stress_at(gradients, reference) * transpose(gradients))
    end
    return matrix
end

"""
    BucklingResult

- `load_factors`: 가장 작은 양의 좌굴 하중 계수 λ₁ ≤ λ₂ ≤ … (하중을 λ배하면 좌굴). `max_load_factor` 안에 없으면 빈 목록.
- `modes`: 좌굴 모드 φ (열마다 하나, 최대 성분 1로 정규화).
- `iterations`: 부분 공간을 늘린 횟수.
- `max_load_factor`: 찾은 범위의 위 끝. 이보다 큰 λ는 찾지 않는다.
"""
struct BucklingResult
    load_factors::Vector{Float64}
    modes::Matrix{Float64}
    iterations::Int
    max_load_factor::Float64
end

# 찾을 범위를 정하지 않으면, 가장 큰 |μ|의 이 비율보다 작은 양의 μ는 없는 것으로 본다
# (반대 방향 하중의 좌굴 하중보다 100배 넘게 커야 좌굴한다). 당기는 기둥에도 재료가 몇십 % 늘어나는 하중에서는 양의 λ가 촘촘히 있다.
const NEGLIGIBLE_BUCKLING_RATIO = 1e-2

"""
    linear_buckling(linear_solution; mode_count=1, max_load_factor=Inf, tolerance=1e-6, max_iterations=300,
                    solver=MultifrontalLDLT()) -> BucklingResult

좌굴 고윳값 문제 (K₀ + λ K_σ) φ = 0을 μ = 1/λ로 바꾼다:

    −K₀⁻¹ K_σ φ = μ φ.

가장 큰 양의 μ가 가장 작은 양의 λ다. K_σ는 부호가 정해지지 않으므로 K₀로 잰 안쪽곱을 쓴다 (블록 크릴로프 부분 공간):

1. 부분 공간 V (Vᵀ K₀ V = I)에 새 방향 −K₀⁻¹ K_σ V를 이어 붙인다.
2. −Vᵀ K_σ V의 고윳값 분해로 μ와 φ = V z를 얻는다 (Rayleigh–Ritz).
3. 필요한 μ마다 ‖−K₀⁻¹ K_σ φ − μ φ‖ ≤ `tolerance` μ (K₀로 잰 길이)이면 멈춘다. μ의 상대 오차는 `tolerance`보다 작다.
4. K₀ + λ K_σ의 음의 피벗 수로 더 작은 양의 λ를 빠뜨리지 않았는지 확인한다 (`missing_eigenvalues`).

`max_load_factor`가 유한하면 K₀ + λ K_σ의 음의 피벗 수로 그 안에 있는 양의 λ의 수를 먼저 센다. 없으면 되풀이하지 않고 끝낸다.
`max_load_factor`가 `Inf`이면 반대 방향 하중의 좌굴 하중의 $(round(Int, 1 / NEGLIGIBLE_BUCKLING_RATIO))배보다 큰 λ를 없는 것으로 본다.
두꺼운 부품은 재료가 크게 찌그러지는 변형률에서야 불안정해지고, 그런 모드는 λ가 촘촘해서 하나씩 구하면 아주 오래 걸린다.
"""
function linear_buckling(linear_solution::SolidSolution; mode_count::Integer=1, max_load_factor::Real=Inf, tolerance::Real=1e-6,
                         max_iterations::Integer=300, solver::AbstractLinearSolver=MultifrontalLDLT())
    if mode_count < 1
        throw(ArgumentError("mode_count must be at least 1, got $(mode_count)"))
    elseif max_load_factor <= 0
        throw(ArgumentError("max_load_factor must be positive, got $(max_load_factor)"))
    end
    problem = linear_solution.problem
    free_map = free_dof_map(problem)
    stiffness = free_stiffness(problem, zeros(dof_count(problem)), false, free_map)
    negative_geometric = geometric_stiffness(problem, linear_solution.u)
    nonzeros(negative_geometric) .*= -1
    if isfinite(max_load_factor)
        below_limit = negative_pivot_count(factorize_stiffness(solver, shifted_matrix(stiffness, negative_geometric, -max_load_factor)))
        if below_limit == 0
            return BucklingResult(Float64[], zeros(dof_count(problem), 0), 0, max_load_factor)
        end
        mode_count = min(mode_count, below_limit)
    end
    pairs = largest_positive_eigenpairs(solver, stiffness, negative_geometric, mode_count;
                                        negligible=1 / max_load_factor, tolerance=tolerance, max_iterations=max_iterations)
    modes = free_map === nothing ? pairs.vectors : free_map * pairs.vectors
    for mode in eachcol(modes)
        mode ./= maximum(abs, mode)
    end
    return BucklingResult(1 ./ pairs.values, modes, pairs.iterations, max_load_factor)
end

# B φ = μ K φ의 가장 큰 양의 μ를 많아야 `count`개 구한다 (큰 것부터). `negligible`보다 작은 μ는 없는 것으로 보고,
# 0이면 가장 큰 |μ|의 `NEGLIGIBLE_BUCKLING_RATIO`배를 쓴다. `negligible`을 주면 그보다 큰 μ가 있다는 것을 부르는 쪽이 이미 확인했다고 본다. K는 양의 정부호, B는 대칭이다. 두 행렬은 자리가 같다.
function largest_positive_eigenpairs(solver::AbstractLinearSolver, stiffness::SparseMatrixCSC, load_matrix::SparseMatrixCSC, count::Integer;
                                     negligible::Real, tolerance::Real, max_iterations::Integer)
    N = size(stiffness, 1)
    factorization = factorize_stiffness(solver, stiffness)
    compact_load = dropzeros(load_matrix)
    # K⁻¹ B V와 그것의 K배인 B V. 0이 아닌 자리가 K는 B의 아홉 배라서 K를 다시 곱하지 않는다.
    function apply_operator(block)
        products = compact_load * block
        return solve_factored(factorization, products), products
    end

    start_count = 0
    function start_block()
        columns = start_count .+ (1:min(EIGEN_BLOCK_SIZE, N))
        start_count += length(columns)
        return apply_operator(sine_vectors(N, columns))
    end

    # `limit`보다 큰 μ의 수
    count_above(limit) = negative_pivot_count(factorize_stiffness(solver, shifted_matrix(stiffness, load_matrix, -1 / limit)))

    basis, stiffness_basis, images = zeros(N, 0), zeros(N, 0), zeros(N, 0)
    block, products = start_block()
    counted = negligible > 0
    for iteration in 1:max_iterations
        block, stiffness_block = orthonormal_block(block, basis, stiffness_basis, stiffness, products)
        closed = isempty(block)
        if !closed
            basis = hcat(basis, block)
            stiffness_basis = hcat(stiffness_basis, stiffness_block)
            image, products = apply_operator(block)
            images = hcat(images, image)
        elseif isempty(basis)
            return EigenPairs(Float64[], zeros(N, 0), iteration)
        end
        projected = transpose(stiffness_basis) * images
        decomposition = eigen(Symmetric((projected + transpose(projected)) / 2))
        order = sortperm(decomposition.values; rev=true)
        values, combination = decomposition.values[order], decomposition.vectors[:, order]
        smallest = negligible > 0 ? negligible : NEGLIGIBLE_BUCKLING_RATIO * maximum(abs, values)
        # 셀 만한 μ가 아직 안 보이면 정말 없는지 음의 피벗 수로 한 번 센다.
        if values[1] <= smallest && !counted
            counted = true
            if count_above(smallest) == 0
                return EigenPairs(Float64[], zeros(N, 0), iteration)
            end
        end
        checked = min(count, length(values))
        residuals = eigen_residuals(basis, stiffness, images, combination, values, checked)
        if closed || all(k -> residuals[k] <= tolerance * max(values[k], smallest), 1:checked)
            found = findall(>(smallest), values[1:checked])
            positive = filter(>(smallest), values)
            missing_count = isempty(found) ? count_above(smallest) : missing_eigenvalues(solver, stiffness, load_matrix, 1 ./ positive, length(found))
            if missing_count == 0 || size(basis, 2) >= N
                return EigenPairs(values[found], basis * combination[:, found], iteration)
            end
            block, products = start_block()
            continue
        end
        block = images[:, (end - size(block, 2) + 1):end]
        kept = checked + 2 * EIGEN_BLOCK_SIZE
        if size(basis, 2) >= 2 * kept + 4 * EIGEN_BLOCK_SIZE
            block, products = orthonormal_block(block, basis, stiffness_basis, stiffness, products)
            basis = basis * combination[:, 1:kept]
            stiffness_basis = stiffness_basis * combination[:, 1:kept]
            images = images * combination[:, 1:kept]
        end
    end
    throw(ErrorException("buckling iteration did not converge in $(max_iterations) steps; a finite max_load_factor limits the search"))
end

# 좌굴 하중 계수가 이보다 작으면 경고한다 (EN 1993-1-1 5.2.1: α_cr ≥ 10이면 1차 (선형) 해석으로 충분).
const BUCKLING_WARNING_FACTOR = 10.0
# 정적 해석은 이보다 작은 좌굴 하중 계수만 찾는다. 이보다 크면 값이 얼마든 걱정이 없다.
const BUCKLING_SEARCH_LIMIT = 30.0

"""
    buckling_reason(result) -> (warning::Bool, reason::String)

λ₁ ≤ 1: 주어진 하중에서 좌굴한다. 1 < λ₁ < 10: 결함 (초기 휨)이 있으면 변위가 선형 해의 약 1/(1 − 1/λ₁)배로
커질 수 있다 (증폭 계수). λ₁ ≥ 10이거나 찾은 범위에 양의 λ가 없으면 좌굴 걱정이 없다.
"""
function buckling_reason(result::BucklingResult)
    if isempty(result.load_factors) && isfinite(result.max_load_factor)
        return false, "하중을 $(result.max_load_factor)배로 키워도 좌굴하지 않음: 좌굴 걱정 없음"
    elseif isempty(result.load_factors)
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
