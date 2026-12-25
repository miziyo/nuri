# 큰 희소 행렬의 고윳값 문제 A φ = λ M φ에서 가장 작은 고윳값들을 구한다 (블록 크릴로프 부분 공간, 이동 후 역행렬).
# 끝나면 행렬의 음의 피벗 수를 세어 빠뜨린 고윳값이 없는지 확인한다.

"""
    EigenPairs

- `values`: 찾은 고윳값.
- `vectors`: 고유 벡터 φ (열마다 하나, φᵀ M φ = 1. 좌굴에서는 M 대신 K₀).
- `iterations`: 부분 공간을 늘린 횟수.
"""
struct EigenPairs
    values::Vector{Float64}
    vectors::Matrix{Float64}
    iterations::Int
end

# 한 번에 늘리는 벡터 수. 고윳값이 같은 모드가 이보다 적으면 한꺼번에 찾는다 (자유 물체의 강체 모드가 6개).
const EIGEN_BLOCK_SIZE = 8

# 이웃한 고윳값의 상대 차이가 이보다 작으면 같은 묶음으로 보고, 그 사이에서는 개수를 세지 않는다.
const EIGEN_CLUSTER_GAP = 1e-4

"""
    smallest_eigenpairs(solver, stiffness, mass, wanted; shift, tolerance=1e-7, max_iterations=300) -> EigenPairs

A φ = λ M φ의 가장 작은 고윳값들. A (`stiffness`)는 대칭, M (`mass`)은 대칭이고 음이 아닌 행렬이며, 두 행렬은 같은 자리를 갖는다.
`wanted(values)`는 지금까지 찾은 고윳값 (작은 순서)을 보고 몇 개가 필요한지 돌려준다.

이동 `shift` = s > 0를 더해 A + s M을 한 번 분해하고 (A가 강체 운동을 가져도 분해된다), 고윳값이 뒤집힌 문제를 푼다:

    (A + s M)⁻¹ M φ = θ φ,   θ = 1 / (λ + s).

1. 부분 공간 V (Vᵀ M V = I)에 새 방향 (A + s M)⁻¹ M V를 이어 붙인다 (한 번에 $(EIGEN_BLOCK_SIZE)개).
2. T = Vᵀ M (A + s M)⁻¹ M V의 고윳값 분해로 θ와 φ = V z를 얻는다 (Rayleigh–Ritz).
3. 필요한 θ마다 ‖(A + s M)⁻¹ M φ − θ φ‖_M ≤ `tolerance` θ이면 멈춘다. 고윳값의 상대 오차는 약 `tolerance`²이다.
4. 부분 공간이 커지면 좋은 φ만 남기고 다시 늘린다.
5. 찾은 고윳값 바로 위의 τ에서 A − τ M의 음의 피벗 수 (τ보다 작은 고윳값의 수, Sylvester 관성 법칙)를 센다.
   찾은 수보다 많으면 새 방향을 넣고 계속한다.

A + s M에 음의 피벗이 있으면 −s보다 작은 고윳값이 있다는 뜻이므로 `DomainError`를 던진다.
"""
function smallest_eigenpairs(solver::AbstractLinearSolver, stiffness::SparseMatrixCSC, mass::SparseMatrixCSC, wanted;
                             shift::Real, tolerance::Real=1e-7, max_iterations::Integer=300)
    N = size(stiffness, 1)
    factorization = factorize_stiffness(solver, shifted_matrix(stiffness, mass, shift))
    if negative_pivot_count(factorization) > 0
        throw(DomainError(-shift, "the stiffness matrix has a negative eigenvalue"))
    end
    # 질량 행렬에는 성분끼리 섞이는 자리에 0이 많다. 곱할 때는 0을 빼고 쓴다.
    compact_mass = dropzeros(mass)
    apply_inverse(block) = solve_factored(factorization, compact_mass * block)

    start_count = 0
    function start_block()
        columns = start_count .+ (1:min(EIGEN_BLOCK_SIZE, N))
        start_count += length(columns)
        return apply_inverse(sine_vectors(N, columns))
    end

    basis = zeros(N, 0)
    mass_basis = zeros(N, 0)
    images = zeros(N, 0)
    block = start_block()
    iterations = 0
    while iterations < max_iterations
        iterations += 1
        block, mass_block = orthonormal_block(block, basis, mass_basis, compact_mass)
        # 새 방향이 없으면 부분 공간이 닫혔으므로 지금 값이 정확하다.
        closed = isempty(block)
        if !closed
            basis = hcat(basis, block)
            mass_basis = hcat(mass_basis, mass_block)
            images = hcat(images, apply_inverse(block))
        end
        projected = transpose(mass_basis) * images
        decomposition = eigen(Symmetric((projected + transpose(projected)) / 2))
        order = sortperm(decomposition.values; rev=true)
        # 0에 가까운 θ는 질량이 없는 방향의 반올림 오차다.
        order = filter(k -> decomposition.values[k] > 1e-14 * decomposition.values[order[1]], order)
        theta = decomposition.values[order]
        combination = decomposition.vectors[:, order]
        values = 1 ./ theta .- shift
        needed = min(wanted(values), length(values))
        enough = closed || length(values) > wanted(values)
        if enough && (closed || all(<=(tolerance), eigen_residuals(basis, compact_mass, images, combination, theta, needed) ./ theta[1:needed]))
            missing_count = missing_eigenvalues(solver, stiffness, mass, values, needed)
            if missing_count == 0 || (closed && size(basis, 2) >= N)
                return EigenPairs(values[1:needed], basis * combination[:, 1:needed], iterations)
            end
            block = start_block()
            continue
        end
        block = closed ? start_block() : images[:, (end - size(block, 2) + 1):end]
        kept = needed + 2 * EIGEN_BLOCK_SIZE
        if size(basis, 2) >= 2 * kept + 4 * EIGEN_BLOCK_SIZE
            block, _ = orthonormal_block(block, basis, mass_basis, compact_mass)
            basis = basis * combination[:, 1:kept]
            mass_basis = mass_basis * combination[:, 1:kept]
            images = images * combination[:, 1:kept]
        end
    end
    throw(ErrorException("eigenvalue iteration did not converge in $(max_iterations) steps"))
end

# A + s M. 두 행렬은 자리가 같다. 희소 행렬의 덧셈은 값이 0인 자리를 지우므로 값만 더한다.
function shifted_matrix(stiffness::SparseMatrixCSC, mass::SparseMatrixCSC, shift::Real)
    if stiffness.colptr != mass.colptr || rowvals(stiffness) != rowvals(mass)
        throw(ArgumentError("stiffness and mass must have the same sparsity pattern"))
    end
    return SparseMatrixCSC(size(stiffness)..., stiffness.colptr, rowvals(stiffness), nonzeros(stiffness) .+ shift .* nonzeros(mass))
end

# 블록을 V와 M-직교하게 만들고 서로도 M-직교하게 만든다. 반올림 오차 때문에 두 번 한다. V에 이미 든 방향은 버린다.
# M과의 곱 (`products`)도 같은 식으로 함께 바꾼다. 첫 번에서 많이 줄어든 벡터는 곱의 오차가 커지므로 그 뒤에 한 번만 다시 곱한다.
function orthonormal_block(block::Matrix{Float64}, basis::Matrix{Float64}, mass_basis::Matrix{Float64}, mass::SparseMatrixCSC,
                           products::Matrix{Float64}=mass * block)
    for round in 1:2
        lengths = [sqrt(max(dot(column, product), 0.0)) for (column, product) in zip(eachcol(block), eachcol(products))]
        nonzero = findall(>(0), lengths)
        scales = transpose(lengths[nonzero])
        coefficients = transpose(mass_basis) * (block[:, nonzero] ./ scales)
        block = block[:, nonzero] ./ scales .- basis * coefficients
        products = products[:, nonzero] ./ scales .- mass_basis * coefficients
        decomposition = eigen(Symmetric(transpose(block) * products))
        kept = findall(>(1e-20), decomposition.values)
        # 크기가 1이던 벡터에서 1e-10보다 적게 남은 방향은 반올림 오차다.
        combination = decomposition.vectors[:, kept] ./ transpose(sqrt.(decomposition.values[kept]))
        block = block * combination
        products = round == 1 ? mass * block : products * combination
    end
    return block, products
end

# 정해진 시작 벡터 (난수 대신 서로 다른 진동수의 사인): 재현할 수 있게 한다.
sine_vectors(N, columns) = [sin(0.7 * column * row + 0.3 * column) for row in 1:N, column in columns]

# 앞의 `needed`개 모드의 잔차 ‖(연산자) φ − θ φ‖_M. `images`는 연산자를 `basis`에 곱한 것이다.
function eigen_residuals(basis, mass, images, combination, theta, needed)
    vectors = combination[:, 1:needed]
    residual = images * vectors .- (basis * vectors) .* transpose(theta[1:needed])
    mass_residual = mass * residual
    return [sqrt(max(dot(view(residual, :, k), view(mass_residual, :, k)), 0.0)) for k in 1:needed]
end

# 찾은 고윳값 바로 위 τ보다 작은 진짜 고윳값의 수에서 찾은 수를 뺀 값. 0이면 빠뜨린 것이 없다.
function missing_eigenvalues(solver, stiffness, mass, values, needed)
    scale = abs(values[needed])
    last_position = needed
    while last_position < length(values) && values[last_position + 1] - values[last_position] <= EIGEN_CLUSTER_GAP * scale
        last_position += 1
    end
    gap = EIGEN_CLUSTER_GAP * scale
    if last_position < length(values)
        gap = min(values[last_position + 1] - values[last_position], scale)
    end
    if gap <= 0
        return 0
    end
    limit = values[last_position] + gap / 2
    return negative_pivot_count(factorize_stiffness(solver, shifted_matrix(stiffness, mass, -limit))) - last_position
end
