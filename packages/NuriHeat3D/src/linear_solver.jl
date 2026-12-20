# 대칭 양의 정부호 희소 행렬 A x = b를 푸는 전처리 공액 기울기법(PCG)이다.
# 전처리는 불완전 촐레스키 분해 IC(0)이다. 순수 Julia로 직접 구현한다.

"""
    IncompleteCholesky

IC(0) 전처리 L Lᵀ ≈ A. L은 A의 아래 삼각 부분과 같은 희소 구조를 가진다 (채움 없음).
`shift`는 분해가 실패하지 않도록 대각에 더한 비율이다 (A + shift·diag(A)).
"""
struct IncompleteCholesky
    lower::SparseMatrixCSC{Float64, Int}
    shift::Float64
end

"""
    incomplete_cholesky(A) -> IncompleteCholesky

IC(0) 분해. 열 j마다
L_jj = √(a_jj − Σ_{k<j} L_jk²),  L_ij = (a_ij − Σ_{k<j} L_ik L_jk) / L_jj  (a_ij ≠ 0인 i > j만).

대각이 양수가 아니면 (잘린 칸 행렬에서 생길 수 있다) A + α·diag(A)로 α를 키워 다시 분해한다.
"""
function incomplete_cholesky(matrix::SparseMatrixCSC{Float64, Int})
    lower_pattern = tril(matrix)
    shift = 0.0
    for attempt in 1:12
        factor = try_incomplete_cholesky(lower_pattern, shift)
        if factor !== nothing
            return IncompleteCholesky(factor, shift)
        end
        shift = shift == 0.0 ? 1e-3 : 4 * shift
    end
    throw(ErrorException("incomplete Cholesky failed even with diagonal shift $(shift)"))
end

# 아래 삼각 행렬 (CSC, 열마다 행 번호가 오름차순)에서 IC(0)를 계산한다. 실패하면 nothing.
function try_incomplete_cholesky(lower_pattern::SparseMatrixCSC{Float64, Int}, shift::Float64)
    n = size(lower_pattern, 1)
    factor = copy(lower_pattern)
    column_start = factor.colptr
    row_index = factor.rowval
    values = factor.nzval
    # 대각 성분 위치
    diagonal_position = zeros(Int, n)
    for j in 1:n
        for position in column_start[j]:(column_start[j + 1] - 1)
            if row_index[position] == j
                diagonal_position[j] = position
            end
        end
        if diagonal_position[j] == 0
            return nothing
        end
        values[diagonal_position[j]] *= (1 + shift)
    end
    # 왼쪽 보기 (left-looking) 대신 오른쪽 보기 갱신: 열 j를 끝내면 그 열로 오른쪽 열들을 갱신한다.
    row_to_position = zeros(Int, n)
    for j in 1:n
        pivot = values[diagonal_position[j]]
        if pivot <= 0 || isnan(pivot)
            return nothing
        end
        pivot_root = sqrt(pivot)
        values[diagonal_position[j]] = pivot_root
        for position in (diagonal_position[j] + 1):(column_start[j + 1] - 1)
            values[position] /= pivot_root
        end
        # 열 j의 비영 성분 L_ij, L_kj (i ≥ k > j)로 a_ik -= L_ij L_kj (구조 안에 있는 것만)
        for position_k in (diagonal_position[j] + 1):(column_start[j + 1] - 1)
            k = row_index[position_k]
            value_k = values[position_k]
            for position in column_start[k]:(column_start[k + 1] - 1)
                row_to_position[row_index[position]] = position
            end
            for position_i in position_k:(column_start[j + 1] - 1)
                i = row_index[position_i]
                target = row_to_position[i]
                if target != 0
                    values[target] -= values[position_i] * value_k
                end
            end
            for position in column_start[k]:(column_start[k + 1] - 1)
                row_to_position[row_index[position]] = 0
            end
        end
    end
    return factor
end

# z = (L Lᵀ)⁻¹ r: 앞 대입 L y = r, 뒤 대입 Lᵀ z = y.
function apply_preconditioner!(z::Vector{Float64}, factor::IncompleteCholesky, residual::Vector{Float64})
    lower = factor.lower
    n = length(residual)
    copyto!(z, residual)
    # 앞 대입 (CSC 열 순서)
    for j in 1:n
        first_position = lower.colptr[j]
        z[j] /= lower.nzval[first_position]
        for position in (first_position + 1):(lower.colptr[j + 1] - 1)
            z[lower.rowval[position]] -= lower.nzval[position] * z[j]
        end
    end
    # 뒤 대입: Lᵀ의 행 j = L의 열 j
    for j in n:-1:1
        first_position = lower.colptr[j]
        total = z[j]
        for position in (first_position + 1):(lower.colptr[j + 1] - 1)
            total -= lower.nzval[position] * z[lower.rowval[position]]
        end
        z[j] = total / lower.nzval[first_position]
    end
    return z
end

"""
    LinearSolveStats

PCG 풀이 기록: 반복 수, 마지막 상대 잔차 ‖b − A x‖ / ‖b‖, 대각 이동 α.
"""
struct LinearSolveStats
    iterations::Int
    relative_residual::Float64
    shift::Float64
end

"""
    solve_spd(A, b; preconditioner=incomplete_cholesky(A), x0=zeros, tolerance=1e-10, max_iterations=10n)
        -> (x, stats)

대칭 양의 정부호 A의 A x = b를 PCG로 푼다.

    r₀ = b − A x₀,  z₀ = M⁻¹ r₀,  p₀ = z₀
    α = (rᵀz) / (pᵀ A p),  x ← x + α p,  r ← r − α A p
    β = (r_newᵀ z_new) / (rᵀ z),  p ← z_new + β p

‖r‖ ≤ tolerance · ‖b‖이면 멈춘다. 수렴하지 않으면 `ErrorException`.
"""
function solve_spd(matrix::SparseMatrixCSC{Float64, Int}, rhs::Vector{Float64};
                   preconditioner::IncompleteCholesky=incomplete_cholesky(matrix),
                   x0::Vector{Float64}=zeros(length(rhs)), tolerance::Real=1e-10,
                   max_iterations::Integer=max(100, 10 * length(rhs)))
    n = length(rhs)
    if size(matrix, 1) != n || size(matrix, 2) != n || length(x0) != n
        throw(ArgumentError("matrix $(size(matrix)), right-hand side $(n) and initial guess $(length(x0)) sizes differ"))
    end
    if !isfinite(tolerance) || tolerance <= 0 || max_iterations <= 0
        throw(ArgumentError("PCG needs a positive finite tolerance and a positive iteration limit"))
    end
    if !all(isfinite, rhs) || !all(isfinite, x0) || !all(isfinite, matrix.nzval)
        throw(ArgumentError("PCG needs finite data"))
    end
    x = copy(x0)
    rhs_norm = norm(rhs)
    if rhs_norm == 0
        return zeros(n), LinearSolveStats(0, 0.0, preconditioner.shift)
    end
    residual = rhs - matrix * x
    # 이미 수렴한 초기해에서 0 / 0인 첫 보폭을 계산하지 않는다.
    relative = norm(residual) / rhs_norm
    if relative <= tolerance
        return x, LinearSolveStats(0, relative, preconditioner.shift)
    end
    z = similar(residual)
    apply_preconditioner!(z, preconditioner, residual)
    direction = copy(z)
    rz = dot(residual, z)
    matrix_direction = similar(residual)
    for iteration in 1:max_iterations
        mul!(matrix_direction, matrix, direction)
        curvature = dot(direction, matrix_direction)
        if !isfinite(curvature) || curvature <= 0 || !isfinite(rz) || rz <= 0
            throw(ErrorException("PCG lost positive curvature at iteration $(iteration)"))
        end
        alpha = rz / curvature
        x .+= alpha .* direction
        residual .-= alpha .* matrix_direction
        relative = norm(residual) / rhs_norm
        if relative <= tolerance
            return x, LinearSolveStats(iteration, relative, preconditioner.shift)
        end
        apply_preconditioner!(z, preconditioner, residual)
        rz_new = dot(residual, z)
        beta = rz_new / rz
        rz = rz_new
        direction .= z .+ beta .* direction
    end
    relative = norm(rhs - matrix * x) / rhs_norm
    throw(ErrorException("PCG did not converge in $(max_iterations) iterations (relative residual $(relative))"))
end
