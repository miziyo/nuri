# 대칭 희소 행렬의 스카이라인 (프로파일) LDLᵀ 분해이다.
# 번호를 역 Cuthill–McKee 순서로 바꿔 프로파일을 줄인 뒤, 열마다 위 삼각 부분을 저장해 분해한다.

"""
    AbstractLinearSolver

강성 방정식 K u = f의 풀이 방법. `factorize_stiffness(solver, K)`가 분해를 만들고
`solve_factored(factorization, f)`가 u를 돌려준다. 새 방법은 이 두 함수를 정의한다.
"""
abstract type AbstractLinearSolver end

"""
    SkylineLDLT()

스카이라인 LDLᵀ 직접 풀이. 열 j의 첫 비영 행을 f_j라 하면 열 j는 행 f_j..j만 저장한다.
분해 (Bathe의 능동 열 방법):

    g_ij = a_ij − Σ_{k = max(f_i, f_j)}^{i−1} l_ki g_kj    (f_j ≤ i < j)
    l_ij = g_ij / d_i
    d_j = a_jj − Σ_{i = f_j}^{j−1} l_ij g_ij

피벗을 바꾸지 않으므로 대칭 양의 정부호 (또는 정칙이고 비슷한) 행렬에 쓴다.
"""
struct SkylineLDLT <: AbstractLinearSolver end

"""
    SkylineFactorization

`permutation[k]` = 새 번호 k의 원래 번호. 열 j의 저장 값은 `values[column_start[j]:column_start[j+1]-1]`이고
행 `first_row[j]`부터 대각까지 차례로 놓인다. 분해 뒤 대각 위치에는 d_j, 나머지에는 l_ij가 있다.
"""
struct SkylineFactorization
    permutation::Vector{Int}
    first_row::Vector{Int}
    column_start::Vector{Int}
    values::Vector{Float64}
end

"""
    factorize_stiffness(solver, K) -> 분해
    factorize_stiffness(solver, K, plan) -> 분해

`K`는 대칭 희소 행렬 (SparseMatrixCSC)이다. 0이 아닌 자리가 같은 행렬을 여러 번 분해하면
`plan = elimination_plan(solver, K)`를 한 번 만들어 함께 쓴다. 소거 순서를 다시 찾지 않는다.
"""
factorize_stiffness(solver::AbstractLinearSolver, stiffness::SparseMatrixCSC, ::Nothing) = factorize_stiffness(solver, stiffness)

# 미리 정할 것이 없는 풀이기는 `nothing`을 쓴다.
elimination_plan(::AbstractLinearSolver, ::SparseMatrixCSC) = nothing

function factorize_stiffness(::SkylineLDLT, stiffness::SparseMatrixCSC)
    N = size(stiffness, 1)
    if size(stiffness, 2) != N
        throw(ArgumentError("stiffness matrix must be square"))
    end
    permutation = NuriCore.reverse_cuthill_mckee(stiffness)
    new_number = zeros(Int, N)
    for (new_index, old_index) in enumerate(permutation)
        new_number[old_index] = new_index
    end

    # 1. 프로파일: 새 번호로 열 j의 가장 작은 행 번호.
    first_row = collect(1:N)
    rows = rowvals(stiffness)
    for old_column in 1:N
        column = new_number[old_column]
        for entry in nzrange(stiffness, old_column)
            row = new_number[rows[entry]]
            if row < column
                first_row[column] = min(first_row[column], row)
            end
        end
    end
    column_start = Vector{Int}(undef, N + 1)
    column_start[1] = 1
    for column in 1:N
        column_start[column + 1] = column_start[column] + (column - first_row[column] + 1)
    end

    # 2. 위 삼각 값을 프로파일 배열에 옮긴다.
    values = zeros(column_start[N + 1] - 1)
    matrix_values = nonzeros(stiffness)
    for old_column in 1:N
        column = new_number[old_column]
        for entry in nzrange(stiffness, old_column)
            row = new_number[rows[entry]]
            if row <= column
                values[column_start[column] + row - first_row[column]] += matrix_values[entry]
            end
        end
    end

    # 3. 능동 열 LDLᵀ 분해.
    for column in 1:N
        column_first = first_row[column]
        column_offset = column_start[column] - column_first
        # g_ij: 위 삼각 값을 앞 열들로 고친다.
        for row in (column_first + 1):(column - 1)
            row_first = first_row[row]
            row_offset = column_start[row] - row_first
            shared_first = max(row_first, column_first)
            correction = 0.0
            for k in shared_first:(row - 1)
                correction += values[row_offset + k] * values[column_offset + k]
            end
            values[column_offset + row] -= correction
        end
        # l_ij = g_ij / d_i, d_j = a_jj − Σ l_ij g_ij.
        diagonal = values[column_offset + column]
        for row in column_first:(column - 1)
            g_value = values[column_offset + row]
            l_value = g_value / values[column_start[row + 1] - 1]
            diagonal -= l_value * g_value
            values[column_offset + row] = l_value
        end
        if diagonal == 0 || !isfinite(diagonal)
            throw(ArgumentError("stiffness matrix is singular at equation $(permutation[column]): check supports (rigid body motion)"))
        end
        values[column_offset + column] = diagonal
    end
    return SkylineFactorization(permutation, first_row, column_start, values)
end

"""
    solve_factored(factorization, f) -> u

L z = P f (앞으로 대입), D y = z, Lᵀ x = y (뒤로 대입), u = Pᵀ x.
"""
function solve_factored(factorization::SkylineFactorization, rhs::AbstractVector)
    permutation = factorization.permutation
    first_row = factorization.first_row
    column_start = factorization.column_start
    values = factorization.values
    N = length(permutation)
    x = Vector{Float64}(undef, N)
    for new_index in 1:N
        x[new_index] = rhs[permutation[new_index]]
    end
    # 앞으로 대입: z_j = b_j − Σ_i l_ij z_i.
    for column in 1:N
        column_offset = column_start[column] - first_row[column]
        total = 0.0
        for row in first_row[column]:(column - 1)
            total += values[column_offset + row] * x[row]
        end
        x[column] -= total
    end
    # 대각: y_j = z_j / d_j.
    for column in 1:N
        x[column] /= values[column_start[column + 1] - 1]
    end
    # 뒤로 대입: x_i = y_i − Σ_j l_ij x_j (열 j를 뒤에서부터 흩뿌린다).
    for column in N:-1:1
        column_offset = column_start[column] - first_row[column]
        for row in first_row[column]:(column - 1)
            x[row] -= values[column_offset + row] * x[column]
        end
    end
    u = Vector{Float64}(undef, N)
    for new_index in 1:N
        u[permutation[new_index]] = x[new_index]
    end
    return u
end

# 열마다 따로 푼다.
solve_factored(factorization::SkylineFactorization, rhs::AbstractMatrix) =
    reduce(hcat, [solve_factored(factorization, column) for column in eachcol(rhs)])

"""
    negative_pivot_count(factorization) -> Int

D의 음수 대각 수 (Sylvester 관성 법칙: 행렬의 음의 고윳값 수). 접선 강성이 양의 정부호를 잃으면
(좌굴, 뜀 좌굴) 1 이상이 된다.
"""
function negative_pivot_count(factorization::SkylineFactorization)
    count_negative = 0
    for column in eachindex(factorization.permutation)
        if factorization.values[factorization.column_start[column + 1] - 1] < 0
            count_negative += 1
        end
    end
    return count_negative
end
