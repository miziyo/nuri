# Newton 행렬에 쓸 Jacobian을 C f = 0의 제약에 맞춘다.

mutable struct StateConstraintProjection
    constraints::Union{Nothing, Matrix{Float64}}
    lift::Matrix{Float64}
    product::Matrix{Float64}
    factorization::NuriCore.LUFactorization
end

function StateConstraintProjection(constraint_count, N)
    return StateConstraintProjection(nothing, zeros(N, constraint_count),
        zeros(constraint_count, N), dense_newton_system(constraint_count))
end

function prepare_constraint_projection!(work, constraint_rows)
    projection = work.constraint_projection
    if projection !== nothing && projection.constraints === constraint_rows
        return projection
    end
    constraint_count, N = size(constraint_rows)
    if constraint_count > N
        throw(ArgumentError("state_constraints rows must be linearly independent"))
    end
    if projection === nothing || size(projection.product) != size(constraint_rows)
        projection = StateConstraintProjection(constraint_count, N)
        work.constraint_projection = projection
    end
    # 분해에 실패하면 이전 행렬의 결과를 재사용하지 않는다.
    projection.constraints = nothing
    factorization = projection.factorization
    gram = factorization.coefficients
    # G = C Cᵀ를 채우고 한 번만 LU 분해한다.
    for column in axes(gram, 2), row in 1:column
        value = 0.0
        for state_index in axes(constraint_rows, 2)
            value += constraint_rows[row, state_index] * constraint_rows[column, state_index]
        end
        gram[row, column] = value
        gram[column, row] = value
    end
    if !NuriCore.try_factorize_lu!(gram, factorization.permutation, Val(false))
        throw(ArgumentError("state_constraints rows must be linearly independent"))
    end
    # G가 대칭이므로 G Hᵀ = C의 각 열을 풀어 H = Cᵀ G⁻¹를 얻는다.
    for i in axes(constraint_rows, 2)
        NuriCore.lu_solve!(view(projection.lift, i, :), factorization, view(constraint_rows, :, i))
    end
    projection.constraints = constraint_rows
    return projection
end

function project_state_constraints!(jacobian, work, problem)
    callback = problem.state_constraints
    if callback === nothing
        return nothing
    end
    constraint_rows = callback()::Union{Nothing, Matrix{Float64}}
    if constraint_rows === nothing || size(constraint_rows, 1) == 0
        return nothing
    end
    if size(constraint_rows, 2) != length(work.x)
        throw(ArgumentError("state_constraints must return a matrix with N columns"))
    end
    projection = prepare_constraint_projection!(work, constraint_rows)
    project_constraint_rows!(jacobian, constraint_rows, projection.lift, projection.product)
    return nothing
end

function project_constraint_rows!(jacobian::Matrix, constraint_rows, lift, product)
    # P = C J를 계산한 뒤, 각 원소에서 (H P)ᵢⱼ를 뺀다.
    for column in axes(jacobian, 2), constraint in axes(constraint_rows, 1)
        value = 0.0
        for row in axes(jacobian, 1)
            value += constraint_rows[constraint, row] * jacobian[row, column]
        end
        product[constraint, column] = value
    end
    for column in axes(jacobian, 2), row in axes(jacobian, 1)
        jacobian[row, column] -= constraint_projection_entry(lift, product, row, column)
    end
    return nothing
end

function project_constraint_rows!(jacobian::ColoredJacobian, constraint_rows, lift, product)
    matrix = jacobian.matrix
    rows = rowvals(matrix)
    values = nonzeros(matrix)
    # P = C J는 희소 구조에 저장된 J의 원소만으로 계산한다.
    fill!(product, 0.0)
    for column in axes(matrix, 2)
        for index in nzrange(matrix, column), constraint in axes(constraint_rows, 1)
            product[constraint, column] += constraint_rows[constraint, rows[index]] * values[index]
        end
    end
    # 연결된 회로망의 상태 행은 같은 열 집합을 가지므로 H P도 그 구조 안에 든다.
    # 희소 구조를 보존하도록 저장된 원소에만 J ← J − H P를 적용한다.
    for column in axes(matrix, 2)
        for index in nzrange(matrix, column)
            values[index] -= constraint_projection_entry(lift, product, rows[index], column)
        end
    end
    return nothing
end

function constraint_projection_entry(lift, product, row, column)
    value = 0.0
    for constraint in axes(product, 1)
        value += lift[row, constraint] * product[constraint, column]
    end
    return value
end
