# 비대칭 희소 행렬의 반복 풀이: 다시 시작하는 GMRES와 불완전 LU 분해 (채움 없음, ILU(0)).

"""
    IncompleteLU(matrix)

희소 행렬의 불완전 LU 분해. 0이 아닌 자리는 `matrix`와 같다. 대각 성분이 모두 있어야 한다.
행으로 읽기 위해 전치 행렬 (열 = 원래의 행)에 저장한다.
"""
struct IncompleteLU
    rows::SparseMatrixCSC{Float64, Int}
    diagonal::Vector{Int}
end

function IncompleteLU(matrix::SparseMatrixCSC{Float64, Int})
    rows = copy(transpose(matrix))
    count = size(rows, 1)
    start, columns, values = rows.colptr, rowvals(rows), nonzeros(rows)
    diagonal = zeros(Int, count)
    place = zeros(Int, count)      # 지금 행에서 열 → 저장 위치
    for row in 1:count
        range = start[row]:(start[row + 1] - 1)
        for entry in range
            place[columns[entry]] = entry
        end
        diagonal[row] = place[row]
        if diagonal[row] == 0
            throw(ArgumentError("row $(row) has no diagonal entry"))
        end
        for entry in range
            pivot = columns[entry]
            if pivot >= row
                break
            end
            factor = values[entry] / values[diagonal[pivot]]
            values[entry] = factor
            for other in (diagonal[pivot] + 1):(start[pivot + 1] - 1)
                target = place[columns[other]]
                if target != 0
                    values[target] -= factor * values[other]
                end
            end
        end
        if values[diagonal[row]] == 0
            throw(ArgumentError("the incomplete factorization failed at row $(row)"))
        end
        for entry in range
            place[columns[entry]] = 0
        end
    end
    return IncompleteLU(rows, diagonal)
end

# 돕는 행렬 없이 푼다.
solve_factors!(x, ::Nothing) = x

# x ← (L U)⁻¹ x
function solve_factors!(x, factors::IncompleteLU)
    start, columns, values = factors.rows.colptr, rowvals(factors.rows), nonzeros(factors.rows)
    @inbounds for row in eachindex(x)
        total = x[row]
        for entry in start[row]:(factors.diagonal[row] - 1)
            total -= values[entry] * x[columns[entry]]
        end
        x[row] = total
    end
    @inbounds for row in reverse(eachindex(x))
        total = x[row]
        for entry in (factors.diagonal[row] + 1):(start[row + 1] - 1)
            total -= values[entry] * x[columns[entry]]
        end
        x[row] = total / values[factors.diagonal[row]]
    end
    return x
end

"""
    gmres(apply!, right_side, factors; tolerance=1e-8, absolute_tolerance=0, restart=60, max_iterations=3000) -> (x, iterations, reached)

A x = b를 푼다. `apply!(result, x)`가 A x를 쓴다. `factors`는 오른쪽에 곱하는 근사 역행렬이다:
`IncompleteLU`, `nothing`, 또는 `solve_factors!(x, factors)`가 있는 값.
|b − A x|가 `tolerance` |b|나 `absolute_tolerance`보다 작으면 멈춘다.
"""
function gmres(apply!, right_side::Vector{Float64}, factors; tolerance::Real=1e-8,
               absolute_tolerance::Real=0.0, restart::Integer=60, max_iterations::Integer=3000)
    x = zeros(length(right_side))
    residual = copy(right_side)
    limit = max(tolerance * norm(right_side), absolute_tolerance)
    work = similar(x)
    iterations = 0
    while true
        size_now = norm(residual)
        if size_now <= limit
            return x, iterations, true
        elseif iterations >= max_iterations || !isfinite(size_now)
            return x, iterations, false
        end
        basis = [residual ./ size_now]
        hessenberg = zeros(restart + 1, restart)
        rotations = Tuple{Float64, Float64}[]
        target = [size_now; zeros(restart)]
        steps = 0
        for column in 1:restart
            copyto!(work, basis[column])
            next = similar(x)
            apply!(next, solve_factors!(work, factors))
            for _ in 1:2, row in 1:column
                overlap = dot(basis[row], next)
                hessenberg[row, column] += overlap
                axpy!(-overlap, basis[row], next)
            end
            hessenberg[column + 1, column] = norm(next)
            iterations += 1
            steps = column
            breakdown = hessenberg[column + 1, column] <= 1e-14 * size_now
            if !breakdown
                push!(basis, next ./ hessenberg[column + 1, column])
            end
            for (row, (cosine, sine)) in enumerate(rotations)
                upper, lower = hessenberg[row, column], hessenberg[row + 1, column]
                hessenberg[row, column] = cosine * upper + sine * lower
                hessenberg[row + 1, column] = cosine * lower - sine * upper
            end
            length_now = hypot(hessenberg[column, column], hessenberg[column + 1, column])
            cosine, sine = hessenberg[column, column] / length_now, hessenberg[column + 1, column] / length_now
            push!(rotations, (cosine, sine))
            hessenberg[column, column] = length_now
            hessenberg[column + 1, column] = 0.0
            target[column + 1] = -sine * target[column]
            target[column] *= cosine
            if abs(target[column + 1]) <= limit || breakdown || iterations >= max_iterations
                break
            end
        end
        coefficients = UpperTriangular(view(hessenberg, 1:steps, 1:steps)) \ target[1:steps]
        fill!(work, 0.0)
        for (coefficient, vector) in zip(coefficients, basis)
            axpy!(coefficient, vector, work)
        end
        x .+= solve_factors!(work, factors)
        apply!(residual, x)
        residual .= right_side .- residual
    end
end
