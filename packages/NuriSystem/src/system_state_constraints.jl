# 현재 블록별 제약 행렬을 전체 상태의 열에 배치한다.

mutable struct SystemStateConstraints{RHS}
    rhs::RHS
    block_rows::Vector{Union{Nothing, Matrix{Float64}}}
    matrix::Union{Nothing, Matrix{Float64}}
end

function SystemStateConstraints(rhs)
    block_rows = Vector{Union{Nothing, Matrix{Float64}}}(nothing, length(rhs.ranges))
    return SystemStateConstraints(rhs, block_rows, nothing)
end

function (constraints::SystemStateConstraints)()
    rhs = constraints.rhs
    has_constraints = false
    row_count = 0
    # 우변을 평가한 현재 작업 공간에서 제약을 읽는다. 모드가 바뀌면 이전 제약을 지운다.
    for i in eachindex(rhs.ranges)
        rows = state_constraint_rows(rhs.system.blocks[i], rhs.internal_states[i])
        if rows !== constraints.block_rows[i]
            if rows !== nothing && size(rows, 2) != length(rhs.ranges[i])
                throw(ArgumentError("state_constraint_rows must return a matrix with one column per block state"))
            end
            constraints.block_rows[i] = rows
            constraints.matrix = nothing
        end
        if rows !== nothing
            has_constraints = true
            row_count += size(rows, 1)
        end
    end
    if !has_constraints || constraints.matrix !== nothing
        return constraints.matrix
    end

    # 블록별 제약은 자기 상태 구간에만 계수를 가진다.
    matrix = zeros(row_count, last(last(rhs.ranges)))
    row_offset = 0
    for i in eachindex(rhs.ranges)
        rows = constraints.block_rows[i]
        if rows !== nothing
            columns = rhs.ranges[i]
            for column in axes(rows, 2), row in axes(rows, 1)
                matrix[row_offset + row, columns[column]] = rows[row, column]
            end
            row_offset += size(rows, 1)
        end
    end
    constraints.matrix = matrix
    return matrix
end
