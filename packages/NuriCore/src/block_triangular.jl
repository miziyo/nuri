# 희소 구조의 매칭, 강연결 성분, 블록별 수치 분해를 계산한다.

"""
    maximum_matching(pattern::SparseMatrixCSC) -> Vector{Int}

저장 위치 (r,c)를 간선으로 보고, 각 열 c에 서로 다른 행을 최대한 많이
배정한다. column_match[c] = r이고 짝 없는 열에는 0을 놓는다.
"""
function maximum_matching(pattern::SparseMatrixCSC)
    N = square_pattern_size(pattern)
    rows = rowvals(pattern)
    row_match = zeros(Int, N)
    column_match = zeros(Int, N)
    for column in 1:N
        for position in nzrange(pattern, column)
            row = rows[position]
            if row_match[row] == 0
                row_match[row] = column
                column_match[column] = row
                break
            end
        end
    end
    visited = zeros(Int, N)
    columns = Int[]
    positions = Int[]
    path_rows = Int[]
    for root in 1:N
        if column_match[root] == 0
            augment_matching!(column_match, row_match, pattern, root, visited,
                columns, positions, path_rows)
        end
    end
    return column_match
end

function augment_matching!(column_match, row_match, pattern, root, visited, columns, positions, path_rows)
    empty!(columns)
    empty!(positions)
    empty!(path_rows)
    push!(columns, root)
    push!(positions, pattern.colptr[root])
    rows = rowvals(pattern)
    while !isempty(columns)
        column = last(columns)
        position = last(positions)
        if position == pattern.colptr[column + 1]
            # 막힌 열과 그 열로 들어온 행을 경로에서 뺀다.
            pop!(columns)
            pop!(positions)
            if !isempty(path_rows)
                pop!(path_rows)
            end
            continue
        end
        positions[end] += 1
        row = rows[position]
        if visited[row] == root
            continue
        end
        visited[row] = root
        push!(path_rows, row)
        next_column = row_match[row]
        if next_column == 0
            # 빈 행에 닿으면 경로의 모든 열을 다음 행에 재배정한다.
            for i in eachindex(columns)
                column_match[columns[i]] = path_rows[i]
                row_match[path_rows[i]] = columns[i]
            end
            return nothing
        end
        push!(columns, next_column)
        push!(positions, pattern.colptr[next_column])
    end
    return nothing
end

"""
    block_triangular_form(pattern::SparseMatrixCSC)

열과 짝 행의 목록 column_match, 풀이 순서의 열 블록 목록을 반환한다.
블록 b의 짝 행이 읽는 열은 블록 b 또는 앞선 블록에 있다(A_bc = 0, c > b).
완전 매칭이 없으면 구조 계수를 담은 오류를 던진다.
"""
function block_triangular_form(pattern::SparseMatrixCSC)
    column_match = maximum_matching(pattern)
    N = length(column_match)
    rank = count(!iszero, column_match)
    if rank < N
        throw(ArgumentError("structurally singular matrix: structural rank $rank of $N"))
    end
    return column_match, triangular_components(copy(transpose(pattern)), column_match)
end

function triangular_components(row_pattern, column_match)
    N = length(column_match)
    order = zeros(Int, N)
    low = zeros(Int, N)
    on_stack = falses(N)
    active = Int[]
    columns = Int[]
    positions = Int[]
    blocks = Vector{Int}[]
    neighbors = rowvals(row_pattern)
    counter = 0
    for root in 1:N
        if order[root] != 0
            continue
        end
        counter += 1
        visit_triangular_column!(root, counter, row_pattern, column_match, order, low,
            on_stack, active, columns, positions)
        while !isempty(columns)
            column = last(columns)
            position = last(positions)
            if position < row_pattern.colptr[column_match[column] + 1]
                positions[end] += 1
                neighbor = neighbors[position]
                if order[neighbor] == 0
                    counter += 1
                    visit_triangular_column!(neighbor, counter, row_pattern, column_match,
                        order, low, on_stack, active, columns, positions)
                elseif on_stack[neighbor]
                    low[column] = min(low[column], order[neighbor])
                end
                continue
            end

            # 하위 탐색이 끝났으므로 부모에게 도달 번호를 전파한다.
            pop!(columns)
            pop!(positions)
            if !isempty(columns)
                parent = last(columns)
                low[parent] = min(low[parent], low[column])
            end
            if low[column] == order[column]
                members = Int[]
                while true
                    member = pop!(active)
                    on_stack[member] = false
                    push!(members, member)
                    if member == column
                        break
                    end
                end
                push!(blocks, members)
            end
        end
    end
    return blocks
end

function visit_triangular_column!(column, counter, pattern, column_match, order, low,
        on_stack, active, columns, positions)
    order[column] = counter
    low[column] = counter
    on_stack[column] = true
    push!(active, column)
    push!(columns, column)
    push!(positions, pattern.colptr[column_match[column]])
    return nothing
end

struct CoupledBlockLU
    columns::Vector{Int}
    rows::Vector{Int}
    factorization::Union{LUFactorization, BandedLUFactorization}
    diagonal_row::Int
    source_positions::Vector{Int}
    target_positions::Vector{Int}
    rhs::Vector{Float64}
    solution::Vector{Float64}
    # 피벗 검사에 쓰는 열마다의 최대 |a_ij| (분해할 때마다 다시 채운다).
    column_scale::Vector{Float64}
end

"""
    BlockTriangularLU(pattern::SparseMatrixCSC; banded_minimum_size=64)

A_bc = 0 (c > b)가 되는 순서를 정하고 각 A_bb의 분해 저장소를 준비한다.
스칼라 블록은 피벗을 저장하며, 큰 블록은 RCM 순서에서 띠 저장 높이가
블록 크기의 절반보다 작으면 띠 LU를 쓴다. 나머지는 조밀 LU를 쓴다.
"""
struct BlockTriangularLU
    column_match::Vector{Int}
    blocks::Vector{Vector{Int}}
    colptr::Vector{Int}
    rowval::Vector{Int}
    execution::Vector{Int}
    scalar_positions::Vector{Int}
    scalar_pivots::Vector{Float64}
    coupled_blocks::Vector{CoupledBlockLU}
    lower_colptr::Vector{Int}
    lower_rows::Vector{Int}
    lower_positions::Vector{Int}
    lower_values::Vector{Float64}
    residual::Vector{Float64}
end

function BlockTriangularLU(pattern::SparseMatrixCSC; banded_minimum_size=64)
    column_match, blocks = block_triangular_form(pattern)
    N = length(column_match)
    execution = Int[]
    scalar_positions = zeros(Int, N)
    coupled_blocks = CoupledBlockLU[]
    row_block = zeros(Int, N)
    column_block = zeros(Int, N)
    for (number, columns) in enumerate(blocks)
        for column in columns
            column_block[column] = number
            row_block[column_match[column]] = number
        end
        if length(columns) == 1
            push!(execution, only(columns))
        else
            push!(coupled_blocks, prepare_coupled_block(pattern, column_match, columns, banded_minimum_size))
            push!(execution, -length(coupled_blocks))
        end
    end

    # 블록 사이에서 빼야 할 항만 열마다 따로 보관한다.
    lower_colptr = Int[1]
    lower_rows = Int[]
    lower_positions = Int[]
    rows = rowvals(pattern)
    for column in 1:N
        for position in nzrange(pattern, column)
            row = rows[position]
            if row_block[row] > column_block[column]
                push!(lower_rows, row)
                push!(lower_positions, position)
            elseif row == column_match[column]
                scalar_positions[column] = position
            end
        end
        push!(lower_colptr, length(lower_rows) + 1)
    end
    return BlockTriangularLU(column_match, blocks, copy(pattern.colptr), copy(rows), execution,
        scalar_positions, zeros(N), coupled_blocks, lower_colptr, lower_rows, lower_positions,
        zeros(length(lower_rows)), zeros(N))
end

function prepare_coupled_block(pattern, column_match, columns, minimum_size)
    rows = column_match[columns]
    count = length(columns)
    subpattern = pattern[rows, columns]
    if count >= minimum_size
        permutation = reverse_cuthill_mckee(subpattern)
        lower, upper = matrix_bandwidths(subpattern, permutation)
        if 2 * (2 * lower + upper + 1) < count
            columns = columns[permutation]
            rows = rows[permutation]
            factorization = banded_lu_workspace(count, lower, upper)
            return coupled_storage(pattern, columns, rows, factorization, lower + upper + 1)
        end
    end
    factorization = LUFactorization(zeros(count, count), zeros(Int, count))
    return coupled_storage(pattern, columns, rows, factorization, 0)
end

function coupled_storage(pattern, columns, rows, factorization, diagonal_row)
    source_positions = Int[]
    target_positions = Int[]
    local_rows = Dict(row => i for (i, row) in enumerate(rows))
    height = size(factorization.coefficients, 1)
    for (local_column, column) in enumerate(columns)
        for position in nzrange(pattern, column)
            local_row = get(local_rows, rowvals(pattern)[position], 0)
            if local_row == 0
                continue
            end
            storage_row = local_row
            if diagonal_row != 0
                storage_row += diagonal_row - local_column
            end
            push!(source_positions, position)
            push!(target_positions, storage_row + (local_column - 1) * height)
        end
    end
    return CoupledBlockLU(columns, rows, factorization, diagonal_row, source_positions,
        target_positions, zeros(length(rows)), zeros(length(rows)), zeros(length(rows)))
end

"""
    factorize_block_triangular!(factorization, matrix; pivot_tolerance=1e-12) -> Bool

같은 CSC 구조에서 값을 모아 각 대각 블록을 분해한다.
피벗이 0이거나 |U_kk| ≤ pivot_tolerance · max_i |(A_bb)_ik|이면 false를 반환한다.
기준은 피벗이 있는 열 k의 최대값이다. 행 교환 LU에서 U_kk는 열 k의 크기에 비례하므로,
값이 작은 열 (예: 정지 유체에서 전도 계수만 남은 열)이 블록 전체 최대값 때문에 특이로 판정되지 않는다.
"""
function factorize_block_triangular!(factorization::BlockTriangularLU, matrix::SparseMatrixCSC;
        pivot_tolerance=1e-12)
    if size(matrix) != (length(factorization.column_match), length(factorization.column_match)) ||
            matrix.colptr != factorization.colptr || rowvals(matrix) != factorization.rowval
        throw(ArgumentError("matrix structure does not match the block triangular factorization"))
    end
    values = nonzeros(matrix)
    for entry in factorization.execution
        if entry > 0
            @inbounds pivot = values[factorization.scalar_positions[entry]]
            if !isfinite(pivot) || abs(pivot) <= pivot_tolerance * abs(pivot)
                return false
            end
            @inbounds factorization.scalar_pivots[entry] = pivot
        elseif !factorize_coupled_block!(factorization.coupled_blocks[-entry], values, pivot_tolerance)
            return false
        end
    end
    @inbounds for i in eachindex(factorization.lower_positions)
        value = values[factorization.lower_positions[i]]
        if !isfinite(value)
            return false
        end
        factorization.lower_values[i] = value
    end
    return true
end

function factorize_coupled_block!(block, values, pivot_tolerance)
    factorization = block.factorization
    coefficients = factorization.coefficients
    fill!(coefficients, 0.0)
    column_scale = block.column_scale
    fill!(column_scale, 0.0)
    height = size(coefficients, 1)
    @inbounds for i in eachindex(block.source_positions)
        value = values[block.source_positions[i]]
        if !isfinite(value)
            return false
        end
        target = block.target_positions[i]
        coefficients[target] = value
        # 저장 위치 (열 우선)에서 블록 안 열 번호를 구한다. 띠 저장도 열은 그대로다.
        local_column = div(target - 1, height) + 1
        column_scale[local_column] = max(column_scale[local_column], abs(value))
    end
    if factorization isa LUFactorization
        if !try_factorize_lu!(coefficients, factorization.permutation, Val(false))
            return false
        end
    elseif !try_factorize_banded_lu!(factorization, Val(false))
        return false
    end
    for i in eachindex(block.rows)
        row = block.diagonal_row == 0 ? i : block.diagonal_row
        pivot = coefficients[row, i]
        if !isfinite(pivot) || abs(pivot) <= pivot_tolerance * column_scale[i]
            return false
        end
    end
    return true
end

"""
    block_triangular_solve!(solution, factorization, right_hand_side)

별개 배열 solution에 A x = b의 해를 쓴다. 블록을 순서대로 방문하여
x_b = A_bb⁻¹(b_b − Σ_{c<b} A_bc x_c)를 계산한다.
"""
function block_triangular_solve!(solution, factorization::BlockTriangularLU, right_hand_side)
    N = length(factorization.column_match)
    if length(solution) != N || length(right_hand_side) != N
        throw(ArgumentError("solution and right-hand side lengths must match A"))
    end
    if solution === right_hand_side
        throw(ArgumentError("solution and right-hand side must be different arrays"))
    end
    residual = factorization.residual
    copyto!(residual, right_hand_side)
    @inbounds for entry in factorization.execution
        if entry > 0
            value = residual[factorization.column_match[entry]] / factorization.scalar_pivots[entry]
            solution[entry] = value
            subtract_block_column!(factorization, residual, entry, value)
        else
            solve_coupled_block!(solution, residual, factorization, factorization.coupled_blocks[-entry])
        end
    end
    return solution
end

@inline function subtract_block_column!(factorization, residual, column, value)
    @inbounds for position in factorization.lower_colptr[column]:(factorization.lower_colptr[column + 1] - 1)
        residual[factorization.lower_rows[position]] -= factorization.lower_values[position] * value
    end
    return nothing
end

function solve_coupled_block!(solution, residual, factorization, block)
    for i in eachindex(block.rows)
        block.rhs[i] = residual[block.rows[i]]
    end
    local_factorization = block.factorization
    if local_factorization isa LUFactorization
        lu_solve!(block.solution, local_factorization, block.rhs)
    else
        banded_lu_solve!(block.solution, local_factorization, block.rhs)
    end
    for i in eachindex(block.columns)
        column = block.columns[i]
        value = block.solution[i]
        solution[column] = value
        subtract_block_column!(factorization, residual, column, value)
    end
    return nothing
end
