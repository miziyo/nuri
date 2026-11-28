# 부품의 야코비안 도장을 구조, 고정 CSC 값 또는 빈 받개로 보낸다.

using SparseArrays: SparseMatrixCSC, sparse, nonzeros, nzrange, rowvals

struct JacobianPatternRecorder
    rows::Vector{Int}
    columns::Vector{Int}
end

mutable struct SparseJacobianWriter
    matrix::SparseMatrixCSC{Float64, Int}
    outside::Bool
end

struct NoJacobian end

@inline function add_jacobian!(sink::JacobianPatternRecorder, row, column, value)
    if row != 0 && column != 0 && value != 0
        push!(sink.rows, row)
        push!(sink.columns, column)
    end
    return nothing
end

@inline function add_jacobian!(sink::SparseJacobianWriter, row, column, value)
    if row == 0 || column == 0 || value == 0
        return nothing
    end
    matrix = sink.matrix
    rows = rowvals(matrix)
    @inbounds begin
        low = matrix.colptr[column]
        high = matrix.colptr[column + 1] - 1
        while low <= high
            middle = (low + high) >>> 1
            if rows[middle] < row
                low = middle + 1
            elseif rows[middle] > row
                high = middle - 1
            else
                nonzeros(matrix)[middle] += value
                return nothing
            end
        end
    end
    sink.outside = true
    return nothing
end

@inline add_jacobian!(::NoJacobian, row, column, value) = nothing

Base.fill!(::JacobianPatternRecorder, value) = nothing
Base.fill!(::NoJacobian, value) = nothing

function Base.fill!(sink::SparseJacobianWriter, value)
    fill!(nonzeros(sink.matrix), value)
    sink.outside = false
    return sink
end

function record_network_pattern(block, modes, residual, previous=nothing, point=nothing)
    sink = JacobianPatternRecorder(Int[], Int[])
    N = block.unknowns
    for shift in (0.0, 0.37)
        z = [1 + shift + 0.1 * sin(k) for k in 1:N]
        x = block.initial .+ 1.0 .+ shift
        u = fill(1 + shift, block.input_count)
        assemble_network!(residual, sink, block, NetworkPoint(z, x, u, 0.3 + shift), modes)
    end
    if previous !== nothing
        # 같은 모드에서 앞서 찾은 위치도 남겨 구조가 다시 줄지 않게 한다.
        for column in 1:N
            for position in nzrange(previous, column)
                push!(sink.rows, rowvals(previous)[position])
                push!(sink.columns, column)
            end
        end
        assemble_network!(residual, sink, block, point, modes)
    end
    pattern = sparse(sink.rows, sink.columns, ones(length(sink.rows)), N, N)
    fill!(nonzeros(pattern), 0.0)
    return pattern
end
