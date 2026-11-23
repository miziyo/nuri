# 야코비안 구조에 따라 Newton 행렬을 조립하고 풀기 위한 저장소를 만든다.

import NuriCore
using SparseArrays: nzrange, rowvals, nonzeros

struct ColoredJacobian
    matrix::SparseMatrixCSC{Float64, Int}
    differences::NuriCore.ColoredDifferenceWork
    column_pointers::Vector{Int}
    rows::Vector{Int}
end

struct BandedNewtonSystem
    factorization::NuriCore.BandedLUFactorization
    permutation::Vector{Int}
    band_indices::Vector{Int}
    permuted_rhs::Vector{Float64}
    permuted_solution::Vector{Float64}
end

function dense_newton_system(N)
    return NuriCore.LUFactorization(zeros(N, N), Vector{Int}(undef, N))
end

function newton_storage(::Nothing, N, jacobian_callback)
    return zeros(N, N), dense_newton_system(N)
end

function jacobian_with_diagonal(pattern, N)
    # 행 번호의 정렬을 유지하면서 빠진 대각을 삽입한다. 저장된 0도 보존한다.
    pointers = Vector{Int}(undef, N + 1)
    rows = Int[]
    sizehint!(rows, length(rowvals(pattern)) + N)
    for column in 1:N
        pointers[column] = length(rows) + 1
        diagonal_pending = true
        for index in nzrange(pattern, column)
            row = rowvals(pattern)[index]
            if diagonal_pending && row >= column
                if row > column
                    push!(rows, column)
                end
                diagonal_pending = false
            end
            push!(rows, row)
        end
        if diagonal_pending
            push!(rows, column)
        end
    end
    pointers[N + 1] = length(rows) + 1
    return SparseMatrixCSC(N, N, pointers, rows, zeros(length(rows)))
end

function newton_storage(pattern::SparseMatrixCSC, N, jacobian_callback)
    matrix = jacobian_with_diagonal(pattern, N)
    permutation = NuriCore.reverse_cuthill_mckee(matrix)
    kl, ku = NuriCore.matrix_bandwidths(matrix, permutation)
    colors = NuriCore.column_coloring(matrix)
    workspace = NuriCore.ColoredDifferenceWork(matrix, colors)
    # 해석 야코비안 콜백이 구조를 바꿨는지 검사할 때 원본 인덱스를 사용한다.
    pointers = isnothing(jacobian_callback) ? Int[] : copy(matrix.colptr)
    rows = isnothing(jacobian_callback) ? Int[] : copy(rowvals(matrix))
    jacobian = ColoredJacobian(matrix, workspace, pointers, rows)
    if 2 * kl + ku + 1 >= N
        return jacobian, dense_newton_system(N)
    end
    factorization = NuriCore.banded_lu_workspace(N, kl, ku)
    positions = NuriCore.permutation_positions(permutation, N)
    band_indices = Vector{Int}(undef, length(rowvals(matrix)))
    band_height = size(factorization.coefficients, 1)
    diagonal = kl + ku + 1
    # 희소 J의 저장 순서를 띠 저장소의 선형 인덱스에 한 번 대응시킨다.
    for column in 1:N
        new_column = positions[column]
        for index in nzrange(matrix, column)
            new_row = positions[rowvals(matrix)[index]]
            band_row = diagonal + new_row - new_column
            band_indices[index] = (new_column - 1) * band_height + band_row
        end
    end
    return jacobian, BandedNewtonSystem(factorization, permutation, band_indices, zeros(N), zeros(N))
end

function assemble_newton_matrix!(factorization::NuriCore.LUFactorization,
        jacobian::Matrix, leading, step_s)
    matrix = factorization.coefficients
    # M = a₀ I − h J를 LU 작업 행렬에 직접 조립한다.
    for column in axes(matrix, 2)
        for row in axes(matrix, 1)
            matrix[row, column] = -step_s * jacobian[row, column]
        end
        matrix[column, column] += leading
    end
    return nothing
end

function assemble_newton_matrix!(factorization::NuriCore.LUFactorization,
        jacobian::ColoredJacobian, leading, step_s)
    matrix = factorization.coefficients
    fill!(matrix, 0.0)
    for column in axes(matrix, 2)
        for index in nzrange(jacobian.matrix, column)
            row = rowvals(jacobian.matrix)[index]
            matrix[row, column] = -step_s * nonzeros(jacobian.matrix)[index]
        end
        matrix[column, column] += leading
    end
    return nothing
end

function assemble_newton_matrix!(system::BandedNewtonSystem, jacobian::ColoredJacobian,
        leading, step_s)
    factorization = system.factorization
    band = factorization.coefficients
    fill!(band, 0.0)
    values = nonzeros(jacobian.matrix)
    for index in eachindex(values)
        band[system.band_indices[index]] = -step_s * values[index]
    end
    diagonal = factorization.lower_bandwidth + factorization.upper_bandwidth + 1
    for column in axes(band, 2)
        band[diagonal, column] += leading
    end
    return nothing
end

factor_newton!(system::NuriCore.LUFactorization) = NuriCore.factorize_lu!(system)
factor_newton!(system::BandedNewtonSystem) = NuriCore.factorize_banded_lu!(system.factorization)

function solve_newton!(solution, system::NuriCore.LUFactorization, residual)
    return NuriCore.lu_solve!(solution, system, residual)
end

function solve_newton!(solution, system::BandedNewtonSystem, residual)
    # 우변을 RCM 번호로 옮기고, 수정량을 원래 상태 번호로 되돌린다.
    for i in eachindex(system.permutation)
        system.permuted_rhs[i] = residual[system.permutation[i]]
    end
    NuriCore.banded_lu_solve!(system.permuted_solution, system.factorization, system.permuted_rhs)
    for i in eachindex(system.permutation)
        solution[system.permutation[i]] = system.permuted_solution[i]
    end
    return solution
end
