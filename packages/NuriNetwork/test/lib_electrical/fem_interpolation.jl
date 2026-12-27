# 전체 미분 배열을 만드는 기존 방식과 각 셀의 끝을 따라 계산하는 방식을 대조한다.
module FEMInterpolationTests

using Test
using NuriNetwork
import NuriNetwork: FEMTable, ee_makima_slopes, fem_axis_stencil, fem_line_value, fem_hermite_weights

# 배열 values의 d번 축을 따라 수정 Akima 마디 기울기를 구한다.
function reference_derivatives(values, coordinates, d)
    result = similar(values)
    count = size(values, d)
    other = [axes(values, k) for k in 1:ndims(values) if k != d]
    for index in Iterators.product(other...)
        before = index[1:(d - 1)]
        after = index[d:end]
        line = [values[before..., j, after...] for j in 1:count]
        slopes = ee_makima_slopes(coordinates, line)
        for j in 1:count
            result[before..., j, after...] = slopes[j]
        end
    end
    return result
end

# 빠른 계산과 독립적으로 각 미분 조합마다 전체 표를 다시 미분한 뒤 모서리에서 읽는다.
function reference_interpolate(table::FEMTable, point)
    dimensions = length(table.axes)
    stencils = [fem_axis_stencil(table, d, point[d]) for d in 1:dimensions]
    block = table.values[(stencil[1] for stencil in stencils)...]
    if !table.smooth
        for d in 1:dimensions
            _, coordinates, position, cell = stencils[d]
            width = size(block, 1)
            rest = size(block)[2:end]
            flat = reshape(block, width, :)
            reduced = [fem_line_value(coordinates, view(flat, :, column), position, cell, false)
                       for column in axes(flat, 2)]
            block = isempty(rest) ? reduced : reshape(reduced, rest)
        end
        return block[1]
    end
    weights = [fem_hermite_weights(stencils[d][2], stencils[d][3], stencils[d][4]) for d in 1:dimensions]
    total = 0.0
    for subset in 0:(2^dimensions - 1)
        # subset의 비트 d가 켜지면 d축 미분을 쓴다.
        derivative = block
        for d in 1:dimensions
            if (subset >> (d - 1)) & 1 == 1
                derivative = reference_derivatives(derivative, stencils[d][2], d)
            end
        end
        for corner in 0:(2^dimensions - 1)
            weight = 1.0
            index = Int[]
            for d in 1:dimensions
                upper = (corner >> (d - 1)) & 1
                slope = (subset >> (d - 1)) & 1
                push!(index, stencils[d][4] + upper)
                weight *= weights[d][1 + upper + 2slope]
            end
            if weight != 0
                total += weight * derivative[index...]
            end
        end
    end
    return total
end

# 간격이 일정하지 않고, 오르거나 내리는 구간이 섞인 합성 표.
function sample_grid(shape, periodic)
    grid = [cumsum([0.12 * i + 0.05 * n^2 for n in 1:count]) for (i, count) in enumerate(shape)]
    data = Array{Float64}(undef, shape)
    for idx in CartesianIndices(data)
        positions = collect(Tuple(idx))
        for i in eachindex(positions)
            if periodic && positions[i] == shape[i]
                positions[i] = 1
            end
        end
        data[idx] = sin(sum((1:length(positions)) .* positions)) + 0.1 * prod(positions)
    end
    return grid, data
end

function compare_interpolation(shape, periodic, extrapolation, method)
    grid, data = sample_grid(shape, periodic)
    flags = fill(periodic, length(shape))
    table = FEMTable(grid, data; periodic=flags, extrapolation, method)
    count = (30, 30, 14, 4)[length(shape)]
    points = [first.(grid), last.(grid)]
    for k in 1:count
        point = [first(axis) + (last(axis) - first(axis)) * (sin(k * i + 0.03k) * 0.87 + 0.51)
            for (i, axis) in enumerate(grid)]
        push!(points, point)
    end
    for point in points
        expected = reference_interpolate(table, point)
        @test isequal(NuriNetwork.fem_interpolate(table, point), expected)
    end
end

@testset "수정 Akima 보간의 양 끝 기울기와 교차 미분" begin
    for count in 2:9
        for data in (collect(1.0:count), fill(2.0, count), [sin(i * 1.7) for i in 1:count])
            axis = [0.1i + i^2 for i in 1:count]
            slopes = ee_makima_slopes(axis, data)
            for cell in 1:(count - 1)
                expected = (data[cell], data[cell+1], slopes[cell], slopes[cell+1])
                @test isequal(NuriNetwork.fem_cell_endpoints(data, axis, cell), expected)
            end
        end
    end
    for shape in ((2,), (3,), (11,), (4, 3), (9, 10), (5, 5, 31), (4, 2, 6), (2, 3, 4, 5))
        for periodic in (true, false), extrapolation in (:clamp, :linear), method in (:linear, :smooth)
            compare_interpolation(shape, periodic, extrapolation, method)
        end
    end
end

end
