# 형상을 균일한 점 격자에서 표본으로 뽑는다.
# 특징 찾기와 표본 부호 거리 함수가 같은 격자를 쓴다.

"""
    SampleGrid(lo, spacing_m, dims)

균일한 점 격자. 점 (i, j, k)의 위치는 x = lo + ((i − 1), (j − 1), (k − 1)) h다 (h = `spacing_m`).
"""
struct SampleGrid
    lo::Point3
    spacing_m::Float64
    dims::NTuple{3, Int}
    function SampleGrid(lo, spacing_m::Real, dims)
        if isnan(spacing_m) || spacing_m <= 0
            throw(ArgumentError("sample spacing must be positive, got $(spacing_m)"))
        end
        if !all(dims .>= 2)
            throw(ArgumentError("sample grid needs at least 2 points per axis, got $(dims)"))
        end
        return new(point3(lo), Float64(spacing_m), (Int(dims[1]), Int(dims[2]), Int(dims[3])))
    end
end

"""
    SampleGrid(box, spacing_m; max_points=8_000_000)

상자 `box`를 덮는 격자. 점 수가 `max_points`를 넘으면 `ArgumentError`를 던진다
(메모리를 지키기 위해서다. 간격을 키우거나 영역을 줄인다).
"""
function SampleGrid(box::BoundingBox, spacing_m::Real; max_points::Integer=8_000_000)
    extent = box_extent(box)
    dims = ntuple(axis -> max(2, ceil(Int, extent[axis] / spacing_m) + 1), 3)
    point_count = prod(big.(dims))
    if point_count > max_points
        throw(ArgumentError("sample grid would have $(point_count) points (limit $(max_points)); increase spacing $(spacing_m) m"))
    end
    return SampleGrid(box.lo, spacing_m, dims)
end

"""
    grid_point(grid, i, j, k) -> Point3

점 (i, j, k)의 위치 (m).
"""
function grid_point(grid::SampleGrid, i::Integer, j::Integer, k::Integer)
    h = grid.spacing_m
    return (grid.lo[1] + (i - 1) * h, grid.lo[2] + (j - 1) * h, grid.lo[3] + (k - 1) * h)
end

"""
    sample_signed_distance(shape, grid) -> Array{Float64, 3}

모든 격자점에서 φ(x)를 계산한다.
"""
function sample_signed_distance(shape::Shape, grid::SampleGrid)
    values = Array{Float64, 3}(undef, grid.dims)
    for k in 1:grid.dims[3]
        for j in 1:grid.dims[2]
            for i in 1:grid.dims[1]
                values[i, j, k] = signed_distance(shape, grid_point(grid, i, j, k))
            end
        end
    end
    return values
end
