# 격자점 값으로 정의한 부호 거리 도형이다 (defeaturing 결과 등).
# 격자 안은 3선형 보간, 격자 밖은 가장 가까운 격자 면까지의 거리를 더한다.

"""
    SampledShape(grid, values[, box])

격자점의 부호 거리 값 `values` (m)로 정의한 도형. 격자 안의 φ(x)는 3선형 보간이다.
`box`는 도형을 담는 상자다 (생략하면 격자 전체).

정확도는 격자 간격 h 수준이다 (경계 위치 오차 O(h)).
"""
struct SampledShape <: Shape
    grid::SampleGrid
    values::Array{Float64, 3}
    box::BoundingBox
    function SampledShape(grid::SampleGrid, values::Array{Float64, 3}, box::BoundingBox)
        if size(values) != grid.dims
            throw(ArgumentError("sampled values size $(size(values)) does not match grid $(grid.dims)"))
        end
        return new(grid, values, box)
    end
end

SampledShape(grid::SampleGrid, values::Array{Float64, 3}) = SampledShape(grid, values, grid_box(grid))

grid_box(grid::SampleGrid) = BoundingBox(grid.lo, grid_point(grid, grid.dims[1], grid.dims[2], grid.dims[3]))

bounding_box(shape::SampledShape) = shape.box

function signed_distance(shape::SampledShape, x)
    grid = shape.grid
    point = point3(x)
    box = grid_box(grid)
    # 격자 밖의 점은 격자 면에 붙인 점의 값에 그 면까지의 거리를 더한다.
    clamped = clamp.(point, box.lo, box.hi)
    outside_m = norm3(sub3(point, clamped))
    # 3선형 보간: 칸의 시작 번호와 칸 안의 상대 위치 (0~1)
    cell = ntuple(3) do axis
        coordinate = (clamped[axis] - grid.lo[axis]) / grid.spacing_m
        clamp(floor(Int, coordinate) + 1, 1, grid.dims[axis] - 1)
    end
    fraction = ntuple(3) do axis
        (clamped[axis] - grid.lo[axis]) / grid.spacing_m - (cell[axis] - 1)
    end
    value = 0.0
    for dk in 0:1
        weight_z = dk == 1 ? fraction[3] : 1 - fraction[3]
        for dj in 0:1
            weight_y = dj == 1 ? fraction[2] : 1 - fraction[2]
            for di in 0:1
                weight_x = di == 1 ? fraction[1] : 1 - fraction[1]
                value += weight_x * weight_y * weight_z * shape.values[cell[1] + di, cell[2] + dj, cell[3] + dk]
            end
        end
    end
    return value + outside_m
end

"""
    shape_from_mask(grid, inside) -> SampledShape

안·밖 표시 `inside`로부터 부호 거리를 만든다. 경계는 안 점과 밖 점의 가운데로 본다:

- 밖 점: φ = d(안 점 집합) − h/2
- 안 점: φ = −(d(밖 점 집합) − h/2)
"""
function shape_from_mask(grid::SampleGrid, inside::AbstractArray{Bool, 3})
    h = grid.spacing_m
    distance_to_inside = distance_to_set(inside, h)
    distance_to_outside = distance_to_set(.!inside, h)
    values = Array{Float64, 3}(undef, grid.dims)
    for index in eachindex(inside)
        if inside[index]
            values[index] = -(distance_to_outside[index] - h / 2)
        else
            values[index] = distance_to_inside[index] - h / 2
        end
    end
    return SampledShape(grid, values, mask_box(grid, inside))
end

# 안 점을 모두 담는 상자를 h/2 넓히고 격자 상자 안으로 자른다. 안 점이 없으면 격자 전체.
function mask_box(grid::SampleGrid, inside::AbstractArray{Bool, 3})
    if !any(inside)
        return grid_box(grid)
    end
    lo = (Inf, Inf, Inf)
    hi = (-Inf, -Inf, -Inf)
    for index in CartesianIndices(inside)
        if inside[index]
            point = grid_point(grid, index[1], index[2], index[3])
            lo = min.(lo, point)
            hi = max.(hi, point)
        end
    end
    whole = grid_box(grid)
    half = grid.spacing_m / 2
    lo = max.(sub3(lo, (half, half, half)), whole.lo)
    hi = min.(add3(hi, (half, half, half)), whole.hi)
    return BoundingBox(lo, hi)
end
