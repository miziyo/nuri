# 균일한 엇갈림 (MAC) 직교 격자이다.
# 압력은 칸 중심, 속도 성분 d는 칸의 d 방향 아래 면 중심에 둔다 (Harlow·Welch 1965).

"""
    StaggeredGrid(origin, h, dims)

칸 크기 `h` (m)가 모든 방향에서 같은 엇갈림 격자. 칸 수는 `dims = (N₁, N₂, N₃)`이다.

배열은 둘레에 유령 칸 한 겹을 둔다. 스칼라 배열 크기는 (N₁+2, N₂+2, N₃+2),
벡터 배열 크기는 (N₁+2, N₂+2, N₃+2, 3)이다. 안쪽 칸 번호는 2:Nᵢ+1이다.

- 칸 I의 중심: x = origin + (I − 1.5) h.
- 속도 성분 d는 칸 I의 d 방향 아래 면에 있다: x = 칸 중심 − (h/2) e_d.
  따라서 d 방향 경계 면은 번호 2 (아래 경계)와 N_d + 2 (위 경계)이다.
"""
struct StaggeredGrid
    origin::NTuple{3, Float64}
    h::Float64
    dims::NTuple{3, Int}
end

function StaggeredGrid(origin, h::Real, dims)
    if h <= 0
        throw(ArgumentError("cell size h must be positive, got $(h)"))
    end
    if any(dims .< 1)
        throw(ArgumentError("each grid dimension needs at least 1 cell, got $(dims)"))
    end
    origin_tuple = (Float64(origin[1]), Float64(origin[2]), Float64(origin[3]))
    dims_tuple = (Int(dims[1]), Int(dims[2]), Int(dims[3]))
    return StaggeredGrid(origin_tuple, Float64(h), dims_tuple)
end

"""
    array_size(grid) -> NTuple{3, Int}

유령 칸을 포함한 스칼라 배열 크기 (N₁+2, N₂+2, N₃+2).
"""
array_size(grid::StaggeredGrid) = (grid.dims[1] + 2, grid.dims[2] + 2, grid.dims[3] + 2)

"""
    scalar_field(grid) / vector_field(grid)

0으로 채운 칸 중심 스칼라 배열 / 면 속도 배열.
"""
scalar_field(grid::StaggeredGrid) = zeros(array_size(grid))
vector_field(grid::StaggeredGrid) = zeros((array_size(grid)..., 3))

"""
    interior_cells(grid) -> CartesianIndices

안쪽 칸 번호 범위 (2:N₁+1, 2:N₂+1, 2:N₃+1).
"""
interior_cells(grid::StaggeredGrid) = CartesianIndices((2:grid.dims[1] + 1, 2:grid.dims[2] + 1, 2:grid.dims[3] + 1))

"""
    unit_offset(d) -> CartesianIndex{3}

방향 d의 번호 한 칸 이동 e_d.
"""
unit_offset(d::Integer) = CartesianIndex(d == 1 ? 1 : 0, d == 2 ? 1 : 0, d == 3 ? 1 : 0)

"""
    cell_center(grid, cell) -> NTuple{3, Float64}

칸 중심 좌표 x = origin + (I − 1.5) h (m).
"""
function cell_center(grid::StaggeredGrid, cell::CartesianIndex{3})
    h = grid.h
    return (grid.origin[1] + (cell[1] - 1.5) * h,
            grid.origin[2] + (cell[2] - 1.5) * h,
            grid.origin[3] + (cell[3] - 1.5) * h)
end

"""
    face_center(grid, cell, d) -> NTuple{3, Float64}

칸 `cell`의 d 방향 아래 면 중심 (속도 성분 d의 위치, m).
"""
function face_center(grid::StaggeredGrid, cell::CartesianIndex{3}, d::Integer)
    center = cell_center(grid, cell)
    shift = grid.h / 2
    return (center[1] - (d == 1 ? shift : 0.0),
            center[2] - (d == 2 ? shift : 0.0),
            center[3] - (d == 3 ? shift : 0.0))
end

"""
    domain_upper(grid) -> NTuple{3, Float64}

영역의 위 모서리 origin + N h (m).
"""
domain_upper(grid::StaggeredGrid) = (grid.origin[1] + grid.dims[1] * grid.h,
                                     grid.origin[2] + grid.dims[2] * grid.h,
                                     grid.origin[3] + grid.dims[3] * grid.h)

const SERIAL_CELL_LIMIT = 16_384

"""
    threaded_slabs(body, cells)

`cells`의 칸마다 `body(cell)`을 부른다. 일을 나누는 방법은 `threaded_rows`와 같다.
"""
function threaded_slabs(body, cells::CartesianIndices{3})
    first_range = cells.indices[1]
    threaded_rows(cells) do iy, iz
        for ix in first_range
            body(CartesianIndex(ix, iy, iz))
        end
    end
    return nothing
end

"""
    threaded_rows(body, cells)

`cells`의 x 방향 줄마다 `body(iy, iz)`를 부른다. 세 번째 번호 (z 층)마다 작업을 나눠 스레드로 실행한다.
같은 층 안의 줄은 한 스레드가 차례로 처리한다. 층이 스레드보다 적으면 (2D) 두 번째 번호마다 나눈다. 칸이 적으면 (`SERIAL_CELL_LIMIT` 이하)
스레드를 나누는 비용이 더 크므로 한 스레드로 처리한다.
"""
function threaded_rows(body, cells::CartesianIndices{3})
    _, second_range, third_range = cells.indices
    if length(cells) <= SERIAL_CELL_LIMIT || Threads.nthreads() == 1
        for iz in third_range, iy in second_range
            body(iy, iz)
        end
    elseif length(third_range) < Threads.nthreads()
        Threads.@threads for iy in second_range
            for iz in third_range
                body(iy, iz)
            end
        end
    else
        Threads.@threads for iz in third_range
            for iy in second_range
                body(iy, iz)
            end
        end
    end
    return nothing
end

# 배열의 번호 걸음: 한 칸 옆이 x, y, z 방향으로 메모리에서 몇 자리 떨어져 있는가. 줄 하나를 빠르게 훑을 때 쓴다.
index_steps(field) = (1, size(field, 1), size(field, 1) * size(field, 2))
