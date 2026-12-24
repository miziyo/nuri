# 표면 장력: 수면을 지나며 압력이 σ κ만큼 뛴다 (Young–Laplace). κ = ∇·n (n은 액체에서 기체로), 물방울이면 2/R.
# 압력 차이를 압력 기울기와 같은 면 계수로 더한다. 그래서 κ가 일정하면 압력이 정확히 상쇄한다 (정지한 물방울).

const COLUMN_REACH = 8
const COLUMN_TOLERANCE = 1e-6
# 수면이 칸 모서리를 스치면 법선 (1,1,1)에서 높이가 1.5칸까지 멀다.
const FARTHEST_HEIGHT = 1.6
const LARGEST_CURVATURE = 2.0
const SMALLEST_FACE_WEIGHT = 1e-6
const CURVATURE_LEAD = 0.5
const FIT_REACH = 2
const FIT_WIDTH = 2.0
const FEWEST_HEIGHT_POINTS = 8
const LARGEST_FIT_CONDITION = 1e10
const LARGEST_CORRECTED_BENDING = 0.4

# 축마다 (아래 벽, 위 벽)에서 cot θ. θ는 액체 쪽에서 잰 접촉각이다. 0이면 수면이 벽과 90°로 만난다 (미끄럼 벽과 대칭면도 같다).
const WallSlopes = NTuple{3, NTuple{2, Float64}}
const LEVEL_WALLS = ((0.0, 0.0), (0.0, 0.0), (0.0, 0.0))

"""
    contact_slope(contact_angle_deg) -> Float64

접촉각 θ (도, 액체 쪽)인 벽에서 cot θ: 벽 쪽으로 한 칸 갈 때 수면이 높아지는 칸 수. 물이 벽을 적시면 (θ < 90°) 양수다.
"""
contact_slope(contact_angle_deg::Real) = cosd(contact_angle_deg) / sind(contact_angle_deg)

# 벽 너머 칸은 벽에 비친 칸으로 읽는다.
function mirrored_index(index::Integer, cells::Integer)
    if index < 2
        return min(3 - index, cells + 1)
    elseif index > cells + 1
        return max(2 * cells + 3 - index, 2)
    end
    return Int(index)
end

function mirrored_value(fraction, cell::CartesianIndex{3})
    @inbounds return fraction[mirrored_index(cell[1], size(fraction, 1) - 2), mirrored_index(cell[2], size(fraction, 2) - 2),
                              mirrored_index(cell[3], size(fraction, 3) - 2)]
end

"""
    interface_height(fraction, cell, axis, toward_gas, walls=LEVEL_WALLS) -> Float64

칸 `cell`의 중심에서 잰 수면 높이 (칸 폭 단위, 기체 쪽이 양수). `axis` 방향 기둥을 가득 찬 칸에서 빈 칸까지 더한다.
`COLUMN_REACH`칸 안에 가득 찬 칸과 빈 칸이 없으면 NaN이다.
벽 너머 기둥의 높이는 벽에 비친 기둥의 높이에 cot θ × (두 기둥 사이의 칸 수)를 더한 값이다. 그래서 수면이 벽과 접촉각 θ로 만난다 (Afkhami·Bussmann 2008).
기둥이 접촉각이 있는 벽을 뚫고 나가면 NaN이다.
"""
function interface_height(fraction, cell::CartesianIndex{3}, axis::Integer, toward_gas::Integer, walls::WallSlopes=LEVEL_WALLS)
    step = toward_gas * unit_offset(axis)
    if leaves_through_wall(fraction, cell, axis, walls)
        return NaN
    end
    total = clamp(mirrored_value(fraction, cell), 0.0, 1.0)
    first_value = total
    up = 0
    value = first_value
    while value > COLUMN_TOLERANCE
        up += 1
        if up > COLUMN_REACH
            return NaN
        end
        if leaves_through_wall(fraction, cell + up * step, axis, walls)
            return NaN
        end
        value = clamp(mirrored_value(fraction, cell + up * step), 0.0, 1.0)
        total += value
    end
    down = 0
    value = first_value
    while value < 1 - COLUMN_TOLERANCE
        down += 1
        if down > COLUMN_REACH
            return NaN
        end
        if leaves_through_wall(fraction, cell - down * step, axis, walls)
            return NaN
        end
        value = clamp(mirrored_value(fraction, cell - down * step), 0.0, 1.0)
        total += value
    end
    return total - down - 0.5 + contact_rise(fraction, cell, axis, walls)
end

# `cell`이 접촉각이 있는 `axis` 방향 벽의 바깥인지.
function leaves_through_wall(fraction, cell::CartesianIndex{3}, axis::Integer, walls::WallSlopes)
    @inbounds return (cell[axis] < 2 && walls[axis][1] != 0) || (cell[axis] > size(fraction, axis) - 1 && walls[axis][2] != 0)
end

# 옆 벽 바깥의 기둥이 벽에 비친 기둥보다 높은 만큼 (칸 폭 단위).
function contact_rise(fraction, cell::CartesianIndex{3}, axis::Integer, walls::WallSlopes)
    rise = 0.0
    for d in 1:3
        last_index = size(fraction, d) - 1
        if d == axis
            continue
        elseif cell[d] < 2
            rise += walls[d][1] * (3 - 2 * cell[d])
        elseif cell[d] > last_index
            rise += walls[d][2] * (2 * (cell[d] - last_index) - 1)
        end
    end
    return rise
end

# 높이 z(x, y)인 수면 (액체가 아래)의 곡률 κ = ∇·n.
function graph_curvature(slope_x, slope_y, second_x, second_y, mixed)
    stretch = 1 + slope_x^2 + slope_y^2
    return -(second_x * (1 + slope_y^2) + second_y * (1 + slope_x^2) - 2 * slope_x * slope_y * mixed) / stretch^1.5
end

# 높이 함수 곡률 (칸 폭 단위). 아홉 기둥 가운데 하나라도 실패하면 NaN이다.
function height_curvature(fraction, cell::CartesianIndex{3}, axis::Integer, toward_gas::Integer, walls::WallSlopes)
    a, b = axis == 1 ? (2, 3) : axis == 2 ? (1, 3) : (1, 2)
    side_a = unit_offset(a)
    side_b = unit_offset(b)
    height(i, j) = interface_height(fraction, cell + i * side_a + j * side_b, axis, toward_gas, walls)
    middle = height(0, 0)
    # 수면이 이 칸 근처를 지나야 이 칸의 곡률이다.
    if isnan(middle) || abs(middle) > FARTHEST_HEIGHT
        return NaN
    end
    east, west, north, south = height(1, 0), height(-1, 0), height(0, 1), height(0, -1)
    mixed = (height(1, 1) - height(1, -1) - height(-1, 1) + height(-1, -1)) / 4
    return graph_curvature((east - west) / 2, (north - south) / 2, east - 2 * middle + west, north - 2 * middle + south, mixed)
end

"""
    patch_center(normal, alpha) -> NTuple{3, Float64}

단위 칸 [0, 1]³ 안 평면 조각 n·x = α의 무게 중심. 평면과 모서리 12개의 교점을 차례로 이어 삼각형으로 나눈다.
"""
function patch_center(normal::NTuple{3, Float64}, alpha::Float64)
    points = NTuple{3, Float64}[]
    for axis in 1:3
        if abs(normal[axis]) < PLANE_TOLERANCE
            continue
        end
        a, b = axis == 1 ? (2, 3) : axis == 2 ? (1, 3) : (1, 2)
        for corner_b in (0.0, 1.0)
            for corner_a in (0.0, 1.0)
                along = (alpha - normal[a] * corner_a - normal[b] * corner_b) / normal[axis]
                if 0 <= along <= 1
                    push!(points, ntuple(d -> d == axis ? along : d == a ? corner_a : corner_b, 3))
                end
            end
        end
    end
    if isempty(points)
        return (0.5, 0.5, 0.5)
    end
    middle = reduce((p, q) -> p .+ q, points) ./ length(points)
    first_axis, second_axis = tangent_axes(normal)
    angle(p) = atan(sum((p .- middle) .* second_axis), sum((p .- middle) .* first_axis))
    sort!(points; by=angle)
    total = 0.0
    center = (0.0, 0.0, 0.0)
    for n in eachindex(points)
        next = points[n == length(points) ? 1 : n + 1]
        area = sqrt(sum(abs2, cross_product(points[n] .- middle, next .- middle)))
        total += area
        center = center .+ area .* (points[n] .+ next .+ middle) ./ 3
    end
    return total < 1e-14 ? middle : center ./ total
end

# 법선에 수직인 두 단위 벡터.
function tangent_axes(normal::NTuple{3, Float64})
    axis = argmin(abs.(normal))
    helper = ntuple(d -> d == axis ? 1.0 : 0.0, 3)
    first_axis = cross_product(normal, helper)
    first_axis = first_axis ./ sqrt(sum(abs2, first_axis))
    second_axis = cross_product(normal, first_axis)
    return (first_axis, second_axis ./ sqrt(sum(abs2, second_axis)))
end

# 둘레 5 × 5 × 5칸의 기둥 높이 점. 점 하나는 (x, y, z, 무게)이고 z축은 이 칸의 법선, 길이는 칸 폭 단위다.
# 높이가 그 칸 안에 드는 기둥만 쓴다. 법선에 나란한 기둥과 가까운 점의 무게가 크다.
function height_points(fraction, cell::CartesianIndex{3}, upward, first_axis, second_axis, walls::WallSlopes)
    points = NTuple{4, Float64}[]
    window = -FIT_REACH:FIT_REACH
    for shift in CartesianIndices((window, window, window))
        for axis in 1:3
            if upward[axis] == 0
                continue
            end
            toward_gas = upward[axis] > 0 ? 1 : -1
            height = interface_height(fraction, cell + shift, axis, toward_gas, walls)
            if isnan(height) || abs(height) > 0.5
                continue
            end
            point = ntuple(d -> d == axis ? shift[d] + toward_gas * height : Float64(shift[d]), 3)
            weight = exp(-sum(abs2, point) / FIT_WIDTH^2) * abs(upward[axis])
            push!(points, (sum(point .* first_axis), sum(point .* second_axis), sum(point .* upward), weight))
        end
    end
    return points
end

# 둘레 3 × 3 × 3칸의 수면 조각 중심점. 형식은 `height_points`와 같다.
function patch_points(fraction, cell::CartesianIndex{3}, upward, first_axis, second_axis)
    points = NTuple{4, Float64}[]
    for shift in CartesianIndices((-1:1, -1:1, -1:1))
        neighbor = cell + shift
        # 유령 칸은 법선을 잴 수 없다.
        if any(neighbor[d] < 2 || neighbor[d] > size(fraction, d) - 1 for d in 1:3)
            continue
        end
        value = Float64(fraction[neighbor])
        if value <= COLUMN_TOLERANCE || value >= 1 - COLUMN_TOLERANCE
            continue
        end
        normal = interface_normal(fraction, neighbor)
        if sum(normal .* upward) <= 0
            continue
        end
        point = patch_center(normal, plane_offset(normal, value)) .+ Tuple(shift) .- 0.5
        push!(points, (sum(point .* first_axis), sum(point .* second_axis), sum(point .* upward), 1.0))
    end
    return points
end

# 무게를 준 최소 제곱으로 포물면 계수 (1, x, y, x², xy, y²)를 구한다. 풀 수 없으면 NaN이다.
# `bending` = (z_xx, z_xy, z_yy)로 짐작한 4차 항 z₄를 높이에서 먼저 뺀다. z₄ = q |H x|²/4 (q = xᵀH x/2)는
# 구에서 r⁴/(8R³), 원기둥에서 x⁴/(8R³)이다.
function fit_paraboloid(points, bending::NTuple{3, Float64})
    matrix = zeros(6, 6)
    right = zeros(6)
    for (x, y, z, weight) in points
        slope_x = bending[1] * x + bending[2] * y
        slope_y = bending[2] * x + bending[3] * y
        height = z - (x * slope_x + y * slope_y) / 2 * (slope_x^2 + slope_y^2) / 4
        row = (1.0, x, y, x^2, x * y, y^2)
        for m in 1:6
            for n in 1:6
                matrix[m, n] += weight * row[m] * row[n]
            end
            right[m] += weight * row[m] * height
        end
    end
    if cond(matrix) > LARGEST_FIT_CONDITION
        return fill(NaN, 6)
    end
    return Symmetric(matrix) \ right
end

"""
    paraboloid_curvature(fraction, cell, walls=LEVEL_WALLS) -> Float64

칸 둘레의 수면 점에 포물면 z = c · (1, x, y, x², xy, y²)를 맞춘 곡률 (칸 폭 단위). z축은 이 칸의 법선이다.
점은 기둥 높이 (`height_points`)를 쓴다. 비스듬한 칸에서는 아홉 기둥이 다 있지 않아도 세 방향의 기둥 하나하나는 있다 (Popinet 2009).
기둥 높이가 8개보다 적으면 (작은 물방울 조각) 수면 조각의 중심점을 쓴다. 그것도 6개보다 적으면 NaN이다.
"""
function paraboloid_curvature(fraction, cell::CartesianIndex{3}, walls::WallSlopes=LEVEL_WALLS)
    normal = interface_normal(fraction, cell)
    if normal == (0.0, 0.0, 0.0)
        return NaN
    end
    upward = normal ./ sqrt(sum(abs2, normal))
    first_axis, second_axis = tangent_axes(normal)
    points = height_points(fraction, cell, upward, first_axis, second_axis, walls)
    if length(points) < FEWEST_HEIGHT_POINTS
        points = patch_points(fraction, cell, upward, first_axis, second_axis)
    end
    if length(points) < 6
        return NaN
    end
    c = fit_paraboloid(points, (0.0, 0.0, 0.0))
    bending = (2 * c[4], c[5], 2 * c[6])
    if maximum(abs, bending) <= LARGEST_CORRECTED_BENDING
        c = fit_paraboloid(points, bending)
    end
    return graph_curvature(c[2], c[3], 2 * c[4], 2 * c[6], c[5])
end

"""
    measure_curvature!(curvature, fraction, grid, work=similar(curvature); walls=LEVEL_WALLS)

수면 근처 칸의 곡률 κ (1/m)를 잰다. `walls`는 벽마다 접촉각의 cot θ (`contact_slope`)다. 수면이 없거나 잴 수 없는 칸은 NaN이다.

1. 법선의 큰 성분 순서로 축을 골라 높이 함수를 쓴다 (`height_curvature`).
2. 세 축이 모두 실패하면 포물면을 맞춘 값 (`paraboloid_curvature`)과 둘레 3 × 3 × 3칸의 높이 함수 곡률의 평균을
   반씩 섞는다. 하나만 있으면 그 값을 쓴다.
3. |κ| h는 `LARGEST_CURVATURE`를 넘지 않게 자른다 (반지름이 칸보다 작은 조각은 격자로 풀 수 없다).

둘 가운데 하나만 쓰면 안 된다. 이웃 평균만 쓰면 물방울의 대각선 방향 (1, 1, 1)에서 그 칸의 모양이 곡률에 들어가지 않아
되돌리는 힘이 없다. 반지름에 칸 8개인 떨리는 물방울의 진폭이 두 배가 넘게 커졌다. 포물면만 쓰면 정지한 물방울의
가짜 속도가 두 배로 커진다.
"""
function measure_curvature!(curvature, fraction, grid::StaggeredGrid, work=similar(curvature); walls::WallSlopes=LEVEL_WALLS)
    work .= NaN
    threaded_slabs(interior_cells(grid)) do cell
        if is_near_interface(fraction, cell)
            @inbounds work[cell] = column_curvature(fraction, cell, walls)
        end
    end
    threaded_slabs(interior_cells(grid)) do cell
        value = NaN
        if is_near_interface(fraction, cell)
            @inbounds value = work[cell]
            if isnan(value)
                value = blended_curvature(paraboloid_curvature(fraction, cell, walls), neighbor_curvature(work, cell))
            end
        end
        @inbounds curvature[cell] = clamp(value, -LARGEST_CURVATURE, LARGEST_CURVATURE) / grid.h
    end
    return curvature
end

function blended_curvature(fitted::Float64, around::Float64)
    if isnan(fitted)
        return around
    elseif isnan(around)
        return fitted
    end
    return 0.5 * (fitted + around)
end

# 둘레 3 × 3 × 3칸에서 잰 곡률의 평균. 하나도 없으면 NaN이다.
function neighbor_curvature(curvature, cell::CartesianIndex{3})
    total = 0.0
    count = 0
    for shift in CartesianIndices((-1:1, -1:1, -1:1))
        @inbounds value = curvature[cell + shift]
        if !isnan(value)
            total += value
            count += 1
        end
    end
    return count > 0 ? total / count : NaN
end

# 섞인 칸이거나, 옆 칸과 함께 수면을 사이에 둔 칸.
function is_near_interface(fraction, cell::CartesianIndex{3})
    @inbounds value = fraction[cell]
    if COLUMN_TOLERANCE < value < 1 - COLUMN_TOLERANCE
        return true
    end
    for d in 1:3
        @inbounds if (fraction[cell - unit_offset(d)] > 0.5) != (value > 0.5) || (fraction[cell + unit_offset(d)] > 0.5) != (value > 0.5)
            return true
        end
    end
    return false
end

# 높이 함수 곡률 (칸 폭 단위). 세 축이 모두 실패하면 NaN이다.
function column_curvature(fraction, cell::CartesianIndex{3}, walls::WallSlopes)
    slope = youngs_normal(fraction, cell)
    order = sortperm([abs(slope[1]), abs(slope[2]), abs(slope[3])]; rev=true)
    for axis in order
        if slope[axis] == 0
            break
        end
        value = height_curvature(fraction, cell, axis, slope[axis] > 0 ? 1 : -1, walls)
        if isfinite(value)
            return value
        end
    end
    return NaN
end

# 면의 곡률: 두 칸에서 잰 값의 평균. 무게는 f(1 − f)다. 거의 빈 칸과 거의 찬 칸은 수면이 칸 중심에서 멀어 곡률이 부정확하다.
function face_curvature(lower::Float64, upper::Float64, lower_fraction::Float64, upper_fraction::Float64)
    if isnan(lower)
        return isnan(upper) ? 0.0 : upper
    elseif isnan(upper)
        return lower
    end
    lower_weight = lower_fraction * (1 - lower_fraction) + SMALLEST_FACE_WEIGHT
    upper_weight = upper_fraction * (1 - upper_fraction) + SMALLEST_FACE_WEIGHT
    return (lower_weight * lower + upper_weight * upper) / (lower_weight + upper_weight)
end

"""
    capillary_time_step(fluids, surface_tension, h) -> Float64

가장 짧은 잔물결이 한 단계에 칸을 넘지 않는 한계 (s): Δt = √((ρ_l + ρ_g) h³/(4π σ)) (Brackbill 외 1992).
"""
function capillary_time_step(fluids::FluidPair, surface_tension::Float64, h::Float64)
    if surface_tension == 0
        return Inf
    end
    return sqrt((fluids.liquid_density + fluids.gas_density) * h^3 / (4 * pi * surface_tension))
end
